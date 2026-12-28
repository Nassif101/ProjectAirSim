"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for worlds that the simulator makes from a seed.
"""
import asyncio
import math
import time
from pathlib import Path
from unittest.mock import MagicMock

import commentjson
import jsonschema
import pytest

from projectairsim import Drone, EnvActor, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
TYPES = ["forest", "gap", "rooms", "warehouse", "field", "countryside"]


def get_sent_world(scene, **kwargs):
    """Returns the "world" of the scene that the client sends"""
    client = MagicMock()
    World(client, scene, 0, SCENES, **kwargs)
    messages = [call.args[0] for call in client.request.call_args_list]
    (sent,) = [m["params"] for m in messages if m["method"] == "/Sim/LoadScene"]
    return commentjson.loads(sent["scene_config"]).get("world")


@pytest.mark.offline
def test_world_settings_replace_those_of_the_scene():
    assert get_sent_world("scene_gap.jsonc") == {
        "type": "gap", "seed": 1, "difficulty": 0.5}
    assert get_sent_world("scene_gap.jsonc", world_settings={"seed": 7, "walls": 2}) == {
        "type": "gap", "seed": 7, "difficulty": 0.5, "walls": 2}


@pytest.mark.offline
def test_world_settings_can_add_a_world():
    assert get_sent_world("scene_basic_drone.jsonc") is None
    assert get_sent_world("scene_basic_drone.jsonc", world_settings={"type": "rooms"}) == {
        "type": "rooms"}


@pytest.mark.offline
@pytest.mark.parametrize("scene, attach", [("scene_gap.jsonc", True), ("", False)])
def test_world_settings_need_a_scene_to_load(scene, attach):
    with pytest.raises(ValueError, match="world_settings"):
        World(MagicMock(), scene, 0, SCENES, attach=attach, world_settings={"seed": 7})


@pytest.mark.offline
@pytest.mark.parametrize("world", [
    {"seed": 1}, {"type": "moon"}, {"type": "gap", "seed": -1}, {"type": "gap", "seed": 1.5},
    {"type": "gap", "difficulty": 1.1}, {"type": "gap", "difficulty": -0.1}, "gap"])
def test_a_scene_file_with_a_wrong_world_is_refused(world, tmp_path):
    scene = commentjson.loads(Path(SCENES, "scene_gap.jsonc").read_text())
    scene["world"] = world
    (tmp_path / "scene.jsonc").write_text(commentjson.dumps(scene))

    with pytest.raises(jsonschema.exceptions.ValidationError):
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


def load(client, kind, speed_up=1, in_steps=False, **settings):
    """Loads one of the example scenes, without its cameras if it is not as usual"""
    name = f"scene_{kind}.jsonc"
    world = World(client, name, 0, SCENES, world_settings=settings)
    if speed_up != 1 or in_steps:
        config, _ = load_scene_config_as_dict(name, SCENES)
        config["world"].update(settings)
        config["clock"]["real-time-update-rate"] //= speed_up
        if in_steps:
            config["clock"].update({
                "type": "steppable", "real-time-update-rate": 0, "pause-on-start": True})
        robot = config["actors"][0]["robot-config"]
        robot["sensors"] = [s for s in robot["sensors"]
                            if s["type"] in ("imu", "gps", "barometer", "magnetometer")]
        world.load_scene(config)
    return world


@pytest.mark.runtime
@pytest.mark.parametrize("kind", TYPES)
def test_a_seed_always_makes_the_same_world(client, kind):
    first = load(client, kind, seed=5).get_world_info()
    other = load(client, kind, seed=6).get_world_info()
    again = load(client, kind, seed=5).get_world_info()

    assert first["type"] == kind and first["seed"] == 5
    assert first == again
    assert first["things"] != other["things"]


@pytest.mark.runtime
@pytest.mark.parametrize("kind", TYPES)
def test_a_difficult_world_has_less_room(client, kind):
    easy = load(client, kind, seed=5, difficulty=0.0).get_world_info()["measures"]
    hard = load(client, kind, seed=5, difficulty=1.0).get_world_info()["measures"]

    if kind != "field":  # there is always a wide way over it
        assert hard["narrowest-gap"] < easy["narrowest-gap"]
    if kind != "gap":  # its walls are always as far apart
        assert hard["free-distance"] < easy["free-distance"]


@pytest.mark.runtime
def test_a_scene_without_a_world_has_no_world_info(client):
    assert World(client, "scene_basic_drone.jsonc", 0, SCENES).get_world_info() is None


@pytest.mark.runtime
def test_the_error_tells_which_settings_there_are(client):
    with pytest.raises(Exception, match="gap-widht.*gap-width"):
        load(client, "gap", **{"gap-widht": 2.0})


def nobody(kind):
    """The settings for a world in which nothing moves"""
    others = {"warehouse": ["forklifts"], "field": ["vehicles"], "countryside": ["vehicles"]}
    return {name: 0 for name in ["people", "other-drones", *others.get(kind, [])]}


def fly(client, world, places, speed, timeout_sec=600):
    """Returns the names of all that the drone hits on its way, and where it ends"""
    drone = Drone(client, world, "Drone1")
    hits = set()

    def on_hit(_, message):
        place = message["position"]
        if math.hypot(place["x"], place["y"]) > 0.5:  # it starts on the ground
            hits.add(message["object_name"])

    client.subscribe(drone.robot_info["collision_info"], on_hit)
    drone.enable_api_control()
    drone.arm()

    async def move():
        await (await drone.move_on_path_async(places, speed, timeout_sec))

    asyncio.run(move())
    end = drone.get_ground_truth_kinematics()["pose"]["position"]
    return hits, [end["x"], end["y"], end["z"]]


@pytest.mark.runtime
@pytest.mark.parametrize("kind", TYPES)
def test_a_drone_gets_to_the_goal_along_the_route(client, kind):
    world = load(client, kind, speed_up=8, seed=2, difficulty=1.0, **nobody(kind))
    info = world.get_world_info()

    speed = 10.0 if info["measures"]["route-length"] > 1000 else 1.5
    hits, end = fly(client, world, info["route"], speed)

    assert math.dist(end, info["goal"]) < 0.2
    assert not hits


@pytest.mark.runtime
def test_a_wall_stops_a_drone(client):
    world = load(client, "gap", speed_up=8, seed=1, difficulty=0.0)
    info = world.get_world_info()
    (wall,) = [thing for thing in info["things"] if thing["name"] == "Brickwall_1"]
    beside_the_gap = [wall["max"][0] + 5.0, wall["min"][1] + 2.0, -1.5]

    places = [[0.0, beside_the_gap[1], -1.5], beside_the_gap]
    hits, end = fly(client, world, places, 3.0, timeout_sec=15)

    assert "Brickwall_1" in hits
    assert end[0] < wall["min"][0]


def follow(client, world, name):
    """Where somebody is at which time in s. More and more come in."""
    places = {}

    def note(_, message):
        position = message["kinematics"]["pose"]["position"]
        places[message["time_stamp"] / 1e9] = [position[axis] for axis in "xyz"]

    client.subscribe(EnvActor(client, world, name).actor_info["actual_kinematics"], note)
    return places


def wait_until(world, seconds):
    while world.get_sim_time() < 1e9 * seconds:
        time.sleep(0.05)
    time.sleep(0.3)  # for the last messages


@pytest.mark.runtime
@pytest.mark.parametrize("kind", TYPES)
def test_everybody_goes_around_on_a_path(client, kind):
    world = load(client, kind, speed_up=4, **{
        "seed": 3, "difficulty": 0.0, "people": 2, "people-speed": 1.5, "other-drones": 1})
    movers = world.get_world_info()["movers"]
    assert [mover["name"] for mover in movers] == ["Person1", "Person2", "OtherDrone1"]
    everybody = [follow(client, world, mover["name"]) for mover in movers]

    wait_until(world, max(mover["duration"] for mover in movers) + 2.0)

    for mover, places in zip(movers, [dict(places) for places in everybody]):  # more and more come in
        times = sorted(places)
        steps = [(b - a, math.dist(places[a], places[b])) for a, b in zip(times, times[1:])]
        fastest = max(way / time for time, way in steps)
        assert fastest == pytest.approx(mover["speed"], rel=0.05)
        assert sum(way for _, way in steps) > mover["path-length"]
        for place in places.values():
            assert all(least - 0.01 < part < most + 0.01
                       for least, part, most in zip(mover["min"], place, mover["max"]))
        # One round later, everybody is at the same place again
        early = next(time for time in times if time > times[-1] - mover["duration"] - 0.5)
        late = min(times, key=lambda time: abs(time - early - mover["duration"]))
        assert places[late] == pytest.approx(places[early], abs=0.02)


@pytest.mark.runtime
def test_somebody_who_is_sent_through_a_drone_pushes_it(client):
    world = load(client, "gap", people=1, difficulty=0.0)
    drone = Drone(client, world, "Drone1")
    places = follow(client, world, "Person1")
    hits = []
    client.subscribe(drone.robot_info["collision_info"], lambda _, hit: hits.append(hit["object_name"]))
    start = drone.get_ground_truth_pose()["translation"]
    now = world.get_sim_time() / 1e9

    world.import_ned_trajectory("through the drone", [0, 4], [start["x"] + 3, start["x"] - 1],
                                [start["y"]] * 2, [0, 0], [0, 0], [0, 0], [math.pi] * 2)
    EnvActor(client, world, "Person1").set_trajectory("through the drone", time_offset=now + 0.5)
    wait_until(world, now + 5.0)

    assert places[max(places)] == pytest.approx([start["x"] - 1, start["y"], 0], abs=0.01)
    assert "Person1" in hits
    assert drone.get_ground_truth_pose()["translation"]["x"] < start["x"] - 1.2


def fly_in_steps(client, seconds, **settings):
    """Returns how the drone moves along the route, and whom it hits when"""
    world = load(client, "rooms", in_steps=True, **settings)
    drone = Drone(client, world, "Drone1")
    states, hits = [], []
    client.subscribe(drone.robot_info["collision_info"],
                     lambda _, hit: hits.append((hit["time_stamp"], hit["object_name"])))
    drone.enable_api_control()
    drone.arm()

    async def move():
        moving = await drone.move_on_path_async(world.get_world_info()["route"], 1.0)
        for _ in range(int(10 * seconds)):
            world.step(99_000_000)
            states.append(drone.get_ground_truth_kinematics())
        drone.cancel_last_task()
        await moving

    asyncio.run(move())
    time.sleep(0.3)  # for the last messages
    return states, sorted(hits)


@pytest.mark.runtime
def test_a_flight_can_be_repeated_to_the_last_digit(client):
    states, hits = fly_in_steps(client, 20, seed=9, difficulty=1.0)

    assert any(name.startswith("Person") for _, name in hits)
    assert fly_in_steps(client, 20, seed=9, difficulty=1.0) == (states, hits)
