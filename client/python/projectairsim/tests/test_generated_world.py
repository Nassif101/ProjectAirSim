"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for worlds that the simulator makes from a seed.
"""
import asyncio
import math
from pathlib import Path
from unittest.mock import MagicMock

import commentjson
import jsonschema
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
TYPES = ["forest", "gap", "rooms"]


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


def load(client, kind, speed_up=1, **settings):
    """Loads one of the example scenes, without its cameras"""
    name = f"scene_{kind}.jsonc"
    world = World(client, name, 0, SCENES, world_settings=settings)
    if speed_up != 1:
        config, _ = load_scene_config_as_dict(name, SCENES)
        config["world"].update(settings)
        config["clock"]["real-time-update-rate"] //= speed_up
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


def fly(client, world, places, speed):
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
        for place in places:
            await (await drone.move_to_position_async(*place, speed, timeout_sec=60))

    asyncio.run(move())
    end = drone.get_ground_truth_kinematics()["pose"]["position"]
    return hits, [end["x"], end["y"], end["z"]]


@pytest.mark.runtime
@pytest.mark.parametrize("kind", TYPES)
def test_a_drone_gets_to_the_goal_along_the_route(client, kind):
    world = load(client, kind, speed_up=8, seed=2, difficulty=0.0)
    info = world.get_world_info()

    hits, end = fly(client, world, info["route"], 1.5)

    assert math.dist(end, info["goal"]) < 1.0
    assert not hits


@pytest.mark.runtime
def test_a_wall_stops_a_drone(client):
    world = load(client, "gap", speed_up=8, seed=1, difficulty=0.0)
    info = world.get_world_info()
    (wall,) = [thing for thing in info["things"] if thing["name"] == "Brickwall_1"]
    beside_the_gap = [wall["max"][0] + 5.0, wall["min"][1] + 2.0, -1.5]

    hits, end = fly(client, world, [[0.0, beside_the_gap[1], -1.5], beside_the_gap], 3.0)

    assert "Brickwall_1" in hits
    assert end[0] < wall["min"][0]
