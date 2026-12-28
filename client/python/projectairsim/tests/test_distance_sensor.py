"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for distance sensors without Unreal, where the simulator measures by itself.
"""
import asyncio
import math
import time
from pathlib import Path

import commentjson
import jsonschema
import numpy as np
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
DOWN = {
    "id": "Down", "type": "distance-sensor", "enabled": True, "parent-link": "Frame",
    "report-frequency": 50, "min-distance": 0.2, "max-distance": 40,
    "origin": {"xyz": "0 0 0.1", "rpy-deg": "0 -90 0"}}
AHEAD = {**DOWN, "id": "Ahead", "max-distance": 9, "min-distance": 5,
         "origin": {"xyz": "0.3 0 0", "rpy-deg": "0 0 0"}}


def write_scene(folder, *sensors):
    """A drone with these sensors in front of a wall with a gap"""
    scene, _ = load_scene_config_as_dict("scene_gap.jsonc", SCENES)
    robot = scene["actors"][0]["robot-config"]
    robot["sensors"] = [s for s in robot["sensors"] if s["type"] != "camera"]
    robot["sensors"] += sensors
    scene["actors"][0]["robot-config"] = "robot.jsonc"
    scene["world"].update({"difficulty": 0, "walls": 1, "people": 0, "other-drones": 0})
    scene["clock"] = {"type": "steppable", "step-ns": 3000000, "real-time-update-rate": 0,
                      "pause-on-start": True}
    (folder / "robot.jsonc").write_text(commentjson.dumps(robot))
    (folder / "scene.jsonc").write_text(commentjson.dumps(scene))


@pytest.mark.offline
@pytest.mark.parametrize("wrong", [
    {"max-distance": "far"}, {"beam-angle-deg": -1}, {"beam-angle-deg": 200},
    {"range-at-10-percent": -40}, {"range-noise-sigma": -0.1}, {"noise-seed": -1}])
def test_a_file_with_a_wrong_distance_sensor_is_refused(wrong, tmp_path):
    write_scene(tmp_path, {**DOWN, "beam-angle-deg": 3.6})
    load_scene_config_as_dict("scene.jsonc", str(tmp_path))

    write_scene(tmp_path, {**DOWN, **wrong})
    with pytest.raises(jsonschema.exceptions.ValidationError):
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


def measure_while_flying(client, folder, *sensors):
    """What these sensors tell while the drone flies to the wall. Also returns the wall."""
    write_scene(folder, *sensors)
    world = World(client, "scene.jsonc", 0, str(folder))
    drone = Drone(client, world, "Drone1")
    told = {sensor["id"]: [] for sensor in sensors}
    for name, messages in told.items():
        client.subscribe(drone.sensors[name]["distance_sensor"],
                         lambda _, message, to=messages: to.append(message))
    drone.enable_api_control()
    drone.arm()

    async def move():
        moving = await drone.move_on_path_async(world.get_world_info()["route"], 3.0)
        for _ in range(30):
            world.step(99_000_000)
        drone.cancel_last_task()
        await moving

    asyncio.run(move())
    time.sleep(0.3)  # the last messages may still be on their way
    (wall,) = [thing for thing in world.get_world_info()["things"]
               if thing["name"] == "Brickwall_1"]
    return told, wall


def get_direction(message):
    """The X axis of the sensor in the world"""
    w, x, y, z = (message["pose"]["orientation"][k] for k in "wxyz")
    return np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])


@pytest.mark.runtime
def test_distances_to_the_ground_and_to_a_wall(client, tmp_path):
    wide = {**DOWN, "id": "Wide", "beam-angle-deg": 30}
    told, wall = measure_while_flying(client, tmp_path, DOWN, AHEAD, wide)

    assert [m["time_stamp"] for m in told["Down"]] == [
        i * 20_000_000 for i in range(1, 149)]
    heights = []
    for message in told["Down"]:
        assert message["min_distance"] == pytest.approx(0.2)
        assert message["max_distance"] == 40
        assert message["beam_angle"] == 0
        down = get_direction(message)[2]
        assert down > 0.8
        heights.append(-message["pose"]["position"]["z"])
        if message["current_distance"] > 0:
            assert message["current_distance"] == pytest.approx(
                heights[-1] / down, abs=0.002)
        else:
            assert heights[-1] / down < 0.201
    assert max(heights) > 1

    # This beam also reaches the place right below, if the drone does not tilt too much
    for height, message in zip(heights, told["Wide"]):
        assert message["beam_angle"] == pytest.approx(math.radians(30))
        tilt = math.acos(min(1.0, get_direction(message)[2]))
        nearest = height / math.cos(max(0.0, tilt - math.radians(15)))
        if message["current_distance"] > 0:
            assert message["current_distance"] == pytest.approx(nearest, rel=0.002)
        else:
            assert nearest < 0.201

    walls_seen = 0
    for message in told["Ahead"]:
        ahead = get_direction(message)
        to_wall = (wall["min"][0] - message["pose"]["position"]["x"]) / ahead[0]
        to_ground = math.inf  # it is the nearest thing when the drone dips its nose
        if ahead[2] > 0:
            to_ground = -message["pose"]["position"]["z"] / ahead[2]
        nearest = min(to_wall, to_ground)
        distance = message["current_distance"]
        if distance == 0:
            assert nearest < 5.001
        elif distance == math.inf:
            assert nearest > 8.999
        else:
            assert 5 <= distance <= 9
            assert distance == pytest.approx(nearest, abs=0.002)
            walls_seen += to_wall < to_ground
    assert walls_seen > 10
    assert {0, math.inf} < {message["current_distance"] for message in told["Ahead"]}


@pytest.mark.runtime
def test_the_same_flight_gives_the_same_distances_with_the_same_errors(client, tmp_path):
    def get_distances(**errors):
        told, _ = measure_while_flying(client, tmp_path, {**DOWN, **errors})
        return np.array([message["current_distance"] for message in told["Down"]])

    noise = {"range-noise-sigma": 0.05, "range-noise-sigma-max": 0.05}
    exact, noisy = get_distances(), get_distances(**noise)
    in_flight = (exact > 0.5) & (exact < math.inf)
    assert in_flight.sum() > 50
    assert np.std((noisy - exact)[in_flight]) == pytest.approx(0.05, rel=0.4)
    assert (get_distances(**noise) == noisy).all()
    assert (get_distances(**noise, **{"noise-seed": 2}) != noisy).any()
