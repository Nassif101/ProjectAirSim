"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for sensors that tell how the ground goes by (see docs/sensors/optical_flow.md).
"""
import asyncio
import time
from pathlib import Path
from unittest.mock import MagicMock

import commentjson
import jsonschema
import numpy as np
import pytest

from projectairsim import Drone, ProjectAirSimClient, Rover, StaticSensorActor, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
STEP = 3_000_000  # ns
CLOCK = {"type": "steppable", "step-ns": STEP, "real-time-update-rate": 0,
         "pause-on-start": True}
FLOW = {"id": "Flow", "type": "optical-flow", "enabled": True, "parent-link": "Frame",
        "report-frequency": 50, "origin": {"xyz": "0.1 0 0.1", "rpy-deg": "0 -90 0"}}
DOWN = {**FLOW, "id": "Down", "type": "distance-sensor", "min-distance": 0.05}


def write_scene(folder, *sensors):
    """A drone with these sensors above flat ground"""
    scene, _ = load_scene_config_as_dict("scene_gap.jsonc", SCENES)
    robot = scene["actors"][0]["robot-config"]
    robot["sensors"] = [s for s in robot["sensors"] if s["type"] == "imu"]
    robot["sensors"] += sensors
    scene["actors"][0]["robot-config"] = "robot.jsonc"
    scene["world"].update({"difficulty": 0, "walls": 1, "people": 0, "other-drones": 0})
    scene["clock"] = CLOCK
    (folder / "robot.jsonc").write_text(commentjson.dumps(robot))
    (folder / "scene.jsonc").write_text(commentjson.dumps(scene))


@pytest.mark.offline
@pytest.mark.parametrize("robot_type", [Drone, Rover, StaticSensorActor])
def test_every_kind_of_robot_can_have_one(robot_type):
    world = MagicMock(parent_topic="/Sim/TestScene")
    world.get_configuration.return_value = {
        "actors": [{"name": "Robot1", "robot-config": {"sensors": [FLOW]}}]}
    assert robot_type(MagicMock(), world, "Robot1").sensors == {"Flow": {
        "optical_flow": "/Sim/TestScene/robots/Robot1/sensors/Flow/optical_flow"}}


@pytest.mark.offline
@pytest.mark.parametrize("wrong", [
    {"fov-degrees": 0}, {"fov-degrees": 130}, {"max-flow-rate": -1},
    {"flow-noise-sigma": -0.1}, {"scale-factor": "1"}, {"noise-seed": -1}])
def test_a_file_with_a_wrong_flow_sensor_is_refused(wrong, tmp_path):
    right = {"fov-degrees": 42, "min-distance": 0.08, "max-flow-rate": 7.4,
             "flow-noise-sigma": 0.05, "scale-factor": 1.02, "noise-seed": 3}
    write_scene(tmp_path, {**FLOW, **right})
    load_scene_config_as_dict("scene.jsonc", str(tmp_path))

    write_scene(tmp_path, {**FLOW, **right, **wrong})
    with pytest.raises(jsonschema.exceptions.ValidationError):
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


def measure_while_flying(client, folder, *sensors):
    """What these sensors tell while the drone climbs, turns and flies in a square"""
    write_scene(folder, *sensors)
    world = World(client, "scene.jsonc", 0, str(folder))
    drone = Drone(client, world, "Drone1")
    told = {sensor["id"]: [] for sensor in sensors}
    for name, messages in told.items():
        (topic,) = drone.sensors[name].values()
        client.subscribe(topic, lambda _, message, to=messages: to.append(message))
    drone.enable_api_control()
    drone.arm()

    async def move():
        for velocity in [(0, 0, -2), (2, 0, 0), (0, 2, 0), (-2, 0, 0)]:
            moving = await drone.move_by_velocity_async(*velocity, 60, yaw=0.5)
            for _ in range(10):
                world.step(33 * STEP)
            drone.cancel_last_task()
            await moving

    asyncio.run(move())
    time.sleep(0.3)  # the last messages may still be on their way
    return told


def get_pose(message):
    """Place and axes of a sensor in the world"""
    pose = message["pose"]
    w, x, y, z = (pose["orientation"][name] for name in "wxyz")
    return np.array([pose["position"][name] for name in "xyz"]), np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


@pytest.mark.runtime
def test_the_ground_goes_by_as_the_drone_moves(client, tmp_path):
    told = measure_while_flying(client, tmp_path, FLOW, DOWN)
    times = [message["time_stamp"] for message in told["Flow"]]
    assert times == [i * 20_000_000 for i in range(1, len(times) + 1)]
    assert len(times) == 198

    before = {message["time_stamp"]: message for message in told["Down"]}
    flows, expected = [], []
    for message in told["Flow"][1:]:
        assert message["integration_time"] == pytest.approx(0.02)
        start, end = (before[message["time_stamp"] - ago] for ago in (20_000_000, 0))
        if start["current_distance"] < 0.5:
            continue
        assert message["quality"] == 255
        (place, axes), (last_place, last_axes) = get_pose(end), get_pose(start)
        turn = last_axes.T @ axes
        way = axes.T @ (place - last_place)
        distance = (start["current_distance"] + end["current_distance"]) / 2
        flows.append([message["flow_x"], message["flow_y"]])
        expected.append([-turn[1, 0] - way[1] / distance, turn[0, 2] - way[2] / distance])
    flows, expected = np.array(flows), np.array(expected)
    assert len(flows) > 150
    assert np.abs(expected).max(axis=0).min() > 0.05  # rad, in both directions
    assert np.abs(flows - expected).max() < 0.01 * np.abs(expected).max()


@pytest.mark.runtime
def test_the_same_flight_gives_the_same_flow_with_the_same_errors(client, tmp_path):
    def get_flows(**errors):
        told = measure_while_flying(client, tmp_path, {**FLOW, **errors})
        return np.array([[message["flow_x"], message["flow_y"]] for message in told["Flow"]
                         if message["quality"] == 255])

    exact, noisy = get_flows(), get_flows(**{"flow-noise-sigma": 0.5})
    assert np.std((noisy - exact) / 0.02) == pytest.approx(0.5, rel=0.2)
    assert (get_flows(**{"flow-noise-sigma": 0.5}) == noisy).all()
    assert (get_flows(**{"flow-noise-sigma": 0.5, "noise-seed": 2}) != noisy).all()
    assert get_flows(**{"scale-factor": 1.1}) == pytest.approx(1.1 * exact, rel=1e-4)


@pytest.mark.runtime
def test_a_drone_holds_its_place_in_a_room(client, tmp_path):
    """Neither a GPS nor another program tells where it is"""
    scene = commentjson.loads((Path(SCENES) / "scene_rooms.jsonc").read_text())
    scene["actors"][0]["robot-config"] = [str(Path(SCENES) / name) for name in (
        "robot_quadrotor_fastphysics.jsonc", "precise_flight.jsonc",
        "flow_instead_of_gps.jsonc")]
    scene["world"].update({"people": 0, "other-drones": 0})
    scene["clock"] = CLOCK
    (tmp_path / "scene.jsonc").write_text(commentjson.dumps(scene))
    world = World(client, "scene.jsonc", 0, str(tmp_path))
    drone = Drone(client, world, "Drone1")

    def go_on(seconds):
        """Where the drone really was, and where it believed to be"""
        places = []
        for _ in range(round(seconds / 0.099)):
            world.step(33 * STEP)
            places.append([[kinematics["pose"]["position"][axis] for axis in "xyz"]
                           for kinematics in (drone.get_ground_truth_kinematics(),
                                              drone.get_estimated_kinematics())])
        return np.array(places)

    async def fly():
        go_on(1)
        assert drone.get_ready_state()["ready_val"]
        drone.enable_api_control()
        drone.arm()
        (north, east, down), _ = go_on(0.1)[-1]
        moving = await drone.move_to_position_async(north, east, down - 1, 0.5)
        go_on(5)
        truth, belief = go_on(30).swapaxes(0, 1)
        assert np.abs(truth - [north, east, down - 1]).max(axis=0) == pytest.approx(
            [0, 0, 0], abs=0.3)
        assert np.abs(belief - [north, east, down - 1]).max() < 0.1

        # Along the corridor, and back
        for distance in (6, 0):
            drone.cancel_last_task()
            await moving
            moving = await drone.move_to_position_async(
                north + distance, east, down - 1, 1.0)
            truth, belief = go_on(9).swapaxes(0, 1)
            assert truth[-1] == pytest.approx([north + distance, east, down - 1], abs=0.4)
            assert np.abs(truth - belief).max() < 0.4
        drone.cancel_last_task()
        await moving

    asyncio.run(fly())
