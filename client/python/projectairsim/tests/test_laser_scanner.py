"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for laser scanners without Unreal, where the simulator shoots the lasers itself.
"""
import asyncio
import time
from pathlib import Path

import commentjson
import jsonschema
import numpy as np
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
ABOVE = 0.4  # m, of the scanner above the origin of the drone
SCANNER = {
    "id": "Laser", "type": "lidar", "enabled": True, "parent-link": "Frame",
    "lidar-type": "generic_cylindrical", "number-of-channels": 32, "range": 100,
    "points-per-second": 320000, "report-frequency": 10,
    "horizontal-rotation-frequency": 10, "horizontal-fov-start-deg": 0,
    "horizontal-fov-end-deg": 360, "vertical-fov-upper-deg": 15,
    "vertical-fov-lower-deg": -45, "disable-self-hits": True,
    "report-no-return-points": False, "report-point-times": True,
    "origin": {"xyz": f"0 0 {-ABOVE}", "rpy-deg": "0 0 0"}}


def write_scene(folder, scanner):
    """A drone with this scanner in front of a wall with a gap"""
    scene, _ = load_scene_config_as_dict("scene_gap.jsonc", SCENES)
    robot = scene["actors"][0]["robot-config"]
    robot["sensors"] = [s for s in robot["sensors"] if s["type"] != "camera"] + [
        {**SCANNER, **scanner}]
    scene["actors"][0]["robot-config"] = "robot.jsonc"
    scene["world"].update({"difficulty": 0, "walls": 1, "people": 0, "other-drones": 0})
    scene["clock"] = {"type": "steppable", "step-ns": 3000000, "real-time-update-rate": 0,
                      "pause-on-start": True}
    scene["segmentation"] = {"initialize-ids": True, "ignore-existing": False,
                             "use-owner-name": True}
    (folder / "robot.jsonc").write_text(commentjson.dumps(robot))
    (folder / "scene.jsonc").write_text(commentjson.dumps(scene))


@pytest.mark.offline
@pytest.mark.parametrize("wrong", [
    {"min-range": -1}, {"range-at-10-percent": -40}, {"range-noise-sigma": "a lot"},
    {"range-noise-sigma-max": -0.1}, {"angle-noise-sigma-deg": -0.1},
    {"noise-seed": -1}, {"report-point-times": "yes"}])
def test_a_file_with_a_wrong_scanner_is_refused(wrong, tmp_path):
    write_scene(tmp_path, {})
    load_scene_config_as_dict("scene.jsonc", str(tmp_path))

    write_scene(tmp_path, wrong)
    with pytest.raises(jsonschema.exceptions.ValidationError):
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


def scan_while_flying(client, folder, seconds, **scanner):
    """Flies to the wall and turns around on the way. Returns the world, the scans, and where
    the drone was at the end of every step."""
    write_scene(folder, scanner)
    world = World(client, "scene.jsonc", 0, str(folder))
    drone = Drone(client, world, "Drone1")
    scans, poses = [], []
    client.subscribe(drone.sensors["Laser"]["lidar"], lambda _, scan: scans.append(scan))
    client.subscribe(drone.robot_info["actual_pose"], lambda _, pose: poses.append(pose))
    drone.enable_api_control()
    drone.arm()

    async def move():
        moving = await drone.move_on_path_async(
            world.get_world_info()["route"], 5.0, yaw_is_rate=True, yaw=1.5)
        for _ in range(int(10 * seconds)):
            world.step(99_000_000)
        drone.cancel_last_task()
        await moving

    asyncio.run(move())
    end = world.get_sim_time()
    for _ in range(200):  # the last messages may still be on their way
        if poses and poses[-1]["time_stamp"] >= end - 3_000_000:
            break
        time.sleep(0.01)
    return world, scans, poses


def place_points(scan, poses):
    """Where the points are in the world, and where the drone was when it measured each one"""
    times = np.array([pose["time_stamp"] for pose in poses]) / 1e9
    places = np.array([[pose["position"][k] for k in "xyz"] for pose in poses])
    turns = np.array([[pose["orientation"][k] for k in "wxyz"] for pose in poses])
    measured = scan["time_stamp"] / 1e9 + np.array(scan["time_cloud"])
    after = np.clip(np.searchsorted(times, measured), 1, len(times) - 1)
    before = after - 1
    share = ((measured - times[before]) / (times[after] - times[before]))[:, None]
    place = (1 - share) * places[before] + share * places[after]
    turn = (1 - share) * turns[before] + share * turns[after]
    turn /= np.linalg.norm(turn, axis=1)[:, None]

    points = np.reshape(scan["point_cloud"], (-1, 3)) - [0, 0, ABOVE]
    w, axis = turn[:, :1], turn[:, 1:]
    points = points + 2 * np.cross(axis, np.cross(axis, points) + w * points)
    return place + points, place


@pytest.mark.runtime
def test_the_points_are_on_the_wall_while_the_drone_flies_and_turns(client, tmp_path):
    world, scans, poses = scan_while_flying(client, tmp_path, 3)
    (wall,) = [thing for thing in world.get_world_info()["things"]
               if thing["name"] == "Brickwall_1"]
    label = (5 + sum(ord(letter) for letter in "brickwall")) % 256  # see segmentation.md

    assert len(scans) == 29
    farthest = 0
    for scan in scans:
        points, places = place_points(scan, poses)
        farthest = max(farthest, np.linalg.norm(places[-1] - places[0]))
        points = points[np.array(scan["segmentation_cloud"]) == label]
        assert len(points) > 100
        assert (points > np.array(wall["min"]) - 0.001).all()
        assert (points < np.array(wall["max"]) + 0.001).all()
        # The others are in the gap
        off = np.minimum(points[:, 0] - wall["min"][0], wall["max"][0] - points[:, 0])
        assert (abs(off) < 0.001).mean() > 0.9
    assert farthest > 0.4  # m, on the way during one scan


@pytest.mark.runtime
def test_scans_come_on_time_and_tell_the_same_number_of_everything(client, tmp_path):
    _, scans, _ = scan_while_flying(
        client, tmp_path, 1, **{"report-no-return-points": True})

    assert [scan["time_stamp"] for scan in scans] == [i * 100_000_000 for i in range(1, 10)]
    for scan in scans:
        labels, intensities = scan["segmentation_cloud"], scan["intensity_cloud"]
        times, channels = np.array(scan["time_cloud"]), scan["laser_index_cloud"]
        assert len(scan["point_cloud"]) == 3 * 32000
        assert len(labels) == len(intensities) == len(times) == len(channels) == 32000
        assert times[0] == pytest.approx(-0.1, abs=1e-6) and times[-1] < 0
        assert (np.diff(times) >= 0).all()
        assert channels[:33] == [*range(32), 0]
        seen = np.array(labels) >= 0
        assert 0.5 < seen.mean() < 1
        assert not np.reshape(scan["point_cloud"], (-1, 3))[~seen].any()
        assert (np.array(intensities) > 0).tolist() == seen.tolist()


@pytest.mark.runtime
def test_the_same_flight_gives_the_same_scans_with_the_same_errors(client, tmp_path):
    def get_clouds(seed):
        _, scans, _ = scan_while_flying(client, tmp_path, 0.6, **{
            "range-at-10-percent": 40, "range-noise-sigma": 0.01,
            "range-noise-sigma-max": 0.05, "angle-noise-sigma-deg": 0.1,
            "noise-seed": seed})
        return [scan["point_cloud"] for scan in scans]

    clouds = get_clouds(1)
    assert len(clouds) == 5
    assert get_clouds(1) == clouds
    assert get_clouds(2) != clouds
