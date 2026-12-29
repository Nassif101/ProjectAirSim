"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for a GPS that hears nothing through walls and roofs (see docs/sensors/gps.md).
"""
from pathlib import Path

import commentjson
import jsonschema
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.types import Pose, Quaternion, Vector3
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
STEP = 3_000_000  # ns


def write_scene(folder, **settings):
    """A drone in a building, whose GPS has these settings"""
    scene, _ = load_scene_config_as_dict("scene_rooms.jsonc", SCENES)
    (folder / "gps.jsonc").write_text(commentjson.dumps({"sensors": [
        {"id": "GPS", "type": "gps", "enabled": True, "update-frequency": 10,
         "eph-final": 0.8, "epv-final": 1.5, **settings}]}))
    scene["actors"][0]["robot-config"] = [
        str(Path(SCENES) / "robot_quadrotor_fastphysics.jsonc"), "gps.jsonc"]
    scene["world"].update({"people": 0, "other-drones": 0})
    scene["clock"] = {"type": "steppable", "step-ns": STEP, "real-time-update-rate": 0,
                      "pause-on-start": True}
    (folder / "scene.jsonc").write_text(commentjson.dumps(scene))


@pytest.mark.offline
def test_the_setting_is_a_switch(tmp_path):
    for value in (True, False):
        write_scene(tmp_path, **{"needs-open-sky": value})
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))
    write_scene(tmp_path, **{"needs-open-sky": 1})
    with pytest.raises(jsonschema.exceptions.ValidationError):
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


@pytest.mark.runtime
def test_a_gps_works_only_outside_of_a_building(client, tmp_path):
    def get_fix(world, drone, height):
        """What the GPS tells after 6 s at this height above the start"""
        for _ in range(20):  # it would fall
            drone.set_pose(Pose({
                "translation": Vector3({"x": north, "y": east, "z": down - height}),
                "rotation": Quaternion({"w": 1, "x": 0, "y": 0, "z": 0}),
                "frame_id": "DEFAULT_ID"}))
            world.step(100 * STEP)
        return drone.get_gps_data("GPS")

    fixes = {}
    for needs_open_sky in (True, False):
        write_scene(tmp_path, **{"needs-open-sky": needs_open_sky})
        world = World(client, "scene.jsonc", 0, str(tmp_path))
        drone = Drone(client, world, "Drone1")
        start = drone.get_ground_truth_pose()["translation"]
        north, east, down = (start[axis] for axis in "xyz")
        fixes[needs_open_sky] = [get_fix(world, drone, height) for height in (0, 40, 0)]

    assert [fix["fix_type"] for fix in fixes[False]] == [3, 3, 3]
    assert [fix["satellites_used"] for fix in fixes[False]] == [15, 15, 15]
    inside, above, inside_again = fixes[True]
    # It may hear some through a window
    assert inside["fix_type"] == 0 and inside["satellites_used"] < 6
    assert above["fix_type"] == 3 and above["satellites_used"] > 20
    assert (above["eph"], above["epv"]) == pytest.approx((0.8, 1.5), rel=0.2)
    assert inside_again["fix_type"] == 0 and inside_again["satellites_used"] < 6
    # It goes on to tell the last place that it knew
    assert inside_again["altitude"] == pytest.approx(above["altitude"], abs=1)
