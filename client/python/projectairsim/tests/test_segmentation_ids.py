"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for the segmentation IDs without Unreal, where the simulator keeps them for all sensors.
"""
import time
from pathlib import Path

import commentjson
import jsonschema
import numpy as np
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.image_utils import (
    segmentation_color_to_id,
    segmentation_id_to_color,
    segmentation_image_to_ids,
)
from projectairsim.types import Color
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
SCANNER = {
    "id": "Laser", "type": "lidar", "enabled": True, "parent-link": "Frame",
    "lidar-type": "generic_cylindrical", "number-of-channels": 16, "range": 100,
    "points-per-second": 160000, "report-frequency": 10,
    "horizontal-rotation-frequency": 10, "horizontal-fov-start-deg": 0,
    "horizontal-fov-end-deg": 360, "vertical-fov-upper-deg": 15,
    "vertical-fov-lower-deg": -45, "disable-self-hits": True,
    "origin": {"xyz": "0 0 -0.4", "rpy-deg": "0 0 0"}}


@pytest.mark.offline
def test_every_id_has_its_own_color():
    ids = list(range(-1, 65536))
    colors = [segmentation_id_to_color(id) for id in ids]
    assert len(set(colors)) == len(ids)
    assert [segmentation_color_to_id(color) for color in colors] == ids
    # Those that Unity uses, see SegmentationPalette.cs and ColorEncoding.cs
    assert segmentation_id_to_color(0) == Color([55, 181, 57])
    assert segmentation_id_to_color(-1) == Color([0, 36, 0])
    assert segmentation_id_to_color(256) == Color([0, 8, 0])
    assert segmentation_id_to_color(1000) == Color([2, 73, 9])

    for id in (-2, 65536):
        with pytest.raises(ValueError):
            segmentation_id_to_color(id)
    with pytest.raises(KeyError):
        segmentation_color_to_id(Color([1, 2, 3]))


@pytest.mark.offline
def test_an_image_can_be_turned_into_ids():
    ids = np.array([[0, 1, 255], [256, 65535, -1]])
    colors = [[segmentation_id_to_color(id) for id in row] for row in ids]
    image = np.array([[[c.b, c.g, c.r] for c in row] for row in colors], np.uint8)
    assert (segmentation_image_to_ids(image) == ids).all()

    image[0, 1] = [3, 2, 1]  # no color of any ID
    ids[0, 1] = -1
    assert (segmentation_image_to_ids(image) == ids).all()


def write_scene(folder, segmentation, scanner={}, has_world=True):
    """A drone with this scanner in front of a wall with a gap, or on a flat ground"""
    scene, _ = load_scene_config_as_dict("scene_gap.jsonc", SCENES)
    robot = scene["actors"][0]["robot-config"]
    robot["sensors"] = [s for s in robot["sensors"] if s["type"] != "camera"] + [
        {**SCANNER, **scanner}]
    scene["actors"][0]["robot-config"] = "robot.jsonc"
    scene["world"].update({"difficulty": 0, "walls": 2, "people": 2, "other-drones": 1})
    scene["clock"] = {"type": "steppable", "step-ns": 3000000, "real-time-update-rate": 0,
                      "pause-on-start": True}
    scene.pop("segmentation", None)
    if not has_world:
        del scene["world"]
    if segmentation is not None:
        scene["segmentation"] = segmentation
    (folder / "robot.jsonc").write_text(commentjson.dumps(robot))
    (folder / "scene.jsonc").write_text(commentjson.dumps(scene))


@pytest.mark.offline
def test_a_file_with_wrong_settings_is_refused(tmp_path):
    for right in ({"unique-ids": True}, {"initialize-ids": True}, {},
                  {"initialize-ids": True, "ignore-existing": False,
                   "use-owner-name": True, "unique-ids": False}):
        write_scene(tmp_path, right, {"hidden-objects": ["Tree_*", "Person_1"]})
        load_scene_config_as_dict("scene.jsonc", str(tmp_path))
    for segmentation, scanner in (
            ({"unique-ids": "yes"}, {}), ({}, {"hidden-objects": "Tree_*"}),
            ({}, {"hidden-objects": [1]})):
        write_scene(tmp_path, segmentation, scanner)
        with pytest.raises(jsonschema.exceptions.ValidationError):
            load_scene_config_as_dict("scene.jsonc", str(tmp_path))


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


def scan(client, world):
    """Lets the scanner look around once and returns the IDs of what it sees"""
    drone, scans = Drone(client, world, "Drone1"), []
    client.subscribe(drone.sensors["Laser"]["lidar"], lambda _, scan: scans.append(scan))
    world.step(201_000_000)
    for _ in range(200):  # the last message may still be on its way
        if scans and scans[-1]["time_stamp"] + 99_000_000 >= world.get_sim_time():
            break
        time.sleep(0.01)
    client.unsubscribe(drone.sensors["Laser"]["lidar"])
    return set(scans[-1]["segmentation_cloud"]) - {-1}


@pytest.mark.runtime
def test_every_object_can_have_its_own_id(client, tmp_path):
    write_scene(tmp_path, {"unique-ids": True})
    world = World(client, "scene.jsonc", 0, str(tmp_path))
    info = world.get_world_info()
    names = ["Ground"] + [thing["name"] for thing in info["things"]] + [
        mover["name"] for mover in info["movers"]] + ["Drone1"]
    ids = world.get_segmentation_id_map()
    assert ids == {name: i + 1 for i, name in enumerate(names)}

    assert sorted(world.list_objects(".*")) == sorted(names)
    walls = [name for name in names if name.startswith("Brickwall")]
    assert len(walls) >= 2 and sorted(world.list_objects("Brickwall_.*")) == sorted(walls)
    assert world.list_objects("Brickwall") == []
    assert world.get_segmentation_id_by_name("brickwall_1", True) == ids["Brickwall_1"]
    assert world.get_segmentation_id_by_name("Nobody", True) == -1

    # The laser scanner tells the same ones, and notices the changes
    seen = scan(client, world)
    assert seen <= set(ids.values())
    assert {ids["Ground"], ids["Brickwall_1"]} <= seen
    assert world.set_segmentation_id_by_name("brickwall_.*", 1000, True, True)
    assert not world.set_segmentation_id_by_name("brickwall_1", 7, False, True)
    ids = world.get_segmentation_id_map()
    assert {name for name in ids if ids[name] == 1000} == set(walls)
    changed = scan(client, world)
    assert 1000 in changed and changed <= set(ids.values())


@pytest.mark.runtime
def test_the_flat_ground_has_an_id_too(client, tmp_path):
    write_scene(tmp_path, {"unique-ids": True}, has_world=False)
    world = World(client, "scene.jsonc", 0, str(tmp_path))
    ids = world.get_segmentation_id_map()
    assert ids == {"Drone1": 1, "IAMAI_Ground": 2}
    assert scan(client, world) == {ids["IAMAI_Ground"]}


@pytest.mark.runtime
def test_wrong_calls_get_an_answer(client, tmp_path):
    write_scene(tmp_path, {"initialize-ids": True})
    world = World(client, "scene.jsonc", 0, str(tmp_path))
    for call in (lambda: world.set_segmentation_id_by_name("Brick(", 1, True, True),
                 lambda: world.set_segmentation_id_by_name("Ground", 65536, False, True),
                 lambda: world.set_segmentation_id_by_name("Ground", -2, False, True),
                 lambda: world.list_objects("Brick(")):
        with pytest.raises(RuntimeError):
            call()
    letters = 5 + sum(ord(letter) for letter in "ground")
    assert world.get_segmentation_id_by_name("Ground", True) == letters % 256


@pytest.mark.runtime
@pytest.mark.parametrize("segmentation", [
    None, {"initialize-ids": False, "ignore-existing": False, "use-owner-name": True}])
def test_only_chosen_objects_can_have_ids(client, tmp_path, segmentation):
    write_scene(tmp_path, segmentation)
    world = World(client, "scene.jsonc", 0, str(tmp_path))
    assert world.get_segmentation_id_map() == {}
    assert scan(client, world) == set()
    assert world.set_segmentation_id_by_name("Ground", 0, False, True)
    assert world.get_segmentation_id_map() == {"Ground": 0}
    assert scan(client, world) == {0}


@pytest.mark.runtime
def test_a_scanner_does_not_see_hidden_objects(client, tmp_path):
    write_scene(tmp_path, {"unique-ids": True},
                {"hidden-objects": ["Brickwall_*", "Gr*nd"]})
    world = World(client, "scene.jsonc", 0, str(tmp_path))
    ids = world.get_segmentation_id_map()
    seen = {name for name in ids if ids[name] in scan(client, world)}
    assert seen
    assert not {name for name in seen if name.startswith("Brickwall") or name == "Ground"}
