"""
Copyright (C) Microsoft Corporation. 
Copyright (C) 2025 IAMAI CONSULTING CORP
MIT License.
Tests to validate errors from jsonschema validation
"""

import json
import os
import time

import commentjson
import pytest
import jsonschema

from pynng import NNGException
from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

@pytest.fixture(scope="module", autouse=True)
def client(request):
    client = ProjectAirSimClient()
    return client


def test_scene_schema(client):
    with pytest.raises(jsonschema.exceptions.ValidationError) as error:
        world = World(client, 'scene_test_schema.jsonc')


def test_robot_required_schema(client):
    with pytest.raises(jsonschema.exceptions.ValidationError) as error:
        world = World(client, 'robot_test_required_schema.jsonc')

def test_robot_type_schema(client):
    with pytest.raises(jsonschema.exceptions.ValidationError) as error:
        world = World(client, 'robot_test_type_schema.jsonc')


def test_load_scene_config_respects_caller_sim_config_path():
    """Regression: sim_config_path provided by the caller must be used verbatim
    for path resolution of scene and robot config files."""
    config_name = "scene_test_drone.jsonc"
    sim_config_path = os.path.join(os.path.dirname(__file__), "sim_config")

    _, filepaths = load_scene_config_as_dict(config_name, sim_config_path)

    assert filepaths[0] == os.path.join(sim_config_path, config_name)
    assert filepaths[1] == [
        os.path.join(sim_config_path, "robot_test_quadrotor_fastphysics.jsonc")
    ]


@pytest.mark.parametrize(
    "settings, is_right",
    [
        ({"precise-control": True}, True),
        ({"precise-control": "yes"}, False),
        ({"fly-on-sensors": True}, True),
        ({"fly-on-sensors": "yes"}, False),
        ({"parameters": {"MC_YAW_P": 0.5}}, True),
        ({"parameters": {"MC_YAW_P": "0.5"}}, False),
    ],
)
def test_simple_flight_settings(tmp_path, settings, is_right):
    def change(robot):
        robot["controller"]["simple-flight-api-settings"].update(settings)

    check_robot(tmp_path, change, is_right)


def check_robot(tmp_path, change, is_right):
    folder = os.path.join(os.path.dirname(__file__), "sim_config")
    scene, robot = "scene_test_drone.jsonc", "robot_test_quadrotor_fastphysics.jsonc"
    with open(os.path.join(folder, scene)) as f:
        (tmp_path / scene).write_text(f.read())
    with open(os.path.join(folder, robot)) as f:
        config = commentjson.load(f)
    change(config)
    (tmp_path / robot).write_text(json.dumps(config))

    if is_right:
        load_scene_config_as_dict(scene, str(tmp_path))
    else:
        with pytest.raises(jsonschema.exceptions.ValidationError):
            load_scene_config_as_dict(scene, str(tmp_path))


@pytest.mark.parametrize(
    "settings, is_right",
    [
        ({}, True),
        ({"lens-fov-degrees": 185}, True),
        ({"image-width": 0}, False),
        ({"camera-matrix": [458, 0, 367, 0]}, False),
        ({"distortion-model": "thin_prism"}, False),
        ({"distortion-coefficients": [0, 0, "0", 0]}, False),
        ({"distortion_coefficients": [0, 0, 0, 0]}, False),  # as ROS spells it
    ],
)
def test_lens_calibration(tmp_path, settings, is_right):
    def change(robot):
        camera = next(s for s in robot["sensors"] if s["type"] == "camera")
        camera["lens-calibration"] = {
            "image-width": 752,
            "image-height": 480,
            "camera-matrix": [458.654, 0, 367.215, 0, 457.296, 248.375, 0, 0, 1],
            "distortion-model": "plumb_bob",
            "distortion-coefficients": [-0.28340811, 0.07395907, 0.00019359, 0.0],
            **settings,
        }

    check_robot(tmp_path, change, is_right)


@pytest.mark.parametrize(
    "settings, is_right",
    [
        ({"vignetting": 0}, True),
        ({"vignetting": 0.99, "chromatic-aberration-intensity": 2.5}, True),
        ({"vignetting": 1}, False),
        ({"vignetting": -0.1}, False),
        ({"chromatic-aberration-intensity": -1}, False),
        ({"exposure-time": 0.005, "readout-time": 0.016, "read-noise": 0}, True),
        ({"auto-exposure-method": 0, "longest-exposure-time": 0.02}, True),
        ({"auto-exposure-method": 2, "auto-exposure-bias": -1.5}, True),
        ({"highest-gain": 1, "full-well": 11000, "read-noise": 2.3}, True),
        ({"exposure-time": 5}, False),  # that would be milliseconds
        ({"exposure-time": -0.001}, False),
        ({"longest-exposure-time": 33}, False),
        ({"readout-time": 16}, False),
        ({"highest-gain": 0.5}, False),
        ({"full-well": -1}, False),
        ({"read-noise": -1}, False),
        ({"motion-blur-amount": 1.5}, False),
        ({"auto-exposure-method": 4}, False),
        ({"auto-exposure-speed": -1}, False),
        ({"auto-exposure-min-brightness": -1}, False),
        ({"auto-exposure-max-brightness": -1}, False),
        ({"auto-exposure-low-percent": -1}, False),
        ({"auto-exposure-high-percent": 101}, False),
    ],
)
def test_capture_settings(tmp_path, settings, is_right):
    def change(robot):
        camera = next(s for s in robot["sensors"] if s["type"] == "camera")
        camera["capture-settings"][0].update(settings)

    check_robot(tmp_path, change, is_right)


pytestmark = pytest.mark.offline
