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
    folder = os.path.join(os.path.dirname(__file__), "sim_config")
    scene, robot = "scene_test_drone.jsonc", "robot_test_quadrotor_fastphysics.jsonc"
    with open(os.path.join(folder, scene)) as f:
        (tmp_path / scene).write_text(f.read())
    with open(os.path.join(folder, robot)) as f:
        config = commentjson.load(f)
    config["controller"]["simple-flight-api-settings"].update(settings)
    (tmp_path / robot).write_text(json.dumps(config))

    if is_right:
        load_scene_config_as_dict(scene, str(tmp_path))
    else:
        with pytest.raises(jsonschema.exceptions.ValidationError):
            load_scene_config_as_dict(scene, str(tmp_path))


pytestmark = pytest.mark.offline
