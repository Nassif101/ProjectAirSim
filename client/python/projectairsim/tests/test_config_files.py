import json
from pathlib import Path

import pytest

from projectairsim.utils import load_scene_config_as_dict

pytestmark = pytest.mark.offline

SAMPLES = Path(__file__).parent / "sim_config"


def _load(folder, robot_files):
    scene = {
        "id": "Scene",
        "actors": [
            {
                "type": "robot",
                "name": "Drone1",
                "origin": {"xyz": "0 0 0", "rpy": "0 0 0"},
                "robot-config": robot_files,
            }
        ],
    }
    (folder / "scene.jsonc").write_text(json.dumps(scene))
    config, _ = load_scene_config_as_dict("scene.jsonc", f"{folder}/")
    return config["actors"][0]["robot-config"]


def test_a_later_file_changes_a_sensor(tmp_path):
    sample = str(SAMPLES / "robot_test_quadrotor_fastphysics_sensors.jsonc")
    changes = {
        "sensors": [
            {"id": "GPS", "enabled": False},
            {"id": "GPS2", "type": "gps", "enabled": True, "parent-link": "Frame"},
        ]
    }
    (tmp_path / "changes.jsonc").write_text(json.dumps(changes))

    before = _load(tmp_path, sample)["sensors"]
    after = _load(tmp_path, [sample, "changes.jsonc"])["sensors"]

    expected = [
        {**sensor, "enabled": False} if sensor["id"] == "GPS" else sensor
        for sensor in before
    ]
    assert expected != before
    assert after == expected + [changes["sensors"][1]]
