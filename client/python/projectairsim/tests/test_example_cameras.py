"""
Copyright (C) 2026 IAMAI CONSULTING CORP
MIT License.

Do the drones of the example programs take the images that the programs show?
"""

import re
from pathlib import Path

import pytest

from projectairsim.utils import load_scene_config_as_dict

pytestmark = pytest.mark.offline

EXAMPLES = Path(__file__).resolve().parents[2] / "example_user_scripts"
CONFIGS = EXAMPLES / "sim_config"
IMAGES = [  # by image type
    "scene_camera",
    "depth_planar_camera",
    "depth_camera",
    "segmentation_camera",
    "depth_vis_camera",
    "disparity_normalized_camera",
    "surface_normals_camera",
]


def programs_with_images():
    for program in sorted(EXAMPLES.rglob("*.py")):
        text = program.read_text(encoding="utf-8")
        shown = set(re.findall(r'sensors\["(\w+)"\]\["(\w+_camera)"\]', text))
        for scene in sorted(set(re.findall(r'"(scene_\w+\.jsonc)"', text))):
            if shown and (CONFIGS / scene).exists():
                yield pytest.param(scene, shown, id=f"{program.stem}-{scene}")


@pytest.mark.parametrize("scene, shown", programs_with_images())
def test_drones_take_the_images_that_the_program_shows(scene, shown):
    config, _ = load_scene_config_as_dict(scene, str(CONFIGS))
    taken = {
        (sensor["id"], IMAGES[capture["image-type"]])
        for actor in config["actors"]
        for sensor in actor["robot-config"].get("sensors", [])
        if sensor["type"] == "camera"
        for capture in sensor["capture-settings"]
        if capture["capture-enabled"]
    }
    assert shown <= taken
