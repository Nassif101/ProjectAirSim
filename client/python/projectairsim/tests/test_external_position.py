"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for drones that get their position from another program
(see "Flying without GPS" in docs/controllers/simple_flight.md).
"""
import asyncio
import random
from pathlib import Path
from unittest.mock import MagicMock

import commentjson
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
STEP = 3_000_000  # ns
SEES_EVERY = 33  # steps


@pytest.mark.offline
def test_sends_what_the_program_knows():
    client, world = MagicMock(), MagicMock()
    world.parent_topic = "/Sim/TestScene"
    world.get_configuration.return_value = {
        "actors": [{"name": "Drone1", "robot-config": {}}]}
    drone = Drone(client, world, "Drone1")

    for arguments, params in [
            (([1, 2, -3], 1, 6_000_000, 2, 3),
             {"position": [1.0, 2.0, -3.0], "heading": [1.0], "time_stamp": 6_000_000,
              "position_noise": 2.0, "heading_noise": 3.0}),
            (([1, 2],),
             {"position": [1.0, 2.0], "heading": [], "time_stamp": -1,
              "position_noise": 0.1, "heading_noise": 0.1})]:
        assert drone.send_external_position(*arguments) is client.request.return_value
        request = client.request.call_args.args[0]
        assert request == {
            "method": "/Sim/TestScene/robots/Drone1/SendExternalPosition",
            "params": params, "version": 1.0}
        # The simulator does not take whole numbers for them
        sent = request["params"]
        assert all(isinstance(number, float) for number in [
            *sent["position"], *sent["heading"], sent["position_noise"],
            sent["heading_noise"]])


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


class Room:
    """A drone without GPS in a room, and a program that sees where it is"""

    def __init__(self, client, folder, **settings):
        scene, _ = load_scene_config_as_dict("scene_rooms.jsonc", SCENES)
        robot = scene["actors"][0]["robot-config"]
        robot["sensors"] = [
            {**sensor, "enabled": True} for sensor in robot["sensors"]
            if sensor["type"] in ("imu", "barometer")]
        # As good as a real one
        robot["sensors"][-1].update({"pressure-factor-sigma": 1e-4,
                                     "uncorrelated-noise-sigma": 1.2})
        robot["controller"]["simple-flight-api-settings"].update(
            {"fly-on-sensors": True, "position-source": "external", **settings})
        scene["actors"][0]["robot-config"] = "robot.jsonc"
        scene["clock"] = {"type": "steppable", "step-ns": STEP, "real-time-update-rate": 0,
                          "pause-on-start": True}
        (folder / "robot.jsonc").write_text(commentjson.dumps(robot))
        (folder / "scene.jsonc").write_text(commentjson.dumps(scene))
        self.world = World(client, "scene.jsonc", 0, str(folder))
        self.drone = Drone(client, self.world, "Drone1")
        self.random = random.Random(1)
        self.last = None  # what the program has seen last
        self.knows_height = True
        self.off = 0.0  # so much too far to the north, in m

    def get_place(self):
        pose = self.drone.get_ground_truth_kinematics()["pose"]
        return [pose["position"][axis] for axis in "xyz"]

    def go_on(self, seconds):
        """The program needs 0.1 s to find out where the drone is"""
        places = []
        for _ in range(round(seconds * 1e9 / (SEES_EVERY * STEP))):
            if self.last is not None:
                time, (north, east, down) = self.last
                place = [number + self.random.gauss(0, 0.03)
                         for number in (north + self.off, east, down)]
                assert self.drone.send_external_position(
                    place if self.knows_height else place[:2],
                    self.random.gauss(0, 0.02), time, 0.03, 0.02) is True
            places.append(self.get_place())
            self.last = self.world.get_sim_time(), places[-1]
            self.world.step(SEES_EVERY * STEP)
        return places


@pytest.mark.runtime
@pytest.mark.parametrize("knows_height", [True, False])
def test_a_drone_holds_its_place_in_a_room(client, tmp_path, knows_height):
    room = Room(client, tmp_path)
    room.knows_height = knows_height
    drone = room.drone

    async def fly():
        room.go_on(0.1)
        assert not drone.get_ready_state()["ready_val"]
        room.go_on(1)
        assert drone.get_ready_state()["ready_val"]
        drone.enable_api_control()
        drone.arm()
        start = room.get_place()
        up = await drone.move_to_position_async(start[0], start[1], start[2] - 1, 0.5)
        room.go_on(5)
        for north, east, down in room.go_on(20):
            assert [north, east] == pytest.approx(start[:2], abs=0.15)
            # The barometer is not that good
            assert down == pytest.approx(start[2] - 1, abs=0.1 if knows_height else 0.5)

        # It believes the program, also if that is wrong
        room.off = 0.5
        room.go_on(8)
        for north, east, _ in room.go_on(2):
            assert [north + 0.5, east] == pytest.approx(start[:2], abs=0.15)
        drone.cancel_last_task()
        await up

    asyncio.run(fly())


@pytest.mark.runtime
def test_tells_what_is_wrong_with_a_position(client, tmp_path):
    room = Room(client, tmp_path)
    room.world.step(5 * STEP)
    now = room.world.get_sim_time()
    assert room.drone.send_external_position([0, 0], 0, now) is True
    with pytest.raises(RuntimeError, match="simulated time is only"):
        room.drone.send_external_position([0, 0], 0, now + 1)
    with pytest.raises(RuntimeError, match="2 or 3 numbers"):
        room.drone.send_external_position([0], 0, now)
    room.world.step(400 * STEP)
    assert room.drone.send_external_position([0, 0], 0, now) is False

    room = Room(client, tmp_path, **{"fly-on-sensors": False, "position-source": "gps"})
    with pytest.raises(RuntimeError, match="'position-source' is 'external'"):
        room.drone.send_external_position([0, 0])
