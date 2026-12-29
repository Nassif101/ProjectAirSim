"""
Copyright (C) 2026 IAMAI CONSULTING CORP -- MIT License.
Tests for sensors that fail on command (see docs/faults.md).
"""
import asyncio
import math
import time
from pathlib import Path
from unittest.mock import MagicMock

import commentjson
import pytest

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import load_scene_config_as_dict

SCENES = str(Path(__file__).parents[2] / "example_user_scripts" / "sim_config")
STEP = 3_000_000  # ns
DOWN = {"type": "distance-sensor", "report-frequency": 50, "max-distance": 40,
        "origin": {"xyz": "0 0 0.1", "rpy-deg": "0 -90 0"}}
FLOW = {"type": "optical-flow", "report-frequency": 50, "origin": DOWN["origin"]}
SENSORS = {
    "Imu": {"type": "imu"}, "Gps": {"type": "gps"}, "Barometer": {"type": "barometer"},
    "Magnetometer": {"type": "magnetometer"}, "Airspeed": {"type": "airspeed"},
    "Battery": {"type": "battery", "battery-mode": "simple-discharge-mode",
                "total-battery-capacity": 100, "battery-capacity-on-start": 100,
                "battery-drain-rate-on-start": 1},
    "Down": DOWN, "Flow": FLOW,
    "Laser": {"type": "lidar", "lidar-type": "generic_cylindrical", "range": 100,
              "number-of-channels": 16, "points-per-second": 16000,
              "report-frequency": 20, "horizontal-rotation-frequency": 20,
              "horizontal-fov-start-deg": 0, "horizontal-fov-end-deg": 360,
              "vertical-fov-upper-deg": 0, "vertical-fov-lower-deg": -45,
              "origin": {"xyz": "0 0 -0.4", "rpy-deg": "0 0 0"}}}


@pytest.mark.offline
def test_asks_the_simulator_for_the_fault():
    client, world = MagicMock(), MagicMock()
    world.parent_topic = "/Sim/TestScene"
    world.get_configuration.return_value = {
        "actors": [{"name": "Drone1", "robot-config": {}}]}
    drone = Drone(client, world, "Drone1")

    for arguments, seconds, drift in [
            (["Gps", "drift", 5, [1, 0.5]], 5.0, [1.0, 0.5]), (["Gps", "stop"], 0.0, [])]:
        assert drone.set_sensor_fault(*arguments) is client.request.return_value
        params = client.request.call_args.args[0].pop("params")
        assert client.request.call_args.args[0] == {
            "method": "/Sim/TestScene/robots/Drone1/sensors/Gps/SetFault", "version": 1.0}
        assert params == {"fault": arguments[1], "seconds": seconds, "drift": drift}
        # The simulator does not take whole numbers for them
        assert all(isinstance(number, float) for number in [params["seconds"], *drift])


@pytest.fixture
def client():
    client = ProjectAirSimClient()
    client.connect()
    yield client
    client.disconnect()


class Flight:
    """A drone that flies up and forward, and what its sensors tell on the way"""

    def __init__(self, client, folder, sensors):
        scene, _ = load_scene_config_as_dict("scene_gap.jsonc", SCENES)
        robot = scene["actors"][0]["robot-config"]
        given = {sensor["type"]: sensor for sensor in robot["sensors"]}
        robot["sensors"] = [
            {**given.get(settings["type"], {}), "id": name, "enabled": True,
             "parent-link": "Frame", **settings} for name, settings in sensors.items()]
        scene["actors"][0]["robot-config"] = "robot.jsonc"
        scene["world"].update({"people": 0, "other-drones": 0})
        scene["clock"] = {"type": "steppable", "step-ns": STEP, "real-time-update-rate": 0,
                          "pause-on-start": True}
        (folder / "robot.jsonc").write_text(commentjson.dumps(robot))
        (folder / "scene.jsonc").write_text(commentjson.dumps(scene))

        self.world = World(client, "scene.jsonc", 0, str(folder))
        self.drone = Drone(client, self.world, "Drone1")
        self.told = {name: [] for name in sensors}
        for name, messages in self.told.items():
            (topic,) = self.drone.sensors[name].values()
            client.subscribe(topic, lambda _, message, to=messages: to.append(message))
        self.drone.enable_api_control()
        self.drone.arm()

    def fly(self, *parts):
        """Every part is a time in seconds, or something to do on the way"""
        async def move():
            moving = await self.drone.move_by_velocity_async(2, 0, -2, 60)
            for part in parts:
                if callable(part):
                    part()
                    continue
                for _ in range(round(part / 0.03)):
                    self.world.step(10 * STEP)
            self.drone.cancel_last_task()
            await moving

        asyncio.run(move())
        time.sleep(0.3)  # the last messages may still be on their way

    def get_told(self, name, start, end):
        """What this sensor told from a time to another, in seconds"""
        return [message for message in self.told[name]
                if start * 1e9 <= message["time_stamp"] < end * 1e9]


def get_values(message):
    return {name: value for name, value in message.items()
            if name not in ("time_stamp", "time_utc_millis")}


@pytest.mark.runtime
def test_every_sensor_stops_and_freezes_for_a_while(client, tmp_path):
    flight = Flight(client, tmp_path, SENSORS)

    def set_all(fault):
        for name in SENSORS:
            assert flight.drone.set_sensor_fault(name, fault, seconds=0.3) is True

    flight.fly(0.6, lambda: set_all("stop"), 0.6, lambda: set_all("freeze"), 0.6)

    # Each fault starts with the step after it was set
    stop, freeze = 0.6015, 1.2015
    for name in SENSORS:
        before = flight.get_told(name, 0, stop)
        assert before, name
        assert not flight.get_told(name, stop, stop + 0.3), name
        between = flight.get_told(name, stop + 0.3, freeze)
        assert between, name

        frozen = flight.get_told(name, freeze, freeze + 0.3)
        assert len(frozen) > 3, name
        for message in frozen:
            assert get_values(message) == get_values(between[-1]), name
        after = flight.get_told(name, freeze + 0.3, 2)
        assert after and get_values(after[0]) != get_values(frozen[0]), name


@pytest.mark.runtime
def test_readings_run_away_from_the_truth(client, tmp_path):
    right = {"Gps": SENSORS["Gps"], "Down": DOWN, "Flow": FLOW, "Barometer": {
        **SENSORS["Barometer"], "pressure-factor-sigma": 0, "uncorrelated-noise-sigma": 0}}
    flight = Flight(client, tmp_path, {
        **right, **{f"Wrong{name}": sensor for name, sensor in right.items()}})

    def set_all(fault, *drifts):
        for name, drift in zip(right, drifts or [None] * len(right)):
            assert flight.drone.set_sensor_fault(f"Wrong{name}", fault, 0, drift) is True

    flight.fly(0.6, lambda: set_all("drift", [3, -2, 1], [1.5], [2, -1], [0.5]), 0.9,
               lambda: set_all("none"), 0.3)

    metres = math.radians(1) * 6378137
    errors = {
        "Gps": lambda right, wrong: [
            (wrong["latitude"] - right["latitude"]) * metres,
            (wrong["longitude"] - right["longitude"]) * metres
            * math.cos(math.radians(right["latitude"])),
            right["altitude"] - wrong["altitude"]],
        "Barometer": lambda right, wrong: [wrong["altitude"] - right["altitude"]],
        "Down": lambda right, wrong: [wrong["current_distance"] - right["current_distance"]],
        "Flow": lambda right, wrong: [
            (wrong[name] - right[name]) / right["integration_time"]
            for name in ("flow_x", "flow_y")]}
    drifts = {"Gps": [3, -2, 1], "Barometer": [0.5], "Down": [1.5], "Flow": [2, -1]}
    for name in right:
        truth = {message["time_stamp"]: message for message in flight.told[name]}
        assert truth
        for message in flight.told[f"Wrong{name}"]:
            seconds = message["time_stamp"] * 1e-9
            drifted = seconds - 0.603 if 0.602 < seconds < 1.501 else 0
            assert errors[name](truth[message["time_stamp"]], message) == pytest.approx(
                [drift * drifted for drift in drifts[name]], abs=0.02), (name, seconds)


@pytest.mark.runtime
def test_a_blocked_tube_follows_the_height(client, tmp_path):
    quiet = {"pressure-factor-sigma": 0, "uncorrelated-noise-sigma": 0}
    airspeed = {"type": "airspeed", **quiet}
    flight = Flight(client, tmp_path, {
        "Right": airspeed, "Blocked": airspeed, "Barometer": {"type": "barometer", **quiet},
        "Off": {**airspeed, "scale-factor": 0.9, "pressure-offset": -5}})
    flight.fly(0.9, lambda: flight.drone.set_sensor_fault("Blocked", "block", 0.9), 1.5)

    # Without the few steps of which a message has got lost
    told = [{message["time_stamp"]: message[value] for message in flight.told[name]}
            for name, value in [("Right", "diff_pressure"), ("Blocked", "diff_pressure"),
                                ("Off", "diff_pressure"), ("Barometer", "pressure")]]
    steps = {when: [values[when] for values in told]
             for when in sorted(set.intersection(*map(set, told)))}
    before = [step for when, step in steps.items() if when < 0.902e9]
    during = [step for when, step in steps.items() if 0.902e9 < when < 1.801e9]
    after = [step for when, step in steps.items() if when > 1.801e9]
    assert min(len(before), len(during), len(after)) > 100

    assert all(blocked == right for right, blocked, _, _ in before + after)
    # The air in the tube stays the same, while the drone climbs and gets faster
    right, _, _, around = before[-1]
    in_tube = [blocked + around for _, blocked, _, around in during]
    assert in_tube == pytest.approx([right + around] * len(in_tube), abs=0.3)
    assert max(in_tube) - min(in_tube) < 0.05
    right, blocked, _, _ = during[-1]
    assert blocked > right + 5
    assert [off for _, _, off, _ in steps.values()] == pytest.approx(
        [0.81 * right - 5 for right, _, _, _ in steps.values()], abs=0.01)


@pytest.mark.runtime
@pytest.mark.parametrize("name, arguments, reason", [
    ("Gps", ("explode",), "'explode'"), ("Gps", ("stop", -1), "cannot last -1"),
    ("Gps", ("drift",), "needs 1 to 3 numbers"), ("Gps", ("stop", 0, [1]), "Only the fault"),
    ("Barometer", ("drift", 0, [1, 2]), "needs 1 to 1 numbers"),
    ("Battery", ("drift", 0, [1]), "cannot drift"),
    ("Barometer", ("block",), "Only the tube of an airspeed sensor")])
def test_faults_that_make_no_sense_are_refused(name, arguments, reason, client, tmp_path):
    flight = Flight(client, tmp_path, {name: SENSORS[name]})
    with pytest.raises(RuntimeError, match=reason):
        flight.drone.set_sensor_fault(name, *arguments)
    flight.fly(0.3)
    assert flight.get_told(name, 0.1, 0.4)
