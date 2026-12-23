"""The commands for the later stages of the flight controller, without a simulator."""

import asyncio
from unittest.mock import AsyncMock, MagicMock

import pytest

from projectairsim import Drone

pytestmark = pytest.mark.offline


def make_drone():
    client = MagicMock()
    client.request_async = AsyncMock(return_value="the task")
    world = MagicMock()
    world.parent_topic = "/Sim/TestScene"
    world.get_configuration.return_value = {
        "actors": [{"name": "Drone1", "robot-config": {}}]
    }
    return Drone(client, world, "Drone1"), client


@pytest.mark.parametrize(
    "method, rpc, names",
    [
        (
            "move_by_roll_pitch_yaw_z_async",
            "MoveByRollPitchYawZ",
            ["roll", "pitch", "yaw", "z"],
        ),
        (
            "move_by_roll_pitch_yaw_throttle_async",
            "MoveByRollPitchYawThrottle",
            ["roll", "pitch", "yaw", "throttle"],
        ),
        (
            "move_by_roll_pitch_yaw_rate_z_async",
            "MoveByRollPitchYawrateZ",
            ["roll", "pitch", "yaw_rate", "z"],
        ),
        (
            "move_by_roll_pitch_yaw_rate_throttle_async",
            "MoveByRollPitchYawrateThrottle",
            ["roll", "pitch", "yaw_rate", "throttle"],
        ),
        (
            "move_by_angle_rates_z_async",
            "MoveByAngleRatesZ",
            ["roll_rate", "pitch_rate", "yaw_rate", "z"],
        ),
        (
            "move_by_angle_rates_throttle_async",
            "MoveByAngleRatesThrottle",
            ["roll_rate", "pitch_rate", "yaw_rate", "throttle"],
        ),
        (
            "move_by_motor_pwms_async",
            "MoveByMotorPWMs",
            [
                "front_right_pwm",
                "rear_left_pwm",
                "front_left_pwm",
                "rear_right_pwm",
            ],
        ),
    ],
)
def test_sends_its_values_in_order(method, rpc, names):
    drone, client = make_drone()

    def callback():
        pass

    values = [0.1, 0.2, 0.3, 0.4]
    task = asyncio.run(getattr(drone, method)(*values, 2.5, callback))

    assert task == "the task"
    client.request_async.assert_awaited_once_with(
        {
            "method": f"/Sim/TestScene/robots/Drone1/{rpc}",
            "params": {**dict(zip(names, values)), "duration": 2.5},
            "version": 1.0,
        },
        callback,
    )
