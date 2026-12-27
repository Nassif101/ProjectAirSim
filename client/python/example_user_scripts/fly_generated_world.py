"""
Copyright (C) 2026 IAMAI CONSULTING CORP
MIT License.

Demonstrates worlds that the simulator makes itself: loads one, tells how hard it is
to fly there, follows its route to the goal and lists what the drone has touched.

    python fly_generated_world.py --type rooms --seed 7 --difficulty 0.8
"""

import argparse
import asyncio
import math

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import projectairsim_log

TYPES = ["forest", "gap", "rooms", "warehouse", "field", "countryside"]


# The faster a drone flies, the farther it gets from its route
def choose_speed(measures):
    if measures["route-length"] > 1000:
        return 10.0
    return 1.0 if measures["narrowest-gap"] < 1.5 else 1.5


# Async function to wrap async drone commands
async def fly(client, world, route, speed, timeout_sec):
    drone = Drone(client, world, "Drone1")

    # Remember everything that the drone touches after it has left the ground
    touched = set()
    is_in_the_air = False

    def on_collision(_, message):
        if is_in_the_air:
            touched.add(message["object_name"])

    client.subscribe(drone.robot_info["collision_info"], on_collision)

    drone.enable_api_control()
    drone.arm()

    # The route starts right above the drone
    move_task = await drone.move_to_position_async(*route[0], 2.0)
    await move_task
    is_in_the_air = True

    # The scene has precise_flight.jsonc in its robot-config, so that the drone stays
    # close to the route. It needs a time limit, because somebody can push it behind a
    # wall, and it does not look for a way back.
    move_task = await drone.move_on_path_async(route, speed, timeout_sec)
    await move_task

    position = drone.get_ground_truth_kinematics()["pose"]["position"]
    return [position["x"], position["y"], position["z"]], touched


def main():
    parser = argparse.ArgumentParser(description="Flies through a generated world")
    parser.add_argument("--type", choices=TYPES, default="forest")
    parser.add_argument("--seed", type=int, default=1, help="another world for each")
    parser.add_argument("--difficulty", type=float, default=0.3, help="0 to 1")
    parser.add_argument("--speed", type=float, help="in m/s")
    args = parser.parse_args()

    client = ProjectAirSimClient()
    try:
        client.connect()

        # The settings replace those of the "world" in the scene file. Every other
        # setting of this type of world can be here too, see docs/generated_worlds.md
        world = World(
            client,
            f"scene_{args.type}.jsonc",
            delay_after_load_sec=1,
            world_settings={"seed": args.seed, "difficulty": args.difficulty},
        )

        info = world.get_world_info()
        measures = info["measures"]
        projectairsim_log().info(f"Settings of this world: {info['settings']}")
        projectairsim_log().info(
            f"It has {len(info['things'])} things, and {len(info['movers'])} people, "
            "vehicles or other drones that move"
        )
        projectairsim_log().info(
            f"The route is {measures['route-length']:.0f} m long. The narrowest gap "
            f"is {measures['narrowest-gap']:.2f} m wide, and without steering the "
            f"drone would get {measures['free-distance']:.1f} m far on average"
        )

        speed = args.speed or choose_speed(measures)
        timeout_sec = 2 * measures["route-length"] / speed
        end, touched = asyncio.run(
            fly(client, world, info["route"], speed, timeout_sec)
        )

        projectairsim_log().info(
            f"The drone ended {math.dist(end, info['goal']):.1f} m from the goal"
        )
        names = ", ".join(sorted(touched)) or "nothing"
        projectairsim_log().info(f"On its way it has touched: {names}")

    # logs exception on the console
    except Exception as err:
        projectairsim_log().error(f"Exception occurred: {err}", exc_info=True)

    finally:
        client.disconnect()


if __name__ == "__main__":
    main()
