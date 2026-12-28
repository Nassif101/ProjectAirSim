"""
Copyright (C) 2026 IAMAI CONSULTING CORP
MIT License.

Demonstrates a flight without GPS: the drone goes through a building to the goal, and
only knows where it is from a small SLAM that looks at the scans of its laser scanner.

    python fly_without_gps.py --seed 7 --picture map.png
"""

import argparse
import asyncio
import math

import cv2
import numpy as np

from projectairsim import Drone, ProjectAirSimClient, World
from projectairsim.utils import projectairsim_log, quaternion_to_rpy

SCANNER_HEIGHT = 0.2  # m above the middle of the drone


def turn(points, angle):
    c, s = np.cos(angle), np.sin(angle)
    return points @ np.array([[c, s], [-s, c]])


class LaserMap:
    """A map of the walls that the drone has seen so far, and its place on this map"""

    CELL = 0.1  # m, points that are closer together become one
    REACH = 0.2  # m, what is farther away from the map than this is something new
    FACING = 0.3  # m, a wall that faces another way counts as so much farther away

    def __init__(self):
        self.place = np.zeros(3)  # north and east in m, heading in rad
        self.time = 0
        # Points on the walls, and the direction that the wall faces there
        self.points, self.normals = np.zeros((0, 2)), np.zeros((0, 2))
        self.index = None

    def update(self, seen, velocity, time):
        """Finds the new place

        Args:
            seen: points on walls (n x 2), in m ahead and to the right of the drone
            velocity: about how fast the drone moves, in m/s to the north and east
            time: when it has seen that, in s
        """
        points, normals = self.find_walls(seen)
        if self.index is not None:
            self.place[:2] += np.array(velocity) * (time - self.time)
            self.match(points, normals)
        self.time = time
        self.draw(points, normals)
        return self.place.tolist()

    def find_walls(self, seen):
        # Take the average of the points in each cell
        cells = np.floor(seen / self.CELL).astype(int)
        cells -= cells.min(axis=0)
        _, cell, count = np.unique(
            cells @ [cells[:, 1].max() + 1, 1], return_inverse=True, return_counts=True
        )
        points = np.stack([np.bincount(cell, axis) / count for axis in seen.T], 1)

        # The wall runs along the line through the closest ones, and faces the drone
        close, distances = self.find_closest(self.make_index(points), points, 6)
        around = points[close] - points[close].mean(axis=1, keepdims=True)
        spread = np.einsum("nki,nkj->nij", around, around) / close.shape[1]
        sizes, directions = np.linalg.eigh(spread)
        normals = directions[:, :, 0]
        normals *= -np.sign(np.sum(normals * points, axis=1, keepdims=True))
        is_wall = (sizes[:, 0] < 0.02**2) & (sizes[:, 1] > 0.05**2)
        is_wall &= distances[:, -1] < 1
        return points[is_wall], normals[is_wall]

    def match(self, points, normals):
        """Moves and turns the drone until the walls that it sees lie on those of the
        map (known as ICP, point to line)"""
        for _ in range(15):
            arms = turn(points, self.place[2])
            places = arms + self.place[:2]
            wall, distance = self.find_on_map(places, turn(normals, self.place[2]))
            n, e = self.normals[wall].T
            off = np.sum(self.normals[wall] * (places - self.points[wall]), axis=1)
            # So much moves the point off the wall, when the drone moves and turns
            effect = np.stack([n, e, e * arms[:, 0] - n * arms[:, 1]], 1)
            weight = np.maximum(0, 1 - (distance / self.REACH) ** 2) ** 2
            weighted = effect * weight[:, None]
            change = -np.linalg.solve(
                weighted.T @ effect + 1e-3 * np.eye(3), weighted.T @ off
            )
            self.place += change
            if np.abs(change).max() < 1e-4:
                break

    def draw(self, points, normals):
        """Adds the walls that are not on the map yet"""
        points = turn(points, self.place[2]) + self.place[:2]
        normals = turn(normals, self.place[2])
        if self.index is not None:
            is_new = self.find_on_map(points, normals)[1] > 1.5 * self.CELL
            if is_new.sum() < 20:
                return
            points, normals = points[is_new], normals[is_new]
        self.points = np.vstack([self.points, points])
        self.normals = np.vstack([self.normals, normals])
        self.index = self.make_index(
            np.hstack([self.points, self.FACING * self.normals])
        )

    def find_on_map(self, points, normals):
        wall, distance = self.find_closest(
            self.index, np.hstack([points, self.FACING * normals]), 1
        )
        return wall[:, 0], distance[:, 0]

    @staticmethod
    def make_index(points):
        return cv2.flann_Index(points.astype(np.float32), {"algorithm": 1, "trees": 1})

    @staticmethod
    def find_closest(index, points, count):
        which, squares = index.knnSearch(
            points.astype(np.float32), count, params={"checks": 32}
        )
        return which, np.sqrt(squares)

    def save_picture(self, file_name, path):
        """Draws the walls in black and the path in blue, north is up"""
        scale, border = 30, 1  # pixels per m, and m
        corner = self.points.min(axis=0) - border
        size = np.ceil((self.points.max(axis=0) + border - corner) * scale).astype(int)
        picture = np.full((*size, 3), 255, np.uint8)
        for points, color in ((self.points, (0, 0, 0)), (path, (200, 100, 0))):
            pixels = np.round((np.array(points) - corner) * scale).astype(int)
            for north, east in pixels.tolist():
                cv2.circle(picture, (east, north), 2, color, -1)
        cv2.imwrite(file_name, picture[::-1])


def get_walls(scan, kinematics):
    """What the scanner sees right above the drone, where it is never the floor, as if
    the drone was level and stood still"""
    points = np.array(scan["point_cloud"]).reshape(-1, 3) - [0, 0, SCANNER_HEIGHT]
    q = kinematics["pose"]["orientation"]
    roll, pitch, heading = quaternion_to_rpy(q["w"], q["x"], q["y"], q["z"])
    # Around the axis ahead, and then around the one to the right
    points[:, [1, 2]] = turn(points[:, [1, 2]], roll)
    points[:, [2, 0]] = turn(points[:, [2, 0]], pitch)

    velocity = kinematics["twist"]["linear"]
    ahead = turn(np.array([[velocity["x"], velocity["y"]]]), -heading)
    walls = points[:, :2] + ahead * np.array(scan["time_cloud"])[:, None]
    return walls[(points[:, 2] < -0.05) & (points[:, 2] > -0.45)]


# Async function to wrap async drone commands
async def fly(client, world, route, speed, timeout_sec):
    drone = Drone(client, world, "Drone1")
    laser_map = LaserMap()  # It begins at 0, 0, where the drone stands in this scene
    path, errors, touched = [], [], set()

    def on_scan(_, scan):
        """Tells the drone where it is, while the rest of the program goes on"""
        # What the flight controller believes, not the truth
        kinematics = drone.get_estimated_kinematics()
        velocity = kinematics["twist"]["linear"]
        north, east, heading = laser_map.update(
            get_walls(scan, kinematics),
            [velocity["x"], velocity["y"]],
            scan["time_stamp"] * 1e-9,
        )
        drone.send_external_position(
            [north, east],
            heading,
            scan["time_stamp"],
            position_noise=0.02,
            heading_noise=0.01,
        )
        path.append([north, east])
        truth = scan["pose"]["position"]
        errors.append(math.dist([north, east], [truth["x"], truth["y"]]))

    client.subscribe(drone.sensors["Laser"]["lidar"], on_scan)
    client.subscribe(
        drone.robot_info["collision_info"],
        lambda _, message: touched.add(message["object_name"]),
    )

    # The drone is ready as soon as it knows where it is
    while not drone.get_ready_state()["ready_val"]:
        await asyncio.sleep(0.1)
    drone.enable_api_control()
    drone.arm()

    # The route starts right above the drone
    move_task = await drone.move_to_position_async(*route[0], 1.0)
    await move_task
    touched.clear()  # It stood on the ground
    move_task = await drone.move_on_path_async(route, speed, timeout_sec)
    await move_task

    position = drone.get_ground_truth_kinematics()["pose"]["position"]
    end = [position["x"], position["y"], position["z"]]
    return end, touched, laser_map, path, errors


def main():
    parser = argparse.ArgumentParser(description="Flies through a building without GPS")
    parser.add_argument("--seed", type=int, default=1, help="another building for each")
    parser.add_argument("--difficulty", type=float, default=0.5, help="0 to 1")
    parser.add_argument("--speed", type=float, default=1.0, help="in m/s")
    parser.add_argument("--picture", help="save the map as this file, such as map.png")
    args = parser.parse_args()

    client = ProjectAirSimClient()
    try:
        client.connect()
        world = World(
            client,
            "scene_rooms_without_gps.jsonc",
            delay_after_load_sec=1,
            world_settings={"seed": args.seed, "difficulty": args.difficulty},
        )
        info = world.get_world_info()
        length = info["measures"]["route-length"]
        end, touched, laser_map, path, errors = asyncio.run(
            fly(client, world, info["route"], args.speed, 2 * length / args.speed)
        )
        projectairsim_log().info(
            f"The drone ended {math.dist(end, info['goal']):.2f} m from the goal after "
            f"{length:.0f} m. On the way, it was up to {max(errors):.2f} m away from "
            f"where it believed it was. It touched {', '.join(touched) or 'nothing'}"
        )
        if args.picture:
            laser_map.save_picture(args.picture, path)

    except Exception as err:
        projectairsim_log().error(f"Exception occurred: {err}", exc_info=True)

    finally:
        client.disconnect()


if __name__ == "__main__":
    main()
