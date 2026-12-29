# Generated Worlds

The simulator can make the world to fly in itself. A type, a seed and a difficulty are enough, so a test can run in hundreds of different worlds, and each of them can be made again later: **the same settings always give the same world**.

Everything comes from the shared C++ simulation library: the ground, all things, who moves around in it, and what vehicles hit. It works with the Unity app, which shows the world, and with the runtime without graphics, where drones hit the same trees and walls. Unreal does not show these worlds yet.

## Load one

Add `world` to a [scene config file](config_scene.md):

``` json
"world": {
  "type": "rooms",
  "seed": 7,
  "difficulty": 0.5
}
```

There is a ready-made scene for each type, for example `scene_rooms.jsonc`. Python programs can replace the settings without another file:

``` python
world = World(client, "scene_rooms.jsonc", world_settings={"seed": 8, "difficulty": 1.0})
info = world.get_world_info()
```

`client/python/example_user_scripts/fly_generated_world.py` loads a world, flies along its route and lists what the drone has touched.  `fly_without_gps.py` flies through a building and only knows where it is from the scans of its laser scanner.

## Settings of all worlds

| Parameter | Value | Description |
| --------- | ----- | ----------- |
| `type` | string | `forest`, `gap`, `rooms`, `warehouse`, `field` or `countryside`, see below. |
| `seed` | integer | (Optional) Another world for each number. Defaults to 0. |
| `difficulty` | float | (Optional) From 0 (easy) to 1 (hard). Defaults to 0.5. It chooses all settings that are not there, between the easy and the hard value in the tables below. |
| `people` | integer | (Optional) How many people walk around, up to 50. |
| `people-speed` | float | (Optional) How fast they walk, in m/s. From 0.8 (easy) to 1.6 (hard). |
| `other-drones` | integer | (Optional) How many other drones fly around, up to 50. |
| `other-drones-speed` | float | (Optional) How fast they fly, in m/s. From 1 (easy) to 3 (hard). |

The start is at 0 0 0, on the ground. The goal is at the other end of the world: to the north of the start or, in `rooms`, where the corridor ends.

A setting that a type does not know is an error. The message lists the ones that it knows. If there is not enough room for something, for example for 50 cars on a short road, the world takes what fits and [says so](#what-the-simulator-tells-about-a-world).

### Where robots start

Robots start at the `origin` that they have in the scene config file. The world makes room for them:

- Nothing grows or stands there, and nobody walks through.
- The ground is flat around all robots that start up to 25 m from 0 0 0.
- In `rooms`, the first room is large enough for robots that start up to 5 m from 0 0 0.

So the same seed can give another world if robots start somewhere else, or if there is one more of them. Keep that the same too if you want to compare results.

Walls and racks do not make room. If a robot would start in one of them, outside of a building or below the ground, the scene does not load, and the error names the robot and the thing.

Robots with wheels only roll on [flat ground](physics/fast-physics.md#in-unreal-and-for-robots-with-wheels). `gap`, `rooms` and `warehouse` are flat, and the others are if their `hill-height` is 0.

## Types

Each table has the value for difficulty 0 and for difficulty 1, and the limits for a value of your own.

### `forest`

Conifers and broadleaf trees on hilly ground, with bushes, rocks, logs and stumps.

![A forest with a person and another drone](images/worlds/forest.jpg)

| Parameter | Easy | Hard | Limits | Description |
| --------- | ---- | ---- | ------ | ----------- |
| `tree-spacing` | 7 | 5 | 2.5 to 100 | From one tree to the next, in m. |
| `hill-height` | 2 | 6 | 0 to 30 | In m. |
| `undergrowth` | 0.5 | 1.5 | 0 to 5 | How many bushes, rocks and logs there are. |
| `length`, `width` | 60 | 60 | 20 to 300 | To the north and from west to east, in m. |
| `people` | 0 | 3 | | |
| `other-drones` | 0 | 3 | | |

### `gap`

Walls with a gap that a drone has to fly through.

![A brick wall with a tilted gap](images/worlds/gap.jpg)

| Parameter | Easy | Hard | Limits | Description |
| --------- | ---- | ---- | ------ | ----------- |
| `gap-width` | 2.4 | 1.2 | 0.2 to 10 | In m. The sample quadrotor is almost 1 m wide. |
| `gap-height` | 2 | 1.2 | 0.2 to 4 | In m. |
| `gap-angle` | 0 | 25 | 0 to 35 | How far a gap can be tilted, in degrees. |
| `walls` | 1 | 3 | 1 to 20 | One behind the other. |
| `people` | 0 | 2 | | |
| `other-drones` | 0 | 2 | | |

### `rooms`

Furnished rooms on both sides of a corridor that turns. There is no light of the sky, only lamps, and `set_time_of_day` changes nothing. Drones hit window panes. Cameras and lasers look through them, also in pictures of distances and labels.

![A corridor with a person, beside a dark room](images/worlds/rooms.jpg)

| Parameter | Easy | Hard | Limits | Description |
| --------- | ---- | ---- | ------ | ----------- |
| `corridor-width` | 2.4 | 1.5 | 0.8 to 5 | In m, and at least 0.2 m more than `door-width`. Corridors can be up to 5 cm wider. |
| `door-width` | 1.4 | 1.2 | 0.6 to 3 | In m. |
| `turns` | 1 | 6 | 0 to 12 | Of the corridor. |
| `clutter` | 0.4 | 1 | 0 to 1 | How much furniture there is. |
| `dark-rooms` | 0 | 0.4 | 0 to 1 | The share of the rooms without light. |
| `people` | 0 | 4 | | |
| `other-drones` | 0 | 1 | | |

### `warehouse`

A hall with long racks, pallets and boxes, lamps at the ceiling and forklifts. It is indoors like `rooms`.

![A hall with racks, a person and a forklift](images/worlds/warehouse.jpg)

| Parameter | Easy | Hard | Limits | Description |
| --------- | ---- | ---- | ------ | ----------- |
| `aisle-width` | 3.2 | 1.8 | 1.2 to 10 | Between two racks, in m. |
| `clutter` | 0.3 | 1 | 0 to 1 | How full the hall is. |
| `length`, `width` | 47, 26 | 47, 26 | 30 to 100, 8 to 100 | Of the hall, in m. It gets the nearest size that has whole racks and at least two aisles. Unity needs about 20 s to load the largest one, because it works out the light from all lamps. |
| `forklifts` | 0 | 2 | up to 50 | |
| `forklifts-speed` | 1 | 2.5 | 0.1 to 6 | In m/s. |
| `people` | 0 | 3 | | |
| `other-drones` | 0 | 1 | | |

### `field`

Farmland for a survey from above: fields, meadows, farms along a road, a power line, fences and trees on hilly ground.

![Farms and fields inside a ring road with cars](images/worlds/field.jpg)

| Parameter | Easy | Hard | Limits | Description |
| --------- | ---- | ---- | ------ | ----------- |
| `hill-height` | 3 | 12 | 0 to 40 | In m. |
| `buildings` | 4 | 14 | up to 60 | Houses, barns, garages and silos. |
| `trees` | 10 | 30 | 0 to 200 | For each hectare. |
| `length`, `width` | 200 | 200 | 80 to 600 | In m. |
| `vehicles` | 0 | 3 | up to 50 | Cars and vans on the road. |
| `vehicles-speed` | 5 | 12 | 0.5 to 30 | In m/s. |
| `people` | 0 | 3 | | |
| `other-drones` | 0 | 3 | | |

### `countryside`

A large area with a landing strip, for example for drones with wings. The strip begins 20 m to the south of the start and goes to the north. The ground at the strip and in front of both ends is flat, and only the trees behind its northern end are in the way. Around it are hills, woods, fields, farms, a road and a power line.

![A landing strip with a hangar between fields](images/worlds/countryside.jpg)

| Parameter | Easy | Hard | Limits | Description |
| --------- | ---- | ---- | ------ | ----------- |
| `strip-length` | 300 | 120 | 60 to 0.4 × `length` | In m. |
| `strip-width` | 12 | 12 | 4 to 40 | In m. |
| `end-tree-height` | 4 | 18 | 0 to 30 | Of the trees 60 m behind the northern end, in m. 0 for none. |
| `hill-height` | 10 | 25 | 0 to 60 | In m. |
| `woods` | 0.03 | 0.08 | 0 to 0.5 | Their share of the land. |
| `trees` | 2 | 4 | 0 to 50 | For each hectare outside of the woods. |
| `buildings` | 10 | 20 | up to 60 | In groups of about four. |
| `length`, `width` | 2000 | 2000 | 1200 to 3000 | In m. |
| `vehicles` | 0 | 3 | up to 50 | Cars and vans on the road. |
| `vehicles-speed` | 5 | 12 | 0.5 to 30 | In m/s. |
| `people` | 0 | 3 | | They walk near the start and cross the strip. |
| `other-drones` | 0 | 3 | | |

## People, vehicles and other drones

They go around on closed paths that the seed decides, at the same time and place in every run. They do not see anybody and do not stop: if a robot is in the way, they hit it and push it. Nobody can push them.

The way of each person, forklift and other drone begins somewhere on the route from the start to the goal, so a drone meets them. There is only room for a few of them in narrow worlds, for example for two or three forklifts in a warehouse.

They are [environment actors](config_scene.md#environment-actor-settings) with names such as `Person1`, `OtherDrone1` and `Forklift1`. Cars and vans are counted together: `Car1`, `Van2`, `Car3`. So a client can ask where they are, or send them somewhere else:

``` python
person = EnvActor(client, world, "Person1")
client.subscribe(person.actor_info["actual_kinematics"], callback)
```

Everything else stays where it is, and a client cannot remove it. In Unity it can add objects with `spawn_object`, as in every scene.

## What the simulator tells about a world

`world.get_world_info()` returns a dictionary. All places are in m, north, east and down.

| Key | Description |
| --- | ----------- |
| `type`, `seed`, `settings` | All settings that were used, also those that the difficulty has chosen. |
| `start`, `goal`, `area` | Where to fly from and to, and the space for it. |
| `route` | A short way from the start to the goal, as a list of places. Nothing that stands still is between one place and the next. |
| `things` | The name, the place and the size (`min`, `max`) of everything that stands still. With the name you can find out [in which color](sensors/segmentation.md#ids-in-unity-and-without-graphics) a segmentation image shows it. |
| `movers` | Who moves: name, place at the start, speed, length of the path, how long one round takes, and the box that it never leaves (`min`, `max`). |
| `is-indoors` | Is true for `rooms` and `warehouse`. |
| `measures` | How hard it is to fly there, see below. |
| `remarks` | What is not as the settings ask for, as a list of sentences such as `There is only room for 26 of 50 'vehicles'.` The simulator also writes them into its log. |

### Fly along the route

``` python
await (await drone.move_on_path_async(info["route"], 1.0))
```

The robots of the example scenes use `precise_flight.jsonc`, which switches on [precise control](controllers/simple_flight.md#precise-control). With it the sample quadrotor cuts corners by less than 0.2 m at 1 m/s, and it goes straight through doors. That is good enough for the narrowest ones, where it has little more than 0.1 m of room on each side. Without it a drone cuts the corners by up to 0.8 m and touches the frames of narrow doors.

The faster a drone is, the farther it gets from the route: at 10 m/s up to 7 m in a sharp corner. In `countryside`, where the route is about 1.5 km long, that is still safe, because it stays 10 m away from everything where it can.

A drone that only follows the route sees nobody. In the narrow worlds, people and other drones sometimes push it behind a wall, and it does not find back by itself. `move_on_path_async` has a time limit for that, `timeout_sec`.

### Measures

The measures tell how hard a world is for a drone of the size of the largest robot in the scene. With them, results from different worlds can be compared, also from different types.

| Key | Description |
| --- | ----------- |
| `drone-size` | The width of the largest robot, seen from above, in m. It is 1 if no robot has propellers. |
| `free-distance` | How far a drone of this size gets on average, if it starts anywhere and flies straight on in any direction, in m. |
| `traversability` | The same, in sizes of the drone. |
| `narrowest-gap` | The narrowest place on the widest way from the start to the goal, in m. Where there is a lot of room, the map does not look farther than some meters, and this is the largest gap that it can tell. |
| `relative-gap-size` | The same, in sizes of the drone. |
| `route-length` | The length of `route`, up and down included, in m. |

The measures are those of [AvoidBench](https://arxiv.org/abs/2301.07430). The trees of the forest grow at random places like those of [Loquercio et al.](https://arxiv.org/abs/2110.05113)
