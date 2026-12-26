# JSBSim Physics

Project AirSim integrates JSBSim for fixed-wing and multirotor dynamics.

## Getting Started

JSBSim examples live under `client/python/example_user_scripts/jsbsim/` and are grouped by airframe:

| Path | Purpose |
| ---- | ------- |
| `cessna_310/` | Cessna 310 example script and sim configs |
| `x8_skywalker/` | Skywalker X8 scripts, tests, and sim configs |
| `rascal110/` | Rascal 110 fixed-wing example with PX4 SITL |
| `quadrotor-x/` | Auterion X-configuration quadrotor example with PX4 SITL |

### Prerequisites

1. Complete [Client Setup](../client_setup.md) (Python client installed, virtual environment activated).
2. Launch the Project AirSim simulation server.

## Cessna 310 example

Files:

| Path | Purpose |
| ---- | ------- |
| `cessna_310/hello_c310_jsbsim.py` | Connects, loads the scene, performs a short takeoff/turn/landing demo |
| `cessna_310/sim_config/scene_c310_jsbsim.jsonc` | Scene config for the C310 example |
| `cessna_310/sim_config/robot_c310_jsbsim.jsonc` | Robot config for the C310 example |

Run it from the repository root:

```bash
python client/python/example_user_scripts/jsbsim/cessna_310/hello_c310_jsbsim.py
```

## Skywalker X8 examples

![Skywalker X8 aircraft flying in V formation](../images/PAS_JSBSim_x8_swarm.png)

Files:

| Path | Purpose |
| ---- | ------- |
| `x8_skywalker/hello_x8_jsbsim.py` | Loads the X8 scene, seeds an air launch, and flies a waypoint circuit |
| `x8_skywalker/x8_autopilot.py` | Reusable heading, altitude, airspeed, pitch, and roll controller |
| `x8_skywalker/run_x8_forest_swarm.py` | Runs the X8 swarm example in Forest/MountainVillage |
| `x8_skywalker/test_x8_autopilot.py` | Unit tests for the X8 autopilot helper |
| `x8_skywalker/sim_config/scene_x8_jsbsim.jsonc` | Paused steppable-clock scene for a single X8 |
| `x8_skywalker/sim_config/robot_x8_jsbsim.jsonc` | X8 JSBSim robot config |

Run the single-aircraft example:

```bash
python client/python/example_user_scripts/jsbsim/x8_skywalker/hello_x8_jsbsim.py
```

Optional longer run:

```bash
python client/python/example_user_scripts/jsbsim/x8_skywalker/hello_x8_jsbsim.py --max-sim-time 120
```

The swarm example generates its scene at runtime and reuses the same X8 robot config.

## Rascal 110 with PX4 SITL

The [Rascal 110 example](../../client/python/example_user_scripts/jsbsim/rascal110/)
uses the `Rascal110-JSBSim` flight model and `px4-api` controller.
The normal source build packages the model and its engine/system files under
`SimLibs/jsbsim/models/Rascal110-JSBSim`; keep that directory layout intact.

| Path under `rascal110/` | Purpose |
| ---- | ------- |
| `hello_rascal_px4.py` | Loads the scene and flies a PX4 mission: runway takeoff, one waypoint, and landing |
| `sim_config/scene_rascal110_px4_sitl.jsonc` | Rascal scene configuration |
| `sim_config/robot_rascal110_px4_sitl.jsonc` | JSBSim model paths, actuator mapping, and PX4 settings |

Start the simulation server and PX4 SITL with the `rascal-electric` airframe
(`PX4_SIM_MODEL=rascal-electric`), then run from the repository root:

```bash
pip install pymavlink
python client/python/example_user_scripts/jsbsim/rascal110/hello_rascal_px4.py
```

The script shows the chase camera and flies the plane out to a waypoint and
back to a straight-in landing near the start. Project AirSim's takeoff and land
APIs are written for multirotors, so the script flies the plane through a PX4
mission sent with pymavlink to PX4's ground-station link (UDP 18570 for PX4
instance 0). For PX4 in WSL2, pass `--mavlink udpout:<WSL IP>:18570` and set
`local-host-ip` and `control-ip-address` in the robot config as its comments
describe.
See [PX4 SITL setup](../controllers/px4/px4_sitl.md) for networking and connection settings.

## X-configuration quadrotor with PX4 SITL

The [quadrotor example](../../client/python/example_user_scripts/jsbsim/quadrotor-x/)
uses Auterion's `quadrotor_x` JSBSim model and a `px4-api` controller.
Its `sim_config/robot_quadrotor_x_jsbsim_px4_sitl.jsonc` defines the model paths,
PX4 connection, sensors, and actuator order; the matching scene is
`sim_config/scene_quadrotor_x_jsbsim_px4_sitl.jsonc`.

With the Unreal simulation server and a matching quadrotor PX4 SITL instance
running, execute from the repository root:

```bash
python client/python/example_user_scripts/jsbsim/quadrotor-x/hello_quadrotor_x_jsbsim.py
```

The script displays camera streams, arms, takes off, climbs, and lands.
Preserve the supplied actuator order when adapting the robot configuration.

## Without Unreal Engine and with multiple vehicles

[Project AirSim Runtime](../../samples/projectairsim_runtime/README.md) runs
JSBSim without Unreal Engine and supports multiple robots in one scene.
Give each robot a unique name and, for PX4 SITL, a separate autopilot instance
and connection settings; see [multi-vehicle PX4 setup](../controllers/px4/px4_multi_vehicle.md).
Runtime shares the simulation core and client APIs, but does not render camera,
LiDAR, or radar data or provide Unreal terrain geometry. Use a client workflow
without image displays instead of running the quadrotor camera demo unchanged.

Project AirSim also provides [ArduPilot SITL integration](../controllers/ardupilot.md).
The Rascal and quadrotor examples above use PX4; they do not demonstrate
ArduPilot with these JSBSim models.

## Ground Height Mode

JSBSim robots support two ground height modes through the robot config field
`jsbsim-ground-mode`:

```jsonc
{
  "physics-type": "jsbsim-physics",
  "jsbsim-ground-mode": "constant"
}
```

| Mode | Behavior |
| ---- | -------- |
| `constant` | Default. Uses the terrain/floor height at the initial robot position as one fixed ground height, until a script puts the airplane somewhere else. So the wheels roll on a flat ground, whatever is really there. Falls back to the scene `home-geo-point.altitude` if no terrain sample is available. |
| `terrain` | Asks for the terrain/floor height under every wheel during the simulation. In Unity and in the Project AirSim Runtime also for its slope. |

### Terrain Callback Usage

Project AirSim builds a terrain-elevation callback when JSBSim initializes. The
callback samples the robot's cached terrain elevation first, then the scene
terrain callback, and finally falls back to the scene `home-geo-point.altitude`.
That initial sample is used to set JSBSim's initial terrain elevation before
`RunIC()`. In Unity and in the Project AirSim Runtime there is no such callback.
There the initial height is the one of the first obstacle straight below the
place where the airplane starts, also if that is a roof or a tree, and the home
altitude if nothing is below and the airplane is higher than that. With
`constant` the height is looked up again whenever a script puts the airplane
somewhere else.

After initialization, the callback installed into JSBSim depends on
`jsbsim-ground-mode`:

| Mode | JSBSim callback | Runtime usage |
| ---- | --------------- | ------------- |
| `constant` | `JSBSimConstantGroundCallback` | The Project AirSim terrain callback is sampled at initialization and again whenever a script puts the airplane somewhere else. In between, JSBSim receives the same fixed terrain elevation for every `GetAGLevel()` query. Unreal terrain is not queried again for JSBSim ground height. |
| `terrain` in Unreal | `JSBSimTerrainGroundCallback` | JSBSim calls back during `GetAGLevel()` queries. The callback converts JSBSim latitude/longitude to Project AirSim NED coordinates, samples the scene terrain elevation at that location, and updates JSBSim's terrain elevation before JSBSim computes AGL/contact data. If the sample is invalid, the last valid value is reused, then the home altitude fallback is used. |
| `terrain` in Unity and in the runtime | `JSBSimObstacleGroundCallback` | Looks for the ground among the obstacles that the simulator knows, at the exact place of each wheel. JSBSim gets its height and its slope. Where nothing is below, nothing carries the wheels. |

These callbacks feed JSBSim's internal ground-height calculations, including
height-above-ground and contact-related state.

## Collisions

JSBSim only knows the ground, and only for the wheels and the other contact
points of its model. Everything else is the task of Project AirSim. How it does
that depends on where the simulation runs.

**In Unity and in the Project AirSim Runtime** the simulator looks for contacts
itself in every step, [as for drones](fast-physics.md#collisions):

- As long as the airplane stands or rolls on its wheels, they carry it with the
  springs, dampers and brakes of the JSBSim model.
- The rest of the airplane is solid: the model that you see, the body box of the
  robot configuration, the wing and the contact points of the JSBSim model that
  are not wheels. It stops at walls and lies on the ground after a crash.
- The lowest third of the wheels gives way: a third of the distance from the
  lowest wheel up to the centre of gravity, about 0.4 m for a C172P. What is
  lower than that, like a kerb, does not stop the airplane. With the ground
  height mode `terrain` the wheels climb it, with `constant` they do not notice
  it. Anything higher stops the airplane like a wall. What the model and the body
  box have below the centre of gravity does not count while the wheels are out.
- An airplane that is tilted by more than 60 degrees against the ground does not
  stand on its wheels any more. Then they are as solid as the rest.
- An airplane without wheels, such as the Skywalker X8, lands on its body.

**In Unreal** the host reports what the mesh of the airplane has hit, if its root
link has `collision.enabled` set. What happens then depends on the surface:

- Flat surfaces at the height of JSBSim's ground, and slopes up to 45 degrees
  while JSBSim's own contacts are touching the ground, are left to JSBSim's
  ground reactions.
- Everything else (walls, obstacles, roofs, and the ground itself for models
  without `<ground_reactions>` contacts, such as `x8`) gets an impulse response from
  `CalcNextKinematicsWithCollision()`, using the link's `restitution` and
  `friction` and JSBSim's current mass and inertia. The resulting pose and
  velocities are written back into JSBSim, which continues from them.

When two vehicles with JSBSim or Fast Physics collide there, both get the same impulse
in opposite directions, based on their masses, inertias and velocities at the
contact and on the average of their `restitution` and `friction`
(`ExchangeCollisionImpulse()`). Vehicles with any other physics type are treated
as fixed objects, like obstacles.

## Timestep

JSBSim robots support a configurable internal physics timestep through the
robot config field `jsbsim-dt`, in seconds:

```jsonc
{
  "physics-type": "jsbsim-physics",
  "jsbsim-model": "c310",
  "jsbsim-dt": 0.008333333333333333
}
```

If `jsbsim-dt` is omitted, Project AirSim uses `1/120` s
(`0.008333333333333333`, or 120 Hz).

## Known Issues

1. **Flat ground surface (no mesh following)**
   - In `constant` ground mode, the simulated ground is flat at the terrain/floor height sampled at the initial robot position. The wheels cannot rest at different heights on sloped terrain. There is no mesh-following behavior after initialization. Use `terrain` if the ground is not flat.
   - In `terrain` ground mode, JSBSim samples terrain height at several contact points and has the capacity to respond to irregular ground surfaces.

2. **No airplanes near the poles**
   - The scene `home-geo-point` has to be at least 10 km away from the North and South Pole. Closer to them, speed and attitude of an airplane do not fit its position.

## Reference

Berndt, J. S., Coconnier, B., De Marco, A., & McLeod, S. (2026).
*JSBSim, An Open Source Flight Dynamics Software Library*.
Journal of Open Source Software, 11(126), 11129.
[https://doi.org/10.21105/joss.11129](https://doi.org/10.21105/joss.11129).

---

Copyright (C) IAMAI CONSULTING CORP

MIT License. All rights reserved.
