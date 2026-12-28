# Fast Physics for Drones

Fast Physics calculates rigid body motion for the drone modelled as a cuboid body frame with attached rotors treated as point masses.

Aerodynamic drag is calculated for the cuboid body faces and the cylindrical drag faces of the rotors.

## Collisions

How a drone reacts to a collision depends on who looks for it.

### In Unity and in the Project AirSim Runtime

There the simulator knows what is in the way and looks for contacts itself, in every simulated step. So the result does not depend on how fast the simulation runs.

- **Shape:** The drone is the solid around its model and the discs of its propellers. The runtime has no models, so there the body is a box. Its size is the one that the first link has under `aerodynamics` in the [robot configuration](../config_robot.md) or, if there is none, that of a box with the same `inertia`.
- **Touch:** The drone stops where it first touches something, however fast it is. Weight, thrust, pressure and friction act together from then on. So it stands on a slope, slides along a wall, falls over an edge and turns when it hits something with one side.
- **Settings:** `restitution` and `friction` of the first link's [`collision`](../config_robot.md#collision-settings) say how it bounces and rubs.
- **Reports:** A collision is reported when a touch begins, not in every step of it. It is reported again if the drone has not touched the same thing for 0.2 s or if a script has moved the drone away in between.
- **Start inside something:** A drone that starts in the ground or that a script moves into it is lifted onto it. Out of other things it is pushed the shortest way if it is up to 5 cm deep. Both happen with at most 1 m/s. If it is deeper, nothing pushes it: it falls or flies on in any direction until it is out.
- **Several robots:** They push each other and can stand on each other. Who is heavier moves less. Robots with wheels and robots whose physics is a Simulink model push others too, but nothing pushes them. Small robots that hit each other very fast can overlap by some centimetres for a moment.
- **Others who move:** [Environment actors](../config_scene.md#environment-actor-settings), such as the people in a [generated world](../generated_worlds.md), push robots out of their way and feel nothing.

The [Unity README](../../unity/README.md#your-own-world) tells what counts as an obstacle there. The [runtime](../../samples/projectairsim_runtime/README.md#ground-collision) has a flat ground or a [generated world](../generated_worlds.md).

### In Unreal and for robots with wheels

There the host looks whether the robot's body has hit something: Unreal once for each picture, Unity 50 times per second and the runtime in every simulated step. The simulator then changes the speed of the robot in its next step. Both together have limits:

- The more simulated time lies between two looks, the deeper the robot is already inside.
- Robots with wheels need flat ground. On a hill they soon slide, and engine, brakes and steering do nothing then.
- In Unity, a robot with wheels needs a [visual mesh](../config_robot.md#visual-settings) that Unity has. Without one it falls through everything.
- `friction` works differently, see the [robot configuration](../config_robot.md#collision-settings).

---

Copyright (C) Microsoft Corporation.  
Copyright (C) 2025 IAMAI CONSULTING CORP

MIT License. All rights reserved.