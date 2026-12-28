# Unity Host Integration

## Status

The Unity integration in this directory is not actively maintained.

The checked-in example project records Unity Editor version `6000.7.1f1` (Unity 6.7).

## Purpose

This code is retained because it demonstrates how the engine-independent
Project AirSim simulation libraries can be hosted by a 3D engine other than
Unreal Engine. It is useful as an architectural reference for evaluating or
developing additional simulation hosts.

## Opt-in native builds

Normal SimLibs builds do **not** compile `sim_unity_wrapper` or stage Unity
plugin dependencies. Add `--unity` to explicitly include those artifacts:

```powershell
# Windows: run from the repository root
.\build.cmd --unity simlibs_release
.\build.cmd --unity simlibs_debug
```

```bash
# Linux/macOS: run from the repository root
./build.sh --unity simlibs_release
./build.sh --unity simlibs_debug
```

The flag can appear before or after the target. It includes the Unity wrapper
and its dependency staging under `unity/BlocksUnity/Assets/Plugins`; shared
SimLibs needed by Runtime and Unreal still build normally without the flag.
It does not build the Unity Editor project or imply supported Unity compatibility.

Each build-script invocation defaults back to Unity disabled, even when reusing
a build directory previously configured with `--unity`. Existing plugin files
are left on disk; disabling Unity prevents new builds/copies, not deletion.

For direct CMake use, the equivalent option is
`-DPROJECTAIRSIM_BUILD_UNITY=ON`. It defaults to `OFF` in a new cache. CMake
remembers explicit options, so pass `-DPROJECTAIRSIM_BUILD_UNITY=OFF` to disable
Unity again when configuring directly. Direct Make/NMake users can pass
`PAS_BUILD_UNITY=ON` (default `OFF`).

## Building the Blocks app

Open `BlocksUnity` in Unity and choose *Project AirSim > Build Blocks*, or run

```bash
unity run unity/BlocksUnity -- \
      -executeMethod UnityProjectAirSim.Editor.BuildBlocks.Build
```

`unity` is Unity's own command line tool.

The app is written to `unity/BlocksUnity/Build`.

## Several apps at the same time

Each app needs its own two ports, which it takes from the command line as the
Unreal version does. The usual ones are 8989 and 8990:

```bash
# macOS
open -n Blocks.app --args -topicsport=9100 -servicesport=9101 -logFile ~/second.log
```

```python
client = ProjectAirSimClient(port_topics=9100, port_services=9101)
```

If a port is already in use, the app writes this into its log and closes. Two
apps without `-logFile` overwrite each other's log. Drones that fly with PX4 or
ArduPilot need ports of their own too, in their robot files.

## Pictures and light

The project draws with Unity's Universal Render Pipeline (URP). All its settings
are made by a script, *Project AirSim > Convert To URP*. Run it again after an
update of Unity or a change of the values in `ConvertToUrp.cs`.

These switches of the app matter for pictures:

| Switch | Effect |
| ------ | ------ |
| `-batchmode` | No window. Cameras work as usual. |
| `-screen-quality light` | For weaker computers: fewer and shorter shadows, rougher edges in the colour picture. Distances, labels and directions stay the same. |
| `-nographics` | No graphics card is needed. Cameras send nothing, everything else works. |

- **Sun and sky:** The scene needs one *Directional Light*, the sun. Only its
  direction and colour count. How bright sun and sky are, the look of the sky
  and the exposure follow from the height of the sun above the horizon. Nothing
  has to be baked. A scene without a sun keeps the light that you give it. If a
  script of yours moves the sun, it has to call `SkyLight.Apply()` afterwards.
- **Time of day:** `set_time_of_day` of the Python client puts the sun where it
  is at that time at the place of the scene. At night only the moon and the
  stars are left, so pictures are dark, as those of a real camera.
- **Rooms:** The light of the sky also reaches the inside of buildings, as URP
  does not calculate what walls keep out. Rooms are therefore too bright.
- **Materials:** Materials for the built-in pipeline show up pink. Convert those
  of your own world with *Window > Rendering > Render Pipeline Converter*.
- **Distances:** They come as 16-bit floats. The steps are 2 mm at 3 m, 8 mm at
  10 m and 6 cm at 100 m.

## Your own world

The simulator looks for contacts itself, in every simulated step. Unity only
tells it what is there. So vehicles hit colliders, not what you see, and how
they bounce and slide is in the robot file, not in a Physics Material.

- **Colliders:** Box, Sphere, Capsule, Mesh and Terrain Colliders and Character
  Controllers count. Vehicles pass through other kinds, for example Wheel
  Colliders, and a warning in the log names them. A Mesh Collider counts with its
  triangles, even if it is convex. Only a convex one with up to 64 points is
  solid inside.
- **Read/Write:** The simulator needs the points of a mesh. Switch on
  *Read/Write* in the tab *Model* of its import settings. Without it, the
  simulator reads them from the graphics memory. If that does not work, for
  example with `-nographics`, a mesh of up to 20 m becomes the box around it,
  and vehicles pass through a larger one. An error in the log names both.
- **Layers:** Robots are in the layer `Default`. Colliders in a layer that does
  not collide with it do not stop them (*Project Settings > Physics > Layer
  Collision Matrix*). The *Layer Overrides* of a collider and of its Rigidbody
  count too.
- **Triggers:** They do not stop vehicles, but `OnTriggerEnter` and
  `OnTriggerExit` are called as usual, for example for a gate or a landing zone.
  Unity only looks 50 times per second, whatever the speed of the simulation is,
  so a fast robot can jump over a thin trigger. A robot whose model Unity does
  not have has no collider there, so no trigger notices it.
- **Collisions in your scripts:** Unity only calls `OnCollisionEnter` when a
  robot touches an object that has a Rigidbody and is not kinematic. The
  simulator keeps the robot out of the others, so Unity sees no contact there.
  Put a trigger around such an object, or use the collision reports that the
  client gets.
- **Changes:** Your scripts can make, remove, move and switch colliders at any
  time. What you remove, move or switch is noticed in the next few frames. New
  colliders and changes of the size, the layer or *Is Trigger* are noticed after
  up to a second. `Obstacles.Add` tells the simulator about a new object at
  once. If you change the points of a mesh, give the collider a new `Mesh`.
- **Things that move:** They are at the right place soon after they stop. While
  they move, they jump from place to place for the simulator and stand still in
  between. A vehicle moves out of their way with at most 1 m/s and does not get
  their speed, so anything faster than about 0.4 m/s may pass through it.

### Terrain

Vehicles stand on a Unity `Terrain` and hit it like any other object. The
simulator gets its heights when a scene is loaded and keeps 4 bytes for each,
which is 67 MB for the largest one with 4097 x 4097. Its holes are holes for
vehicles too. Unity never turns or scales a terrain, whatever its object says,
and the simulator doesn't either. So don't turn the object of a terrain. Only the
colliders of its trees would turn with it.

Trees that are painted on a terrain count if *Enable Tree Colliders* is on in its
Terrain Collider and if their prefabs have box, sphere or capsule colliders.
Unity supports no mesh colliders there, and it doesn't turn the colliders with
their tree. A vehicle that hits a tree reports the name of its prefab.

Heights and trees that change while a scene is running only count after a scene
has been loaded again.

## Contents

- `BlocksUnity/`: Unity example project, scenes, assets, and C# host code.
- `sim_unity_wrapper/`: native wrapper that exposes Project AirSim simulation
  functionality to the Unity host.

---

Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License
