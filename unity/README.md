# Unity Host Integration

## Status

The Unity integration in this directory is not actively maintained.

The checked-in example project records Unity Editor version `6000.5.2f1` (Unity 6.5).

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

## Contents

- `BlocksUnity/`: Unity example project, scenes, assets, and C# host code.
- `sim_unity_wrapper/`: native wrapper that exposes Project AirSim simulation
  functionality to the Unity host.

---

Copyright (C) 2026 IAMAI CONSULTING CORP

MIT License
