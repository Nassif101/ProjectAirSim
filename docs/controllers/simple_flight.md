# Simple Flight Controller for Drones

The Simple Flight flight controller built into Project AirSim enables you to get your drone flying quickly and easily.

Simple Flight currently supports quadrotor, hexarotor, VTOL quad-x tailsitter, and VTOL quad tiltrotor airframes.

## Setup

To use Simple Flight as the flight controller for a robot, in the robot config file under the `controller` section set the `type` parameter to `simple-flight-api`.

For additional Simple Flight settings, see [Simple Flight settings in Robot config](../config_robot.md#simple-flight-settings).

## Usage

To use Simple Flight to fly a robot programmatically with a Python mission script:
1. Enable API control by calling `projectairsim.Drone.enable_api_control()`.  This enables Client API functions to command the vehicle through Simple Flight.
2. Call `projectairsim.Drone.arm()` to ready the vehicle for take-off.
3. Call `projectairsim.Drone.takeoff_async()` to launch the vehicle from the ground.
4. Call Client API functions such as `projectairsim.Drone.move_by_velocity_async()` to fly the vehicle.
5. To land, call `projectairsim.Drone.land_async()`.
6. (Optional) Disarm the vehicle with `projectairsim.Drone.disarm()`
7. (Optional) Disable API control with `projectairsim.Drone.disable_api_control()`

To use Simple Flight to fly a robot manually with a manual controller like an Xbox game controller, see [Using an Xbox controller](#using-an-xbox-controller), below.

## Precise control

By default, Simple Flight does not correct what is left of an error.  A drone that is told to fly at 5 m/s flies more slowly, climbs while it leans, and drifts away in wind.  This is enough for many tests, and existing setups rely on it.

With `precise-control` a quadrotor or hexarotor flies as accurately as its rotors allow:

``` json
"simple-flight-api-settings": {
  "precise-control": true,
  "actuator-order": [
    ...
  ]
}
```

- It reaches the commanded speed and yaw rate and keeps its height, in wind too.
- It starts to brake early enough for the end of a move, and stays there.  The `MC_*BRK*` parameters have no effect.
- It turns to a heading without swinging past it.  Turning only gets the power that lifting and leaning leave over.
- It fits itself to the drone: from the masses of the links and from the rotors in the robot config it works out which throttle holds the drone up and how quickly the drone can turn.
- A yaw rate of 0 means to keep the heading.
- When commands stop, it brakes and stays where it comes to a stop.  `hover_async()` does the same.  If the last command was a position less than 1 m away, it still flies there.
- After `set_pose()` it stays where it was put.
- A move that starts on the ground first lifts off and then leans.
- `go_home_async()` ends at take-off height above the home position, not on the ground.
- After landing it reports the landed state, and its rotors idle until the next command.

A move still counts as done 0.5 m before its goal, and the next one starts there.  For narrow doors that is too much, so make the parameter `MC_DIST_ACC` smaller, see [below](#parameters).  `precise_flight.jsonc` in the example scenes does both.

It does not affect VTOL airframes.  Its limits are those of the drone.  When the wind takes more lean than `MC_ROLL_MAX` and `MC_PITCH_MAX` allow, the drone is blown away.  Moves brake with half of that lean, so with a tail wind that takes the other half, they end too far.

## Flying on sensors

By default, Simple Flight knows exactly where the drone is, how fast it moves, and which way it points.  A real drone only knows what its sensors tell.  With `fly-on-sensors`, Simple Flight works out the state of the drone from its simulated sensors, so that their errors, delays, and rates have the same effect as on a real drone:

``` json
"simple-flight-api-settings": {
  "fly-on-sensors": true,
  "precise-control": true,
  "actuator-order": [
    ...
  ]
}
```

- The drone needs an `imu` and a `gps` that are enabled, or [something else that tells where it is](#flying-without-gps).  If it also has a `barometer`, it uses that for its height, and with a `magnetometer` it works out its heading from the magnetic field instead of taking the one that the IMU reports.  If there are several sensors of one type, it uses the first.
- The settings of the sensors decide how large the errors are.  The GPS has none by default.  The samples in [GPS sensor settings](../sensors/gps.md) and [IMU sensor settings](../sensors/imu.md) make them like those of real sensors.  With these, the drone still flies steadily, but it can be some meters away from where it believes it is.
- The GPS needs a few seconds to find its position.  Wait until `get_ready_state()` says that the drone is ready before you take off.  Otherwise the position changes in flight.
- The height is the change since the start, as the barometer and the GPS see it.
- `get_estimated_kinematics()` and `get_estimated_geo_location()` tell what the drone believes.  `get_ground_truth_kinematics()` and `get_ground_truth_geo_location()` still tell the truth, so you can compare them.
- After `set_pose()` it begins again at the true position.
- You can [let its sensors fail](../faults.md) in flight.  It goes on without one that has stopped, unless it is the IMU.  If nothing tells its position anymore, it [only keeps level](#when-nothing-tells-its-position).  It does not notice when a sensor freezes or drifts.

When the motors shake the IMU (see `vibration` in the [IMU sensor settings](../sensors/imu.md)), that must not reach the motors again, or the drone loses thrust.  So the controllers get the measured turn rate without its fast part: below 40 Hz for roll and pitch, as in PX4, and below 10 Hz for yaw.

The IMU must also be fast enough.  With an `update-frequency` below about 100 Hz or an `update-latency` above about 0.01 s, the drone starts to wobble.

Gains that work with the exact state can still be too nervous, above all those that react to changes (`..._D`).  The example tiltrotor needs `MC_YAWRATE_D` set to 0, or the vibration makes it climb away.  Many example drones have an IMU with an `angle-random-walk` of 0.0123, which makes them tremble.  Real ones have 0.0001 to 0.0005.

The estimate comes from an error-state Kalman filter, as in PX4 and ArduPilot.  It only gets the true state at the start, after `set_pose()`, and for what a real IMU feels but the simulated one does not: that the drone becomes level when it touches the ground, and that it stands still.

## Flying without GPS

Inside a building, a real drone has no GPS.  Then something else has to tell a drone that flies on its sensors where it is.  `position-source` chooses what:

| `position-source` | Where the position comes from |
| ----------------- | ----------------------------- |
| `gps` | The GPS.  This is the default. |
| `optical-flow` | The drone counts how far it has flown since the start, with a camera that sees the ground go by. |
| `external` | Another program finds it out, such as a SLAM. |

### With optical flow

An [optical flow sensor](../sensors/optical_flow.md) tells how the ground goes by.  Together with the distance to the ground, that gives the speed of the drone.  So it can hold its place, and knows how far it has flown:

``` json
"simple-flight-api-settings": {
  "fly-on-sensors": true,
  "position-source": "optical-flow",
  "precise-control": true,
  "actuator-order": [
    ...
  ]
}
```

- The drone needs an `imu`, an `optical-flow` sensor, and a `distance-sensor`.  The last two have to look down, up to 20 degrees off.
- Nothing tells the drone where it really is, so small errors add up.  With a `flow-noise-sigma` of 0.1, a drone that hovers 2 m above the ground is typically 0.2 m off after one minute.  At twice the height it is twice as far off, and so it is with twice the noise.
- The heading comes from the `magnetometer`.  Without one, the drone only feels how it turns, and its heading is slowly more and more off.
- The height comes from the distance to the ground, and from the `barometer` if there is one.  The drone notices when something lies on the ground or where the ground ends, and keeps its height there.
- Very close to the ground, the two sensors see nothing (see their `min-distance`).  So fly up without a stop when you take off.
- If one of the two sensors stops, or the drone flies higher than they can see, it [only keeps level](#when-nothing-tells-its-position).

`flow_instead_of_gps.jsonc` gives the sample drone all this, with sensors as good as real ones.  It is in `client/python/example_user_scripts/sim_config`, and you add it to the `robot-config` of a scene: `["robot_quadrotor_fastphysics.jsonc", "flow_instead_of_gps.jsonc"]`.

A drone that flies on a GPS or on the positions of another program also uses the two sensors if it has both.  Then it still holds its place when the GPS or the program stops.

### With the position of another program

This is for a SLAM that looks at the pictures of a camera or the scans of a laser scanner, or for cameras on the walls that watch the drone.  With `position-source` set to `external`, the drone gets its position from such a program:

``` json
"simple-flight-api-settings": {
  "fly-on-sensors": true,
  "position-source": "external",
  "precise-control": true,
  "actuator-order": [
    ...
  ]
}
```

The program sends what it finds out with `send_external_position()` in Python or `SendExternalPosition()` in C++:

``` python
def on_scan(topic, scan):
    north, east, heading = find_the_place_of(scan)  # your SLAM
    drone.send_external_position(
        [north, east],
        heading,
        scan["time_stamp"],
        position_noise=0.03,
        heading_noise=0.02,
    )
```

- The position is in meters: north, east, and maybe down.  The heading is in rad to the right of north.  What the program does not know, it leaves out.  Then the height comes from the barometer, and the heading from the magnetometer.  Without a magnetometer, the drone only notices its heading from how it moves, and can be several degrees off.
- The time stamp says when the drone was there, not when the program has found out.  It is the one of the scan or picture that the program looked at.  Without it, the drone takes the position for its present one, and swings if that is too late.
- The noise says how much the drone shall trust a position, compared to its motion sensor.  It is the standard deviation of the errors in m and rad.
- The first position tells the drone where it is.  From then on, `get_ready_state()` says that it is ready, and you can take off.
- All commands use the map of the program.  So a SLAM can begin at 0, 0 and look along its own north, without knowing where the drone has started in the scene.  The drone does not use its magnetometer any more as soon as the program sends headings.
- Send at least a few positions per second.  Without them, the drone [only keeps level](#when-nothing-tells-its-position).
- The call returns `False` for a position that is of no use any more, because it is older than 1 s, or somebody has moved the drone with `set_pose()` since then.

`client/python/example_user_scripts/fly_without_gps.py` flies through a [generated building](../generated_worlds.md) like this.  It contains a small SLAM, which draws this map from the scans of a laser scanner.  The path is blue:

![Walls of a building with a corridor and rooms, and a path from one end to the other](../images/map_without_gps.png)

PX4 and ArduPilot do not take these positions from the simulator.  Send them to PX4 as you would on a real drone, with the MAVLink messages `ODOMETRY` or `VISION_POSITION_ESTIMATE`, or through ROS 2.  See [its guide](https://docs.px4.io/main/en/ros/external_position_estimation) for the parameters that it needs.

### When nothing tells its position

The GPS can fail, and a SLAM can lose its way.  Then the drone only feels how it accelerates, and that tells its speed for a few seconds.  If this lasts longer than 5 s, the drone only keeps level, as PX4 does in its [altitude mode](https://docs.px4.io/main/en/flight_modes_mc/altitude):

- It keeps its height and its heading, but the wind carries it away.  Without wind, it moves by about 10 m per minute.  It does not land by itself.
- It does not follow commands that would move it to the side, as long as they are speeds or places.  It still climbs, turns, leans, and lands when it is told to.
- `get_ready_state()` says that it is not ready, and what is missing.
- When it knows its position again, it goes on with its move.  If it was only holding its place, it stays where it is then.  Without `precise-control`, it flies back to its old place.

## Commanding lean, turn rates, or motors

Simple Flight works in stages.  It turns a position error into a speed, a speed error into a lean, a lean error into a turn rate, and that into the power of the rotors.  A program that does the first stages itself, such as your own position controller, can command a later one:

| Command | What it sets |
| ------- | ------------ |
| `move_by_roll_pitch_yaw_z_async(roll, pitch, yaw, z, duration)` | Lean, heading, and height |
| `move_by_roll_pitch_yaw_throttle_async(roll, pitch, yaw, throttle, duration)` | Lean, heading, and throttle |
| `move_by_roll_pitch_yaw_rate_z_async(roll, pitch, yaw_rate, z, duration)` | Lean, yaw rate, and height |
| `move_by_roll_pitch_yaw_rate_throttle_async(roll, pitch, yaw_rate, throttle, duration)` | Lean, yaw rate, and throttle |
| `move_by_angle_rates_z_async(roll_rate, pitch_rate, yaw_rate, z, duration)` | Turn rates about all three axes of the drone, and height |
| `move_by_angle_rates_throttle_async(roll_rate, pitch_rate, yaw_rate, throttle, duration)` | Turn rates about all three axes of the drone, and throttle |
| `move_by_motor_pwms_async(front_right_pwm, rear_left_pwm, front_left_pwm, rear_right_pwm, duration)` | The power of each rotor, for quadrotors only |

- Angles are in radians and turn rates in radians/second.  Roll is positive with the right side down, pitch with the nose up, and yaw goes clockwise seen from above.  To fly forward, the drone needs a negative pitch.
- `z` is the height in meters down (NED).  The throttle and the power of a rotor go from 0 to 1.  With these the drone does not keep its height: which throttle holds it up depends on its weight, its rotors, and its lean.
- The angles are not limited to `MC_ROLL_MAX` and `MC_PITCH_MAX`.
- After `duration` seconds the drone hovers, unless the next command comes before.  A controller of your own makes `duration` longer than the time between its commands.

The [C++ client](../cpp_client.md) has the same commands, for example `Drone::MoveByRollPitchYawZAsync()`.

## Parameters

The `parameters` in the [Simple Flight settings](../config_robot.md#simple-flight-settings) change the limits and gains of the controller.  These are the most useful ones for multirotors:

| Parameter | Default | With precise control | Description |
| --------- | ------- | -------------------- | ----------- |
| `MC_ROLL_MAX`, `MC_PITCH_MAX` | 0.571 | 0.571 | Greatest lean (radians).  Leaning further needs more thrust to keep the height. |
| `MC_YAWRATE_MAX` | 2.5 | 2.5 | Fastest turn to a commanded heading (radians/second) |
| `MC_TKO_Z` | -2 | -2 | Take-off height (meters, negative is up) |
| `MPC_MIN_THR` | 0.3 | 0.4 times the throttle for hovering | Least throttle in flight (0 to 1).  A drone that hovers with less than this can't come down. |
| `MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX` | 6 | 6 | Fastest way back to a position or height (meters/second).  Speeds in commands are not limited. |
| `MC_DIST_ACC` | 0.5 | 0.5 | How close to its goal a move counts as done (meters).  The next move starts there, so this is about how much a drone cuts its corners.  Smaller values need [precise control](#precise-control). |
| `MPC_XY_P` | 0.25 | 0.2 | Horizontal position error to speed.  The value times `MPC_XY_VEL_MAX` is the speed for each meter of error. |
| `MPC_Z_P` | 0.25 | 0.25 | The same for the height, with `MPC_Z_VEL_MAX` |
| `MPC_XY_VEL_P` | 0.2 | 0.455 | Horizontal speed error to lean.  The value times `MC_ROLL_MAX` or `MC_PITCH_MAX` is the lean for each meter/second of error. |
| `MPC_XY_VEL_I` | 0 | 0.271 | How fast it learns to lean against wind.  0 turns this off. |
| `MC_YAW_P` | 2.5 | 0.6 | Heading error to turn rate.  The value times `MC_YAWRATE_MAX` is the turn rate for each radian of error. |
| `MC_YAWRATE_P` | 0.25 | 6 divided by how quickly the drone can turn (radians/second^2) | Turn rate error to rotor power |

Values from the robot config replace the defaults in both columns.  With precise control, changing a limit (`..._MAX`) also changes the default of the gain that belongs to it, so that the drone still stops in time.

## Using an Xbox controller

Simple Flight supports using a PC game controller as a manual remote control input device as if it were a remote control transmitter in a radio link to the flight controller on the vehicle.  Run the example script `client\python\example_user_scripts\xbox_rc.py` to use an Xbox game controller connected to the PC as an RC controller for Simple Flight.  By default, the Xbox controls are mapped to the following Simple Flight functions:

| Xbox Control | Simple Flight Function | Notes |
| ------------ | -----------------------| ----- |
| Left joystick vertical | Throttle | Fully down is no throttle, fully up is full throttle.
| Left joystick horizontal | X-roll axis | Vehicle roll level or rate |
| Right joystick vertical | Y-pitch axis | Vehicle pitch level or rate |
| Right joystick horizontal | Z-yaw axis | Vehicle yaw level or rate |
| Start button | Arm vehicle | Throttle must be fully down and button pressed for at least 100 ms |
| Back button | Disarm vehicle | Throttle must be fully down and button pressed for at least 100 ms |
| X button | Toggle API control enable | Enables or disables programmatic control of the vehicle through the Client API |
| Y button | Toggle between angle level and rate control | With angle level control (the default), the axis controls set the axis angles.  With angle rate control, the axis controls set the axis rotation rates.

### Command-line arguments
The `xbox_rc.py` script takes the following arguments:

|  Switch  | Value | Default | Description |
| -------- | ------| --------| ----------- |
| <code>&#x2011;&#x2011;address</code> | string | 127.0.0.1 | The IP address of the host running Project AirSim (e.g., <code>&#x2011;&#x2011;address=127.0.0.1</code>). |
| <code>&#x2011;&#x2011;rcconfigfile</code> | string | "xbox_rc_config.jsonc" | The name of the RC  config file loaded to setup the mapping from the PC controller to the Simple Flight RC input.  The file is relative to the current directory. |
| <code>&#x2011;&#x2011;sceneconfigfile</code> | string | "scene_basic_drone.jsonc" | The name of the Project AirSim scene config file loaded to setup the simulation.  This file is loaded from the sim config path directory. |
| <code>&#x2011;&#x2011;simconfigpath</code> | string | "sim_config/" | The path to the directory containing the Project AirSim config files.  The path is relative to the current working directory. |
| <code>&#x2011;&#x2011;servicesport</code> | integer | 8990 | The Project AirSim services TCP/IP port.  This can be changed by the [-servicesport](../command_line_switches.md#command_line_switches) command-line switch to Project AirSim.
| <code>&#x2011;&#x2011;topicsport</code> | integer | 8989 | The Project AirSim pub-sub TCP/IP port.  This can be changed by the [-topicsport](../command_line_switches.md#command_line_switches) command-line switch to Project AirSim.

### Xbox controller configuration

The RC configuration file has the following overall structure:
``` json
{
  "channel_map": {
    "0": {...},
    "1": {...},
    ...
  },
  "channel_map_oob": {
    "arm_vehicle": {...},
    ...
  }
}
```

The `channel_map` section contains a channel entry for each RC input channel to the flight controller, labeled "0", "1", etc.  The `channel_map_oob` section is similar but each channel entry is labeled with the name of out-of-band (OOB) function.  See [Simple Flight-specific configuration](#simple-flight-specific-configuration), below, for the function of each RC input channel and the OOB functions supported by Simple Flight.

Each channel entry has the following structure:
``` json
{
  "input_channel": "xLeft",
  "input_range": {
    "min": -27500.0,
    "max": 27500.0
    },
  "input_dead_range": {
    "min": -5000.0,
    "max": 5000.0
    },
  "output_range": {
    "min": -1.0,
    "max": 1.0
    }
}
```
with the following parameters:

| Parameter | Value | Description |
| --------- | ----- | ----------- |
| `input_channel` | string | The name of input controller channel from which to get the value for this RC channel. |
| `input_range` | range | Expected range of native values from the input controller channel.  They correspond to the `output_range` values. |
| `input_dead_range` | range | The range of native values from the input controller channel that are mapped to 0.0.  This compensates for controls resting at a non-zero value when released. |
| `output_range` | range | The range of values output to the flight controller or OOB function.  They correspond to the `input_range` values. |
| `max` | float | The maximum value of the range. |
| `min` | float | The minimum value of the range. |


Most RC input channels use the range [-1..+1], but there are exceptions such as the Simple Flight throttle channel which uses the range [0..+1].

Note that the output to the flight controller can be inverted with respect to the input from the input controller by swapping the `output_range` `min` and `max` values.  For instance, the sample `xbox_rc_config.jsonc` file has for channel 3 (the Y-pitch axis) set `output_range.min` to `1.0` and `output_range.max` to `-1.0`, opposite of the norm.  This causes channel 3 to be +1.0 when the right joystick is pull all the way down and reporting a value of -32768, and channel 3 to be -1.0 when the right joystick is pushed all the way up and reporting a value of 32767.


### Simple Flight-specific configuration
Simple Flight's RC input channel assigments are detailed in the [RC input channels](#rc-input-channels) section, below.  The `SimpleFlightRC` class (see [Using other game controllers](#using-other-game-controllers), below) also supports the following OOB functions.  The OOB function name is used as the label for a channel entry in the `channel_map_oob` section.

| OOB Function | Values | Description |
| ------------ | :----: | ----------- |
| <code>arm_vehicle</code> | 0.0, 1.0 | Request to arm the vehicle.  This is a convenience feature so that the user need not put the PC input controls in just the right positions to satisfy the special pattern (see [RC input channels](#rc-input-channels), below.)  Must be asserted for at least 100 ms and the throttle channel must be less than 0.1.
| <code>disarm_vehicle</code> | 0.0, 1.0 | Request to disarm the vehicle.  This is a convenience feature so that the user need not put the PC input controls in just the right positions to satisfy the special pattern (see [RC input channels](#rc-input-channels), below.)  Must be asserted for at least 100 ms and the throttle channel must be less than 0.1.

## Using other game controllers

The `xbox_rc.py` Python script uses the `projectairsim.rc.XboxInputControllerSF` class to read the state of the Xbox game controller.  This class uses the [inputs library](https://pypi.org/project/inputs/) to read input controllers in a platform-agnostic way.  The input controller state is then passed to the `projectairsim.rc.SimpleFlightRC` class which, based on the RC config data, retrieves the individual control values assigned to each channel, converts the values, and pushes them to the Simple Flight flight controller in Project AirSim.  See the comments within each class for more detailed information.

The minimum steps to adapt a different PC controller are as follows:
1. Create a new class inheriting from `projectairsim.rc.BaseInputController` and implement the `read()` method.
2. Create a configuration file that maps the controls from the input controller class to the Simple Flight RC channels.
3. Create a copy of `xbox_rc.py` that instantiates your input controller class instead of `XBoxInputControllerSF`.

The `BaseInputController.read()` method returns a dictionary of control names and their numeric values.  See `projectairsim.rc.XboxInputController` for how this is done for the Xbox game controller using the `inputs` library.  The control names should clearly identify the control but can be anything appropriate since they are only used in the RC config to map the control values from the input controller to the RC input channels.

Some flight controller channels prefer to stay "on" or "off" like a switch and not temporarily "on" like a button, but the typical PC input controller may not have any switches.  The `projectairsim.rc.VirtualToggleSwitch` class can be used to turn a button into a toggle switch control that toggles between "on" and "off" each time the button is pressed.  The `projectairsim.rc.XboxInputControllerSF` class extends the `projectairsim.rc.XboxInputController` class by using the `VirtualToggleSwitch` class to add two virtual toggle switch controls.

## Simple Flight API

Simple Flight supports the following Project AirSim topics via the pub-sub client API.

### Subscribed topics:

<code>/Sim/*&lt;scene_name&gt;*/robots/*&lt;robot_name&gt;*/simple_flight/rc_input</code>
[(FlightControlRCInputMessage)](#flightcontrolrcinputmessage)
<ul><li style="list-style-type: none;">A client publishes messages to this topic to act like a standard remote control radio link.  The message contains an array of "channels" which control various functions of Simple Flight.  See <a href="#rc-input-channels">RC input channels</a> for more information.  When the message contains fewer channels than expected, Simple Flight leaves the missing channels with their previous values (initially 0.0).  If the message has more channels than expected, the excess channels are ignored.  Messages must be published to this channel periodically.  When a message is received, Simple Flight marks the controller as "connected".  If a subsequent message is not received within the RC connection update timeout (defaulting to 500 ms), Simple Flight marks the controller as "disconnected".</li></ul>

### Message types

#### FlightControlRCInputMessage
``` C
float channels[]
```
<ul><li style="list-style-type: none;">`channels` is a variable-length array of floating-point values.  The first entry in the array is the value of channel #0, the second is channel #1, etc.</li></ul>

### RC input channels
Simple flight assigns the RC input channels to following functions:

| Channel # | Values | Function |
| :-------: | :----: | -------- |
| 0 | -1.0&nbsp;..&nbsp;+1.0 | X-roll axis angle or angle rate |
| 1 | -1.0&nbsp;..&nbsp;+1.0 | Z-yaw axis angle or angle rate |
| 2 | 0.0&nbsp;..&nbsp;+1.0 | Throttle |
| 3 | -1.0&nbsp;..&nbsp;+1.0 | Y-pitch axis angle or angle rate |
| 4 | 0.0, 1.0 | Select whether the axis channels specify the angle (0.0) or angle rate of change (1.0) |
| 5 | 0.0, 1.0 | Client API control disabled (0.0) or enabled (1.0)

RC input channels 0, 1, and 3 specify a control value for their respective axes.  The state of channel 4 determines whether Simple Flight interprets the axis control value as an angle or as a rate of change of the angle.

Simple Flight recognizes two special RC channel value patterns to arm or disarm the vehicle which must be held continuously for at least 100 ms.  This allows the user to arm or disarm the vehicle by putting the input controls in a specific arrangement.

The `xbox_rc.py` script (specifically the `XboxInputControllerSF` class) also enables the Back and Start buttons to generate these patterns to make it more convenient to arm and disarm the vehicle.  See [Using an Xbox controller](#using-an-xbox-controller), above.

To arm the vehicle, the following RC input channels must have these values for at least 100 ms:

| Channel | Function | Value |
| :-----: | -------- | :---: |
| 0 | X-roll | &leq; -0.9 |
| 1 | Z-yaw | &geq; 0.9 |
| 2 | Throttle | &leq; 0.1 |
| 3 | Y-pitch |  &geq; 0.9 |

To disarm the vehicle, the following RC input channels must have these values for at least 100 ms:

| Channel | Function | Value |
| :-----: | -------- | :---: |
| 0 | X-roll | &geq; 0.9 |
| 1 | Z-yaw | &leq; -0.9 |
| 2 | Throttle | &leq; 0.1 |
| 3 | Y-pitch |  &geq; 0.9 |

---

Copyright (C) Microsoft Corporation.  
Copyright (C) 2025 IAMAI CONSULTING CORP

MIT License. All rights reserved.
