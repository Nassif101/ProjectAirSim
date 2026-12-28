# Lidar sensor

The lidar sensor projects simulated laser beams over a cylindrical or circular field of view (FOV). The sensor's settings specify the scan pattern and rate. Without further settings it is an ideal sensor: it measures exactly, and it sees every surface up to its range. It can also have [the errors of a real scanner](#errors-of-a-real-scanner).

## Where the scans come from

In Unity and in the [runtime without graphics](../development/use_source.md), the simulator shoots the lasers itself. Scans are the same in both and do not need a graphics card. In a [generated world](../generated_worlds.md), the lasers see everything, down to single leaves. In other scenes of Unity, they see what vehicles can hit. They also see other robots and environment actors where they are at that moment.

In Unreal, the engine makes the scans. There the settings for errors, `min-range` and `report-point-times` have no effect yet, and all lasers of a frame start from the same place.

## Lidar data

Every scan is a message on the topic `lidar` of the sensor. Each point has its place in all lists.

| Field | Description |
| ----- | ----------- |
| `time_stamp` | When the scan ended, in ns. |
| `pose` | Where the sensor was at that time, in the frame of the scene. |
| `point_cloud` | X, Y and Z of all points, one after the other, in m, with X ahead, Y to the right and Z down. They are relative to the sensor **at the moment when it measured this point**. |
| `azimuth_elevation_range_cloud` | The same as angles to the right and up in radians and the distance in m, if `report-azimuth-elevation-range` is true. The distance is -1 if nothing came back. |
| `segmentation_cloud` | The [segmentation ID](segmentation.md) of what the laser hit, or -1. |
| `intensity_cloud` | How strong the echo was, see [Intensity](#intensity). |
| `laser_index_cloud` | The number of the channel. In a cylindrical scan, 0 is the uppermost one. |
| `time_cloud` | When each point was measured, in s from `time_stamp` on (so it is negative), if `report-point-times` is true. |

### Scans of a moving drone

A scan takes time, for example 0.1 s for one turn at 10 Hz. A drone that flies at 10 m/s gets 1 m ahead in the meantime, so walls look bent in the point cloud, as with a real scanner. To straighten them, set `report-point-times` to true, find out where the sensor was at `time_stamp + time_cloud` for each point (for example from the topic `actual_pose` of the robot), and transform the point with that pose. Programs for mapping do the same.

## Intensity

The intensity goes from 0 to 1. It is the part of the light that a surface gives back, times the cosine of the angle at which the laser meets it. It does not get less with the distance. So it is what many scanners call calibrated reflectivity.

Lasers of scanners are infrared, and a camera does not show how bright things are in that light: plants, skin and most clothes are bright, whatever colour they have. The materials of the generated worlds have typical values:

| Material | Part of the light |
| -------- | ----------------- |
| White paint, plaster, paper | 0.8 to 0.9 |
| Wood, cardboard, yellow and orange paint | 0.6 to 0.7 |
| Leaves, grass, clothes | 0.3 to 0.6 |
| Brick, bark, rock, concrete, soil | 0.25 to 0.4 |
| Asphalt | 0.17 |
| Windows of houses and cars, black plastic and rubber | 0.05 |

Lasers go through the window panes of the world `rooms`. These are estimates, because few materials have been measured in infrared light and published. Robots give back 0.3. In the scenes of Unity, it is the strongest of the three colours of the material, from 0.05 to 0.95. Anything else gives back 0.5.

## Errors of a real scanner

All of them are off unless you set them. The numbers stand in the data sheet of a scanner.

| Parameter | Description |
| --------- | ----------- |
| `range`, `range-at-10-percent` | Data sheets tell two ranges, one for surfaces that give back 80 % of the light and one for dark surfaces that give back 10 %. With both, the scanner loses more and more points the weaker an echo is. At the distance from the data sheet it still sees nine of ten. |
| `range-noise-sigma`, `range-noise-sigma-max` | The standard deviation of the distance close to the scanner, and that of a surface with 10 % at `range-at-10-percent`. In between it grows with the square of the distance, and brighter surfaces have less of it. |
| `angle-noise-sigma-deg` | The standard deviation of the direction. |
| `min-range` | The scanner sees nothing that is closer. |

For example:

| Scanner | `range` | `range-at-10-percent` | `min-range` | `range-noise-sigma` | `range-noise-sigma-max` | `angle-noise-sigma-deg` |
| ------- | ------- | --------------------- | ----------- | ------------------- | ----------------------- | ----------------------- |
| [Ouster OS1, revision 7](https://ouster.com/products/hardware/os1-lidar-sensor) | 170 | 90 | 0.5 | 0.005 | 0.03 | 0.01 |
| [Livox Mid-360](https://www.livoxtech.com/mid-360/specs) | 70 | 40 | 0.1 | 0.02 | 0.02 | 0.15 |

The OS1 has 32, 64 or 128 channels between 22.5° and -22.5°. It turns 10 or 20 times per second, with 512, 1,024 or 2,048 points on each channel per turn. The Mid-360 turns its laser in a pattern that the simulator does not have.

# Lidar sensor settings

## Sample config

```json
{
"sensors": [
  {
    "id": "lidar1",
    "type": "lidar",
    "enabled": true,
    "parent-link": "LidarMountPoint",
    "lidar-type": "generic_cylindrical",
    "number-of-channels": 16,
    "range" : 100,
    "points-per-second": 100000,
    "report-frequency": 0,
    "horizontal-rotation-frequency":10.0,
    "horizontal-fov-start-deg": 0.0,
    "horizontal-fov-end-deg": 360.0,
    "vertical-rotation-frequency": 0.0,
    "vertical-fov-lower-deg": -45.0,
    "vertical-fov-upper-deg": -15.0,
    "radial-scaling": 1.0,
    "disable-self-hits": false,
    "draw-debug-points": false,
    "origin": {
      "xyz": "0.6 0 0",
      "rpy-deg": "0 0 0"
    }
  }]
}
```

| Parameter | Value | Description |
| --------- | ----- | ----------- |
| `id` | string | Name of lidar sensor. |
| `type` | `lidar` | Sensor type specifying this as a lidar sensor. |
| `enabled` | bool | Whether sensor is enabled. |
| `parent-link` | string | Name of the link that the sensor is attached to. |
| `lidar-type` | string | Lidar sensor type. See below for details. |
| `number-of-channels` | integer | Number of simultaneous scan channels. |
| `range` | float | Maximum sensing range (meters.) With `range-at-10-percent`, this is the range for surfaces that give back 80 % of the light. |
| `min-range` | float | Minimum sensing range (meters.) Defaults to 0. Not in Unreal. |
| `range-at-10-percent` | float | Maximum sensing range for surfaces that give back 10 % of the light (meters, at most `range`.) Without it, the scanner sees dark surfaces as far as bright ones. Not in Unreal. See [Errors of a real scanner](#errors-of-a-real-scanner). |
| `range-noise-sigma` | float | Standard deviation of the measured distance close to the scanner (meters.) Defaults to 0. Not in Unreal. |
| `range-noise-sigma-max` | float | The same for a weak echo (meters.) Defaults to `range-noise-sigma`. Not in Unreal. |
| `angle-noise-sigma-deg` | float | Standard deviation of the direction of a laser (degrees.) Defaults to 0. Not in Unreal. |
| `noise-seed` | integer | The same seed always gives the same errors. Each scanner has its own errors, also with the same seed. Defaults to 0. Not in Unreal. |
| `points-per-second` | integer | Number of points returned per second (sensor total, not per channel.) |
| `report-frequency` | float | How often the sensor data is returned.  See below for details.  Defaults to zero meaning as frequently as possible. (&geq;0 Hertz, values <0.01 same as 0) |
| `horizontal-rotation-frequency` | float | Horizontal scan rate (revolutions per second.) |
| `horizontal-fov-start-deg` | float | Horizontal field of view starting angle. See below for details. (0.0 to 360.0 degrees) |
| `horizontal-fov-end-deg` | float | Horizontal field of view ending angle. See below for details. (0.0 to 360.0 degrees) |
| `vertical-rotation-frequency` | float | Vertical scan rate (revolutions per second.) |
| `vertical-fov-lower-deg` | float | Lower elevation of the vertical field of view. See below for details. (-90.0 to +90.0 degrees) |
| `vertical-fov-upper-deg` | float | Upper elevation of the vertical field of view. See below for details. (-90.0 to +90.0 degrees) |
| `radial-scaling` | float | Scan position scaling factor in radial direction. See below for details. |
| `scan-rpy` | string of 3 floats | Rotation "Roll Pitch Yaw" of the axis of the scan pattern relative to the sensor in **radians**. Defaults to all zero, which is a vertical axis. The points stay relative to the sensor. |
| `disable-self-hits` | bool | If true, lidar traces will pass through the sensor's owner robot to prevent self hits. Defaults to false if not specified. |
| `report-point-cloud` | bool | Whether to send `point_cloud`. Defaults to true. |
| `report-azimuth-elevation-range` | bool | Whether to send `azimuth_elevation_range_cloud`. Defaults to false. |
| `report-point-times` | bool | Whether to send `time_cloud`. Defaults to false. Not in Unreal. |
| `report-no-return-points` | bool | If true, a laser that does not hit anything also gives a point, with the ID -1 and an intensity of 0. Defaults to true for the types `generic_cylindrical`, `livox_mid70` and `livox_avia`, otherwise to false. |
| `no-return-point-value` | string of 3 floats | Where these points are. Defaults to "0 0 0". |
| `draw-debug-points` | bool | If true, markers will be rendered at the beam hit points on the detected objects. Only in Unreal, and not in its Shipping configuration. Defaults to false if not specified. |
| `origin`: `xyz` | string of 3 floats | Position offset "X Y Z" of the sensor relative to the parent link's origin in **meters**. Defaults to all zero if `origin` is not specified. |
| `origin`: `rpy-deg` | string of 3 floats | Rotation offset "Roll Pitch Yaw" of the sensor relative to the parent link's origin in **degrees**. Defaults to all zero if `origin` is not specified. You can also use `rpy` with **radians**. |

## Point rate and report frequency

A sensor "report" consists of a set of 3D points detected by the sensor and their corresponding segmentation IDs.  The number of points in each report varies so that the average number of points reported per second matches the `points-per-second` setting.

With the default `report-frequency` setting of zero, the sensor publishes reports as frequently as possible, which is every 20 ms of simulated time in Unity and without graphics, and once per frame in Unreal.  With any other setting, a report is sent at this rate.  If it is the same as `horizontal-rotation-frequency`, every report is one whole turn.

In Unity and without graphics, a report always ends at a multiple of its interval, for example at 0.1, 0.2, 0.3 s, and has all points of this interval, whatever steps the simulation takes.  Each laser starts from where the drone is when it fires.  The first report after somebody has subscribed is a whole one, too.  Nothing is computed while nobody listens.  In Unreal, the simulation step size affects how well the sensor can meet the `report-frequency` setting from report to report, but the average report rate will approach the setting value.

## FOV settings

The field of view (FOV) settings define the area where data is returned.

The `horizontal-fov-*-deg` settings specify the start and ending horizontal angles of the sweep area where 0&deg; is straight ahead, increasing right (clockwise from overhead) relative to the sensor.

The `vertical-fov-*-deg` settings specify the start and ending vertical angles of the sweep area where +90&deg; is straight up and -90&deg; is straight down relative to the sensor.

A particular lidar type may ignore one or both the horizontal and vertical FOV settings.  See the [lidar type](#lidar-types) section below for details.

## Lidar types

The `lidar-type` setting specifies sensor characteristics not specified by the other settings and may set default values for those other settings.  Most importantly, `lidar-type` specifies the laser scan pattern.

The possible `lidar-type` values and their descriptions are:
| Value | Description |
| ----- | ----------- |
| `generic_cylindrical` | The sensor scans a cylindrical volume. |
| `gpu_cylindrical` | The sensor uses rendered depth and a GPU compute shader in Unreal to generate a cylindrical scan. Elsewhere it is the same as `generic_cylindrical`. |
| `depth_lidar` | The sensor generates a cylindrical lidar-style scan by sampling explicit beams from a rendered depth image in Unreal. Elsewhere it is the same as `generic_cylindrical`. |
| `generic_rosette` | The sensor beams scan a conical volume with a hypotrochoid curve. |
| `livox_mid70` | The sensor simulates a Livox Mid-70 lidar sensor.
| `livox_avia` | The sensor simulates a Livox Avia lidar sensor.

### Generic cylindrical lidar type
The `generic_cylindrical` lidar type is similar to the Velodyne Puck lidar sensor (https://velodynelidar.com/products/puck).  It has multiple laser beams (specified by `number-of-channels`) which sweep out shallow horizontal cones.  The laser beams are equally spaced vertically to cover the vertical FOV.  The beams sweep horizontally 360&deg;, but data is returned only when the beams are within the horizontal FOV range.

The `vertical-rotation-frequency` and `radial-scaling` settings are ignored.

### GPU cylindrical lidar type

Set `"type": "lidar"` and `"lidar-type": "gpu_cylindrical"` on the sensor.
Unreal uses four depth captures and a GPU compute shader to generate the
point cloud. The scan supports a full 360° horizontal sweep.

#### Try it in Unreal

1. Start a matching [pre-built Blocks environment](../development/use_prebuilt.md)
   or run Blocks [from source](../development/use_source.md). Keep rendering
   enabled.
2. Follow the [Python client setup](../client_setup.md) and install the
   `lidar` extra for the point cloud viewer.
3. From the repository root, run the
   [GPU LiDAR example](../../client/python/example_user_scripts/lidar_basic_gpu.py).

   ```bash
   python client/python/example_user_scripts/lidar_basic_gpu.py
   ```

The script loads `scene_lidar_drone_gpu.jsonc` and opens a point cloud window
colored by intensity. Look for a visible cloud and positive `n=` point
counts in the client log once the sensor sees geometry in range.

#### Vertical field of view

`vertical-fov-lower-deg` and `vertical-fov-upper-deg` set the elevations of
the scan channels. Start with the example's nominal range of −15° to +15°.
The four capture cameras have fixed geometry and are centered at zero
elevation. Changing the vertical bounds changes the beam directions, while
the cameras keep the same orientation and coverage.

The shader discards beams that project outside the capture image. Wider or
offset ranges can therefore lose outer channels or show gaps at some
azimuths. A narrow range far from zero can also fall outside the captures.
If the scan needs a wider or strongly offset vertical range, use
`generic_cylindrical`, which traces against collision geometry in Unreal.

### Generic rosette lidar type
The `generic_rosette` lidar type has multiple laser beams (specified by `number-of-channels`) which sweep out a conical volume in a "rosette" pattern based on a hypotrochoid roulette curve: a "rolling circle" travels on the inside of the perimeter of a larger "fixed circle" while the "tracing point" attached at a fixed radius on the rolling circle traces out the curve.  For easier configuration, `generic_rosette` allows the angular rate of the "rolling circle" to be specified directly through `vertical-rotation-frequency` rather than through ratios of the "rolling" and "fixed" circles.  `vertical-rotation-frequency` can be negative which generates a epitrochoid curve instead (where the rolling circle travels on the outside of the fixed circle.)  `horizontal-rotation-frequency` specifies the angular rate at which the rolling circle travels around the fixed circle.

The positions in polar coordinates of the points sampled from the rosette pattern are mapped to the directions the lasers are pointed.  The polar angle is used directly as the horizontal angle of the laser.  Like `generic_cylindrical`, the beams sweep horizontally 360&deg; but data is only returned when the beams are within the horizontal FOV range specified by the `horizontal-fov-*-deg` settings.

The polar radius is mapped to the vertical FOV.  The radius of the tracing point is automatically set so that the polar radius ranges from 0.0 to 1.0.  A polar radius of 0.0 corresponds to `vertical-fov-lower-deg` while a polar radius of 1.0 corresponds to `vertical-fov-upper-deg`.

The `radial-scaling` setting fine-tunes the shape of the scanning pattern curve by scaling the tracing point's angular offset from the rolling circle center's angular position (as seen from fixed circle's center,) causing the tracing point to travel in an ovoidal path around the rolling circle.  A value of "1.0" (the default) leaves the curve unmodified.  A value greater the 1.0 "stretches" the position of the tracing point away from the center of the rolling circle along the radial path around the center of the fixed circle.  A value less than 1.0 compresses the tracing point's position towards the center of the rolling circle.  A hypotrochoid curve typically has "petals" and values greater than 1.0 widens those petals while values less than 1.0 narrows them.

### Depth lidar type
The `depth_lidar` type uses a depth camera in Unreal to generate a lidar-style point cloud. Instead of treating every depth pixel as a return, it samples explicit horizontal and vertical beams based on the configured `points-per-second`, `number-of-channels`, and FOV settings. This makes the scan behavior closer to a real cylindrical lidar pattern while still relying on rendered depth.

This type uses the same core cylindrical lidar settings as `generic_cylindrical`, including `number-of-channels`, `horizontal-rotation-frequency`, `horizontal-fov-*-deg`, and `vertical-fov-*-deg`.

A typical `depth_lidar` config looks like this:
```json
{
"sensors": [
  {
    "id": "lidar1",
    "type": "lidar",
    "enabled": true,
    "parent-link": "LidarMountPoint",
    "lidar-type": "depth_lidar",
    "number-of-channels": 32,
    "range": 100,
    "points-per-second": 180000,
    "report-frequency": 0,
    "horizontal-rotation-frequency": 10.0,
    "horizontal-fov-start-deg": -45.0,
    "horizontal-fov-end-deg": 45.0,
    "vertical-fov-lower-deg": -10.0,
    "vertical-fov-upper-deg": 10.0,
    "disable-self-hits": true,
    "draw-debug-points": false,
    "origin": {
      "xyz": "0 0 1.0",
      "rpy-deg": "0 0 0"
    }
  }
]
}
```

### Livox Mid-70 lidar type
The `livox_mid70` lidar type simulates the Livox Mid-70 lidar sensor (https://www.livoxtech.com/mid-70).  It is based on the `generic_rosette` lidar type with appropriate default values for the Mid-70 thus none of the lidar characteristic settings such as `number-of-channels` or `horizontal-rotation-frequency` need to be specified.  These settings can still be specified, for instance, to tweak the sensor to better match an actual unit or simulate a closely related but slightly different model.

A standard `livox_mid70` config would be similar to this:
```json
{
"sensors": [
  {
    "id": "lidar1",
    "type": "lidar",
    "enabled": true,
    "parent-link": "LidarMountPoint",
    "lidar-type": "livox_mid70",
    "draw-debug-points": false,
    "origin": {
      "xyz": "0.6 0 0",
      "rpy-deg": "0 0 0"
    }
  }
}
```

---
Copyright (C) Microsoft Corporation.  
Copyright (C) 2025 IAMAI CONSULTING CORP

MIT License. All rights reserved.