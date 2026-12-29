# GPS sensor settings

The GPS reports the vehicle's latitude, longitude, altitude and velocity. By
default they are exact and new in every physics step. With the settings below it
makes the errors of a real receiver: fixes come a few times per second and a
little late, and the position is off by an error that slowly wanders.

## Sample config

```json
{
  "id": "GPS",
  "type": "gps",
  "enabled": true,
  "parent-link": "Frame",
  "update-frequency": 10,
  "update-latency": 0.12,
  "horizontal-noise-sigma": 0.05,
  "vertical-noise-sigma": 0.05,
  "velocity-noise-sigma": 0.05,
  "horizontal-drift-sigma": 2.0,
  "vertical-drift-sigma": 2.5,
  "horizontal-drift-time-constant": 900,
  "vertical-drift-time-constant": 400,
  "needs-open-sky": true,
  "eph-final": 0.8,
  "epv-final": 1.5,
  "noise-seed": 1
}
```

## Settings

All settings are optional and can't be negative.

| Parameter | Value | Default | Description |
| --------- | ----- | ------- | ----------- |
| `update-frequency` | integer | 0 | New fixes per second. In between, the last fix stays available. 0 gives a new fix in every physics step. |
| `update-latency` | float | 0 | Age of a fix when it comes out, in seconds. |
| `horizontal-noise-sigma`, `vertical-noise-sigma` | float | 0 | Standard deviation of the position error that is new in every fix, in meters. The horizontal one is for north and for east. |
| `velocity-noise-sigma` | float | 0 | Standard deviation of the velocity error on each axis, in m/s. |
| `horizontal-drift-sigma`, `vertical-drift-sigma` | float | 0 | Standard deviation of the position error that changes slowly, in meters. |
| `horizontal-drift-time-constant`, `vertical-drift-time-constant` | float | 900, 400 | Time over which that error changes, in seconds. Must be above zero. |
| `needs-open-sky` | boolean | false | Whether walls, roofs and trees keep the signals of the satellites away. See [Walls, roofs and trees](#walls-roofs-and-trees). |
| `noise-seed` | integer | 0 | The same seed always gives the same errors. Each GPS has its own errors, also with the same seed. |
| `eph-initial`, `epv-initial` | float | 100 | Reported horizontal and vertical dilution of precision at the start. |
| `eph-final`, `epv-final` | float | 0.1 | The values they settle at. |
| `eph-time-constant`, `epv-time-constant` | float | 0.9 | Time over which they settle, in seconds. |
| `eph-min-3d`, `eph-min-2d` | float | 3, 4 | After the start, a 3D or 2D fix is reported as soon as the horizontal dilution has settled to these values. What walls and trees add to it does not count here. |

The dilution of precision is only reported. It doesn't change the errors. With
`needs-open-sky`, it tells how much worse the GPS is than under an open sky.

### Position errors

The slowly changing error is a first-order Gauss-Markov process that starts at a
random value of its full size. The drift values in the sample are measured: they
fit the GPS recordings of about 200 flights of a DJI Matrice 100
([Rodrigues et al. 2021](https://doi.org/10.1184/R1/12683453)) from the same
takeoff spot, for changes that take from 10 seconds to half an hour. The noise
values are typical, not measured. If a data sheet gives a circular error
probable (CEP), sigma is CEP / 1.18.

### Walls, roofs and trees

Without `needs-open-sky`, a GPS works everywhere, also in buildings. With it, the
GPS only uses the satellites that it really hears at this place:

- **Under a roof** it hears none, or only a few through a window. `fix_type` is 0
  then, and the GPS keeps telling the last position that it knew. When it is
  outside again, it takes about 3 s until its position is good enough (see
  `eph-time-constant`).
- **Beside walls** it hears fewer satellites, and most of them on one side. All
  errors of the GPS grow, and `eph` and `epv` tell how much. `fix_type` stays 3.
- **Walls also send signals back.** These take a longer way, so the position is
  wrong, and the GPS does not know. In deep streets this can be many meters.
- **Trees** make signals weaker, which also makes the position less exact.

`satellites_used` tells how many satellites it uses. Without `needs-open-sky` it
is always 15.

This is what a GPS hears at some places near Seattle. These are the medians of a
day, at a height of 2 m:

| Place | Satellites | Errors to the side | Errors of the height | Wrong because of echoes: side, height |
| ----- | ---------- | ------------------ | -------------------- | ------------------------------------- |
| Open field | 28 | as set | as set | 0 |
| In a forest | 22 | 1.9 times | 1.9 times | 0 |
| 2 m beside a wall of 10 m height | 17 | 2.0 times | 1.7 times | 0.2 m, 0.2 m |
| In a street of 15 m width between houses of 10 m height | 25 | 2.1 times | 2.4 times | 1.9 m, 5.8 m |
| In the same street, but with houses of 20 m height | 16 | 5.2 times | 5.2 times | 4.1 m, 9.2 m |
| In a building | 0 to 3 | no position | no position | |

A tree weakens a signal by about 11 dB, as
[measured with real trees](https://its.ntia.gov/media/30374/vog_s.pdf).

The satellites are those of GPS, Galileo, GLONASS and BeiDou. They fly around the
Earth like the real ones, but they are not where the real ones are at that time.
Another `noise-seed` also stands for another time of the day.

The GPS sees the same things as the
[distance sensor](distance_sensor.md#where-the-distances-come-from), also without
graphics. In Unreal this does not work yet: the GPS always has an open sky there,
and an error in the log tells so.

Flight controllers look at these numbers:

- **PX4** does not use a GPS that is not good enough. By default, it wants `eph`
  below 3, `epv` below 5 and at least 6 satellites
  ([its requirements](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf#gnss-performance-requirements)).
  So set `eph-final` and `epv-final` to the values of a real GPS, as in the sample
  above.
- **Simple Flight**, if it [flies on its sensors](../controllers/simple_flight.md#flying-on-sensors),
  trusts the GPS less where `eph` and `epv` are larger, and does not use it while
  `fix_type` is below 3. In a street with houses of 10 m height, it wanders about
  1 m while it holds its place for a minute. To fly into a building, it needs
  something else that tells where it is, for example
  [optical flow](../controllers/simple_flight.md#with-optical-flow). Without that,
  it [only keeps level](../controllers/simple_flight.md#when-nothing-tells-its-position)
  after 5 s.

### Time stamps

`time_stamp` is the simulation time when the fix came out, in nanoseconds.
`time_utc_millis` is the simulation time when it was measured, in milliseconds,
so the two are `update-latency` apart.

### PX4, ArduPilot and Simulink

These connections send the latest fix at their own rate, whether it is new or not.
For PX4, set `hil-gps-update-rate-hz` to the same rate as `update-frequency`: its
default sends a fix in every physics step. A fix can still wait for up to one
period before it is sent.

---

Copyright (C) 2025 IAMAI CONSULTING CORP

MIT License. All rights reserved.
