## Supported imaging/capture camera customizations

### Camera-level parameters
Other than the parameters common to all sensors, the following apply to all capture types in a camera.
| Parameter                       | Value-range                       | Description & notes                                          |
| ------------------------------- | --------------------------------- | ------------------------------------------------------------ |
| capture-interval                | > 0                               | Interval in seconds in between subsequent captures           |
| annotation-settings                    | json                             | (Optional) See Annotation Settings section below. Off by default.         |
| lens-calibration                | json                              | (Optional) What the calibration of a real camera has measured. See [A real lens](#a-real-lens). Without it, the lens is perfect. |

### Annotation settings
You can enable 2D and 3D bounding box annotations on the images by including `annotation-settings` object as part of your camera settings.

For example, the example below will produce bounding boxes whenever the objects `Cone_5` and `OrangeBall` are in the camera's view.

```json
      "annotation-settings": {
        "object-ids": [
          "Cone_5",
          "OrangeBall"
        ],
        "enabled": true,
        "bbox2D-settings":
        {
          "alignment": "axis" // axis or oriented
        },
        "bbox3D-settings":
        {
          "alignment": "oriented" // axis or oriented
        }
      }
```

The `alignment` of each kind of bounding box will determine whether they should be aligned to the axis of the coordinate system they exist on (world-axis for 3D bboxes, image-axis for 2D bboxes) or whether they should have an orientation (object-oriented for 3D bboxes, or [not yet supported:] tightest possible box for 2D bbox).

#### Annotations output
If annotations output is enabled, as part of the *image message* there will be an `annotations` list. For example:
```json
{
  "data": ...,
  "time_stamp": ...,
  ...,
  "annotations": [
    "object_id": "Cone_5",
    "bbox2d": {
      "center": { "x": 40, "y": 30},
      "size":  { "x": 40, "y": 30},
    }
    "bbox3d": {
      "center": { "x": 40, "y": 30, "z": 20 },
      "size":  { "x": 40, "y": 30, "z": 20 },
      "quaternion":  { "w": 1, "x": 40, "y": 30, "z": 20 },
    },
    "bbox3d_in_image_space": [
    {
      "x": 822,
      "y": 259
    },
    ... // 8 2D points in total
    ],
    "bbox3d_in_projection_space": [
      {
        "x": 0,
        "y": 0,
        "z": 0
      },
      ... // 8 3D points in total
    ],
    ... // any more objects in view
  ]
}
```
If annotations are disabled, this list will be empty.

`bbox3d_in_image_space`, is a 3D bounding box projected onto the image plane, so you can draw it on the image. It's made up of 8 2D points representing the corners of the 3D bbox.
`bbox3d_in_projection_space` is a 3D bounding box in NDC space - a projection space representing the camera frustum, in between image-space and world-space. Useful for some autonomy scenarios. It's made up of 8 3D points represeting the corners of the 3D bbox.

### Capture-level parameters
A single camera can output multiple capture types. The following parameters describe a specific capture in a camera.

| Parameter                       | Value-range                       | Description & notes                                          |
| ------------------------------- | --------------------------------- | ------------------------------------------------------------ |
| image-type                      | index 0~6                         | Index for camera type: 0 = RGB Scene, 1 = Depth Planar, 2 = Depth Perspective, 3 = Segmentation, 4 = Depth Visualization, 5 = DisparityNormalized, 6 = SurfaceNormals |
| width                           | > 0                               | Width of the camera image                                    |
| height                          | > 0                               | Height of the camera image                                   |
| fov-degrees                     | [5, 170]                          | Field of View of the camera                                  |
| capture-enabled                 | True/False                        | Enable capturing and sending the full raw images to the client through pub/sub topics and/or req/resp APIs. |
| streaming-enabled               | True/False                        | Enable streaming a real-time video feed of this camera capture. See the [Camera Streaming](camera_streaming.md) page for more details. |
| pixels-as-float                 | True/False                        | Use float for pixel data. Changes nothing in Unity.          |
| compress                        | True/False                        | Apply PNG lossless compression to the captured image data sent to the client with `capture-enabled` set to True. *Note: Compressing/decompressing adds processing time that may slow down the image transfer rate.* |
| auto-exposure-method            | 0: histogram, 1: basic, 2: manual | **Auto Exposure Histogram** constructs a 64 bin histogram enabling finer control over auto exposure with advanced settings.  **Auto Exposure Basic** is a faster method that computes single values by down sampling. **Manual** enables the use of **Camera** settings within the Post Process Volume to control exposure rather than the Exposure settings. In Unity, see [A real chip](#a-real-chip) for this setting and those that follow. |
| auto-exposure-speed             | >= 0                              | The speed at which the adaptation occurs from a dark environment to a bright environment, in f-stops per second. |
| auto-exposure-bias              |                                   | How many f-stops brighter than usual the image gets, or darker if it is negative. Each f-stop doubles the light. |
| auto-exposure-max-brightness    | x > 1.0 && x >= min-brightness    | The maximum brightness for auto exposure that limits the upper brightness the eye can adapt within. **NOTE**: If Min Brightness = Max Brightness, auto exposure is disabled |
| auto-exposure-min-brightness    | 0.0 < x < max-brightness          | The minimum brightness for auto exposure that limits the lower brightness the eye can adapt within. **NOTE:** If Min Brightness = Max Brightness, auto exposure is disabled |
| auto-exposure-low-percent       | [0, 100]                          | The eye adaptation will adapt to a value extracted from the luminance histogram of the scene color. The value defines the lower percentage of the histogram that is used to find the average scene luminance. **NOTE:** Values in the range 70-80 give the best results. |
| auto-exposure-high-percent      | [0, 100]                          | The eye adaptation will adapt to a value extracted from the luminance histogram of the scene color. The value defines the upper percentage of the histogram that is used to find the average scene luminance. ***NOTE:*** Values in the range 70-80 give the best results. |
| auto-exposure-histogram-log-min |                                   | Defines the lower bounds for the brightness range of the generated histogram when using the  HDR (Eye Adaptation) visualization mode;log-min value for histogram of scene colors; E.g.:0.8 ==> 80% of the screen pixels are darker than the luminance value A |
| auto-exposure-histogram-log-max |                                   | log-max value for histogram of scene colors; E.g.:0.95 ==>  95% of the screen pixels are darker than the luminance value B. Current luminance value (C) = avg(A, B) |
| motion-blur-amount              | [0, 1]                            | Blurs objects based on it's motion determined using velocity maps. A value of 0.25 - 0.5 looks reasonable. Avoid 1.0. In Unity, it is another way to give the `exposure-time`: as a share of 1/30 s. |
| exposure-time, longest-exposure-time, highest-gain, readout-time, full-well, read-noise | | (Optional) What the chip of the camera is like. See [A real chip](#a-real-chip). Only for the image type Scene, and only in Unity. |
| lumen-gi-enabled                | true/false (default: match project setting) | Controls Lumen dynamic global illumination for this capture. **When omitted**, RGB Scene captures mirror the project's default global illumination method (the `r.DynamicGlobalIlluminationMethod` project setting) — i.e. Lumen projects get Lumen captures by default — while non-Scene image types (depth, segmentation, ...) run with no dynamic GI, since their output is a replacement material and GI underneath only costs GPU/VRAM. Set `false` to force a capture back to no dynamic GI, or `true` to force Lumen regardless of the project default. **Note:** capture views never blend Post Process Volumes, so if your level selects or disables a GI method through a PPV (bounded or unbound) rather than the project setting, the default will not mirror that — set this explicitly. Requires UE 5.5+ (compiled out on older engines, which hard-disable Lumen for captures; legacy behavior is kept there); each Lumen-enabled capture maintains its own Lumen scene (GPU time + VRAM cost). |
| lumen-reflections-enabled       | true/false (default: match project setting) | Same tri-state semantics and PPV caveat as `lumen-gi-enabled`, but for the reflection method (`r.ReflectionMethod`). |
| chromatic-aberration-intensity  | >= 0                              | How far the colors come apart towards the edges of the image. With 1, the red picture is 1 % larger than the blue one. Only for the image type Scene. |
| vignetting                      | 0 <= x < 1                        | The share of the light that is missing in the corners of the image. Only for the image type Scene, and only in Unity. |
| target-gamma                    |                                   | Target gamma to be used by the render target (UTextureRenderTarget2D) |
| max-depth-meters              | > 0.0                             | Maximum depth for Depth Visualization. Objects beyond the maximum depth will be true white, while close objects will be completely black. |

| Image Type | Description |
| Scene | The regular camera image. |
| Depth Planar | Depth measured from the camera plane, in meters. |
| Depth Perspective | Depth measured in a line from the camera point, in meters. |
| Segmentation | The ground truth segmentation of the scene, i.e. each object is a different color.|
| Depth Visualization | Image that helps visualize depth. |
| DisparityNormalized | Uses the ground truth depth to simulate a stereo disparity image with a single camera. The baseline distance is assumed to be 0.25m. Values are normalized to a 0-1 scale. |
| SurfaceNormals | Surfaces are colored according to their normals. RGB corresponds to XYZ, and values are normalized to a 0-1 scale. |

## A real lens

By default, the lens of a camera is perfect: straight lines are straight in the image, and the axis of the lens meets the image in its middle. Real lenses bend lines, some a little and some a lot. If your software is to work with a real camera, let the simulated camera have the same lens. Calibrate the real one as usual, for example with OpenCV or the calibration tool of ROS, and copy the result into the settings of the camera:

```json
{
  "id": "Front",
  "type": "camera",
  "lens-calibration": {
    "image-width": 752,
    "image-height": 480,
    "camera-matrix": [458.654, 0, 367.215, 0, 457.296, 248.375, 0, 0, 1],
    "distortion-model": "plumb_bob",
    "distortion-coefficients": [-0.28340811, 0.07395907, 0.00019359, 0.0000176187114]
  },
  "capture-settings": [ ... ]
}
```

These numbers belong to a camera of a small drone, with which the EuRoC data set was recorded.

| Parameter | Description |
| --------- | ----------- |
| image-width, image-height | The size of the images with which the camera was calibrated, in pixels. The images of the simulator can have another size, but they need the same shape. |
| camera-matrix | `fx, 0, cx, 0, fy, cy, 0, 0, 1`, all in pixels. `fx` and `fy` are the focal length to the right and down. `cx` and `cy` tell where the axis of the lens meets the image. The middle of the upper left pixel is 0, 0. |
| distortion-model | `plumb_bob` for normal lenses, `rational_polynomial` for wide ones and `equidistant` for fisheye lenses |
| distortion-coefficients | For `plumb_bob`: k1, k2, p1, p2 and, if there is one, k3. For `rational_polynomial`: k1, k2, p1, p2, k3, k4, k5, k6. For `equidistant`: k1, k2, k3, k4, as in the fisheye model of OpenCV. |
| lens-fov-degrees | (Optional) How much the lens sees from one side to the other, for example 185. No light gets to the pixels outside of that. By default, only the model itself sets a limit: far from the axis its numbers make no sense any more. |

In ROS, the same numbers are in the YAML file of a camera:

```python
import yaml

with open("my_camera.yaml") as file:
    ros = yaml.safe_load(file)
lens_calibration = {
    "image-width": ros["image_width"],
    "image-height": ros["image_height"],
    "camera-matrix": ros["camera_matrix"]["data"],
    "distortion-model": ros["distortion_model"],
    "distortion-coefficients": ros["distortion_coefficients"]["data"],
}
```

- All image types of the camera get the same lens, so distances and labels fit the colors pixel by pixel.
- The `camera_info` messages contain the calibration, for the size of the images.
- `fov-degrees` doesn't count any more, and `set_field_of_view()` and `set_focal_length()` return `False`.
- Where no light gets through the lens, images are black and distances are NaN.
- A fisheye lens can see things that are beside or behind the camera. Depth Planar is NaN there. Use Depth Perspective instead.
- An image from a fisheye lens is put together from up to six flat ones, so it takes the graphics card longer.

This works in Unity. Without it, the simulator logs a warning and the images have no distortion.

## A real chip

By default, a camera takes an image in no time, all pixels at once and without any noise. A real chip collects light for a while, often row by row, and counts it with small errors. So the images of a flying drone are blurred, bent and grainy, and software that finds its way by them has to cope with that. The settings for this belong to the image type Scene:

```json
{
  "image-type": 0,
  "width": 1280,
  "height": 720,
  ...
  "exposure-time": 0.005,
  "readout-time": 0.016,
  "auto-exposure-method": 0,
  "longest-exposure-time": 0.02,
  "highest-gain": 16,
  "full-well": 11000,
  "read-noise": 2.3
}
```

| Parameter | Description |
| --------- | ----------- |
| exposure-time | The seconds in which the chip collects light. What moves through the image meanwhile is blurred. This is the usual exposure: it takes this long until the scene looks as it does without this setting. 0 by default. |
| readout-time | The seconds from the first row of the image to the last one, for cameras with a rolling shutter. The upper rows get their light first, so upright things lean when the camera moves sideways, and everything wobbles when it shakes. 0 by default, which means a global shutter: all rows at once. |
| full-well | How many electrons a white pixel holds. Light comes in single portions, at random, so their number is off by about its square root: the less light, the more noise. It is in the data sheet of a camera as "saturation capacity". 0 by default, which means no noise at all. |
| read-noise | By how many electrons the number that is read from a pixel is off. This is the noise that is left in the dark. 0 by default. |
| auto-exposure-method | Without this setting, the exposure is always the usual one. With 0 or 1, the camera measures how bright the scene is and adapts to it, as if it were pointed at a grey card. With 0, only the parts of the image between `auto-exposure-low-percent` and `auto-exposure-high-percent` count, sorted by their brightness, 10 and 90 by default. With 1, all of it counts. With 2, the exposure is always the same, and `auto-exposure-bias` makes it brighter or darker. |
| longest-exposure-time | In the dark, the camera first collects light for longer, up to this time. 1/30 s by default. |
| highest-gain | If that isn't enough, it amplifies what it has by up to this factor, together with the noise. 16 by default. |
| auto-exposure-speed | How fast it adapts, in f-stops per second. 3 by default. The first image already has the right exposure. |
| auto-exposure-min-brightness, auto-exposure-max-brightness | It doesn't adapt to scenes that are darker or brighter than this on average. 1 is a white image. There are no limits by default. |

The example is put together from two cameras. A DJI Mavic 3 reads its rows in [16 ms](https://www.pix-pro.com/blog/dji-mavic-3-rolling-shutter), and the last two numbers were [measured](https://softwareservices.flir.com/BFS-U3-50S5/latest/EMVA/EMVA.html) with an industrial camera that has the chip Sony IMX264. More readout times:

| Camera | readout-time |
| ------ | ------------ |
| DJI Phantom 3 and 4, 3DR Solo, GoPro Hero 4 Black | [0.030 to 0.033](https://pix4d.com/rolling-shutter-correction) |
| DJI Phantom 4 Pro with its electronic shutter | [0.041](https://www.pix-pro.com/blog/dji-mavic-3-rolling-shutter) |
| DJI Mavic 2 Pro | [0.051](https://www.pix-pro.com/blog/dji-mavic-3-rolling-shutter) |

- The time stamp and the pose of an image belong to the moment in the middle: when the middle row has got half of its light. All other image types show exactly this moment. So with a rolling shutter, colors and distances only fit in the middle row.
- Only the movement of the camera counts, with everything that a gimbal does. People, vehicles and other drones are as sharp as if they stood still. The camera's own drone stays sharp too, because it moves along.
- What is hidden behind something at this moment isn't known. At the edges of things that are very near, the image shows what is beside them instead.
- Every pixel gets all three colors. Real chips have a filter for one color on each pixel and guess the other two.
- Each image has other noise, but if you run the same flight again, it has the same noise again.

This works in Unity. Without it, the simulator logs a warning and the images are perfect. In Unreal, `auto-exposure-*` and `motion-blur-amount` go to the effects of the engine, and the `noise-settings` of a camera are only used there.

## Sample config

```json
{
"sensors": [
    {
      "id": "Down",
      "type": "camera",
      "enabled": true,
      "parent-link": "Frame",
      "capture-interval": 0.05,
      "capture-settings": [
        {
          "image-type": 0,
          "width": 640,
          "height": 480,
          "fov-degrees": 90,
          "capture-enabled": true,
          "streaming-enabled": false,
          "pixels-as-float": false,
          "compress": false,
          "target-gamma": 2.5,
          "auto-exposure-speed": 0.25,
          "auto-exposure-bias": 0.0,
          "auto-exposure-max-brightness": 1.00,
          "auto-exposure-min-brightness": 0.7,
          "auto-exposure-low-percent": 10,
          "auto-exposure-high-percent": 90,
          "auto-exposure-histogram-log-min": -8,
          "auto-exposure-histogram-log-max": 4,
          "motion-blur-amount": 0.3
        },
    }
}
```

---

Copyright (C) Microsoft Corporation.  
Copyright (C) 2025 IAMAI CONSULTING CORP.

MIT License. All rights reserved.
