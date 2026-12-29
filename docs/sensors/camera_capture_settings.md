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
| auto-exposure-method            | 0: histogram, 1: basic, 3: manual | **Auto Exposure Histogram** constructs a 64 bin histogram enabling finer control over auto exposure with advanced settings.  **Auto Exposure Basic** is a faster method that computes single values by down sampling. **Manual** enables the use of **Camera** settings within the Post Process Volume to control exposure rather than the Exposure settings. |
| auto-exposure-speed             |                                   | The speed at which the adaptation occurs from a dark environment to a bright environment. |
| auto-exposure-max-brightness    | x > 1.0 && x >= min-brightness    | The maximum brightness for auto exposure that limits the upper brightness the eye can adapt within. **NOTE**: If Min Brightness = Max Brightness, auto exposure is disabled |
| auto-exposure-min-brightness    | 0.0 < x < max-brightness          | The minimum brightness for auto exposure that limits the lower brightness the eye can adapt within. **NOTE:** If Min Brightness = Max Brightness, auto exposure is disabled |
| auto-exposure-low-percent       | [0, 100]                          | The eye adaptation will adapt to a value extracted from the luminance histogram of the scene color. The value defines the lower percentage of the histogram that is used to find the average scene luminance. **NOTE:** Values in the range 70-80 give the best results. |
| auto-exposoure-high-percent     | [0, 100]                          | The eye adaptation will adapt to a value extracted from the luminance histogram of the scene color. The value defines the upper percentage of the histogram that is used to find the average scene luminance. ***NOTE:*** Values in the range 70-80 give the best results. |
| auto-exposure-histogram-log-min |                                   | Defines the lower bounds for the brightness range of the generated histogram when using the  HDR (Eye Adaptation) visualization mode;log-min value for histogram of scene colors; E.g.:0.8 ==> 80% of the screen pixels are darker than the luminance value A |
| auto-exposure-histogram-log-max |                                   | log-max value for histogram of scene colors; E.g.:0.95 ==>  95% of the screen pixels are darker than the luminance value B. Current luminance value (C) = avg(A, B) |
| motion-blur-amount              | [0, 1]                            | Blurs objects based on it's motion determined using velocity maps. A value of 0.25 - 0.5 looks reasonable. Avoid 1.0 |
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
          "auto-exposure-low-percent": 0.7,
          "auto-exposure-high-percent": 0.9,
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
