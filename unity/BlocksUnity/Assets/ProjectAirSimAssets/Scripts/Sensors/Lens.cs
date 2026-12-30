// Copyright (C) 2026 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnityProjectAirSim.Config;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// The way of the light to the pixels of a camera that is not perfect. Graphics cards only
    /// draw flat views, in which straight lines are straight. The simulator tells where each
    /// pixel looks, and which flat views show all of that, see camera_lens.hpp there. The
    /// shader SensorPictures puts the images together from them.
    /// </summary>
    public sealed class Lens
    {
        // Red light makes a larger picture than green light, and blue light a smaller one. At
        // an intensity of 1 the largest and the smallest are 1 % apart, as in the Unreal
        // version. The rest depends on the wavelengths, 611, 549 and 464 nm.
        private const float RedIsLarger = 0.0042f, BlueIsSmaller = 0.0058f;

        private readonly Texture2D _directions;

        public InteropFlatView[] Views { get; }
        public float FocalLength { get; }  // to the right, in pixels
        public float VerticalFov { get; }  // degrees, of a perfect camera with this focal length

        /// <param name="margin">How much more its views show on each side, in rad</param>
        public Lens(int robotIndex, int sensorIndex, CameraCaptureConfig settings, float margin,
                    MaterialPropertyBlock values)
        {
            int width = settings.Width, height = settings.Height;
            float red = 1, blue = 1;  // where their light comes from, as seen from the axis
            int border = 0;
            if (settings.ChromaticAberration > 0)
            {
                float intensity = Mathf.Min(settings.ChromaticAberration, 50);
                red = 1 / (1 + RedIsLarger * intensity);
                blue = 1 / (1 - BlueIsSmaller * intensity);
                border = Mathf.CeilToInt((blue - 1) * new Vector2(width, height).magnitude) + 1;
            }

            var matrix = new float[4];
            int columns = width + 2 * border, rows = height + 2 * border;
            var directions = new float[columns * rows * 4];
            var views = new InteropFlatView[6];
            int count = PInvokeWrapper.CameraGetLens(
                robotIndex, sensorIndex, (int)settings.ImageType, width, height, border,
                margin, matrix, directions, views);
            if (count < 0) throw new InvalidOperationException("There are no such images.");
            Array.Resize(ref views, count);
            Views = views;
            FocalLength = matrix[0];
            VerticalFov = 2 * Mathf.Rad2Deg * Mathf.Atan(height / (2 * matrix[1]));

            _directions = new Texture2D(columns, rows, GraphicsFormat.R32G32B32A32_SFloat,
                                        TextureCreationFlags.DontInitializePixels);
            _directions.SetPixelData(directions, 0);
            _directions.Apply(updateMipmaps: false, makeNoLongerReadable: true);
            values.SetTexture("_Directions", _directions);
            values.SetInteger("_Border", border);

            // It gets darker towards the corners, in the farthest one as much as somebody wants
            float right = Mathf.Max(matrix[2], width - matrix[2]);
            float up = Mathf.Max(matrix[3], height - matrix[3]);
            values.SetVector("_Axis", new Vector4(
                matrix[2], matrix[3],
                (1 / Mathf.Sqrt(1 - settings.Vignetting) - 1) / (right * right + up * up)));
            values.SetVector("_Fringes", new Vector4(red, 1, blue));
        }

        /// <summary>Points a camera at what one of the flat views shows</summary>
        public void Point(Camera camera, int number)
        {
            var view = Views[number];
            camera.transform.localRotation = Quaternion.LookRotation(view.ahead, view.up);
            float near = camera.nearClipPlane;
            camera.projectionMatrix = Matrix4x4.Frustum(
                view.leftEdge * near, view.rightEdge * near, view.lowerEdge * near,
                view.upperEdge * near, near, camera.farClipPlane);
        }

        /// <summary>Tells the shader which of the flat views it gets</summary>
        public void Use(int number, MaterialPropertyBlock values)
        {
            var view = Views[number];
            var toPixels = new Vector2(view.width / (view.rightEdge - view.leftEdge),
                                       view.height / (view.upperEdge - view.lowerEdge));
            values.SetVector("_Right", view.right);
            values.SetVector("_Up", view.up);
            values.SetVector("_Ahead", view.ahead);
            values.SetVector("_Flat", new Vector4(
                toPixels.x, toPixels.y,
                -view.leftEdge * toPixels.x, -view.lowerEdge * toPixels.y));
            values.SetInteger("_Side", view.side);
        }

        public void Close() => CoreUtils.Destroy(_directions);
    }
}
