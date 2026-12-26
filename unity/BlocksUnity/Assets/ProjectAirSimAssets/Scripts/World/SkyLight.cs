// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Sun and clear sky for worlds that can change at any time, so nothing is calculated
    /// beforehand in the editor. The direction of the scene's directional light says where the
    /// sun is. The rest follows from that: how bright sun and sky are, the light that comes
    /// from the sky on every surface, the sky itself and what shiny things reflect.
    ///
    /// All light is multiplied with an exposure, like that of a camera which measures the
    /// light on the ground. So 1 is white, in the images and in the window.
    /// </summary>
    public static class SkyLight
    {
        private const int CubeSize = 64;  // pixels; the sky has no small details
        private const float GroundReflectance = 0.18f;

        // The hue of the sky. All have a brightness of 1.
        private static readonly Color HorizonColour = new Color(0.95f, 1.00f, 1.20f);
        private static readonly Color ZenithColour = new Color(0.57f, 1.03f, 1.95f);

        private static Cubemap _sky;
        private static Material _skyMaterial;

        /// <summary>
        /// Has to be called at the start and when the sun has moved. A scene without sun keeps
        /// the light that it has, for example a room with lamps.
        /// </summary>
        public static void Apply()
        {
            var sun = RenderSettings.sun;  // Unity finds it if nobody has set it
            if (sun == null || !sun.isActiveAndEnabled) return;
            // Unity takes the brightest light. The new brightness must not make that another one.
            RenderSettings.sun = sun;

            var toSun = -sun.transform.forward;
            var height = Mathf.Max(toSun.y, 0.01f);  // sine of the angle above the horizon; TODO night
            // In units of 100,000 lux
            var sunLight = 1.275f * Mathf.Exp(-0.21f / height);
            var skyLight = 0.008f + 0.155f * Mathf.Sqrt(height);
            var groundLight = sunLight * height + skyLight;

            // On level ground something that reflects 95 % is just not too bright
            var exposure = 1 / (0.95f * groundLight);
            var colour = sun.color.linear;
            if (sun.useColorTemperature)
                colour *= Mathf.CorrelatedColorTemperatureToRGB(sun.colorTemperature);
            sun.intensity = exposure * sunLight / Brightness(colour);
            ApplySky(toSun, exposure * skyLight, exposure * GroundReflectance * groundLight);
        }

        /// <summary>For a world inside a building at night. Only its lamps give light.</summary>
        public static void TurnOff() => ApplySky(Vector3.up, 0, 0);

        private static void ApplySky(Vector3 toSun, float skyLight, float ground)
        {
            // The formula gives how bright the parts of the sky are compared with each other.
            // The first round over all directions finds the factor to the right brightness.
            float onGround = 0;
            ForAllDirections((face, pixel, direction, solidAngle) =>
            {
                if (direction.y <= 0) return;
                onGround += ClearSky(direction, toSun) * direction.y * solidAngle / Mathf.PI;
            });
            var factor = skyLight / onGround;

            var ambient = new SphericalHarmonicsL2();
            var pixels = new Color[6][];
            for (int face = 0; face < 6; ++face) pixels[face] = new Color[CubeSize * CubeSize];
            ForAllDirections((face, pixel, direction, solidAngle) =>
            {
                // Only close to the horizon is there so much air that the sky turns white
                var blue = 1 - Mathf.Exp(-4.5f * direction.y);
                var light = direction.y > 0
                    ? Color.Lerp(HorizonColour, ZenithColour, blue) *
                      (factor * ClearSky(direction, toSun))
                    : Color.white * ground;
                pixels[face][pixel] = light;
                AddLight(ref ambient, light * solidAngle, direction);
            });

            if (!_sky)
            {
                _sky = new Cubemap(CubeSize, GraphicsFormat.R16G16B16A16_SFloat, TextureCreationFlags.MipChain);
                _skyMaterial = new Material(Resources.Load<Shader>("Shaders/Sky"));
                _skyMaterial.SetTexture("_Sky", _sky);
            }
            for (int face = 0; face < 6; ++face) _sky.SetPixels(pixels[face], (CubemapFace)face);
            _sky.Apply();

            RenderSettings.skybox = _skyMaterial;
            RenderSettings.ambientMode = AmbientMode.Custom;
            RenderSettings.ambientProbe = ambient;
            RenderSettings.defaultReflectionMode = DefaultReflectionMode.Custom;
            RenderSettings.customReflectionTexture = _sky;
        }

        // Clear sky of the International Commission on Illumination (ISO 15469, type 12)
        private static float ClearSky(Vector3 direction, Vector3 toSun)
        {
            var fromSun = Mathf.Acos(Mathf.Clamp(Vector3.Dot(direction, toSun), -1, 1));
            var cosine = Mathf.Cos(fromSun);
            return (1 - Mathf.Exp(-0.32f / direction.y)) *
                   (1 + 10 * (Mathf.Exp(-3 * fromSun) - Mathf.Exp(-1.5f * Mathf.PI)) +
                    0.45f * cosine * cosine);
        }

        // The 9 numbers per colour from which every shader calculates how much light comes from
        // all around on a surface that faces some direction
        private static void AddLight(ref SphericalHarmonicsL2 ambient, Color light, Vector3 d)
        {
            for (int colour = 0; colour < 3; ++colour)
            {
                var share = light[colour] / Mathf.PI;
                ambient[colour, 0] += share / 4;
                ambient[colour, 1] += share / 2 * d.y;
                ambient[colour, 2] += share / 2 * d.z;
                ambient[colour, 3] += share / 2 * d.x;
                ambient[colour, 4] += share * 15 / 16 * d.x * d.y;
                ambient[colour, 5] += share * 15 / 16 * d.y * d.z;
                ambient[colour, 6] += share * 5 / 64 * (3 * d.z * d.z - 1);
                ambient[colour, 7] += share * 15 / 16 * d.x * d.z;
                ambient[colour, 8] += share * 15 / 64 * (d.x * d.x - d.y * d.y);
            }
        }

        private delegate void DirectionAction(int face, int pixel, Vector3 direction, float solidAngle);

        private static void ForAllDirections(DirectionAction action)
        {
            for (int face = 0; face < 6; ++face)
            {
                for (int pixel = 0; pixel < CubeSize * CubeSize; ++pixel)
                {
                    float u = (2 * (pixel % CubeSize) + 1f) / CubeSize - 1;
                    float v = (2 * (pixel / CubeSize) + 1f) / CubeSize - 1;
                    var direction = (CubemapFace)face switch
                    {
                        CubemapFace.PositiveX => new Vector3(1, -v, -u),
                        CubemapFace.NegativeX => new Vector3(-1, -v, u),
                        CubemapFace.PositiveY => new Vector3(u, 1, v),
                        CubemapFace.NegativeY => new Vector3(u, -1, -v),
                        CubemapFace.PositiveZ => new Vector3(u, -v, 1),
                        _ => new Vector3(-u, -v, -1)
                    };
                    var length = direction.magnitude;
                    action(face, pixel, direction / length,
                           4f / (CubeSize * CubeSize) / (length * length * length));
                }
            }
        }

        private static float Brightness(Color linear) =>
            0.2126f * linear.r + 0.7152f * linear.g + 0.0722f * linear.b;
    }
}
