// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Sun, moon and clear sky for worlds that can change at any time, so nothing is calculated
    /// beforehand in the editor. The sun is where the scene's directional light has it, until a
    /// client sets the time of day. The rest follows from that: how bright sun, moon and sky
    /// are, the light that comes from the sky on every surface, the sky itself and what shiny
    /// things reflect.
    ///
    /// All light is multiplied with an exposure, like that of a camera which measures the
    /// light on the ground. So 1 is white, in the images and in the window. At night there is
    /// too little light for that, so the images are dark, as those of a real camera.
    /// </summary>
    public static class SkyLight
    {
        private const int CubeSize = 64;  // pixels; the sky has no small details
        private const float GroundReflectance = 0.18f;

        // In units of 100,000 lux, like all light here
        private const float LeastLight = 5e-5f;  // for which a good camera can still open up
        private const float Stars = 2e-8f;
        private const float FullMoon = 2.5e-6f;  // of the light of the sun

        // The hue of the sky. All have a brightness of 1.
        private static readonly Color HorizonColour = new Color(0.95f, 1.00f, 1.20f);
        private static readonly Color ZenithColour = new Color(0.57f, 1.03f, 1.95f);
        private static readonly Color SunsetColour = new Color(1.70f, 0.87f, 0.27f);

        private static Cubemap _sky;
        private static Material _skyMaterial;

        // The scene's directional light, and how the scene has it
        private static Light _light;
        private static Quaternion _rotation;
        private static Color _colour;

        // What it has besides, while this is turned off
        private static (Material, AmbientMode, SphericalHarmonicsL2, DefaultReflectionMode,
                        Texture)? _before;

        private static bool _hasTime;
        private static Vector3 _toSun, _toMoon;
        private static float _moon;  // its light compared with that of the sun

        /// <summary>
        /// Has to be called at the start and when the sun has been turned on. A scene without
        /// sun keeps the light that it has, for example a room with lamps.
        /// </summary>
        public static void Apply()
        {
            if (!FindLight()) return;

            var sun = new Shine(_hasTime ? _toSun : -(_rotation * Vector3.forward), 1);
            var moon = new Shine(_toMoon, _hasTime ? _moon : 0);
            var skyLight = sun.Sky + moon.Sky + Stars;
            var groundLight = sun.OnGround + moon.OnGround + Stars;

            // On level ground something that reflects 95 % is just not too bright. When nearly
            // all light comes from the sky, that would be white too without the 2.
            var exposure = 1 / (0.95f * Mathf.Max(groundLight, 2 * skyLight, LeastLight));

            // There is one light with shadows, that of the brighter one
            var main = sun.Direct >= moon.Direct ? sun : moon;
            var colour = _colour.linear * main.Tint;
            _light.color = (colour / colour.maxColorComponent).gamma;
            colour = _light.color.linear;
            if (_light.useColorTemperature)
                colour *= Mathf.CorrelatedColorTemperatureToRGB(_light.colorTemperature);
            _light.intensity = exposure * main.Direct / Brightness(colour);
            if (_hasTime) _light.transform.rotation = Quaternion.LookRotation(-main.Direction);

            ApplySky(exposure, sun, moon, Stars, GroundReflectance * groundLight);
        }

        /// <summary>
        /// Puts sun and moon to where they are at some time of day. The moon can be lit from 0
        /// to 1. Returns false in a scene without sun.
        /// </summary>
        public static bool SetTime(Vector3 toSun, Vector3 toMoon, float litMoon)
        {
            if (!FindLight()) return false;

            _hasTime = true;
            _toSun = toSun;
            _toMoon = toMoon;
            // Half a moon gives only a tenth of the light, because of the shadows of its hills
            // (Krisciunas and Schaefer 1991)
            var angle = Mathf.Acos(Mathf.Clamp(2 * litMoon - 1, -1, 1)) * Mathf.Rad2Deg;
            _moon = FullMoon *
                    Mathf.Pow(10, -0.4f * (0.026f * angle + 4e-9f * Mathf.Pow(angle, 4)));
            Apply();
            return true;
        }

        /// <summary>The sun returns to where the scene has it.</summary>
        public static void ForgetTime()
        {
            if (!_hasTime) return;
            _hasTime = false;
            if (_light != null) _light.transform.rotation = _rotation;
            Apply();
        }

        /// <summary>For a world inside a building at night. Only its lamps give light.</summary>
        public static void TurnOff()
        {
            _before ??= (RenderSettings.skybox, RenderSettings.ambientMode,
                         RenderSettings.ambientProbe, RenderSettings.defaultReflectionMode,
                         RenderSettings.customReflectionTexture);
            ApplySky(0, default, default, 0, 0);
        }

        /// <summary>The scene gets back what it had, also if it has no sun.</summary>
        public static void TurnOn()
        {
            if (_before == null) return;
            (RenderSettings.skybox, RenderSettings.ambientMode, RenderSettings.ambientProbe,
             RenderSettings.defaultReflectionMode,
             RenderSettings.customReflectionTexture) = _before.Value;
            _before = null;
            Apply();
        }

        private static bool FindLight()
        {
            var sun = RenderSettings.sun;  // Unity finds it if nobody has set it
            if (sun == null || !sun.isActiveAndEnabled) return false;
            // Unity takes the brightest light. The new brightness must not make that another one.
            RenderSettings.sun = sun;
            // Without a time of day, somebody else may have turned it
            if (sun != _light || !_hasTime) _rotation = sun.transform.rotation;
            if (sun != _light) _colour = sun.color;
            _light = sun;
            return true;
        }

        // Sun or moon
        private readonly struct Shine
        {
            public readonly Vector3 Direction;  // from the ground to it
            public readonly float Direct;       // light on a surface that faces it
            public readonly float Sky;          // light on level ground from the lit up sky

            public Shine(Vector3 direction, float brightness)
            {
                Direction = direction;
                var height = direction.y;  // sine of the angle above the horizon
                Direct = height > 0 ? brightness * 1.275f * Mathf.Exp(-0.21f / height) : 0;
                Sky = brightness * (height > 0
                    ? 0.008f + 0.155f * Mathf.Sqrt(height)
                    : 0.008f * GetTwilight(Mathf.Asin(Mathf.Max(height, -1)) * Mathf.Rad2Deg));
            }

            public float OnGround => Direct * Mathf.Max(Direction.y, 0) + Sky;

            // The longer the way through the air, the redder is the light
            public Color Tint
            {
                get
                {
                    var more = 1 / Mathf.Max(Direction.y, 0.02f) - 1;  // than from straight above
                    return new Color(Mathf.Exp(0.06f * more), 1, Mathf.Exp(-0.12f * more));
                }
            }

            // How bright the sky is compared with sunset, when the sun is below the horizon
            // (Janiczek and DeYoung 1987, Computer Programs for Sun and Moon Illuminance)
            private static float GetTwilight(float degrees)
            {
                var x = degrees / 90;
                if (degrees < -18) return 0;
                var power = degrees > -5 ? ((-858.36f * x - 258.11f) * x + 21.81f) * x
                    : degrees > -12 ? ((-1899.83f * x - 431.69f) * x + 12.17f) * x - 0.18f
                    : ((2797.93f * x + 1447.42f) * x + 262.72f) * x + 10.96f;
                return Mathf.Pow(10, power);
            }
        }

        private static void ApplySky(float exposure, Shine sun, Shine moon, float stars,
                                     float ground)
        {
            var parts = new[] { GetPattern(exposure, sun), GetPattern(exposure, moon) };
            var ambient = new SphericalHarmonicsL2();
            var pixels = new Color[6][];
            for (int face = 0; face < 6; ++face) pixels[face] = new Color[CubeSize * CubeSize];
            ForAllDirections((face, pixel, direction, solidAngle) =>
            {
                var light = Color.white * (exposure * (direction.y > 0 ? stars : ground));
                foreach (var (factor, towards, sunset) in parts)
                {
                    if (direction.y <= 0 || factor <= 0) continue;
                    light += factor * ClearSky(direction, towards) *
                             GetSkyColour(direction, towards, sunset);
                }
                pixels[face][pixel] = light;
                AddLight(ref ambient, light * solidAngle, direction);
            });

            if (!_sky)
            {
                _sky = new Cubemap(CubeSize, GraphicsFormat.R16G16B16A16_SFloat,
                                   TextureCreationFlags.MipChain);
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

        // The formula gives how bright the parts of the sky are compared with each other. Here
        // is the factor to the right brightness, the direction to the brightest part (on the
        // horizon after sunset) and how much of the colours of a sunset there is.
        private static (float, Vector3, float) GetPattern(float exposure, Shine shine)
        {
            if (exposure * shine.Sky < 1e-5f) return (0, Vector3.up, 0);

            var towards = shine.Direction;
            towards.y = Mathf.Max(towards.y, 0);
            towards = towards.normalized;
            float onGround = 0;
            ForAllDirections((face, pixel, direction, solidAngle) =>
            {
                if (direction.y <= 0) return;
                onGround += ClearSky(direction, towards) * direction.y * solidAngle / Mathf.PI;
            });
            return (exposure * shine.Sky / onGround, towards, 1 - Mathf.Clamp01(5 * towards.y));
        }

        private static Color GetSkyColour(Vector3 direction, Vector3 towards, float sunset)
        {
            // Only close to the horizon is there so much air that the sky turns white, or
            // orange around the evening sun
            var blue = 1 - Mathf.Exp(-4.5f * direction.y);
            var near = Mathf.Clamp01(Vector3.Dot(direction, towards));
            var horizon = Color.Lerp(HorizonColour, SunsetColour, sunset * near * near);
            return Color.Lerp(horizon, ZenithColour, blue);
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
