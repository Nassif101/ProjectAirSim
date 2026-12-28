// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using UnityProjectAirSim.Config;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// The light in a building that the simulator has made. Its lamps are lights of Unity, with
    /// shadows. The simulator works out what the surfaces throw on each other, for each point
    /// of their meshes and for each place where a robot can be.
    ///
    /// All light is multiplied with an exposure, as in SkyLight.
    /// </summary>
    public static class IndoorLight
    {
        // Unity cannot shine to the sides, so the light fades out towards them, in degrees
        private const float WidestAngle = 172;
        private const float FadeAngle = 30;  // less at the widest one
        private const float LampSize = 0.56f;  // m, of the bright part of a lamp
        private const float Step = 0.05f;  // m, over which the light hardly changes

        private static readonly int BrightnessOfLux = Shader.PropertyToID("_IndoorLight");
        private static readonly int OwnLight = Shader.PropertyToID("_EmissionColor");

        private static float _exposure;  // 0 outdoors
        private static readonly Dictionary<float, Texture2D> LampPictures =
            new Dictionary<float, Texture2D>();  // by angle

        // Where they were when they last got their light
        private static readonly Dictionary<Component, (Vector3 Place, Renderer[] Parts)> Moving =
            new Dictionary<Component, (Vector3, Renderer[])>();
        private static readonly float[] LightAtPlace = new float[12];
        private static MaterialPropertyBlock _block;

        /// <summary>Has to be called before the things in the building are shown.</summary>
        public static void TurnOn()
        {
            TurnOff();
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null) return;
            var brightness = PInvokeWrapper.MakeWorldLight();  // lux
            if (brightness <= 0) return;

            // Something that reflects 95 % is just not too bright where there is much light
            _exposure = 1 / (0.95f * brightness);
            Shader.SetGlobalFloat(BrightnessOfLux, _exposure);
        }

        public static void TurnOff()
        {
            _exposure = 0;
            Shader.SetGlobalFloat(BrightnessOfLux, 0);
            Moving.Clear();
        }

        /// <summary>
        /// A copy of the mesh for this thing that has the light in it and the rooms that it
        /// reflects, or null if there is no light.
        /// </summary>
        public static Mesh AddLight(Mesh mesh, int thing, int look, Matrix4x4 place)
        {
            if (_exposure <= 0) return null;
            var numbers = new float[3 * mesh.vertexCount];
            if (!PInvokeWrapper.GetWorldLight(thing, look, numbers.Length, numbers)) return null;
            var points = mesh.vertices;
            var normals = mesh.normals;
            var light = new Vector4[mesh.vertexCount];
            for (int i = 0; i < light.Length; ++i)
            {
                var room = RoomReflections.GetRoom(place.MultiplyPoint3x4(points[i]),
                                                   place.MultiplyVector(normals[i]));
                light[i] = new Vector4(numbers[3 * i], numbers[3 * i + 1], numbers[3 * i + 2],
                                       room);
            }
            var lit = Object.Instantiate(mesh);
            lit.SetUVs(3, light);  // for WorldSurface.shader
            return lit;
        }

        /// <summary>Gives something that moves the light at the place where it is.</summary>
        /// <param name="centre">The place that counts, in relation to it.</param>
        public static void LightUp(Component moving, Vector3 centre = default)
        {
            if (_exposure <= 0) return;
            if (!Moving.TryGetValue(moving, out var known))
            {
                known = (Vector3.positiveInfinity, moving.GetComponentsInChildren<Renderer>());
                foreach (var part in known.Parts)
                    part.lightProbeUsage = LightProbeUsage.CustomProvided;
            }
            var place = moving.transform.TransformPoint(centre);
            if (Vector3.Distance(place, known.Place) < Step) return;
            Moving[moving] = (place, known.Parts);

            PInvokeWrapper.GetWorldLightAt(new[] { place.z, place.x, -place.y }, LightAtPlace);
            var light = new SphericalHarmonicsL2();
            for (int colour = 0; colour < 3; ++colour)
            {
                light[colour, 0] = _exposure * LightAtPlace[colour];
                light[colour, 1] = -_exposure * LightAtPlace[9 + colour];  // to those facing up
                light[colour, 2] = _exposure * LightAtPlace[3 + colour];  // to the north
                light[colour, 3] = _exposure * LightAtPlace[6 + colour];  // to the east
            }
            _block ??= new MaterialPropertyBlock();
            foreach (var part in known.Parts.Where(part => part != null))
            {
                part.GetPropertyBlock(_block);
                _block.CopySHCoefficientArraysFrom(new[] { light });
                part.SetPropertyBlock(_block);
            }
        }

        /// <summary>A flat lamp below the ceiling.</summary>
        public static void AddLamp(WorldLampConfig lamp, Transform parent)
        {
            var light = new GameObject("Light").AddComponent<Light>();
            light.transform.SetParent(parent);
            light.transform.SetPositionAndRotation(
                GeneratedWorld.ToUnity(lamp.Place), Quaternion.LookRotation(Vector3.down));
            light.type = LightType.Spot;
            light.spotAngle = Mathf.Min(lamp.Angle, WidestAngle);
            light.innerSpotAngle = lamp.Angle - FadeAngle;
            light.cookie = GetLampPicture(light.spotAngle);
            light.range = lamp.Reach;
            light.color = GetColour(lamp).gamma;
            light.intensity = _exposure * lamp.StraightDown;
            light.shadows = LightShadows.Soft;
        }

        /// <summary>The surface of a lamp, as bright as it has to be for its light.</summary>
        public static void SetBrightness(Material surface, WorldLampConfig lamp)
        {
            surface.SetColor(
                OwnLight, _exposure * lamp.Lumens / (LampSize * LampSize) * GetColour(lamp));
        }

        private static Color GetColour(WorldLampConfig lamp) =>
            new Color(lamp.Color[0], lamp.Color[1], lamp.Color[2]);

        // A flat lamp gives the most light straight down and nothing to the sides. Unity throws
        // this picture into the room, with straight down in the middle.
        private static Texture2D GetLampPicture(float angle)
        {
            if (LampPictures.TryGetValue(angle, out var picture) && picture != null) return picture;
            const int size = 256;  // pixels
            var pixels = new ushort[size * size];
            var edge = Mathf.Tan(0.5f * angle * Mathf.Deg2Rad);
            for (int i = 0; i < pixels.Length; ++i)
            {
                var pixel = new Vector2(i % size + 0.5f, i / size + 0.5f);
                var place = 2.0f / size * pixel - Vector2.one;
                var down = 1 / Mathf.Sqrt(1 + edge * edge * place.sqrMagnitude);  // cosine
                pixels[i] = (ushort)Mathf.RoundToInt(down * ushort.MaxValue);
            }
            picture = new Texture2D(size, size, TextureFormat.R16, false, true)
            {
                name = "Lamp", wrapMode = TextureWrapMode.Clamp
            };
            picture.SetPixelData(pixels, 0);
            picture.Apply();
            LampPictures[angle] = picture;
            return picture;
        }
    }
}
