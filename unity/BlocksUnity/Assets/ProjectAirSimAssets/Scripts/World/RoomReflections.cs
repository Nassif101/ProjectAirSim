// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Lets dark windows and shiny floors show the room around them. Unity hands out reflection
    /// probes only while the app has a window, so this has its own: one picture for each room,
    /// from its middle. WorldSurface.shader looks into the one of the room that it faces.
    /// </summary>
    public static class RoomReflections
    {
        private const int MostRooms = 64;  // as in WorldSurface.shader
        private const int Size = 128;  // pixels
        private const int Sizes = 7;  // each one half as large, for surfaces that are rougher
        private const float Needed = 0.2f;  // m, of free space around the camera

        // Where the sides of a cube face, in Unity's order, and what is up on them
        private static readonly (Vector3 Forward, Vector3 Up)[] Sides =
        {
            (Vector3.right, Vector3.up), (Vector3.left, Vector3.up),
            (Vector3.up, Vector3.back), (Vector3.down, Vector3.forward),
            (Vector3.forward, Vector3.up), (Vector3.back, Vector3.up)
        };

        private static readonly int Pictures = Shader.PropertyToID("_RoomPictures");
        private static readonly int Places = Shader.PropertyToID("_RoomPlaces");
        private static readonly int Lowest = Shader.PropertyToID("_RoomLowest");
        private static readonly int Highest = Shader.PropertyToID("_RoomHighest");

        private static bool HasGraphics =>
            SystemInfo.graphicsDeviceType != GraphicsDeviceType.Null;

        private static readonly List<Bounds> Rooms = new List<Bounds>();
        private static RenderTexture _pictures;
        private static CubemapArray _black;
        private static Material _blur;

        /// <summary>Has to be called before the things in the rooms are shown.</summary>
        public static void SetRooms(IEnumerable<Bounds> rooms)
        {
            TurnOff();
            Rooms.AddRange(rooms.Take(MostRooms));
        }

        public static void TurnOff()
        {
            Rooms.Clear();
            if (!HasGraphics) return;
            if (_pictures != null) Object.Destroy(_pictures);
            _pictures = null;
            // A shader draws nothing at all if it misses a picture
            if (_black == null)
            {
                _black = new CubemapArray(1, 1, TextureFormat.RGBA32, false);
                for (int side = 0; side < Sides.Length; ++side)
                    _black.SetPixels(new[] { Color.black }, (CubemapFace)side, 0);
                _black.Apply();
            }
            Shader.SetGlobalTexture(Pictures, _black);
        }

        /// <summary>
        /// The number of the room that a surface faces at a point, from 1 on, or 0 for none.
        /// </summary>
        public static int GetRoom(Vector3 point, Vector3 normal)
        {
            const float ahead = 0.1f;  // m, so that it is out of the wall
            const float reach = 0.05f;  // m, for the frames of doors, which face each other
            var seen = point + ahead * normal;
            for (int i = 0; i < Rooms.Count; ++i)
            {
                var way = seen - Rooms[i].center;
                var half = Rooms[i].extents;
                if (Mathf.Abs(way.x) < half.x + reach && Mathf.Abs(way.y) < half.y + reach &&
                    Mathf.Abs(way.z) < half.z + reach)
                {
                    return i + 1;
                }
            }
            return 0;
        }

        /// <summary>To be called when everything is there that does not move.</summary>
        public static void Draw(Light[] lamps, Renderer[] things)
        {
            if (Rooms.Count == 0 || !HasGraphics) return;
            if (_blur == null)
                _blur = new Material(Resources.Load<Shader>("Shaders/RoomReflections"));
            var places = new Vector4[MostRooms];
            var lowest = new Vector4[MostRooms];
            var highest = new Vector4[MostRooms];
            var camera = MakeCamera();
            var sharp = MakePicture(TextureDimension.Cube, 1);
            _pictures = MakePicture(TextureDimension.CubeArray, Rooms.Count);
            for (int i = 0; i < Rooms.Count; ++i)
            {
                var place = FindPlace(Rooms[i], things);
                // The other rooms are hidden behind walls, and all lamps together would take
                // gigabytes
                camera.farClipPlane = Vector3.Max(Rooms[i].max - place,
                                                  place - Rooms[i].min).magnitude;
                foreach (var lamp in lamps)
                    lamp.enabled = Rooms[i].Contains(lamp.transform.position);
                Draw(camera, place, sharp);
                Blur(sharp, i);
                // Or Unity would take new memory on the graphics card for every picture and keep
                // it for many scenes
                AsyncGPUReadback.Request(sharp).WaitForCompletion();
                places[i] = new Vector4(place.x, place.y, place.z, 1);
                lowest[i] = Rooms[i].min;
                highest[i] = Rooms[i].max;
            }
            foreach (var lamp in lamps) lamp.enabled = true;
            Object.Destroy(sharp);
            Object.Destroy(camera.gameObject);
            Shader.SetGlobalVectorArray(Places, places);
            Shader.SetGlobalVectorArray(Lowest, lowest);
            Shader.SetGlobalVectorArray(Highest, highest);
            Shader.SetGlobalTexture(Pictures, _pictures);
        }

        // In the middle, or below the ceiling if something stands there
        private static Vector3 FindPlace(Bounds room, Renderer[] things)
        {
            var place = room.center;
            if (things.Any(thing => thing.bounds.SqrDistance(place) < Needed * Needed))
                place.y = room.max.y - 2 * Needed;
            return place;
        }

        private static Camera MakeCamera()
        {
            var camera = new GameObject("Reflections").AddComponent<Camera>();
            camera.enabled = false;
            camera.fieldOfView = 90;
            camera.aspect = 1;
            camera.nearClipPlane = 0.05f;
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = Color.black;
            camera.GetUniversalAdditionalCameraData().renderShadows = false;
            return camera;
        }

        private static RenderTexture MakePicture(TextureDimension dimension, int roomCount)
        {
            var isArray = dimension == TextureDimension.CubeArray;
            return new RenderTexture(Size, Size, 0, RenderTextureFormat.ARGBHalf)
            {
                name = "Reflections", dimension = dimension,
                volumeDepth = isArray ? Sides.Length * roomCount : 1,
                useMipMap = true, autoGenerateMips = false, filterMode = FilterMode.Trilinear
            };
        }

        private static void Draw(Camera camera, Vector3 place, RenderTexture picture)
        {
            for (int side = 0; side < Sides.Length; ++side)
            {
                camera.transform.SetPositionAndRotation(
                    place, Quaternion.LookRotation(Sides[side].Forward, Sides[side].Up));
                RenderPipeline.SubmitRenderRequest(camera, new RenderPipeline.StandardRequest
                {
                    destination = picture, face = (CubemapFace)side
                });
            }
            picture.GenerateMips();
        }

        private static void Blur(RenderTexture sharp, int room)
        {
            var commands = CommandBufferPool.Get("Room Reflections");
            commands.SetGlobalTexture("_Room", sharp);
            commands.SetGlobalFloat("_RoomSize", Size);
            for (int size = 0; size < Sizes; ++size)
            {
                commands.SetGlobalFloat("_Size", size);
                for (int side = 0; side < Sides.Length; ++side)
                {
                    var (forward, up) = Sides[side];
                    commands.SetRenderTarget(_pictures, size, CubemapFace.Unknown,
                                             Sides.Length * room + side);
                    commands.SetGlobalVector("_Forward", forward);
                    commands.SetGlobalVector("_Up", up);
                    commands.SetGlobalVector("_Right", Vector3.Cross(up, forward));
                    commands.DrawProcedural(Matrix4x4.identity, _blur, 0,
                                            MeshTopology.Triangles, 3);
                }
            }
            Graphics.ExecuteCommandBuffer(commands);
            CommandBufferPool.Release(commands);
        }
    }
}
