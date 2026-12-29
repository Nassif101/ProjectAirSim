// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using Newtonsoft.Json;
using UnityProjectAirSim.Config;
using UnityProjectAirSim.Robot;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Shows a world that the simulator has made itself, in place of what the loaded Unity
    /// scenes have. Vehicles and lasers hit what the simulator knows about this world, so it
    /// has no colliders, unless there is a robot with wheels.
    /// </summary>
    public static class GeneratedWorld
    {
        // From which part of the height of the picture on something has its first look, its
        // second one, ... Smaller than the last one it is not drawn at all.
        private static readonly float[] LookSizes = { 0.2f, 0.06f, 0.004f };

        private const int GroundPicture = 1024;  // m, how far the terrain looks good

        private static GameObject _world;
        private static Light _sun;  // that is turned off
        private static readonly List<GameObject> Hidden = new List<GameObject>();
        private static readonly List<Object> Made = new List<Object>();
        private static readonly Dictionary<string, Material> Materials =
            new Dictionary<string, Material>();
        private static readonly List<(GameObject Thing, Mesh Shape)> Solid =
            new List<(GameObject, Mesh)>();

        public static bool IsShown => _world != null;

        /// <summary>Whether something belongs to the world that is shown.</summary>
        public static bool Has(Component part) =>
            _world != null && part.transform.IsChildOf(_world.transform);

        /// <summary>
        /// To be called when the simulator has loaded a scene. Without such a world, everything
        /// stays as it is.
        /// </summary>
        public static void Load()
        {
            Unload();
            var json = Marshal.PtrToStringAnsi(PInvokeWrapper.GetWorldJSON());
            if (string.IsNullOrEmpty(json)) return;

            var world = JsonConvert.DeserializeObject<WorldConfig>(json);
            foreach (var root in SceneManager.GetActiveScene().GetRootGameObjects()) Hide(root);
            _world = new GameObject("World");
            AddGround(world.Ground);
            IndoorLight.TurnOn();
            AddThings(world);
            if (world.IsIndoors) TurnOffSun();
            foreach (var lamp in world.Lamps) IndoorLight.AddLamp(lamp, _world.transform);
            if (world.Lamps.Length > 0 && Materials.TryGetValue("lamp", out var surface))
                IndoorLight.SetBrightness(surface, world.Lamps[0]);
            RoomReflections.Draw(_world.GetComponentsInChildren<Light>(),
                                 _world.GetComponentsInChildren<Renderer>());
            AddMovers(world);
            // The numbers of large worlds take 100 MB, and only the graphics card needs them now
            GC.Collect();
        }

        /// <summary>
        /// Lets Unity find out what touches this world. Only robots with wheels need that.
        /// </summary>
        public static void AddColliders()
        {
            foreach (var (thing, shape) in Solid)
                thing.AddComponent<MeshCollider>().sharedMesh = shape;
            if (Solid.Count > 0)
            {
                var ground = _world.GetComponentInChildren<Terrain>();
                ground.gameObject.AddComponent<TerrainCollider>().terrainData = ground.terrainData;
            }
            Solid.Clear();
        }

        public static void Unload()
        {
            if (_world == null) return;

            // It still exists until the end of the frame
            _world.SetActive(false);
            Object.Destroy(_world);
            _world = null;
            Made.ForEach(Object.Destroy);
            Made.Clear();
            Materials.Clear();
            Solid.Clear();
            IndoorLight.TurnOff();
            RoomReflections.TurnOff();
            foreach (var hidden in Hidden.Where(hidden => hidden != null)) hidden.SetActive(true);
            Hidden.Clear();
            if (_sun != null) _sun.enabled = true;
            _sun = null;
            SkyLight.TurnOn();
        }

        // All but the camera, the sun and what runs the simulator
        private static void Hide(GameObject shown)
        {
            if (!shown.activeSelf) return;
            var isNeeded = shown.GetComponentsInChildren<Component>().Any(part =>
                part is Camera || (part is Light light && light == RenderSettings.sun) ||
                (part is MonoBehaviour script &&
                 script.GetType().Assembly == typeof(GeneratedWorld).Assembly));
            if (!isNeeded)
            {
                shown.SetActive(false);
                Hidden.Add(shown);
                return;
            }
            foreach (Transform child in shown.transform) Hide(child.gameObject);
        }

        private static void AddThings(WorldConfig world)
        {
            var models = world.Models.Select((model, number) => model.Looks.Select(
                (count, look) => MakeLook(number, look, count)).ToArray()).ToArray();
            RoomReflections.SetRooms(
                world.Things.Where(thing => thing.Name.StartsWith("Ceiling"))
                    .Select(thing => GetRoom(thing, models[thing.Model][0].Mesh)));
            for (int number = 0; number < world.Things.Length; ++number)
            {
                var thing = world.Things[number];
                var shown = new GameObject(thing.Name);
                shown.transform.SetParent(_world.transform);
                shown.transform.position = ToUnity(thing.Place);
                shown.transform.rotation = UnityTransform.NEDToUnityEUN(new InteropQuaternion(
                    thing.Turn[0], thing.Turn[1], thing.Turn[2], thing.Turn[3]));
                shown.transform.localScale = thing.Size * Vector3.one;
                Solid.Add((shown, models[thing.Model][0].Mesh));
                var place = shown.transform.localToWorldMatrix;
                var looks = models[thing.Model].Select((look, i) =>
                    (AddLight(look.Mesh, number, i, place), look.Materials)).ToArray();
                if (looks.Length == 1)
                {
                    var renderer = AddLook(shown, looks[0]);
                    // The sun is so wide that nothing this thin has a shadow
                    if (thing.Name.StartsWith("Cable"))
                        renderer.shadowCastingMode = ShadowCastingMode.Off;
                    continue;
                }

                var group = shown.AddComponent<LODGroup>();
                group.SetLODs(looks.Select((look, i) =>
                {
                    var part = new GameObject($"Look {i}");
                    part.transform.SetParent(shown.transform, false);
                    var last = i == looks.Length - 1 ? LookSizes.Length - 1 : i;
                    return new LOD(LookSizes[last], new Renderer[] { AddLook(part, look) });
                }).ToArray());
                group.RecalculateBounds();
            }
        }

        // What is below a ceiling, which is as large as its room
        private static Bounds GetRoom(WorldThingConfig thing, Mesh ceiling)
        {
            var lowest = ToUnity(thing.Place) + ceiling.bounds.min;
            var highest = ToUnity(thing.Place) + ceiling.bounds.max;
            var room = new Bounds();
            room.SetMinMax(new Vector3(lowest.x, 0, lowest.z),
                           new Vector3(highest.x, lowest.y, highest.z));
            return room;
        }

        private static Mesh AddLight(Mesh mesh, int thing, int look, Matrix4x4 place)
        {
            var lit = IndoorLight.AddLight(mesh, thing, look, place);
            if (lit == null) return mesh;
            Made.Add(lit);
            return lit;
        }

        private static MeshRenderer AddLook(GameObject shown,
                                            (Mesh Mesh, Material[] Materials) look)
        {
            shown.AddComponent<MeshFilter>().sharedMesh = look.Mesh;
            var renderer = shown.AddComponent<MeshRenderer>();
            renderer.sharedMaterials = look.Materials;
            return renderer;
        }

        // Those who move on their own path. Rooms do not reflect them.
        private static void AddMovers(WorldConfig world)
        {
            foreach (var mover in world.Movers)
            {
                var model = world.Models[mover.Model];
                var body = MakeLook(mover.Model, 0, model.Looks[0]);
                var shown = AddMoving(mover.Name, _world.transform, body);
                var parts = model.Parts.Select((count, part) => AddMoving(
                    mover.Name, shown, MakePartLook(mover.Model, part, count))).ToArray();
                shown.gameObject.AddComponent<UnityEnvActor>().Initialize(
                    mover.Name, parts, body.Mesh.bounds.center);
            }
        }

        // Its label comes from its name
        private static Transform AddMoving(string name, Transform parent,
                                           (Mesh Mesh, Material[] Materials) look)
        {
            look.Mesh.SetUVs(3, new Vector4[look.Mesh.vertexCount]);  // it gets no light in there
            var shown = new GameObject(name);
            shown.transform.SetParent(parent, false);
            AddLook(shown, look);
            Solid.Add((shown, look.Mesh));
            return shown.transform;
        }

        private static (Mesh Mesh, Material[] Materials) MakeLook(int model, int look, int count)
        {
            return MakeMesh(Enumerable.Range(0, count).Select(mesh =>
            {
                PInvokeWrapper.GetWorldMesh(model, look, mesh, out var source);
                return source;
            }).ToArray());
        }

        private static (Mesh Mesh, Material[] Materials) MakePartLook(int model, int part,
                                                                      int count)
        {
            return MakeMesh(Enumerable.Range(0, count).Select(mesh =>
            {
                PInvokeWrapper.GetWorldPartMesh(model, part, mesh, out var source);
                return source;
            }).ToArray());
        }

        // One mesh for all materials
        private static (Mesh Mesh, Material[] Materials) MakeMesh(InteropWorldMesh[] sources)
        {
            var points = new List<Vector3>();
            var normals = new List<Vector3>();
            var picturePlaces = new List<Vector2>();
            var parts = new List<int[]>();
            var materials = new List<Material>();
            foreach (var source in sources)
            {
                var triangles = new int[source.indexCount];
                Marshal.Copy(source.triangles, triangles, 0, triangles.Length);
                // The mirrored axes turn the triangles around
                for (int i = 0; i < triangles.Length; i += 3)
                    (triangles[i + 1], triangles[i + 2]) = (triangles[i + 2], triangles[i + 1]);
                for (int i = 0; i < triangles.Length; ++i) triangles[i] += points.Count;
                parts.Add(triangles);
                points.AddRange(ReadVectors(source.points, source.pointCount));
                normals.AddRange(ReadVectors(source.normals, source.pointCount));
                var places = ReadNumbers(source.picturePlaces, 2 * source.pointCount);
                for (int i = 0; i < places.Length; i += 2)
                    picturePlaces.Add(new Vector2(places[i], places[i + 1]));
                materials.Add(GetMaterial(Marshal.PtrToStringAnsi(source.material)));
            }

            var mesh = new Mesh
            {
                indexFormat = IndexFormat.UInt32, subMeshCount = sources.Length
            };
            Made.Add(mesh);
            mesh.SetVertices(points);
            mesh.SetNormals(normals);
            mesh.SetUVs(0, picturePlaces);
            for (int part = 0; part < parts.Count; ++part) mesh.SetTriangles(parts[part], part);
            mesh.RecalculateTangents();
            return (mesh, materials.ToArray());
        }

        private static Material GetMaterial(string name)
        {
            if (Materials.TryGetValue(name, out var material)) return material;
            var asset = Resources.Load<Material>("World/" + name);
            if (asset == null)
            {
                Debug.LogWarning($"There is no material '{name}' in Resources/World.");
                asset = Resources.Load<Material>("World/plastic_white");
            }
            material = new Material(asset);
            Made.Add(material);
            return Materials[name] = material;
        }

        private static void AddGround(WorldGroundConfig ground)
        {
            if (!PInvokeWrapper.GetWorldGround(out var source)) return;

            var count = ground.Count;
            var depths = ReadNumbers(source.depths, count * count);
            float lowest = depths.Max(), highest = depths.Min();  // they go down
            var height = Mathf.Max(lowest - highest, 1.0f);
            var width = (count - 1) * ground.Step;

            // The first index goes to the north, as in the simulator
            var heights = new float[count, count];
            for (int i = 0; i < depths.Length; ++i)
                heights[i / count, i % count] = (lowest - depths[i]) / height;

            var data = new TerrainData { heightmapResolution = count };
            Made.Add(data);
            data.size = new Vector3(width, height, width);
            data.SetHeights(0, 0, heights);
            data.terrainLayers = ground.Materials.Select(
                name => Resources.Load<TerrainLayer>("World/" + name)).ToArray();
            data.alphamapResolution = count - 1;
            data.SetAlphamaps(0, 0, GetShares(source.shares, count, ground.Materials.Length));
            Made.AddRange(data.alphamapTextures);  // or they would stay in memory

            var terrain = new GameObject("Ground").AddComponent<Terrain>();
            terrain.terrainData = data;
            terrain.transform.SetParent(_world.transform);
            terrain.transform.position = new Vector3(ground.Place[1], -lowest, ground.Place[0]);
            terrain.materialTemplate = Resources.Load<Material>("World/Terrain");
            terrain.heightmapPixelError = 2;
            terrain.basemapDistance = GroundPicture;

            AddPlain(-lowest, ground.Materials[0]);
        }

        // The simulator gives the shares at the corners of the cells, Unity wants them in the
        // middle
        private static float[,,] GetShares(IntPtr source, int count, int materialCount)
        {
            var shares = new byte[count * count * materialCount];
            Marshal.Copy(source, shares, 0, shares.Length);
            var middle = new float[count - 1, count - 1, materialCount];
            for (int north = 0; north < count - 1; ++north)
            {
                for (int east = 0; east < count - 1; ++east)
                {
                    for (int i = 0; i < materialCount; ++i)
                    {
                        var first = (north * count + east) * materialCount + i;
                        var next = first + count * materialCount;
                        middle[north, east, i] =
                            (shares[first] + shares[first + materialCount] + shares[next] +
                             shares[next + materialCount]) / (4 * 255.0f);
                    }
                }
            }
            return middle;
        }

        // What lies beyond the edge of the terrain
        private static void AddPlain(float height, string material)
        {
            const float far = 5000;  // m
            const float below = 0.05f;  // m, or it flickers where the terrain is as low
            var corners = new[]
            {
                new Vector3(-far, 0, -far), new Vector3(-far, 0, far),
                new Vector3(far, 0, far), new Vector3(far, 0, -far)
            };
            var mesh = new Mesh
            {
                vertices = corners,
                uv = corners.Select(corner => new Vector2(corner.x, corner.z)).ToArray(),
                triangles = new[] { 0, 1, 2, 0, 2, 3 }
            };
            Made.Add(mesh);
            mesh.RecalculateNormals();
            mesh.RecalculateTangents();
            mesh.SetUVs(3, new Vector4[corners.Length]);  // no light from a building
            var plain = new GameObject("Ground");
            plain.transform.SetParent(_world.transform);
            plain.transform.position = new Vector3(0, height - below, 0);
            AddLook(plain, (mesh, new[] { GetMaterial(material) }));
            Solid.Add((plain, mesh));
        }

        private static void TurnOffSun()
        {
            _sun = RenderSettings.sun;
            if (_sun != null) _sun.enabled = false;
            SkyLight.TurnOff();
        }

        internal static Vector3 ToUnity(float[] ned) => new Vector3(ned[1], -ned[2], ned[0]);

        private static float[] ReadNumbers(IntPtr source, int count)
        {
            var numbers = new float[count];
            Marshal.Copy(source, numbers, 0, count);
            return numbers;
        }

        private static IEnumerable<Vector3> ReadVectors(IntPtr source, int count)
        {
            var numbers = ReadNumbers(source, 3 * count);
            for (int i = 0; i < numbers.Length; i += 3)
                yield return new Vector3(numbers[i + 1], -numbers[i + 2], numbers[i]);
        }
    }
}
