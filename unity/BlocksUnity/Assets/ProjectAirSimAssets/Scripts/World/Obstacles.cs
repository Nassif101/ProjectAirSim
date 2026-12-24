// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using UnityProjectAirSim.Robot;
using UnityEngine;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Tells the simulator what its vehicles can hit. It looks for contacts
    /// itself then, in every simulated step. Unity would only do that 50 times
    /// per real second, however much simulated time that is.
    /// </summary>
    public static class Obstacles
    {
        // The numbers that the simulator gave them. The trees of a terrain have
        // their own.
        private static readonly Dictionary<Collider, List<int>> Numbers =
            new Dictionary<Collider, List<int>>();

        /// <summary>Sends all colliders of the loaded scenes.</summary>
        public static void SendAll()
        {
            PInvokeWrapper.ClearObstacles();
            Numbers.Clear();

            // Always in the same order, so that a simulation can be repeated
            var colliders = new List<(string, Collider)>();
            foreach (var collider in Object.FindObjectsByType<Collider>(
                         FindObjectsInactive.Exclude))
            {
                colliders.Add((GetPath(collider.transform), collider));
            }
            colliders.Sort((a, b) => string.CompareOrdinal(a.Item1, b.Item1));

            var meshes = new Dictionary<Mesh, int>();
            foreach (var (_, collider) in colliders)
            {
                Numbers[collider] = Send(collider, meshes);
            }
        }

        /// <summary>Sends the colliders of a new object.</summary>
        public static void Add(GameObject obj)
        {
            var meshes = new Dictionary<Mesh, int>();
            foreach (var collider in obj.GetComponentsInChildren<Collider>())
            {
                Numbers[collider] = Send(collider, meshes);
            }
        }

        /// <summary>To be called before an object is destroyed.</summary>
        public static void Remove(GameObject obj)
        {
            foreach (var collider in obj.GetComponentsInChildren<Collider>())
            {
                if (Numbers.Remove(collider, out var numbers))
                {
                    numbers.ForEach(PInvokeWrapper.RemoveObstacle);
                }
            }
        }

        private static List<int> Send(Collider collider, Dictionary<Mesh, int> meshes)
        {
            var numbers = new List<int>();
            if (!collider.enabled || collider.isTrigger ||
                collider.GetComponentInParent<UnityRobot>() != null)
            {
                return numbers;
            }

            var place = collider.transform;
            switch (collider)
            {
                case BoxCollider _:
                case SphereCollider _:
                case CapsuleCollider _:
                    numbers.Add(SendSimple(place, collider, GetCenter(collider)));
                    break;

                case CharacterController person:
                    numbers.Add(SendCapsule(place, person.center, 1, person.height,
                                            person.radius));
                    break;

                case MeshCollider mesh when mesh.sharedMesh != null:
                    numbers.Add(SendMesh(place, mesh, meshes));
                    break;

                case TerrainCollider terrain when terrain.terrainData != null:
                    numbers.Add(SendHeights(terrain));
                    SendTrees(terrain, numbers);
                    break;

                default:
                    Debug.LogWarning($"Vehicles pass through {place.name}: its " +
                                     $"{collider.GetType().Name} is not supported.");
                    break;
            }
            return numbers;
        }

        private static Vector3 GetCenter(Collider collider)
        {
            return collider switch
            {
                BoxCollider box => box.center,
                SphereCollider sphere => sphere.center,
                CapsuleCollider capsule => capsule.center,
                _ => Vector3.zero
            };
        }

        // A box, a sphere or a capsule as if it were at another place
        private static int SendSimple(Transform place, Collider collider, Vector3 center)
        {
            switch (collider)
            {
                case BoxCollider box:
                    return SendBox(place, new Bounds(center, box.size));

                case SphereCollider sphere:
                    var scale = Abs(place.lossyScale);
                    return SendPoints(
                        place, new[] { place.TransformPoint(center) },
                        sphere.radius * Mathf.Max(scale.x, scale.y, scale.z));

                case CapsuleCollider capsule:
                    return SendCapsule(place, center, capsule.direction, capsule.height,
                                       capsule.radius);

                default:
                    return -1;
            }
        }

        private static int SendBox(Transform place, Bounds box)
        {
            var corners = new Vector3[8];
            for (int i = 0; i < corners.Length; ++i)
            {
                var side = new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1);
                corners[i] = place.TransformPoint(
                    box.center + Vector3.Scale(box.extents, side));
            }
            return SendPoints(place, corners, 0);
        }

        private static int SendCapsule(Transform place, Vector3 center, int direction,
                                       float height, float radius)
        {
            // Unity makes it as thick as the larger one of the other two scales
            var scale = Abs(place.lossyScale);
            var thickness =
                Mathf.Max(scale[(direction + 1) % 3], scale[(direction + 2) % 3]);
            radius *= thickness;
            var half = Mathf.Max(0.5f * height * scale[direction] - radius, 0);

            var along = Vector3.zero;
            along[direction] = 1;
            var middle = place.TransformPoint(center);
            var end = place.rotation * along * half;
            return SendPoints(place, new[] { middle - end, middle + end }, radius);
        }

        private static int SendMesh(Transform place, MeshCollider collider,
                                    Dictionary<Mesh, int> meshes)
        {
            var mesh = collider.sharedMesh;
            if (!mesh.isReadable)
            {
                Debug.LogError($"{place.name} counts as a box for vehicles, because its " +
                               $"mesh {mesh.name} was imported without Read/Write.");
                return SendBox(place, mesh.bounds);
            }

            if (collider.convex)
            {
                var corners = mesh.vertices;
                place.TransformPoints(corners);
                return SendPoints(place, corners, 0);
            }

            if (!meshes.TryGetValue(mesh, out var number))
            {
                var points = ToNED(mesh.vertices);
                var triangles = mesh.triangles;
                number = PInvokeWrapper.AddObstacleMesh(
                    points, points.Length, triangles, triangles.Length / 3);
                meshes[mesh] = number;
            }
            return PInvokeWrapper.PlaceObstacleMesh(place.name, number, ToNED(place));
        }

        // Unity never turns or scales a terrain, whatever its object says
        private static int SendHeights(TerrainCollider terrain)
        {
            var data = terrain.terrainData;
            var count = data.heightmapResolution;
            var solid = data.GetHoles(0, 0, count - 1, count - 1);
            var isSolid = new byte[solid.Length];
            System.Buffer.BlockCopy(solid, 0, isSolid, 0, isSolid.Length);

            // They are too many to copy them once more
            var heights = GCHandle.Alloc(data.GetHeights(0, 0, count, count),
                                         GCHandleType.Pinned);
            var number = PInvokeWrapper.AddObstacleHeights(
                terrain.name, UnityTransform.UnityEUNToNED(terrain.transform.position),
                UnityTransform.UnityEUNToNED(data.heightmapScale), count, count,
                heights.AddrOfPinnedObject(), isSolid);
            heights.Free();
            return number;
        }

        // Unity lets vehicles hit the simple colliders of trees, even triggers, but
        // no meshes. It moves and scales each collider with its tree, but turns
        // neither of them.
        private static void SendTrees(TerrainCollider terrain, List<int> numbers)
        {
            var data = terrain.terrainData;
            if (data.treeInstanceCount == 0) return;

            var kinds = data.treePrototypes.Select(kind => kind.prefab).ToArray();
            var colliders = kinds.Select(GetTreeColliders).ToArray();
            var place = new GameObject().transform;  // of one collider of one tree
            var isFirst = true;
            foreach (var tree in data.treeInstances)
            {
                var origin = terrain.transform.position +
                             Vector3.Scale(tree.position, data.size);
                var scale = new Vector3(tree.widthScale, tree.heightScale, tree.widthScale);
                foreach (var collider in colliders[tree.prototypeIndex])
                {
                    var root = kinds[tree.prototypeIndex].transform;
                    var part = collider.transform;
                    var turnBack = Quaternion.Inverse(root.rotation);
                    var center = turnBack * (part.TransformPoint(GetCenter(collider)) -
                                             root.position);
                    place.name = root.name;
                    place.SetPositionAndRotation(origin + Vector3.Scale(scale, center),
                                                 turnBack * part.rotation);
                    place.localScale = Vector3.Scale(scale, part.lossyScale);
                    if (isFirst && !IsHit(terrain, place.position))
                    {
                        Debug.Log($"Vehicles pass through the trees of {terrain.name}, " +
                                  "like in Unity. Are its tree colliders switched off?");
                        Object.Destroy(place.gameObject);
                        return;
                    }
                    isFirst = false;
                    numbers.Add(SendSimple(place, collider, Vector3.zero));
                }
            }
            Object.Destroy(place.gameObject);
        }

        private static Collider[] GetTreeColliders(GameObject prefab)
        {
            if (prefab == null) return new Collider[0];
            return prefab.GetComponentsInChildren<Collider>(true)
                .Where(collider => collider.enabled && IsActive(collider.transform) &&
                                   (collider is BoxCollider || collider is SphereCollider ||
                                    collider is CapsuleCollider))
                .ToArray();
        }

        // Prefabs are never active, but their parts can be switched off
        private static bool IsActive(Transform part)
        {
            return part.gameObject.activeSelf &&
                   (part.parent == null || IsActive(part.parent));
        }

        // Whether the tree colliders of a terrain are switched on is only visible in
        // the editor. A ray from below passes through the ground but not through them.
        private static bool IsHit(TerrainCollider terrain, Vector3 centerOfTree)
        {
            const float Way = 1000;
            Physics.SyncTransforms();
            return Physics
                .RaycastAll(centerOfTree + Way * Vector3.down, Vector3.up, Way,
                            Physics.AllLayers)
                .Any(hit => hit.collider == terrain);
        }

        // The solid around these points in the world, made thicker by the radius
        private static int SendPoints(Transform place, Vector3[] points, float radius)
        {
            return PInvokeWrapper.AddObstacle(place.name, ToNED(points), points.Length,
                                              radius);
        }

        private static InteropVector3[] ToNED(Vector3[] points)
        {
            return System.Array.ConvertAll(
                points, point => UnityTransform.UnityEUNToNED(point));
        }

        // The columns are where the axes and the origin of the object are
        private static InteropVector3[] ToNED(Transform place)
        {
            var origin = place.position;
            return new[]
            {
                UnityTransform.UnityEUNToNED(place.TransformVector(Vector3.forward)),
                UnityTransform.UnityEUNToNED(place.TransformVector(Vector3.right)),
                UnityTransform.UnityEUNToNED(place.TransformVector(Vector3.down)),
                UnityTransform.UnityEUNToNED(origin)
            };
        }

        private static Vector3 Abs(Vector3 v)
        {
            return new Vector3(Mathf.Abs(v.x), Mathf.Abs(v.y), Mathf.Abs(v.z));
        }

        private static string GetPath(Transform place)
        {
            var path = $"/{place.GetSiblingIndex():D6}{place.name}";
            return place.parent == null
                       ? $"{place.gameObject.scene.name}{path}"
                       : GetPath(place.parent) + path;
        }
    }
}
