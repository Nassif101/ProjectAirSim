// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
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
        // The numbers that the simulator gave them
        private static readonly Dictionary<Collider, int> Numbers =
            new Dictionary<Collider, int>();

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
                if (Numbers.Remove(collider, out var number))
                {
                    PInvokeWrapper.RemoveObstacle(number);
                }
            }
        }

        private static int Send(Collider collider, Dictionary<Mesh, int> meshes)
        {
            if (!collider.enabled || collider.isTrigger ||
                collider.GetComponentInParent<UnityRobot>() != null)
            {
                return -1;
            }

            var place = collider.transform;
            switch (collider)
            {
                case BoxCollider box:
                    return SendBox(place, new Bounds(box.center, box.size));

                case SphereCollider sphere:
                    var scale = Abs(place.lossyScale);
                    return SendPoints(
                        place, new[] { place.TransformPoint(sphere.center) },
                        sphere.radius * Mathf.Max(scale.x, scale.y, scale.z));

                case CapsuleCollider capsule:
                    return SendCapsule(place, capsule.center, capsule.direction,
                                       capsule.height, capsule.radius);

                case CharacterController person:
                    return SendCapsule(place, person.center, 1, person.height,
                                       person.radius);

                case MeshCollider mesh when mesh.sharedMesh != null:
                    return SendMesh(place, mesh, meshes);

                default:
                    Debug.LogWarning($"Vehicles pass through {place.name}: its " +
                                     $"{collider.GetType().Name} is not supported.");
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
