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
        // How long a change can stay unnoticed
        private const float CheckTime = 0.05f;  // s, of a collider that is known
        private const float SearchTime = 1.0f;  // s, for new ones

        // Most checks only look if it is still there. The others also look at its
        // shape and its layer.
        private const int ChecksPerCompleteCheck = 20;

        // A box is no replacement for a mesh that is larger, for example a landscape
        private const float MaxBoxSize = 20.0f;  // m

        // The layer that new objects have, so also the robots
        private const int RobotLayer = 0;

        // A collider and what the simulator knows about it
        private class Entry
        {
            public Collider Collider;
            public GameObject Object;
            public Transform Place;
            public bool IsLeaving;  // will be destroyed soon
            public bool CanBeHit;   // while it is switched on

            public bool IsSent;
            public int Number;  // that the simulator gave it, -1 if it refused it
            public Mesh Mesh;   // that it is made of, if the simulator has it
            public Vector3 Position;
            public Quaternion Rotation;
            public Shape Shape;
        }

        // What decides how a collider looks if nobody moves it
        private struct Shape
        {
            public Vector3 Scale, Center, Size;
            public Mesh Mesh;
            public bool IsConvex;

            public bool IsSame(Shape other)
            {
                // The scale of something that turns always changes a little
                return (Scale - other.Scale).sqrMagnitude <= 1e-10f * Scale.sqrMagnitude &&
                       Center.Equals(other.Center) && Size.Equals(other.Size) &&
                       ReferenceEquals(Mesh, other.Mesh) && IsConvex == other.IsConvex;
            }
        }

        // A mesh that the simulator has
        private class SharedMesh
        {
            public int Number;
            public int Users;  // it forgets the mesh together with the last one
        }

        private static readonly Dictionary<Collider, Entry> Entries =
            new Dictionary<Collider, Entry>();
        private static readonly List<Entry> Order = new List<Entry>();
        private static readonly Dictionary<Mesh, SharedMesh> Meshes =
            new Dictionary<Mesh, SharedMesh>();
        private static readonly InteropVector3[] Columns = new InteropVector3[4];

        private static bool _isRunning = false;
        private static int _next = 0;  // the entry to check next
        private static int _round = 0;
        private static double _nextSearch = 0;

        /// <summary>
        /// Sends all colliders of the loaded scenes. From then on Update notices what
        /// changes.
        /// </summary>
        public static void SendAll()
        {
            Stop();
            PInvokeWrapper.ClearObstacles();
            _isRunning = true;
            Search();
        }

        /// <summary>Forgets everything until the next scene is there.</summary>
        public static void Stop()
        {
            _isRunning = false;
            _next = 0;
            _nextSearch = 0;  // the scripts of the world have not even started yet
            Entries.Clear();
            Order.Clear();
            Meshes.Clear();
        }

        /// <summary>
        /// Looks for changes. To be called in every frame. It does not look at
        /// everything each time, so that large worlds do not slow Unity down.
        /// </summary>
        public static void Update()
        {
            if (!_isRunning) return;

            var now = Time.realtimeSinceStartupAsDouble;
            if (now >= _nextSearch)
            {
                Search();
                _nextSearch = now + SearchTime;
            }

            var part = Mathf.Min(Time.unscaledDeltaTime / CheckTime, 1);
            for (int count = Mathf.CeilToInt(part * Order.Count); count > 0; --count)
            {
                if (_next >= Order.Count)
                {
                    _next = 0;
                    ++_round;
                }
                var entry = Order[_next];
                if (entry.Collider == null)
                {
                    Forget(entry);
                    Entries.Remove(entry.Collider);
                    Order[_next] = Order[Order.Count - 1];
                    Order.RemoveAt(Order.Count - 1);
                    if (Order.Count == 0) break;
                    continue;
                }
                Check(entry, (_next + _round) % ChecksPerCompleteCheck == 0);
                ++_next;
            }
        }

        /// <summary>
        /// Sends the colliders of a new object. Without this it takes up to a second
        /// until they are noticed.
        /// </summary>
        public static void Add(GameObject obj)
        {
            if (!_isRunning) return;
            foreach (var collider in obj.GetComponentsInChildren<Collider>())
            {
                Add(collider);
            }
        }

        /// <summary>To be called before an object is destroyed.</summary>
        public static void Remove(GameObject obj)
        {
            foreach (var collider in obj.GetComponentsInChildren<Collider>(true))
            {
                if (!Entries.TryGetValue(collider, out var entry)) continue;
                entry.IsLeaving = true;
                Forget(entry);
            }
        }

        private static void Search()
        {
            foreach (var collider in Object.FindObjectsByType<Collider>(
                         FindObjectsInactive.Exclude))
            {
                if (!Entries.ContainsKey(collider)) Add(collider);
            }
        }

        private static void Add(Collider collider)
        {
            if (!Entries.TryGetValue(collider, out var entry))
            {
                entry = new Entry
                {
                    Collider = collider,
                    Object = collider.gameObject,
                    Place = collider.transform
                };
                Entries.Add(collider, entry);
                Order.Add(entry);
            }
            entry.IsLeaving = false;
            Check(entry, true);
        }

        // Tells the simulator what has changed. Most of the time that is nothing, so
        // the first lines have to be fast.
        private static void Check(Entry entry, bool isComplete)
        {
            if (!entry.Collider.enabled || !entry.Object.activeInHierarchy)
            {
                Forget(entry);
                return;
            }
            entry.Place.GetPositionAndRotation(out var position, out var rotation);
            var hasMoved = !position.Equals(entry.Position) || !rotation.Equals(entry.Rotation);
            if (!isComplete && !hasMoved && entry.IsSent == entry.CanBeHit) return;

            entry.Position = position;
            entry.Rotation = rotation;
            entry.CanBeHit = CanBeHit(entry);
            if (!entry.CanBeHit ||
                (isComplete && entry.IsSent && !GetShape(entry.Collider).IsSame(entry.Shape)) ||
                (hasMoved && entry.IsSent && entry.Number >= 0 &&
                 !PInvokeWrapper.MoveObstacle(entry.Number, GetColumns(entry))))
            {
                Forget(entry);
            }
            if (!entry.CanBeHit || entry.IsSent) return;

            entry.IsSent = true;
            entry.Shape = GetShape(entry.Collider);
            entry.Number = Send(entry);
        }

        // Something can also be hung on a robot or dropped by it
        private static bool CanBeHit(Entry entry)
        {
            return !entry.IsLeaving && !entry.Collider.isTrigger &&
                   IsForRobots(entry.Collider, entry.Object.layer) &&
                   entry.Collider.GetComponentInParent<UnityRobot>(true) == null;
        }

        // A collider can make exceptions from what the project says about its layer
        private static bool IsForRobots(Collider collider, int layer)
        {
            const int robots = 1 << RobotLayer;
            if ((collider.excludeLayers & robots) != 0) return false;
            return (collider.includeLayers & robots) != 0 ||
                   !Physics.GetIgnoreLayerCollision(RobotLayer, layer);
        }

        private static void Forget(Entry entry)
        {
            if (!entry.IsSent) return;
            entry.IsSent = false;
            if (entry.Number >= 0) PInvokeWrapper.RemoveObstacle(entry.Number);
            if (entry.Mesh is null) return;
            if (--Meshes[entry.Mesh].Users == 0) Meshes.Remove(entry.Mesh);
            entry.Mesh = null;
        }

        private static Shape GetShape(Collider collider)
        {
            var shape = new Shape { Scale = collider.transform.lossyScale };
            switch (collider)
            {
                case BoxCollider box:
                    shape.Center = box.center;
                    shape.Size = box.size;
                    break;

                case SphereCollider sphere:
                    shape.Center = sphere.center;
                    shape.Size.x = sphere.radius;
                    break;

                case CapsuleCollider capsule:
                    shape.Center = capsule.center;
                    shape.Size =
                        new Vector3(capsule.radius, capsule.height, capsule.direction);
                    break;

                case CharacterController person:
                    shape.Center = person.center;
                    shape.Size = new Vector3(person.radius, person.height, 1);
                    break;

                case MeshCollider mesh:
                    shape.Mesh = mesh.sharedMesh;
                    shape.IsConvex = mesh.convex;
                    break;
            }
            return shape;
        }

        // Returns the number that the simulator gave it, or -1
        private static int Send(Entry entry)
        {
            var collider = entry.Collider;
            var place = collider.transform;
            switch (collider)
            {
                case BoxCollider box:
                    return SendBox(place, new Bounds(box.center, box.size));

                case SphereCollider sphere:
                    var scale = Abs(place.lossyScale);
                    return SendPoints(
                        place, new[] { ToOwn(place).MultiplyVector(sphere.center) },
                        sphere.radius * Mathf.Max(scale.x, scale.y, scale.z));

                case CapsuleCollider capsule:
                    return SendCapsule(place, capsule.center, capsule.direction,
                                       capsule.height, capsule.radius);

                case CharacterController person:
                    return SendCapsule(place, person.center, 1, person.height,
                                       person.radius);

                case MeshCollider mesh when mesh.sharedMesh != null:
                    return SendMesh(entry, mesh);

                case MeshCollider _:
                    return -1;  // it gets its mesh later

                default:
                    Debug.LogWarning($"Vehicles pass through {place.name}: its " +
                                     $"{collider.GetType().Name} is not supported.");
                    return -1;
            }
        }

        private static int SendBox(Transform place, Bounds box)
        {
            var own = ToOwn(place);
            var corners = new Vector3[8];
            for (int i = 0; i < corners.Length; ++i)
            {
                var side = new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1);
                corners[i] =
                    own.MultiplyVector(box.center + Vector3.Scale(box.extents, side));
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
            var end = Vector3.zero;
            end[direction] = Mathf.Max(0.5f * height * scale[direction] - radius, 0);
            var middle = ToOwn(place).MultiplyVector(center);
            return SendPoints(place, new[] { middle - end, middle + end }, radius);
        }

        private static int SendMesh(Entry entry, MeshCollider collider)
        {
            var place = entry.Place;
            var mesh = collider.sharedMesh;
            if (collider.convex || !Meshes.TryGetValue(mesh, out var shared))
            {
                if (!MeshReader.Read(mesh, out var points, out var triangles))
                {
                    return SendUnreadable(place, mesh);
                }
                if (collider.convex)
                {
                    var own = ToOwn(place);
                    for (int i = 0; i < points.Length; ++i)
                        points[i] = own.MultiplyVector(points[i]);
                    return SendPoints(place, points, 0);
                }
                shared = new SharedMesh
                {
                    Number = PInvokeWrapper.AddObstacleMesh(
                        ToNED(points), points.Length, triangles, triangles.Length / 3)
                };
            }

            entry.Mesh = mesh;
            var number = PInvokeWrapper.PlaceObstacleMesh(place.name, shared.Number,
                                                          GetColumns(entry));
            if (number < 0)
            {
                Debug.LogWarning($"Vehicles pass through {place.name}: its mesh " +
                                 $"{mesh.name} has no triangles.");
                entry.Mesh = null;
                return -1;
            }
            ++shared.Users;
            Meshes[mesh] = shared;
            return number;
        }

        private static int SendUnreadable(Transform place, Mesh mesh)
        {
            var size = Vector3.Scale(mesh.bounds.size, Abs(place.lossyScale));
            var isSmall = Mathf.Max(size.x, size.y, size.z) <= MaxBoxSize;
            Debug.LogError(
                (isSmall ? $"{place.name} is only a box for vehicles"
                         : $"Vehicles pass through {place.name}") +
                $", because its mesh {mesh.name} cannot be read. Select the file of the " +
                "mesh in the Unity editor, switch on Read/Write in the tab Model of the " +
                "Inspector and build the app again.");
            return isSmall ? SendBox(place, mesh.bounds) : -1;
        }

        // The solid around these points, made thicker by the radius. They are seen
        // from the object, but with its scale.
        private static int SendPoints(Transform place, Vector3[] points, float radius)
        {
            return PInvokeWrapper.AddObstacle(place.name, ToNED(points), points.Length,
                                              radius, GetColumns(place, false));
        }

        // Gives points of an object its scale, but does not turn or shift them
        private static Matrix4x4 ToOwn(Transform place)
        {
            return Matrix4x4.Rotate(Quaternion.Inverse(place.rotation)) *
                   place.localToWorldMatrix;
        }

        private static InteropVector3[] ToNED(Vector3[] points)
        {
            return System.Array.ConvertAll(
                points, point => UnityTransform.UnityEUNToNED(point));
        }

        private static InteropVector3[] GetColumns(Entry entry)
        {
            return GetColumns(entry.Place, entry.Mesh is not null);
        }

        // The columns are where the axes and the origin of the object are. A solid
        // already has its scale.
        private static InteropVector3[] GetColumns(Transform place, bool hasScale)
        {
            Vector3 GetAxis(Vector3 axis) =>
                hasScale ? place.TransformVector(axis) : place.TransformDirection(axis);
            Columns[0] = UnityTransform.UnityEUNToNED(GetAxis(Vector3.forward));
            Columns[1] = UnityTransform.UnityEUNToNED(GetAxis(Vector3.right));
            Columns[2] = UnityTransform.UnityEUNToNED(GetAxis(Vector3.down));
            Columns[3] = UnityTransform.UnityEUNToNED(place.position);
            return Columns;
        }

        private static Vector3 Abs(Vector3 v)
        {
            return new Vector3(Mathf.Abs(v.x), Mathf.Abs(v.y), Mathf.Abs(v.z));
        }
    }
}
