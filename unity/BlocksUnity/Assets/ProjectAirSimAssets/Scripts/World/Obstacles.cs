// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using UnityProjectAirSim.Robot;
using UnityProjectAirSim.Sensors;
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
        // How long it can stay unnoticed
        private const float CheckTime = 0.05f;  // s, that a collider is somewhere else
        private const float SearchTime = 1.0f;  // s, that it looks different or is new

        // The simulator leaves out corners of a solid with more of them. A dome with a
        // radius of 10 m would be 0.6 m too low. So it gets the triangles then.
        private const int MaxCorners = 64;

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
            public List<int> Trees;  // the numbers of its trees if it is a terrain
            public Mesh Mesh;   // that it is made of, if the simulator has it
            public Vector3 Position;
            public Quaternion Rotation;
            public Shape Shape;
        }

        // What decides how a collider looks if nobody moves it
        private struct Shape
        {
            public Matrix4x4 Stretch;  // by the scales of its object and the parents
            public Vector3 Center, Size;
            public Object Data;  // of a mesh or a terrain
            public bool IsConvex;

            public bool IsSame(Shape other)
            {
                return IsStretchedLike(other) && Center.Equals(other.Center) &&
                       Size.Equals(other.Size) && ReferenceEquals(Data, other.Data) &&
                       IsConvex == other.IsConvex;
            }

            private bool IsStretchedLike(Shape other)
            {
                float size = 0, change = 0;
                for (int axis = 0; axis < 3; ++axis)
                {
                    size += Stretch.GetColumn(axis).sqrMagnitude;
                    change +=
                        (Stretch.GetColumn(axis) - other.Stretch.GetColumn(axis)).sqrMagnitude;
                }
                return change <= 1e-10f * size;  // turning always changes it a little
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
        private static readonly Dictionary<Mesh, Vector3[]> ConvexPoints =
            new Dictionary<Mesh, Vector3[]>();  // of this search
        private static readonly InteropVector3[] Columns = new InteropVector3[4];

        private static bool _isRunning = false;
        private static int _nextPlace = 0;  // the entry to look at next
        private static int _nextShape = 0;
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
            _nextPlace = 0;
            _nextShape = 0;
            _nextSearch = 0;  // the scripts of the world have not even started yet
            Entries.Clear();
            Order.Clear();
            Meshes.Clear();
            ConvexPoints.Clear();
            Reflectivity.Forget();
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

            CheckNext(ref _nextPlace, CheckTime, false);
            CheckNext(ref _nextShape, SearchTime, true);
        }

        // Looks at so many that it gets through all of them in this time
        private static void CheckNext(ref int next, float time, bool isComplete)
        {
            var part = Mathf.Min(Time.unscaledDeltaTime / time, 1);
            for (int count = Mathf.CeilToInt(part * Order.Count); count > 0; --count)
            {
                if (next >= Order.Count) next = 0;
                var entry = Order[next];
                if (entry.Collider == null)
                {
                    Forget(entry);
                    Entries.Remove(entry.Collider);
                    Order[next] = Order[Order.Count - 1];
                    Order.RemoveAt(Order.Count - 1);
                    if (Order.Count == 0) return;
                    continue;
                }
                Check(entry, isComplete);
                ++next;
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
                if (!Entries.ContainsKey(collider) && !GeneratedWorld.Has(collider))
                    Add(collider);
            }
            ConvexPoints.Clear();
            Reflectivity.Forget();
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
        // the first lines have to be fast. Only a complete check looks at the shape and
        // the layer too.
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
            if (!(entry.Collider is TerrainCollider))
                SetReflectivity(entry.Number, entry.Object);
        }

        // For lasers. The materials of a terrain are not known, so it keeps the usual one.
        private static void SetReflectivity(int number, GameObject seen)
        {
            if (number >= 0)
                PInvokeWrapper.SetObstacleReflectivity(number, Reflectivity.Of(seen));
        }

        // Something can also be hung on a robot or dropped by it. The core moves the actors.
        private static bool CanBeHit(Entry entry)
        {
            return !entry.IsLeaving && !entry.Collider.isTrigger &&
                   IsForRobots(entry.Collider, entry.Object.layer) &&
                   entry.Collider.GetComponentInParent<UnityRobot>(true) == null &&
                   entry.Collider.GetComponentInParent<UnityEnvActor>(true) == null;
        }

        // A collider and its body can make exceptions from what the project says about
        // the layer
        private static bool IsForRobots(Collider collider, int layer)
        {
            const int robots = 1 << RobotLayer;
            int excluded = collider.excludeLayers, included = collider.includeLayers;
            var body = collider.attachedRigidbody;
            if (body != null)
            {
                excluded |= body.excludeLayers;
                included |= body.includeLayers;
            }
            if ((excluded & robots) != 0) return false;
            return (included & robots) != 0 ||
                   !Physics.GetIgnoreLayerCollision(RobotLayer, layer);
        }

        private static void Forget(Entry entry)
        {
            if (!entry.IsSent) return;
            entry.IsSent = false;
            if (entry.Number >= 0) PInvokeWrapper.RemoveObstacle(entry.Number);
            entry.Trees?.ForEach(PInvokeWrapper.RemoveObstacle);
            entry.Trees = null;
            if (entry.Mesh is null) return;
            if (--Meshes[entry.Mesh].Users == 0) Meshes.Remove(entry.Mesh);
            entry.Mesh = null;
        }

        private static Shape GetShape(Collider collider)
        {
            var shape = new Shape { Stretch = ToOwn(collider.transform) };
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
                    shape.Data = mesh.sharedMesh;
                    shape.IsConvex = mesh.convex;
                    break;

                case TerrainCollider terrain when terrain.terrainData != null:
                    shape.Data = terrain.terrainData;
                    shape.Size = terrain.terrainData.size;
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
                case BoxCollider _:
                case SphereCollider _:
                case CapsuleCollider _:
                    return SendSimple(place, collider, GetCenter(collider));

                case CharacterController person:
                    return SendCapsule(place, person.center, 1, person.height,
                                       person.radius);

                case MeshCollider mesh when mesh.sharedMesh != null:
                    return SendMesh(entry, mesh);

                case TerrainCollider terrain when terrain.terrainData != null:
                    entry.Trees = SendTrees(terrain);
                    return SendHeights(terrain);

                case MeshCollider _:
                case TerrainCollider _:
                    return -1;  // it gets its mesh or its heights later

                default:
                    Debug.LogWarning($"Vehicles pass through {place.name}: its " +
                                     $"{collider.GetType().Name} is not supported.");
                    return -1;
            }
        }

        // The same as in the label images
        private static string NameOf(Component part) => Labels.ObjectOf(part).name;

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
                        place, new[] { ToOwn(place).MultiplyVector(center) },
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
            if (collider.convex && mesh.vertexCount <= MaxCorners)
            {
                return SendConvexMesh(place, mesh);
            }
            if (!Meshes.TryGetValue(mesh, out var shared))
            {
                if (!MeshReader.Read(mesh, out var points, out var triangles))
                {
                    return SendUnreadable(place, mesh);
                }
                shared = new SharedMesh
                {
                    Number = PInvokeWrapper.AddObstacleMesh(
                        ToNED(points), points.Length, triangles, triangles.Length / 3)
                };
            }

            entry.Mesh = mesh;
            var number = PInvokeWrapper.PlaceObstacleMesh(NameOf(place), shared.Number,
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

        private static int SendConvexMesh(Transform place, Mesh mesh)
        {
            if (!ConvexPoints.TryGetValue(mesh, out var points))
            {
                if (!MeshReader.Read(mesh, out points, out _)) return SendUnreadable(place, mesh);
                ConvexPoints.Add(mesh, points);
            }
            var own = ToOwn(place);
            return SendPoints(
                place, System.Array.ConvertAll(points, point => own.MultiplyVector(point)), 0);
        }

        // Unity never turns or scales the ground, whatever its object says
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
                NameOf(terrain), UnityTransform.UnityEUNToNED(terrain.transform.position),
                UnityTransform.UnityEUNToNED(data.heightmapScale), count, count,
                heights.AddrOfPinnedObject(), isSolid);
            heights.Free();
            return number;
        }

        // Unity lets vehicles hit the simple colliders of trees, even triggers, but
        // no meshes. It moves and scales each collider with its tree, but turns
        // neither of them.
        private static List<int> SendTrees(TerrainCollider terrain)
        {
            var numbers = new List<int>();
            var data = terrain.terrainData;
            if (data.treeInstanceCount == 0) return numbers;

            var kinds = data.treePrototypes.Select(kind => kind.prefab).ToArray();
            var colliders = kinds.Select(GetTreeColliders).ToArray();
            var origin = terrain.transform.position;
            var turn = terrain.transform.rotation;
            var place = new GameObject().transform;  // of one collider of one tree
            foreach (var tree in data.treeInstances)
            {
                var scale = new Vector3(tree.widthScale, tree.heightScale, tree.widthScale);
                foreach (var collider in colliders[tree.prototypeIndex])
                {
                    var root = kinds[tree.prototypeIndex].transform;
                    var part = collider.transform;
                    var turnBack = Quaternion.Inverse(root.rotation);
                    var center = turnBack * (part.TransformPoint(GetCenter(collider)) -
                                             root.position);
                    center = Vector3.Scale(tree.position, data.size) +
                             Vector3.Scale(scale, center);
                    if (numbers.Count == 0)
                    {
                        // They turn with the terrain, but not if that happens later
                        if (!IsHit(terrain, origin + turn * center)) turn = Quaternion.identity;
                        if (!IsHit(terrain, origin + turn * center))
                        {
                            Debug.Log($"Vehicles pass through the trees of {terrain.name}, " +
                                      "like in Unity. Are its tree colliders switched off?");
                            Object.Destroy(place.gameObject);
                            return numbers;
                        }
                    }
                    place.name = root.name;
                    place.SetPositionAndRotation(origin + turn * center,
                                                 turn * turnBack * part.rotation);
                    place.localScale = Vector3.Scale(scale, part.lossyScale);
                    numbers.Add(SendSimple(place, collider, Vector3.zero));
                    SetReflectivity(numbers.Last(), kinds[tree.prototypeIndex]);
                }
            }
            Object.Destroy(place.gameObject);
            return numbers;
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
            var number = PInvokeWrapper.AddObstacle(
                NameOf(place), ToNED(points), points.Length, radius, GetColumns(place, false));
            if (number < 0)
            {
                Debug.LogWarning($"Vehicles pass through {place.name}: the size or the " +
                                 "place of its collider makes no sense.");
            }
            return number;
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
                hasScale ? place.TransformVector(axis) : place.rotation * axis;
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
