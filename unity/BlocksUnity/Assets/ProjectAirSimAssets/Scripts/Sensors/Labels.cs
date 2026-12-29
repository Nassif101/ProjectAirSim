// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.SceneManagement;
using UnityProjectAirSim.Robot;
using UnityProjectAirSim.World;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// Gives every object the colour of its segmentation ID for the label images. The
    /// simulator decides which ID a name has, so that its laser scanners tell the same ones.
    /// The graphics card keeps the colour with the object, so this is done only when an object
    /// appears or gets another ID.
    /// </summary>
    public static class Labels
    {
        private const int NoId = -1;

        /// <summary>Something with a name of its own, and what of it can be seen</summary>
        public class Entry
        {
            public GameObject Object;
            public string Name;
            public int Id = NoId;
            public readonly List<Renderer> Parts = new List<Renderer>();
        }

        private static readonly Dictionary<GameObject, Entry> Entries =
            new Dictionary<GameObject, Entry>();
        private static bool _areUnique;
        private static int _idsVersion;

        /// <summary>Another number as soon as there are other objects</summary>
        public static int ObjectsVersion { get; private set; }

        /// <summary>
        /// The colour of things that cannot keep one: terrain, the trees on it, particles
        /// </summary>
        public static Color NoLabel
        {
            get
            {
                var terrain = Terrain.activeTerrain;
                return SegmentationPalette.GetColor(
                    terrain && Entries.TryGetValue(terrain.gameObject, out var entry)
                        ? entry.Id : NoId);
            }
        }

        /// <summary>
        /// Labels all objects of the loaded scenes. To be called before anything tells the
        /// simulator their names, because it may change some.
        /// </summary>
        /// <param name="areUnique">Whether no two objects may have the same ID</param>
        public static void Start(bool areUnique)
        {
            Stop();
            _areUnique = areUnique;
            _idsVersion = PInvokeWrapper.GetLabelsVersion();
            Add(Enumerable.Range(0, SceneManager.sceneCount)
                    .SelectMany(i => SceneManager.GetSceneAt(i).GetRootGameObjects())
                    .ToArray());
        }

        /// <summary>Forgets everything until the next scene is there.</summary>
        public static void Stop()
        {
            Entries.Clear();
            ++ObjectsVersion;
        }

        /// <summary>Labels new objects with all their parts.</summary>
        public static void Add(params GameObject[] newObjects)
        {
            var added = new Dictionary<GameObject, Entry>();
            var inOrder = new List<Entry>();
            foreach (var part in newObjects.SelectMany(
                         newObject => newObject.GetComponentsInChildren<Component>(true)))
            {
                if (!(part is Renderer || part is Collider || part is Terrain)) continue;
                // A generated world has hidden what was there before
                if (GeneratedWorld.IsShown && !part.gameObject.activeInHierarchy) continue;
                var whole = ObjectOf(part);
                if (Entries.ContainsKey(whole)) continue;
                if (!added.TryGetValue(whole, out var entry))
                {
                    entry = new Entry { Object = whole, Name = whole.name.Replace('\n', ' ') };
                    added.Add(whole, entry);
                    inOrder.Add(entry);
                }
                if (part is Renderer renderer) entry.Parts.Add(renderer);
            }
            if (_areUnique) MakeNamesUnique(inOrder);
            foreach (var entry in inOrder) Entries.Add(entry.Object, entry);
            SetColours(inOrder, PInvokeWrapper.AddLabels);
            ++ObjectsVersion;
        }

        /// <summary>To be called before an object is destroyed.</summary>
        public static void Remove(GameObject oldObject)
        {
            Forget(Entries.Values.Where(
                entry => entry.Object != null &&
                         entry.Object.transform.IsChildOf(oldObject.transform)));
        }

        /// <summary>To be called before pictures are drawn.</summary>
        public static void Update()
        {
            var version = PInvokeWrapper.GetLabelsVersion();
            if (version == _idsVersion) return;
            _idsVersion = version;
            // A script of the world may have destroyed some
            Forget(Entries.Values.Where(entry => entry.Object == null));
            SetColours(Entries.Values, PInvokeWrapper.GetLabels);
        }

        /// <summary>Whether a new object needs another name than this</summary>
        public static bool IsTaken(string name) => _areUnique && IsKnown(name);

        /// <summary>Those with one of these names. A * in them stands for any letters.</summary>
        public static IEnumerable<Entry> Find(string[] names)
        {
            var entries = Entries.Values.ToArray();
            var fits = new int[entries.Length];
            PInvokeWrapper.CompareNames(Join(entries.Select(entry => entry.Name)),
                                        string.Join("\n", names), fits, fits.Length);
            return entries.Where((entry, i) => fits[i] != 0);
        }

        /// <summary>
        /// The object that something belongs to. The parts of a robot or an environment actor
        /// are no objects of their own, and neither are the levels of detail of an object.
        /// </summary>
        public static GameObject ObjectOf(Component part)
        {
            var robot = part.GetComponentInParent<UnityRobot>(true);
            if (robot != null) return robot.gameObject;
            var actor = part.GetComponentInParent<UnityEnvActor>(true);
            if (actor != null) return actor.gameObject;
            var levels = part.GetComponentInParent<LODGroup>(true);
            return levels != null ? levels.gameObject : part.gameObject;
        }

        // The second Cube becomes Cube_2. The names of a generated world, of robots and of
        // environment actors come from the simulator, so they stay.
        private static void MakeNamesUnique(List<Entry> added)
        {
            var isKnown = Ask(added, PInvokeWrapper.GetLabels).Select(id => id != NoId).ToArray();
            var names = new HashSet<string>(added.Select(entry => entry.Name));
            var taken = new HashSet<string>();
            var numbers = new Dictionary<string, int>();
            for (int i = 0; i < added.Count; ++i)
            {
                var entry = added[i];
                if (GeneratedWorld.Has(entry.Object.transform) ||
                    entry.Object.TryGetComponent<UnityRobot>(out _) ||
                    entry.Object.TryGetComponent<UnityEnvActor>(out _) ||
                    (!isKnown[i] && taken.Add(entry.Name)))
                {
                    continue;
                }
                var wanted = entry.Name;
                if (!numbers.TryGetValue(wanted, out var number)) number = 1;
                do
                {
                    entry.Name = $"{wanted}_{++number}";
                } while (IsKnown(entry.Name) || !names.Add(entry.Name));
                numbers[wanted] = number;
                entry.Object.name = entry.Name;
            }
        }

        private static bool IsKnown(string name)
        {
            var id = new int[1];
            PInvokeWrapper.GetLabels(name, id, 1);
            return id[0] != NoId;
        }

        private static void Forget(IEnumerable<Entry> old)
        {
            var gone = old.ToArray();
            if (gone.Length == 0) return;
            PInvokeWrapper.RemoveLabels(Join(gone.Select(entry => entry.Name)), gone.Length);
            foreach (var entry in gone) Entries.Remove(entry.Object);
            ++ObjectsVersion;
        }

        private static int[] Ask(ICollection<Entry> entries, Action<string, int[], int> labels)
        {
            var ids = new int[entries.Count];
            labels(Join(entries.Select(entry => entry.Name)), ids, ids.Length);
            return ids;
        }

        private static string Join(IEnumerable<string> names) => string.Join("\n", names);

        private static void SetColours(ICollection<Entry> entries,
                                       Action<string, int[], int> labels)
        {
            var ids = Ask(entries, labels);
            int i = 0;
            foreach (var entry in entries)
            {
                entry.Id = ids[i++];
                var c = SegmentationPalette.GetColor(entry.Id);
                var colour = (uint)(1 << 24 | c.r << 16 | c.g << 8 | c.b);  // SensorLabels.shader
                foreach (var part in entry.Parts)
                {
                    if (part == null) continue;  // a script of the world has destroyed it
                    if (part is MeshRenderer mesh) mesh.SetShaderUserValue(colour);
                    else if (part is SkinnedMeshRenderer skin) skin.SetShaderUserValue(colour);
                }
            }
        }
    }
}
