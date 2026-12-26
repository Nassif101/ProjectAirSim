// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System.Collections.Generic;
using UnityEngine;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// Says which segmentation ID an object has, and gives it the colour of this ID for the
    /// label images. The graphics card keeps the colour with the object, so this is done
    /// once, when the object appears.
    /// </summary>
    public static class Labels
    {
        private const int NoId = -1;

        /// <summary>
        /// The colour of things that cannot keep one: terrain, the trees on it, particles
        /// </summary>
        public static Color NoLabel => SegmentationPalette.GetColor(
            Terrain.activeTerrain ? IdOf(Terrain.activeTerrain.gameObject) : NoId);

        private static readonly Dictionary<string, int> _ids = new Dictionary<string, int>();
        private static bool _useNames;

        /// <summary>Labels the whole scene.</summary>
        public static void Start(bool useNames)
        {
            _useNames = useNames;
            foreach (var renderer in Object.FindObjectsByType<Renderer>(FindObjectsInactive.Include))
            {
                SetColour(renderer);
            }
        }

        /// <summary>Labels something that has appeared later, with all its parts.</summary>
        public static void Add(GameObject newObject)
        {
            foreach (var renderer in newObject.GetComponentsInChildren<Renderer>(true))
            {
                SetColour(renderer);
            }
        }

        public static int IdOf(GameObject labelled)
        {
            if (!_useNames) return NoId;
            if (!_ids.TryGetValue(labelled.name, out var id))
            {
                _ids[labelled.name] = id = CalculateSegmentationId(labelled.name);
            }
            return id;
        }

        private static void SetColour(Renderer renderer)
        {
            var c = SegmentationPalette.GetColor(IdOf(renderer.gameObject));
            var colour = (uint)(1 << 24 | c.r << 16 | c.g << 8 | c.b);  // see SensorLabels.shader
            if (renderer is MeshRenderer mesh) mesh.SetShaderUserValue(colour);
            else if (renderer is SkinnedMeshRenderer skin) skin.SetShaderUserValue(colour);
        }

        private static int CalculateSegmentationId(string objectName)
        {
            var segName = objectName.ToLower();
            // Calculate a segmentation ID from a hash for each mesh's base name chars
            int segId = 5;
            for (int idx = 0; idx < segName.Length; ++idx)
            {
                var char_num = (int)segName[idx];
                if (char_num < 97) continue;  // ignore numerics and other punctuations
                segId += char_num;
            }
            segId %= 256;
            return segId;
        }
    }
}
