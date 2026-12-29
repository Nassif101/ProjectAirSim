// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// The objects that a camera does not see. Everybody else sees them, so they are switched
    /// off only while this camera draws.
    /// </summary>
    public class HiddenObjects
    {
        private readonly string[] _names;  // a * in them stands for any letters
        private readonly List<Renderer> _parts = new List<Renderer>();
        private readonly List<Terrain> _terrains = new List<Terrain>();
        private readonly List<Renderer> _hiddenParts = new List<Renderer>();
        private readonly List<(Terrain, bool, bool)> _hiddenTerrains =
            new List<(Terrain, bool, bool)>();
        private int _version = -1;  // of the objects among which the names were looked for

        public HiddenObjects(string[] names) { _names = names ?? new string[0]; }

        public void Hide()
        {
            if (_names.Length == 0) return;
            if (_version != Labels.ObjectsVersion) Find();
            foreach (var part in _parts)
            {
                if (part == null || part.forceRenderingOff) continue;
                part.forceRenderingOff = true;
                _hiddenParts.Add(part);
            }
            foreach (var terrain in _terrains.Where(terrain => terrain != null))
            {
                _hiddenTerrains.Add(
                    (terrain, terrain.drawHeightmap, terrain.drawTreesAndFoliage));
                terrain.drawHeightmap = terrain.drawTreesAndFoliage = false;
            }
        }

        public void ShowAgain()
        {
            foreach (var part in _hiddenParts) part.forceRenderingOff = false;
            _hiddenParts.Clear();
            foreach (var (terrain, drawsGround, drawsTrees) in _hiddenTerrains)
            {
                terrain.drawHeightmap = drawsGround;
                terrain.drawTreesAndFoliage = drawsTrees;
            }
            _hiddenTerrains.Clear();
        }

        private void Find()
        {
            _version = Labels.ObjectsVersion;
            _parts.Clear();
            _terrains.Clear();
            foreach (var entry in Labels.Find(_names))
            {
                _parts.AddRange(entry.Parts);
                if (entry.Object != null && entry.Object.TryGetComponent<Terrain>(out var terrain))
                    _terrains.Add(terrain);
            }
        }
    }
}
