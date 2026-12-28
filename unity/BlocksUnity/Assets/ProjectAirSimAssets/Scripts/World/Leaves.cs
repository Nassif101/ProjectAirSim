// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Lets rays hit leaves where one sees them. The holes between them are only in the picture
    /// on a surface, which rays hit everywhere, but not from behind.
    /// </summary>
    public class Leaves : MonoBehaviour
    {
        private static readonly int Picture = Shader.PropertyToID("_BaseMap");
        private static readonly int HasHoles = Shader.PropertyToID("_AlphaClip");
        private static readonly int Least = Shader.PropertyToID("_Cutoff");

        private static readonly Dictionary<Texture, Holes> Known =
            new Dictionary<Texture, Holes>();

        /// <summary>Where a picture has holes. It repeats in both directions.</summary>
        public class Holes
        {
            private readonly bool[] _isHole;
            private readonly int _width, _height;

            // This also works without a graphics card, but the picture has to be readable
            public Holes(Texture2D picture, float least)
            {
                (_width, _height) = (picture.width, picture.height);
                _isHole = picture.GetPixels32().Select(pixel => pixel.a < 255 * least).ToArray();
            }

            public bool IsAt(Vector2 place) =>
                _isHole[GetPixel(place.y, _height) * _width + GetPixel(place.x, _width)];

            private static int GetPixel(float place, int count) =>
                Mathf.Min((int)(Mathf.Repeat(place, 1) * count), count - 1);
        }

        /// <summary>What rays can hit of all things that look the same.</summary>
        public class Shape
        {
            public Mesh Mesh;

            // For all leaves the first triangle, the one after the last one, and the holes
            public (int First, int End, Holes Holes)[] Leaves;
        }

        private (int First, int End, Holes Holes)[] _leaves;

        /// <summary>Has the same mesh if there are no leaves, otherwise a new one.</summary>
        public static Shape MakeShape(Mesh mesh, Material[] materials)
        {
            var leaves = Enumerable.Range(0, materials.Length)
                .Where(i => IsCutOut(materials[i])).ToArray();
            if (leaves.Length == 0)
                return new Shape { Mesh = mesh, Leaves = new (int, int, Holes)[0] };

            var shape = Instantiate(mesh);
            shape.subMeshCount = mesh.subMeshCount + leaves.Length;
            for (int i = 0; i < leaves.Length; ++i)
            {
                var fromBehind = mesh.GetTriangles(leaves[i]).Reverse().ToArray();
                shape.SetTriangles(fromBehind, mesh.subMeshCount + i);
            }
            return new Shape
            {
                Mesh = shape,
                Leaves = Enumerable.Range(0, shape.subMeshCount).Select(i =>
                {
                    var part = shape.GetSubMesh(i);
                    var kind = i < mesh.subMeshCount ? i : leaves[i - mesh.subMeshCount];
                    return (part.indexStart / 3, (part.indexStart + part.indexCount) / 3,
                            leaves.Contains(kind) ? GetHoles(materials[kind]) : null);
                }).Where(part => part.Item3 != null).ToArray()
            };
        }

        public static void AddCollider(GameObject thing, Shape shape)
        {
            thing.AddComponent<MeshCollider>().sharedMesh = shape.Mesh;
            if (shape.Leaves.Length > 0) thing.AddComponent<Leaves>()._leaves = shape.Leaves;
        }

        public static bool IsHole(RaycastHit hit)
        {
            if (!hit.collider.TryGetComponent<Leaves>(out var leaves)) return false;
            foreach (var (first, end, holes) in leaves._leaves)
            {
                if (hit.triangleIndex < first || hit.triangleIndex >= end) continue;
                return holes.IsAt(hit.textureCoord);
            }
            return false;
        }

        private static bool IsCutOut(Material material) =>
            material.HasProperty(HasHoles) && material.GetFloat(HasHoles) > 0;

        private static Holes GetHoles(Material material)
        {
            var picture = (Texture2D)material.GetTexture(Picture);
            if (!Known.TryGetValue(picture, out var holes))
                Known[picture] = holes = new Holes(picture, material.GetFloat(Least));
            return holes;
        }
    }
}
