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
        private const int Size = 512;  // pixels, enough for the smallest holes

        private static readonly int Picture = Shader.PropertyToID("_BaseMap");
        private static readonly int HasHoles = Shader.PropertyToID("_AlphaClip");
        private static readonly int Least = Shader.PropertyToID("_Cutoff");

        // By picture, for each pixel whether there is a hole
        private static readonly Dictionary<Texture, bool[]> Holes =
            new Dictionary<Texture, bool[]>();

        /// <summary>What rays can hit of all things that look the same.</summary>
        public class Shape
        {
            public Mesh Mesh;

            // For all leaves the first triangle, the one after the last one, and the holes
            public (int First, int End, bool[] Holes)[] Leaves;
        }

        private (int First, int End, bool[] Holes)[] _leaves;

        /// <summary>Has the same mesh if there are no leaves, otherwise a new one.</summary>
        public static Shape MakeShape(Mesh mesh, Material[] materials)
        {
            var leaves = Enumerable.Range(0, materials.Length)
                .Where(i => IsCutOut(materials[i])).ToArray();
            if (leaves.Length == 0)
                return new Shape { Mesh = mesh, Leaves = new (int, int, bool[])[0] };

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
                var place = hit.textureCoord;
                return holes[GetPixel(place.y) * Size + GetPixel(place.x)];
            }
            return false;
        }

        private static bool IsCutOut(Material material) =>
            material.HasProperty(HasHoles) && material.GetFloat(HasHoles) > 0;

        // Pictures repeat
        private static int GetPixel(float place) =>
            Mathf.Min((int)(Mathf.Repeat(place, 1) * Size), Size - 1);

        private static bool[] GetHoles(Material material)
        {
            var picture = material.GetTexture(Picture);
            if (Holes.TryGetValue(picture, out var holes)) return holes;

            var small = RenderTexture.GetTemporary(Size, Size, 0, RenderTextureFormat.ARGB32);
            Graphics.Blit(picture, small);
            var before = RenderTexture.active;
            RenderTexture.active = small;
            var copy = new Texture2D(Size, Size, TextureFormat.RGBA32, false);
            copy.ReadPixels(new Rect(0, 0, Size, Size), 0, 0);
            RenderTexture.active = before;
            RenderTexture.ReleaseTemporary(small);
            var least = 255 * material.GetFloat(Least);
            holes = copy.GetPixels32().Select(pixel => pixel.a < least).ToArray();
            Destroy(copy);
            return Holes[picture] = holes;
        }
    }
}
