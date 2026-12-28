// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Guesses how much of the light of a laser scanner comes back from something. Materials in
    /// Unity do not know that, because the light is infrared. Many paints and all plants are
    /// bright in it whatever colour they have, but what is dark mostly stays dark. So this takes
    /// the strongest of the three colours.
    /// </summary>
    public static class Reflectivity
    {
        private const float Usual = 0.5f;  // what the simulator takes if nobody says it
        private const float Least = 0.05f, Most = 0.95f;  // like coal, and like fresh snow
        private const int Samples = 8;  // of a picture, in each direction

        // The names in Unity's own shaders, in those for glTF files and in old ones
        private static readonly string[] Colors = { "_BaseColor", "baseColorFactor", "_Color" };
        private static readonly string[] Pictures = { "_BaseMap", "baseColorTexture", "_MainTex" };

        private static readonly Dictionary<Material, float> Known =
            new Dictionary<Material, float>();

        public static float Of(GameObject thing)
        {
            var look = thing.GetComponentsInChildren<Renderer>()
                .FirstOrDefault(part => part is MeshRenderer || part is SkinnedMeshRenderer);
            if (look == null) return Usual;
            var materials = look.sharedMaterials.Where(material => material != null).ToArray();
            return materials.Length == 0 ? Usual : materials.Average(Of);
        }

        /// <summary>For when materials may have changed.</summary>
        public static void Forget() { Known.Clear(); }

        private static float Of(Material material)
        {
            if (Known.TryGetValue(material, out var known)) return known;

            var color = Color.white;
            var colorName = Colors.FirstOrDefault(material.HasColor);
            if (colorName != null) color = material.GetColor(colorName).linear;
            var pictureName = Pictures.FirstOrDefault(material.HasTexture);
            var picture = pictureName != null ? material.GetTexture(pictureName) : null;
            if (picture != null) color *= GetAverage(picture);
            return Known[material] = Mathf.Clamp(color.maxColorComponent, Least, Most);
        }

        private static Color GetAverage(Texture picture)
        {
            // Without a graphics card nobody can look at it
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
                return new Color(Usual, Usual, Usual);

            var small = RenderTexture.GetTemporary(
                Samples, Samples, 0, GraphicsFormat.R32G32B32A32_SFloat);
            Graphics.Blit(picture, small);
            var request = AsyncGPUReadback.Request(small);
            request.WaitForCompletion();
            var sum = request.GetData<Vector4>()
                .Aggregate(Vector4.zero, (all, sample) => all + sample);
            RenderTexture.ReleaseTemporary(small);
            return sum / (Samples * Samples);
        }
    }
}
