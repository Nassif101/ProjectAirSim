// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System.IO;
using UnityEditor;
using UnityEngine;

namespace UnityProjectAirSim.Editor
{
    /// <summary>
    /// Makes simple objects that tests can spawn, because their images can be calculated:
    /// TestShapes/Cube has sides of 1 m and sharp edges, TestShapes/Leaf is a square of 1 m
    /// whose right half is cut away by its texture. In a project with URP run Convert To URP
    /// afterwards. From the menu or with
    /// Unity -batchmode -quit -projectPath unity/BlocksUnity
    ///       -executeMethod UnityProjectAirSim.Editor.TestShapes.Make
    /// </summary>
    public static class TestShapes
    {
        private const string Folder = "Assets/ProjectAirSimAssets/Resources/TestShapes";

        [MenuItem("Project AirSim/Make Test Shapes")]
        public static void Make()
        {
            Directory.CreateDirectory(Folder);
            AssetDatabase.Refresh();

            var grey = new Material(Shader.Find("Standard")) { name = "Grey" };
            grey.color = new Color(0.4614f, 0.4614f, 0.4614f);  // reflects 18 % of the light
            Save("Cube", PrimitiveType.Cube, grey);

            var half = new Texture2D(2, 1, TextureFormat.RGBA32, false)
            {
                name = "Half", filterMode = FilterMode.Point, wrapMode = TextureWrapMode.Clamp
            };
            half.SetPixels(new[] { Color.white, Color.clear });
            half.Apply();
            var leaf = new Material(Shader.Find("Standard")) { name = "Leaf", mainTexture = half };
            leaf.SetFloat("_Mode", 1);  // cut out
            leaf.EnableKeyword("_ALPHATEST_ON");
            leaf.SetOverrideTag("RenderType", "TransparentCutout");
            leaf.renderQueue = (int)UnityEngine.Rendering.RenderQueue.AlphaTest;
            Save("Leaf", PrimitiveType.Quad, leaf, half);
            AssetDatabase.SaveAssets();
        }

        private static void Save(string name, PrimitiveType type, params Object[] parts)
        {
            var primitive = GameObject.CreatePrimitive(type);
            var from = primitive.GetComponent<MeshFilter>().sharedMesh;
            // A new mesh, so that Unity can also use it for collisions
            var mesh = new Mesh
            {
                name = name, vertices = from.vertices, normals = from.normals, uv = from.uv,
                triangles = from.triangles
            };
            mesh.RecalculateTangents();
            Object.DestroyImmediate(primitive);

            var path = $"{Folder}/{name}.asset";
            AssetDatabase.CreateAsset(mesh, path);
            foreach (var part in parts) AssetDatabase.AddObjectToAsset(part, path);
        }
    }
}
