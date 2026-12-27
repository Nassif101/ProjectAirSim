// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System.IO;
using UnityEditor;
using UnityEngine;

namespace UnityProjectAirSim.Editor
{
    /// <summary>
    /// Makes the materials of the worlds that the simulator makes itself. It gives them names
    /// (see core_sim/src/world), and GeneratedWorld looks for a material with the same name in
    /// Resources/World. To be run again when something is changed here, from the menu or with
    /// Unity -batchmode -quit -projectPath unity/BlocksUnity
    ///       -executeMethod UnityProjectAirSim.Editor.WorldMaterials.Make
    /// </summary>
    public static class WorldMaterials
    {
        private const string Pictures = "Assets/ProjectAirSimAssets/WorldPictures/";
        private const string Results = "Assets/ProjectAirSimAssets/Resources/World/";

        [MenuItem("Project AirSim/Make World Materials")]
        public static void Make()
        {
            Directory.CreateDirectory(Results);

            // With pictures that go on and on, and how large these are in m
            MakeMaterial("bark", 0.2f, picture: "bark", size: new Vector2(2.0f, 2.0f));
            MakeMaterial("bark_smooth", 0.2f, picture: "bark_smooth",
                         size: new Vector2(1.1f, 2.2f));
            MakeMaterial("rock", 0.15f, picture: "rock", size: new Vector2(3.0f, 3.0f));
            MakeMaterial("brick", 0.2f, picture: "brick", size: new Vector2(1.0f, 1.0f));
            MakeMaterial("plaster", 0.1f, picture: "plaster", size: new Vector2(2.0f, 2.0f));
            MakeMaterial("tiles", 0.5f, picture: "tiles", size: new Vector2(3.0f, 3.0f));
            MakeMaterial("carpet", 0.05f, picture: "carpet", size: new Vector2(0.6f, 0.6f));
            MakeMaterial("wood_floor", 0.5f, picture: "wood_floor",
                         size: new Vector2(1.7f, 1.7f));
            MakeMaterial("concrete", 0.35f, picture: "concrete", size: new Vector2(3.0f, 3.0f));
            var sheet = new Vector2(2.0f, 2.0f);
            MakeMaterial("sheet_white", 0.4f, new Color(0.88f, 0.88f, 0.86f), "metal_sheet", sheet);
            MakeMaterial("sheet_gray", 0.4f, new Color(0.55f, 0.57f, 0.60f), "metal_sheet", sheet);
            MakeMaterial("sheet_red", 0.4f, new Color(0.48f, 0.12f, 0.10f), "metal_sheet", sheet);
            MakeMaterial("sheet_green", 0.4f, new Color(0.17f, 0.30f, 0.22f), "metal_sheet", sheet);
            MakeMaterial("wood", 0.4f, picture: "wood", size: new Vector2(1.8f, 1.8f));
            MakeMaterial("wood_dark", 0.4f, picture: "wood_dark", size: new Vector2(2.0f, 2.0f));
            MakeMaterial("wood_cut", 0.1f, new Color(1.0f, 0.95f, 0.8f), "wood",
                         new Vector2(1.8f, 1.8f));
            MakeGround("forest_floor", 0.1f, new Vector2(1.5f, 1.5f),
                       new Color(0.88f, 0.92f, 1.00f));
            MakeGround("moss", 0.05f, new Vector2(2.0f, 2.0f), new Color(0.76f, 0.88f, 0.74f));
            MakeGround("soil", 0.05f, new Vector2(2.1f, 2.1f));
            MakeGround("grass", 0.1f, new Vector2(2.0f, 2.0f), new Color(0.80f, 0.96f, 0.82f));
            MakeGround("crop", 0.1f, new Vector2(1.2f, 1.2f), new Color(1.12f, 1.09f, 0.93f),
                       "grass");
            MakeGround("asphalt", 0.2f, new Vector2(2.1f, 2.1f), new Color(1.2f, 1.2f, 1.2f));
            MakeMaterial("straw", 0.05f, new Color(1.27f, 1.24f, 1.10f), "grass",
                         new Vector2(0.8f, 0.8f));
            MakeMaterial("roof_tiles", 0.2f, picture: "roof_tiles",
                         size: new Vector2(2.5f, 2.5f));

            // Cloth with one colour, with the weave of a picture
            var weave = new Vector2(0.27f, 0.27f);
            MakeMaterial("fabric_gray", 0.1f, new Color(0.45f, 0.45f, 0.47f), "fabric", weave);
            MakeMaterial("fabric_blue", 0.1f, new Color(0.16f, 0.25f, 0.42f), "fabric", weave);
            MakeMaterial("fabric_red", 0.1f, new Color(0.45f, 0.12f, 0.11f), "fabric", weave);
            MakeMaterial("fabric_green", 0.1f, new Color(0.20f, 0.32f, 0.20f), "fabric", weave);
            MakeMaterial("fabric_beige", 0.1f, new Color(0.62f, 0.54f, 0.42f), "fabric", weave);
            MakeMaterial("fabric_black", 0.1f, new Color(0.10f, 0.10f, 0.12f), "fabric", weave);
            MakeMaterial("denim", 0.1f, new Color(0.17f, 0.22f, 0.33f), "fabric", weave);

            // Boughs, the holes between the leaves are in the picture
            MakeLeaves("leaves");
            MakeLeaves("needles");

            MakeMaterial("ceiling", 0.1f, new Color(0.88f, 0.88f, 0.86f));
            MakeMaterial("wood_white", 0.5f, new Color(0.86f, 0.86f, 0.84f));
            MakeMaterial("plastic_black", 0.55f, new Color(0.10f, 0.10f, 0.11f));
            MakeMaterial("plastic_white", 0.55f, new Color(0.85f, 0.85f, 0.85f));
            MakeMaterial("plastic_gray", 0.55f, new Color(0.35f, 0.36f, 0.38f));
            MakeMaterial("plastic_blue", 0.55f, new Color(0.08f, 0.25f, 0.55f));
            MakeMaterial("wrap", 0.75f, new Color(0.75f, 0.80f, 0.83f));
            MakeMaterial("paint_blue", 0.5f, new Color(0.10f, 0.22f, 0.48f));
            MakeMaterial("paint_orange", 0.5f, new Color(0.85f, 0.36f, 0.08f));
            MakeMaterial("paint_yellow", 0.5f, new Color(0.92f, 0.70f, 0.08f));
            MakeMaterial("paint_gray", 0.5f, new Color(0.55f, 0.57f, 0.60f));
            MakeMaterial("paint_red", 0.6f, new Color(0.60f, 0.07f, 0.06f));
            MakeMaterial("paint_white", 0.6f, new Color(0.88f, 0.88f, 0.86f));
            MakeMaterial("paint_green", 0.6f, new Color(0.08f, 0.27f, 0.13f));
            MakeMaterial("window", 0.9f, new Color(0.10f, 0.12f, 0.14f));  // dark behind it
            MakeMaterial("leather", 0.5f, new Color(0.30f, 0.18f, 0.10f));
            MakeMaterial("skin_light", 0.35f, new Color(0.87f, 0.68f, 0.57f));
            MakeMaterial("skin_tan", 0.35f, new Color(0.70f, 0.50f, 0.37f));
            MakeMaterial("skin_dark", 0.35f, new Color(0.36f, 0.23f, 0.16f));
            MakeMaterial("hair_black", 0.4f, new Color(0.06f, 0.05f, 0.05f));
            MakeMaterial("hair_brown", 0.4f, new Color(0.25f, 0.16f, 0.10f));
            MakeMaterial("hair_blond", 0.4f, new Color(0.65f, 0.50f, 0.30f));
            MakeMaterial("hair_gray", 0.4f, new Color(0.55f, 0.55f, 0.55f));
            MakeMaterial("paper", 0.1f, new Color(0.90f, 0.89f, 0.85f));
            MakeMaterial("book_red", 0.3f, new Color(0.52f, 0.13f, 0.12f));
            MakeMaterial("book_blue", 0.3f, new Color(0.13f, 0.24f, 0.45f));
            MakeMaterial("book_green", 0.3f, new Color(0.16f, 0.36f, 0.22f));
            MakeMaterial("cardboard", 0.1f, new Color(0.66f, 0.50f, 0.33f));
            MakeMaterial("ceramic", 0.7f, new Color(0.80f, 0.77f, 0.72f));
            MakeMaterial("metal", 0.65f, new Color(0.76f, 0.77f, 0.78f), metallic: 1.0f);
            MakeGlass();
            MakeLamp();
            Save(new Material(Shader.Find("Universal Render Pipeline/Terrain/Lit")),
                 "Terrain.mat");

            AssetDatabase.SaveAssets();
        }

        private static Material MakeMaterial(string name, float smoothness, Color? colour = null,
                                             string picture = null, Vector2? size = null,
                                             float metallic = 0.0f)
        {
            var material = new Material(Shader.Find("Project AirSim/World Surface"));
            material.SetColor("_BaseColor", colour ?? Color.white);
            material.SetFloat("_Smoothness", smoothness);
            material.SetFloat("_Metallic", metallic);
            if (picture != null)
            {
                if (File.Exists(Pictures + picture + ".jpg"))  // cloth has only its weave
                    material.SetTexture("_BaseMap", GetPicture(picture + ".jpg"));
                material.SetTexture("_BumpMap",
                                    GetPicture(picture + "_normal.jpg", isNormal: true));
                material.SetTextureScale("_BaseMap", Vector2.one / (size ?? Vector2.one));
            }
            return Save(material, name + ".mat");
        }

        // For the terrain, and as a material for what lies beyond its edge
        private static void MakeGround(string name, float smoothness, Vector2 size,
                                       Color? colour = null, string picture = null)
        {
            picture ??= name;
            MakeMaterial(name, smoothness, colour, picture, size);
            Save(new TerrainLayer
            {
                diffuseTexture = GetPicture(picture + ".jpg"),
                normalMapTexture = GetPicture(picture + "_normal.jpg", isNormal: true),
                diffuseRemapMax = (colour ?? Color.white).linear,
                tileSize = size,
                smoothness = smoothness
            }, name + ".terrainlayer");
        }

        private static void MakeLeaves(string name)
        {
            var material = MakeMaterial(name, 0.2f);
            material.SetTexture("_BaseMap", GetPicture(name + ".png", hasHoles: true));
            material.SetFloat("_AlphaClip", 1);
            material.SetFloat("_Cutoff", 0.4f);
            material.SetFloat("_Cull", (float)UnityEngine.Rendering.CullMode.Off);
            ConvertToUrp.Finish(material);
        }

        private static void MakeGlass()
        {
            var material = MakeMaterial("glass", 0.95f, new Color(0.75f, 0.85f, 0.85f, 0.12f));
            material.SetFloat("_Surface", 1);  // transparent
            ConvertToUrp.Finish(material);
        }

        // IndoorLight says how bright it is
        private static void MakeLamp()
        {
            var material = MakeMaterial("lamp", 0.1f);
            material.SetColor("_EmissionColor", Color.white);
            material.globalIlluminationFlags =
                MaterialGlobalIlluminationFlags.RealtimeDirectEmission;
            ConvertToUrp.Finish(material);
        }

        private static Texture2D GetPicture(string name, bool isNormal = false,
                                            bool hasHoles = false)
        {
            var importer = (TextureImporter)AssetImporter.GetAtPath(Pictures + name);
            importer.textureType =
                isNormal ? TextureImporterType.NormalMap : TextureImporterType.Default;
            importer.maxTextureSize = 1024;
            importer.anisoLevel = 4;
            if (hasHoles)
            {
                importer.alphaIsTransparency = true;
                importer.mipMapsPreserveCoverage = true;  // or trees get thinner in the distance
                importer.alphaTestReferenceValue = 0.4f;
                importer.wrapMode = TextureWrapMode.Clamp;
                importer.isReadable = true;  // a laser gets through the holes
            }
            importer.SaveAndReimport();
            return AssetDatabase.LoadAssetAtPath<Texture2D>(Pictures + name);
        }

        // Changes the asset if it is already there, so that it keeps its number
        private static T Save<T>(T made, string file) where T : Object
        {
            made.name = Path.GetFileNameWithoutExtension(file);
            var asset = AssetDatabase.LoadAssetAtPath<T>(Results + file);
            if (asset == null)
            {
                AssetDatabase.CreateAsset(made, Results + file);
                asset = made;
            }
            else
            {
                EditorUtility.CopySerialized(made, asset);
            }
            if (asset is Material material) ConvertToUrp.Finish(material);
            EditorUtility.SetDirty(asset);
            return asset;
        }
    }
}
