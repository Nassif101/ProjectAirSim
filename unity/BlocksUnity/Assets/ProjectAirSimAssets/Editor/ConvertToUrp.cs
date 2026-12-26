// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using UnityEditor;
using UnityEditor.Rendering;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using UnityGLTF;
using UnityProjectAirSim.Sensors;

namespace UnityProjectAirSim.Editor
{
    /// <summary>
    /// Moves the project from Unity's built-in render pipeline to the Universal Render Pipeline
    /// (URP) and sets how scenes are drawn. All values are here, so this can be run again after
    /// a change of them or with a newer Unity. A second run changes nothing. From the menu or
    /// with
    /// Unity -batchmode -quit -projectPath unity/BlocksUnity
    ///       -executeMethod UnityProjectAirSim.Editor.ConvertToUrp.Convert
    /// </summary>
    public static class ConvertToUrp
    {
        private const string SettingsFolder = "Assets/ProjectAirSimAssets/Settings";
        private const string LabelMaterial = "Assets/ProjectAirSimAssets/Resources/Shaders/SensorLabels.mat";
        private const string MapTile = "Assets/ProjectAirSimAssets/Resources/Prefabs/GISTileGLTF.prefab";
        private static readonly string[] AssetFolders =
        {
            "Assets/BlocksAssets", "Assets/DroneAssets", "Assets/ProjectAirSimAssets"
        };

        // Both greys were copied from the Unreal version, where they are linear numbers. In
        // Unity a material has the sRGB numbers. These are the same greys.
        private static readonly Dictionary<string, Color> Greys = new Dictionary<string, Color>
        {
            { "Assets/BlocksAssets/CubeMaterial.mat", new Color(0.4614f, 0.4614f, 0.4614f) },
            { "Assets/BlocksAssets/GrayMaterial.mat", new Color(0.3310f, 0.3342f, 0.3406f) }
        };

        [MenuItem("Project AirSim/Convert To URP")]
        public static void Convert()
        {
            Directory.CreateDirectory(SettingsFolder);
            AssetDatabase.Refresh();
            MoveGlobalSettings();

            // The order counts, see SensorPictures.cs
            var renderers = new[] { MakeRenderer("Colour", true), MakeRenderer("Data", false) };

            var normal = MakePipeline("Normal", renderers);
            normal.msaaSampleCount = 4;
            normal.mainLightShadowmapResolution = 4096;
            normal.additionalLightsShadowmapResolution = 2048;
            normal.shadowDistance = 400;  // m
            normal.shadowCascadeCount = 4;
            normal.cascade4Split = new Vector3(0.025f, 0.1f, 0.325f);  // the first ends at 10 m
            Set(normal, "m_SoftShadowQuality", (int)SoftShadowQuality.Medium);

            var light = MakePipeline("Light", renderers);
            light.msaaSampleCount = 2;
            light.mainLightShadowmapResolution = 2048;
            light.additionalLightsShadowmapResolution = 1024;
            light.shadowDistance = 160;
            light.shadowCascadeCount = 2;
            light.cascade2Split = 0.125f;  // 20 m
            Set(light, "m_SoftShadowQuality", (int)SoftShadowQuality.Low);

            GraphicsSettings.defaultRenderPipeline = normal;
            SetQualityLevels(("normal", normal), ("light", light));
            PlayerSettings.colorSpace = ColorSpace.Linear;
            foreach (var target in new[]
                     {
                         BuildTarget.StandaloneOSX, BuildTarget.StandaloneWindows64,
                         BuildTarget.StandaloneLinux64
                     })
            {
                // It would melt objects into one, which then have only one label
                PlayerSettings.SetStaticBatchingForPlatform(target, false);
            }

            MakeLabelMaterial();
            ConvertMaterials();
            SetMapTileShader();
            AssetDatabase.SaveAssets();
            Check();
        }

        // Unity has made these two when it opened the project
        private static void MoveGlobalSettings()
        {
            foreach (var name in new[] { "UniversalRenderPipelineGlobalSettings", "DefaultVolumeProfile" })
            {
                if (!File.Exists($"Assets/{name}.asset")) continue;
                var error = AssetDatabase.MoveAsset(
                    $"Assets/{name}.asset", $"{SettingsFolder}/{name}.asset");
                if (error != "") throw new Exception(error);
            }
        }

        private static UniversalRendererData MakeRenderer(string name, bool drawsColour)
        {
            var path = $"{SettingsFolder}/{name}Renderer.asset";
            var renderer = AssetDatabase.LoadAssetAtPath<UniversalRendererData>(path);
            if (!renderer)
            {
                renderer = ScriptableObject.CreateInstance<UniversalRendererData>();
                AssetDatabase.CreateAsset(renderer, path);

                var feature = ScriptableObject.CreateInstance<SensorPicturesFeature>();
                feature.name = nameof(SensorPicturesFeature);
                AssetDatabase.AddObjectToAsset(feature, renderer);
                renderer.rendererFeatures.Add(feature);
            }
            renderer.renderingMode = RenderingMode.ForwardPlus;  // any number of lamps
            // The depth of all objects is drawn before these, and that is all a data image needs
            renderer.opaqueLayerMask = drawsColour ? -1 : 0;
            renderer.transparentLayerMask = drawsColour ? -1 : 0;
            EditorUtility.SetDirty(renderer);
            return renderer;
        }

        private static UniversalRenderPipelineAsset MakePipeline(
            string name, ScriptableRendererData[] renderers)
        {
            var path = $"{SettingsFolder}/{name}Pipeline.asset";
            var pipeline = AssetDatabase.LoadAssetAtPath<UniversalRenderPipelineAsset>(path);
            if (!pipeline)
            {
                pipeline = UniversalRenderPipelineAsset.Create(renderers[0]);
                AssetDatabase.CreateAsset(pipeline, path);
            }

            var settings = new SerializedObject(pipeline);
            var list = settings.FindProperty("m_RendererDataList");
            list.arraySize = renderers.Length;
            for (int i = 0; i < renderers.Length; ++i)
            {
                list.GetArrayElementAtIndex(i).objectReferenceValue = renderers[i];
            }
            settings.ApplyModifiedPropertiesWithoutUndo();

            Set(pipeline, "m_SoftShadowsSupported", 1);
            Set(pipeline, "m_AdditionalLightShadowsSupported", 1);
            pipeline.useAdaptivePerformance = false;  // would change the images when it is warm
            // With more, small things far away have no shadow
            pipeline.shadowDepthBias = 0.4f;
            pipeline.shadowNormalBias = 0.4f;
            EditorUtility.SetDirty(pipeline);
            return pipeline;
        }

        // UnityScene chooses one at the start of the app. Only name and pipeline may differ.
        private static void SetQualityLevels(params (string name, UniversalRenderPipelineAsset pipeline)[] ours)
        {
            var quality = new SerializedObject(
                AssetDatabase.LoadAllAssetsAtPath("ProjectSettings/QualitySettings.asset")[0]);
            var levels = quality.FindProperty("m_QualitySettings");
            levels.MoveArrayElement(levels.arraySize - 1, 0);  // Unity's best
            levels.arraySize = 1;
            levels.arraySize = ours.Length;  // the new ones are copies
            for (int i = 0; i < ours.Length; ++i)
            {
                var level = levels.GetArrayElementAtIndex(i);
                level.FindPropertyRelative("name").stringValue = ours[i].name;
                level.FindPropertyRelative("customRenderPipeline").objectReferenceValue = ours[i].pipeline;
            }

            quality.FindProperty("m_CurrentQuality").intValue = 0;
            var defaults = quality.FindProperty("m_PerPlatformDefaultQuality");
            for (int i = 0; i < defaults.arraySize; ++i)
            {
                defaults.GetArrayElementAtIndex(i).FindPropertyRelative("second").intValue = 0;
            }
            quality.ApplyModifiedPropertiesWithoutUndo();
        }

        // Has to be an asset, or the build would leave out the shader's variant for instancing
        private static void MakeLabelMaterial()
        {
            var material = AssetDatabase.LoadAssetAtPath<Material>(LabelMaterial);
            if (!material)
            {
                material = new Material(Shader.Find("Hidden/SensorLabels"));
                AssetDatabase.CreateAsset(material, LabelMaterial);
            }
            material.enableInstancing = true;
            EditorUtility.SetDirty(material);
        }

        private static void ConvertMaterials()
        {
            var upgraders = MaterialUpgrader.FetchAllUpgradersForPipeline(
                typeof(UniversalRenderPipelineAsset));
            foreach (var (path, material) in OurMaterials())
            {
                if (AssetImporter.GetAtPath(path) is ModelImporter) continue;
                var message = "";
                if (!IsForUrp(material) &&
                    !MaterialUpgrader.Upgrade(
                        material, upgraders,
                        MaterialUpgrader.UpgradeFlags.LogMessageWhenNoUpgraderFound, ref message))
                {
                    Debug.LogError($"{path}: {message}");
                }
                if (Greys.TryGetValue(path, out var grey)) material.SetColor("_BaseColor", grey);
                Finish(material);
                EditorUtility.SetDirty(material);
            }

            // Materials that are part of a model file are made when it is imported
            foreach (var path in Find("t:Model"))
            {
                AssetDatabase.ImportAsset(path, ImportAssetOptions.ForceUpdate);
            }
        }

        // Otherwise done when a person clicks on the material: how it is blended with what is
        // behind it follows from its settings. Without it, snow is drawn as black squares.
        internal static void Finish(Material material)
        {
            var editor = (MaterialEditor)UnityEditor.Editor.CreateEditor(material);
            editor.customShaderGUI?.ValidateMaterial(material);
            UnityEngine.Object.DestroyImmediate(editor);
        }

        private static void SetMapTileShader()
        {
            var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(MapTile);
            var loader = new SerializedObject(prefab.GetComponent<KhronosGLTFComponent>());
            loader.FindProperty("shaderOverride").objectReferenceValue = Shader.Find("Project AirSim/Map Tile");
            loader.ApplyModifiedPropertiesWithoutUndo();
            PrefabUtility.SavePrefabAsset(prefab);
        }

        // What would be wrong in the images without any message when the app runs
        private static void Check()
        {
            var problems = OurMaterials()
                .Where(found => !IsForUrp(found.material))
                .Select(found => $"{found.path} [{found.material.name}] has the shader " +
                                 found.material.shader.name)
                .ToList();
            if (QualitySettings.count != 2) problems.Add($"there are {QualitySettings.count} quality levels");
            if (problems.Count > 0) throw new Exception("Convert To URP: " + string.Join("\n", problems));
            Debug.Log("Convert To URP: done");
        }

        private static IEnumerable<(string path, Material material)> OurMaterials() =>
            from path in Find("t:Material").Concat(Find("t:Model")).Distinct()
            from material in AssetDatabase.LoadAllAssetsAtPath(path).OfType<Material>()
            select (path, material);

        private static IEnumerable<string> Find(string filter) =>
            AssetDatabase.FindAssets(filter, AssetFolders).Select(AssetDatabase.GUIDToAssetPath).Distinct();

        // Asks the shader, as Material.GetTag answers for the pipeline that has run until now
        private static bool IsForUrp(Material material) =>
            Enumerable.Range(0, material.shader.subshaderCount).Any(i =>
                material.shader.FindSubshaderTagValue(i, new ShaderTagId("RenderPipeline")).name ==
                UniversalRenderPipeline.k_ShaderTagName);

        // For the few values that scripts may not set in another way
        private static void Set(UniversalRenderPipelineAsset pipeline, string property, int value)
        {
            var settings = new SerializedObject(pipeline);
            var found = settings.FindProperty(property);
            if (found.propertyType == SerializedPropertyType.Boolean) found.boolValue = value != 0;
            else found.intValue = value;
            settings.ApplyModifiedPropertiesWithoutUndo();
        }
    }
}
