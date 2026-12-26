// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System.Collections.Generic;
using System.Text.RegularExpressions;
using UnityProjectAirSim;
using UnityProjectAirSim.Config;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnityProjectAirSim.Sensors
{
    /*
     * MonoBehaviour class that is attached to cameras in the scene.
     * Used for applying image filters based on settings.json or Image request by
     * the client to record the data. The three filters, Depth, Segment and Vision
     * are supported as in Unreal. Note : Most of the code is based on Unity's
     * Image Synthesis project
     */

    public class CameraFiltersScript : MonoBehaviour
    {
        public ImageType effect;
        public Shader effectsShader;

        public static Dictionary<string, int> segmentationIds =
            new Dictionary<string, int>();

        /// <summary>
        /// Whether the scene gives every object an ID that is made from its name. Without that
        /// they all have -1.
        /// </summary>
        public static bool AreIdsMadeFromNames { get; set; }

        private void Start()
        {
            if (!effectsShader) effectsShader = Shader.Find("Hidden/CameraEffects");
            var renderers = FindObjectsOfType<Renderer>();
            var mpb = new MaterialPropertyBlock();
            foreach (var r in renderers)
            {
                var id = r.gameObject.GetEntityId().GetHashCode();
                var layer = r.gameObject.layer;

                mpb.SetColor("_ObjectColor", SegmentationPalette.GetColor(id));
                mpb.SetColor("_CategoryColor", ColorEncoding.EncodeLayerAsColor(layer));
                r.SetPropertyBlock(mpb);
            }
        }

        public void SetShaderEffect(Camera camera, CameraCaptureConfig settings)
        {
            effect = settings.ImageType;
            Shader.SetGlobalFloat("_MaxDepth", settings.MaxDepthMeters);
            // Two cameras 0.25 m apart, as in the Unreal version
            Shader.SetGlobalFloat("_DisparityAt1m", 0.25f * camera.projectionMatrix.m00 / 2);
            UpdateCameraEffect(camera);
        }

        public static void InitializeSegmentationIdsDict()
        {
            // Initialize segmentation IDs as -1 to indicate un-set
            segmentationIds.Clear();
            var renderers = FindObjectsOfType<Renderer>();
            foreach (var r in renderers)
            {
                // Note: There could be multiple renderers for the same
                // GameObject name, so just add once to the map since they
                // represent the same segmentation object.
                if (!segmentationIds.ContainsKey(r.gameObject.name))
                {
                    segmentationIds.Add(r.gameObject.name, -1);
                }
            }
        }

        public static bool SetSegmentationId(string objectName, int segmentationId,
                                             bool isNameRegex)
        {
            List<string> keyList = new List<string>(segmentationIds.Keys);
            if (isNameRegex)
            {
                bool isValueSet = false;
                foreach (string s in keyList)
                {
                    // TODO Regex doesn't match for names with parentheses,
                    // need to fix handling these
                    if (!Regex.IsMatch(s, objectName))
                    {
                        continue;
                    }
                    segmentationIds[s] = segmentationId;
                    isValueSet = true;
                }
                return isValueSet;
            }

            if (!segmentationIds.ContainsKey(objectName))
            {
                return false;
            }
            segmentationIds[objectName] = segmentationId;
            return true;
        }

        public static int GetSegmentationId(string objectName)
        {
            if (segmentationIds.ContainsKey(objectName))
            {
                return segmentationIds[objectName];
            }
            return -1;
        }

        public static void AddNewObject(string objectName)
        {
            segmentationIds[objectName] =
                AreIdsMadeFromNames ? CalculateSegmentationId(objectName) : -1;
        }

        public static int CalculateSegmentationId(string objectName)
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

        private void SetSegmentationEffect(Camera camera)
        {
            var renderers = FindObjectsOfType<Renderer>();
            var mpb = new MaterialPropertyBlock();
            foreach (var r in renderers)
            {
                var id = GetSegmentationId(r.gameObject.name);
                var layer = r.gameObject.layer;

                mpb.SetColor("_ObjectColor", SegmentationPalette.GetColor(id));
                mpb.SetColor("_CategoryColor", ColorEncoding.EncodeLayerAsColor(layer));
                r.SetPropertyBlock(mpb);
            }

            SetReplacementEffect(camera, Color.black);
        }

        private void SetReplacementEffect(Camera camera, Color sky)
        {
            camera.renderingPath = RenderingPath.Forward;
            SetupCameraWithReplacementShader(camera, (int)effect, sky);
        }

        private void ResetCameraEffects(Camera camera)
        {
            camera.renderingPath = RenderingPath.UsePlayerSettings;
            camera.clearFlags = CameraClearFlags.Skybox;
            camera.SetReplacementShader(null, null);
        }

        private void SetupCameraWithReplacementShader(Camera camera, int mode,
                                                      Color clearColor)
        {
            var cb = new CommandBuffer();
            cb.SetGlobalFloat("_OutputMode", (int)mode);
            camera.AddCommandBuffer(CameraEvent.BeforeForwardOpaque, cb);
            camera.AddCommandBuffer(CameraEvent.BeforeFinalPass, cb);
            // With "" everything would be drawn as if it had no holes
            camera.SetReplacementShader(effectsShader, "RenderType");
            camera.backgroundColor = clearColor;
            camera.clearFlags = CameraClearFlags.SolidColor;
        }

        private void UpdateCameraEffect(Camera camera)
        {
            if (!camera)
            {
                return;
            }
            camera.RemoveAllCommandBuffers();
            switch (effect)
            {
                case ImageType.Scene:
                    ResetCameraEffects(camera);
                    break;

                case ImageType.Segmentation:
                    SetSegmentationEffect(camera);
                    break;

                case ImageType.DepthVis:
                    SetReplacementEffect(camera, Color.white);
                    break;

                default:
                    SetReplacementEffect(camera, Color.black);  // a distance of 0 is the sky
                    break;
            }
        }
    }
}