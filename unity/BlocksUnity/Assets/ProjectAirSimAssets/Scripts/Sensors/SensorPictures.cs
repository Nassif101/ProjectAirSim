// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System.Linq;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnityEngine.Rendering.Universal;
using UnityProjectAirSim.Config;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// The pictures of a UnityCamera that have the same size and viewing angle. They are drawn
    /// together: the scene is searched only once for what the camera sees. Sits on a hidden
    /// camera that never draws by itself.
    /// </summary>
    [RequireComponent(typeof(Camera))]
    public class SensorPictures : MonoBehaviour
    {
        // Places in the renderer list of the pipeline assets, see ConvertToUrp.cs
        private const int ColourRenderer = 0;
        private const int DataRenderer = 1;  // draws no light, no shadows and no sky

        public const float NearClipPlane = 0.01f;  // TODO Confirm if this matches Unreal default
        public const float FarClipPlane = 10000.0f;  // TODO Confirm if this matches Unreal default
        private const float StereoBaseline = 0.25f;  // m, for DisparityNormalized

        public static readonly int SourceId = Shader.PropertyToID("_Source");
        public static readonly int DepthId = Shader.PropertyToID("_Depth");

        private static Material _material, _labelMaterial;
        public static Material Material => _material
            ? _material
            : _material = new Material(Resources.Load<Shader>("Shaders/SensorPictures"));
        public static Material LabelMaterial => _labelMaterial
            ? _labelMaterial
            : _labelMaterial = Resources.Load<Material>("Shaders/SensorLabels");

        private readonly RTHandle[] _pictures = new RTHandle[(int)ImageType.Count];
        private Camera _camera;
        private RenderTexture _light;  // what falls through the lens, as linear light
        private HiddenObjects _hidden;

        public CameraCaptureConfig[] Settings { get; private set; }
        public MaterialPropertyBlock Values { get; private set; }
        public bool HasData { get; private set; }

        public bool Has(ImageType type) => _pictures[(int)type] != null;
        public RTHandle Picture(ImageType type) => _pictures[(int)type];

        // Always 4 bytes for a pixel
        public static GraphicsFormat FormatOf(ImageType type) => type switch
        {
            ImageType.Scene => GraphicsFormat.R8G8B8A8_SRGB,
            ImageType.DepthPlanar => GraphicsFormat.R32_SFloat,  // m
            ImageType.DepthPerspective => GraphicsFormat.R32_SFloat,  // m
            _ => GraphicsFormat.R8G8B8A8_UNorm  // exactly the values that the client gets
        };

        public void Open(CameraCaptureConfig[] settings, float verticalFov, HiddenObjects hidden)
        {
            Settings = settings;
            _hidden = hidden;
            int width = settings[0].Width, height = settings[0].Height;
            foreach (var type in settings.Select(s => s.ImageType))
            {
                _pictures[(int)type] = RTHandles.Alloc(
                    new RenderTexture(width, height, FormatOf(type), GraphicsFormat.None),
                    transferOwnership: true);
                HasData |= type != ImageType.Scene;
            }

            // URP draws in the format of this texture. With 8 bits everything brighter than
            // white would be lost before the picture is made. The depth has 32 bits, enough for
            // a few millimetres at 5 km.
            bool hasColour = Has(ImageType.Scene);
            _light = new RenderTexture(
                width, height,
                hasColour ? GraphicsFormat.R16G16B16A16_SFloat : GraphicsFormat.R8G8B8A8_UNorm,
                GraphicsFormat.D32_SFloat_S8_UInt)
            {
                antiAliasing = hasColour ? UniversalRenderPipeline.asset.msaaSampleCount : 1
            };

            _camera = GetComponent<Camera>();
            _camera.enabled = false;  // draws only when an image is due
            _camera.nearClipPlane = NearClipPlane;
            _camera.farClipPlane = FarClipPlane;
            _camera.fieldOfView = verticalFov;
            _camera.aspect = (float)width / height;
            _camera.clearFlags = hasColour ? CameraClearFlags.Skybox : CameraClearFlags.SolidColor;

            var urp = _camera.GetUniversalAdditionalCameraData();
            urp.SetRenderer(hasColour ? ColourRenderer : DataRenderer);
            urp.renderShadows = hasColour;

            // Where a pixel lies 1 m ahead of the camera
            var lens = _camera.projectionMatrix;
            Values = new MaterialPropertyBlock();
            Values.SetVector("_Ray", new Vector4(
                2 / (width * lens.m00), 2 / (height * lens.m11),
                (lens.m02 - 1) / lens.m00, (lens.m12 - 1) / lens.m11));
            Values.SetFloat("_DisparityAt1m", StereoBaseline * lens.m00 / 2);
            Values.SetFloat("_MaxDepth", settings.FirstOrDefault(
                s => s.ImageType == ImageType.DepthVis)?.MaxDepthMeters ?? 1);

            Draw();  // the first time takes long, so not while someone waits for an image
        }

        /// <summary>
        /// Draws all pictures as everything stands now. The graphics card may still be busy
        /// with them afterwards, but nothing that moves later changes them.
        /// </summary>
        public void Draw()
        {
            Labels.Update();
            Values.SetVector("_NoLabel", (Vector4)Labels.NoLabel);
            _hidden.Hide();
            RenderPipeline.SubmitRenderRequest(
                _camera, new RenderPipeline.StandardRequest { destination = _light });
            _hidden.ShowAgain();

            if (!Has(ImageType.Scene)) return;
            Values.SetTexture(SourceId, _light);
            var commands = CommandBufferPool.Get("Scene");
            commands.SetRenderTarget(Picture(ImageType.Scene));
            commands.DrawProcedural(Matrix4x4.identity, Material, (int)ImageType.Scene,
                                    MeshTopology.Triangles, 3, 1, Values);
            Graphics.ExecuteCommandBuffer(commands);
            CommandBufferPool.Release(commands);
        }

        private void OnDestroy()
        {
            foreach (var picture in _pictures) picture?.Release();
            Destroy(_light);
        }
    }
}
