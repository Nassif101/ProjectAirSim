// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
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

        // Passes of the shader. The first ones have the numbers of the image types.
        private const int LensPass = (int)ImageType.Count;
        public const int DistancePass = LensPass + 1;
        private const int BrightnessPass = LensPass + 2;

        private const int Columns = 64, Rows = 48;  // in which the brightness is measured

        public const float NearClipPlane = 0.01f;  // TODO Confirm if this matches Unreal default
        public const float FarClipPlane = 10000.0f;  // TODO Confirm if this matches Unreal default
        private const float StereoBaseline = 0.25f;  // m, for DisparityNormalized

        public static readonly int SourceId = Shader.PropertyToID("_Source");
        public static readonly int DepthId = Shader.PropertyToID("_Depth");

        private static Material _perfectMaterial, _lensMaterial, _labelMaterial;
        public static Material LabelMaterial => _labelMaterial
            ? _labelMaterial
            : _labelMaterial = Resources.Load<Material>("Shaders/SensorLabels");

        private readonly RTHandle[] _pictures = new RTHandle[(int)ImageType.Count];
        private Camera _camera;
        private Lens _lens;  // null if it is perfect
        private Chip _chip;  // null without a picture in colour
        private RenderTexture[] _views;  // drawn by URP: the picture, or flat views for the lens
        private RTHandle[] _distances;  // in the views, if the camera moves while it takes one
        private RenderTexture _light;  // what falls onto the chip, as linear light
        private RenderTexture _brightness;  // of large parts of it
        private HiddenObjects _hidden;

        public CameraCaptureConfig[] Settings { get; private set; }
        public MaterialPropertyBlock Values { get; private set; }
        public bool HasData { get; private set; }
        public Material Material { get; private set; }
        public float VerticalFov { get; private set; }  // degrees
        public RTHandle Distance { get; private set; }  // of the view that is drawn now, or null

        public bool Has(ImageType type) => _pictures[(int)type] != null;
        public RTHandle Picture(ImageType type) => _pictures[(int)type];
        public bool HasShutter => _distances != null;

        // Always 4 bytes for a pixel
        public static GraphicsFormat FormatOf(ImageType type) => type switch
        {
            ImageType.Scene => GraphicsFormat.R8G8B8A8_SRGB,
            ImageType.DepthPlanar => GraphicsFormat.R32_SFloat,  // m
            ImageType.DepthPerspective => GraphicsFormat.R32_SFloat,  // m
            _ => GraphicsFormat.R8G8B8A8_UNorm  // exactly the values that the client gets
        };

        // What a depth is where no light gets through the lens
        public const float NoDepth = -1;

        private static Color WithoutLight(ImageType type) => type switch
        {
            ImageType.DepthPlanar => new Color(NoDepth, 0, 0),
            ImageType.DepthPerspective => new Color(NoDepth, 0, 0),
            ImageType.DepthVis => Color.white,  // like the sky
            _ => Color.black
        };

        private static Material MakeMaterial(params string[] keywords) =>
            new Material(Resources.Load<Shader>("Shaders/SensorPictures"))
            {
                shaderKeywords = keywords
            };

        /// <param name="fov">Vertical, in degrees. It does not count for a real lens.</param>
        /// <param name="makeLens">Its result is null for a perfect lens</param>
        /// <param name="chip">For pictures in colour</param>
        public void Open(CameraCaptureConfig[] settings, float fov, HiddenObjects hidden,
                         Func<MaterialPropertyBlock, Lens> makeLens, Chip chip)
        {
            Settings = settings;
            _hidden = hidden;
            _chip = chip;
            Values = new MaterialPropertyBlock();
            _lens = makeLens(Values);
            if (_lens == null)
            {
                Material = _perfectMaterial ? _perfectMaterial : _perfectMaterial = MakeMaterial();
            }
            else
            {
                Material = _lensMaterial ? _lensMaterial : _lensMaterial = MakeMaterial("LENS");
            }

            int width = settings[0].Width, height = settings[0].Height;
            foreach (var type in settings.Select(s => s.ImageType))
            {
                _pictures[(int)type] = RTHandles.Alloc(
                    new RenderTexture(width, height, FormatOf(type), GraphicsFormat.None),
                    transferOwnership: true);
                HasData |= type != ImageType.Scene;
            }

            bool hasColour = Has(ImageType.Scene);
            if (_lens == null)
            {
                _views = new[] { MakeTarget(width, height, hasColour) };
                _light = _views[0];
            }
            else
            {
                _views = _lens.Views
                    .Select(view => MakeTarget(view.width, view.height, hasColour)).ToArray();
                if (hasColour)
                    _light = new RenderTexture(width, height, Light, GraphicsFormat.None);
                Values.SetTexture("_Distance", Texture2D.blackTexture);
            }
            if (chip != null && chip.IsAutomatic)
            {
                _brightness = new RenderTexture(Columns, Rows, Light, GraphicsFormat.None);
                Values.SetVector("_Part", new Vector4(
                    (float)width / Columns, (float)height / Rows));
            }
            if (chip != null && chip.HasShutter)
            {
                _distances = _views.Select(view => RTHandles.Alloc(
                    new RenderTexture(view.width, view.height, GraphicsFormat.R32_SFloat,
                                      GraphicsFormat.None),
                    transferOwnership: true)).ToArray();
                HasData = true;
            }

            _camera = GetComponent<Camera>();
            _camera.enabled = false;  // draws only when an image is due
            _camera.nearClipPlane = NearClipPlane;
            _camera.farClipPlane = FarClipPlane;
            // With a lens it only tells Unity how exactly things have to be drawn
            VerticalFov = _camera.fieldOfView = _lens?.VerticalFov ?? fov;
            _camera.aspect = (float)width / height;
            _camera.clearFlags = hasColour ? CameraClearFlags.Skybox : CameraClearFlags.SolidColor;

            var urp = _camera.GetUniversalAdditionalCameraData();
            urp.SetRenderer(hasColour ? ColourRenderer : DataRenderer);
            urp.renderShadows = hasColour;

            // Where a pixel lies 1 m ahead of a perfect camera
            var perfect = _camera.projectionMatrix;
            Values.SetVector("_Ray", new Vector4(
                2 / (width * perfect.m00), 2 / (height * perfect.m11),
                (perfect.m02 - 1) / perfect.m00, (perfect.m12 - 1) / perfect.m11));
            Values.SetFloat("_DisparityAt1m",
                            StereoBaseline * (_lens?.FocalLength / width ?? perfect.m00 / 2));
            Values.SetFloat("_MaxDepth", settings.FirstOrDefault(
                s => s.ImageType == ImageType.DepthVis)?.MaxDepthMeters ?? 1);

            // The first time takes long, so not while someone waits for an image
            DrawViews();
            if (!hasColour) return;
            if (chip.IsAutomatic) MeasureBrightness();
            MakeColours(Chip.UsualExposure, simTime: 0);
        }

        private const GraphicsFormat Light = GraphicsFormat.R16G16B16A16_SFloat;

        // URP draws in the format of this texture. With 8 bits everything brighter than white
        // would be lost before the picture is made. The depth has 32 bits, enough for a few
        // millimetres at 5 km.
        private static RenderTexture MakeTarget(int width, int height, bool hasColour) =>
            new RenderTexture(width, height, hasColour ? Light : GraphicsFormat.R8G8B8A8_UNorm,
                              GraphicsFormat.D32_SFloat_S8_UInt)
            {
                antiAliasing = hasColour ? UniversalRenderPipeline.asset.msaaSampleCount : 1
            };

        /// <summary>
        /// Draws all pictures as everything stands now. The graphics card may still be busy
        /// with them afterwards, but nothing that moves later changes them.
        /// </summary>
        public void Draw(Int64 simTime, Movement movement)
        {
            DrawViews();
            if (!Has(ImageType.Scene)) return;

            Chip.Hold(Values);
            var brightness = _chip.IsAutomatic ? MeasureBrightness() : Array.Empty<float>();
            var exposure = _chip.GetExposure(simTime, brightness);
            if (HasShutter)
            {
                _chip.Move(movement, exposure.time, _light.height, _lens.FocalLength, Values);
            }
            MakeColours(exposure, simTime);
        }

        // Also makes the pictures of depth, labels and so on, see SensorPicturesFeature
        private void DrawViews()
        {
            Labels.Update();
            Values.SetVector("_NoLabel", (Vector4)Labels.NoLabel);
            _hidden.Hide();
            if (_lens != null)  // every flat view adds the pixels that it shows
            {
                foreach (var type in Settings.Select(settings => settings.ImageType))
                    Clear(Picture(type), WithoutLight(type));
            }
            for (int i = 0; i < _views.Length; ++i)
            {
                _lens?.Point(_camera, i);
                _lens?.Use(i, Values);
                Distance = _distances?[i];
                RenderPipeline.SubmitRenderRequest(
                    _camera, new RenderPipeline.StandardRequest { destination = _views[i] });
            }
            _hidden.ShowAgain();
        }

        private void MakeColours(InteropExposure exposure, Int64 simTime)
        {
            if (_lens != null) AddUp(LensPass, _light);
            _chip.Use(exposure, simTime, Values);
            Apply((int)ImageType.Scene, _light, Picture(ImageType.Scene));
        }

        // How bright parts of the picture are, or -1 where no light gets
        private float[] MeasureBrightness()
        {
            AddUp(BrightnessPass, _brightness);
            var request = AsyncGPUReadback.Request(_brightness, 0, TextureFormat.RGBAFloat);
            request.WaitForCompletion();
            return request.hasError
                ? Array.Empty<float>()
                : request.GetData<Vector4>()
                    .Select(part => part.y > 0 ? part.x / part.y : -1).ToArray();
        }

        // What each view knows about the light
        private void AddUp(int pass, RenderTexture sum)
        {
            Clear(sum, Color.clear);
            for (int i = 0; i < _views.Length; ++i)
            {
                _lens?.Use(i, Values);
                if (HasShutter) Values.SetTexture("_Distance", _distances[i]);
                Apply(pass, _views[i], sum);
            }
        }

        private static void Run(string name, Action<CommandBuffer> record)
        {
            var commands = CommandBufferPool.Get(name);
            record(commands);
            Graphics.ExecuteCommandBuffer(commands);
            CommandBufferPool.Release(commands);
        }

        private static void Clear(RenderTargetIdentifier target, Color colour) =>
            Run("Clear", commands =>
            {
                commands.SetRenderTarget(target);
                commands.ClearRenderTarget(false, true, colour);
            });

        private void Apply(int pass, RenderTexture source, RenderTargetIdentifier target) =>
            Run("Apply", commands =>
            {
                Values.SetTexture(SourceId, source);
                commands.SetRenderTarget(target);
                commands.DrawProcedural(
                    Matrix4x4.identity, Material, pass, MeshTopology.Triangles, 3, 1, Values);
            });

        private void OnDestroy()
        {
            foreach (var picture in _pictures) picture?.Release();
            foreach (var distance in _distances ?? Array.Empty<RTHandle>()) distance.Release();
            foreach (var view in _views ?? Array.Empty<RenderTexture>()) Destroy(view);
            if (_lens != null) Destroy(_light);
            Destroy(_brightness);
            _lens?.Close();
        }
    }
}
