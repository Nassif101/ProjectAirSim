// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using UnityEngine.Rendering.RenderGraphModule;
using UnityEngine.Rendering.Universal;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// Makes the pictures of distances, labels and surface directions for the cameras of
    /// SensorPictures. It belongs to every renderer of the pipeline assets.
    ///
    /// Before URP draws a scene in colour, it can draw only the depth and the direction of
    /// every surface. Each object does that with its own shader, so holes in leaves are
    /// right, and nothing is smoothed. These pictures are made from that.
    /// </summary>
    public class SensorPicturesFeature : ScriptableRendererFeature
    {
        private SensorPicturesPass _pass;

        public override void Create()
        {
            _pass = new SensorPicturesPass { renderPassEvent = RenderPassEvent.AfterRenderingPrePasses };
        }

        public override void AddRenderPasses(ScriptableRenderer renderer, ref RenderingData renderingData)
        {
            if (!renderingData.cameraData.camera.TryGetComponent(out SensorPictures pictures) ||
                !pictures.HasData) return;

            // This is what makes URP draw depth and directions first
            var needs = ScriptableRenderPassInput.Depth;
            if (pictures.Has(ImageType.SurfaceNormals)) needs |= ScriptableRenderPassInput.Normal;
            _pass.ConfigureInput(needs);
            renderer.EnqueuePass(_pass);
        }
    }

    public class SensorPicturesPass : ScriptableRenderPass
    {
        // The passes with which URP has just drawn depth, or depth and directions
        private static readonly List<ShaderTagId> DepthPasses =
            new List<ShaderTagId> { new ShaderTagId("DepthOnly") };
        private static readonly List<ShaderTagId> NormalsPasses =
            new List<ShaderTagId> { new ShaderTagId("DepthNormals"), new ShaderTagId("DepthNormalsOnly") };

        private class LabelData
        {
            public RendererListHandle Objects;
        }

        private class PictureData
        {
            public SensorPictures Pictures;
            public int Pass;  // of the shader
            public TextureHandle Source, Depth;
        }

        public override void RecordRenderGraph(RenderGraph graph, ContextContainer frame)
        {
            var drawn = frame.Get<UniversalResourceData>();
            var pictures = frame.Get<UniversalCameraData>().camera.GetComponent<SensorPictures>();
            foreach (var settings in pictures.Settings)
            {
                var type = settings.ImageType;
                if (type == ImageType.Scene) continue;  // comes later, see SensorPictures.Draw

                var source = type switch
                {
                    ImageType.Segmentation => DrawLabels(graph, frame, pictures),
                    ImageType.SurfaceNormals => drawn.cameraNormalsTexture,
                    _ => drawn.cameraDepthTexture
                };

                AddPass(graph, pictures, (int)type, source, drawn.cameraDepthTexture,
                        pictures.Picture(type));
            }
            if (pictures.Distance != null)
            {
                AddPass(graph, pictures, SensorPictures.DistancePass, drawn.cameraDepthTexture,
                        drawn.cameraDepthTexture, pictures.Distance);
            }
        }

        // Makes a picture out of what was drawn
        private static void AddPass(RenderGraph graph, SensorPictures pictures, int number,
                                    TextureHandle source, TextureHandle depth, RTHandle target)
        {
            using var builder = graph.AddRasterRenderPass<PictureData>(
                $"Picture {number}", out var data);
            data.Pictures = pictures;
            data.Pass = number;
            data.Source = source;
            data.Depth = depth;
            builder.UseTexture(data.Source);
            builder.UseTexture(data.Depth);
            builder.SetRenderAttachment(graph.ImportTexture(target), 0);
            builder.SetRenderFunc(static (PictureData data, RasterGraphContext context) =>
            {
                var values = data.Pictures.Values;
                values.SetTexture(SensorPictures.SourceId, data.Source);
                values.SetTexture(SensorPictures.DepthId, data.Depth);
                context.cmd.DrawProcedural(Matrix4x4.identity, data.Pictures.Material, data.Pass,
                                           MeshTopology.Triangles, 3, 1, values);
            });
        }

        // Draws the label of every object. Where it is 0 there is the sky, or something that
        // has no label of its own.
        private TextureHandle DrawLabels(RenderGraph graph, ContextContainer frame, SensorPictures pictures)
        {
            var camera = frame.Get<UniversalCameraData>();
            var rendering = frame.Get<UniversalRenderingData>();
            var depth = frame.Get<UniversalResourceData>().cameraDepthTexture;

            var format = graph.GetTextureDesc(depth);
            format.name = "Labels";
            format.format = GraphicsFormat.R8G8B8A8_UNorm;  // whole numbers, without the sRGB curve
            format.clearBuffer = true;
            format.clearColor = Color.clear;
            var labels = graph.CreateTexture(format);

            var draw = RenderingUtils.CreateDrawingSettings(
                pictures.Has(ImageType.SurfaceNormals) ? NormalsPasses : DepthPasses,
                rendering, camera, frame.Get<UniversalLightData>(), camera.defaultOpaqueSortFlags);
            draw.perObjectData = PerObjectData.None;
            draw.overrideMaterial = SensorPictures.LabelMaterial;
            var filter = new FilteringSettings(RenderQueueRange.opaque, camera.camera.cullingMask);

            using var builder = graph.AddRasterRenderPass<LabelData>("Labels", out var data);
            data.Objects = graph.CreateRendererList(new RendererListParams(rendering.cullResults, draw, filter));
            builder.UseRendererList(data.Objects);
            builder.SetRenderAttachment(labels, 0);
            builder.SetRenderAttachmentDepth(depth, AccessFlags.Read);
            builder.SetRenderFunc(static (LabelData data, RasterGraphContext context) =>
                context.cmd.DrawRendererList(data.Objects));
            return labels;
        }
    }
}
