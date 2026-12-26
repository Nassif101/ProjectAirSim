// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// What shiny things reflect, more and more blurred from one size of the picture to the next
// one. Unity's shaders take the size that fits to how rough a surface is.

Shader "Project AirSim/Room Reflections" {
  SubShader {
    Tags { "RenderPipeline" = "UniversalPipeline" }

    Pass {
      ZTest Always
      ZWrite Off
      Cull Off

      HLSLPROGRAM
      #pragma target 4.5
      #pragma vertex Vert
      #pragma fragment Frag
      #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"
      #include "Packages/com.unity.render-pipelines.core/ShaderLibrary/ImageBasedLighting.hlsl"

      #define SAMPLES 64

      TEXTURECUBE(_Room);
      SAMPLER(sampler_Room);
      float4 _Right, _Up, _Forward;  // of this side of the cube
      float _RoomSize;  // pixels
      float _Size;  // number of the size that is drawn

      struct Varyings {
        float4 positionCS : SV_POSITION;
        float2 uv : TEXCOORD0;
      };

      Varyings Vert(uint vertexID : SV_VertexID) {
        Varyings output;
        output.positionCS = GetFullScreenTriangleVertexPosition(vertexID);
        output.uv = GetFullScreenTriangleTexCoord(vertexID);
        return output;
      }

      float4 Frag(Varyings input) : SV_Target {
        float2 place = 2 * input.uv - 1;
        float3 normal =
            normalize(_Forward.xyz + place.x * _Right.xyz - place.y * _Up.xyz);
        float roughness =
            PerceptualRoughnessToRoughness(MipmapLevelToPerceptualRoughness(_Size));
        if (roughness < 0.001) return SAMPLE_TEXTURECUBE_LOD(_Room, sampler_Room, normal, 0);

        // Mostly those directions that a surface with this roughness reflects to somebody who
        // looks straight at it
        float3x3 localToWorld = GetLocalFrame(normal);
        float pixel = 4 * PI / (6 * _RoomSize * _RoomSize);  // solid angle
        float4 sum = 0;
        float weights = 0;
        for (uint i = 0; i < SAMPLES; ++i) {
          float3 direction;
          float NdotL, NdotH, VdotH;
          SampleGGXDir(Hammersley2d(i, SAMPLES), normal, localToWorld, roughness, direction,
                       NdotL, NdotH, VdotH, true);
          if (NdotL <= 0) continue;
          float part = 4 / (SAMPLES * D_GGX(NdotH, roughness));  // solid angle
          float size = 0.5 * log2(part / pixel) + 1;
          sum += NdotL * SAMPLE_TEXTURECUBE_LOD(_Room, sampler_Room, direction, max(size, 0));
          weights += NdotL;
        }
        return sum / weights;
      }
      ENDHLSL
    }
  }
}
