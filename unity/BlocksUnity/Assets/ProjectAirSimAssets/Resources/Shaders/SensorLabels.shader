// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// Writes the label of an object, see Labels.cs, wherever this object is what the camera sees.
// That is where it has exactly the depth that its own shader has left before. So the holes in
// a leaf stay holes, although this shader knows nothing about them.

Shader "Hidden/SensorLabels" {
  SubShader {
    Tags { "RenderPipeline" = "UniversalPipeline" }

    Pass {
      ZTest Equal ZWrite Off Cull Off Blend Off

      HLSLPROGRAM
      #pragma target 4.5
      #pragma vertex Vert
      #pragma fragment Frag
      #pragma multi_compile_instancing
      #pragma instancing_options renderinglayer
      #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

      struct Attributes {
        float3 positionOS : POSITION;
        UNITY_VERTEX_INPUT_INSTANCE_ID
      };

      struct Varyings {
        float4 positionCS : SV_POSITION;
        nointerpolation uint label : TEXCOORD0;
      };

      Varyings Vert(Attributes input) {
        Varyings output;
        UNITY_SETUP_INSTANCE_ID(input);
        output.positionCS = TransformObjectToHClip(input.positionOS);
        output.label = unity_RendererUserValue;
        return output;
      }

      float4 Frag(Varyings input) : SV_Target {
        uint label = input.label;
        uint isLabelled = label >> 24;  // terrain, for example, is not
        return float4(uint3(label >> 16, label >> 8, label) & 255, isLabelled * 255) / 255.0;
      }
      ENDHLSL
    }
  }

  Fallback Off
}
