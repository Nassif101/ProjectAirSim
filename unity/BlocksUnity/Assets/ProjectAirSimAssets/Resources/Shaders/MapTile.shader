// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// Map tiles are covered with photographs from the air, so light and shadow are in the picture
// already. The tile loader sets _MainTex and _Color by name.

Shader "Project AirSim/Map Tile" {
  Properties {
    _MainTex ("Photograph", 2D) = "white" {}
    _Color ("Colour", Color) = (1, 1, 1, 1)
  }

  HLSLINCLUDE
  #pragma target 4.5
  #pragma vertex Vert
  #pragma fragment Frag
  #pragma multi_compile_instancing
  #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

  TEXTURE2D(_MainTex);
  SAMPLER(sampler_MainTex);
  CBUFFER_START(UnityPerMaterial)
    float4 _MainTex_ST;
    float4 _Color;
  CBUFFER_END

  struct Attributes {
    float3 positionOS : POSITION;
    float3 normalOS : NORMAL;
    float2 uv : TEXCOORD0;
    UNITY_VERTEX_INPUT_INSTANCE_ID
  };

  struct Varyings {
    float4 positionCS : SV_POSITION;
    float3 normalWS : NORMAL;
    float2 uv : TEXCOORD0;
  };

  Varyings Vert(Attributes input) {
    Varyings output;
    UNITY_SETUP_INSTANCE_ID(input);
    output.positionCS = TransformObjectToHClip(input.positionOS);
    output.normalWS = TransformObjectToWorldNormal(input.normalOS);
    output.uv = TRANSFORM_TEX(input.uv, _MainTex);
    return output;
  }
  ENDHLSL

  SubShader {
    Tags { "RenderPipeline" = "UniversalPipeline" "RenderType" = "Opaque" }

    Pass {
      Name "Forward"
      Tags { "LightMode" = "UniversalForward" }
      HLSLPROGRAM
      // Photographs from above have been taken in daylight already
      float4 Frag(Varyings input) : SV_Target {
        float3 photograph = SAMPLE_TEXTURE2D(_MainTex, sampler_MainTex, input.uv).rgb * _Color.rgb;
        return float4(photograph, 1);
      }
      ENDHLSL
    }

    Pass {
      Name "DepthOnly"
      Tags { "LightMode" = "DepthOnly" }
      ColorMask R
      HLSLPROGRAM
      float Frag(Varyings input) : SV_Target { return input.positionCS.z; }
      ENDHLSL
    }

    Pass {
      Name "DepthNormalsOnly"
      Tags { "LightMode" = "DepthNormalsOnly" }
      HLSLPROGRAM
      float4 Frag(Varyings input) : SV_Target { return float4(normalize(input.normalWS), 0); }
      ENDHLSL
    }
  }

  Fallback Off
}
