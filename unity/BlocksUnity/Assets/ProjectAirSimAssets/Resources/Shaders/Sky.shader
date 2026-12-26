// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// The sky as SkyLight.cs has computed it.

Shader "Project AirSim/Sky" {
  SubShader {
    Tags {
      "RenderPipeline" = "UniversalPipeline" "Queue" = "Background"
      "RenderType" = "Background" "PreviewType" = "Skybox"
    }

    Pass {
      ZWrite Off Cull Off

      HLSLPROGRAM
      #pragma vertex Vert
      #pragma fragment Frag
      #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

      TEXTURECUBE(_Sky);
      SAMPLER(sampler_Sky);

      struct Varyings {
        float4 positionCS : SV_POSITION;
        float3 direction : TEXCOORD0;
      };

      Varyings Vert(float3 positionOS : POSITION) {
        Varyings output;
        output.positionCS = TransformObjectToHClip(positionOS);
        output.direction = positionOS;
        return output;
      }

      float4 Frag(Varyings input) : SV_Target {
        // The lowest two degrees look alike, or the ground would shine through at the horizon
        float3 direction = normalize(input.direction);
        direction.y = max(direction.y, 0.035);
        return float4(SAMPLE_TEXTURECUBE_LOD(_Sky, sampler_Sky, direction, 0).rgb, 1);
      }
      ENDHLSL
    }
  }

  Fallback Off
}
