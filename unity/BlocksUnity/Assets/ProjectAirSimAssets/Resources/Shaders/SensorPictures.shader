// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// The last step of every picture that a camera sends: from what URP has drawn to the values
// of the picture. The number of a pass is the number of the image type.
// Single pixels are read, nothing is smoothed. Everything that Unity draws into a texture
// starts with the lowest row, on every graphics card, and so do these pictures.

Shader "Hidden/SensorPictures" {
  HLSLINCLUDE
  #pragma target 4.5
  #pragma vertex Vert
  #pragma fragment Frag
  #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

  TEXTURE2D(_Source);        // light, labels or surface directions
  TEXTURE2D_FLOAT(_Depth);   // depth as the graphics card keeps it
  float4 _Ray;               // from a pixel to the point it shows 1 m ahead: xy step, zw start
  float _MaxDepth;           // metres that are white in type 4
  float _DisparityAt1m;      // as a share of the picture's width
  float4 _NoLabel;           // colour of things that have no label of their own

  float4 Vert(uint id : SV_VertexID) : SV_POSITION {
    return GetFullScreenTriangleVertexPosition(id);
  }

  float4 Source(float4 position) { return LOAD_TEXTURE2D(_Source, uint2(position.xy)); }

  // Metres along the direction in which the camera looks. 0 is the sky.
  float Planar(float4 position) {
    float raw = LOAD_TEXTURE2D(_Depth, uint2(position.xy)).r;
    // From the matrix that was used for drawing. LinearEyeDepth would be metres off at 5 km.
    return raw == UNITY_RAW_FAR_CLIP_VALUE
        ? 0 : UNITY_MATRIX_P._m23 / (raw + UNITY_MATRIX_P._m22);
  }

  // Metres in a line from the camera. 0 is the sky.
  float Perspective(float4 position) {
    return Planar(position) * length(float3(position.xy * _Ray.xy + _Ray.zw, 1));
  }
  ENDHLSL

  SubShader {
    Tags { "RenderPipeline" = "UniversalPipeline" }
    ZTest Always ZWrite Off Cull Off Blend Off

    Pass {
      Name "0 Scene"
      HLSLPROGRAM
      // The place for everything that lens and sensor chip do. The texture has the sRGB curve.
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        return float4(saturate(Source(position).rgb), 1);
      }
      ENDHLSL
    }

    Pass {
      Name "1 DepthPlanar"
      HLSLPROGRAM
      float Frag(float4 position : SV_POSITION) : SV_Target { return Planar(position); }
      ENDHLSL
    }

    Pass {
      Name "2 DepthPerspective"
      HLSLPROGRAM
      float Frag(float4 position : SV_POSITION) : SV_Target { return Perspective(position); }
      ENDHLSL
    }

    Pass {
      Name "3 Segmentation"
      HLSLPROGRAM
      // The sky stays 0, 0, 0
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        float4 label = Source(position);
        return float4(label.a > 0.5 || Planar(position) == 0 ? label.rgb : _NoLabel.rgb, 1);
      }
      ENDHLSL
    }

    Pass {
      Name "4 DepthVis"
      HLSLPROGRAM
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        float depth = Perspective(position);
        return depth == 0 ? 1 : float4(saturate(depth / _MaxDepth).xxx, 1);
      }
      ENDHLSL
    }

    Pass {
      Name "5 DisparityNormalized"
      HLSLPROGRAM
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        float depth = Planar(position);
        return float4((depth == 0 ? 0 : saturate(_DisparityAt1m / depth)).xxx, 1);
      }
      ENDHLSL
    }

    Pass {
      Name "6 SurfaceNormals"
      HLSLPROGRAM
      // Unity has x east, y up, z north. The picture has red north, green east, blue up, as in
      // the Unreal version. The sky is black. URP only knows the front of a surface that is
      // drawn from both sides, so from behind the direction is the opposite.
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        if (Planar(position) == 0) return float4(0, 0, 0, 1);
        return float4(normalize(Source(position).xyz).zxy * 0.5 + 0.5, 1);
      }
      ENDHLSL
    }
  }

  Fallback Off
}
