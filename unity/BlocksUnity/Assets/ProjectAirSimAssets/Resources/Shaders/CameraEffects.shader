// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// Based on builtin Internal-DepthNormalsTexture.shader
// EncodeDepthNormal() is replaced with custom Output() function

Shader "Hidden/CameraEffects" {
  Properties{_MainTex("", 2D) = "white" {} _Cutoff("", Float) =
                 0.5 _Color("", Color) = (1, 1, 1, 1)

                     _ObjectColor("Object Color", Color) =
                         (1, 1, 1, 1)_CategoryColor("Catergory Color", Color) =
                             (0, 1, 0, 1)}

  SubShader {
    CGINCLUDE

    fixed4 _ObjectColor;
    fixed4 _CategoryColor;
    int _OutputMode;        // the number of the image type
    float _MaxDepth;        // metres that are white in type 4
    float _DisparityAt1m;   // as a share of the picture's width

    // view: the point as the camera sees it, in metres. normal: in the world of Unity
    float4 Output(float3 view, float3 normal) {
      float depth = -view.z;
      if (_OutputMode == 1)  // DepthPlanar
      {
        return float4(depth.xxx, 1);
      } else if (_OutputMode == 2)  // DepthPerspective
      {
        return float4(length(view).xxx, 1);
      } else if (_OutputMode == 3)  // Segmentation
      {
        return _ObjectColor;
      } else if (_OutputMode == 4)  // DepthVis
      {
        return float4(saturate(length(view) / _MaxDepth).xxx, 1);
      } else if (_OutputMode == 5)  // DisparityNormalized
      {
        return float4(saturate(_DisparityAt1m / depth).xxx, 1);
      } else if (_OutputMode == 6)  // SurfaceNormals: north, east, up
      {
        // [-1 .. 1] => [0 .. 1]
        return float4(normalize(normal).zxy * 0.5 + 0.5, 1);
      }

      // unsupported _OutputMode
      return float4(1, 0.5, 0.5, 1);
    }
    ENDCG

    // Support for different RenderTypes
    // The following code is based on builtin
    // Internal-DepthNormalsTexture.shader

    Tags{"RenderType" = "Opaque"} Pass {
      CGPROGRAM
      #pragma vertex vert
      #pragma fragment frag
      #include "UnityCG.cginc"
      struct v2f {
        float4 pos : SV_POSITION;
        float3 view : TEXCOORD0;
        float3 normal : TEXCOORD1;
        UNITY_VERTEX_OUTPUT_STEREO
      };
      v2f vert(appdata_base v) {
        v2f o;
        UNITY_SETUP_INSTANCE_ID(v);
        UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(o);
        o.pos = UnityObjectToClipPos(v.vertex);
        o.view = UnityObjectToViewPos(v.vertex);
        o.normal = UnityObjectToWorldNormal(v.normal);
        return o;
      }
      float4 frag(v2f i) : SV_Target { return Output(i.view, i.normal); }
      ENDCG
    }
  }

  SubShader {
    Tags{"RenderType" = "TransparentCutout"} Pass {
      CGPROGRAM
      #pragma vertex vert
      #pragma fragment frag
      #include "UnityCG.cginc"
      struct v2f {
        float4 pos : SV_POSITION;
        float2 uv : TEXCOORD0;
        float3 view : TEXCOORD1;
        float3 normal : TEXCOORD2;
        UNITY_VERTEX_OUTPUT_STEREO
      };
      uniform float4 _MainTex_ST;
      v2f vert(appdata_base v) {
        v2f o;
        UNITY_SETUP_INSTANCE_ID(v);
        UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(o);
        o.pos = UnityObjectToClipPos(v.vertex);
        o.uv = TRANSFORM_TEX(v.texcoord, _MainTex);
        o.view = UnityObjectToViewPos(v.vertex);
        o.normal = UnityObjectToWorldNormal(v.normal);
        return o;
      }
      uniform sampler2D _MainTex;
      uniform fixed _Cutoff;
      uniform fixed4 _Color;
      float4 frag(v2f i) : SV_Target {
        fixed4 texcol = tex2D(_MainTex, i.uv);
        clip(texcol.a * _Color.a - _Cutoff);
        return Output(i.view, i.normal);
      }
      ENDCG
    }
  }

  Fallback Off
}
