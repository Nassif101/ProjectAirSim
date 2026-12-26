// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

// Everything in a world that the simulator has made itself. It looks as with Unity's own
// shader "Universal Render Pipeline/Lit". In a building it also gets the light that all
// surfaces throw on each other. The simulator works it out, see world_light.hpp.

Shader "Project AirSim/World Surface" {
  Properties {
    // These have the same names and defaults as in Unity's shader, so its code can be used
    [MainTexture] _BaseMap ("Picture", 2D) = "white" {}
    [MainColor] _BaseColor ("Colour", Color) = (1, 1, 1, 1)
    _Cutoff ("Where it has holes", Range(0, 1)) = 0.5
    _Smoothness ("Smoothness", Range(0, 1)) = 0.5
    _Metallic ("Metallic", Range(0, 1)) = 0
    _BumpScale ("Depth of dents", Float) = 1
    [Normal] _BumpMap ("Dents", 2D) = "bump" {}
    [HDR] _EmissionColor ("Own light", Color) = (0, 0, 0)
    _EmissionMap ("Picture of its own light", 2D) = "white" {}

    [HideInInspector] _WorkflowMode ("", Float) = 1
    [HideInInspector] _SmoothnessTextureChannel ("", Float) = 0
    [HideInInspector] _MetallicGlossMap ("", 2D) = "white" {}
    [HideInInspector] _SpecColor ("", Color) = (0.2, 0.2, 0.2)
    [HideInInspector] _SpecGlossMap ("", 2D) = "white" {}
    [HideInInspector] _SpecularHighlights ("", Float) = 1
    [HideInInspector] _EnvironmentReflections ("", Float) = 1
    [HideInInspector] _Parallax ("", Float) = 0.005
    [HideInInspector] _ParallaxMap ("", 2D) = "black" {}
    [HideInInspector] _OcclusionStrength ("", Float) = 1
    [HideInInspector] _OcclusionMap ("", 2D) = "white" {}
    [HideInInspector] _DetailMask ("", 2D) = "white" {}
    [HideInInspector] _DetailAlbedoMapScale ("", Float) = 1
    [HideInInspector] _DetailAlbedoMap ("", 2D) = "linearGrey" {}
    [HideInInspector] _DetailNormalMapScale ("", Float) = 1
    [HideInInspector] [Normal] _DetailNormalMap ("", 2D) = "bump" {}
    [HideInInspector] _ClearCoatMask ("", Float) = 0
    [HideInInspector] _ClearCoatSmoothness ("", Float) = 0
    [HideInInspector] _Surface ("", Float) = 0
    [HideInInspector] _Blend ("", Float) = 0
    [HideInInspector] _BlendModePreserveSpecular ("", Float) = 1
    [HideInInspector] _AlphaClip ("", Float) = 0
    [HideInInspector] _AlphaToMask ("", Float) = 0
    [HideInInspector] _Cull ("", Float) = 2
    [HideInInspector] _SrcBlend ("", Float) = 1
    [HideInInspector] _DstBlend ("", Float) = 0
    [HideInInspector] _SrcBlendAlpha ("", Float) = 1
    [HideInInspector] _DstBlendAlpha ("", Float) = 0
    [HideInInspector] _ZWrite ("", Float) = 1
    [HideInInspector] _ReceiveShadows ("", Float) = 1
    [HideInInspector] _QueueOffset ("", Float) = 0
  }

  SubShader {
    Tags {
      "RenderType" = "Opaque"
      "RenderPipeline" = "UniversalPipeline"
      "UniversalMaterialType" = "Lit"
      "IgnoreProjector" = "True"
    }
    LOD 300

    Pass {
      Name "ForwardLit"
      Tags { "LightMode" = "UniversalForward" }
      Blend [_SrcBlend] [_DstBlend], [_SrcBlendAlpha] [_DstBlendAlpha]
      ZWrite [_ZWrite]
      Cull [_Cull]
      AlphaToMask [_AlphaToMask]

      HLSLPROGRAM
      #pragma target 4.5
      #pragma vertex Vert
      #pragma fragment Frag

      #pragma shader_feature_local _NORMALMAP
      #pragma shader_feature_local _RECEIVE_SHADOWS_OFF
      #pragma shader_feature_local_fragment _SURFACE_TYPE_TRANSPARENT
      #pragma shader_feature_local_fragment _ALPHATEST_ON
      #pragma shader_feature_local_fragment _ _ALPHAPREMULTIPLY_ON _ALPHAMODULATE_ON
      #pragma shader_feature_local_fragment _EMISSION

      // What Unity's shader has for the features that our pipelines can use
      #pragma multi_compile _ _MAIN_LIGHT_SHADOWS _MAIN_LIGHT_SHADOWS_CASCADE
      #pragma multi_compile_fragment _ _ADDITIONAL_LIGHTS
      #pragma multi_compile_fragment _ _ADDITIONAL_LIGHT_SHADOWS
      #pragma multi_compile _ EVALUATE_SH_MIXED EVALUATE_SH_VERTEX
      #pragma multi_compile_fragment _ _SHADOWS_SOFT _SHADOWS_SOFT_LOW _SHADOWS_SOFT_MEDIUM _SHADOWS_SOFT_HIGH
      #pragma multi_compile_fragment _ _SCREEN_SPACE_OCCLUSION
      #pragma multi_compile_fragment _ _LIGHT_COOKIES
      #pragma multi_compile_fragment _ _CLUSTER_LIGHT_LOOP
      #pragma multi_compile_fragment _FOG_ANALYTIC _FOG_VOLUMETRIC
      #pragma multi_compile _ LOD_FADE_CROSSFADE
      #include_with_pragmas "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Fog.hlsl"

      #include "Packages/com.unity.render-pipelines.universal/Shaders/LitInput.hlsl"
      #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Lighting.hlsl"

      float _IndoorLight;  // how bright 1 lux looks, 0 outdoors
      static float3 lightOfSurfaces;

      void GetLightFromAround(GIParams params, out URP_LIGHT_ACCUM3 light, out half4 shadowMask) {
        InitializeBakedGI(params, light, shadowMask);
        light += lightOfSurfaces;
      }

      #define MOST_ROOMS 64  // as in RoomReflections.cs
      TEXTURECUBE_ARRAY(_RoomPictures);
      SAMPLER(sampler_RoomPictures);
      float4 _RoomPlaces[MOST_ROOMS];  // from where the pictures were taken, 1
      float4 _RoomLowest[MOST_ROOMS];  // the corners of the rooms
      float4 _RoomHighest[MOST_ROOMS];
      static int room;  // that is reflected, from 1 on, or 0 for none

      URP_LIGHT_ACCUM4 GetColour(InputData input, SurfaceData surface, bool isSpecularSetup,
                                 bool hasHighlights, bool isPremultiplied, bool hasCoat,
                                 bool hasShadows, bool isTransparent, bool hasReflections) {
        // The pictures of the rooms have the lamps in them already
        bool hasRoom = hasReflections && room > 0;
        URP_LIGHT_ACCUM4 colour = UniversalFragmentPBR(
            input, surface, isSpecularSetup, hasHighlights && !hasRoom, isPremultiplied,
            hasCoat, hasShadows, isTransparent, hasReflections && !hasRoom);
        if (!hasRoom) return colour;

        BRDFData brdf = InitializeBRDFData(surface, isSpecularSetup, isPremultiplied);
        half3 direction = BoxProjectedCubemapDirection(
            reflect(-input.viewDirectionWS, input.normalWS), input.positionWS,
            _RoomPlaces[room - 1], _RoomLowest[room - 1], _RoomHighest[room - 1]);
        half size = PerceptualRoughnessToMipmapLevel(brdf.perceptualRoughness);
        half3 seen = SAMPLE_TEXTURECUBE_ARRAY_LOD(_RoomPictures, sampler_RoomPictures,
                                                  direction, room - 1, size).rgb;
        half fresnel = Pow4(1 - saturate(dot(input.normalWS, input.viewDirectionWS)));
        colour.rgb += surface.occlusion * seen * EnvironmentBRDFSpecular(brdf, fresnel);
        return colour;
      }

      // Unity's shader asks for the light of the sky and for its colour here
      #define InitializeBakedGI GetLightFromAround
      #define UniversalFragmentPBR GetColour
      #include "Packages/com.unity.render-pipelines.universal/Shaders/LitForwardPass.hlsl"

      void Vert(Attributes input, float4 luxAndRoom : TEXCOORD3, out Varyings output,
                out float3 light : TEXCOORD12, out nointerpolation int number : TEXCOORD13) {
        output = LitPassVertex(input);
        bool isIndoors = _IndoorLight > 0;  // outdoors, meshes have no light
        light = isIndoors ? _IndoorLight * luxAndRoom.rgb : 0;
        number = isIndoors ? (int)round(luxAndRoom.a) : 0;
      }

      void Frag(Varyings input, float3 light : TEXCOORD12,
                nointerpolation int number : TEXCOORD13, out half4 colour : SV_Target0) {
        lightOfSurfaces = light;
        room = number;
        LitPassFragment(input, colour);
      }
      ENDHLSL
    }

    UsePass "Universal Render Pipeline/Lit/SHADOWCASTER"
    UsePass "Universal Render Pipeline/Lit/DEPTHONLY"
    UsePass "Universal Render Pipeline/Lit/DEPTHNORMALS"
    UsePass "Universal Render Pipeline/Lit/MOTIONVECTORS"
  }

  CustomEditor "UnityEditor.Rendering.Universal.ShaderGUI.LitShader"
}
