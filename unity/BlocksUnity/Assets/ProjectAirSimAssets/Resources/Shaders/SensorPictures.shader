// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// The last step of every picture that a camera sends: from what URP has drawn to the values
// of the picture. The number of a pass is the number of the image type.
// Single pixels are read, nothing is smoothed. Everything that Unity draws into a texture
// starts with the lowest row, on every graphics card, and so do these pictures.
//
// With the keyword LENS, URP has drawn a flat view, which shows what some of the pixels of the
// picture see, or all of them. The other pixels keep what they have. See Lens.cs.

Shader "Hidden/SensorPictures" {
  HLSLINCLUDE
  #pragma target 4.5
  #pragma vertex Vert
  #pragma fragment Frag
  #pragma multi_compile_local _ LENS
  #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"

  TEXTURE2D(_Source);        // light, labels or surface directions
  TEXTURE2D_FLOAT(_Depth);   // depth as the graphics card keeps it
  float4 _Ray;               // from a pixel to the point it shows 1 m ahead: xy step, zw start
  float _MaxDepth;           // metres that are white in type 4
  float _DisparityAt1m;      // as a share of the picture's width
  float4 _NoLabel;           // colour of things that have no label of their own

#ifdef LENS
  TEXTURE2D_FLOAT(_Directions);  // where each pixel looks: x right, y up, z ahead. Or only 0.
  int _Border;                   // how many more of them there are on each side of the picture
  float4 _Right, _Up, _Ahead;    // axes of the flat view
  float4 _Flat;                  // from a point 1 m ahead of it to its pixels: xy step, zw start
  int _Side;                     // of a cube around the camera that it shows, or -1 for all
#endif

  // What a pixel of the picture shows
  struct Look {
    float2 place;    // in the pixels of _Source and _Depth
    float planar;    // the length along the axis of the camera and
    float straight;  // in a straight line that 1 m along the axis of the drawn view has
  };

  float4 Vert(uint id : SV_VertexID) : SV_POSITION {
    return GetFullScreenTriangleVertexPosition(id);
  }

  float Raw(int2 pixel) { return LOAD_TEXTURE2D(_Depth, pixel).r; }

#ifdef LENS
  // As FlatView::side in the simulator. The first one gets the edges.
  int GetSide(float3 direction) {
    float3 size = abs(direction);
    if (direction.z >= max(size.x, size.y)) return 0;
    if (size.x >= max(size.y, size.z)) return direction.x > 0 ? 1 : 2;
    if (size.y >= size.z) return direction.y > 0 ? 3 : 4;
    return 5;
  }

  bool IsHere(float3 direction) {
    return _Side < 0 ? direction.z > 0 : any(direction != 0) && GetSide(direction) == _Side;
  }

  Look Follow(float3 direction) {
    float3 way = float3(
        dot(_Right.xyz, direction), dot(_Up.xyz, direction), dot(_Ahead.xyz, direction));
    Look look;
    look.place = way.xy / way.z * _Flat.xy + _Flat.zw;
    look.planar = direction.z / way.z;
    look.straight = length(direction) / way.z;
    return look;
  }

  Look Find(float4 position) {
    float3 direction = LOAD_TEXTURE2D(_Directions, uint2(position.xy) + _Border).xyz;
    if (!IsHere(direction)) discard;
    return Follow(direction);
  }

  // How the depth goes on from the middle of a pixel to its neighbours. At an edge, one of them
  // belongs to something else, so the one that is more alike counts.
  float Slope(float before, float here, float after) {
    float slope = abs(here - before) < abs(after - here) ? here - before : after - here;
    return abs(slope) < 0.25 * abs(here - UNITY_RAW_FAR_CLIP_VALUE) ? slope : 0;
  }

  float RawAt(float2 place) {
    int2 pixel = int2(place);
    float raw = Raw(pixel);
    float2 off = place - pixel - 0.5;
    return raw + off.x * Slope(Raw(pixel - int2(1, 0)), raw, Raw(pixel + int2(1, 0)))
               + off.y * Slope(Raw(pixel - int2(0, 1)), raw, Raw(pixel + int2(0, 1)));
  }
#else
  Look Find(float4 position) {
    Look look;
    look.place = position.xy;
    look.planar = 1;
    look.straight = length(float3(position.xy * _Ray.xy + _Ray.zw, 1));
    return look;
  }

  float RawAt(float2 place) { return Raw(int2(place)); }
#endif

  float4 Source(float4 position) { return LOAD_TEXTURE2D(_Source, uint2(Find(position).place)); }

  // Metres along the axis of the view that was drawn. 0 is the sky.
  float Depth(float2 place) {
    if (Raw(int2(place)) == UNITY_RAW_FAR_CLIP_VALUE) return 0;
    // From the matrix that was used for drawing. LinearEyeDepth would be metres off at 5 km.
    return UNITY_MATRIX_P._m23 / (RawAt(place) + UNITY_MATRIX_P._m22);
  }

  // Metres along the direction in which the camera looks. 0 is the sky. It is less for what is
  // behind the camera.
  float Planar(float4 position) {
    Look look = Find(position);
    return Depth(look.place) * look.planar;
  }

  // Metres in a line from the camera. 0 is the sky.
  float Perspective(float4 position) {
    Look look = Find(position);
    return Depth(look.place) * look.straight;
  }
  ENDHLSL

  SubShader {
    Tags { "RenderPipeline" = "UniversalPipeline" }
    ZTest Always ZWrite Off Cull Off Blend Off

    Pass {
      Name "0 Scene"
      HLSLPROGRAM
      // The place for everything that the sensor chip does. The texture has the sRGB curve.
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        return float4(saturate(LOAD_TEXTURE2D(_Source, uint2(position.xy)).rgb), 1);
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

    Pass {
      Name "7 Lens"
      // Every flat view adds the light that it knows
      Blend One One
      HLSLPROGRAM
      float4 _Axis;     // of the lens: xy its pixel, z how fast it gets darker around it
      float4 _Fringes;  // how much farther from the axis red, green and blue light looks

  #ifdef LENS
      float3 Direction(int2 pixel) { return LOAD_TEXTURE2D(_Directions, pixel + _Border).xyz; }

      // Smooth between the middles of the pixels, unlike everything above
      float3 Light(float2 position) {
        int2 pixel = int2(floor(position - 0.5));
        float2 share = position - 0.5 - pixel;
        float3 direction = lerp(
            lerp(Direction(pixel), Direction(pixel + int2(1, 0)), share.x),
            lerp(Direction(pixel + int2(0, 1)), Direction(pixel + int2(1, 1)), share.x), share.y);
        if (!IsHere(direction)) return 0;
        float2 size;
        _Source.GetDimensions(size.x, size.y);
        return SAMPLE_TEXTURE2D_LOD(
            _Source, sampler_LinearClamp, Follow(direction).place / size, 0).rgb;
      }
  #else
      float3 Light(float2 position) { return 0; }
  #endif

      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        float2 off = position.xy - _Axis.xy;
        float3 light = float3(Light(_Axis.xy + off * _Fringes.r).r, Light(position.xy).g,
                              Light(_Axis.xy + off * _Fringes.b).b);
        float darker = 1 + _Axis.z * dot(off, off);
        return float4(light / (darker * darker), 0);
      }
      ENDHLSL
    }
  }

  Fallback Off
}
