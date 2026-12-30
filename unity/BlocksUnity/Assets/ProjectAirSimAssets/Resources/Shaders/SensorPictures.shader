// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

// The last step of every picture that a camera sends: from what URP has drawn to the values
// of the picture. The number of a pass is the number of the image type, and more follow.
// Single pixels are read, nothing is smoothed. Everything that Unity draws into a texture
// starts with the lowest row, on every graphics card, and so do these pictures.
//
// With the keyword LENS, URP has drawn a flat view, which shows what some of the pixels of the
// picture see, or all of them. The other pixels keep what they have. See Lens.cs and Chip.cs.

Shader "Hidden/SensorPictures" {
  HLSLINCLUDE
  #pragma target 4.5
  #pragma vertex Vert
  #pragma fragment Frag
  #pragma multi_compile_local _ LENS
  #include "Packages/com.unity.render-pipelines.universal/ShaderLibrary/Core.hlsl"
  #include "Packages/com.unity.render-pipelines.core/ShaderLibrary/Color.hlsl"
  #include "Packages/com.unity.render-pipelines.core/Runtime/Sampling/Hashes.hlsl"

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

  float4 _Axis;     // of the lens: xy its pixel, z how fast it gets darker around it
  float4 _Fringes;  // how much farther from the axis red, green and blue light looks

  TEXTURE2D_FLOAT(_Distance);  // metres along the axis of the flat view, 0 is the sky
  float4 _Shutter;   // x seconds of light, y seconds from the first row to the last one, z in how
                     // many moments (0 if nothing moves), w rows of the picture
  float4 _Speed;     // xyz of the camera along its axes, m/s, w pixels/s for things 1 m away
  float4 _Turn;      // xyz the axis around which it turns, w rad/s
  float4x4 _Robot;   // from the axes of the camera to a box around its robot, from -1 to 1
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

#ifdef LENS
  float3 DirectionOf(int2 pixel) { return LOAD_TEXTURE2D(_Directions, pixel + _Border).xyz; }

  // Smooth between the middles of the pixels, unlike everything above
  float3 DirectionAt(float2 position) {
    int2 pixel = int2(floor(position - 0.5));
    float2 share = position - 0.5 - pixel;
    return lerp(
        lerp(DirectionOf(pixel), DirectionOf(pixel + int2(1, 0)), share.x),
        lerp(DirectionOf(pixel + int2(0, 1)), DirectionOf(pixel + int2(1, 1)), share.x), share.y);
  }

  float3 LightFrom(float3 direction) {
    float2 size;
    _Source.GetDimensions(size.x, size.y);
    return SAMPLE_TEXTURE2D_LOD(
        _Source, sampler_LinearClamp, Follow(direction).place / size, 0).rgb;
  }

  // The thing that there is in this direction, in metres from the camera
  float3 PointIn(float3 direction) {
    int2 size;
    _Distance.GetDimensions(size.x, size.y);
    float distance = LOAD_TEXTURE2D(
        _Distance, clamp(int2(Follow(direction).place), 0, size - 1)).r;
    return direction / dot(_Ahead.xyz, direction) * (distance == 0 ? 1e6 : distance);
  }

  bool IsRobot(float3 place) { return all(abs(mul(_Robot, float4(place, 1)).xyz) < 1); }

  // The view was drawn at the time of the picture. This many seconds later, the camera has moved
  // on, and a pixel that looked in this direction gets its light from another one.
  float3 LightAfter(float3 direction, float time) {
    float2 turn;
    sincos(_Turn.w * time, turn.x, turn.y);
    float3 turned = normalize(
        direction * turn.y + cross(_Turn.xyz, direction) * turn.x +
        _Turn.xyz * dot(_Turn.xyz, direction) * (1 - turn.y));
    if (!IsHere(turned)) return 0;

    // From the new place, go this way until there is something. In the view that is a line. It
    // ends where the pixel looks, because far away things don't seem to move. All distances are
    // the reverse here, in 1/m, so that all steps along this line are equally long.
    float3 from = _Speed.xyz * time;
    // Things that are nearer than this are beside or behind the camera in the view
    float nearest = max(1, -2 * dot(_Ahead.xyz, from) / dot(_Ahead.xyz, turned));
    int steps = clamp(int(ceil(abs(time) * _Speed.w / nearest)), 1, 64);
    float size = 1 / (nearest * steps), before = 1e6, farthest = 1e6;
    float3 beside = turned;
    for (int i = steps; i >= 0; --i) {
      float3 way = turned + from * (i * size);
      float3 thing = PointIn(way);
      if (IsRobot(thing)) continue;  // it comes along, and nobody knows what is behind it
      float here = i * size / dot(_Ahead.xyz, way), surface = 1 / dot(_Ahead.xyz, thing);
      if (surface < here && surface < 1.1 * farthest + 1e-4) {
        farthest = surface;
        beside = way + from * size;  // not right at the edge, where the colours are mixed
      }
      if (surface >= here - size && surface <= before + size) {  // now it is about there
        for (int k = 0; k < 2; ++k) {
          way = from + turned * dot(thing - from, turned);
          thing = PointIn(way);
        }
        if (abs(1 / dot(_Ahead.xyz, way) - 1 / dot(_Ahead.xyz, thing)) < size / 2)
          return LightFrom(IsRobot(thing) ? direction : way);
      }  // otherwise it is not there yet, or goes on behind that thing
      before = here;
    }
    // What is behind the thing is not in the view. So take what is beside it.
    return LightFrom(beside);
  }

  // What falls onto the chip while it collects light, at this place and in this row
  float3 Light(float2 position, float row) {
    float3 direction = DirectionAt(position);
    if (!any(direction != 0)) return 0;
    bool moves = _Shutter.z > 0;
    if (moves) moves = !IsRobot(PointIn(direction));
    if (!moves) return IsHere(direction) ? LightFrom(direction) : 0;

    float3 light = 0;
    float middle = _Shutter.y * (0.5 - row / _Shutter.w);  // the upper rows come first
    for (int i = 0; i < int(_Shutter.z); ++i)
      light += LightAfter(direction, middle + _Shutter.x * ((i + 0.5) / _Shutter.z - 0.5));
    return light / _Shutter.z;
  }

  float3 Light(float2 position) {
    float2 off = position - _Axis.xy;
    float3 light = Light(position, position.y);
    if (_Fringes.r != 1) {
      light.r = Light(_Axis.xy + off * _Fringes.r, position.y).r;
      light.b = Light(_Axis.xy + off * _Fringes.b, position.y).b;
    }
    float darker = 1 + _Axis.z * dot(off, off);
    return light / (darker * darker);
  }

  bool HasLight(float2 position) { return IsHere(DirectionAt(position)); }
#else
  float3 Light(float2 position) { return LOAD_TEXTURE2D(_Source, uint2(position)).rgb; }

  bool HasLight(float2 position) { return true; }
#endif
  ENDHLSL

  SubShader {
    Tags { "RenderPipeline" = "UniversalPipeline" }
    ZTest Always ZWrite Off Cull Off Blend Off

    Pass {
      Name "0 Scene"
      HLSLPROGRAM
      float3 _Chip;   // x electrons that white makes, y how much of white each one is, z noise of
                      // the reading, or -1 without any noise
      int _Picture;   // another number for each one

      // For each colour. On average 0, and as much above as below it. Most are nearer than 1.
      float3 Noise(uint2 pixel) {
        // Four numbers from 0 to 1. GenerateHashedRandomFloat would give similar ones to pixels
        // beside each other.
        float4 dice = (Pcg4d(uint4(pixel, uint(_Picture), 0)) >> 8u) / 16777216.0;
        float2 size = sqrt(-2 * log(1 - dice.xz)), turn = TWO_PI * dice.yw;
        return float3(size.x * float2(cos(turn.x), sin(turn.x)), size.y * cos(turn.y));
      }

      // The texture has the sRGB curve
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        uint2 pixel = uint2(position.xy);
        float3 electrons = LOAD_TEXTURE2D(_Source, pixel).rgb * _Chip.x;
        if (_Chip.z >= 0) {
          // Light comes in single portions, at random. So their number varies by its root.
          electrons += Noise(pixel) * sqrt(max(electrons, 0) + _Chip.z * _Chip.z);
        }
        return float4(saturate(electrons * _Chip.y), 1);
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
      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        return float4(Light(position.xy), 0);
      }
      ENDHLSL
    }

    Pass {
      Name "8 Distance"
      HLSLPROGRAM
      float Frag(float4 position : SV_POSITION) : SV_Target { return Depth(position.xy); }
      ENDHLSL
    }

    Pass {
      Name "9 Brightness"
      // Of large parts of the picture: x how bright they are, y how much of them gets light at
      // all. Here also, every flat view adds what it knows.
      Blend One One
      HLSLPROGRAM
      float4 _Part;  // xy its size in pixels

      float4 Frag(float4 position : SV_POSITION) : SV_Target {
        float2 sum = 0;
        for (int i = 0; i < 16; ++i) {
          float2 place = floor(position.xy) + (float2(i % 4, i / 4) + 0.5) / 4;
          float2 pixel = floor(place * _Part.xy) + 0.5;
          sum += float2(Luminance(Light(pixel)), HasLight(pixel));
        }
        return float4(sum / 16, 0, 0);
      }
      ENDHLSL
    }
  }

  Fallback Off
}
