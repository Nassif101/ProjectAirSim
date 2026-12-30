// Copyright (C) 2026 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using UnityEngine;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>How a camera moves at the moment of a picture, seen from itself.</summary>
    public struct Movement
    {
        public Vector3 Speed;  // m/s to the right, up and ahead
        public Vector3 TurnRate;  // rad/s around these axes

        // From points around the camera to a box around its robot, which reaches from -1 to 1
        public Matrix4x4 ToRobot;
    }

    /// <summary>
    /// What the chip of a camera makes of the light. It collects it for a while, row by row, so
    /// a camera that moves sees everything blurred and bent. Then it counts electrons, which
    /// makes noise. For how long it collects light is up to the simulator, see
    /// camera_exposure.hpp there. The shader SensorPictures does the rest.
    /// </summary>
    public sealed class Chip
    {
        // Views are drawn with enough around the picture for a camera that turns this fast
        private const float FastestTurn = 5;  // rad/s
        private const float WidestMargin = 0.3f;  // rad

        // Movement is shown in so many moments that everything beyond this distance goes on by
        // not more than about a pixel from one to the next
        private const float Near = 1;  // m
        private const int MostMoments = 64;

        private readonly int _robotIndex, _sensorIndex;
        private readonly InteropChip _chip;

        public bool IsAutomatic => _chip.isAutomatic != 0;

        /// <summary>Whether anything can move while it takes a picture</summary>
        public bool HasShutter => _chip.longestExposureTime > 0 || _chip.readoutTime > 0;

        /// <summary>How much more than the picture has to be drawn on each side, in rad</summary>
        public float Margin => Mathf.Min(
            WidestMargin, FastestTurn * (_chip.longestExposureTime + _chip.readoutTime) / 2);

        public Chip(int robotIndex, int sensorIndex)
        {
            (_robotIndex, _sensorIndex) = (robotIndex, sensorIndex);
            PInvokeWrapper.CameraGetChip(robotIndex, sensorIndex, out _chip);
        }

        /// <param name="brightness">Of parts of the picture with the usual exposure. Negative
        /// where no light gets.</param>
        public InteropExposure GetExposure(Int64 simTime, float[] brightness) =>
            PInvokeWrapper.CameraGetExposure(
                _robotIndex, _sensorIndex, simTime, brightness, brightness.Length);

        public static readonly InteropExposure UsualExposure =
            new InteropExposure { light = 1, gain = 1 };

        /// <summary>Tells the shader how to turn light into a picture</summary>
        public void Use(InteropExposure exposure, Int64 simTime, MaterialPropertyBlock values)
        {
            bool hasNoise = _chip.fullWell > 0;
            float fullWell = hasNoise ? _chip.fullWell : 1;
            values.SetVector("_Chip", new Vector4(
                fullWell * exposure.light, exposure.gain / fullWell,
                hasNoise ? _chip.readNoise : -1));
            // Other noise in each picture and camera, but the same again in the next run
            int camera = 64 * _robotIndex + _sensorIndex;
            values.SetInteger("_Picture", unchecked((int)(simTime / 1000) + 1000003 * camera));
        }

        /// <summary>Tells the shader what the camera does while it collects light</summary>
        /// <param name="focalLength">In pixels</param>
        public void Move(Movement movement, float exposureTime, int height, float focalLength,
                         MaterialPropertyBlock values)
        {
            float speed = movement.Speed.magnitude, rate = movement.TurnRate.magnitude;
            bool moves = (speed > 0 || rate > 0) && (exposureTime > 0 || _chip.readoutTime > 0);
            // Towards the corners of a flat picture it is about twice as much as in the middle
            float pixels = focalLength * exposureTime * (2 * rate + speed / Near);
            values.SetVector("_Shutter", new Vector4(
                exposureTime, _chip.readoutTime,
                moves ? Mathf.Clamp(Mathf.CeilToInt(pixels), 1, MostMoments) : 0, height));
            Vector4 way = movement.Speed;
            way.w = focalLength * speed;
            values.SetVector("_Speed", way);
            Vector4 turn = rate > 0 ? movement.TurnRate / rate : Vector3.zero;
            turn.w = rate;
            values.SetVector("_Turn", turn);
            values.SetMatrix("_Robot", movement.ToRobot);
        }

        /// <summary>Tells the shader that nothing moves</summary>
        public static void Hold(MaterialPropertyBlock values) =>
            values.SetVector("_Shutter", Vector4.zero);
    }
}
