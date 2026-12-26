// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using UnityEngine;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Moves the sun when a client has set the time of day and while that time passes. The core
    /// of the simulator knows what time it is and where sun and moon are then.
    /// </summary>
    public static class TimeOfDay
    {
        private static readonly float[] Numbers = new float[7];
        private static readonly float[] Direction = new float[3];

        // Between two moves, in s of the simulation. The sun stands still if it is negative.
        private static float _interval = -1;
        private static long _lastMove;  // ns

        /// <summary>Returns false if there is no sun.</summary>
        public static bool Start(float interval)
        {
            if (!MoveSun()) return false;
            _interval = interval;
            return true;
        }

        public static void Update()
        {
            if (_interval < 0) return;
            if (PInvokeWrapper.GetSimTimeNanos() - _lastMove >= 1e9 * _interval) MoveSun();
        }

        /// <summary>To be called when the scene is unloaded.</summary>
        public static void Stop()
        {
            _interval = -1;
            SkyLight.ForgetTime();
        }

        private static bool MoveSun()
        {
            _lastMove = PInvokeWrapper.GetSimTimeNanos();
            return PInvokeWrapper.GetSunAndMoon(Numbers) &&
                   SkyLight.SetTime(GetDirection(0), GetDirection(3), Numbers[6]);
        }

        private static Vector3 GetDirection(int first)
        {
            System.Array.Copy(Numbers, first, Direction, 0, 3);
            return GeneratedWorld.ToUnity(Direction);
        }
    }
}
