// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Runtime.InteropServices;
using System.Threading;
using UnityEngine.Rendering;
using UnityProjectAirSim.Robot;

namespace UnityProjectAirSim.Sensors
{
    /// <summary>
    /// A sensor that has to look at the world at exact simulated times.
    /// </summary>
    public interface ITimedSensor
    {
        /// <summary>
        /// Called at the end of every simulation step, not on the main thread.
        /// Returns true if the sensor has to look at the world now. requests is how often
        /// clients had asked it to do so until now.
        /// </summary>
        bool IsDue(Int64 simTime, out Int64 requests);

        /// <summary>
        /// Called on the main thread while everything is where it was at simTime.
        /// The sensor calls published() once its result is on its way to the client.
        /// </summary>
        void Capture(Int64 simTime, Int64 requests, Action published);

        /// <summary>After everything that was asked from the graphics card has come.</summary>
        void OnFetched() { }

        /// <summary>Waits for results that are still being worked on.</summary>
        void Finish();
    }

    /// <summary>
    /// Takes camera images and laser scans at the simulated time they are due.
    ///
    /// The simulation runs on its own thread and can be much faster or slower than
    /// Unity. When a sensor is due at the end of a simulation step, the position of
    /// every robot is noted. The main thread puts the robots back there, captures, and
    /// returns them to their latest position. The simulation may run ahead meanwhile,
    /// but it waits if a result would become older than MaxLag. So no image is lost,
    /// and each shows exactly the moment of its time stamp, at any simulation speed.
    /// </summary>
    public static class CaptureSchedule
    {
        // 40 ms lets the simulation keep real time if Unity draws at least 25 frames/s
        private const Int64 MaxLag = 40_000_000;

        // Stop waiting if Unity draws nothing for this long, e.g. paused in the editor
        private static readonly TimeSpan GiveUpAfter = TimeSpan.FromSeconds(5);

        // Leave Unity time for its other work in every frame
        private const long MaxCaptureMilliseconds = 15;

        // Without a new step for this long, the simulation counts as paused
        private const long PausedAfterMilliseconds = 50;

        private class Moment
        {
            public Int64 SimTime;
            public List<(ITimedSensor sensor, Int64 requests)> Sensors;
            public List<(UnityRobot robot, UnityRobot.State state)> Robots;
            public int Unpublished;
        }

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate void StepFinishedDelegate(Int64 simTime);
        private static readonly StepFinishedDelegate StepFinishedInstance = OnStepFinished;

        private static readonly object _lock = new object();
        private static readonly List<UnityRobot> _robots = new List<UnityRobot>();
        private static readonly List<ITimedSensor> _sensors = new List<ITimedSensor>();
        private static readonly Queue<Moment> _toCapture = new Queue<Moment>();
        private static readonly LinkedList<Moment> _unpublished = new LinkedList<Moment>();
        private static readonly Stopwatch _sinceLastStep = new Stopwatch();
        private static readonly Stopwatch _sinceLastFrame = new Stopwatch();
        private static bool _running = false;
        private static bool _gaveUp = false;

        /// <summary>Starts watching the current scene of the simulation.</summary>
        public static void Start()
        {
            lock (_lock)
            {
                _running = true;
                _gaveUp = false;
                _sinceLastStep.Restart();
                _sinceLastFrame.Restart();
            }
            PInvokeWrapper.SetStepFinishedCallback(
                Marshal.GetFunctionPointerForDelegate(StepFinishedInstance));
        }

        /// <summary>
        /// Lets the simulation run on without captures and forgets the scene. Has to be
        /// called on the main thread before it waits for the simulation to stop.
        /// </summary>
        public static void Stop()
        {
            lock (_lock)
            {
                _running = false;
                ForgetMoments();
            }
            foreach (var sensor in _sensors) sensor.Finish();
            lock (_lock)
            {
                _sensors.Clear();
                _robots.Clear();
            }
        }

        public static void Add(UnityRobot robot)
        {
            lock (_lock) _robots.Add(robot);
        }

        public static void Add(ITimedSensor sensor)
        {
            lock (_lock) _sensors.Add(sensor);
        }

        /// <summary>
        /// Captures everything that is due. Called on the main thread in every frame.
        /// </summary>
        public static void CaptureDue()
        {
            lock (_lock)
            {
                _gaveUp = false;
                _sinceLastFrame.Restart();

                // A paused simulation has no steps, but someone may still ask for an image
                if (_running && _sinceLastStep.ElapsedMilliseconds > PausedAfterMilliseconds)
                {
                    NoteMoment(PInvokeWrapper.GetSimTimeNanos());
                }
            }

            var busy = Stopwatch.StartNew();
            Moment moment = null;
            while (busy.ElapsedMilliseconds < MaxCaptureMilliseconds)
            {
                Moment next;
                lock (_lock)
                {
                    if (_toCapture.Count == 0) break;
                    next = _toCapture.Dequeue();
                }
                moment = next;

                // A script of the world may have destroyed one of them
                foreach (var (robot, state) in moment.Robots)
                {
                    if (robot != null) robot.Place(state);
                }
                foreach (var (sensor, requests) in moment.Sensors)
                {
                    try
                    {
                        sensor.Capture(next.SimTime, requests, () => OnPublished(next));
                    }
                    catch (Exception e)
                    {
                        UnityEngine.Debug.LogException(e);
                        OnPublished(next);
                    }
                }

                // Fetch the images of all cameras together, so that the graphics card can work
                // on the first while the next is prepared
                AsyncGPUReadback.WaitAllRequests();
                foreach (var (sensor, _) in moment.Sensors) sensor.OnFetched();
            }

            if (moment != null)
            {
                foreach (var (robot, _) in moment.Robots)
                {
                    if (robot != null) robot.Place(robot.GetState());
                }
            }
        }

        // Called by the simulation, which waits until this returns
        private static void OnStepFinished(Int64 simTime)
        {
            try
            {
                lock (_lock)
                {
                    _sinceLastStep.Restart();
                    if (!_running || _gaveUp) return;

                    NoteMoment(simTime);

                    while (_unpublished.Count > 0 &&
                           simTime - _unpublished.First.Value.SimTime >= MaxLag)
                    {
                        // Large images may take longer, but then Unity still draws
                        if (!Monitor.Wait(_lock, 500) && _sinceLastFrame.Elapsed > GiveUpAfter)
                        {
                            UnityEngine.Debug.LogError(
                                "The simulation no longer waits for camera images and laser " +
                                "scans because Unity has stopped drawing.");
                            _gaveUp = true;
                            ForgetMoments();
                        }
                    }
                }
            }
            catch (Exception e)  // must not reach the simulation, it would crash
            {
                UnityEngine.Debug.LogException(e);
            }
        }

        private static void NoteMoment(Int64 simTime)
        {
            List<(ITimedSensor, Int64)> due = null;
            foreach (var sensor in _sensors)
            {
                if (!sensor.IsDue(simTime, out var requests)) continue;
                (due ??= new List<(ITimedSensor, Int64)>()).Add((sensor, requests));
            }
            if (due == null) return;

            var moment = new Moment
            {
                SimTime = simTime,
                Sensors = due,
                Robots = _robots.Select(robot => (robot, robot.GetState())).ToList(),
                Unpublished = due.Count
            };
            _toCapture.Enqueue(moment);
            _unpublished.AddLast(moment);
        }

        private static void OnPublished(Moment moment)
        {
            lock (_lock)
            {
                if (--moment.Unpublished > 0) return;
                _unpublished.Remove(moment);
                Monitor.PulseAll(_lock);
            }
        }

        private static void ForgetMoments()
        {
            _toCapture.Clear();
            _unpublished.Clear();
            Monitor.PulseAll(_lock);
        }
    }
}
