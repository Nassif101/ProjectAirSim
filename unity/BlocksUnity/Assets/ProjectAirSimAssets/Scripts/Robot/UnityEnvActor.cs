// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System;
using System.Linq;
using UnityProjectAirSim.Config;
using UnityProjectAirSim.Sensors;
using UnityProjectAirSim.World;
using UnityEngine;

namespace UnityProjectAirSim.Robot
{
    /// <summary>
    /// Something that the simulator moves along a path, such as a person or another drone.
    /// </summary>
    public class UnityEnvActor : MonoBehaviour, IMoving
    {
        private int _index;
        private Transform[] _parts;
        private Vector3 _centre;

        /// <summary>Makes one that a scene file describes.</summary>
        public static GameObject Create(EnvActorConfig config)
        {
            var shown = new GameObject(config.Name);
            var links = (config.Model?.Links ?? new LinkConfig[0]).Select((link, i) =>
            {
                var part = UnityUtils.CreateAsChildObject<UnityRobotLink>(link.Name, shown);
                part.GetComponent<UnityRobotLink>().Initialize(link, IsRoot: i == 0);
                return part.transform;
            }).ToArray();
            var actor = shown.AddComponent<UnityEnvActor>();
            actor.Initialize(config.Name, links, Vector3.zero);
            actor.SendBody();
            return shown;
        }

        // Robots can hit the solid around its first link
        private void SendBody()
        {
            var body = GetComponentInChildren<MeshCollider>();
            if (body == null || !body.enabled ||
                !MeshReader.Read(body.sharedMesh, out var corners, out _))
            {
                return;
            }
            var toActor = transform.worldToLocalMatrix * body.transform.localToWorldMatrix;
            var points = Array.ConvertAll(corners, corner => UnityTransform.UnityEUNToNED(
                                                       toActor.MultiplyPoint3x4(corner)));
            PInvokeWrapper.SetEnvActorBody(_index, points, points.Length);
        }

        /// <param name="parts">What moves in relation to the rest, such as its legs.</param>
        /// <param name="centre">Where it gets its light, in relation to it.</param>
        public void Initialize(string actorName, Transform[] parts, Vector3 centre)
        {
            _index = PInvokeWrapper.GetEnvActorIndex(actorName);
            _parts = parts;
            _centre = centre;
            Update();
            CaptureSchedule.Add(this);
        }

        private void Update() { NotePlace()(); }

        public Action NotePlace()
        {
            // Its own place, and then that of each part in relation to it
            var places = new InteropPose[1 + _parts.Length];
            var isKnown = PInvokeWrapper.GetEnvActorPlaces(_index, places, places.Length);
            return () =>
            {
                // A script of the world may have destroyed it
                if (isKnown && this != null) Place(places);
            };
        }

        private void Place(InteropPose[] places)
        {
            transform.SetPositionAndRotation(
                UnityTransform.NEDToUnityEUN(places[0].position),
                UnityTransform.NEDToUnityEUN(places[0].orientation));
            for (int i = 0; i < _parts.Length; ++i)
            {
                _parts[i].SetLocalPositionAndRotation(
                    UnityTransform.NEDToUnityEUN(places[i + 1].position),
                    UnityTransform.NEDToUnityEUN(places[i + 1].orientation));
            }
            IndoorLight.LightUp(this, _centre);
        }
    }
}
