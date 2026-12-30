// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using Newtonsoft.Json;
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;
using UnityProjectAirSim.Config;
using UnityProjectAirSim.Sensors;
using UnityProjectAirSim.Weather;
using UnityProjectAirSim.World;
using UnityEngine;

namespace UnityProjectAirSim.Robot
{
    public class UnityRobot : MonoBehaviour, IMoving
    {
        string RobotName;
        int SimRobotIndex = -1;
        InteropKinematics RobotKinematics;
        Int64 KinematicsUpdatedTimeStamp = 0;

        // The latest transform of each moving link
        Dictionary<string, InteropActuatedTransform> RobotActuatedTransforms =
            new Dictionary<string, InteropActuatedTransform>();

        // Where the robot and its moving links are at one moment
        private class State
        {
            public InteropPose Pose;
            public InteropTwist Twist;
            public Dictionary<string, InteropActuatedTransform> ActuatedTransforms;
        }
        private InteropTwist _twist;  // at the moment to which it was put
        InteropCollisionInfo CollisionInfo;
        Mutex UpdateMutex = new Mutex();

        delegate bool SetKinematicsDelegate(InteropKinematics kin, Int64 timeStamp);
        SetKinematicsDelegate SetKinematicsDelegateInstance;

        delegate bool SetActuatedTransformDelegate(
            InteropActuatedTransform actuatedTransform, Int64 timeStamp);
        SetActuatedTransformDelegate SetActuatedTransformDelegateInstance;

        private List<GameObject> _linkChildObjects = new List<GameObject>();
        private Dictionary<string, GameObject> _linkChildObjectsDict =
            new Dictionary<string, GameObject>();
        private List<UnityRobotJoint> _joints = new List<UnityRobotJoint>();
        private List<(string, UnitySensor)> _sensors =
            new List<(string, UnitySensor)>();
        private bool _reportsCollisions = false;  // the simulator can do it better

        private void Awake() { }

        // Start is called before the first frame update
        void Start() { }

        // Update is called once per rendered frame
        void Update() { }

        // FixedUpdate is called once per fixed time step for Unity physics
        // set in the project settings > Time > Fixed Timestep (0.02 sec default)
        void FixedUpdate() { Place(GetState()); }

        public Action NotePlace()
        {
            var state = GetState();
            return () =>
            {
                // A script of the world may have destroyed it
                if (this != null) Place(state);
            };
        }

        // The latest state. Can be called from any thread.
        private State GetState()
        {
            UpdateMutex.WaitOne();
            var state = new State
            {
                Pose = RobotKinematics.pose,
                Twist = RobotKinematics.twist,
                ActuatedTransforms =
                    new Dictionary<string, InteropActuatedTransform>(RobotActuatedTransforms)
            };
            UpdateMutex.ReleaseMutex();
            return state;
        }

        // Moves the robot and its links to where they are in the state
        private void Place(State state)
        {
            _twist = state.Twist;
            transform.position = UnityTransform.NEDToUnityEUN(state.Pose.position);
            transform.rotation = UnityTransform.NEDToUnityEUN(state.Pose.orientation);

            foreach (var actuatedTransform in state.ActuatedTransforms)
            {
                if (_linkChildObjectsDict.TryGetValue(actuatedTransform.Key, out var link))
                {
                    link.GetComponent<UnityRobotLink>().SetActuatedTransform(
                        actuatedTransform.Value);
                }
                else
                {
                    // TODO Log warning
                }
            }
            IndoorLight.LightUp(this);
        }

        /// <summary>How a camera on this robot moves at the moment to which it was put</summary>
        /// <param name="level">Points the camera again after the robot was moved</param>
        public Movement GetMovementOf(Transform camera, Action level)
        {
            // See how it gets here from where it was a little earlier. So what a gimbal doesn't
            // let through is missing. All this happens around 0, because numbers get less exact
            // far away from it.
            const float seconds = 0.001f;
            var (position, rotation) = (transform.position, transform.rotation);
            Pose PutTo(Vector3 place, Quaternion direction)
            {
                transform.SetPositionAndRotation(place, direction);
                level();
                return new Pose(camera.position, camera.rotation);
            }

            var speed = UnityTransform.NEDToUnityEUN(_twist.linear);
            var rates = _twist.angular;  // around the axes of the robot
            var turnRate = new Vector3(-rates.y, rates.z, -rates.x);
            var turn = Quaternion.AngleAxis(
                turnRate.magnitude * seconds * Mathf.Rad2Deg, turnRate.normalized);
            var before = PutTo(-seconds * speed, rotation * Quaternion.Inverse(turn));
            var now = PutTo(Vector3.zero, rotation);
            transform.SetPositionAndRotation(position, rotation);
            level();

            var turned = Quaternion.Inverse(before.rotation) * now.rotation;
            return new Movement
            {
                Speed = Quaternion.Inverse(now.rotation) * (now.position - before.position) /
                        seconds,
                // Twice the sine of half of such a small angle is the angle
                TurnRate = 2 / seconds * Mathf.Sign(turned.w) *
                           new Vector3(turned.x, turned.y, turned.z),
                ToRobot = GetWayToBody() * transform.worldToLocalMatrix *
                          camera.localToWorldMatrix
            };
        }

        // From the robot to a box around everything that is drawn of it, from -1 to 1
        private Matrix4x4 GetWayToBody()
        {
            Bounds? body = null;
            foreach (var part in GetComponentsInChildren<MeshRenderer>())
            {
                var toRobot = transform.worldToLocalMatrix * part.localToWorldMatrix;
                var bounds = part.localBounds;
                for (int corner = 0; corner < 8; ++corner)
                {
                    var share = new Vector3(corner % 2, corner / 2 % 2, corner / 4);
                    var point = toRobot.MultiplyPoint3x4(
                        bounds.min + Vector3.Scale(bounds.size, share));
                    var grown = body ?? new Bounds(point, Vector3.zero);
                    grown.Encapsulate(point);
                    body = grown;
                }
            }
            if (body is not Bounds box)  // then everything is outside
                return new Matrix4x4(default, default, default, new Vector4(2, 2, 2, 1));
            box.Expand(0.04f);
            return Matrix4x4.Scale(new Vector3(
                       1 / box.extents.x, 1 / box.extents.y, 1 / box.extents.z)) *
                   Matrix4x4.Translate(-box.center);
        }

        public void Initialize(RobotConfig robotConfig, string robotName,
                               PoseConfig poseConfig)
        {
            RobotName = robotName;
            SimRobotIndex = PInvokeWrapper.GetActorIndex(RobotName);

            RobotKinematics.pose = new InteropPose(
                poseConfig.Position, poseConfig.Rotation.ToQuaternion());
            UnityUtils.InitializePose(gameObject, poseConfig);
            InitializeLinks(robotConfig.Links);
            InitializeJoints(robotConfig.Joints);
            InitializeBody(robotConfig.Links[0].Collision);
            InitializeSensors(robotConfig.Sensors);

            // Connect callback delegates to the instance method of this UnityRobot
            // instance
            SetKinematicsDelegateInstance = this.SetUnityRobotKinematics;
            PInvokeWrapper.SetRobotKinematicsCallback(
                SimRobotIndex,
                Marshal.GetFunctionPointerForDelegate(SetKinematicsDelegateInstance));

            CaptureSchedule.Add(this);

            SetActuatedTransformDelegateInstance = this.SetUnityRobotActuatedTransform;
            PInvokeWrapper.SetActuatedTransformCallback(
                SimRobotIndex, Marshal.GetFunctionPointerForDelegate(
                                   SetActuatedTransformDelegateInstance));
        }

        public bool SetUnityRobotKinematics(InteropKinematics kin, Int64 timeStamp)
        {
            UpdateMutex.WaitOne();
            RobotKinematics = kin;
            KinematicsUpdatedTimeStamp = timeStamp;
            UpdateMutex.ReleaseMutex();
            return true;
        }

        public bool SetUnityRobotActuatedTransform(
            InteropActuatedTransform actuatedTransform, Int64 timeStamp)
        {
            UpdateMutex.WaitOne();
            string linkId = Marshal.PtrToStringAnsi(actuatedTransform.actuated_link_id);
            RobotActuatedTransforms[linkId] = actuatedTransform;
            UpdateMutex.ReleaseMutex();
            return true;
        }

        private void InitializeLinks(LinkConfig[] linkConfigs)
        {
            InitializeRootLink(linkConfigs[0]);

            for (int linkIndex = 1; linkIndex < linkConfigs.Length; ++linkIndex)
            {
                var linkObject = UnityUtils.CreateAsChildObject<UnityRobotLink>(
                    linkConfigs[linkIndex].Name, gameObject);
                _linkChildObjects.Add(linkObject);
                _linkChildObjectsDict.Add(linkConfigs[linkIndex].Name, linkObject);

                var linkComponent = linkObject.GetComponent<UnityRobotLink>();
                linkComponent.Initialize(linkConfigs[linkIndex]);
            }
        }

        private void InitializeRootLink(LinkConfig rootLinkConfig)
        {
            var linkComponent = gameObject.AddComponent<UnityRobotLink>();
            linkComponent.Initialize(rootLinkConfig, IsRoot: true);
        }

        // The simulator looks for contacts itself if it can and needs the shape
        // of the robot for that. It makes a simple one from the size of the robot
        // and its rotors if Unity does not have its model. Then Unity only looks for
        // triggers. Otherwise it has to report the contacts.
        private void InitializeBody(CollisionConfig collisionConfig)
        {
            if (collisionConfig == null || !collisionConfig.IsEnabled)
            {
                return;
            }

            var points = new InteropVector3[0];
            var hasModel = TryGetComponent<MeshCollider>(out var body);
            if (hasModel && MeshReader.Read(body.sharedMesh, out var corners, out _))
            {
                points = System.Array.ConvertAll(
                    corners, corner => UnityTransform.UnityEUNToNED(corner));
            }
            var findsContacts =
                PInvokeWrapper.SetRobotBody(SimRobotIndex, points, points.Length);
            if (!hasModel) return;
            var link = GetComponent<UnityRobotLink>();
            if (findsContacts)
            {
                link.TouchTriggers();
            }
            else
            {
                link.ReportCollisions();
                _reportsCollisions = true;
                GeneratedWorld.AddColliders();
            }
        }

        private void InitializeJoints(JointConfig[] jointConfigs)
        {
            foreach (var jointConfig in jointConfigs)
            {
                _joints.Add(new UnityRobotJoint(jointConfig));
            }
        }

        private void InitializeSensors(SensorConfig[] sensorConfigs)
        {
            foreach (var sensorConfig in sensorConfigs)
            {
                UnitySensorFactory.CreateSensor(SimRobotIndex, sensorConfig, gameObject,
                                                out var id, out var sensor);
                _sensors.Add((id, sensor));
                if (sensor is ITimedSensor timedSensor) CaptureSchedule.Add(timedSensor);
            }
        }

        // Unity also calls this for things with a Rigidbody that touch a robot whose
        // contacts the simulator finds
        void OnCollisionEnter(Collision collision)
        {
            if (!_reportsCollisions) return;
            CollisionInfo.has_collided = true;
            CollisionInfo.segmentation_id = -1;
            CollisionInfo.object_name = Labels.ObjectOf(collision.collider).name;
            UnityTransform.UnityEUNToNED(collision.contacts[0].normal,
                                         ref CollisionInfo.normal);
            UnityTransform.UnityEUNToNED(collision.contacts[0].point,
                                         ref CollisionInfo.impact_point);
            CollisionInfo.position = RobotKinematics.pose.position;
            CollisionInfo.penetration_depth = -collision.contacts[0].separation;
            CollisionInfo.time_stamp = KinematicsUpdatedTimeStamp;

            PInvokeWrapper.InvokeCollisionDetection(SimRobotIndex, CollisionInfo);
            Debug.Log("OnCollisionEnter: " + collision.collider.name);
        }

        void OnCollisionStay(Collision collision)
        {
            // CollisionInfo.has_collided = true;
            // CollisionInfo.segmentation_id = -1;
            // CollisionInfo.object_name = collision.collider.name;
            // UnityTransform.UnityEUNToNED(collision.contacts[0].normal, ref
            // CollisionInfo.normal);
            // UnityTransform.UnityEUNToNED(collision.contacts[0].point, ref
            // CollisionInfo.impact_point); CollisionInfo.position =
            // RobotKinematics.pose.position; CollisionInfo.penetration_depth =
            // collision.contacts[0].separation; CollisionInfo.object_name =
            // collision.collider.name; CollisionInfo.time_stamp =
            // KinematicsUpdatedTimeStamp;

            // TODO Do something with this new CollisionInfo?
        }

        void OnCollisionExit()
        {
            if (!_reportsCollisions) return;
            CollisionInfo.has_collided = false;
            PInvokeWrapper.SetRobotHasCollided(SimRobotIndex, false);
            Debug.Log("OnCollisionExit");
        }
    }
}