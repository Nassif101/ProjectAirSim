// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using System.Runtime.InteropServices;

namespace UnityProjectAirSim
{
    public static class PInvokeWrapper
    {
        private const string DLL_NAME = "sim_unity_wrapper";

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool LoadServer(int topicsPort, int servicesPort);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool StartServer();

        [DllImport(DLL_NAME)]
        public static extern void StopServer();

        [DllImport(DLL_NAME)]
        public static extern void SetCallbackLoadExternalScene(
            IntPtr loadUnityScenePtr);

        [DllImport(DLL_NAME)]
        public static extern void SetCallbackStartExternalScene(
            IntPtr startUnityScenePtr);

        [DllImport(DLL_NAME)]
        public static extern void SetCallbackStopExternalScene(
            IntPtr stopUnityScenePtr);

        [DllImport(DLL_NAME)]
        public static extern void SetCallbackUnloadExternalScene(
            IntPtr unloadUnityScenePtr);

        [DllImport(DLL_NAME)]
        public static extern void SetStepFinishedCallback(IntPtr stepFinishedPtr);

        [DllImport(DLL_NAME)]
        public static extern IntPtr GetSceneConfigJSON();

        [DllImport(DLL_NAME)]
        public static extern Int32 GetActorIndex(string actorName);

        [DllImport(DLL_NAME)]
        public static extern Int32 GetEnvActorIndex(string name);

        [DllImport(DLL_NAME)]
        public static extern Int32 GetSensorIndex(Int32 actorIndex, string sensorId);

        [DllImport(DLL_NAME)]
        public static extern void InvokeCollisionDetection(
            Int32 actorIndex, InteropCollisionInfo collisionInfo);

        [DllImport(DLL_NAME)]
        public static extern IntPtr GetWorldJSON();

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetWorldMesh(Int32 model, Int32 look, Int32 mesh,
                                               out InteropWorldMesh worldMesh);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetWorldPartMesh(Int32 model, Int32 part, Int32 mesh,
                                                   out InteropWorldMesh worldMesh);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetWorldGround(out InteropWorldGround worldGround);

        [DllImport(DLL_NAME)]
        public static extern float MakeWorldLight();

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetWorldLight(Int32 thing, Int32 look, Int32 numberCount,
                                                [Out] float[] light);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetWorldLightAt(float[] place, [Out] float[] light);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetEnvActorPlaces(Int32 envActorIndex,
                                                    [Out] InteropPose[] places, Int32 count);

        [DllImport(DLL_NAME)]
        public static extern void ClearObstacles();

        [DllImport(DLL_NAME)]
        public static extern Int32 AddObstacle(string name, InteropVector3[] points,
                                               Int32 pointCount, float radius,
                                               InteropVector3[] columns);

        [DllImport(DLL_NAME)]
        public static extern Int32 AddObstacleMesh(
            InteropVector3[] points, Int32 pointCount, Int32[] triangles,
            Int32 triangleCount);

        [DllImport(DLL_NAME)]
        public static extern Int32 PlaceObstacleMesh(string name, Int32 mesh,
                                                     InteropVector3[] columns);

        [DllImport(DLL_NAME)]
        public static extern Int32 AddObstacleHeights(
            string name, InteropVector3 origin, InteropVector3 step, Int32 countX,
            Int32 countY, IntPtr heights, byte[] isSolid);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool MoveObstacle(Int32 number, InteropVector3[] columns);

        [DllImport(DLL_NAME)]
        public static extern void SetObstacleReflectivity(Int32 number, float reflectivity);

        [DllImport(DLL_NAME)]
        public static extern void RemoveObstacle(Int32 number);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool SetRobotBody(Int32 actorIndex,
                                               InteropVector3[] points,
                                               Int32 pointCount);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool SetEnvActorBody(Int32 envActorIndex,
                                                  InteropVector3[] points,
                                                  Int32 pointCount);

        [DllImport(DLL_NAME)]
        public static extern void SetRobotKinematicsCallback(
            Int32 actorIndex, IntPtr setUnityRobotKinematicsPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetActuatedTransformCallback(
            Int32 actorIndex, IntPtr setUnityRobotActuatedTransformPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetRobotHasCollided(Int32 actorIndex,
                                                      bool hasCollided);

        [DllImport(DLL_NAME)]
        public static extern void PublishImages(Int32 actorIndex, Int32 sensorIndex,
                                                InteropImageMessage[] imageMessage,
                                                Int64 requestCount);

        [DllImport(DLL_NAME)]
        public static extern void AddCameraRequestToCaptureQueue(Int32 actorIndex,
                                                                 Int32 sensorIndex,
                                                                 Int64 capturedTime);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool IsCameraCaptureQueueFull(Int32 actorIndex,
                                                           Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        public static extern Int64 GetSimTimeNanos();

        [DllImport(DLL_NAME)]
        public static extern IntPtr GetTileKeysToRender(out int size);

        [DllImport(DLL_NAME)]
        public static extern void EcefToNed(double x, double y, double z,
            out double north, out double east, out double down);

        [DllImport(DLL_NAME)]
        public static extern void GetHomeGeoPointInECEF(
            out double x, out double y, out double z);

        [DllImport(DLL_NAME)]
        public static extern IntPtr GetEcefToNeuRotationMatrix();

        // C++ returns one byte for a bool, the default for C# is four
        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool CameraHasSubscribers(Int32 actorIndex, Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        public static extern Int64 CameraGetImageRequestCount(Int32 actorIndex, Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool CameraIsSettingsUpdatePending(Int32 actorIndex, Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        public static extern void CameraMarkSettingsUpdateAsCompleted(Int32 actorIndex, Int32 sensorIndex);

        // Horizontal, in degrees
        [DllImport(DLL_NAME)]
        public static extern float CameraGetFieldOfView(Int32 actorIndex, Int32 sensorIndex, Int32 imageType);

        [DllImport(DLL_NAME)]
        public static extern float CameraGetChromaticAberration(
            Int32 actorIndex, Int32 sensorIndex, Int32 imageType);

        [DllImport(DLL_NAME)]
        public static extern Int32 CameraGetLens(
            Int32 actorIndex, Int32 sensorIndex, Int32 imageType, Int32 width, Int32 height,
            Int32 border, float margin, [Out] float[] matrix, [Out] float[] directions,
            [Out] InteropFlatView[] views);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool CameraGetChip(
            Int32 actorIndex, Int32 sensorIndex, out InteropChip chip);

        [DllImport(DLL_NAME)]
        public static extern InteropExposure CameraGetExposure(
            Int32 actorIndex, Int32 sensorIndex, Int64 time, [In] float[] brightness,
            Int32 count);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool CameraIsPoseUpdatePending(Int32 actorIndex, Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        public static extern IntPtr CameraGetLookAtObject(Int32 actorIndex, Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.U1)]
        public static extern bool CameraResetPose(Int32 actorIndex, Int32 sensorIndex, bool waitForPoseUpdate);

        [DllImport(DLL_NAME)]
        public static extern void CameraMarkPoseUpdateAsCompleted(Int32 actorIndex, Int32 sensorIndex);

        [DllImport(DLL_NAME)]
        public static extern InteropPose CameraGetDesiredPose(Int32 actorIndex, Int32 sensorIndex);

        #region WorldApiMethods
        [DllImport(DLL_NAME)]
        public static extern void SetSpawnObjectCallback(IntPtr spawnObjectPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetSpawnObjectAtGeoCallback(IntPtr spawnObjectPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetDestroyObjectCallback(IntPtr destroyObjectPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetEnableWeatherVisualEffectsCallback(IntPtr enableWeatherVisualEffectsPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetSetWeatherVisualEffectsParamCallback(IntPtr setWeatherVisualEffectsParamPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetResetWeatherEffectsCallback(IntPtr resetWeatherEffectsPtr);

        [DllImport(DLL_NAME)]
        public static extern void SetMoveSunCallback(IntPtr moveSunPtr);

        [DllImport(DLL_NAME)]
        [return: MarshalAs(UnmanagedType.I1)]
        public static extern bool GetSunAndMoon([Out] float[] numbers);

        [DllImport(DLL_NAME)]
        public static extern void SetSetCloudShadowStrengthCallback(IntPtr setCloudShadowStrengthPtr);

        #endregion WorldApiMethods

        #region Labels
        // Names are separated by line breaks
        [DllImport(DLL_NAME)]
        public static extern void AddLabels(string names, [Out] Int32[] ids, Int32 count);

        [DllImport(DLL_NAME)]
        public static extern void RemoveLabels(string names, Int32 count);

        [DllImport(DLL_NAME)]
        public static extern void GetLabels(string names, [Out] Int32[] ids, Int32 count);

        [DllImport(DLL_NAME)]
        public static extern Int32 GetLabelsVersion();

        [DllImport(DLL_NAME)]
        public static extern void CompareNames(string names, string wanted,
                                               [Out] Int32[] results, Int32 count);
        #endregion Labels
    }
}