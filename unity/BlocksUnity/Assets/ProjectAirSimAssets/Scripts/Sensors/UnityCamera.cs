// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using Unity.Collections;
using UnityProjectAirSim;
using UnityProjectAirSim.Config;
using UnityProjectAirSim.Robot;
using UnityEngine;
using UnityEngine.Experimental.Rendering;
using UnityEngine.Rendering;
using System.Runtime.InteropServices;

namespace UnityProjectAirSim.Sensors
{
    [RequireComponent(typeof(Camera))]
    public class UnityCamera : UnitySensor, ITimedSensor
    {
        private int _simRobotIndex = -1;
        private int _simSensorIndex = -1;
        private Camera _attachedCamera;  // draws in the window

        private CameraCaptureConfig[] _captureSettings = { };
        private HiddenObjects _hidden;
        private bool _hasLensCalibration;
        private Int64 _captureInterval;  // ns
        private Int64 _nextCaptureTime = 0;
        private Int64 _imageRequests = 0;  // of clients until now
        private Int64 _answeredRequests = 0;

        private SensorPictures[] _pictures = { };
        private readonly List<Thread> _imagePackingThreads = new List<Thread>();
        private ImagePackingTaskAsync _imagePackingTask;

        private static bool IsDepthImage(CameraCaptureConfig cs) =>
                cs.ImageType == ImageType.DepthPerspective ||
                cs.ImageType == ImageType.DepthPlanar;

        // Start is called before the first frame update
        void Start() { }

        // Update is called once per frame
        void Update()
        {
            Volatile.Write(ref _imageRequests, PInvokeWrapper.CameraGetImageRequestCount(
                _simRobotIndex, _simSensorIndex));
            ApplyChanges();
        }

        // Applies what clients changed since the last time
        private void ApplyChanges()
        {
            IntPtr strPtr = PInvokeWrapper.CameraGetLookAtObject(_simRobotIndex, _simSensorIndex);
            string lookAtObjectName = Marshal.PtrToStringAuto(strPtr);
            if (lookAtObjectName.Length > 0)
            {
                GameObject lookAtObject = GameObject.Find(lookAtObjectName);
                if (lookAtObject)
                {
                    this.transform.LookAt(lookAtObject.transform.position);
                }
                else
                {
                    Debug.LogWarning($"[UnityCamera] Cannot look at '{lookAtObjectName}' because it is not in the scene!");
                    PInvokeWrapper.CameraResetPose(_simRobotIndex, _simSensorIndex, false);
                }
                PInvokeWrapper.CameraMarkPoseUpdateAsCompleted(_simRobotIndex, _simSensorIndex);
            }
            else if (PInvokeWrapper.CameraIsPoseUpdatePending(_simRobotIndex, _simSensorIndex))
            {
                InteropPose newPose = PInvokeWrapper.CameraGetDesiredPose(_simRobotIndex, _simSensorIndex);
                UnityUtils.InitializePose(gameObject, newPose);
                PInvokeWrapper.CameraMarkPoseUpdateAsCompleted(_simRobotIndex, _simSensorIndex);
            }

            if (PInvokeWrapper.CameraIsSettingsUpdatePending(_simRobotIndex, _simSensorIndex))
            {
                PInvokeWrapper.CameraMarkSettingsUpdateAsCompleted(_simRobotIndex, _simSensorIndex);
                foreach (var captureSettings in _captureSettings)
                {
                    captureSettings.FovDegrees = PInvokeWrapper.CameraGetFieldOfView(
                        _simRobotIndex, _simSensorIndex, (int)captureSettings.ImageType);
                    captureSettings.ChromaticAberration =
                        PInvokeWrapper.CameraGetChromaticAberration(
                            _simRobotIndex, _simSensorIndex, (int)captureSettings.ImageType);
                }
                OpenPictures();
                // TODO Apply the other settings: aperture, focal region, ...
            }
        }

        // The simulator sets the horizontal angle, Unity wants the vertical one
        private static float VerticalFov(CameraCaptureConfig captureSettings) =>
            Camera.HorizontalToVerticalFieldOfView(
                captureSettings.FovDegrees,
                (float)captureSettings.Width / captureSettings.Height);

        public void Initialize(int robotIndex, CameraConfig camSettings)
        {
            _simRobotIndex = robotIndex;
            _simSensorIndex =
                PInvokeWrapper.GetSensorIndex(robotIndex, camSettings.Id);
            _attachedCamera = GetComponent<Camera>();
            _captureInterval = (Int64)Math.Round(camSettings.CaptureInterval * 1E6) * 1000;

            if (!camSettings.IsEnabled)
            {
                _attachedCamera.enabled = false;
                return;
            }

            _captureSettings = camSettings.CaptureSettings;
            _hidden = new HiddenObjects(camSettings.HiddenObjects);
            _hasLensCalibration = camSettings.LensCalibration?.HasValues ?? false;
            _attachedCamera.nearClipPlane = SensorPictures.NearClipPlane;
            _attachedCamera.farClipPlane = SensorPictures.FarClipPlane;

            // Render after the main Unity camera, which has -1 (higher depth renders later)
            _attachedCamera.depth = 0;
            if (_captureSettings.Any(captureSettings => captureSettings.StreamingEnabled))
            {
                _attachedCamera.tag = "MainCamera";
                // Render streaming cams after non-streaming cams to show as main
                // viewport
                _attachedCamera.depth = 1;
            }

            OpenPictures();
        }

        // Images of the same size and angle share a hidden camera, which draws them together
        private void OpenPictures()
        {
            foreach (var pictures in _pictures) Destroy(pictures.gameObject);

            // As in the simulator, the last settings of a type count
            var toDraw = _captureSettings
                .GroupBy(captureSettings => captureSettings.ImageType)
                .Select(sameType => sameType.Last())
                .Where(captureSettings => captureSettings.CaptureEnabled && CanDraw(captureSettings))
                .ToArray();
            _pictures = toDraw
                .GroupBy(captureSettings =>
                    (captureSettings.Width, captureSettings.Height,
                     _hasLensCalibration ? 0 : captureSettings.FovDegrees))
                .Select(sameView => OpenPictures(sameView.ToArray()))
                .ToArray();

            // TODO: handle other settings: gamma, etc
            if (toDraw.Length > 0)
            {
                _attachedCamera.fieldOfView = _pictures
                    .First(pictures => pictures.Settings.Contains(toDraw.Last())).VerticalFov;
            }
        }

        private SensorPictures OpenPictures(CameraCaptureConfig[] captureSettings)
        {
            var camObj = new GameObject("Pictures", typeof(Camera), typeof(SensorPictures));
            camObj.hideFlags = HideFlags.HideAndDontSave;
            camObj.transform.SetParent(transform, false);

            // Only images in colour can have fringes and dark corners, or movement in them
            var scene = captureSettings.FirstOrDefault(cs => cs.ImageType == ImageType.Scene);
            var chip = scene == null ? null : new Chip(_simRobotIndex, _simSensorIndex);
            bool isPerfect = !_hasLensCalibration &&
                             !(scene?.ChromaticAberration > 0 || scene?.Vignetting > 0) &&
                             !(chip?.HasShutter ?? false);
            Lens MakeLens(MaterialPropertyBlock values) => isPerfect
                ? null
                : new Lens(_simRobotIndex, _simSensorIndex, scene ?? captureSettings[0],
                           chip?.Margin ?? 0, values);

            var pictures = camObj.GetComponent<SensorPictures>();
            pictures.Open(
                captureSettings, VerticalFov(captureSettings[0]), _hidden, MakeLens, chip);
            return pictures;
        }

        // An image that cannot be right is not sent at all
        private bool CanDraw(CameraCaptureConfig captureSettings)
        {
            var (type, width, height) =
                (captureSettings.ImageType, captureSettings.Width, captureSettings.Height);
            string problem = null;
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null)
            {
                problem = "the app runs without graphics";
            }
            else if (!Enum.IsDefined(typeof(ImageType), type) || type == ImageType.Count)
            {
                problem = "there is no such image type";
            }
            else if (width < 1 || height < 1 || Math.Max(width, height) > SystemInfo.maxTextureSize)
            {
                problem = $"{width} x {height} pixels are not possible";
            }
            else if (!_hasLensCalibration &&
                     !(captureSettings.FovDegrees > 0 && captureSettings.FovDegrees < 180 &&
                       VerticalFov(captureSettings) <= 179))  // Unity's limit
            {
                problem = $"{captureSettings.FovDegrees} degrees are not possible";
            }
            else if (!SystemInfo.IsFormatSupported(
                SensorPictures.FormatOf(type),
                GraphicsFormatUsage.Render | GraphicsFormatUsage.ReadPixels))
            {
                problem = $"this graphics card cannot draw {SensorPictures.FormatOf(type)}";
            }

            if (problem == null) return true;
            Debug.LogError($"[UnityCamera] No images of type {(int)type} from {name}: {problem}.");
            return false;
        }

        public bool IsDue(Int64 simTime, out Int64 requests)
        {
            requests = Volatile.Read(ref _imageRequests);
            var isDue = requests > _answeredRequests;
            if (simTime >= _nextCaptureTime)
            {
                // Images are due at multiples of the interval
                if (_captureInterval > 0)
                {
                    _nextCaptureTime = (simTime / _captureInterval + 1) * _captureInterval;
                }
                isDue |= PInvokeWrapper.CameraHasSubscribers(_simRobotIndex, _simSensorIndex);
            }
            if (isDue) _answeredRequests = requests;
            return isDue;
        }

        public void Capture(Int64 simTime, Int64 requests, Action published)
        {
            // The robot was just moved, so point the camera again
            var gimbal = transform.parent.GetComponent<UnityCameraGimbal>();
            gimbal.Level();
            ApplyChanges();
            var movement = _pictures.Any(pictures => pictures.HasShutter)
                ? GetComponentInParent<UnityRobot>().GetMovementOf(transform, gimbal.Level)
                : default;
            _imagePackingThreads.RemoveAll(thread => !thread.IsAlive);

            PInvokeWrapper.AddCameraRequestToCaptureQueue(
                _simRobotIndex, _simSensorIndex, simTime);

            var imagePackingTask = new ImagePackingTaskAsync
            {
                // Settings general to the whole pack
                Timestamp = simTime,
                Requests = requests,
                CamPos = _attachedCamera.transform.position,
                CamRot = _attachedCamera.transform.rotation,
                SimRobotIndex = _simRobotIndex,
                SimSensorIndex = _simSensorIndex,
                Published = published,
            };

            _imagePackingTask = imagePackingTask;  // starts in OnFetched, also after an error
            try
            {
                foreach (var pictures in _pictures)
                {
                    pictures.Draw(simTime, movement);
                    foreach (var captureSettings in pictures.Settings)
                    {
                        var capture = new CaptureResults(captureSettings);
                        imagePackingTask.CaptureResults.Add(capture);
                        capture.Request = AsyncGPUReadback.RequestIntoNativeArray(
                            ref capture.Pixels, pictures.Picture(captureSettings.ImageType).rt);
                    }
                }
            }
            catch (Exception e)
            {
                Debug.LogException(e);
            }
        }

        public void OnFetched()
        {
            var imagePackingTask = _imagePackingTask;
            if (imagePackingTask == null) return;
            _imagePackingTask = null;

            foreach (var capture in imagePackingTask.CaptureResults)
            {
                capture.HasError = capture.Request?.hasError ?? true;
            }
            var imagePackingThread = new Thread(imagePackingTask.PackImages);
            _imagePackingThreads.Add(imagePackingThread);
            imagePackingThread.Start();
        }

        public void Finish()
        {
            foreach (var thread in _imagePackingThreads) thread.Join(1000);
            _imagePackingThreads.Clear();
        }

        private class CaptureResults
        {
            public readonly CameraCaptureConfig Settings;
            public NativeArray<byte> Pixels;  // 4 bytes each, the lowest row comes first
            public AsyncGPUReadbackRequest? Request;
            public bool HasError;

            public CaptureResults(CameraCaptureConfig settings)
            {
                Settings = settings;
                Pixels = new NativeArray<byte>(
                    settings.Width * settings.Height * 4, Allocator.Persistent,
                    NativeArrayOptions.UninitializedMemory);
            }
        }

        /// <summary>
        /// Class to encapsulate data needed to spawn off background thread
        /// that packs images and publish them back to the client.
        /// </summary>
        private class ImagePackingTaskAsync
        {
            public readonly List<CaptureResults> CaptureResults = new List<CaptureResults>();
            public Int64 Timestamp;
            public Int64 Requests;
            public Vector3 CamPos;
            public Quaternion CamRot;
            public int SimRobotIndex;
            public int SimSensorIndex;
            public Action Published;

            // Rounds the bits of a 32-bit float to those of the nearest 16-bit one. 0 becomes
            // infinite: that is the sky. What is negative is no distance at all, and nothing
            // is closer than 0.06 mm. Unity's own function for all numbers takes five times
            // as long.
            private static uint ToHalf(uint bits)
            {
                const uint infinite = 0x7C00, notANumber = 0x7E00, closest = 0x38800000;
                if (bits == 0) return infinite;
                if (bits >= 0x80000000) return notANumber;
                bits = Math.Max(bits, closest);
                return Math.Min((bits - 0x38000000 + 0xFFF + (bits >> 13 & 1)) >> 13, infinite);
            }

            private InteropImageMessage PackSingleCapture(CaptureResults capture)
            {
                int width = capture.Settings.Width, height = capture.Settings.Height;
                byte[] outImageData;
                string encoding;

                if (IsDepthImage(capture.Settings))
                {
                    var depth = capture.Pixels.Reinterpret<uint>(sizeof(byte));
                    outImageData = new byte[depth.Length * 2];
                    int dataIndex = 0;
                    for (int y = height - 1; y >= 0; --y)
                    {
                        for (int x = 0; x < width; ++x)
                        {
                            var half = ToHalf(depth[y * width + x]);
                            outImageData[dataIndex++] = (byte)half;
                            outImageData[dataIndex++] = (byte)(half >> 8);
                        }
                    }
                    encoding = "16FC1"; // 16-bit float, 1 channel for depth in m
                }
                else if (capture.Settings.Compress)
                {
                    // SRGB: the bytes are the final values already, for every type
                    outImageData = ImageConversion.EncodeArrayToPNG(
                        capture.Pixels.ToArray(), GraphicsFormat.R8G8B8A8_SRGB,
                        (uint)width, (uint)height);
                    encoding = "PNG";
                }
                else
                {
                    var colors = capture.Pixels.Reinterpret<Color32>(sizeof(byte));
                    outImageData = new byte[colors.Length * 3];
                    int dataIndex = 0;
                    for (int y = height - 1; y >= 0; --y)
                    {
                        for (int x = 0; x < width; ++x)
                        {
                            var c = colors[y * width + x];
                            outImageData[dataIndex++] = c.b;
                            outImageData[dataIndex++] = c.g;
                            outImageData[dataIndex++] = c.r;
                        }
                    }
                    encoding = "BGR";
                }

                return new InteropImageMessage(
                    Timestamp, (uint)capture.Settings.Height,
                    (uint)capture.Settings.Width, encoding, big_endian
                    : false, step: 1, outImageData,
                      UnityTransform.UnityEUNToNED(CamPos),
                      UnityTransform.UnityEUNToNED(CamRot));
            }

            public void PackImages()
            {
                var imageMessages = new InteropImageMessage[(int)ImageType.Count];
                Parallel.ForEach(CaptureResults, capture =>
                {
                    try
                    {
                        if (capture.HasError) throw new Exception("The graphics card did not send it.");
                        imageMessages[(int)capture.Settings.ImageType] = PackSingleCapture(capture);
                    }
                    catch (Exception e)
                    {
                        Debug.LogError($"[UnityCamera] Lost an image of type {(int)capture.Settings.ImageType}: {e}");
                    }
                    finally
                    {
                        capture.Pixels.Dispose();
                    }
                });

                // Also without images, or the simulator would wait for them
                PInvokeWrapper.PublishImages(SimRobotIndex, SimSensorIndex,
                                             imageMessages, Requests);
                Published();
            }
        }
    }
}