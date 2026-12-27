// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using Newtonsoft.Json;
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using UnityProjectAirSim.Config;
using UnityProjectAirSim.Rendering.Scene;
using UnityProjectAirSim.Robot;
using UnityProjectAirSim.Sensors;
using UnityProjectAirSim.World;
using UnityEngine;
using UnityGLTF;
using UnityGLTF.Loader;

namespace UnityProjectAirSim
{
    public class UnityScene : MonoBehaviour
    {
        private static List<GameObject> Robots = new List<GameObject>();
        private static readonly List<GameObject> EnvActors = new List<GameObject>();
        GISRenderer GISRendererComponent;
        private Camera _mainCamera;

        void Awake()
        {
            ChooseQuality();
            SkyLight.Apply();
            _mainCamera = Camera.main;
        }

        // Without a window, Unity itself does not follow the switch -screen-quality
        private static void ChooseQuality()
        {
            if (Application.isEditor) return;

            var arguments = Environment.GetCommandLineArgs();
            var place = Array.IndexOf(arguments, "-screen-quality") + 1;
            var wanted = place > 0 && place < arguments.Length ? arguments[place] : null;
            var level = Array.FindIndex(QualitySettings.names, name =>
                name.Equals(wanted, StringComparison.OrdinalIgnoreCase));
            if (level < 0 && wanted != null)
            {
                Debug.LogWarning($"There is no quality '{wanted}', only " +
                                 string.Join(", ", QualitySettings.names));
            }

            // SetQualityLevel() would also count for later starts without the switch
            QualitySettings.renderPipeline =
                QualitySettings.GetRenderPipelineAssetAt(Math.Max(level, 0));
        }

        // Start is called before the first frame update
        void Start() { }

        // Update is called once per frame
        void Update()
        {
            Obstacles.Update();
            TimeOfDay.Update();
        }

        // LateUpdate is called once per frame after everything else has moved
        void LateUpdate() { CaptureSchedule.CaptureDue(); }

        public void LoadUnityScene()
        {
            string sceneConfigJSON =
                Marshal.PtrToStringAnsi(PInvokeWrapper.GetSceneConfigJSON());
            var sceneConfig =
                JsonConvert.DeserializeObject<SceneConfig>(sceneConfigJSON);

            GeneratedWorld.Load();

            if (sceneConfig.Actors != null)
            {
                foreach (var actorConfig in sceneConfig.Actors)
                {
                    if (actorConfig.Type != "robot")
                    {
                        continue;
                    }

                    var robotObject = new GameObject(actorConfig.Name, typeof(UnityRobot));
                    var robotComponent = robotObject.GetComponent<UnityRobot>();
                    Robots.Add(robotObject);
                    try
                    {
                        robotComponent.Initialize(actorConfig.RobotConfig, actorConfig.Name,
                                                  actorConfig.Origin);
                        WorldSimApi.AttachWeatherFXToRobot(robotObject);
                    }
                    catch (Exception e)  // the world and the other robots still count
                    {
                        Debug.LogException(e);
                    }
                }
            }

            foreach (var config in sceneConfig.EnvActors ?? new EnvActorConfig[0])
            {
                if (config.Type != "env_actor")
                {
                    Debug.LogWarning($"Unity cannot show {config.Name}, which is an {config.Type}");
                    continue;
                }
                try
                {
                    EnvActors.Add(UnityEnvActor.Create(config));
                }
                catch (Exception e)  // everything else still counts
                {
                    Debug.LogException(e);
                }
            }

            Obstacles.SendAll();
            TurnOffUnseenCameras();

            CaptureSchedule.Start();

            // Initialize segmentation object IDs
            InitSegmentationIDs(sceneConfig);

            if (!string.IsNullOrWhiteSpace(sceneConfig.TilesDir))
            {
                GISRendererComponent = gameObject.AddComponent<GISRenderer>();
                GISRendererComponent.Initialize(sceneConfig.TilesDir, Robots);
            }
        }

        public void UnloadUnityScene()
        {
            CaptureSchedule.Stop();
            Obstacles.Stop();
            TimeOfDay.Stop();
            GeneratedWorld.Unload();

            foreach (var robot in Robots)
            {
                Destroy(robot);
            }
            Robots.Clear();
            EnvActors.ForEach(Destroy);
            EnvActors.Clear();
            _mainCamera.enabled = true;

            if (GISRendererComponent != null)
            {
                Destroy(GISRendererComponent);
            }
        }

        void OnDestroy() { }

        // The window shows only the camera that is drawn last. Without a window nobody would
        // see any of them. The images for the clients come from other cameras.
        private void TurnOffUnseenCameras()
        {
            var cameras = Robots.SelectMany(robot => robot.GetComponentsInChildren<Camera>())
                .Where(camera => camera.enabled)
                .Append(_mainCamera)
                .OrderBy(camera => camera.depth)
                .ToArray();
            foreach (var camera in cameras)
            {
                camera.enabled = camera == cameras.Last() && !Application.isBatchMode;
            }
        }

        private void InitSegmentationIDs(SceneConfig sceneConfig)
        {
            // Initialize segmentation IDs as hash of their names
            // TODO Support use-owner-name to find root object name
            // TODO Support ignore-existing to only set new IDs for un-set ones
            Labels.Start(sceneConfig.Segmentation != null && sceneConfig.Segmentation.InitializeIds);
        }
    }
}