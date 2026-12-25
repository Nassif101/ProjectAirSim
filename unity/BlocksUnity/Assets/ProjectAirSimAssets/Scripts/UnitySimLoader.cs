// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using System;
using System.Net;
using System.Net.Sockets;
using System.Runtime.InteropServices;
using System.Threading;

using UnityProjectAirSim.Sensors;
using UnityProjectAirSim.World;

using UnityEngine;

namespace UnityProjectAirSim
{
    public class UnitySimLoader : MonoBehaviour
    {
        UnityScene UnitySceneComponent;

        delegate void LoadExternalSceneDelegate();
        LoadExternalSceneDelegate LoadExternalSceneDelegateInstance;

        delegate void StartExternalSceneDelegate();
        StartExternalSceneDelegate StartExternalSceneDelegateInstance;

        delegate void StopExternalSceneDelegate();
        StopExternalSceneDelegate StopExternalSceneDelegateInstance;

        delegate void UnloadExternalSceneDelegate();
        UnloadExternalSceneDelegate UnloadExternalSceneDelegateInstance;

        void Awake()
        {
            int topicsPort, servicesPort;
            try
            {
                topicsPort = ReadPort("topicsport", 8989);
                servicesPort = ReadPort("servicesport", 8990);
                CheckPortsAreFree(topicsPort, servicesPort);
            }
            catch (ArgumentException e)
            {
                Debug.LogError(e.Message);
                Application.Quit(1);
                return;
            }

            // Load simulator and coresim scene
            PInvokeWrapper.LoadServer(topicsPort, servicesPort);

            // TODO: I dont think we need these game objects, we can just create a
            // UnityScene class right?
            var sceneObject = new GameObject(
                "ProjectAirSimScene",
                typeof(UnityScene));  // TODO: replace name with name in config?
                                      // sceneObject.AddComponent<GISRenderer>(); // TODO
            UnitySceneComponent = sceneObject.GetComponent<UnityScene>();

            // Load initial scene
            UnitySceneComponent.LoadUnityScene();

            // Hook up callbacks for scene reloading
            LoadExternalSceneDelegateInstance = this.LoadUnityScene;
            PInvokeWrapper.SetCallbackLoadExternalScene(
                Marshal.GetFunctionPointerForDelegate(
                    LoadExternalSceneDelegateInstance));

            StartExternalSceneDelegateInstance = this.StartUnityScene;
            PInvokeWrapper.SetCallbackStartExternalScene(
                Marshal.GetFunctionPointerForDelegate(
                    StartExternalSceneDelegateInstance));

            StopExternalSceneDelegateInstance = this.StopUnityScene;
            PInvokeWrapper.SetCallbackStopExternalScene(
                Marshal.GetFunctionPointerForDelegate(
                    StopExternalSceneDelegateInstance));

            UnloadExternalSceneDelegateInstance = this.UnloadUnityScene;
            PInvokeWrapper.SetCallbackUnloadExternalScene(
                Marshal.GetFunctionPointerForDelegate(
                    UnloadExternalSceneDelegateInstance));

            // Start simulator and scene
            PInvokeWrapper.StartServer();

            StartUnityScene();
        }

        void Update() { }

        // From the command line, as in the Unreal version: -topicsport=8989
        private static int ReadPort(string name, int usualPort)
        {
            var start = $"-{name}";
            var args = Environment.GetCommandLineArgs();
            for (int i = 1; i < args.Length; ++i)
            {
                if (!args[i].StartsWith(start, StringComparison.OrdinalIgnoreCase)) continue;
                var value = args[i].Substring(start.Length).TrimStart('=');
                if (value.Length == 0 && i + 1 < args.Length) value = args[i + 1];
                if (int.TryParse(value, out var port) && port > 0 && port < 65536) return port;
                throw new ArgumentException($"\"{value}\" is not a port for {start}.");
            }
            return usualPort;
        }

        // The simulator would stop the whole app without saying why
        private static void CheckPortsAreFree(int topicsPort, int servicesPort)
        {
            if (topicsPort == servicesPort)
            {
                throw new ArgumentException("-topicsport and -servicesport must be different.");
            }
            foreach (var port in new[] { topicsPort, servicesPort })
            {
                var listener = new TcpListener(IPAddress.Any, port);
                try
                {
                    listener.Start();
                }
                catch (SocketException)
                {
                    throw new ArgumentException(
                        $"Port {port} is already in use, maybe by another simulator. Choose " +
                        "others with -topicsport=<number> and -servicesport=<number>.");
                }
                listener.Stop();
            }
        }

        public void LoadUnityScene()
        {
            GameThreadDispatcher.RunCommandOnGameThread(
                () =>
                {
                    // TODO Respawn UnitySceneComponent?

                    // First initialize WorldSimApi to enable attaching
                    // WeatherFX components to robots when loading the scene.
                    WorldSimApi.Initialize();
                    UnitySceneComponent.LoadUnityScene();
                    // Hook up world APIs after UnityScene is done loading.
                    WorldSimApi.RegisterServiceMethods();
                },
                waitForCompletion: true);
        }

        public void StartUnityScene()
        {
            // TODO: handle pause before starting?
        }

        public void StopUnityScene()
        {
            // TODO
        }

        public void UnloadUnityScene()
        {
            GameThreadDispatcher.RunCommandOnGameThread(
                () =>
                {
                    WorldSimApi.Unload();
                    UnitySceneComponent.UnloadUnityScene();

                    // TODO Destroy UnitySceneComponent?
                },
                waitForCompletion: true);
        }

        void OnDestroy()
        {
            // The simulation must not wait for images any more to be able to stop
            CaptureSchedule.Stop();
            PInvokeWrapper.StopServer();
        }
    }
}