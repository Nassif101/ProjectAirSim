// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;

namespace UnityProjectAirSim.Editor
{
    /// <summary>
    /// Builds the Blocks scene into the project's Build folder, from the menu or with
    /// Unity -batchmode -quit -projectPath unity/BlocksUnity
    ///       -executeMethod UnityProjectAirSim.Editor.BuildBlocks.Build
    /// </summary>
    public static class BuildBlocks
    {
        [MenuItem("Project AirSim/Build Blocks")]
        public static void Build()
        {
            var target = EditorUserBuildSettings.activeBuildTarget;
            var extension = target switch
            {
                BuildTarget.StandaloneOSX => ".app",
                BuildTarget.StandaloneWindows64 => ".exe",
                _ => ".x86_64"
            };
            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions
            {
                scenes = new[] { "Assets/Scenes/BlocksMap.unity" },
                locationPathName = "Build/Blocks" + extension,
                target = target
            });
            if (report.summary.result != BuildResult.Succeeded)
            {
                throw new BuildFailedException("Building Blocks failed.");
            }
        }
    }
}
