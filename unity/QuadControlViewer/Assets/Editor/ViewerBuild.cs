using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace QuadControl.Viewer.Editor
{
    public static class ViewerBuild
    {
        [MenuItem("QuadControl/Initialize viewer scene")]
        public static void InitializeProject()
        {
            Directory.CreateDirectory("Assets/Scenes");
            if (!File.Exists("Assets/Scenes/Viewer.unity"))
            {
                var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
                EditorSceneManager.SaveScene(scene, "Assets/Scenes/Viewer.unity");
            }
            EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene("Assets/Scenes/Viewer.unity", true) };
            PlayerSettings.companyName = "QuadControl-Lab";
            PlayerSettings.productName = "QuadControl Viewer";
            PlayerSettings.defaultScreenWidth = 1600;
            PlayerSettings.defaultScreenHeight = 900;
            AssetDatabase.SaveAssets();
            Debug.Log("QUADCONTROL_VIEWER_SCENE_READY");
        }

        public static void BuildWindows()
        {
            InitializeProject();
            Directory.CreateDirectory("Build");
            var report = BuildPipeline.BuildPlayer(new BuildPlayerOptions {
                scenes = new[] { "Assets/Scenes/Viewer.unity" },
                locationPathName = "Build/QuadControlViewer.exe", target = BuildTarget.StandaloneWindows64
            });
            if (report.summary.result != UnityEditor.Build.Reporting.BuildResult.Succeeded)
                throw new System.Exception("Viewer build failed: " + report.summary.result);
        }
    }
}
