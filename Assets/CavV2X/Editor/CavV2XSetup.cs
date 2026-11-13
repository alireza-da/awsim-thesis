using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace CavV2X
{
    /// <summary>Scene setup commands for the CAV V2X testbed.</summary>
    public static class CavV2XSetup
    {
        const string RootName = "CavV2X";

        [MenuItem("AWSIM/CAV V2X/Add Actor State Publisher")]
        public static void AddActorStatePublisher()
        {
            if (EditorApplication.isPlaying)
            {
                Debug.LogError("[CavV2X] Exit play mode first - components added during play are discarded.");
                return;
            }

            var existing = Object.FindFirstObjectByType<ActorStatePublisher>();
            if (existing != null)
            {
                Debug.Log($"[CavV2X] ActorStatePublisher already present on '{existing.gameObject.name}'.");
                return;
            }

            var root = GameObject.Find(RootName) ?? new GameObject(RootName);
            Undo.RegisterCreatedObjectUndo(root, "Add CavV2X root");
            Undo.AddComponent<ActorStatePublisher>(root);

            var scene = root.scene;
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log($"[CavV2X] ActorStatePublisher added to '{RootName}' in {scene.name}. Scene saved.");
        }

        [MenuItem("AWSIM/CAV V2X/Add NPC Plan Publisher")]
        public static void AddNpcPlanPublisher()
        {
            if (EditorApplication.isPlaying)
            {
                Debug.LogError("[CavV2X] Exit play mode first - components added during play are discarded.");
                return;
            }

            var existing = Object.FindFirstObjectByType<NpcPlanPublisher>();
            if (existing != null)
            {
                Debug.Log($"[CavV2X] NpcPlanPublisher already present on '{existing.gameObject.name}'.");
                return;
            }

            var root = GameObject.Find(RootName) ?? new GameObject(RootName);
            Undo.RegisterCreatedObjectUndo(root, "Add CavV2X root");
            Undo.AddComponent<NpcPlanPublisher>(root);

            var scene = root.scene;
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log($"[CavV2X] NpcPlanPublisher added to '{RootName}' in {scene.name}. Scene saved.");
        }

        [MenuItem("AWSIM/CAV V2X/Remove Actor State Publisher")]
        public static void RemoveActorStatePublisher()
        {
            if (EditorApplication.isPlaying)
            {
                Debug.LogError("[CavV2X] Exit play mode first.");
                return;
            }

            var existing = Object.FindFirstObjectByType<ActorStatePublisher>();
            if (existing == null)
            {
                Debug.Log("[CavV2X] No ActorStatePublisher in the scene.");
                return;
            }

            var scene = existing.gameObject.scene;
            Undo.DestroyObjectImmediate(existing);
            EditorSceneManager.MarkSceneDirty(scene);
            EditorSceneManager.SaveScene(scene);
            Debug.Log("[CavV2X] ActorStatePublisher removed. Scene saved.");
        }
    }
}
