
using UnityEngine;

public class MeshAlignmentCheck : MonoBehaviour
{
    [Header("References")]
    public MeshRenderer segmentationRenderer;
    public MeshRenderer volumeRenderer;

    [ContextMenu("Align Mesh to CT")]
    public void AlignMeshToCT()
    {
        if (segmentationRenderer == null || volumeRenderer == null)
        {
            Debug.LogError("Missing renderer references.");
            return;
        }

        // Bounding boxes in world coordinates
        Bounds mesh = segmentationRenderer.bounds;
        Bounds volume = volumeRenderer.bounds;

        // Translation required to align the centers
        Vector3 deltaWorld = volume.center - mesh.center;

        Debug.Log("Mesh center: " + mesh.center.ToString("F6"));
        Debug.Log("CT center: " + volume.center.ToString("F6"));

        Debug.Log("Mesh size: " + mesh.size.ToString("F6"));
        Debug.Log("CT size: " + volume.size.ToString("F6"));

        Debug.Log("Applied translation: " +
                  deltaWorld.ToString("F6"));

#if UNITY_EDITOR
        UnityEditor.Undo.RecordObject(transform, "Align Mesh to CT");
#endif

        // Apply the translation
        transform.position += deltaWorld;

#if UNITY_EDITOR
        UnityEditor.PrefabUtility.RecordPrefabInstancePropertyModifications(
            transform);
#endif

        Debug.Log("New local position: " +
                  transform.localPosition.ToString("F6"));

        Debug.Log("Alignment completed.");
    }
}