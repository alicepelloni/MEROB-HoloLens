using UnityEngine;

public class ProbeTipCADAlignment : MonoBehaviour
{
    [Header("References")]
    public MeshFilter probeHead;
    public Transform probeTip;

    [ContextMenu("Calculate Probe Tip")]
    public void CalculateProbeTip()
    {
#if UNITY_EDITOR
        if (probeHead == null || probeTip == null ||
            probeHead.sharedMesh == null)
        {
            Debug.LogError("Missing references.");
            return;
        }

        // Calculate mesh bounds in CADAlignment coordinates
        Vector3[] vertices = probeHead.sharedMesh.vertices;

        if (vertices.Length == 0)
            return;

        Vector3 first = transform.InverseTransformPoint(
            probeHead.transform.TransformPoint(vertices[0]));

        Bounds bounds = new Bounds(first, Vector3.zero);

        foreach (Vector3 vertex in vertices)
        {
            Vector3 localPoint = transform.InverseTransformPoint(
                probeHead.transform.TransformPoint(vertex));

            bounds.Encapsulate(localPoint);
        }

        // Ray along the longitudinal axis of the probe
        Vector3 start = new Vector3(
            bounds.center.x,
            bounds.max.y + 0.02f,
            bounds.center.z
        );

        Vector3 end = new Vector3(
            bounds.center.x,
            bounds.min.y - 0.02f,
            bounds.center.z
        );

        Vector3 worldStart = transform.TransformPoint(start);
        Vector3 worldEnd = transform.TransformPoint(end);
        Vector3 direction = worldEnd - worldStart;

        // Temporary collider on the probe head
        MeshCollider headCollider =
            probeHead.gameObject.AddComponent<MeshCollider>();

        try
        {
            headCollider.sharedMesh = probeHead.sharedMesh;
            headCollider.convex = false;

            Physics.SyncTransforms();

            Ray ray = new Ray(worldStart, direction.normalized);

            if (headCollider.Raycast(
                ray, out RaycastHit hit, direction.magnitude))
            {
                UnityEditor.Undo.RecordObject(
                    probeTip, "Calculate Probe Tip");

                probeTip.position = hit.point;

                UnityEditor.PrefabUtility
                    .RecordPrefabInstancePropertyModifications(
                        probeTip);

                Debug.Log("ProbeTip local position: " +
                    probeTip.localPosition.ToString("F6"));
            }
            else
            {
                Debug.LogWarning("Probe surface not detected.");
            }
        }
        finally
        {
            DestroyImmediate(headCollider);
        }
#endif
    }
}