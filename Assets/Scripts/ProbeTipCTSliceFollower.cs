
using UnityEngine;

public class ProbeTipCTSliceFollower : MonoBehaviour
{
    [Header("Tracking Point")]
    public Transform probeTip;

    [Header("CT Slicing Planes")]
    public Transform slicingFrontal;
    public Transform slicingTransverse;
    public Transform slicingSagittal;

    [Header("Settings")]
    public bool followTip = true;

    private void LateUpdate()
    {
        if (!followTip || probeTip == null)
            return;

        UpdateSlice(slicingFrontal);
        UpdateSlice(slicingTransverse);
        UpdateSlice(slicingSagittal);
    }

    private void UpdateSlice(Transform slice)
    {
        if (slice == null)
            return;

        // Unity's Plane mesh lies in its local XZ plane.
        // Calculate its normal in world coordinates.
        Vector3 right =
            slice.TransformVector(Vector3.right);

        Vector3 forward =
            slice.TransformVector(Vector3.forward);

        Vector3 normal =
            Vector3.Cross(right, forward).normalized;

        if (normal.sqrMagnitude < 0.0001f)
            return;

        // Signed distance between the probe tip
        // and the current slicing plane.
        float distance = Vector3.Dot(
            probeTip.position - slice.position,
            normal
        );

        // Move only along the plane normal.
        // Keep its orientation and scale unchanged.
        slice.position += normal * distance;
    }
}

