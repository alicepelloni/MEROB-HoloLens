using UnityEngine;

public class CTVisibilityController : MonoBehaviour
{
    [Header("CT Volume Renderer")]
    public MeshRenderer volumeRenderer;

    private void Start()
    {
        if (volumeRenderer != null)
            volumeRenderer.enabled = false;
    }

    public void ToggleCT()
    {
        if (volumeRenderer == null)
        {
            Debug.LogWarning("CT Volume Renderer not assigned.");
            return;
        }

        volumeRenderer.enabled = !volumeRenderer.enabled;

        Debug.Log("CT volume visible: " + volumeRenderer.enabled);
    }
}