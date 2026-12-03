
using UnityEngine;
using UnityEngine.UI;

[DefaultExecutionOrder(250)]
public class CTSlicePanelRenderer : MonoBehaviour
{
    [Header("CT Volume")]
    public Transform volumeContainer;

    [Header("MingRay Slicing Planes")]
    public Transform slicingFrontal;
    public Transform slicingTransverse;
    public Transform slicingSagittal;

    [Header("Panel Images")]
    public RawImage frontalImage;
    public RawImage transverseImage;
    public RawImage sagittalImage;

    [Header("Material")]
    public Material panelMaterialTemplate;

    private Material frontalMaterial;
    private Material transverseMaterial;
    private Material sagittalMaterial;

    private bool warnedAboutTextures;

    private void Start()
    {
        if (panelMaterialTemplate == null)
        {
            Debug.LogError(
                "[CT Panel] Panel material not assigned."
            );
            enabled = false;
            return;
        }

        if (volumeContainer == null ||
            slicingFrontal == null ||
            slicingTransverse == null ||
            slicingSagittal == null ||
            frontalImage == null ||
            transverseImage == null ||
            sagittalImage == null)
        {
            Debug.LogError(
                "[CT Panel] Missing Inspector references."
            );
            enabled = false;
            return;
        }

        // Separate material instance for every image.
        frontalMaterial =
            new Material(panelMaterialTemplate);

        transverseMaterial =
            new Material(panelMaterialTemplate);

        sagittalMaterial =
            new Material(panelMaterialTemplate);

        frontalImage.texture = Texture2D.whiteTexture;
        transverseImage.texture = Texture2D.whiteTexture;
        sagittalImage.texture = Texture2D.whiteTexture;

        frontalImage.material = frontalMaterial;
        transverseImage.material = transverseMaterial;
        sagittalImage.material = sagittalMaterial;

        Debug.Log("[CT Panel] Renderer initialized.");
    }

    private void LateUpdate()
    {
        UpdateView(slicingFrontal, frontalMaterial);
        UpdateView(slicingTransverse, transverseMaterial);
        UpdateView(slicingSagittal, sagittalMaterial);
    }

    private void UpdateView(
        Transform plane,
        Material panelMaterial)
    {
        if (plane == null ||
            panelMaterial == null ||
            volumeContainer == null)
            return;

        MeshRenderer sourceRenderer =
            plane.GetComponent<MeshRenderer>();

        if (sourceRenderer == null ||
            sourceRenderer.sharedMaterial == null)
            return;

        Material sourceMaterial =
            sourceRenderer.sharedMaterial;

        Texture dataTexture =
            sourceMaterial.GetTexture("_DataTex");

        Texture transferTexture =
            sourceMaterial.GetTexture("_TFTex");

        if (dataTexture == null ||
            transferTexture == null)
        {
            if (!warnedAboutTextures)
            {
                Debug.LogWarning(
                    "[CT Panel] MingRay textures " +
                    "not available on source material."
                );

                warnedAboutTextures = true;
            }

            return;
        }

        // Share the CT data, but NOT the material
        // transformations between the three views.
        panelMaterial.SetTexture(
            "_DataTex",
            dataTexture
        );

        panelMaterial.SetTexture(
            "_TFTex",
            transferTexture
        );

        // Equivalent to MingRay's:
        // parentInverseMat * planeMat
        Matrix4x4 planeToVolume =
            volumeContainer.worldToLocalMatrix *
            plane.localToWorldMatrix;

        panelMaterial.SetMatrix(
            "_PlaneToVolume",
            planeToVolume
        );
    }

    private void OnDestroy()
    {
        if (frontalMaterial != null)
            Destroy(frontalMaterial);

        if (transverseMaterial != null)
            Destroy(transverseMaterial);

        if (sagittalMaterial != null)
            Destroy(sagittalMaterial);
    }
}
