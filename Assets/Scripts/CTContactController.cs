using UnityEngine;

public class CTContactController : MonoBehaviour
{
    [Header("References")]
    public Transform probeTip;
    public LayerMask patientSurfaceLayer;

    [Header("CT Visualization")]
    public GameObject ctSlicePanel;

    public MeshRenderer slicingFrontal;
    public MeshRenderer slicingTransverse;
    public MeshRenderer slicingSagittal;

    [Header("Contact Settings")]
    public float contactRadius = 0.003f;

    [Header("Contact Status")]
    public bool isInContact = false;

    private void Start()
    {
        isInContact = false;
        SetSliceVisibility(false);
    }

    private void LateUpdate()
    {
        bool contactDetected = false;

        if (probeTip != null)
        {
            Physics.SyncTransforms();

            contactDetected = Physics.CheckSphere(
                probeTip.position,
                contactRadius,
                patientSurfaceLayer,
                QueryTriggerInteraction.Ignore
            );
        }

        if (contactDetected != isInContact)
        {
            isInContact = contactDetected;

            SetSliceVisibility(isInContact);

            if (isInContact)
                Debug.Log("CONTACT: Probe touching patient surface");
            else
                Debug.Log("NO CONTACT: Probe away from patient surface");
        }
    }

    private void SetSliceVisibility(bool visible)
    {
        if (ctSlicePanel != null)
            ctSlicePanel.SetActive(visible);

        if (slicingFrontal != null)
            slicingFrontal.enabled = visible;

        if (slicingTransverse != null)
            slicingTransverse.enabled = visible;

        if (slicingSagittal != null)
            slicingSagittal.enabled = visible;
    }

    private void OnDrawGizmos()
    {
        if (probeTip == null)
            return;

        Gizmos.color = isInContact ? Color.green : Color.red;

        Gizmos.DrawWireSphere(
            probeTip.position,
            contactRadius
        );
    }
}