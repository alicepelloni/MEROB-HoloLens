using System.Collections.Generic;
using System.Net.Sockets;
using System.Text;
using UnityEngine;
using UnityEngine.XR.ARSubsystems;
using Microsoft.MixedReality.OpenXR;

[RequireComponent(typeof(ARMarkerManager))]
public class QRDetectionManager : MonoBehaviour
{
    [Header("QR Code Settings")]
    public string expectedQRText = "MEROB_PHANTOM_01";

    [Header("CT Registration")]
    public Transform ctRoot;
    public Transform qrReference;

    [Header("Registration Status")]
    [SerializeField] private bool registrationCompleted;
    public bool RegistrationCompleted => registrationCompleted;

    [Header("PC Reporting")]
    public PolarisUDPReceiver polarisReceiver;
    public bool sendReportsToPC = true;

    private ARMarkerManager markerManager;
    private bool registrationRequested;
    private float registrationStartTime;

    private readonly HashSet<TrackableId> recognizedMarkers =
        new HashSet<TrackableId>();

    private void Awake()
    {
        markerManager = GetComponent<ARMarkerManager>();
    }

    private void OnEnable()
    {
        if (markerManager == null)
            markerManager = GetComponent<ARMarkerManager>();

        markerManager.markersChanged += OnMarkersChanged;
    }

    private void OnDisable()
    {
        if (markerManager != null)
            markerManager.markersChanged -= OnMarkersChanged;

        CancelRegistration();
    }

    // Called by CalibrationManager only after successful validation.
    public bool BeginRegistration()
    {
        CancelRegistration();

        if (!CalibrationManager.HasCalibration ||
            !isActiveAndEnabled || markerManager == null ||
            !markerManager.isActiveAndEnabled ||
            string.IsNullOrEmpty(expectedQRText) ||
            ctRoot == null || qrReference == null ||
            ctRoot.parent != null || qrReference.parent != ctRoot)
        {
            Debug.LogError("[QR] Cannot start registration. Check calibration and QR Inspector references.");
            return false;
        }

        registrationStartTime = Time.realtimeSinceStartup;
        registrationRequested = true;

        Report("WAITING FOR PHANTOM QR CODE\nExpected content: " + expectedQRText);
        return true;
    }

    public void CancelRegistration()
    {
        registrationRequested = false;
        registrationCompleted = false;
        recognizedMarkers.Clear();
    }

    // Retain the public reset entry point; a new request is controlled by CalibrationManager.
    public void ResetRegistration()
    {
        CancelRegistration();
    }

    private void OnMarkersChanged(ARMarkersChangedEventArgs args)
    {
        if (!registrationRequested || registrationCompleted)
            return;

        foreach (ARMarker marker in args.added)
            ProcessMarker(marker);

        foreach (ARMarker marker in args.updated)
            ProcessMarker(marker);

        foreach (ARMarker marker in args.removed)
        {
            if (marker != null && recognizedMarkers.Remove(marker.trackableId))
                Debug.Log("[QR] Marker removed: " + marker.trackableId);
        }
    }

    private void ProcessMarker(ARMarker marker)
    {
        if (!registrationRequested || registrationCompleted ||
            !CalibrationManager.HasCalibration || marker == null ||
            marker.trackingState != TrackingState.Tracking)
            return;

        // Require an observation made after the QR stage started, not a cached pose.
        float lastSeen = marker.lastSeenTime;
        if (float.IsNaN(lastSeen) || float.IsInfinity(lastSeen) ||
            lastSeen < registrationStartTime ||
            Time.realtimeSinceStartup - lastSeen > 1.0f)
            return;

        if (marker.transformMode != TransformMode.Center)
            return;

        string text = marker.GetDecodedString();
        if (text != expectedQRText)
            return;

        if (recognizedMarkers.Add(marker.trackableId))
        {
            Report(
                "PHANTOM QR CODE RECOGNIZED\n" +
                "Content: " + text + "\n" +
                "Position (m): " + marker.transform.position.ToString("F4") + "\n" +
                "Rotation (deg): " + marker.transform.rotation.eulerAngles.ToString("F2") + "\n" +
                "Size (m): " + marker.size.ToString("F4")
            );
        }

        RegisterCT(marker);
    }

    private void RegisterCT(ARMarker marker)
    {
        if (ctRoot == null || qrReference == null ||
            ctRoot.parent != null || qrReference.parent != ctRoot)
        {
            Debug.LogError("[QR] Invalid CT registration references.");
            return;
        }

        Vector3 physicalQRPosition = marker.transform.position;
        Quaternion physicalQRRotation = marker.transform.rotation;

        Quaternion rotationCorrection =
            physicalQRRotation * Quaternion.Inverse(qrReference.rotation);

        Quaternion newCTRotation = rotationCorrection * ctRoot.rotation;
        Vector3 newCTPosition = physicalQRPosition +
            rotationCorrection * (ctRoot.position - qrReference.position);

        // Align the physical and virtual QR frames without changing scale.
        ctRoot.SetPositionAndRotation(newCTPosition, newCTRotation);

        registrationCompleted = true;
        registrationRequested = false;

        float positionResidual = Vector3.Distance(
            qrReference.position, physicalQRPosition) * 1000f;
        float rotationResidual = Quaternion.Angle(
            qrReference.rotation, physicalQRRotation);

        Report(
            "CT REGISTRATION COMPLETED\n" +
            "CT Position (m): " + ctRoot.position.ToString("F4") + "\n" +
            "CT Rotation (deg): " + ctRoot.rotation.eulerAngles.ToString("F2") + "\n" +
            "Position residual: " + positionResidual.ToString("F3") + " mm\n" +
            "Rotation residual: " + rotationResidual.ToString("F3") + " deg"
        );
    }

    private void Report(string message)
    {
        Debug.Log("[QR] " + message);

        if (!sendReportsToPC || polarisReceiver == null)
            return;

        try
        {
            byte[] data = Encoding.UTF8.GetBytes("QR:" + message);
            using (var client = new UdpClient())
            {
                client.Send(data, data.Length,
                    polarisReceiver.pcIp, polarisReceiver.pcPort);
            }
        }
        catch (System.Exception ex)
        {
            Debug.LogWarning("[QR] UDP report: " + ex.Message);
        }
    }
}
