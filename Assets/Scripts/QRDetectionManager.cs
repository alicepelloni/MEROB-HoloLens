
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.XR.ARSubsystems;
using Microsoft.MixedReality.OpenXR;

[RequireComponent(typeof(ARMarkerManager))]
public class QRDetectionManager : MonoBehaviour
{
    [Header("QR Code Settings")]
    public string expectedQRText = "";

    private ARMarkerManager markerManager;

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

        recognizedMarkers.Clear();
    }

    private void OnMarkersChanged(
        ARMarkersChangedEventArgs args)
    {
        foreach (ARMarker marker in args.added)
            ProcessMarker(marker);

        foreach (ARMarker marker in args.updated)
            ProcessMarker(marker);

        foreach (ARMarker marker in args.removed)
        {
            if (recognizedMarkers.Remove(marker.trackableId))
            {
                Debug.Log(
                    "[QR] Marker removed: " +
                    marker.trackableId
                );
            }
        }
    }

    private void ProcessMarker(ARMarker marker)
    {
        if (marker == null ||
            marker.trackingState != TrackingState.Tracking)
            return;

        string text = marker.GetDecodedString();

        // Ignore QR codes with unexpected content.
        // Empty expectedQRText accepts all QR codes
        // during initial setup.
        if (!string.IsNullOrEmpty(expectedQRText) &&
            text != expectedQRText)
            return;

        // Log only once per detected marker.
        if (!recognizedMarkers.Add(marker.trackableId))
            return;

        Debug.Log(
            "[QR] PHANTOM QR DETECTED\n" +
            "Content: " + text + "\n" +
            "Position: " +
            marker.transform.position.ToString("F4") +
            "\nRotation: " +
            marker.transform.rotation.eulerAngles.ToString("F2") +
            "\nSize: " + marker.size.ToString("F4")
        );
    }
}

