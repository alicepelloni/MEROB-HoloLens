
using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using TMPro;

public class CalibrationManager : MonoBehaviour
{
    [Header("User Interface")]
    public TMP_Text statusText;
    public GameObject calibrationUI;

    [Header("Tracking Systems")]
    public PolarisUDPReceiver polarisReceiver;
    public IRToolTracking holoLensTracking;
    public string toolIdentifier = "APPLE10_tool";

    [Header("Calibration Output")]
    public Transform polarisReference;

    [Header("Acquisition")]
    public int calibrationSamples = 6;
    public int validationSamples = 2;
    public float stableSeconds = 1.0f;
    public float stableToleranceMeters = 0.005f;
    public float minSeparationMeters = 0.06f;

    [Header("Experimental Quality Thresholds")]
    public float maxTrainingRmsMeters = 0.015f;
    public float maxValidationRmsMeters = 0.020f;

    [Header("Banner")]
    public float successMessageSeconds = 3.0f;

    public static bool HasCalibration { get; private set; }

    public static Matrix4x4 WorldFromPolarisUnity
    { get; private set; } = Matrix4x4.identity;

    private enum State
    {
        Idle,
        Collecting,
        Validating,
        Completed,
        Failed
    }

    private State state = State.Idle;

    private readonly List<Vector3> source =
        new List<Vector3>();

    private readonly List<Vector3> target =
        new List<Vector3>();

    private readonly List<Vector3> validationSource =
        new List<Vector3>();

    private readonly List<Vector3> validationTarget =
        new List<Vector3>();

    private bool holding = false;
    private Vector3 holdSource;
    private Vector3 holdTarget;
    private float holdStart;

    private long lastHoloTimestamp = -1;
    private float lastHoloUpdateTime = -1000f;

    private Matrix4x4 estimatedTransform =
        Matrix4x4.identity;

    private float trainingRms;

    private Coroutine hideBannerRoutine;

    // --------------------------------------------------
    // INITIALIZATION
    // --------------------------------------------------

    private void Start()
    {
        HasCalibration = false;
        WorldFromPolarisUnity = Matrix4x4.identity;

        ResetCalibrationTransform();

        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        Show("PRESS START CALIBRATION");
    }

    // --------------------------------------------------
    // START OR RETRY CALIBRATION
    // --------------------------------------------------

    public void StartCalibration()
    {
        if (hideBannerRoutine != null)
        {
            StopCoroutine(hideBannerRoutine);
            hideBannerRoutine = null;
        }

        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        source.Clear();
        target.Clear();
        validationSource.Clear();
        validationTarget.Clear();

        HasCalibration = false;
        WorldFromPolarisUnity = Matrix4x4.identity;
        estimatedTransform = Matrix4x4.identity;
        trainingRms = 0f;

        ResetCalibrationTransform();

        holding = false;
        lastHoloTimestamp = -1;
        lastHoloUpdateTime = -1000f;

        state = State.Collecting;

        Show(
            "CALIBRATION STARTED\n" +
            "MOVE TO POSITION 1/" +
            Mathf.Max(3, calibrationSamples)
        );

        Debug.Log(
            "[Calibration] New calibration session started."
        );
    }

    // --------------------------------------------------
    // GUIDED ACQUISITION
    // --------------------------------------------------

    private void Update()
    {
        if (state != State.Collecting &&
            state != State.Validating)
            return;

        Vector3 p;
        Vector3 h;
        string message;

        // Verify that both tracking systems
        // provide valid measurements.
        if (!TryGetPair(out p, out h, out message))
        {
            holding = false;

            Show(
                message + "\n" +
                CurrentStepLabel()
            );

            return;
        }

        // Do not acquire another sample too close
        // to an already accepted position.
        if (!FarEnoughFromPreviousSamples(p))
        {
            holding = false;

            Show(MoveInstruction());
            return;
        }

        float now = Time.unscaledTime;

        float requiredTime =
            Mathf.Max(0.2f, stableSeconds);

        // Start or restart the stability timer
        // whenever either tracked position moves
        // beyond the selected tolerance.
        if (!holding ||
            Vector3.Distance(p, holdSource) >
                stableToleranceMeters ||
            Vector3.Distance(h, holdTarget) >
                stableToleranceMeters)
        {
            holding = true;

            holdSource = p;
            holdTarget = h;
            holdStart = now;

            Show(
                CurrentStepLabel() + "\n" +
                "HOLD PROBE STILL\n" +
                requiredTime.ToString("F1") + " s"
            );

            return;
        }

        // Display countdown.
        float remaining =
            requiredTime - (now - holdStart);

        if (remaining > 0f)
        {
            Show(
                CurrentStepLabel() + "\n" +
                "HOLD STILL\n" +
                remaining.ToString("F1") + " s"
            );

            return;
        }

        holding = false;

        // ----------------------------------------------
        // CALIBRATION SAMPLE
        // ----------------------------------------------

        if (state == State.Collecting)
        {
            source.Add(p);
            target.Add(h);

            Debug.Log(
                "[Calibration] Position " +
                source.Count + "/" +
                Mathf.Max(3, calibrationSamples) +
                " acquired." +
                " Polaris = " + p.ToString("F4") +
                " HoloLens = " + h.ToString("F4")
            );

            if (source.Count >=
                Mathf.Max(3, calibrationSamples))
            {
                SolveCalibration();
            }
            else
            {
                // Confirm accepted sample and request
                // the next position.
                Show(MoveInstruction());
            }
        }

        // ----------------------------------------------
        // VALIDATION SAMPLE
        // ----------------------------------------------

        else if (state == State.Validating)
        {
            validationSource.Add(p);
            validationTarget.Add(h);

            Debug.Log(
                "[Calibration] Validation position " +
                validationSource.Count + "/" +
                Mathf.Max(1, validationSamples) +
                " acquired."
            );

            if (validationSource.Count >=
                Mathf.Max(1, validationSamples))
            {
                FinishValidation();
            }
            else
            {
                Show(MoveInstruction());
            }
        }
    }

    // --------------------------------------------------
    // GET POLARIS AND HOLOLENS POSITIONS
    // --------------------------------------------------

    private bool TryGetPair(
        out Vector3 p,
        out Vector3 h,
        out string message)
    {
        p = Vector3.zero;
        h = Vector3.zero;

        // Polaris tracking
        if (polarisReceiver == null ||
            !polarisReceiver.trackingValid ||
            polarisReceiver.trackedObject == null)
        {
            message = "WAITING FOR POLARIS";
            return false;
        }

        // HoloLens tracking
        if (holoLensTracking == null)
        {
            message = "HOLOLENS TRACKING NOT ASSIGNED";
            return false;
        }

        float[] pose =
            holoLensTracking.GetToolTransform(
                toolIdentifier
            );

        long timestamp =
            holoLensTracking.GetTimestamp();

        if (timestamp > 0 &&
            timestamp != lastHoloTimestamp)
        {
            lastHoloTimestamp = timestamp;
            lastHoloUpdateTime = Time.unscaledTime;
        }

        bool fresh =
            Time.unscaledTime -
            lastHoloUpdateTime < 0.75f;

        if (pose == null ||
            pose.Length < 8 ||
            pose[7] == 0 ||
            float.IsNaN(pose[7]) ||
            !fresh)
        {
            message = "WAITING FOR HOLOLENS";
            return false;
        }

        // Polaris position in the converted
        // reference frame, expressed in metres.
        p = polarisReceiver.trackedObject.localPosition;

        // HoloLens position in Unity world.
        h = new Vector3(
            pose[0],
            pose[1],
            pose[2]
        );

        if (!Finite(p) || !Finite(h))
        {
            message = "INVALID TRACKING COORDINATES";
            return false;
        }

        message = "TRACKING VALID";
        return true;
    }

    // --------------------------------------------------
    // CHECK SPATIAL SEPARATION
    // --------------------------------------------------

    private bool FarEnoughFromPreviousSamples(Vector3 p)
    {
        // Compare with all calibration positions.
        foreach (Vector3 oldPoint in source)
        {
            if (Vector3.Distance(p, oldPoint) <
                minSeparationMeters)
                return false;
        }

        // Compare with all validation positions.
        foreach (Vector3 oldPoint in validationSource)
        {
            if (Vector3.Distance(p, oldPoint) <
                minSeparationMeters)
                return false;
        }

        return true;
    }

    // --------------------------------------------------
    // CALIBRATION SOLVER
    // --------------------------------------------------

    private void SolveCalibration()
    {
        string error;

        if (!RigidRegistrationSolver.TrySolve(
            source,
            target,
            out estimatedTransform,
            out trainingRms,
            out error))
        {
            FailCalibration(
                "CALIBRATION FAILED\n" +
                error
            );

            return;
        }

        if (trainingRms > maxTrainingRmsMeters)
        {
            FailCalibration(
                "CALIBRATION FAILED\n" +
                "TRAINING RMS: " +
                (trainingRms * 1000f).ToString("F2") +
                " mm"
            );

            return;
        }

        // Calibration samples successfully acquired.
        // Begin independent validation.
        state = State.Validating;
        holding = false;

        Show(MoveInstruction());

        Debug.Log(
            "[Calibration] Six-position registration " +
            "computed. Training RMS = " +
            (trainingRms * 1000f).ToString("F2") +
            " mm\n" +
            estimatedTransform.ToString("F5")
        );
    }

    // --------------------------------------------------
    // VALIDATE TRANSFORMATION
    // --------------------------------------------------

    private void FinishValidation()
    {
        double squaredError = 0.0;
        float worstError = 0f;

        for (int i = 0;
             i < validationSource.Count;
             i++)
        {
            Vector3 predicted =
                estimatedTransform.MultiplyPoint3x4(
                    validationSource[i]
                );

            float error = Vector3.Distance(
                predicted,
                validationTarget[i]
            );

            squaredError += error * error;

            worstError = Mathf.Max(
                worstError,
                error
            );
        }

        float validationRms =
            (float)Math.Sqrt(
                squaredError / validationSource.Count
            );

        if (validationRms > maxValidationRmsMeters)
        {
            FailCalibration(
                "VALIDATION FAILED\n" +
                "RMS: " +
                (validationRms * 1000f).ToString("F2") +
                " mm"
            );

            return;
        }

        // Apply calibration to PolarisReference.
        if (!ApplyCalibration())
        {
            FailCalibration(
                "CALIBRATION FAILED\n" +
                "PolarisReference not assigned"
            );

            return;
        }

        WorldFromPolarisUnity = estimatedTransform;
        HasCalibration = true;
        state = State.Completed;

        Show(
            "CALIBRATION COMPLETED!\n" +
            "TRAINING RMS: " +
            (trainingRms * 1000f).ToString("F2") +
            " mm\n" +
            "VALIDATION RMS: " +
            (validationRms * 1000f).ToString("F2") +
            " mm"
        );

        Debug.Log(
            "[Calibration] COMPLETED\n" +
            "Training RMS = " +
            (trainingRms * 1000f).ToString("F2") +
            " mm\n" +
            "Validation RMS = " +
            (validationRms * 1000f).ToString("F2") +
            " mm\n" +
            "Maximum validation error = " +
            (worstError * 1000f).ToString("F2") +
            " mm\n" +
            "Transformation applied:\n" +
            estimatedTransform.ToString("F6")
        );

        // Close banner after successful validation.
        if (calibrationUI != null)
        {
            hideBannerRoutine =
                StartCoroutine(HideBannerAfterSuccess());
        }
        else
        {
            Debug.LogWarning(
                "[Calibration] CalibrationUI not assigned. " +
                "Banner cannot close automatically."
            );
        }
    }

    // --------------------------------------------------
    // HANDLE FAILED CALIBRATION
    // --------------------------------------------------

    private void FailCalibration(string reason)
    {
        state = State.Failed;
        holding = false;

        HasCalibration = false;
        WorldFromPolarisUnity = Matrix4x4.identity;

        ResetCalibrationTransform();

        // Keep banner visible for another attempt.
        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        string message =
            reason +
            "\nPRESS START TO RETRY";

        Show(message);

        Debug.LogWarning(
            "[Calibration] " + message
        );
    }

    // --------------------------------------------------
    // CLOSE BANNER AFTER SUCCESS
    // --------------------------------------------------

    private IEnumerator HideBannerAfterSuccess()
    {
        yield return new WaitForSecondsRealtime(
            Mathf.Max(0f, successMessageSeconds)
        );

        if (state == State.Completed &&
            HasCalibration &&
            calibrationUI != null)
        {
            calibrationUI.SetActive(false);

            Debug.Log(
                "[Calibration] Banner closed automatically."
            );
        }

        hideBannerRoutine = null;
    }

    // --------------------------------------------------
    // APPLY TRANSFORMATION
    // --------------------------------------------------

    private bool ApplyCalibration()
    {
        if (polarisReference == null)
        {
            Debug.LogError(
                "[Calibration] PolarisReference not assigned!"
            );

            return false;
        }

        Vector3 position = new Vector3(
            estimatedTransform.m03,
            estimatedTransform.m13,
            estimatedTransform.m23
        );

        Quaternion rotation =
            estimatedTransform.rotation;

        polarisReference.SetPositionAndRotation(
            position,
            rotation
        );

        Debug.Log(
            "[Calibration] Transformation applied " +
            "to PolarisReference."
        );

        return true;
    }

    // --------------------------------------------------
    // RESET CALIBRATION
    // --------------------------------------------------

    private void ResetCalibrationTransform()
    {
        if (polarisReference != null)
        {
            polarisReference.SetPositionAndRotation(
                Vector3.zero,
                Quaternion.identity
            );
        }
    }

    // --------------------------------------------------
    // GUIDED USER INTERFACE
    // --------------------------------------------------

    private string CurrentStepLabel()
    {
        if (state == State.Collecting)
        {
            return
                "CALIBRATION " +
                (source.Count + 1) + "/" +
                Mathf.Max(3, calibrationSamples);
        }

        if (state == State.Validating)
        {
            return
                "VALIDATION " +
                (validationSource.Count + 1) + "/" +
                Mathf.Max(1, validationSamples);
        }

        return "";
    }

    private string MoveInstruction()
    {
        string distanceText =
            (minSeparationMeters * 100f).ToString("F0");

        int totalCalibration =
            Mathf.Max(3, calibrationSamples);

        int totalValidation =
            Mathf.Max(1, validationSamples);

        // Initial calibration position.
        if (state == State.Collecting &&
            source.Count == 0)
        {
            return
                "CALIBRATION 1/" +
                totalCalibration + "\n" +
                "PLACE PROBE AND HOLD STILL";
        }

        // Intermediate calibration positions.
        if (state == State.Collecting)
        {
            return
                "OK! POSITION " +
                source.Count + "/" +
                totalCalibration +
                " ACQUIRED\n" +
                "MOVE TO POSITION " +
                (source.Count + 1) + "/" +
                totalCalibration + "\n" +
                "MIN. " + distanceText + " CM";
        }

        // First validation position.
        if (state == State.Validating &&
            validationSource.Count == 0)
        {
            return
                "CALIBRATION DATA COMPLETE!\n" +
                "MOVE TO VALIDATION 1/" +
                totalValidation + "\n" +
                "MIN. " + distanceText + " CM";
        }

        // Subsequent validation positions.
        if (state == State.Validating)
        {
            return
                "OK! VALIDATION " +
                validationSource.Count + "/" +
                totalValidation +
                " ACQUIRED\n" +
                "MOVE TO VALIDATION " +
                (validationSource.Count + 1) + "/" +
                totalValidation + "\n" +
                "MIN. " + distanceText + " CM";
        }

        return "";
    }

    private void Show(string message)
    {
        if (statusText != null &&
            statusText.text != message)
        {
            statusText.text = message;
        }
    }

    private static bool Finite(Vector3 v)
    {
        return
            !float.IsNaN(v.x) &&
            !float.IsNaN(v.y) &&
            !float.IsNaN(v.z) &&
            !float.IsInfinity(v.x) &&
            !float.IsInfinity(v.y) &&
            !float.IsInfinity(v.z);
    }

    // --------------------------------------------------
    // SYNTHETIC SOLVER TEST
    // --------------------------------------------------

    [ContextMenu("Test Solver With Synthetic Data")]
    private void TestSolver()
    {
        var a = new List<Vector3>
        {
            new Vector3(0, 0, 0),
            new Vector3(0.12f, 0, 0),
            new Vector3(0, 0.13f, 0),
            new Vector3(0, 0, 0.14f),
            new Vector3(-0.08f, 0.07f, -0.05f),
            new Vector3(0.06f, -0.09f, 0.08f)
        };

        Quaternion r =
            Quaternion.Euler(15, 30, -20);

        Vector3 t =
            new Vector3(0.2f, -0.1f, 0.4f);

        var b = new List<Vector3>();

        foreach (Vector3 point in a)
        {
            b.Add(r * point + t);
        }

        Matrix4x4 result;
        float rms;
        string error;

        bool ok = RigidRegistrationSolver.TrySolve(
            a,
            b,
            out result,
            out rms,
            out error
        );

        if (!ok)
        {
            Debug.LogError(
                "[TEST] FAILED: " + error
            );
            return;
        }

        float maxError = 0f;

        for (int i = 0; i < a.Count; i++)
        {
            maxError = Mathf.Max(
                maxError,
                Vector3.Distance(
                    result.MultiplyPoint3x4(a[i]),
                    b[i]
                )
            );
        }

        if (maxError < 0.0001f)
        {
            Debug.Log(
                "[TEST] PASSED. RMS = " +
                rms.ToString("F8") + " m"
            );
        }
        else
        {
            Debug.LogError(
                "[TEST] FAILED. Max error = " +
                maxError.ToString("F8") + " m"
            );
        }
    }
}
