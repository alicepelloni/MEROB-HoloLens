using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Text;
using UnityEngine;
using TMPro;

public class CalibrationManager : MonoBehaviour
{
    [Header("User Interface")]
    public TMP_Text statusText;
    public GameObject calibrationUI;
    public GameObject startCalibrationButton;
    public GameObject navigationUI;

    [Header("Compact Menu - Active Text")]
    public float activeStatusY = -0.0175f;
    public Vector2 activeStatusSize = new Vector2(140f, 70f);
    public float activeFontMin = 12f;
    public float activeFontMax = 60f;

    // Preserve the exact idle layout configured in the scene.
    private bool idleLayoutCaptured;
    private Vector3 idleStatusPosition;
    private Vector2 idleStatusSize;
    private bool idleAutoSizing;
    private float idleFontSize;
    private float idleFontMin;
    private float idleFontMax;

    [Header("Tracking Systems")]
    public PolarisUDPReceiver polarisReceiver;
    public IRToolTracking holoLensTracking;
    public string toolIdentifier = "APPLE10_tool";

    [Header("Calibration Output")]
    public Transform polarisReference;

    [Header("Acquisition")]
    public int calibrationSamples = 9;
    public int validationSamples = 6;
    public float stableSeconds = 1.0f;
    public float stableToleranceMeters = 0.005f;
    public float stableRotationDegrees = 2.0f;
    public float minSeparationMeters = 0.06f;

    [Header("Experimental Quality Thresholds")]
    public float maxTrainingRmsMeters = 0.015f;
    public float maxValidationRmsMeters = 0.020f;

    [Header("CT Registration")]
    public QRDetectionManager qrDetectionManager;

    [Header("Calibration Reports")]
    public bool sendReportsToPC = true;
    public bool saveReportsOnHoloLens = true;

    private string sessionId;
    private readonly StringBuilder reportRows = new StringBuilder();

    [Header("Local Frame Alignment (S from H)")]
    public Vector3 localFramePositionMeters = Vector3.zero;
    public Vector3 localFrameEulerDegrees = Vector3.zero;
    public bool localFrameAlignmentVerified = false;

    private Matrix4x4 localFrameAlignment = Matrix4x4.identity;
    private bool alignmentVerifiedForSession;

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

    // Raw, independent poses, in the same order as the point pairs.
    private readonly List<Matrix4x4> calibrationPolarisPoses = new List<Matrix4x4>();
    private readonly List<Matrix4x4> calibrationHoloPoses = new List<Matrix4x4>();
    private readonly List<Matrix4x4> validationPolarisPoses = new List<Matrix4x4>();
    private readonly List<Matrix4x4> validationHoloPoses = new List<Matrix4x4>();

    private Quaternion holdPolarisRotation;
    private Quaternion holdHoloRotation;
    private bool holding = false;
    private Vector3 holdSource;
    private Vector3 holdTarget;
    private float holdStart;

    private long lastHoloTimestamp = -1;
    private float lastHoloUpdateTime = -1000f;

    private Matrix4x4 estimatedTransform =
        Matrix4x4.identity;

    private float trainingRms;

    private bool waitingForQrRegistration;

    // --------------------------------------------------
    // INITIALIZATION
    // --------------------------------------------------

    private void Start()
    {
        HasCalibration = false;
        WorldFromPolarisUnity = Matrix4x4.identity;
        ResetQrStage();

        ResetCalibrationTransform();

        if (navigationUI != null)
            navigationUI.SetActive(false);

        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        SetCompactMenuLayout(false);
        Show("PRESS START CALIBRATION");
    }

    // --------------------------------------------------
    // START OR RETRY CALIBRATION
    // --------------------------------------------------

    public void StartCalibration()
    {
        // Ignore repeated clicks while a calibration is running.
        if (state == State.Collecting || state == State.Validating)
            return;

        ResetQrStage();

        if (navigationUI != null)
            navigationUI.SetActive(false);

        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        source.Clear();
        target.Clear();
        validationSource.Clear();
        validationTarget.Clear();
        calibrationPolarisPoses.Clear();
        calibrationHoloPoses.Clear();
        validationPolarisPoses.Clear();
        validationHoloPoses.Clear();

        // Fixed local transform: HoloLens tool frame -> Polaris tool frame.
        localFrameAlignment = Matrix4x4.TRS(localFramePositionMeters,
            Quaternion.Euler(localFrameEulerDegrees), Vector3.one);
        alignmentVerifiedForSession = localFrameAlignmentVerified;

        // One independent report per calibration attempt.
        sessionId = Guid.NewGuid().ToString("N");
        reportRows.Clear();
        reportRows.AppendLine(
            "phase,index,fre_mm,tre_mm,loop_translation_mm,loop_rotation_deg");

        HasCalibration = false;
        WorldFromPolarisUnity = Matrix4x4.identity;
        estimatedTransform = Matrix4x4.identity;
        trainingRms = 0f;

        ResetCalibrationTransform();

        holding = false;
        lastHoloTimestamp = -1;
        lastHoloUpdateTime = -1000f;

        state = State.Collecting;
        SetCompactMenuLayout(true);

        Show(
            "CALIBRATION STARTED\n" +
            "MOVE TO POSITION 1/" +
            Mathf.Max(3, calibrationSamples)
        );

        Debug.Log(
            "[Calibration] New calibration session started."
        );

        SendCalibrationReport("started",
            "Calibration session started: " + Mathf.Max(3, calibrationSamples) +
            " calibration / " + Mathf.Max(1, validationSamples) + " validation points");
    }

    // --------------------------------------------------
    // GUIDED ACQUISITION
    // --------------------------------------------------

    private void Update()
    {
        if (state == State.Completed)
        {
            if (waitingForQrRegistration && HasCalibration &&
                qrDetectionManager != null &&
                qrDetectionManager.RegistrationCompleted)
            {
                FinishQrStage();
            }
            return;
        }

        if (state != State.Collecting &&
            state != State.Validating)
            return;

        Vector3 p;
        Vector3 h;
        string message;

        // Verify that both tracking systems
        // provide valid measurements.
        Matrix4x4 polarisPose;
        Matrix4x4 holoPose;
        if (!TryGetPair(out p, out h, out polarisPose, out holoPose, out message))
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
                stableToleranceMeters ||
            Quaternion.Angle(polarisPose.rotation, holdPolarisRotation) >
                Mathf.Max(0.1f, stableRotationDegrees) ||
            Quaternion.Angle(holoPose.rotation, holdHoloRotation) >
                Mathf.Max(0.1f, stableRotationDegrees))
        {
            holding = true;

            holdSource = p;
            holdTarget = h;
            holdPolarisRotation = polarisPose.rotation;
            holdHoloRotation = holoPose.rotation;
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
            calibrationPolarisPoses.Add(polarisPose);
            calibrationHoloPoses.Add(holoPose);

            Debug.Log(
                "[Calibration] Position " +
                source.Count + "/" +
                Mathf.Max(3, calibrationSamples) +
                " acquired." +
                " Polaris = " + p.ToString("F4") +
                " HoloLens = " + h.ToString("F4")
            );

            SendCalibrationReport("progress",
                "Calibration point " + source.Count + "/" +
                Mathf.Max(3, calibrationSamples) + " acquired");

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
            validationPolarisPoses.Add(polarisPose);
            validationHoloPoses.Add(holoPose);

            Debug.Log(
                "[Calibration] Validation position " +
                validationSource.Count + "/" +
                Mathf.Max(1, validationSamples) +
                " acquired."
            );

            SendCalibrationReport("progress",
                "Validation point " + validationSource.Count + "/" +
                Mathf.Max(1, validationSamples) + " acquired");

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
        out Matrix4x4 polarisPose,
        out Matrix4x4 holoPose,
        out string message)
    {
        p = Vector3.zero;
        h = Vector3.zero;
        polarisPose = Matrix4x4.identity;
        holoPose = Matrix4x4.identity;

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
            float.IsInfinity(pose[7]) ||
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

        Quaternion qP = polarisReceiver.trackedObject.localRotation;
        Quaternion qH = new Quaternion(pose[3], pose[4], pose[5], pose[6]);
        if (!TryNormalize(ref qP) || !TryNormalize(ref qH))
        {
            message = "INVALID TRACKING ROTATION";
            return false;
        }

        polarisPose = Matrix4x4.TRS(p, qP, Vector3.one);
        holoPose = Matrix4x4.TRS(h, qH, Vector3.one);

        // Register the SAME physical origin in both systems. When a local
        // alignment is supplied, use the origin of H expressed in frame R.
        p = (polarisPose * localFrameAlignment).MultiplyPoint3x4(Vector3.zero);
        if (!Finite(p))
        {
            message = "INVALID LOCAL FRAME ALIGNMENT";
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

        // Report the fitted residuals without changing the solver or its acceptance test.
        if (!float.IsNaN(trainingRms) && !float.IsInfinity(trainingRms))
        {
            for (int i = 0; i < source.Count; i++)
            {
                float residualMm = Vector3.Distance(
                    estimatedTransform.MultiplyPoint3x4(source[i]), target[i]) * 1000f;
                AddReportRow("calibration", (i + 1).ToString(CultureInfo.InvariantCulture),
                    residualMm, null, null, null);
            }

            AddReportRow("summary", "FRE_RMS",
                trainingRms * 1000f, null, null, null);

            SendCalibrationReport("fre", "FRE RMS: " + Mm(trainingRms) + " mm");
        }

        if (float.IsNaN(trainingRms) || float.IsInfinity(trainingRms) ||
            trainingRms > maxTrainingRmsMeters)
        {
            FailCalibration(
                "CALIBRATION FAILED\n" +
                "FRE RMS: " +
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
            "[Calibration] " + source.Count + "-position registration " +
            "computed. FRE RMS = " +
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
        int n = validationSource.Count;
        if (n == 0 || validationTarget.Count != n ||
            validationPolarisPoses.Count != n || validationHoloPoses.Count != n)
        {
            FailCalibration("VALIDATION FAILED\nINCOMPLETE POSE DATA");
            return;
        }

        double treSum = 0.0, treSquared = 0.0;
        double loopTransSum = 0.0, loopTransSquared = 0.0;
        double loopRotSum = 0.0, loopRotSquared = 0.0;
        float treMax = 0f, loopTransMax = 0f, loopRotMax = 0f;

        for (int i = 0; i < n; i++)
        {
            Vector3 predicted = estimatedTransform.MultiplyPoint3x4(validationSource[i]);
            float tre = Vector3.Distance(predicted, validationTarget[i]);

            // W_T_H predicted by the independent Polaris tracking chain.
            Matrix4x4 predictedPose = estimatedTransform *
                validationPolarisPoses[i] * localFrameAlignment;
            Matrix4x4 loop = validationHoloPoses[i].inverse * predictedPose;
            Vector3 loopTranslation = new Vector3(loop.m03, loop.m13, loop.m23);
            float loopTrans = loopTranslation.magnitude;
            Quaternion loopRotation = loop.rotation;
            if (!TryNormalize(ref loopRotation))
            {
                FailCalibration("VALIDATION FAILED\nINVALID LOOP ROTATION");
                return;
            }
            float loopRot = Quaternion.Angle(Quaternion.identity, loopRotation);

            if (!Finite(predicted) || !Finite(loopTranslation) ||
                float.IsNaN(tre) || float.IsInfinity(tre) ||
                float.IsNaN(loopTrans) || float.IsInfinity(loopTrans) ||
                float.IsNaN(loopRot) || float.IsInfinity(loopRot))
            {
                FailCalibration("VALIDATION FAILED\nNON-FINITE RESIDUAL");
                return;
            }

            treSum += tre;
            treSquared += (double)tre * tre;
            treMax = Mathf.Max(treMax, tre);
            loopTransSum += loopTrans;
            loopTransSquared += (double)loopTrans * loopTrans;
            loopTransMax = Mathf.Max(loopTransMax, loopTrans);
            loopRotSum += loopRot;
            loopRotSquared += (double)loopRot * loopRot;
            loopRotMax = Mathf.Max(loopRotMax, loopRot);

            Debug.Log("[Calibration] Target " + (i + 1) +
                " | TRE = " + Mm(tre) + " mm" +
                " | Loop translation = " + Mm(loopTrans) + " mm" +
                " | Loop rotation = " + loopRot.ToString("F2") + " deg");

            AddReportRow("validation", (i + 1).ToString(CultureInfo.InvariantCulture),
                null, tre * 1000f, loopTrans * 1000f, loopRot);

            SendCalibrationReport("target",
                "Target " + (i + 1) +
                " | TRE: " + Mm(tre) + " mm" +
                " | Loop trans: " + Mm(loopTrans) + " mm" +
                " | Loop rot: " + loopRot.ToString("F2") + " deg");
        }

        float validationRms = (float)Math.Sqrt(treSquared / n);
        float treMean = (float)(treSum / n);
        float loopTransMean = (float)(loopTransSum / n);
        float loopTransRms = (float)Math.Sqrt(loopTransSquared / n);
        float loopRotMean = (float)(loopRotSum / n);
        float loopRotRms = (float)Math.Sqrt(loopRotSquared / n);

        AddReportRow("summary", "MEAN", null,
            treMean * 1000f, loopTransMean * 1000f, loopRotMean);
        AddReportRow("summary", "RMS", null,
            validationRms * 1000f, loopTransRms * 1000f, loopRotRms);
        AddReportRow("summary", "MAX", null,
            treMax * 1000f, loopTransMax * 1000f, loopRotMax);

        string metrics = source.Count + " CAL / " + n + " VAL\n" +
            "FRE RMS: " + Mm(trainingRms) + " mm\n" +
            "TRE mean / RMS / max (mm)\n" +
            Mm(treMean) + " / " + Mm(validationRms) + " / " + Mm(treMax) + "\n" +
            "LOOP trans. mean / RMS / max (mm)\n" +
            Mm(loopTransMean) + " / " + Mm(loopTransRms) + " / " + Mm(loopTransMax) + "\n" +
            "LOOP rot. mean / RMS / max (deg)\n" +
            loopRotMean.ToString("F2") + " / " + loopRotRms.ToString("F2") + " / " +
            loopRotMax.ToString("F2") +
            (alignmentVerifiedForSession ? "" : "\nLOCAL FRAME UNVERIFIED");

        Debug.Log("[Calibration] RESULTS\n" + metrics +
            "\nEstimated transform:\n" + estimatedTransform.ToString("F6"));

        // Preserve the original point-based acceptance thresholds.
        // Angular residuals are diagnostic only; no angular threshold is set.
        if (validationRms > maxValidationRmsMeters)
        {
            FailCalibration("VALIDATION FAILED\n" + metrics,
                "VALIDATION FAILED\nTRE RMS: " + Mm(validationRms) + " mm");
            return;
        }
        if (!ApplyCalibration())
        {
            FailCalibration("CALIBRATION FAILED\nPolarisReference not assigned\n" + metrics,
                "CALIBRATION FAILED\nMISSING REFERENCE");
            return;
        }

        WorldFromPolarisUnity = estimatedTransform;
        HasCalibration = true;
        state = State.Completed;
        // Report the Polaris registration independently of the QR stage.
        SendCalibrationReport("completed", metrics, true);
        BeginQrStage();
    }

    // --------------------------------------------------
    // REPORTING ONLY: no changes to tracking or registration
    // --------------------------------------------------

    [Serializable]
    private class CalibrationReport
    {
        public string session;
        public string kind;
        public string text;
        public string csv;
        public bool localFrameVerified;
    }

    private static string CsvNumber(float? value)
    {
        if (!value.HasValue || float.IsNaN(value.Value) ||
            float.IsInfinity(value.Value))
            return "";

        return value.Value.ToString("F6", CultureInfo.InvariantCulture);
    }

    private void AddReportRow(string phase, string index,
        float? fre, float? tre, float? loopTrans, float? loopRot)
    {
        reportRows.AppendLine(
            phase + "," + index + "," +
            CsvNumber(fre) + "," + CsvNumber(tre) + "," +
            CsvNumber(loopTrans) + "," + CsvNumber(loopRot));
    }

    private void SendCalibrationReport(string kind, string message,
        bool includeCsv = false)
    {
        if (string.IsNullOrEmpty(sessionId))
            return;
        if (!sendReportsToPC && !(includeCsv && saveReportsOnHoloLens))
            return;

        string json;
        try
        {
            var report = new CalibrationReport
            {
                session = sessionId,
                kind = kind,
                text = message,
                csv = includeCsv ? reportRows.ToString() : "",
                localFrameVerified = alignmentVerifiedForSession
            };
            json = JsonUtility.ToJson(report);
        }
        catch (Exception ex)
        {
            Debug.LogWarning("[Calibration Report] Serialization: " + ex.Message);
            return;
        }

        // Local backup for completed and failed sessions, independent of UDP.
        if (includeCsv && saveReportsOnHoloLens)
        {
            try
            {
                string folder = Path.Combine(Application.persistentDataPath,
                    "calibration_results");
                Directory.CreateDirectory(folder);
                string basePath = Path.Combine(folder, "calibration_" + sessionId);
                File.WriteAllText(basePath + ".json", json, Encoding.UTF8);
                File.WriteAllText(basePath + ".csv", reportRows.ToString(), Encoding.UTF8);
                Debug.Log("[Calibration Report] Local backup: " + basePath);
            }
            catch (Exception ex)
            {
                Debug.LogWarning("[Calibration Report] Local backup: " + ex.Message);
            }
        }

        if (!sendReportsToPC || polarisReceiver == null)
            return;

        try
        {
            byte[] data = Encoding.UTF8.GetBytes("CALIB:" + json);
            using (var client = new UdpClient())
            {
                client.Send(data, data.Length,
                    polarisReceiver.pcIp, polarisReceiver.pcPort);
            }
        }
        catch (Exception ex)
        {
            // Reporting failure must never invalidate a calibration.
            Debug.LogWarning("[Calibration Report] UDP: " + ex.Message);
        }
    }

    private static string Mm(float meters)
    {
        return (meters * 1000f).ToString("F2");
    }

    private static bool TryNormalize(ref Quaternion q)
    {
        float normSquared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
        if (float.IsNaN(normSquared) || float.IsInfinity(normSquared) || normSquared < 1e-12f)
            return false;
        float norm = Mathf.Sqrt(normSquared);
        q = new Quaternion(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
        return true;
    }

    // --------------------------------------------------
    // HANDLE FAILED CALIBRATION
    // --------------------------------------------------

    private void FailCalibration(string reason, string compactReason = null)
    {
        state = State.Failed;
        holding = false;
        ResetQrStage();

        HasCalibration = false;
        WorldFromPolarisUnity = Matrix4x4.identity;

        ResetCalibrationTransform();

        // Keep banner visible for another attempt.
        if (navigationUI != null)
            navigationUI.SetActive(false);

        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        string message =
            reason +
            "\nPRESS START TO RETRY";

        SetCompactMenuLayout(false);
        Show((compactReason ?? reason) + "\nRETRY");

        // Full failure details and all available metrics remain in the log.
        Debug.LogWarning(
            "[Calibration] " + message
        );

        SendCalibrationReport("failed", reason, true);
    }

    // --------------------------------------------------
    // QR REGISTRATION AND NAVIGATION UI
    // --------------------------------------------------

    private void ResetQrStage()
    {
        waitingForQrRegistration = false;
        if (qrDetectionManager != null)
            qrDetectionManager.CancelRegistration();
    }

    private void BeginQrStage()
    {
        if (navigationUI != null)
            navigationUI.SetActive(false);
        if (calibrationUI != null)
            calibrationUI.SetActive(true);

        SetCompactMenuLayout(true);
        Show("POSITION CALIBRATION SUCCESS" +
            (alignmentVerifiedForSession ? "" : "\nFRAME UNVERIFIED") +
            "\nLOOK AT QR CODE\nWAITING FOR CT REGISTRATION");

        waitingForQrRegistration =
            qrDetectionManager != null && qrDetectionManager.BeginRegistration();

        if (!waitingForQrRegistration)
        {
            Debug.LogError("[Calibration] QR registration could not start. Check Inspector references.");
            SetCompactMenuLayout(false);
            Show("QR SETUP ERROR\nPRESS START TO RESTART");
        }
    }

    private void FinishQrStage()
    {
        waitingForQrRegistration = false;

        if (calibrationUI != null)
            calibrationUI.SetActive(false);
        else
            Debug.LogWarning("[Calibration] CalibrationUI not assigned.");

        if (navigationUI != null)
            navigationUI.SetActive(true);
        else
            Debug.LogWarning("[Calibration] NavigationUI not assigned.");

        Debug.Log("[Calibration] Polaris and QR registration completed. Navigation UI enabled.");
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

    // Only the text area and the Start button are changed at runtime.
    // The title, backplate, menu transform and MRTK solvers stay untouched.
    private void SetCompactMenuLayout(bool expanded)
    {
        if (startCalibrationButton != null)
            startCalibrationButton.SetActive(!expanded);
        else if (expanded)
            Debug.LogWarning("[Calibration] Start Calibration Button not assigned.");

        if (statusText == null)
            return;

        RectTransform rect = statusText.rectTransform;

        if (!idleLayoutCaptured)
        {
            idleStatusPosition = rect.localPosition;
            idleStatusSize = rect.sizeDelta;
            idleAutoSizing = statusText.enableAutoSizing;
            idleFontSize = statusText.fontSize;
            idleFontMin = statusText.fontSizeMin;
            idleFontMax = statusText.fontSizeMax;
            idleLayoutCaptured = true;
        }

        if (expanded)
        {
            Vector3 position = idleStatusPosition;
            position.y = activeStatusY;
            rect.sizeDelta = activeStatusSize;
            rect.localPosition = position;

            statusText.enableAutoSizing = true;
            statusText.fontSizeMin = Mathf.Max(1f, activeFontMin);
            statusText.fontSizeMax = Mathf.Max(statusText.fontSizeMin, activeFontMax);
        }
        else
        {
            rect.sizeDelta = idleStatusSize;
            rect.localPosition = idleStatusPosition;

            statusText.enableAutoSizing = idleAutoSizing;
            statusText.fontSizeMin = idleFontMin;
            statusText.fontSizeMax = idleFontMax;
            statusText.fontSize = idleFontSize;
        }
    }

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

    [ContextMenu("Test Closed Loop With Synthetic Data")]
    private void TestClosedLoop()
    {
        Matrix4x4 wFromR = Matrix4x4.TRS(new Vector3(0.2f, -0.1f, 0.4f),
            Quaternion.Euler(15, 30, -20), Vector3.one);
        Matrix4x4 rFromS = Matrix4x4.TRS(new Vector3(0.12f, 0.07f, -0.08f),
            Quaternion.Euler(-10, 25, 45), Vector3.one);
        Matrix4x4 sFromH = Matrix4x4.TRS(new Vector3(0.02f, 0.01f, -0.03f),
            Quaternion.Euler(0, 90, 0), Vector3.one);
        Matrix4x4 wFromH = wFromR * rFromS * sFromH;
        Matrix4x4 loop = wFromH.inverse * wFromR * rFromS * sFromH;
        float translation = new Vector3(loop.m03, loop.m13, loop.m23).magnitude;
        float angle = Quaternion.Angle(Quaternion.identity, loop.rotation);
        if (translation < 0.0001f && angle < 0.1f)
            Debug.Log("[LOOP TEST] PASSED: " + Mm(translation) + " mm, " + angle.ToString("F4") + " deg");
        else
            Debug.LogError("[LOOP TEST] FAILED: " + Mm(translation) + " mm, " + angle.ToString("F4") + " deg");
    }

}
