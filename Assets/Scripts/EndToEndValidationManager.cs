using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

// Bench experiment only. Attach to a root-level active GameObject.
public class EndToEndValidationManager : MonoBehaviour
{
    [Header("Scene references")]
    public QRDetectionManager qrDetection;
    public PolarisUDPReceiver polarisReceiver;
    public Transform qrReference;
    public Transform probeTip;

    [Header("Reuse calibration banner")]
    public CalibrationManager calibrationManager;
    public bool showFinalRmsOnBanner = true;

    [Header("Nominal geometry (mm)")]
    public float firstXmm = -14f;
    public float spacingMm = 20f;
    public float lineYmm = -61.4f;
    public float lineZmm = -24f;
    [Header("Protocol")]
    public int controlPort = 5007;
    public int cycles = 5;
    public float holdSeconds = 2f;
    public int minimumHoldSamples = 10;
    public float maxHoldGapSeconds = 0.25f;

    private struct Request
    {
        public string text;
        public IPEndPoint remote;
    }
    private struct Step
    {
        public int cycle, leg, tick;
        public bool forward, capture;
    }

    private readonly ConcurrentQueue<Request> requests = new ConcurrentQueue<Request>();
    private UdpClient socket;
    private Thread listener;
    private volatile bool running;
    private string networkError;
    private string lastId = "", lastReply = "";

    private readonly List<Step> steps = new List<Step>();
    private readonly List<string> holdRows = new List<string>();
    private readonly StringBuilder csv = new StringBuilder();
    private int stepIndex, lastReachedTick = 0;
    private int holdNumber, dynamicSamples, staticSamples, holdRestarts;
    private double staticSquaredSum, dynamicSquaredSum, holdSquaredSum;
    private float nextBannerUpdate;
    private ulong lastVersion;
    private float startTime, holdStart, lastHoldSample;
    private bool axesSet, confirmed;
    private bool trialActive, capturing, completed;
    private string session = "", savedPath = "", statusNote = "";
    private byte[] finalData;

    private Vector3 qrRight, qrAway, qrUp;
    private readonly List<GameObject> preview = new List<GameObject>();
    private enum PreviewMode { None, Axes, Targets }
    private PreviewMode previewMode;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private void Start()
    {
        try
        {
            socket = new UdpClient(controlPort);
            running = true;
            listener = new Thread(Listen) { IsBackground = true };
            listener.Start();
            Debug.Log("[E2E] Control UDP " + controlPort);
        }
        catch (Exception ex)
        {
            networkError = ex.Message;
            Debug.LogError("[E2E] " + ex.Message);
        }
    }

    private void Listen()
    {
        var remote = new IPEndPoint(IPAddress.Any, 0);
        try
        {
            while (running)
            {
                byte[] data = socket.Receive(ref remote);
                if (data.Length <= 1024)
                    requests.Enqueue(new Request
                    {
                        text = Encoding.UTF8.GetString(data),
                        remote = new IPEndPoint(remote.Address, remote.Port)
                    });
            }
        }
        catch (Exception ex)
        {
            if (running) networkError = ex.Message;
        }
    }

    private bool Ready
    {
        get
        {
            if (qrDetection == null || polarisReceiver == null ||
                qrReference == null || probeTip == null ||
                !CalibrationManager.HasCalibration || !qrDetection.RegistrationCompleted ||
                polarisReceiver.trackedObject == null ||
                !probeTip.IsChildOf(polarisReceiver.trackedObject))
                return false;
            Vector3 s = qrReference.lossyScale;
            return Mathf.Abs(s.x - 1f) < 0.001f &&
                   Mathf.Abs(s.y - 1f) < 0.001f && Mathf.Abs(s.z - 1f) < 0.001f;
        }
    }

    private void Update()
    {
        for (int i = 0; i < 16 && requests.TryDequeue(out Request req); i++)
        {
            int split = req.text.IndexOf('|');
            if (split <= 0) continue;
            string id = req.text.Substring(0, split);
            string body = req.text.Substring(split + 1);
            string response;
            if (id == lastId) response = lastReply;
            else
            {
                try { response = Command(body); }
                catch (Exception ex) { response = "ERROR|" + ex.Message.Replace('|', '/'); }
                lastId = id;
                lastReply = response;
            }
            try
            {
                byte[] bytes = Encoding.UTF8.GetBytes(id + "|" + response);
                socket.Send(bytes, bytes.Length, req.remote);
            }
            catch (Exception ex) { Debug.LogWarning("[E2E] " + ex.Message); }
        }
        if (trialActive && !Ready) EndTrial(false, "Calibration or QR registration lost.");
    }

    private string Command(string body)
    {
        string[] fields = body.Split('|');
        switch (fields[0])
        {
            case "STATUS": return Status();
            case "AXES":
                if (!Ready || trialActive) return "ERROR|Complete calibration and QR registration first.";
                ShowPreview(PreviewMode.Axes);
                confirmed = false;
                return "OK|Axes displayed at QR: red +X, green +Y, blue +Z.";
            case "SETAXES":
                if (!Ready || trialActive || fields.Length != 4) return "ERROR|Cannot change axes now.";
                Vector3 x = ParseAxis(fields[1]), y = ParseAxis(fields[2]), z = ParseAxis(fields[3]);
                if (Mathf.Abs(Vector3.Dot(x, y)) > .01f || Mathf.Abs(Vector3.Dot(x, z)) > .01f ||
                    Mathf.Abs(Vector3.Dot(y, z)) > .01f)
                    return "ERROR|Choose three different orthogonal axes.";
                // CAD is right-handed, Unity left-handed.
                if (Vector3.Dot(Vector3.Cross(x, y), z) > -0.99f)
                    return "ERROR|Axis signs are inconsistent with the CAD-to-Unity handedness. Recheck directions physically.";
                qrRight = x; qrAway = y; qrUp = z;
                axesSet = true;
                confirmed = false;
                ShowPreview(PreviewMode.Targets);
                return "OK|Targets: green=tick 1, orange=tick 10, small blue=QR center. Check order, height and alignment independently of probe tracking.";
            case "CONFIRM":
                if (!Ready || !axesSet || didNotShowTargets()) return "ERROR|Check target preview first.";
                confirmed = true;
                ClearPreview();
                return "OK|Preview hidden. Place tip at tick 1, then start.";
            case "START":
                if (!Ready || !confirmed || trialActive) return "ERROR|Not ready or a trial is already active.";
                if (!polarisReceiver.trackingValid) return "ERROR|Polaris tracking not valid.";
                BeginTrial();
                return Status();
            case "ARRIVED":
                if (!trialActive || capturing) return "ERROR|No pending arrival.";
                if (!polarisReceiver.trackingValid) return "ERROR|Tracking invalid. Do not move; retry.";
                lastReachedTick = steps[stepIndex].tick;
                if (steps[stepIndex].capture)
                {
                    capturing = true;
                    holdRows.Clear();
                    holdSquaredSum = 0.0;
                    holdStart = -1f;
                    lastHoldSample = -1f;
                    statusNote = "Hold still.";
                }
                else Advance();
                return Status();
            case "ABORT":
                if (trialActive) EndTrial(false, "Operator aborted.");
                return Status();
            case "FETCH":
                if (finalData == null) return "ERROR|No saved report.";
                int offset;
                if (fields.Length != 2 || !int.TryParse(fields[1], out offset) ||
                    offset < 0 || offset > finalData.Length) return "ERROR|Invalid offset.";
                int count = Math.Min(720, finalData.Length - offset);
                return "DATA|" + finalData.Length + "|" + Convert.ToBase64String(finalData, offset, count);
            default: return "ERROR|Unknown command.";
        }
    }

    private bool didNotShowTargets() { return previewMode != PreviewMode.Targets; }

    private string Status()
    {
        if (networkError != null) return "ERROR|" + networkError.Replace('|', '/');
        if (trialActive)
        {
            Step s = steps[stepIndex];
            string phase = capturing ? "HOLD" : "MOVE";
            return phase + "|" + s.cycle + "|" + (s.forward ? "OUT" : "BACK") +
                "|" + s.tick + "|" + (s.capture ? "STATIC" : "TURN") +
                "|" + (stepIndex + 1) + "/" + steps.Count + "|" +
                (polarisReceiver.trackingValid ? "TRACKING_OK" : "TRACKING_LOST") + "|" +
                statusNote;
        }
        if (finalData != null)
            return "DONE|" + session + "|" + (completed ? "COMPLETE" : "PARTIAL") + "|" +
                dynamicSamples + "|" + staticSamples + "|" + holdNumber + "|" + holdRestarts + "|" + statusNote;
        return Ready
            ? "READY|" + (confirmed ? "CONFIRMED" : "VERIFY_AXES")
            : "WAIT|Calibration, QR registration, references or unit scale not ready.";
    }

    private void BeginTrial()
    {
        steps.Clear();
        for (int c = 1; c <= Mathf.Max(1, cycles); c++)
        {
            for (int l = 0; l < 2; l++)
            {
                bool forward = l == 0;
                bool useOdd = (c % 2 == 1) == forward;
                for (int k = 1; k <= 10; k++)
                {
                    int tick = forward ? k : 11 - k;
                    bool capture = (tick % 2 == 1) == useOdd;
                    if (capture || tick == 1 || tick == 10)
                        steps.Add(new Step
                        {
                            cycle = c,
                            leg = 2 * (c - 1) + l + 1,
                            tick = tick,
                            forward = forward,
                            capture = capture
                        });
                }
            }
        }
        session = Guid.NewGuid().ToString("N");
        csv.Clear();
        csv.AppendLine("session,cycle,leg,direction,phase,tick,pose_version,time_s,tip_x_mm,tip_y_mm,tip_z_mm,target_x_mm,target_y_mm,target_z_mm,error_mm");
        holdRows.Clear();
        stepIndex = 0; lastReachedTick = 1;
        holdNumber = dynamicSamples = staticSamples = holdRestarts = 0;
        staticSquaredSum = dynamicSquaredSum = holdSquaredSum = 0.0;
        trialActive = true; capturing = false; completed = false;
        finalData = null; savedPath = ""; statusNote = "Confirm first position.";
        startTime = Time.realtimeSinceStartup;
        lastVersion = polarisReceiver.AppliedPoseVersion;
    }

    // LateUpdate runs after the receiver's Update, using each fresh applied pose only once.
    private void LateUpdate()
    {
        RefreshBanner();
        if (!trialActive || !Ready) return;
        float now = Time.realtimeSinceStartup;
        bool tracking = polarisReceiver.trackingValid;
        ulong version = polarisReceiver.AppliedPoseVersion;
        bool fresh = tracking && version != lastVersion;
        if (fresh) lastVersion = version;

        if (capturing && (!tracking || (lastHoldSample >= 0f && now - lastHoldSample > maxHoldGapSeconds)))
        {
            if (holdStart >= 0f) holdRestarts++;
            holdRows.Clear();
            holdSquaredSum = 0.0;
            holdStart = lastHoldSample = -1f;
            statusNote = "Tracking gap: remain still; 2 s hold restarts.";
        }
        if (!fresh) return;

        Vector3 local = qrReference.InverseTransformPoint(probeTip.position) * 1000f;
        Vector3 measured = new Vector3(Vector3.Dot(local, qrRight),
            Vector3.Dot(local, qrAway), Vector3.Dot(local, qrUp));
        if (!Finite(measured)) return;
        Step s = steps[stepIndex];

        if (capturing)
        {
            if (holdStart < 0f) holdStart = now;
            lastHoldSample = now;
            Vector3 t = Target(s.tick);
            float error = Vector3.Distance(measured, t);
            holdRows.Add(Row(s, "static", version, now, measured, t, error));
            holdSquaredSum += (double)error * error;
            if (now - holdStart >= holdSeconds && holdRows.Count >= minimumHoldSamples)
            {
                foreach (string row in holdRows) csv.AppendLine(row);
                staticSamples += holdRows.Count;
                staticSquaredSum += holdSquaredSum;
                holdSquaredSum = 0.0;
                holdNumber++;
                holdRows.Clear();
                capturing = false;
                Advance();
            }
        }
        else if (lastReachedTick != s.tick)
        {
            Vector3 a = Target(1), b = Target(10), ab = b - a;
            float f = Mathf.Clamp01(Vector3.Dot(measured - a, ab) / ab.sqrMagnitude);
            Vector3 closest = a + f * ab;
            float error = Vector3.Distance(measured, closest);
            csv.AppendLine(Row(s, "transit", version, now, measured, closest, error));
            dynamicSquaredSum += (double)error * error;
            dynamicSamples++;
        }
    }

    // Take ownership of the original calibration banner only after
    // CalibrationManager has completed both calibration and QR registration.
    // No changes to CalibrationManager or the normal navigation scene.
    private void RefreshBanner()
    {
        if (calibrationManager == null || qrDetection == null ||
            !CalibrationManager.HasCalibration || !qrDetection.RegistrationCompleted)
            return;

        float now = Time.realtimeSinceStartup;
        if (now < nextBannerUpdate) return;
        nextBannerUpdate = now + 0.10f;

        if (calibrationManager.calibrationUI != null &&
            !calibrationManager.calibrationUI.activeSelf)
            calibrationManager.calibrationUI.SetActive(true);

        if (calibrationManager.startCalibrationButton != null &&
            calibrationManager.startCalibrationButton.activeSelf)
            calibrationManager.startCalibrationButton.SetActive(false);

        if (calibrationManager.statusText == null) return;
        string message;

        if (!Ready)
        {
            message = "E2E SETUP ERROR\nCHECK REFERENCES";
        }
        else if (trialActive)
        {
            Step s = steps[stepIndex];
            string leg = "CYCLE " + s.cycle + "/" + Mathf.Max(1, cycles) +
                " | " + (s.forward ? "OUT" : "BACK");
            string tick = "TICK " + s.tick;

            if (!polarisReceiver.trackingValid)
            {
                message = leg + "\n" + tick + "\nTRACKING LOST";
            }
            else if (capturing)
            {
                float remaining = holdStart < 0f ? holdSeconds :
                    Mathf.Max(0f, holdSeconds - (now - holdStart));
                string time = remaining > 0f
                    ? remaining.ToString("F1", Inv) + " s"
                    : "COLLECTING";
                message = leg + "\n" + tick + " | HOLD STILL\n" + time;
            }
            else
            {
                message = leg + "\nMOVE TO " + tick + "\nCONFIRM ON PC";
            }
        }
        else if (finalData != null)
        {
            message = completed ? "E2E COMPLETE" : "E2E PARTIAL";
            if (showFinalRmsOnBanner)
            {
                message += "\nSTATIC RMS: " + RmsLabel(staticSquaredSum, staticSamples) +
                    "\nDYNAMIC RMS: " + RmsLabel(dynamicSquaredSum, dynamicSamples);
            }
            else
            {
                message += "\n" + holdNumber + " STOPS\nRESULTS ON PC";
            }
        }
        else if (previewMode == PreviewMode.Axes)
        {
            message = "VERIFY QR AXES\nRED +X | GREEN +Y\nBLUE +Z";
        }
        else if (previewMode == PreviewMode.Targets)
        {
            message = "CHECK TARGETS\nGREEN: TICK 1\nORANGE: TICK 10";
        }
        else if (confirmed)
        {
            message = "E2E READY\nPLACE TIP AT TICK 1\nSTART ON PC";
        }
        else
        {
            message = "QR REGISTERED\nCHECK AXES ON PC";
        }

        if (calibrationManager.statusText.text != message)
            calibrationManager.statusText.text = message;
    }

    private static string RmsLabel(double squared, int count)
    {
        return count == 0 ? "N/A" :
            Math.Sqrt(squared / count).ToString("F2", Inv) + " mm";
    }

    private void Advance()
    {
        stepIndex++;
        statusNote = "";
        if (stepIndex >= steps.Count) EndTrial(true, "All scheduled stops and turns completed.");
    }

    private Vector3 Target(int tick) { return new Vector3(firstXmm + (tick - 1) * spacingMm, lineYmm, lineZmm); }
    private Vector3 LocalMetres(Vector3 cadMm)
    {
        return (qrRight * cadMm.x + qrAway * cadMm.y + qrUp * cadMm.z) * 0.001f;
    }
    private string Row(Step s, string phase, ulong version, float now, Vector3 p, Vector3 t, float error)
    {
        return string.Join(",", new string[] {
            session,s.cycle.ToString(Inv),s.leg.ToString(Inv),s.forward?"out":"back",phase,s.tick.ToString(Inv),
            version.ToString(Inv),F(now-startTime),F(p.x),F(p.y),F(p.z),F(t.x),F(t.y),F(t.z),F(error)
        });
    }
    private static string F(float x) { return x.ToString("F6", Inv); }
    private static bool Finite(Vector3 v)
    {
        return !(float.IsNaN(v.x) || float.IsNaN(v.y) || float.IsNaN(v.z) ||
            float.IsInfinity(v.x) || float.IsInfinity(v.y) || float.IsInfinity(v.z));
    }

    private void EndTrial(bool success, string note)
    {
        trialActive = false;
        capturing = false;
        holdRows.Clear(); // incomplete holds are not reported as completed static measurements
        completed = success;
        statusNote = note;
        finalData = Encoding.UTF8.GetBytes(csv.ToString());
        try
        {
            savedPath = Path.Combine(Application.persistentDataPath, "e2e_" + session + ".csv");
            File.WriteAllBytes(savedPath, finalData);
            Debug.Log("[E2E] Saved " + savedPath);
        }
        catch (Exception ex) { statusNote += " Local save failed: " + ex.Message.Replace('|', '/'); }
    }

    private static Vector3 ParseAxis(string s)
    {
        switch (s.ToUpperInvariant())
        {
            case "+X": return Vector3.right;
            case "-X": return Vector3.left;
            case "+Y": return Vector3.up;
            case "-Y": return Vector3.down;
            case "+Z": return Vector3.forward;
            case "-Z": return Vector3.back;
            default: throw new ArgumentException("Use +X -X +Y -Y +Z or -Z.");
        }
    }

    private void ShowPreview(PreviewMode mode)
    {
        ClearPreview();
        previewMode = mode;
        if (mode == PreviewMode.Axes)
        {
            CreateBall(Vector3.zero, Color.white, 0.008f);
            CreateBall(Vector3.right * 0.04f, Color.red, 0.01f);
            CreateBall(Vector3.up * 0.04f, Color.green, 0.01f);
            CreateBall(Vector3.forward * 0.04f, Color.blue, 0.01f);
        }
        else if (mode == PreviewMode.Targets)
        {
            CreateBall(Vector3.zero, Color.blue, 0.008f);
            // 5 mm above nominal contact surface only for the visual axis check.
            CreateBall(LocalMetres(Target(1) + new Vector3(0, 0, 5)), Color.green, 0.01f);
            CreateBall(LocalMetres(Target(10) + new Vector3(0, 0, 5)), new Color(1f, 0.5f, 0f), 0.01f);
        }
    }
    private void CreateBall(Vector3 localPosition, Color color, float diameter)
    {
        GameObject ball = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        ball.name = "E2E Axis Check";
        ball.transform.SetParent(qrReference, false);
        ball.transform.localPosition = localPosition;
        ball.transform.localRotation = Quaternion.identity;
        ball.transform.localScale = Vector3.one * diameter;
        Collider col = ball.GetComponent<Collider>();
        if (col != null) { col.enabled = false; Destroy(col); }
        ball.GetComponent<Renderer>().material.color = color;
        preview.Add(ball);
    }
    private void ClearPreview()
    {
        foreach (GameObject g in preview) if (g != null) Destroy(g);
        preview.Clear();
        previewMode = PreviewMode.None;
    }
    private void OnDestroy()
    {
        if (trialActive) EndTrial(false, "Scene closed.");
        ClearPreview();
        running = false;
        if (socket != null) socket.Close();
        if (listener != null && listener.IsAlive) listener.Join(200);
    }
}
