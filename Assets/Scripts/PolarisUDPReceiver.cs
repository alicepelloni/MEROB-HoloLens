using System;
using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using Stopwatch = System.Diagnostics.Stopwatch;
using UnityEngine;

public class PolarisUDPReceiver : MonoBehaviour
{
    [Header("Rete")]
    public int port = 5006;
    public string pcIp = "172.20.10.12";
    public int pcPort = 5001;

    [Header("Polaris Tools")]
    public int referenceHandle = 1;
    public int probeHandle = 2;

    [Header("Pose relativa R -> S")]
    public Transform trackedObject;
    public bool trackingValid = false;
    // Monotonic counter of valid poses actually applied in Update.
    public ulong AppliedPoseVersion { get; private set; }
    public float timeoutSeconds = 0.35f;
    public bool logEveryPose = false;

    [Header("Diagnostica")]
    public bool referenceVisible;
    public bool probeVisible;

    public float rawPacketsPerSecond;
    public float packetsPerSecond;
    public float rejectedPacketsPerSecond;

    public bool logNetworkStatus = true;

    [Header("Latency diagnostics (runtime)")]
    public float unityFramesPerSecond;
    public float appliedPosesPerSecond;
    public float overwrittenFramesPerSecond;
    public float outOfOrderPacketsPerSecond;
    public float lastAppliedPacketAgeMs = -1f;
    public float meanPacketAgeMs = -1f;
    public float maxPacketAgeMs = -1f;

    private const int HeaderSize = 20;
    private const int BlockSize = 76;
    private const uint MessageType = 20;
    private const byte HelloCommand = 0x20;

    private UdpClient receiver;
    private UdpClient sender;
    private Thread receiveThread;
    private volatile bool running;

    // Monotonic time on HoloLens, independent of Unity frame rate.
    private double lastPacketTime = double.NegativeInfinity;
    private static double MonotonicSeconds()
    {
        return (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
    }
    private float nextHelloTime;
    private float nextReportTime;
    private float lastReportTime;

    private int rawPackets;
    private int receivedPackets;
    private int rejectedPackets;

    private bool helloLogged = false;
    private string lastParseError = "";

    // Single-slot mailbox: newer frames overwrite unconsumed frames.
    // Keep both tool matrices in the same frame, under the same lock.
    private readonly object frameLock = new object();
    private FramePacket latestFrame;
    private bool hasLatestFrame;
    private bool haveSequence;
    private uint lastSequence;
    private double lastAcceptedTime = double.NegativeInfinity;
    private const double SequenceRestartSeconds = 1.0;

    private int overwrittenFrames;
    private int outOfOrderPackets;
    private int unityFrames;
    private int appliedPoses;
    private int ageSamples;
    private double packetAgeSumMs;
    private float packetAgeMaxMs;

    private readonly ConcurrentQueue<string> networkErrors =
        new ConcurrentQueue<string>();

    private struct FramePacket
    {
        public uint sequence;
        public double receivedAt;
        public bool hasReference;
        public bool hasProbe;

        public bool referenceValid;
        public bool probeValid;

        public Matrix4x4 referenceMatrix;
        public Matrix4x4 probeMatrix;
    }

    // ==================================================
    // INITIALIZATION
    // ==================================================

    private void Start()
    {
        trackingValid = false;
        referenceVisible = false;
        probeVisible = false;

        try
        {
            receiver = new UdpClient(port);
            receiver.Client.ReceiveTimeout = 250;

            sender = new UdpClient();

            running = true;

            receiveThread = new Thread(ReceiveLoop);
            receiveThread.IsBackground = true;
            receiveThread.Start();

            nextHelloTime = 0f;

            lastReportTime = Time.unscaledTime;
            nextReportTime = lastReportTime + 2f;

            Debug.Log(
                "[Polaris UDP] Receiver started successfully"
            );

            Debug.Log(
                "[Polaris UDP] Listening on port " + port
            );

            Debug.Log(
                "[Polaris UDP] HELLO destination: " +
                pcIp + ":" + pcPort
            );

            Debug.Log(
                "[Polaris UDP] Reference handle: " +
                referenceHandle +
                " | Probe handle: " + probeHandle
            );

            if (trackedObject == null)
            {
                Debug.LogWarning(
                    "[Polaris UDP] Tracked Object is not assigned"
                );
            }
        }
        catch (Exception ex)
        {
            running = false;

            receiver?.Close();
            sender?.Close();

            Debug.LogError(
                "[Polaris UDP] Startup failed: " + ex.Message
            );
        }
    }

    // ==================================================
    // UDP RECEIVE THREAD
    // ==================================================

    private void ReceiveLoop()
    {
        IPEndPoint remote =
            new IPEndPoint(IPAddress.Any, 0);

        while (running)
        {
            try
            {
                byte[] data = receiver.Receive(ref remote);
                double receivedAt = MonotonicSeconds();

                // Count every incoming UDP packet,
                // independently of the parsing result.
                Interlocked.Increment(ref rawPackets);

                if (TryParsePacket(
                    data,
                    out FramePacket packet,
                    out string parseError))
                {
                    packet.receivedAt = receivedAt;
                    lock (frameLock)
                    {
                        // Sequence comparison also handles uint wraparound.
                        // After a quiet interval allow a restarted sender.
                        if (haveSequence &&
                            receivedAt - lastAcceptedTime < SequenceRestartSeconds &&
                            unchecked((int)(packet.sequence - lastSequence)) <= 0)
                        {
                            Interlocked.Increment(ref outOfOrderPackets);
                            continue;
                        }

                        haveSequence = true;
                        lastSequence = packet.sequence;
                        lastAcceptedTime = receivedAt;

                        if (hasLatestFrame)
                            Interlocked.Increment(ref overwrittenFrames);

                        latestFrame = packet;
                        hasLatestFrame = true;
                        Interlocked.Increment(ref receivedPackets);
                    }
                }
                else
                {
                    Interlocked.Exchange(
                        ref lastParseError,
                        parseError
                    );

                    Interlocked.Increment(
                        ref rejectedPackets
                    );
                }
            }
            catch (SocketException ex)
            {
                if (!running)
                    break;

                if (ex.SocketErrorCode == SocketError.TimedOut)
                    continue;

                networkErrors.Enqueue(
                    ex.SocketErrorCode + ": " + ex.Message
                );

                Thread.Sleep(100);
            }
            catch (ObjectDisposedException)
            {
                break;
            }
            catch (Exception ex)
            {
                if (!running)
                    break;

                networkErrors.Enqueue(ex.Message);

                Thread.Sleep(100);
            }
        }
    }

    // ==================================================
    // PARSE BINARY PACKETS FROM PYTHON
    // ==================================================

    private bool TryParsePacket(
        byte[] data,
        out FramePacket packet,
        out string error)
    {
        packet = new FramePacket();
        error = "";

        if (data == null)
        {
            error = "Null UDP packet";
            return false;
        }

        if (data.Length < HeaderSize)
        {
            error =
                "Packet too short: " +
                data.Length + " bytes";

            return false;
        }

        uint messageType = ReadUInt32BE(data, 0);

        if (messageType != MessageType)
        {
            error =
                "Unexpected message type: " +
                messageType +
                " | Expected: " + MessageType;

            return false;
        }

        packet.sequence = ReadUInt32BE(data, 4);
        uint nTools = ReadUInt32BE(data, 8);

        if (nTools > 64)
        {
            error =
                "Invalid number of tools: " + nTools;

            return false;
        }

        int expectedSize =
            HeaderSize + (int)nTools * BlockSize;

        if (data.Length < expectedSize)
        {
            error =
                "Incomplete packet. Received: " +
                data.Length +
                " bytes | Expected at least: " +
                expectedSize;

            return false;
        }

        for (int i = 0; i < (int)nTools; i++)
        {
            int offset =
                HeaderSize + i * BlockSize;

            int id = unchecked(
                (int)ReadUInt32LE(data, offset)
            );

            uint flags =
                ReadUInt32LE(data, offset + 4);

            if (id != referenceHandle &&
                id != probeHandle)
            {
                continue;
            }

            bool visible = (flags & 1u) != 0;

            Matrix4x4 matrix = Matrix4x4.identity;

            int matrixOffset = offset + 12;

            // Read the homogeneous transformation
            // matrix in column-major order.

            for (int c = 0; c < 4; c++)
            {
                int o = matrixOffset + c * 16;

                matrix.SetColumn(
                    c,
                    new Vector4(
                        ReadFloatLE(data, o),
                        ReadFloatLE(data, o + 4),
                        ReadFloatLE(data, o + 8),
                        ReadFloatLE(data, o + 12)
                    )
                );
            }

            if (id == referenceHandle)
            {
                packet.hasReference = true;
                packet.referenceValid = visible;
                packet.referenceMatrix = matrix;
            }

            if (id == probeHandle)
            {
                packet.hasProbe = true;
                packet.probeValid = visible;
                packet.probeMatrix = matrix;
            }
        }

        return true;
    }

    // ==================================================
    // UNITY MAIN THREAD
    // ==================================================

    private void Update()
    {
        if (!running)
            return;

        unityFrames++;
        SendHello();

        while (networkErrors.TryDequeue(out string error))
        {
            Debug.LogWarning(
                "[Polaris UDP] Network error: " + error
            );
        }

        FramePacket latest = new FramePacket();
        bool gotPacket;

        // Take at most one frame per Unity Update; never drain a pose queue.
        lock (frameLock)
        {
            gotPacket = hasLatestFrame;
            if (gotPacket)
            {
                latest = latestFrame;
                hasLatestFrame = false;
            }
        }

        if (gotPacket)
        {
            lastPacketTime = latest.receivedAt;
            // Measure local receive-to-consume delay, NOT full network latency.
            float ageMs = (float)((MonotonicSeconds() - lastPacketTime) * 1000.0);
            ageSamples++;
            packetAgeSumMs += ageMs;
            packetAgeMaxMs = Mathf.Max(packetAgeMaxMs, ageMs);

            // Never apply a stale pose, even after a long Unity frame stall.
            if (ageMs > timeoutSeconds * 1000f)
                gotPacket = false;
        }

        if (gotPacket)
        {

            referenceVisible =
                latest.hasReference &&
                latest.referenceValid;

            probeVisible =
                latest.hasProbe &&
                latest.probeValid;

            bool wasValid = trackingValid;

            trackingValid = false;

            if (referenceVisible && probeVisible)
            {
                // Both matrices are expressed in the
                // same Polaris coordinate system.
                //
                // T_RS = inverse(T_PR) * T_PS
                //
                // Preserve the original MEROB
                // transformation pipeline.

                Matrix4x4 T_RS =
                    latest.referenceMatrix.inverse *
                    latest.probeMatrix;

                if (TryMatrixToPose(
                    T_RS,
                    out Vector3 relativePosition,
                    out Quaternion relativeRotation))
                {
                    trackingValid = true;

                    if (trackedObject != null)
                    {
                        trackedObject.localPosition =
                            relativePosition;

                        trackedObject.localRotation =
                            relativeRotation;

                        appliedPoses++;
                        AppliedPoseVersion++;
                        lastAppliedPacketAgeMs = (float)((MonotonicSeconds() -
                            latest.receivedAt) * 1000.0);
                    }

                    if (logEveryPose)
                    {
                        Debug.Log(
                            "[Polaris UDP] T_RS position: " +
                            relativePosition.ToString("F4") +
                            " | Rotation: " +
                            relativeRotation.eulerAngles
                                .ToString("F2")
                        );
                    }
                }
            }

            if (!wasValid && trackingValid)
            {
                Debug.Log(
                    "[Polaris UDP] Tracking restored"
                );
            }
            else if (wasValid && !trackingValid)
            {
                Debug.LogWarning(
                    "[Polaris UDP] Tracking lost" +
                    " | Reference: " + referenceVisible +
                    " | Probe: " + probeVisible
                );
            }
        }

        // Invalidate tracking when no correctly parsed
        // packets have arrived within the timeout.

        if (MonotonicSeconds() - lastPacketTime > timeoutSeconds)
        {
            if (trackingValid ||
                referenceVisible ||
                probeVisible)
            {
                Debug.LogWarning(
                    "[Polaris UDP] No recent valid packets" +
                    " - tracking stale"
                );
            }

            trackingValid = false;
            referenceVisible = false;
            probeVisible = false;
        }

        UpdateDiagnostics();
    }

    // ==================================================
    // MATRIX -> POSE
    // ==================================================

    private bool TryMatrixToPose(
        Matrix4x4 matrix,
        out Vector3 position,
        out Quaternion rotation)
    {
        position = new Vector3(
            matrix.m03,
            matrix.m13,
            matrix.m23
        );

        Vector3 up = new Vector3(
            matrix.m01,
            matrix.m11,
            matrix.m21
        );

        Vector3 forward = new Vector3(
            matrix.m02,
            matrix.m12,
            matrix.m22
        );

        rotation = Quaternion.identity;

        if (!IsFinite(position) ||
            !IsFinite(up) ||
            !IsFinite(forward))
        {
            return false;
        }

        if (up.sqrMagnitude < 1e-6f ||
            forward.sqrMagnitude < 1e-6f ||
            Vector3.Cross(up, forward).sqrMagnitude < 1e-6f)
        {
            return false;
        }

        rotation = Quaternion.LookRotation(
            forward,
            up
        );

        return true;
    }

    private static bool IsFinite(Vector3 v)
    {
        return !float.IsNaN(v.x) &&
               !float.IsNaN(v.y) &&
               !float.IsNaN(v.z) &&
               !float.IsInfinity(v.x) &&
               !float.IsInfinity(v.y) &&
               !float.IsInfinity(v.z);
    }

    // ==================================================
    // HELLO: UNITY -> PYTHON
    // ==================================================

    private void SendHello()
    {
        if (sender == null ||
            string.IsNullOrEmpty(pcIp) ||
            Time.unscaledTime < nextHelloTime)
        {
            return;
        }

        nextHelloTime = Time.unscaledTime + 1f;

        try
        {
            byte[] hello = { HelloCommand };

            sender.Send(
                hello,
                hello.Length,
                pcIp,
                pcPort
            );

            if (!helloLogged)
            {
                Debug.Log(
                    "[Polaris UDP] HELLO sent to " +
                    pcIp + ":" + pcPort +
                    " | Command: 0x20"
                );

                helloLogged = true;
            }
        }
        catch (Exception ex)
        {
            helloLogged = false;

            Debug.LogWarning(
                "[Polaris UDP] HELLO failed: " +
                ex.Message
            );
        }
    }

    // ==================================================
    // NETWORK DIAGNOSTICS
    // ==================================================

    private void UpdateDiagnostics()
    {
        if (Time.unscaledTime < nextReportTime)
            return;

        float duration = Mathf.Max(
            Time.unscaledTime - lastReportTime,
            0.001f
        );

        int rawCount = Interlocked.Exchange(
            ref rawPackets, 0
        );

        int validCount = Interlocked.Exchange(
            ref receivedPackets, 0
        );

        int rejectedCount = Interlocked.Exchange(
            ref rejectedPackets, 0
        );

        rawPacketsPerSecond = rawCount / duration;

        packetsPerSecond = validCount / duration;

        rejectedPacketsPerSecond =
            rejectedCount / duration;

        unityFramesPerSecond = unityFrames / duration;
        appliedPosesPerSecond = appliedPoses / duration;
        overwrittenFramesPerSecond = Interlocked.Exchange(ref overwrittenFrames, 0) / duration;
        outOfOrderPacketsPerSecond = Interlocked.Exchange(ref outOfOrderPackets, 0) / duration;
        meanPacketAgeMs = ageSamples > 0 ? (float)(packetAgeSumMs / ageSamples) : -1f;
        maxPacketAgeMs = ageSamples > 0 ? packetAgeMaxMs : -1f;
        unityFrames = 0;
        appliedPoses = 0;
        ageSamples = 0;
        packetAgeSumMs = 0.0;
        packetAgeMaxMs = 0f;

        if (logNetworkStatus)
        {
            Debug.Log(
                "[Polaris UDP] " +

                "RAW: " +
                rawPacketsPerSecond.ToString("F1") +
                " packets/s" +

                " | ACCEPTED: " +
                packetsPerSecond.ToString("F1") +

                " | REJECTED: " +
                rejectedPacketsPerSecond.ToString("F1") +

                " | FPS: " + unityFramesPerSecond.ToString("F1") +
                " | APPLIED/s: " + appliedPosesPerSecond.ToString("F1") +
                " | OVERWRITTEN/s: " + overwrittenFramesPerSecond.ToString("F1") +
                " | OUT OF ORDER/s: " + outOfOrderPacketsPerSecond.ToString("F1") +
                " | LOCAL AGE mean/max (ms): " + meanPacketAgeMs.ToString("F1") +
                "/" + maxPacketAgeMs.ToString("F1") +

                " | Reference: " +
                referenceVisible +

                " | Probe: " +
                probeVisible +

                " | Tracking: " +
                trackingValid
            );

            if (rawCount == 0)
            {
                Debug.LogWarning(
                    "[Polaris UDP] No UDP packets received" +
                    " on port " + port
                );
            }

            if (rejectedCount > 0)
            {
                string parseError = Interlocked.CompareExchange(
                    ref lastParseError,
                    null,
                    null
                );

                Debug.LogWarning(
                    "[Polaris UDP] Packet parsing error: " +
                    parseError
                );
            }

            if (validCount > 0 &&
                (!referenceVisible || !probeVisible))
            {
                Debug.LogWarning(
                    "[Polaris UDP] Packets received," +
                    " but one or both tracking tools" +
                    " are missing or not visible."
                );
            }
        }

        lastReportTime = Time.unscaledTime;
        nextReportTime = lastReportTime + 2f;
    }

    // ==================================================
    // BINARY DATA HELPERS
    // ==================================================

    private static uint ReadUInt32BE(byte[] d, int o)
    {
        return ((uint)d[o] << 24) |
               ((uint)d[o + 1] << 16) |
               ((uint)d[o + 2] << 8) |
               d[o + 3];
    }

    private static uint ReadUInt32LE(byte[] d, int o)
    {
        return (uint)d[o] |
               ((uint)d[o + 1] << 8) |
               ((uint)d[o + 2] << 16) |
               ((uint)d[o + 3] << 24);
    }

    private static float ReadFloatLE(byte[] d, int o)
    {
        if (BitConverter.IsLittleEndian)
        {
            return BitConverter.ToSingle(d, o);
        }

        byte[] bytes =
        {
            d[o + 3],
            d[o + 2],
            d[o + 1],
            d[o]
        };

        return BitConverter.ToSingle(bytes, 0);
    }

    // ==================================================
    // CLEANUP
    // ==================================================

    private void OnDestroy()
    {
        running = false;

        receiver?.Close();
        sender?.Close();

        if (receiveThread != null &&
            receiveThread.IsAlive)
        {
            receiveThread.Join(500);
        }

        trackingValid = false;
        referenceVisible = false;
        probeVisible = false;
    }
}
