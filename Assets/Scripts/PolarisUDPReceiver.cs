
using System;
using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using UnityEngine;

public class PolarisUDPReceiver : MonoBehaviour
{
    [Header("Rete")]
    public int port = 5006;
    public string pcIp = "192.168.0.237";
    public int pcPort = 5001;

    [Header("Polaris Tools")]
    public int referenceHandle = 1;
    public int probeHandle = 2;

    [Header("Pose relativa R -> S")]
    public Transform trackedObject;
    public bool trackingValid = false;
    public float timeoutSeconds = 0.35f;
    public bool logEveryPose = false;

    [Header("Diagnostica")]
    public bool referenceVisible;
    public bool probeVisible;
    public float packetsPerSecond;
    public bool logNetworkStatus = true;

    private const int HeaderSize = 20;
    private const int BlockSize = 76;
    private const uint MessageType = 20;
    private const byte HelloCommand = 0x20;

    private UdpClient receiver;
    private UdpClient sender;
    private Thread receiveThread;
    private volatile bool running;

    private float lastPacketTime = -999f;
    private float nextHelloTime;
    private float nextReportTime;
    private float lastReportTime;

    private int receivedPackets;

    private readonly ConcurrentQueue<FramePacket> pending =
        new ConcurrentQueue<FramePacket>();

    private readonly ConcurrentQueue<string> networkErrors =
        new ConcurrentQueue<string>();

    private struct FramePacket
    {
        public bool hasReference;
        public bool hasProbe;
        public bool referenceValid;
        public bool probeValid;

        public Matrix4x4 referenceMatrix;
        public Matrix4x4 probeMatrix;
    }

    private void Start()
    {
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
                "[Polaris UDP] Listening on port " + port
            );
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

                if (TryParsePacket(data, out FramePacket packet))
                {
                    pending.Enqueue(packet);
                    Interlocked.Increment(ref receivedPackets);
                }
            }
            catch (SocketException ex)
            {
                if (!running)
                    break;

                if (ex.SocketErrorCode == SocketError.TimedOut)
                    continue;

                networkErrors.Enqueue(ex.Message);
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
        out FramePacket packet)
    {
        packet = new FramePacket();

        if (data == null || data.Length < HeaderSize)
            return false;

        uint messageType = ReadUInt32BE(data, 0);

        if (messageType != MessageType)
            return false;

        uint nTools = ReadUInt32BE(data, 8);

        if (nTools > 64 ||
            data.Length < HeaderSize + (int)nTools * BlockSize)
            return false;

        for (int i = 0; i < (int)nTools; i++)
        {
            int offset = HeaderSize + i * BlockSize;

            int id = unchecked((int)ReadUInt32LE(data, offset));
            uint flags = ReadUInt32LE(data, offset + 4);

            if (id != referenceHandle && id != probeHandle)
                continue;

            bool visible = (flags & 1u) != 0;

            Matrix4x4 matrix = Matrix4x4.identity;

            int matrixOffset = offset + 12;

            for (int c = 0; c < 4; c++)
            {
                int o = matrixOffset + c * 16;

                matrix.SetColumn(c, new Vector4(
                    ReadFloatLE(data, o),
                    ReadFloatLE(data, o + 4),
                    ReadFloatLE(data, o + 8),
                    ReadFloatLE(data, o + 12)
                ));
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
        SendHello();

        while (networkErrors.TryDequeue(out string error))
        {
            Debug.LogWarning(
                "[Polaris UDP] Network error: " + error
            );
        }

        FramePacket latest = new FramePacket();
        bool gotPacket = false;

        // Keep only the newest received frame.
        while (pending.TryDequeue(out FramePacket packet))
        {
            latest = packet;
            gotPacket = true;
        }

        if (gotPacket)
        {
            lastPacketTime = Time.realtimeSinceStartup;

            referenceVisible =
                latest.hasReference && latest.referenceValid;

            probeVisible =
                latest.hasProbe && latest.probeValid;

            bool wasValid = trackingValid;

            trackingValid = false;

            if (referenceVisible && probeVisible)
            {
                // Both matrices are expressed in the
                // same Polaris coordinate system.
                //
                // T_RS = inverse(T_CR) * T_CS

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
                        // Preserve the existing MEROB
                        // local transformation logic.

                        trackedObject.localPosition =
                            relativePosition;

                        trackedObject.localRotation =
                            relativeRotation;
                    }

                    if (logEveryPose)
                    {
                        Debug.Log(
                            "[Polaris UDP] T_RS position: " +
                            relativePosition.ToString("F4")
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
                    "[Polaris UDP] Tracking lost - " +
                    "Reference: " + referenceVisible +
                    ", Probe: " + probeVisible
                );
            }
        }

        // If packets stop, invalidate the tracking.
        if (trackingValid &&
            Time.realtimeSinceStartup - lastPacketTime >
            timeoutSeconds)
        {
            trackingValid = false;
            referenceVisible = false;
            probeVisible = false;

            Debug.LogWarning(
                "[Polaris UDP] No packets - tracking stale"
            );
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
            return false;

        if (up.sqrMagnitude < 1e-6f ||
            forward.sqrMagnitude < 1e-6f ||
            Vector3.Cross(up, forward).sqrMagnitude < 1e-6f)
            return false;

        rotation = Quaternion.LookRotation(forward, up);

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
            return;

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
        }
        catch (Exception ex)
        {
            Debug.LogWarning(
                "[Polaris UDP] HELLO failed: " + ex.Message
            );
        }
    }

    // ==================================================
    // DIAGNOSTICS
    // ==================================================

    private void UpdateDiagnostics()
    {
        if (Time.unscaledTime < nextReportTime)
            return;

        float duration = Mathf.Max(
            Time.unscaledTime - lastReportTime,
            0.001f
        );

        int count = Interlocked.Exchange(
            ref receivedPackets, 0
        );

        packetsPerSecond = count / duration;

        if (logNetworkStatus)
        {
            Debug.Log(
                "[Polaris UDP] " +
                packetsPerSecond.ToString("F1") +
                " packets/s | Reference: " +
                referenceVisible +
                " | Probe: " +
                probeVisible +
                " | Tracking: " +
                trackingValid
            );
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
            return BitConverter.ToSingle(d, o);

        byte[] bytes = {
            d[o + 3], d[o + 2], d[o + 1], d[o]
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
    }
}
