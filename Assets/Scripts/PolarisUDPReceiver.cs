// PolarisUDPReceiver.cs
// Unity Editor (PC) first. Compatible with PolarisToUnity_UDP.cpp.
// CSV: id,valid,qw,qx,qy,qz,tx_m,ty_m,tz_m
// NOTE: C++ ALREADY converts RH -> LH and millimetres -> metres.
// Do NOT flip axes or multiply by 0.001 again in Unity.

using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

public class PolarisUDPReceiver : MonoBehaviour
{
    [Header("Rete")]
    public int port = 5005;
    public int probeHandle = 2;  // Stesso handle --probe del programma C++

    [Header("Pose relativa R -> S")]
    public Transform trackedObject;
    public bool trackingValid;
    public float timeoutSeconds = 0.35f;
    public bool logEveryPose = false;

    private UdpClient client;
    private Thread receiveThread;
    private volatile bool running;
    private float lastPacketTime = -999f;
    private readonly ConcurrentQueue<PosePacket> pending = new ConcurrentQueue<PosePacket>();

    private struct PosePacket
    {
        public int id;
        public bool valid;
        public Quaternion orientation;
        public Vector3 position;
    }

    void Start()
    {
        try
        {
            client = new UdpClient(port);
            client.Client.ReceiveTimeout = 250;
            running = true;
            receiveThread = new Thread(ReceiveLoop);
            receiveThread.IsBackground = true;
            receiveThread.Start();
            Debug.Log("[Polaris UDP] Listening on port " + port);
        }
        catch (Exception ex)
        {
            Debug.LogError("[Polaris UDP] Unable to open port " + port + ": " + ex.Message);
        }
    }

    private void ReceiveLoop()
    {
        IPEndPoint remote = new IPEndPoint(IPAddress.Any, 0);
        while (running)
        {
            try
            {
                byte[] bytes = client.Receive(ref remote);
                string[] fields = Encoding.ASCII.GetString(bytes).Trim().Split(',');
                if (fields.Length != 9) continue;

                var culture = CultureInfo.InvariantCulture;
                int id;
                int valid;
                if (!int.TryParse(fields[0], NumberStyles.Integer, culture, out id) ||
                    !int.TryParse(fields[1], NumberStyles.Integer, culture, out valid) ||
                    id != probeHandle) continue;

                PosePacket packet = new PosePacket();
                packet.id = id;
                packet.valid = valid == 1;

                if (packet.valid)
                {
                    // NDI scalar-first (w,x,y,z) -> Unity Quaternion(x,y,z,w)
                    float qw = float.Parse(fields[2], culture);
                    float qx = float.Parse(fields[3], culture);
                    float qy = float.Parse(fields[4], culture);
                    float qz = float.Parse(fields[5], culture);
                    packet.orientation = new Quaternion(qx, qy, qz, qw);
                    packet.position = new Vector3(
                        float.Parse(fields[6], culture),
                        float.Parse(fields[7], culture),
                        float.Parse(fields[8], culture)); // Gia' metri!
                }
                pending.Enqueue(packet);
            }
            catch (SocketException ex)
            {
                if (ex.SocketErrorCode != SocketError.TimedOut && running)
                    running = false;
            }
            catch (ObjectDisposedException)
            {
                break;
            }
            catch (FormatException)
            {
                // Pacchetto malformato: lo ignoriamo.
            }
            catch (OverflowException)
            {
                // Pacchetto malformato: lo ignoriamo.
            }
        }
    }

    void Update()
    {
        PosePacket latest = new PosePacket();
        bool gotPacket = false;
        while (pending.TryDequeue(out PosePacket p))
        {
            latest = p;
            gotPacket = true;
        }
        if (gotPacket)
        {
            lastPacketTime = Time.realtimeSinceStartup;
            bool wasValid = trackingValid;
            trackingValid = latest.valid;

            if (!wasValid && trackingValid)
                Debug.Log("[Polaris UDP] Tracking restored");
            else if (wasValid && !trackingValid)
                Debug.LogWarning("[Polaris UDP] Tracker missing - pose NOT updated");

            if (trackingValid && trackedObject != null)
            {
                // Il parent del GameObject rappresenta il reference frame R.
                trackedObject.localPosition = latest.position;
                trackedObject.localRotation = latest.orientation;
                if (logEveryPose)
                    Debug.Log("[Polaris UDP] T_RS in Unity: " + latest.position);
            }
        }
        if (Time.realtimeSinceStartup - lastPacketTime > timeoutSeconds && trackingValid)
        {
            trackingValid = false;
            Debug.LogWarning("[Polaris UDP] No packets recently - tracking stale");
        }
    }

    void OnDestroy()
    {
        running = false;
        if (client != null) client.Close();
        if (receiveThread != null && receiveThread.IsAlive)
            receiveThread.Join(500);
    }
}
