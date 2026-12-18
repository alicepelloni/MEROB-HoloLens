
#!/usr/bin/env python3
"""
polaris_sender.py - Ponte NDI Polaris -> PC -> HoloLens 2 (Unity)
================================================================

Legge le pose dei tracker Polaris e le trasmette via UDP
all'applicazione Unity su HoloLens 2.

USO CON POLARIS REALE:
    python polaris_sender.py

USO CON DATI SIMULATI:
    python polaris_sender.py --test

USO CON PORTA COM DIFFERENTE:
    python polaris_sender.py --com COM3

REQUISITI:
    pip install numpy scikit-surgerynditracker

CONVENZIONI:
    Polaris: sistema destrorso, millimetri.
    Unity: sistema sinistrorso, metri.

    La trasformazione relativa della sonda rispetto
    allo static reference frame viene calcolata in Unity:

    T_RS = inverse(T_PR) @ T_PS

    Non effettuare nuovamente le conversioni in Unity.
"""

import argparse
import json
import math
import os
import socket
import struct
import threading
import time

import numpy as np


# =============================================================================
# 1. CONFIGURAZIONE
# =============================================================================

HOLOLENS_IP = "172.20.10.13"

UNITY_PORT = 5006
PC_PORT = 5001

MAX_SEND_HZ = 60.0

TRACKER_TYPE = "polaris"

SERIAL_PORT = "COM4"

VEGA_IP = "169.254.10.10"


# File ROM dei tracker utilizzati nel progetto MEROB.
#
# Unity ID 1 = Static reference frame
# Unity ID 2 = APPLE10 probe tracker

TOOLS = [
    {
        "name": "reference",
        "rom": r"C:\Progetti\Medical Robotics\PROGETTO NOSTRO\lavoro\sroms\8700339.rom",
        "unity_id": 1
    },
    {
        "name": "stylus",
        "rom": r"C:\Progetti\Medical Robotics\PROGETTO NOSTRO\lavoro\sroms\APPLE10.rom",
        "unity_id": 2
    },
]


# Calibrazione opzionale.
# Nel nostro progetto la registrazione spaziale viene
# effettuata direttamente in Unity.
# Se il file non esiste, viene utilizzata la matrice identita'.

CALIB_FILE = "T_world_polaris.json"


# =============================================================================
# 2. COSTANTI DI PROTOCOLLO
# =============================================================================

MSG_POLARIS_TOOLS = 20

CMD_HELLO = 0x20

HEADER_FMT = ">IIIQ"     # 20 byte

TOOL_FMT = "<IIf16f"     # 76 byte

FLAG_VISIBLE = 0x1

S = np.diag([1.0, 1.0, -1.0, 1.0])


# =============================================================================
# 3. SORGENTI DI DATI
# =============================================================================

class PolarisSource:
    """
    Polaris reale tramite scikit-surgerynditracker.
    """

    def __init__(self, serial_port):

        try:
            from sksurgerynditracker.nditracker import NDITracker

        except ImportError:
            raise SystemExit(
                "Manca la libreria: "
                "pip install scikit-surgerynditracker"
            )

        for t in TOOLS:

            if not os.path.isfile(t["rom"]):

                raise SystemExit(
                    f"File .rom non trovato: {t['rom']} "
                    "(controllare TOOLS nel CONFIG)"
                )

        settings = {
            "tracker type": TRACKER_TYPE,
            "romfiles": [t["rom"] for t in TOOLS]
        }

        if TRACKER_TYPE == "vega":

            settings["ip address"] = VEGA_IP
            settings["port"] = 8765

        elif serial_port:

            settings["serial port"] = serial_port

        print(
            f"[POLARIS] connessione "
            f"({TRACKER_TYPE}, {serial_port or VEGA_IP})...",
            flush=True
        )

        self.tracker = NDITracker(settings)

        self.tracker.start_tracking()

        handles, _ = self.tracker.get_tool_descriptions()

        for t, h in zip(TOOLS, handles):

            print(
                f"[POLARIS] {t['name']:<10} "
                f"-> port handle {h} "
                f"(Unity id {t['unity_id']})",
                flush=True
            )

    def read(self):

        """
        Restituisce:
        frame_id,
        lista di matrici 4x4 e indicatori di qualita'
        nell'ordine definito in TOOLS.
        """

        _, _, frames, tracking, quality = (
            self.tracker.get_frame()
        )

        out = []

        for i in range(len(TOOLS)):

            T = (
                np.asarray(tracking[i], dtype=float)
                if i < len(tracking)
                else None
            )

            ok = (
                T is not None
                and T.shape == (4, 4)
                and np.all(np.isfinite(T))
            )

            q = (
                float(quality[i])
                if ok and math.isfinite(quality[i])
                else -1.0
            )

            out.append(
                (T if ok else None, q)
            )

        return (
            frames[0] if frames else None
        ), out

    def close(self):

        try:

            self.tracker.stop_tracking()
            self.tracker.close()

        except Exception:

            pass


# =============================================================================
# SORGENTE SIMULATA
# =============================================================================

class FakeSource:

    """
    Genera pose fittizie per verificare la comunicazione
    UDP senza utilizzare il Polaris reale.

    Reference:
        posizione fissa.

    Stylus:
        posizione fissa e rotazione attorno all'asse Y.

    Ogni 10 secondi lo stylus diventa non visibile
    per 2 secondi, per verificare la gestione
    della perdita di tracking.
    """

    def __init__(self):

        self.t0 = time.time()

        self.frame = 0

        self.period = 1.0 / 60.0

    def read(self):

        time.sleep(self.period)

        self.frame += 1

        t = time.time() - self.t0

        out = []

        for k, tool in enumerate(TOOLS):

            T = np.eye(4)

            x_mm = (
                100.0 if k % 2 == 0 else -100.0
            )

            T[:3, 3] = [
                x_mm,
                50.0 * (k // 2),
                -1000.0
            ]

            if k % 2 == 1:

                a = math.radians(45.0 * t)

                T[:3, :3] = [
                    [math.cos(a), 0, math.sin(a)],
                    [0, 1, 0],
                    [-math.sin(a), 0, math.cos(a)]
                ]

                if int(t) % 10 >= 8:

                    out.append((None, -1.0))

                    continue

            out.append((T, 0.15))

        return self.frame, out

    def close(self):

        pass


# =============================================================================
# 4. CONVERSIONI E PACCHETTI
# =============================================================================

def load_calibration():

    if not os.path.isfile(CALIB_FILE):

        print(
            f"[CAL] {CALIB_FILE} assente: "
            "pose nel sistema della camera Polaris. "
            "Allineamento effettuato in Unity.",
            flush=True
        )

        return np.eye(4)

    with open(CALIB_FILE, encoding="utf-8") as f:

        d = json.load(f)

    print(
        f"[CAL] caricata {CALIB_FILE} "
        f"(RMS {d.get('rms_mm', float('nan')):.2f} mm)",
        flush=True
    )

    return np.array(
        d["T_world_polaris"],
        dtype=float
    )


def polaris_to_unity(T_mm, T_world_polaris):

    """
    Converte una posa Polaris:
        sistema destrorso, millimetri

    in una posa Unity:
        sistema sinistrorso, metri.
    """

    T = np.array(T_mm, dtype=float)

    # Conversione millimetri -> metri.
    # Si modifica soltanto la traslazione.

    T[:3, 3] *= 1e-3

    # Conversione del sistema di coordinate.

    return S @ (T_world_polaris @ T) @ S


def pack_packet(seq, blocks):

    """
    blocks:
        lista di (tool_id, visible, error_mm, T_unity)
    """

    parts = [
        struct.pack(
            HEADER_FMT,
            MSG_POLARIS_TOOLS,
            seq & 0xFFFFFFFF,
            len(blocks),
            int(time.time() * 1e6)
        )
    ]

    for tool_id, visible, err, T in blocks:

        M = (
            np.asarray(T, dtype=float)
            if visible and T is not None
            else np.eye(4)
        )

        parts.append(
            struct.pack(
                TOOL_FMT,
                tool_id,
                FLAG_VISIBLE if visible else 0,
                err,
                *M.astype(np.float32).flatten("F")
            )
        )

    return b"".join(parts)


def unpack_packet(data):

    """
    Funzione di decodifica per eventuali test diagnostici.
    """

    msg, seq, n, t_us = struct.unpack_from(
        HEADER_FMT,
        data,
        0
    )

    off = struct.calcsize(HEADER_FMT)

    tools = []

    for _ in range(n):

        v = struct.unpack_from(
            TOOL_FMT,
            data,
            off
        )

        off += struct.calcsize(TOOL_FMT)

        tools.append({
            "id": v[0],
            "visible": bool(v[1] & FLAG_VISIBLE),
            "err_mm": v[2],
            "T": np.array(
                v[3:],
                dtype=np.float32
            ).reshape(4, 4, order="F")
        })

    return {
        "type": msg,
        "seq": seq,
        "t_us": t_us,
        "tools": tools
    }


# =============================================================================
# 5. COMUNICAZIONE UDP
# =============================================================================

# Calibration reports are independent of binary pose packets.
CALIB_REPORT_PREFIX = b"CALIB:"
QR_REPORT_PREFIX = b"QR:"


def handle_calibration_report(data):
    """Print a Unity calibration report and save terminal sessions."""
    try:
        report = json.loads(data[len(CALIB_REPORT_PREFIX):].decode("utf-8"))
        if not isinstance(report, dict):
            raise ValueError("Il report non e' un oggetto JSON")

        session = report["session"]
        kind = report["kind"]
        message = report["text"]
        csv_text = report["csv"]
        verified = report["localFrameVerified"]

        if (not isinstance(session, str) or len(session) != 32
                or any(c not in "0123456789abcdef" for c in session)):
            raise ValueError("ID sessione non valido")
        if kind not in ("started", "progress", "fre", "target", "completed", "failed"):
            raise ValueError("Tipo report non valido")
        if not isinstance(message, str) or not isinstance(csv_text, str):
            raise ValueError("Testo o CSV non valido")
        if not isinstance(verified, bool):
            raise ValueError("Flag di verifica non valido")

        print(
            f"\n[CALIBRATION {session[:8]}] {kind.upper()}\n"
            f"{message}",
            flush=True
        )

        if kind in ("completed", "failed"):
            folder = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "calibration_results"
            )
            os.makedirs(folder, exist_ok=True)
            base = os.path.join(folder, f"calibration_{session}")

            # Save the original structured report and the CSV without rounding.
            # Repeated terminal packets for the same session use the same files.
            with open(base + ".csv", "w", encoding="utf-8", newline="") as f:
                f.write(csv_text)

            with open(base + ".txt", "w", encoding="utf-8") as f:
                f.write(f"Status: {kind}\n")
                f.write(f"Session: {session}\n")
                f.write(f"Local frame verified: {verified}\n")
                f.write(message + "\n")

            with open(base + ".json", "w", encoding="utf-8") as f:
                json.dump(report, f, ensure_ascii=False, indent=2)

            print(f"[CSV SAVED] {base}.csv", flush=True)

    except Exception as e:
        # A bad report or disk error must not stop the tracking listener.
        print(f"[CALIBRATION REPORT ERROR] {e}", flush=True)


class UnityLink:

    """
    Trasmette i dati a HoloLens e riceve
    i messaggi HELLO inviati da Unity.
    """

    def __init__(self, hololens_ip):

        self.ip = hololens_ip

        self.seen = False

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        self.errors = 0

        self._stop = False

        threading.Thread(
            target=self._listen,
            daemon=True
        ).start()

    def _listen(self):

        rx = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        try:

            rx.bind(("0.0.0.0", PC_PORT))

        except OSError as e:

            print(
                f"[NET] porta {PC_PORT} occupata ({e}); "
                f"uso solo l'IP fisso {self.ip}",
                flush=True
            )

            return

        rx.settimeout(1.0)

        print(
            f"[NET] in attesa di HELLO, report di calibrazione e QR "
            f"da Unity su UDP {PC_PORT}",
            flush=True
        )

        while not self._stop:

            try:

                data, addr = rx.recvfrom(65535)

            except (socket.timeout, OSError):

                continue

            if data.startswith(CALIB_REPORT_PREFIX):
                handle_calibration_report(data)
                continue

            if data.startswith(QR_REPORT_PREFIX):
                message = data[len(QR_REPORT_PREFIX):].decode(
                    "utf-8", errors="replace"
                )
                print(f"\n[QR] {message}", flush=True)
                continue

            if (
                data
                and data[0] == CMD_HELLO
                and (
                    addr[0] != self.ip
                    or not self.seen
                )
            ):

                print(
                    f"[NET] HoloLens/Unity trovato: "
                    f"{addr[0]}",
                    flush=True
                )

                self.ip = addr[0]

                self.seen = True

    def send(self, payload):

        try:

            self.sock.sendto(
                payload,
                (self.ip, UNITY_PORT)
            )

        except OSError as e:

            self.errors += 1

            if (
                self.errors in (1, 10, 100)
                or self.errors % 1000 == 0
            ):

                print(
                    f"[NET] errore di invio "
                    f"#{self.errors}: {e}",
                    flush=True
                )

    def close(self):

        self._stop = True

        self.sock.close()


# =============================================================================
# 6. CICLO PRINCIPALE
# =============================================================================

def main():

    ap = argparse.ArgumentParser(
        description="Ponte Polaris -> HoloLens (UDP)"
    )

    ap.add_argument(
        "--test",
        action="store_true",
        help="pose finte, senza Polaris"
    )

    ap.add_argument(
        "--hololens-ip",
        default=HOLOLENS_IP
    )

    ap.add_argument(
        "--com",
        default=SERIAL_PORT,
        help="porta seriale del Polaris, es. COM4"
    )

    args = ap.parse_args()

    T_world_polaris = (
        np.eye(4)
        if args.test
        else load_calibration()
    )

    source = (
        FakeSource()
        if args.test
        else PolarisSource(args.com)
    )

    link = UnityLink(args.hololens_ip)

    seq = 0

    last_frame = None

    n_sent = 0

    t_log = time.time()

    t_last_send = 0.0

    print(
        f"[RUN] invio a "
        f"{link.ip}:{UNITY_PORT} "
        "- Ctrl+C per fermare",
        flush=True
    )

    try:

        while True:

            try:

                frame_id, poses = source.read()

            except Exception as e:

                print(
                    f"[POLARIS] errore di lettura: {e}",
                    flush=True
                )

                time.sleep(0.1)

                continue

            if (
                frame_id is not None
                and frame_id == last_frame
            ):

                time.sleep(0.001)

                continue

            if (
                time.time() - t_last_send
                < 1.0 / MAX_SEND_HZ
            ):

                continue

            last_frame = frame_id

            t_last_send = time.time()

            blocks = []

            for tool, (T_mm, err) in zip(TOOLS, poses):

                if T_mm is None:

                    blocks.append((
                        tool["unity_id"],
                        False,
                        -1.0,
                        None
                    ))

                else:

                    blocks.append((
                        tool["unity_id"],
                        True,
                        err,
                        polaris_to_unity(
                            T_mm,
                            T_world_polaris
                        )
                    ))

            seq += 1

            link.send(
                pack_packet(seq, blocks)
            )

            n_sent += 1

            if time.time() - t_log >= 2.0:

                desc = []

                for tool, (T_mm, err) in zip(TOOLS, poses):

                    if T_mm is None:

                        desc.append(
                            f"{tool['name']}=NON VISIBILE"
                        )

                    else:

                        p = T_mm[:3, 3]

                        desc.append(
                            f"{tool['name']}="
                            f"({p[0]:.0f},"
                            f"{p[1]:.0f},"
                            f"{p[2]:.0f}) mm "
                            f"err {err:.2f}"
                        )

                print(
                    f"[RUN] "
                    f"{n_sent / (time.time() - t_log):5.1f} "
                    f"pkt/s -> "
                    f"{link.ip}:{UNITY_PORT} "
                    f"{'(Unity OK)' if link.seen else '(nessun HELLO)'}"
                    " | " + " | ".join(desc),
                    flush=True
                )

                n_sent = 0

                t_log = time.time()

    except KeyboardInterrupt:

        print("\n[RUN] stop", flush=True)

    finally:

        source.close()

        link.close()


if __name__ == "__main__":

    main()
