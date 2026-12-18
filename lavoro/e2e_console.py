"""MEROB bench validation console. Run alongside the original polaris_sender.py."""
import argparse
import base64
import csv
import json
import math
import socket
import statistics
import time
import uuid
from collections import defaultdict
from pathlib import Path


class Link:
    def __init__(self, host, port):
        self.address = (socket.gethostbyname(host), port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.8)

    def call(self, cmd):
        ident = uuid.uuid4().hex
        packet = (ident + "|" + cmd).encode()
        for _ in range(5):
            self.sock.sendto(packet, self.address)
            deadline = time.monotonic() + 0.8
            while time.monotonic() < deadline:
                self.sock.settimeout(max(0.01, deadline-time.monotonic()))
                try:
                    data, addr = self.sock.recvfrom(4096)
                except socket.timeout:
                    break
                if addr != self.address:
                    continue
                text = data.decode()
                prefix, _, reply = text.partition("|")
                if prefix == ident:
                    return reply
        raise TimeoutError("Nessuna risposta dal manager Unity (UDP 5007).")

    def require(self, cmd):
        reply = self.call(cmd)
        if reply.startswith("ERROR|"):
            raise RuntimeError(reply.split("|", 1)[1])
        return reply


def stats(values):
    if not values:
        return None
    return {
        "n": len(values),
        "mean_mm": statistics.mean(values),
        "rms_mm": math.sqrt(statistics.mean(v*v for v in values)),
        "max_mm": max(values),
        "sd_mm": statistics.stdev(values) if len(values) > 1 else None,
    }


def download(link, status, axes):
    fields = status.split("|")
    _, session, outcome, dynamic, static, holds, restarts = fields[:7]
    contents = bytearray()
    while True:
        reply = link.require(f"FETCH|{len(contents)}")
        tag, total, chunk = reply.split("|", 2)
        assert tag == "DATA"
        data = base64.b64decode(chunk, validate=True)
        contents.extend(data)
        if len(contents) == int(total):
            break
        if not data or len(contents) > int(total):
            raise RuntimeError("Download incompleto: non usare i dati.")
    folder = Path(__file__).resolve().parent / "e2e_results"
    folder.mkdir(exist_ok=True)
    file = folder / f"e2e_{session}.csv"
    file.write_bytes(contents)
    with file.open(encoding="utf-8", newline="") as src:
        rows = list(csv.DictReader(src))
    dyn = [float(r["error_mm"]) for r in rows if r["phase"] == "transit"]
    sta = [float(r["error_mm"]) for r in rows if r["phase"] == "static"]
    visits = defaultdict(list)
    for r in rows:
        if r["phase"] == "static":
            visits[(r["cycle"], r["leg"], r["tick"])].append(r)
    visit_errors = []
    for group in visits.values():
        squared = 0.0
        for axis in "xyz":
            p = statistics.mean(float(r[f"tip_{axis}_mm"]) for r in group)
            t = float(group[0][f"target_{axis}_mm"])
            squared += (p-t)**2
        visit_errors.append(math.sqrt(squared))
    expected_counts = len(dyn) == int(dynamic) and len(sta) == int(static) and len(visits) == int(holds)
    visits_per_tick = {str(i): sum(1 for key in visits if int(key[2]) == i) for i in range(1,11)}
    summary = {"session": session, "status": outcome, "axes_right_away_up": axes,
               "static_holds_completed": int(holds), "hold_restarts_tracking_gap": int(restarts),
               "visits_per_tick": visits_per_tick, "csv_matches_report_counts": expected_counts,
               "static_samples": stats(sta), "static_stop_mean_positions": stats(visit_errors),
               "dynamic_transit_samples": stats(dyn)}
    if not expected_counts:
        summary["warning"] = "Mismatch counts; verify before interpreting."
    if outcome == "COMPLETE" and any(n != 5 for n in visits_per_tick.values()):
        summary["protocol_warning"] = "Not exactly 5 visits per tick; verify configured cycle count."
    (folder / f"e2e_{session}_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print("\n" + json.dumps(summary, indent=2))
    print("CSV SAVED:", file)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--hololens-ip", required=True)
    parser.add_argument("--port", type=int, default=5007)
    args = parser.parse_args()
    link = Link(args.hololens_ip, args.port)
    axes = None
    try:
        print("Esegui prima la calibrazione e la registrazione QR in HoloLens.")
        last = ""
        while True:
            status = link.require("STATUS")
            if status != last:
                print(status, flush=True)
                last = status
            if status.startswith("READY|"):
                break
            if status.startswith("DONE|"):
                download(link, status, axes)
                return
            time.sleep(1)
        print(link.require("AXES"))
        print("Sul QR: bianco=centro, rosso=+X, verde=+Y, blu=+Z.")
        print("RIGHT: verso tacca 10; AWAY: lontano dalla guida (verso il retro); UP: fuori dal piano base.")
        while True:
            # Infer only from visual marker axes, never from tracked probe positions.
            axes = input("Inserisci gli assi con segno (RIGHT AWAY UP): ").upper().split()
            if len(axes) != 3:
                print("Inserisci tre assi, es. +X -Z +Y (solo esempio, verifica fisicamente).")
                continue
            reply = link.call("SETAXES|" + "|".join(axes))
            print(reply)
            if reply.startswith("ERROR|"):
                continue
            if input("Verifica visivamente che verde=tacca 1, arancione=tacca 10, 5 mm sopra fondo. Corretti? [s/N] ").lower() == "s":
                break
            print(link.require("AXES"))
        print(link.require("CONFIRM"))
        input("Posiziona la ProbeTip alla tacca 1. Premi Invio per iniziare.")
        status = link.require("START")
        while not status.startswith("DONE|"):
            if status.startswith("MOVE|"):
                _, cycle, direction, tick, kind, progress, tracking, *_ = status.split("|")
                print(f"\nCICLO {cycle}/5 | {'ANDATA' if direction == 'OUT' else 'RITORNO'} | Tacca {tick} | {kind} | {progress}")
                input("Raggiungi la tacca reale. Premi Invio quando sei fermo nella posizione corretta.")
                reply = link.call("ARRIVED")
                if reply.startswith("ERROR|"):
                    print(reply)
                    status = link.require("STATUS")
                else:
                    status = reply
            elif status.startswith("HOLD|"):
                print("Rimani fermo fino alla prossima istruzione.", flush=True)
                last_hold = ""
                while status.startswith("HOLD|"):
                    message = "|".join(status.split("|")[6:])
                    if message != last_hold:
                        print(message, flush=True)
                        last_hold = message
                    time.sleep(0.2)
                    status = link.require("STATUS")
            else:
                raise RuntimeError(status)
        download(link, status, axes)
    except KeyboardInterrupt:
        print("\nInterruzione: scarico eventuali dati parziali.")
        try:
            status = link.require("ABORT")
            if status.startswith("DONE|"):
                download(link, status, axes)
        except Exception as exc:
            print("Download non riuscito; i dati eventualmente salvati restano su HoloLens:", exc)
    finally:
        link.sock.close()


if __name__ == "__main__":
    main()
