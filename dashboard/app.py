"""CanSat ground-station backend.

Receiver (Glyph C6) --WiFi/HTTP--> this Flask server --SSE--> browser dashboard.

Endpoints
  POST /api/telemetry   receiver posts one compact JSON packet from the CanSat
  GET  /api/commands    receiver polls for pending uplink commands (also its heartbeat)
  POST /api/command     dashboard queues a command  {"servo":0-180}, {"cal":1} (calibrate + re-arm), {"deploy":1}, {"autodeploy":0|1}, {"buzzer":0|1}, {"release":metres, 0 = open right after the drop}, {"sdclear":1}
  GET  /api/stream      Server-Sent Events: realtime telemetry + status
  GET  /api/history     recent packets
  GET  /api/status      link / counters
  GET  /api/export      download Flight_<TEAM_ID>.csv (competition format)
"""
import csv
import json
import os
import queue
import threading
import time
from collections import deque
from datetime import datetime
from math import atan2, degrees, sqrt

from flask import Flask, Response, jsonify, render_template, request, send_file

app = Flask(__name__)
app.config["TEMPLATES_AUTO_RELOAD"] = True
app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 0


@app.after_request
def no_cache(resp):
    if not request.path.startswith("/api/"):
        resp.headers["Cache-Control"] = "no-store"
    return resp

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(BASE_DIR, "logs")
os.makedirs(LOG_DIR, exist_ok=True)
LOG_FILE = os.path.join(LOG_DIR, f"raw_{datetime.now():%Y%m%d_%H%M%S}.csv")    # every field, for debugging

# ---- competition telemetry file: Flight_<TEAM_ID>.csv (IN-SPACe CanSat India 2026 table) ----
TEAM_ID = os.environ.get("TEAM_ID", "CAN7USAT_048")     # our team ID (can also be set with the TEAM_ID environment variable)
FLIGHT_NAME = f"Flight_{TEAM_ID}.csv"
FLIGHT_FILE = os.path.join(LOG_DIR, FLIGHT_NAME)
FLIGHT_HEADER = ("TEAM ID,TIME STAMPING,PACKET COUNT,ALTITUDE,PRESSURE,TEMP,VOLTAGE,GNSS TIME,GNSS LATITUDE,GNSS LONGITUDE,"
                 "GNSS ALTITUDE,GNSS SATS,ACCEL X,ACCEL Y,ACCEL Z,ROLL,PITCH,GYRO SPIN RATE,FLIGHT SOFTWARE STATE,OPTIONAL DATA,"
                 "TEMP DHT11,CURRENT MA,VERTICAL SPEED,MAX ALTITUDE,SERVO ANGLE,AUTO RELEASE,RELEASE ALTITUDE")
STATE_TEXT = {0: "IDLE", 1: "LAUNCH_DETECT", 2: "RELEASED", 3: "DEPLOY", 4: "LANDED", 5: "REARM_NEEDED"}

LINK_TIMEOUT_S = 10      # no packet for this long -> "link lost"
RX_TIMEOUT_S = 5         # receiver not polling for this long -> "receiver offline"

# compact keys sent over LoRa -> readable names
KEYMAP = {
    "n": "seq", "bt": "temp_bmp", "p": "pressure", "a": "altitude",
    "dt": "temp_dht", "h": "humidity", "mq": "mq135",
    "ax": "acc_x", "ay": "acc_y", "az": "acc_z",
    "la": "lat", "lo": "lon", "ga": "gps_alt", "s": "sats",
    "v": "bus_v", "i": "current_ma", "sv": "servo", "mx": "max_alt", "vs": "vspeed", "t": "tx_time", "gt": "gnss_time",
    "st": "state", "ad": "auto_deploy", "tg": "release_alt", "sc": "sd_clears",
}

lock = threading.Lock()
history = deque(maxlen=3000)
subscribers = set()
RETRY_S = 4              # a command is re-sent every 4 s until the CanSat reports the new value
# command key -> telemetry field that confirms it (None = no way to confirm, sent twice)
ACK_FIELD = {"sv": "servo", "ad": "auto_deploy", "tg": "release_alt", "dep": "servo", "sdc": "sd_clears", "cal": None, "bz": None}
pending = {}             # key -> {"cmd", "expect", "tries", "max", "next", "desc"}
state = {
    "cmd_failed": 0,
    "last_failed": None,
    "packets": 0,
    "lost": 0,
    "bad": 0,
    "last_seq": None,
    "last_packet_t": None,
    "last_rx_poll_t": None,
}
CSV_FIELDS = [*KEYMAP.values(), "pitch", "roll", "power_mw", "gps_fix", "ts"]
csv_started = False


def publish(event, data):
    msg = f"event: {event}\ndata: {json.dumps(data)}\n\n"
    for q in list(subscribers):
        try:
            q.put_nowait(msg)
        except queue.Full:
            pass


def build_status():
    now = time.time()
    lp, rp = state["last_packet_t"], state["last_rx_poll_t"]
    total = state["packets"] + state["lost"]
    return {
        "packets": state["packets"],
        "lost": state["lost"],
        "bad": state["bad"],
        "loss_pct": round(100 * state["lost"] / total, 1) if total else 0,
        "link_ok": lp is not None and now - lp < LINK_TIMEOUT_S,
        "rx_online": rp is not None and now - rp < RX_TIMEOUT_S,
        "last_packet_age": round(now - lp, 1) if lp else None,
        "pending_commands": len(pending),
        "cmd_failed": state["cmd_failed"],
        "last_failed": state["last_failed"],
        "server_time": int(now * 1000),
    }


def enrich(raw):
    """Rename the compact keys and add values derived only from fields that really arrived."""
    p = {name: raw[k] for k, name in KEYMAP.items() if k in raw}
    if all(k in p for k in ("acc_x", "acc_y", "acc_z")):
        ax, ay, az = p["acc_x"], p["acc_y"], p["acc_z"]
        p["pitch"] = round(degrees(atan2(-ax, sqrt(ay * ay + az * az))), 1)
        p["roll"] = round(degrees(atan2(ay, az)), 1)
    if "bus_v" in p and "current_ma" in p:
        p["power_mw"] = round(p["bus_v"] * p["current_ma"], 1)
    p["gps_fix"] = "lat" in p and "lon" in p
    p["ts"] = int(time.time() * 1000)
    return p


def fmt(p, key, dec):
    """a number with the required resolution, or an empty cell when the CanSat did not send it"""
    v = p.get(key)
    if v is None:
        return ""
    txt = f"{v:.{dec}f}"
    return txt[1:] if txt.startswith("-") and float(txt) == 0 else txt          # never "-0.0"


def flight_row(p):
    tx_time = p.get("tx_time")
    state = p.get("state")
    text = "" if state is None else ("BOOT" if tx_time is not None and tx_time < 6 else STATE_TEXT.get(state, str(state)))
    opt = []
    if p.get("humidity") is not None:
        opt.append(f"RH={p['humidity']:.0f}")
    if p.get("mq135") is not None:
        opt.append(f"AQ={p['mq135']}")
    cols = [
        TEAM_ID,
        "" if tx_time is None else str(int(tx_time)),                     # TIME STAMPING (s since power-on)
        "" if p.get("seq") is None else str(int(p["seq"])),                # PACKET COUNT
        fmt(p, "altitude", 1),                                            # ALTITUDE (m, relative to ground)
        fmt(p, "pressure", 0),                                            # PRESSURE (Pa)
        fmt(p, "temp_bmp", 1),                                            # TEMP (C)
        fmt(p, "bus_v", 2),                                               # VOLTAGE (V)
        fmt(p, "gnss_time", 0),                                           # GNSS TIME (s)
        fmt(p, "lat", 4), fmt(p, "lon", 4),                               # GNSS LATITUDE / LONGITUDE
        fmt(p, "gps_alt", 1),                                             # GNSS ALTITUDE (m)
        fmt(p, "sats", 0),                                                # GNSS SATS
        fmt(p, "acc_x", 2), fmt(p, "acc_y", 2), fmt(p, "acc_z", 2),       # ACCELEROMETER DATA (m/s2)
        fmt(p, "roll", 1), fmt(p, "pitch", 1),                            # ... roll and pitch (deg)
        "",                                                               # GYRO SPIN RATE (no mechanical gyro on this CanSat)
        text,                                                             # FLIGHT SOFTWARE STATE
        ";".join(opt),                                                    # OPTIONAL DATA
        fmt(p, "temp_dht", 1), fmt(p, "current_ma", 0), fmt(p, "vspeed", 1), fmt(p, "max_alt", 1),
        fmt(p, "servo", 0), fmt(p, "auto_deploy", 0), fmt(p, "release_alt", 0),
    ]
    return ",".join(cols)


def log_flight(p):
    new = not os.path.exists(FLIGHT_FILE) or os.path.getsize(FLIGHT_FILE) == 0
    with open(FLIGHT_FILE, "a", newline="") as f:
        if new:
            f.write(FLIGHT_HEADER + "\n")
        f.write(flight_row(p) + "\n")


def archive_flight_file():
    """keep the old file under a time-stamped name so the next flight starts a fresh Flight_<TEAM_ID>.csv"""
    if os.path.exists(FLIGHT_FILE) and os.path.getsize(FLIGHT_FILE) > 0:
        arch = os.path.join(LOG_DIR, f"Flight_{TEAM_ID}_archived_{datetime.now():%Y%m%d_%H%M%S}.csv")
        os.replace(FLIGHT_FILE, arch)
        return os.path.basename(arch)
    return None


archive_flight_file()          # every server start = a new flight file (the old one is kept, renamed)


def log_csv(p):
    global csv_started
    with open(LOG_FILE, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore", restval="")
        if not csv_started:
            w.writeheader()
            csv_started = True
        w.writerow(p)


@app.route("/")
def index():
    return render_template("index.html")


@app.post("/api/telemetry")
def telemetry():
    raw = request.get_json(silent=True)
    if not isinstance(raw, dict) or "n" not in raw:
        with lock:
            state["bad"] += 1
        return jsonify(error="invalid packet"), 400

    p = enrich(raw)
    with lock:
        seq = p["seq"]
        last = state["last_seq"]
        if last is not None:
            if seq > last + 1:
                state["lost"] += seq - last - 1
            elif seq <= last:      # CanSat rebooted
                pass
        state["last_seq"] = seq
        state["packets"] += 1
        state["last_packet_t"] = time.time()
        history.append(p)
        log_csv(p)
        log_flight(p)
        for key in list(pending):
            exp = pending[key]["expect"]
            if exp:
                got = p.get(exp[0])
                # "at least" for counters (a repeated command may count twice), exact match for everything else
                if got is not None and ((got >= exp[1]) if len(exp) > 2 else (got == exp[1])):
                    del pending[key]
        status = build_status()

    publish("telemetry", p)
    publish("status", status)
    return jsonify(ok=True)


@app.get("/api/commands")
def get_commands():
    """Receiver polls this (it is also its heartbeat). Commands stay pending and are handed out again every
    RETRY_S seconds until a telemetry packet confirms them, because a single LoRa uplink can be lost."""
    now = time.time()
    out = []
    with lock:
        state["last_rx_poll_t"] = now
        for key in list(pending):
            c = pending[key]
            if c["next"] > now:
                continue
            out.append(c["cmd"])
            c["tries"] += 1
            c["next"] = now + RETRY_S
            if c["tries"] >= c["max"]:
                if c["expect"]:                       # tried the maximum times and never confirmed
                    state["cmd_failed"] += 1
                    state["last_failed"] = c["desc"]
                del pending[key]
    return jsonify(cmds=out)


@app.post("/api/command")
def post_command():
    body = request.get_json(silent=True) or {}
    cmd = None
    if body.get("cal"):
        cmd = {"cal": 1}
    elif body.get("deploy"):
        cmd = {"dep": 1}
    elif "autodeploy" in body and body["autodeploy"] in (0, 1, True, False):
        cmd = {"ad": int(body["autodeploy"])}
    elif "buzzer" in body and body["buzzer"] in (0, 1, True, False):
        cmd = {"bz": int(body["buzzer"])}
    elif body.get("sdclear"):
        with lock:
            last = history[-1].get("sd_clears") if history else None
        if last == -1:
            return jsonify(error="the CanSat reports no SD card"), 409
        cmd = {"sdc": 1}
    elif "release" in body or "apogee" in body:
        try:
            v = float(body.get("release", body.get("apogee")))
            if v == 0 or 4 <= v <= 10000:           # barometer noise is about +-1 m, so below 4 m is not usable
                cmd = {"tg": round(v)}
        except (TypeError, ValueError):
            pass
    elif "servo" in body:
        try:
            cmd = {"sv": max(0, min(180, int(body["servo"])))}
        except (TypeError, ValueError):
            pass
    if cmd is None:
        return jsonify(error="invalid command"), 400
    key = next(iter(cmd))
    field = ACK_FIELD.get(key)
    expect = (field, 90 if key == "dep" else cmd[key]) if field else None
    if key == "sdc":                                   # confirmed when the CanSat's clear counter goes up
        with lock:
            last = history[-1].get("sd_clears") if history else None
        expect = ("sd_clears", last + 1, "ge") if last is not None else None
    with lock:
        pending[key] = {"cmd": json.dumps(cmd, separators=(",", ":")), "expect": expect, "tries": 0,
                        "max": 8 if expect else 2, "next": 0, "desc": json.dumps(cmd, separators=(",", ":"))}
    return jsonify(ok=True, queued=cmd)


@app.get("/api/status")
def status():
    with lock:
        return jsonify(build_status())


@app.get("/api/history")
def get_history():
    n = min(int(request.args.get("n", 300)), 3000)
    with lock:
        return jsonify(list(history)[-n:])


@app.get("/api/export")
def export():
    """the competition file, named Flight_<TEAM_ID>.csv"""
    if not os.path.exists(FLIGHT_FILE):
        return jsonify(error="no data yet"), 404
    with lock, open(FLIGHT_FILE, "rb") as f:                # read it fully so no file handle stays open (Windows would then block "new file")
        data = f.read()
    return Response(data, mimetype="text/csv", headers={"Content-Disposition": f'attachment; filename="{FLIGHT_NAME}"'})


@app.get("/api/export_raw")
def export_raw():
    """every field exactly as received (for debugging)"""
    if not os.path.exists(LOG_FILE):
        return jsonify(error="no data yet"), 404
    with lock, open(LOG_FILE, "rb") as f:
        data = f.read()
    return Response(data, mimetype="text/csv", headers={"Content-Disposition": f'attachment; filename="{os.path.basename(LOG_FILE)}"'})


@app.post("/api/newfile")
def newfile():
    """start a new Flight_<TEAM_ID>.csv; the current one is kept under an archived name"""
    try:
        with lock:
            arch = archive_flight_file()
    except OSError as e:                                    # the file is open in another program (for example Excel)
        return jsonify(error=f"could not archive the file: {e.strerror}. Close it in the other program and try again."), 409
    return jsonify(ok=True, archived=arch, file=FLIGHT_NAME)


@app.get("/api/stream")
def stream():
    q = queue.Queue(maxsize=200)
    subscribers.add(q)

    def gen():
        try:
            with lock:
                last = history[-1] if history else None
                st = build_status()
            yield f"event: status\ndata: {json.dumps(st)}\n\n"
            if last:
                yield f"event: telemetry\ndata: {json.dumps(last)}\n\n"
            while True:
                try:
                    yield q.get(timeout=2)
                except queue.Empty:
                    with lock:
                        st = build_status()
                    yield f"event: status\ndata: {json.dumps(st)}\n\n"
        finally:
            subscribers.discard(q)

    return Response(gen(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})


if __name__ == "__main__":
    print(f"Competition file: {FLIGHT_FILE}\nRaw log: {LOG_FILE}")
    print("Dashboard: http://localhost:5000   (receiver must use http://<this-PC-LAN-IP>:5000)")
    app.run(host="0.0.0.0", port=int(os.environ.get("PORT", 5000)), threaded=True, debug=False)
