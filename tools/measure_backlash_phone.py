"""Measure per-axis linkage backlash, true level trim and tilt gain with a phone.

The phone lies on the plate running phyphox "Acceleration with g" with Remote Access
enabled. The script commands slow 0.1 deg staircases (up, down, up) on each axis
through the ESP32, reads the plate tilt from the phone accelerometer over Wi-Fi, and
prints the values to put in config/system_config.json:

  backlash_roll_deg / backlash_pitch_deg : width of the hysteresis loop in COMMAND
      degrees (BacklashCompensator adds +/- b/2, so b is the full loop width)
  roll_trim_deg / pitch_trim_deg         : command at the CENTER of the play band where
      the plate is level w.r.t. gravity (phone bias removed by a 180 deg flip)
  gain                                   : real plate degrees per commanded degree

No ball on the plate. Nothing is written to the config: read the summary.

Usage:
    python tools/measure_backlash_phone.py --phone http://192.168.1.23:8080
    python tools/measure_backlash_phone.py --selftest      # no hardware, no phone
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

AXES = ("roll", "pitch")


# --------------------------------------------------------------------------- phone
class Phone:
    """phyphox remote interface (https://phyphox.org/docs/remote-interface/)."""

    def __init__(self, base_url: str) -> None:
        self.base = base_url.rstrip("/")

    def _get(self, query: str) -> dict:
        last_err: Exception | None = None
        for attempt in range(5):
            try:
                with urllib.request.urlopen(f"{self.base}/{query}", timeout=3.0) as r:
                    return json.load(r)
            except (TimeoutError, urllib.error.URLError, OSError) as exc:
                last_err = exc
                time.sleep(0.15 * (attempt + 1))
        raise RuntimeError(f"phyphox request failed after 5 attempts ({query}): {last_err}") from last_err

    def start(self) -> None:
        self._get("control?cmd=clear")
        if not self._get("control?cmd=start").get("result"):
            raise RuntimeError("phyphox refused to start: open 'Acceleration with g'.")
        time.sleep(0.5)

    def now(self) -> float:
        buf = self._get("get?acc_time")["buffer"]["acc_time"]["buffer"]
        if not buf or buf[-1] is None:
            raise RuntimeError("No phone data: is 'Acceleration with g' running?")
        return float(buf[-1])

    def tilt_since(self, t0: float) -> np.ndarray:
        """Mean tilt (deg) about phone x and y axes of all samples after t0."""
        q = "get?" + "&".join(f"{k}={t0}%7Cacc_time" for k in ("accX", "accY", "accZ"))
        b = self._get(q)["buffer"]
        ax, ay, az = (np.array([v for v in b[k]["buffer"] if v is not None], float) for k in ("accX", "accY", "accZ"))
        n = min(len(ax), len(ay), len(az))
        if n < 3:
            raise RuntimeError("Too few phone samples: check Wi-Fi / phyphox.")
        ax, ay, az = ax[:n].mean(), ay[:n].mean(), abs(az[:n].mean())
        return np.degrees([math.atan2(ax, az), math.atan2(ay, az)])


# --------------------------------------------------------------------------- analysis
def first_crossing(cmd: np.ndarray, phi: np.ndarray, level: float, rising: bool) -> float:
    """Command at which a branch first crosses `level` (linear interpolation)."""
    d = phi - level if rising else level - phi
    idx = np.nonzero((d[:-1] < 0) & (d[1:] >= 0))[0]
    if len(idx) == 0:
        return math.nan
    i = idx[0]
    return float(cmd[i] + (cmd[i + 1] - cmd[i]) * (-d[i]) / (d[i + 1] - d[i]))


def analyze_axis(rows: list[dict], bias: np.ndarray | None) -> dict:
    """rows: dicts with branch ('up'|'down'), cmd, phx, phy for ONE swept axis."""
    up = [r for r in rows if r["branch"] == "up"]
    down = [r for r in rows if r["branch"] == "down"]
    # phone axis that follows this plate axis, and its sign
    c_all = np.array([r["cmd"] for r in rows])
    ph_all = np.array([[r["phx"], r["phy"]] for r in rows])
    k = int(np.argmax(np.ptp(ph_all, axis=0)))
    sign = 1.0 if np.corrcoef(c_all, ph_all[:, k])[0, 1] >= 0 else -1.0
    off = 0.0 if bias is None else float(bias[k])

    def branch(rs: list[dict]) -> tuple[np.ndarray, np.ndarray]:
        ph = np.array([(r["phx"], r["phy"])[k] for r in rs])
        return np.array([r["cmd"] for r in rs]), sign * (ph - off)

    cu, pu = branch(up[-len(down):])  # last up branch: starts right after the down branch
    cd, pd = branch(down)
    lo, hi = max(pu.min(), pd.min()), min(pu.max(), pd.max())
    margin = 0.2 * (hi - lo)
    levels = np.linspace(lo + margin, hi - margin, 15)
    widths = [first_crossing(cu, pu, L, True) - first_crossing(cd, pd, L, False) for L in levels]
    widths = [w for w in widths if math.isfinite(w)]
    b = float(np.median(widths)) if widths else math.nan
    # tilt gain on the engaged part of the up branch
    sel = (pu > lo + margin) & (pu < hi - margin)
    gain = float(np.polyfit(cu[sel], pu[sel], 1)[0]) if sel.sum() >= 3 else math.nan
    # stick-slip: largest single-step jump vs a smooth step of gain*0.1
    steps = np.abs(np.diff(pu[sel])) if sel.sum() >= 3 else np.array([math.nan])
    trim = math.nan
    if bias is not None:
        c0u, c0d = first_crossing(cu, pu, 0.0, True), first_crossing(cd, pd, 0.0, False)
        trim = 0.5 * (c0u + c0d)
    return {"backlash": b, "trim": trim, "gain": gain, "max_step": float(np.max(steps)),
            "phone_axis": "xy"[k], "sign": sign}


# --------------------------------------------------------------------------- bench run
def staircase(center: float, span: float, step: float) -> list[tuple[str, float]]:
    n = int(round(span / step))
    up = [center + i * step for i in range(-n, n + 1)]
    return [("up", c) for c in up] + [("down", c) for c in up[::-1]] + [("up", c) for c in up]


def run_bench(args: argparse.Namespace) -> int:
    from src.actuator import EnricoESP32Actuator
    from src.config import SystemConfig

    cfg = SystemConfig.load(args.config)
    trim = {"roll": cfg.control.roll_trim_deg, "pitch": cfg.control.pitch_trim_deg}
    lim = cfg.control.tilt_max_deg
    if max(abs(t) for t in trim.values()) + args.span > lim:
        raise SystemExit(f"trim + span exceeds tilt_max_deg={lim}: lower --span")

    phone = Phone(args.phone)
    phone.start()
    act = EnricoESP32Actuator(port=args.port or cfg.actuator.port, baud=cfg.actuator.baud)
    act.connect()
    if not act.tilt_mode_ready:
        print("[SAFE GUARD] firmware reports tarato=0 or ik_ok=0: no movement.")
        act.close()
        return 1

    cmd = dict(trim)
    cmd_lock = threading.Lock()
    stop_keepalive = threading.Event()
    keepalive_thread: threading.Thread | None = None

    def _keepalive_loop() -> None:
        while not stop_keepalive.wait(0.05):
            with cmd_lock:
                act.send_tilt(cmd["roll"], cmd["pitch"])

    def set_cmd(**updates: float) -> None:
        with cmd_lock:
            cmd.update(updates)
            act.send_tilt(cmd["roll"], cmd["pitch"])

    def hold(seconds: float) -> None:  # keepalive thread refreshes T every 50 ms even across slow Wi-Fi calls
        time.sleep(seconds)

    def measure() -> np.ndarray:
        hold(args.settle)
        t0 = phone.now()
        hold(args.sample)
        return phone.tilt_since(t0)

    def approach_trim() -> None:  # always from below, so both flip readings sit on the same side of the play
        for d in (-1.0, -0.5, 0.0):
            set_cmd(roll=trim["roll"] + d, pitch=trim["pitch"] + d)
            hold(0.6)

    rows: list[dict] = []
    try:
        if not act.enable():
            print("[ERROR] no 'OK A' from ESP32.")
            return 1
        keepalive_thread = threading.Thread(target=_keepalive_loop, daemon=True)
        keepalive_thread.start()
        approach_trim()
        a = measure()
        input("\n>>> Rotate the phone 180 deg IN PLACE (same spot, screen up), hands off, then press Enter...")
        approach_trim()
        b = measure()
        bias = (a + b) / 2.0
        print(f"[FLIP] phone bias x/y = {bias[0]:+.2f} / {bias[1]:+.2f} deg; plate tilt at old trim = {(a - b)[0] / 2:+.2f} / {(a - b)[1] / 2:+.2f} deg (phone x/y, 1st orientation)")
        input(">>> Rotate the phone back to its first orientation, hands off, then press Enter...")

        for axis in AXES if args.axis == "both" else (args.axis,):
            set_cmd(**trim)
            seq = staircase(trim[axis], args.span, args.step)
            print(f"[{axis.upper()}] {len(seq)} steps, ~{len(seq) * (args.settle + args.sample + 0.1):.0f} s")
            set_cmd(**{axis: seq[0][1] - 0.5})  # pre-load the play from below
            hold(0.8)
            for i, (br, c) in enumerate(seq):
                set_cmd(**{axis: c})
                ph = measure()
                rows.append({"axis": axis, "branch": br, "cmd": c, "phx": float(ph[0]), "phy": float(ph[1])})
                if i % 10 == 0:
                    print(f"  {br:4s} cmd={c:+.2f}  phone x/y={ph[0]:+.2f}/{ph[1]:+.2f}")
            set_cmd(**trim)
            hold(0.8)
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] stopping PWM.")
    finally:
        stop_keepalive.set()
        if keepalive_thread is not None:
            keepalive_thread.join(timeout=1.0)
        act.stop()
        act.close()

    out = ROOT / "logs" / f"backlash_phone_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    out.parent.mkdir(exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["axis", "branch", "cmd", "phx", "phy"])
        w.writeheader()
        w.writerows(rows)
    print(f"[SAVED] {out}")
    report(rows, bias, trim, out.with_suffix(".png"))
    return 0


def report(rows: list[dict], bias: np.ndarray | None, old_trim: dict, png: Path | None) -> dict:
    res = {}
    for axis in AXES:
        rs = [r for r in rows if r["axis"] == axis]
        if len(rs) >= 10:
            res[axis] = analyze_axis(rs, bias)
    print("\n================ RESULT (copy this to Claude) ================")
    for axis, r in res.items():
        print(f"{axis:5s}: backlash_{axis}_deg = {r['backlash']:.2f}   {axis}_trim_deg = {r['trim']:+.2f} (old {old_trim[axis]:+.2f})"
              f"   gain = {r['gain']:.2f}   max stick-slip step = {r['max_step']:.2f} deg   (phone {r['phone_axis']}, sign {r['sign']:+.0f})")
    print("==============================================================")
    if png is not None and res:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, len(res), figsize=(6 * len(res), 4.5), squeeze=False)
        for ax, (axis, r) in zip(axs[0], res.items()):
            k = "xy".index(r["phone_axis"])
            for br, col in (("up", "tab:blue"), ("down", "tab:red")):
                rs = [x for x in rows if x["axis"] == axis and x["branch"] == br]
                ax.plot([x["cmd"] for x in rs], [r["sign"] * ((x["phx"], x["phy"])[k] - (0 if bias is None else bias[k])) for x in rs], ".-", color=col, label=br)
            ax.set(title=f"{axis}: b={r['backlash']:.2f} deg, trim={r['trim']:+.2f}", xlabel="command [deg]", ylabel="plate tilt from phone [deg]")
            ax.grid(True)
            ax.legend()
        fig.tight_layout()
        fig.savefig(png, dpi=120)
        print(f"[SAVED] {png}")
    return res


# --------------------------------------------------------------------------- self-check
def selftest() -> int:
    """Synthetic plate with known play, gain, level and phone bias: analysis must recover them."""
    rng = np.random.default_rng(0)
    truth = {"roll": (0.8, 0.95, 1.70), "pitch": (0.5, 1.05, 0.30)}  # backlash, gain, level command
    bias = np.array([0.4, -0.7])
    rows = []
    for k, axis in enumerate(AXES):
        b, g, lev = truth[axis]
        seq = staircase(lev + 0.1, 2.5, 0.1)
        p = seq[0][1] - 0.5 + b / 2  # play pre-loaded from below
        for br, c in seq:
            p = min(max(p, c - b / 2), c + b / 2)  # play operator
            phi = g * (p - lev) + bias[k] + rng.normal(0, 0.02)
            ph = [rng.normal(bias[0], 0.02), rng.normal(bias[1], 0.02)]
            ph[k] = phi
            rows.append({"axis": axis, "branch": br, "cmd": c, "phx": ph[0], "phy": ph[1]})
    res = report(rows, bias, {"roll": 0.0, "pitch": 0.0}, None)
    for axis, (b, g, lev) in truth.items():
        r = res[axis]
        assert abs(r["backlash"] - b) < 0.08, (axis, r)
        assert abs(r["gain"] - g) < 0.05, (axis, r)
        assert abs(r["trim"] - lev) < 0.08, (axis, r)
    print("SELFTEST PASSED.")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Phone-based backlash / trim / gain measurement")
    ap.add_argument("--phone", help="phyphox remote URL, e.g. http://192.168.1.23:8080")
    ap.add_argument("--port", default=None, help="ESP32 port (default: config actuator.port)")
    ap.add_argument("--config", default=str(ROOT / "config" / "system_config.json"))
    ap.add_argument("--axis", choices=("both", "roll", "pitch"), default="both")
    ap.add_argument("--span", type=float, default=2.0, help="sweep +/- span around trim (deg)")
    ap.add_argument("--step", type=float, default=0.1, help="staircase step (deg)")
    ap.add_argument("--settle", type=float, default=0.5, help="wait after each step (s)")
    ap.add_argument("--sample", type=float, default=0.4, help="phone averaging window (s)")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not args.phone:
        ap.error("--phone is required (or use --selftest)")
    return run_bench(args)


if __name__ == "__main__":
    sys.exit(main())
