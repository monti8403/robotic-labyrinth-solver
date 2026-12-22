"""Total command-to-vision delay test (tilt step -> first camera frame showing platform motion).

Measures, per trial, the time between writing a `T` tilt-step command to the ESP32 and the
arrival on the PC of the first webcam frame in which a user-selected ROI on the platform edge
changes beyond its measured noise. The delay includes serial + ESP32 + PWM period + servo +
mechanics + camera exposure/readout + USB/driver. It does NOT separate camera from servo latency.

Bench usage (ball REMOVED from the plate, SW1 closed):
    python tools/test_step_latency.py --port COM7 --camera 1

Offline self-check (no camera, no ESP32):
    python tools/test_step_latency.py --selftest
"""

from __future__ import annotations

import csv
import math
import random
import sys
import tempfile
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

Roi = Tuple[int, int, int, int]  # (x, y, w, h) in raw camera pixels

CSV_COLUMNS = [
    "trial",
    "axis",
    "direction",
    "delta_deg",
    "t_cmd_s",
    "ack_rtt_ms",
    "t_frame_s",
    "delay_ms",
    "frames_after_cmd",
    "frames_skipped",
    "baseline_n",
    "noise_mean",
    "noise_std",
    "threshold",
    "peak_score",
    "detected",
    "valid",
    "note",
]

COMBOS: Tuple[Tuple[str, str], ...] = (("roll", "up"), ("roll", "down"), ("pitch", "up"), ("pitch", "down"))


# ---------------------------------------------------------------------------
# Pure functions
# ---------------------------------------------------------------------------
def _gray(img: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img


def roi_diff(frame: np.ndarray, ref: np.ndarray, roi: Roi) -> float:
    """Mean absolute grayscale difference between frame and ref inside the ROI."""
    x, y, w, h = roi
    a = _gray(frame[y : y + h, x : x + w])
    b = _gray(ref[y : y + h, x : x + w])
    return float(np.mean(cv2.absdiff(a, b)))


def motion_threshold(baseline: Sequence[float], k: float, floor: float) -> float:
    """Detection threshold = max(floor, mean + k*std) of the pre-step noise scores."""
    if len(baseline) == 0:
        return float(floor)
    arr = np.asarray(baseline, dtype=np.float64)
    return float(max(floor, arr.mean() + k * arr.std()))


@dataclass(frozen=True)
class Trial:
    axis: str  # "roll" | "pitch"
    direction: str  # "up" (+amp) | "down" (-amp), relative to trim


def build_schedule(n_per_combo: int, seed: int) -> List[Trial]:
    """n rounds; each round contains every (axis, direction) once, in a shuffled order."""
    rng = random.Random(seed)
    out: List[Trial] = []
    for _ in range(n_per_combo):
        rnd = list(COMBOS)
        rng.shuffle(rnd)
        out.extend(Trial(a, d) for a, d in rnd)
    return out


def step_target(
    trim: Tuple[float, float], trial: Trial, amp_deg: float, tilt_max: float
) -> Tuple[float, float, float]:
    """Return (roll_deg, pitch_deg, delta_deg) for a step of ±amp from trim, clamped to ±tilt_max."""
    lim = abs(tilt_max)
    sign = 1.0 if trial.direction == "up" else -1.0
    roll, pitch = trim
    i = 0 if trial.axis == "roll" else 1
    base = (roll, pitch)[i]
    tgt = max(-lim, min(lim, base + sign * abs(amp_deg)))
    if i == 0:
        roll = tgt
    else:
        pitch = tgt
    return (roll, pitch, tgt - base)


@dataclass
class TrialResult:
    trial: int
    axis: str
    direction: str
    delta_deg: float
    t_cmd_s: float
    ack_rtt_ms: float
    t_frame_s: float
    delay_ms: float
    frames_after_cmd: int
    frames_skipped: int
    baseline_n: int
    noise_mean: float
    noise_std: float
    threshold: float
    peak_score: float
    detected: int
    valid: int
    note: str


def write_csv(path: Path, results: Sequence[TrialResult]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.DictWriter(fp, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        for r in results:
            writer.writerow(asdict(r))


def summarize(results: Sequence[TrialResult]) -> str:
    lines = ["=== Step-latency summary (delay_ms = first moving frame arrival - command write) ==="]
    for axis, direction in COMBOS:
        group = [r for r in results if r.axis == axis and r.direction == direction]
        if not group:
            continue
        ok = [r.delay_ms for r in group if r.valid and r.detected]
        misses = sum(1 for r in group if r.valid and not r.detected)
        invalid = sum(1 for r in group if not r.valid)
        head = f"{axis}/{direction}: N={len(ok)} misses={misses} invalid={invalid}"
        if ok:
            arr = np.asarray(ok, dtype=np.float64)
            head += (
                f" | mean={arr.mean():.1f} std={arr.std():.1f} "
                f"p95={np.percentile(arr, 95):.1f} max={arr.max():.1f} ms"
            )
        lines.append(head)
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Hardware-agnostic trial runner
# ---------------------------------------------------------------------------
class ActuatorFault(RuntimeError):
    """The actuator stopped accepting commands (e.g. ESP32 reset -> ERR FERMO, PWM disabled)."""


PRE_TRIGGER_MEDIAN_FACTOR = 3.0
SEND_STALL_FACTOR = 2.0  # a gap between commands > factor * period invalidates the trial


def run_trial(
    cam: Any,
    act: Any,
    idx: int,
    trial: Trial,
    trim: Tuple[float, float],
    amp_deg: float,
    tilt_max: float,
    roi: Roi,
    rng: random.Random,
    k: float = 6.0,
    floor: float = 2.0,
    timeout_s: float = 1.5,
    settle_s: float = 0.5,
    hold_range_s: Tuple[float, float] = (1.0, 2.0),
    period_s: float = 0.05,
    clock: Callable[[], float] = time.perf_counter,
    sleep: Callable[[float], None] = time.sleep,
    on_frame: Optional[Callable[[np.ndarray], None]] = None,
    evidence: Optional[Dict[str, np.ndarray]] = None,
    min_baseline: int = 5,
) -> TrialResult:
    """Hold trim, step one axis, and time the first ROI change above the measured noise.

    A detection is accepted only if the next frame is also above threshold (rejects one-frame
    flashes); its time is the first frame's arrival. The trial is marked invalid (valid=0, reason in
    `note`) when the baseline is too short, something moved before the command, any frame was lost
    between the command and the detection, or the command loop stalled.
    """
    poll_s = 0.002
    last_seq = -1
    notes: List[str] = []

    def send(roll: float, pitch: float, seq: Optional[int] = None) -> None:
        act.send_tilt(roll, pitch, seq=seq)
        if not act.enabled:
            raise ActuatorFault("actuator disabled after send (ESP32 stopped or reset?)")

    def grab() -> Optional[Any]:
        nonlocal last_seq
        f = cam.get_latest(last_seq)
        if f is None:
            return None
        last_seq = f.seq
        if on_frame is not None:
            on_frame(f.frame)
        return f

    # 1) Hold at trim; collect baseline frames after the settle time.
    t0 = clock()
    hold_s = rng.uniform(*hold_range_s)
    hold_frames: List[Any] = []
    next_send = t0
    while clock() - t0 < hold_s:
        if clock() >= next_send:
            send(*trim)
            next_send = max(next_send + period_s, clock())
        f = grab()
        if f is not None and f.t_end - t0 >= settle_s:
            hold_frames.append(f)
        act.poll_ack()
        sleep(poll_s)

    ref = hold_frames[-1].frame if hold_frames else None
    baseline = [roi_diff(f.frame, ref, roi) for f in hold_frames[:-1]] if ref is not None else []
    thr = motion_threshold(baseline, k, floor)
    if ref is None:
        notes.append("no_baseline_frames")
    elif len(baseline) < min_baseline:
        notes.append("few_baseline")
    else:
        # Frame-to-frame changes during the hold: a jump well above the typical one means something
        # moved in the ROI before the command (hand, ball, platform still settling).
        consec = [roi_diff(b.frame, a.frame, roi) for a, b in zip(hold_frames, hold_frames[1:])]
        if consec and max(consec) > max(floor, PRE_TRIGGER_MEDIAN_FACTOR * float(np.median(consec))):
            notes.append("pre_trigger")

    # 2) Step command.
    roll, pitch, delta = step_target(trim, trial, amp_deg, tilt_max)
    seq = idx + 1
    prev_seq = last_seq
    t_cmd = clock()
    send(roll, pitch, seq=seq)
    last_send = t_cmd
    next_send = t_cmd + period_s

    ack_rtt = -1.0
    frames_after = 0
    skipped = 0
    max_send_gap = 0.0
    peak = 0.0
    candidate: Optional[Any] = None
    hit: Optional[Any] = None

    def resend() -> None:
        nonlocal next_send, last_send, max_send_gap
        now = clock()
        if now >= next_send:
            max_send_gap = max(max_send_gap, now - last_send)
            send(roll, pitch)
            last_send = now
            next_send = max(next_send + period_s, now)

    def poll_ack() -> None:
        nonlocal ack_rtt
        a = act.poll_ack()
        if a is not None and a.seq == seq and ack_rtt < 0.0:
            ack_rtt = float(a.rtt_ms)

    # 3) Wait for the first frame (arrived after the command) whose ROI changed beyond threshold.
    while ref is not None and clock() - t_cmd < timeout_s:
        poll_ack()
        resend()
        f = grab()
        if f is not None:
            if prev_seq >= 0:
                skipped += max(0, f.seq - prev_seq - 1)
            prev_seq = f.seq
        if f is not None and f.t_end > t_cmd:
            frames_after += 1
            score = roi_diff(f.frame, ref, roi)
            peak = max(peak, score)
            if score > thr:
                if candidate is not None:
                    hit = candidate  # confirmed by a second frame above threshold
                    break
                candidate = f
            else:
                candidate = None  # one-frame transient: keep searching
        sleep(poll_s)

    # 4) Keep the step briefly so the motion completes, still polling the ACK.
    t_hold = clock()
    while clock() - t_hold < 0.3:
        poll_ack()
        resend()
        grab()
        sleep(poll_s)

    if skipped > 0:
        notes.append("frame_drop")
    if max_send_gap > SEND_STALL_FACTOR * period_s:
        notes.append("send_stall")
    valid = 0 if notes else 1
    if hit is None and ref is not None:
        notes.append("timeout")
    if hit is not None and evidence is not None:
        evidence["ref"] = ref
        evidence["hit"] = hit.frame
    arr = np.asarray(baseline, dtype=np.float64) if baseline else np.zeros(1)
    return TrialResult(
        trial=idx,
        axis=trial.axis,
        direction=trial.direction,
        delta_deg=round(delta, 3),
        t_cmd_s=round(t_cmd, 6),
        ack_rtt_ms=round(ack_rtt, 3),
        t_frame_s=round(hit.t_end, 6) if hit is not None else -1.0,
        delay_ms=round((hit.t_end - t_cmd) * 1000.0, 3) if hit is not None else -1.0,
        frames_after_cmd=frames_after,
        frames_skipped=skipped,
        baseline_n=len(baseline),
        noise_mean=round(float(arr.mean()), 4),
        noise_std=round(float(arr.std()), 4),
        threshold=round(thr, 4),
        peak_score=round(peak, 4),
        detected=int(hit is not None),
        valid=valid,
        note=";".join(notes),
    )


# ---------------------------------------------------------------------------
# Self-tests (run with --selftest)
# ---------------------------------------------------------------------------
def _st_roi_diff_and_threshold() -> None:
    a = np.zeros((40, 40, 3), np.uint8)
    b = a.copy()
    b[10:20, 10:20] = 200
    assert roi_diff(a, a, (0, 0, 40, 40)) == 0.0
    assert roi_diff(b, a, (10, 10, 10, 10)) > 150
    assert roi_diff(b, a, (25, 25, 10, 10)) == 0.0  # change outside ROI ignored
    assert motion_threshold([], 6.0, 2.0) == 2.0
    assert abs(motion_threshold([1.0, 1.0, 1.0], 6.0, 0.5) - 1.0) < 1e-9


def _st_schedule_and_clamp() -> None:
    s = build_schedule(10, seed=1)
    assert len(s) == 40
    combos = {(t.axis, t.direction) for t in s}
    assert combos == {("roll", "up"), ("roll", "down"), ("pitch", "up"), ("pitch", "down")}
    assert all(sum(1 for t in s if (t.axis, t.direction) == c) == 10 for c in combos)
    assert step_target((2.0, -0.9), Trial("roll", "up"), 3.0, 6.0) == (5.0, -0.9, 3.0)
    r, p, d = step_target((2.0, -0.9), Trial("pitch", "down"), 3.0, 6.0)
    assert r == 2.0 and abs(p - (-3.9)) < 1e-9 and abs(d - (-3.0)) < 1e-9
    r, p, d = step_target((5.0, 0.0), Trial("roll", "up"), 3.0, 6.0)
    assert r == 6.0 and abs(d - 1.0) < 1e-9  # clamped, real delta recorded


def _st_csv_and_summary() -> None:
    def mk(i: int, delay: float, detected: int) -> TrialResult:
        return TrialResult(
            trial=i, axis="roll", direction="up", delta_deg=3.0, t_cmd_s=1.0, ack_rtt_ms=4.0,
            t_frame_s=1.1 if detected else -1.0, delay_ms=delay if detected else -1.0,
            frames_after_cmd=3, frames_skipped=0, baseline_n=10, noise_mean=0.5, noise_std=0.1, threshold=2.0,
            peak_score=5.0 if detected else 0.6, detected=detected, valid=1,
            note="" if detected else "timeout",
        )

    results = [mk(0, 100.0, 1), mk(1, 120.0, 1), mk(2, 0.0, 0)]
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "out.csv"
        write_csv(path, results)
        with path.open(newline="", encoding="utf-8") as fp:
            rows = list(csv.reader(fp))
    assert rows[0] == CSV_COLUMNS
    assert len(rows) == 4
    text = summarize(results)
    assert "roll/up" in text and "N=2" in text and "misses=1" in text


class _SimClock:
    """Simulated time source so the runner self-tests run in milliseconds of real time."""

    def __init__(self) -> None:
        self.t = 0.0

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += max(dt, 1e-4)


@dataclass
class _FakeFrame:
    seq: int
    frame: np.ndarray
    t_start: float
    t_end: float


class _FakeAct:
    """Stands in for EnricoESP32Actuator: records when the first non-trim command is sent."""

    def __init__(self, clock: _SimClock, trim: Tuple[float, float], enabled: bool = True) -> None:
        self.clock = clock
        self.trim = trim
        self.enabled = enabled
        self.t_step: float = math.inf
        self._pending: List[Tuple[int, float]] = []

    def send_tilt(self, roll_deg: float, pitch_deg: float, seq: object = None) -> None:
        if (roll_deg, pitch_deg) != self.trim and self.t_step == math.inf:
            self.t_step = self.clock.now()
        if seq is not None:
            self._pending.append((int(seq), self.clock.now()))  # type: ignore[arg-type]

    def poll_ack(self) -> object:
        from src.actuator import AckTiming

        for i, (seq, t_sent) in enumerate(self._pending):
            if self.clock.now() >= t_sent + 0.004:
                del self._pending[i]
                return AckTiming(seq=seq, board_ms=0, rtt_ms=(self.clock.now() - t_sent) * 1000.0)
        return None


class _FakeCam:
    """Synthetic camera: a vertical edge in the ROI shifts 3 px once motion has started."""

    def __init__(
        self,
        clock: _SimClock,
        motion_time: Callable[[], float],
        period: float = 0.010,
        drop: Callable[[float], bool] = lambda _t: False,
        spike: Callable[[float], bool] = lambda _t: False,
    ) -> None:
        self.clock = clock
        self.motion_time = motion_time
        self.period = period
        self.drop = drop  # frames whose t_end matches are overwritten before the runner sees them
        self.spike = spike  # frames whose t_end matches get a global +8 gray-level flash
        self._rng = np.random.default_rng(0)

    def _frame(self, moved: bool, spike: bool) -> np.ndarray:
        img = np.full((60, 60, 3), 50, np.uint8)
        img[:, (33 if moved else 30) :] = 200
        noise = self._rng.integers(-2, 3, size=img.shape) + (8 if spike else 0)
        return np.clip(img.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    def get_latest(self, last_seq: int = -1) -> object:
        k = int(math.floor(self.clock.now() / self.period + 1e-9))
        if k <= 0 or k == last_seq:
            return None
        t_end = k * self.period
        if self.drop(t_end):
            return None
        return _FakeFrame(k, self._frame(t_end >= self.motion_time(), self.spike(t_end)), t_end - self.period, t_end)


_ST_ROI: Roi = (20, 20, 20, 20)
_ST_TRIM = (2.0, -0.9)


def _make_trial_run(
    act_enabled: bool,
    motion: str,
    evidence: Optional[Dict[str, np.ndarray]] = None,
    period: float = 0.010,
    drop_after_step: Optional[Tuple[float, float]] = None,
    spike_after_step: Optional[Tuple[float, float]] = None,
    stall_after_step_s: float = 0.0,
) -> TrialResult:
    clock = _SimClock()
    act = _FakeAct(clock, _ST_TRIM, enabled=act_enabled)
    if motion == "after_cmd":
        mt = lambda: act.t_step + 0.120  # noqa: E731
    elif motion == "never":
        mt = lambda: math.inf  # noqa: E731
    else:  # "during_hold": something changes in the ROI after settle, before the command
        mt = lambda: 0.8  # noqa: E731
    def window(w: Optional[Tuple[float, float]]) -> Callable[[float], bool]:
        if w is None:
            return lambda _t: False
        return lambda t: act.t_step + w[0] <= t < act.t_step + w[1]

    cam = _FakeCam(clock, mt, period, drop=window(drop_after_step), spike=window(spike_after_step))
    stalled = {"done": False}

    def on_frame(_frame: np.ndarray) -> None:  # simulates a blocked GUI call after the step
        if stall_after_step_s > 0 and not stalled["done"] and clock.now() >= act.t_step + 0.05:
            stalled["done"] = True
            clock.sleep(stall_after_step_s)

    return run_trial(
        cam, act, 0, Trial("roll", "up"), _ST_TRIM, 3.0, 6.0, _ST_ROI, random.Random(0),
        hold_range_s=(1.0, 1.0), clock=clock.now, sleep=clock.sleep, evidence=evidence, on_frame=on_frame,
    )


def _st_run_trial_detects_known_delay() -> None:
    ev: Dict[str, np.ndarray] = {}
    res = _make_trial_run(True, "after_cmd", ev)
    assert set(ev) == {"ref", "hit"} and roi_diff(ev["hit"], ev["ref"], _ST_ROI) > res.threshold
    assert res.detected == 1 and res.valid == 1, res
    assert 120.0 <= res.delay_ms <= 130.0 + 1e-6, res.delay_ms
    assert res.ack_rtt_ms >= 0.0, res.ack_rtt_ms
    assert res.delta_deg == 3.0


def _st_run_trial_timeout_when_no_motion() -> None:
    res = _make_trial_run(True, "never")
    assert res.detected == 0 and res.note == "timeout", res


def _st_run_trial_pre_trigger_invalid() -> None:
    res = _make_trial_run(True, "during_hold")
    assert res.valid == 0 and "pre_trigger" in res.note.split(";"), res


def _st_run_trial_frame_drop_invalid() -> None:
    # The first moving frame (t_end in [t_step+120, +130) ms) is overwritten before it is read.
    res = _make_trial_run(True, "after_cmd", drop_after_step=(0.120, 0.130))
    assert res.valid == 0 and res.note == "frame_drop", res
    assert res.frames_skipped >= 1, res


def _st_run_trial_few_baseline_invalid() -> None:
    # 200 ms frame period: only ~3 frames after the 0.5 s settle in a 1.0 s hold.
    res = _make_trial_run(True, "after_cmd", period=0.200)
    assert res.valid == 0 and res.note == "few_baseline", res


def _st_run_trial_ignores_one_frame_flash() -> None:
    # A global +8 gray-level flash on the first frames after the command must not count as motion.
    res = _make_trial_run(True, "after_cmd", spike_after_step=(0.0, 0.011))
    assert res.detected == 1 and res.valid == 1, res
    assert 120.0 <= res.delay_ms <= 130.0 + 1e-6, res.delay_ms


def _st_run_trial_send_stall_invalid() -> None:
    # The loop blocks 0.3 s right after the step: commands stop and frames are lost.
    res = _make_trial_run(True, "after_cmd", stall_after_step_s=0.3)
    assert res.valid == 0 and "send_stall" in res.note, res


def _st_run_trial_actuator_fault() -> None:
    try:
        _make_trial_run(False, "after_cmd")
    except ActuatorFault:
        return
    raise AssertionError("ActuatorFault not raised when actuator is disabled")


class _FakeUI:
    """Stands in for cv2's window functions."""

    WND_PROP_VISIBLE = 4

    def __init__(self) -> None:
        self.visible = -1.0  # OpenCV reports < 1 for a window that does not exist (yet)
        self.shown = 0

    def imshow(self, _name: str, _img: np.ndarray) -> None:
        self.shown += 1
        self.visible = 1.0

    def waitKey(self, _ms: int) -> int:  # noqa: N802 - mirrors cv2 API
        return -1

    def getWindowProperty(self, _name: str, _prop: int) -> float:  # noqa: N802 - mirrors cv2 API
        return self.visible


def _st_live_window_closed_with_x_stops() -> None:
    ui = _FakeUI()
    win = LiveWindow("w", ui=ui)
    img = np.zeros((10, 10, 3), np.uint8)
    assert win.show(img, 1) == -1 and ui.shown == 1  # first show: window not open yet, no stop
    win.show(img, 1)
    ui.visible = 0.0  # operator clicks the X
    try:
        win.show(img, 1)
    except UserStop:
        assert ui.shown == 2, "window must not be re-created after the X"
        return
    raise AssertionError("closing the window with X did not raise UserStop")


def run_selftest() -> bool:
    tests = [(name, fn) for name, fn in sorted(globals().items()) if name.startswith("_st_") and callable(fn)]
    all_ok = True
    for name, fn in tests:
        try:
            fn()
            print(f"[PASS] {name}")
        except Exception as exc:  # noqa: BLE001 - report every failure
            all_ok = False
            print(f"[FAIL] {name}: {type(exc).__name__}: {exc}")
    print("SELFTEST PASSED." if all_ok else "SELFTEST FAILED.")
    return all_ok


# ---------------------------------------------------------------------------
# Bench CLI
# ---------------------------------------------------------------------------
class UserStop(Exception):
    """Raised from the live-view callback when the operator presses SPACE / q / ESC."""


WIN = "Step latency - live view (SPACE / q / X = stop PWM)"


class LiveWindow:
    """OpenCV window that raises UserStop when the operator closes it with the X button.

    cv2.imshow silently re-creates a closed window, so the visibility is checked before drawing.
    """

    def __init__(self, name: str, ui: Any = cv2) -> None:
        self.name = name
        self.ui = ui
        self._opened = False

    def show(self, img: np.ndarray, wait_ms: int) -> int:
        if self._opened:
            try:
                visible = self.ui.getWindowProperty(self.name, self.ui.WND_PROP_VISIBLE)
            except Exception:  # noqa: BLE001 - some OpenCV builds raise for a destroyed window
                visible = -1.0
            if visible < 1:
                raise UserStop()
        self.ui.imshow(self.name, img)
        self._opened = True
        return self.ui.waitKey(wait_ms)


def _draw(frame: np.ndarray, roi: Roi, text: str) -> np.ndarray:
    vis = frame.copy()
    x, y, w, h = roi
    cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 255), 2)
    cv2.putText(vis, text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
    return vis


def _save_evidence(path: Path, ev: Dict[str, np.ndarray], roi: Roi) -> None:
    x, y, w, h = roi
    before = ev["ref"][y : y + h, x : x + w]
    after = ev["hit"][y : y + h, x : x + w]
    diff = cv2.convertScaleAbs(cv2.absdiff(after, before), alpha=4.0)
    ok, buf = cv2.imencode(path.suffix or ".png", np.hstack([before, after, diff]))
    if ok:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(buf.tobytes())


def main() -> int:
    import argparse

    parser = argparse.ArgumentParser(description="Total command-to-vision delay test (tilt step)")
    parser.add_argument("--config", type=str, default=None)
    parser.add_argument("--camera", type=int, default=None)
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--baud", type=int, default=None)
    parser.add_argument("--amp-deg", type=float, default=3.0, help="Step size from trim [deg] (default 3.0)")
    parser.add_argument("--trials", type=int, default=10, help="Trials per (axis, direction) (default 10 -> 40)")
    parser.add_argument("--k", type=float, default=6.0, help="Threshold = noise mean + k*std (default 6.0)")
    parser.add_argument("--floor", type=float, default=2.0, help="Minimum threshold [gray levels] (default 2.0)")
    parser.add_argument("--timeout-s", type=float, default=1.5, help="Max wait for motion per trial (default 1.5)")
    parser.add_argument("--seed", type=int, default=None, help="Schedule/hold seed (default: time-based)")
    parser.add_argument("--selftest", action="store_true", help="Run offline self-check and exit")
    args = parser.parse_args()

    if args.selftest:
        return 0 if run_selftest() else 1

    from src.actuator import EnricoESP32Actuator
    from src.config import DEFAULT_CONFIG_PATH, SystemConfig
    from src.main import open_camera
    from src.ui_tk import ThreadedCamera

    cfg = SystemConfig.load(args.config or DEFAULT_CONFIG_PATH)
    trim = (cfg.control.roll_trim_deg, cfg.control.pitch_trim_deg)
    tilt_max = cfg.control.tilt_max_deg
    port = args.port or cfg.actuator.port
    seed = args.seed if args.seed is not None else int(time.time())
    stamp = time.strftime("%Y%m%d_%H%M%S")
    logs = ROOT / "logs"
    csv_path = logs / f"step_latency_{stamp}.csv"
    txt_path = logs / f"step_latency_{stamp}_summary.txt"
    ev_path = logs / f"step_latency_{stamp}_evidence.png"

    print(f"[INFO] trim={trim} tilt_max={tilt_max} amp={args.amp_deg} trials/combo={args.trials} seed={seed}")
    print("[INFO] REMOVE THE BALL from the platform before starting.")

    cam = ThreadedCamera(open_camera(cfg, args.camera))
    act = EnricoESP32Actuator(port=port, baud=args.baud or cfg.actuator.baud)
    results: List[TrialResult] = []
    evidence_saved = False
    try:
        first = None
        t_wait = time.perf_counter()
        while first is None and time.perf_counter() - t_wait < 5.0:
            first = cam.get_latest(-1)
            time.sleep(0.02)
        if first is None:
            print("[ERROR] No camera frame within 5 s.")
            return 1
        x, y, w, h = cv2.selectROI("Drag a box on the PLATFORM EDGE, then ENTER", first.frame, False)
        cv2.destroyWindow("Drag a box on the PLATFORM EDGE, then ENTER")
        if w <= 0 or h <= 0:
            print("[ERROR] Empty ROI.")
            return 1
        roi: Roi = (int(x), int(y), int(w), int(h))

        print(f"[INFO] Connecting to ESP32 on {port}...")
        act.connect()
        if not act.tilt_mode_ready:
            print("[SAFE GUARD] Firmware reports tarato=0 or ik_ok=0: tilt mode refused.")
            return 1

        last_seq = -1
        live = LiveWindow(WIN)
        print("[INFO] PWM OFF. Press 'r' in the live window to ARM and start, 'q' or X to quit.")
        idle = _draw(first.frame, roi, "PWM OFF - press r to arm & start")
        while True:
            f = cam.get_latest(last_seq)
            if f is not None:
                last_seq = f.seq
                idle = _draw(f.frame, roi, "PWM OFF - press r to arm & start")
            key = live.show(idle, 10) & 0xFF
            if key in (ord("q"), 27):
                return 0
            if key == ord("r"):
                break
        if not act.enable():
            print("[ERROR] Failed to enable PWM (no OK A).")
            return 1

        status = {"text": ""}

        def on_frame(frame: np.ndarray) -> None:
            k = live.show(_draw(frame, roi, status["text"]), 1) & 0xFF
            if k in (ord(" "), ord("q"), 27):
                raise UserStop()

        rng = random.Random(seed)
        schedule = build_schedule(args.trials, seed)
        for i, trial in enumerate(schedule):
            status["text"] = f"trial {i + 1}/{len(schedule)} {trial.axis}/{trial.direction}"
            ev: Dict[str, np.ndarray] = {}
            res = run_trial(
                cam, act, i, trial, trim, args.amp_deg, tilt_max, roi, rng,
                k=args.k, floor=args.floor, timeout_s=args.timeout_s, on_frame=on_frame, evidence=ev,
            )
            results.append(res)
            print(
                f"  [{i + 1:2d}/{len(schedule)}] {trial.axis:<5s} {trial.direction:<4s} "
                f"delta={res.delta_deg:+.2f} delay={res.delay_ms:7.1f} ms ack={res.ack_rtt_ms:5.1f} ms "
                f"thr={res.threshold:.2f} peak={res.peak_score:.2f} {res.note}"
            )
            if ev and not evidence_saved and res.valid:
                logs.mkdir(parents=True, exist_ok=True)
                _save_evidence(ev_path, ev, roi)
                evidence_saved = True
    except UserStop:
        print("\n[STOP] Operator stop: PWM OFF.")
    except ActuatorFault as exc:
        print(f"\n[ERROR] {exc}")
        return 1
    except KeyboardInterrupt:
        print("\n[INTERRUPTED] PWM OFF.")
    finally:
        act.stop()
        act.close()
        cam.stop_and_release()
        cv2.destroyAllWindows()
        if results:
            write_csv(csv_path, results)
            summary = summarize(results)
            print("\n" + summary)
            txt_path.write_text(
                f"seed={seed} amp_deg={args.amp_deg} trials_per_combo={args.trials} k={args.k} "
                f"floor={args.floor} timeout_s={args.timeout_s} trim={trim} tilt_max={tilt_max} port={port}\n"
                f"roi={roi}\n{summary}\n",
                encoding="utf-8",
            )
            print(f"[SAVED] {csv_path}\n[SAVED] {txt_path}" + (f"\n[SAVED] {ev_path}" if evidence_saved else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
