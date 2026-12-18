"""Static camera/phyphox comparison. No serial port. Run as python -m tools.camera_tilt."""
import argparse
import csv
import json
import time
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from src.config import SystemConfig
from src.main import open_video_source
from src.tilt import DEFAULT_TILT_CALIBRATION_PATH, MAX_HELD_OUT_ERROR_DEG, TiltEstimator, slopes
from src.vision import VisionPipeline
from tools.measure_backlash_phone import Phone

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PRESET = ROOT / "config/phone_config.json"
WINDOW = "Camera + phyphox | SW1 OFF"
POSES = ["Rest", "Top edge lower", "Bottom edge lower", "Left edge lower", "Right edge lower",
         "Top left lower", "Bottom right lower", "Rest again", "Rest, phone rotated 180 deg"]
CSV_HEADER = ["pose", "t_s", "phx", "phy"] + [p+c for p in ("tl", "tr", "br", "bl") for c in "xy"]


def selftest():
    # Project a rectangular board from a fixed off-centre pinhole through an oblique view.
    cfg = SystemConfig()
    cfg.board.board_width_mm = 212
    cfg.board.board_height_mm = 174
    view = np.array([[2.8, .1, 620], [.1, 2.7, 330], [0, -.0003, 1.]])
    w, h = cfg.board.width_mm / 2.0, cfg.board.height_mm / 2.0
    x, y = np.array([[-w, -h], [w, -h], [w, h], [-w, h]]).T

    def projection(roll, pitch):
        a, b = np.radians([roll, pitch])
        z = -x * np.sin(b) + y * np.sin(a) * np.cos(b)
        x1 = x * np.cos(b) + y * np.sin(a) * np.sin(b)
        rays = view @ np.array([x1 - 20*z/400, y*np.cos(a) + 35*z/400, 1 - z/400])
        return (rays[:2] / rays[2]).T

    level = np.array([1.2, -.8])
    frame_size = (1440, 1080)
    sensor_bias_xy = np.array([.7, -1.7])
    deltas = [(0, 0), (3, 0), (-3, 0), (0, -4), (0, 4), (2, -3), (-2, 3), (.1, -.2), (-.5, .4)]
    rows = []
    for i, delta in enumerate(deltas):
        roll, pitch = level + delta
        # The bump stays with the phone. Rotating it reverses the gravity components in its axes.
        xy = np.array([pitch, roll]) * (1 if i == 8 else -1) + sensor_bias_xy
        rows.append([i, i * 2, *xy, *projection(*delta).flat, *frame_size])

    with TemporaryDirectory() as tmp:
        csv_path, output = Path(tmp) / "poses.csv", Path(tmp) / "tilt_calibration.json"
        estimator = TiltEstimator(cfg.board, output)
        assert estimator.status(frame_size) == "No tilt calibration file"
        header = ",".join(CSV_HEADER + ["frame_width", "frame_height"])
        np.savetxt(csv_path, rows[:-1], delimiter=",", header=header, comments="")
        report(csv_path, cfg, output)
        assert not output.exists()

        bad_rows = np.array(rows)
        bad_rows[5, 2] += 1.0
        np.savetxt(csv_path, bad_rows, delimiter=",", header=header, comments="")
        report(csv_path, cfg, output)
        assert not output.exists()

        np.savetxt(csv_path, rows, delimiter=",", header=header, comments="")
        report(csv_path, cfg, output)
        estimator = TiltEstimator(cfg.board, output)
        assert estimator.status(frame_size) is None
        assert estimator.status((1920, 1080)) == "Tilt calibration requires 1440x1080"
        np.testing.assert_allclose(estimator.height, 400, atol=.5)
        np.testing.assert_allclose(estimator.offset, level, atol=.005)
        for delta in [(0, 0), (3, 0), (0, -4), (-2, 3)]:
            np.testing.assert_allclose(estimator.measure(projection(*delta)), level + delta, atol=.005)
    print("Synthetic tilt calibration OK: height, bias removal, signs and rejection gates")


def camera(cfg, camera_index):
    while True:
        try:
            cam = open_video_source(cfg, camera_index)
            try:
                ok, frame = cam.read()
                if ok and frame is not None and frame.mean() >= 1:
                    return cam
            except Exception:
                cam.release()
                raise
            cam.release()
        except (RuntimeError, OSError, cv2.error) as exc:
            print(exc, flush=True)
        print("No video. Waiting for R to retry.", flush=True)
        view = np.full((145, 760, 3), 30, np.uint8)
        for i, line in enumerate(["No video   |   SW1 OFF",
                                  "Reconnect camera USB, then press R to retry.   ESC exits."]):
            cv2.putText(view, line, (16, 50+i*46), cv2.FONT_HERSHEY_SIMPLEX, .7, (255,255,255), 1, cv2.LINE_AA)
        cv2.imshow(WINDOW, view)
        while True:
            key = cv2.waitKey(100) & 255
            if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                cv2.destroyAllWindows()
                raise SystemExit
            if key in (ord("r"), ord("R")):
                break


def capture(phone, cfg, camera_index):
    vision = VisionPipeline(cfg)
    # Preset corners can belong to another camera at the same resolution.
    vision._last_corners_px = None
    phone.now()
    path = ROOT / time.strftime("logs/camera_tilt_%Y%m%d_%H%M%S.csv")
    path.parent.mkdir(exist_ok=True)
    print("Keep the phone face up with its top toward image top until the final pose.", flush=True)
    print(path, flush=True)
    cam = camera(cfg, camera_index)
    pose = 0
    batch = []
    notice = ""
    previous_n = None
    frame_size = None
    try:
        with path.open("x", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER + ["frame_width", "frame_height"])
            start = time.monotonic()
            while pose < len(POSES):
                ok, img = cam.read()
                if not ok or img is None:
                    print("Camera stream stopped; restart calibration with a fixed camera.")
                    break
                size = (img.shape[1], img.shape[0])
                if frame_size is not None and size != frame_size:
                    print("Camera frame size changed; restart calibration with a fixed resolution.")
                    break
                frame_size = size
                img = vision.undistort(img)
                t = time.monotonic() - start
                valid, n = vision.update_dynamic_homography(img)
                if n != previous_n:
                    print(f"Fresh markers: {n}/4", flush=True)
                    previous_n = n
                if valid:
                    corners = vision._last_corners_px.copy()
                    for x, y in corners:
                        cv2.circle(img, (round(x), round(y)), 14, (0,255,0), 2)
                if not valid:
                    batch.clear()
                    notice = "Missing marker - retry"
                elif not batch and notice.startswith("Missing"):
                    notice = ""
                elif batch:
                    batch.append((t, corners))
                    if t - batch[0][0] >= 1.5:
                        angles = phone.tilt_since(t0)
                        if len(batch) >= 15 and np.isfinite(angles).all():
                            writer.writerows([pose, ts, *angles, *pts.flat, *frame_size] for ts, pts in batch)
                            f.flush()
                            print(pose, len(batch), angles, flush=True)
                            pose += 1
                            notice = "Saved"
                        else:
                            notice = "Insufficient samples - retry"
                        batch.clear()
                        continue
                view = cv2.resize(img, (896,504))
                cv2.rectangle(view, (0,0), (896,65), (30,30,30), -1)
                title = f"{pose+1}/{len(POSES)}  {POSES[pose]}   |   {n}/4 markers   |   {notice}"
                action = "Hold steady..." if batch else "SW1 OFF  |  Free play only  |  SPACE when still    ESC stop"
                for y, msg in [(25, title), (53, action)]:
                    cv2.putText(view, msg, (12,y), cv2.FONT_HERSHEY_SIMPLEX, .64, (245,245,245), 1, cv2.LINE_AA)
                cv2.imshow(WINDOW, view)
                key = cv2.waitKey(1) & 255
                if key == 27 or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key == 32 and valid and not batch:
                    t0 = phone.now()
                    batch = [(t, corners)]
                    notice = ""
    finally:
        cam.release()
        cv2.destroyAllWindows()
    return path


def report(path, cfg, output=DEFAULT_TILT_CALIBRATION_PATH):
    with path.open(newline="") as stream:
        reader = csv.reader(stream)
        header = next(reader, [])
        if header not in (CSV_HEADER, CSV_HEADER + ["frame_width", "frame_height"]):
            print("Calibration not written: unrecognized capture CSV header.")
            return
        try:
            data = np.asarray(list(reader), dtype=float)
        except ValueError:
            print("Calibration not written: invalid capture CSV data.")
            return
    if not data.size:
        print("Calibration not written: no poses captured.")
        return
    if data.shape[1] != len(header) or not np.isfinite(data).all() or not np.isin(data[:, 0], range(len(POSES))).all():
        print("Calibration not written: invalid capture CSV values.")
        return

    groups = {}
    for i in range(len(POSES)):
        group = data[data[:, 0] == i]
        if len(group):
            groups[i] = group
    if any(i not in groups for i in range(5)):
        print("Calibration not written: missing reference or fit poses.")
        return
    ref = groups[0][:, 4:12].mean(0).reshape(4, 2)
    if not cv2.isContourConvex(np.float32(ref)) or cv2.contourArea(np.float32(ref)) <= 0.0:
        print("Calibration not written: invalid reference corners.")
        return
    # Face up, top towards image top: (roll, pitch) = (-phy, -phx).
    # The 180-degree in-plane flip reverses both axes: (+phy, +phx) = tilt - bump bias.
    phone = {i: (1 if i == 8 else -1) * g[:, [3, 2]].mean(0) for i, g in groups.items()}
    raw = {i: np.array([slopes(ref, r.reshape(4, 2), cfg.board) for r in g[:, 4:12]]) for i, g in groups.items()}
    obs = {i: values.mean(0) for i, values in raw.items()}
    x = np.array([obs[i] for i in range(1, 5)])
    y = np.radians([phone[i] - phone[0] for i in range(1, 5)])
    if not all(np.isfinite(values).all() for values in obs.values()):
        print("Calibration not written: invalid projective measurement.")
        return
    if np.linalg.svd(y, compute_uv=False)[-1] < np.radians(.4) or np.linalg.matrix_rank(x) < 2:
        print("Calibration not written: too little motion for two-axis calibration.")
        return
    height = float((x*y).sum() / (x*x).sum())
    if not np.isfinite(height) or height <= 0.0:
        print("Calibration not written: check phone alignment and signs.")
        return
    print("Effective height (mm)", round(height, 1))
    print("Pose index, camera delta, phone delta, camera frame SD (deg), roll then pitch")
    estimate = {i: np.degrees(value * height) for i, value in obs.items()}
    for i in groups:
        if i != 8:
            sd = np.degrees(raw[i].std(0) * height)
            print(np.round(np.r_[i, estimate[i], phone[i] - phone[0], sd], 3))
    errors = np.array([abs(estimate[i] - (phone[i] - phone[0])) for i in range(5, 8) if i in groups])
    print("Held-out absolute errors (deg)", np.round(errors, 3))
    if len(groups) != len(POSES):
        print("Calibration not written: all nine poses are required.")
        return
    if not (errors <= MAX_HELD_OUT_ERROR_DEG).all():
        print(f"Calibration not written: a held-out error exceeds {MAX_HELD_OUT_ERROR_DEG} deg.")
        return
    sizes = np.unique(data[:, 12:], axis=0)
    if sizes.shape != (1, 2) or not ((sizes > 0) & (sizes == np.floor(sizes))).all():
        print("Calibration not written: a single recorded frame size is required.")
        return
    # p1 = tilt1 + bias and p9 = tilt1 + camera_delta - bias in plate axes.
    level = (phone[0] + phone[8] - estimate[8]) / 2.0
    calibration = {
        "reference_corners_px": ref.tolist(),
        "effective_height_mm": height,
        "level_offset_deg": level.tolist(),
        "frame_size": sizes[0].astype(int).tolist(),
        "held_out_error_deg": errors.tolist(),
        "timestamp": datetime.now(timezone.utc).isoformat(),
        "source_csv": str(path),
    }
    with TemporaryDirectory(dir=output.parent) as tmp:
        staged = Path(tmp) / output.name
        staged.write_text(json.dumps(calibration, indent=2) + "\n", encoding="utf-8")
        staged.replace(output)
    print("Reference pose roll/pitch (deg)", np.round(level, 3))
    print(f"Calibration saved to {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--selftest", action="store_true")
    mode.add_argument("--phyphox", help="Local URL of the second phone running Acceleration with g")
    mode.add_argument("--report", type=Path)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--camera", type=int, help="Override the video source with a webcam index")
    source.add_argument("--phone", help="Override the iMuninn camera target with 'usb' or an IP address")
    parser.add_argument("--phone-format", help="Override the iMuninn camera format WxH@fps")
    parser.add_argument("--config", type=Path, default=DEFAULT_PRESET)
    args = parser.parse_args()
    if args.selftest:
        selftest()
    else:
        if not args.config.is_file():
            parser.error(f"Config file does not exist: {args.config}")
        cfg = SystemConfig.load(args.config)
        if args.phone is not None:
            cfg.camera.source = "phone_usb" if args.phone.lower() == "usb" else "phone_wifi"
            cfg.camera.phone_address = args.phone
        if args.phone_format is not None:
            cfg.camera.phone_format = args.phone_format
        report(args.report or capture(Phone(args.phyphox), cfg, args.camera), cfg)
