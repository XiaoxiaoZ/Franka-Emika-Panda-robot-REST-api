"""OPTIONAL: raw left/right infrared images of the D435 (extra feature).

Registered only when the server starts with FRANKA_CAMERA_IR=1; otherwise
these endpoints do not exist and the camera streams color + depth only, as
before.

    GET /camera/ir?side=left|right       one IR image, 8-bit PNG (lossless)
    GET /camera/ir_pair                  both, from the SAME frameset, as .npz
                                         (ir_left, ir_right, frame_id, ts,
                                         intrinsics, right->left extrinsics,
                                         baseline_m, emitter_enabled)
    GET /camera/emitter                  is the IR dot projector on?
    GET /camera/emitter?on=0|1           switch it (off = clean IR images,
                                         on = better depth on plain surfaces)
    GET /camera/ir/modes                 every infrared mode the D435 offers
    GET /camera/ir/config                current mode; with format=y8|y16
                                         &width=&height=&fps= switch it

Formats (all of the D435's infrared formats):
  y8   8-bit, rectified by the camera, runs WITH depth at the same resolution
       and rate (424x240 ... 1280x800). Default: depth's 848x480.
  y16  16-bit, UNRECTIFIED (the calibration format), 640x400 or 1280x800 at
       15 fps. Depth is off in this mode (depth endpoints answer 503); color
       stays on if the device allows it. The SDK gives no intrinsics for it
       (NaN in /camera/ir_pair).
  y8 at 1280x800 (full sensor) also runs without depth -- depth has no such size.
The IR images are the stereo pair the depth is computed from and are NOT
aligned to color (use /camera/info -> infrared for intrinsics and baseline).
"""
import io
import json
import threading

import numpy as np
from flask import Blueprint, Response, jsonify, request

from realsense_cam import VISUAL_PRESETS

bp = Blueprint("camera_ir", __name__)
_capture_lock = threading.Lock()          # one capture at a time (it changes device settings)
_original = {"saved": None}                # settings before the FIRST /camera/depth_settings change

# Shown by GET /help under optional_features -- ALSO when the feature is off
# (then these endpoints do not exist, so this is the only place that says how
# to turn it on). Keep it in step with the docstrings below.
HELP = {
    "what": "Raw left/right infrared images of the RealSense D435 (the stereo pair the depth is computed "
            "from). Extra feature, OFF by default.",
    "enable": [
        "Start the server with FRANKA_CAMERA_IR=1, e.g.  FRANKA_CAMERA_IR=1 python3 restful.py",
        "With the control panel:  sudo FRANKA_CAMERA_IR=1 tools/panel/start_panel.sh  (the panel passes it on to the server)",
        "Check: GET /camera/info shows infrared_enabled: true. While off, the endpoints below answer 404.",
    ],
    "endpoints": {
        "GET /camera/ir?side=left|right": "one IR image as lossless PNG (8-bit in y8, 16-bit in y16); headers X-Frame-Id, "
                                          "X-Frame-TS (same ids as /camera/color and /camera/depth), X-IR-Format, X-IR-Emitter",
        "GET /camera/ir_pair": "left + right + raw depth from the SAME frameset as .npz: ir_left, ir_right, ir_format, "
                               "depth_raw (pixel-registered to the left IR image; meters = value * depth_units_m), "
                               "depth_units_m, streams_json (frame numbers / timestamps / metadata per stream), frame_id, "
                               "ts, emitter_enabled, left_fx..right_ppy (NaN when unrectified), right_to_left_rotation "
                               "(column-major 3x3), right_to_left_translation_m, baseline_m",
        "GET /camera/ir/modes": "every infrared mode the camera offers",
        "GET /camera/raw_burst?n=30": "n consecutive raw framesets as .npz: ir_left, ir_right (n x 480 x 848 uint8, Y8 "
                                      "rectified), depth (n x 480 x 848 uint16, raw units BEFORE alignment, no filters, "
                                      "pixel-registered to ir_left), frame_numbers / timestamps_ms (n x 3; one row = one "
                                      "exposure: identical hardware timestamps, mismatched framesets dropped and counted), "
                                      "info_json (per-frame metadata with "
                                      "null where not reported, intrinsics, baseline, depth_scale, advanced-mode JSON, "
                                      "firmware, model, serial). Needs y8 848x480 with depth.",
        "GET|POST /camera/depth_settings": "read / change emitter_enabled, enable_auto_exposure, exposure, gain, "
                                           "visual_preset (default | high_accuracy | high_density | ...), laser_power, "
                                           "depth_units; values read back; preset applied first; originals saved "
                                           "before the first change; POST {\"restore\": 1} puts everything back",
        "GET /camera/settings": "current depth-sensor settings (preset, emitter, auto exposure, exposure, gain, laser power, "
                                "depth units) with ranges",
        "POST /camera/capture": "capture with TEMPORARY settings, restored afterwards; steps for comparisons (e.g. emitter "
                                "on vs off); waits until the camera's per-frame metadata shows the settings in effect; "
                                "left IR + right IR + raw depth of each capture are ONE frameset",
        "GET /camera/ir/config": "current mode; with format=y8|y16&width=&height=&fps= switch it (stream restarts ~1 s; "
                                 "checked against the device, previous mode restored on failure -> 400)",
        "GET /camera/emitter?on=0|1": "read / switch the IR dot projector (off: clean IR images; on, the default: better depth "
                                      "on plain surfaces)",
    },
    "formats": {
        "y8 (default)": "8-bit, rectified by the camera; 424x240 .. 1280x720 at 6-90 fps (default 848x480 @ 15); depth runs "
                        "at the same size and rate",
        "y8 1280x800": "8-bit, full sensor, 6-30 fps; depth is OFF (depth has no such size)",
        "y16": "16-bit, UNRECTIFIED calibration format, 640x400 or 1280x800 @ 15 fps; depth is OFF; no intrinsics from the SDK",
    },
    "examples": [
        'curl -o left.png "http://<host>:5000/camera/ir?side=left"',
        'curl -o pair.npz "http://<host>:5000/camera/ir_pair"',
        'python: z = numpy.load(io.BytesIO(requests.get("http://<host>:5000/camera/ir_pair").content)); '
        'left, right, b = z["ir_left"], z["ir_right"], float(z["baseline_m"])',
        'curl -o burst.npz "http://<host>:5000/camera/raw_burst?n=30"',
        'python: z = numpy.load("burst.npz"); L, R, D = z["ir_left"], z["ir_right"], z["depth"]; '
        'info = json.loads(str(z["info_json"])); depth_m = D * info["depth_scale_m"]',
        'curl -X POST -H "Content-Type: application/json" -d \'{"visual_preset": "high_accuracy", "emitter_enabled": 0, '
        '"exposure": 8500, "gain": 16}\' "http://<host>:5000/camera/depth_settings"',
        'curl -X POST "http://<host>:5000/camera/depth_settings?restore=1"     # everything back to the original values',
        'curl "http://<host>:5000/camera/emitter?on=0"     # no dot pattern in the IR images',
        'emitter on/off comparison, everything restored afterwards:  curl -o cmp.npz -X POST '
        '-H "Content-Type: application/json" -d \'{"steps": [{"emitter_enabled": 1}, {"emitter_enabled": 0}]}\' '
        '"http://<host>:5000/camera/capture"   -> s0_f0_ir_left, s0_f0_depth_raw, s1_f0_ir_left, ..., meta_json',
        'temporary preset / exposure / laser / units:  -d \'{"settings": {"visual_preset": "high_accuracy", '
        '"exposure": 8500, "laser_power": 240, "depth_units": 0.0001}, "frames": 5}\'',
        'curl "http://<host>:5000/camera/ir/config?format=y16&width=1280&height=800&fps=15"   # unrectified 16-bit',
        'curl "http://<host>:5000/camera/ir/config?format=y8&width=848&height=480&fps=15"     # back to the default',
    ],
    "notes": [
        "IR images are NOT aligned to the color image; use the intrinsics/extrinsics in /camera/info -> infrared.",
        "Color stays on in every mode; in y8 1280x800 and y16 the depth endpoints answer 503 and say why.",
        "Only one process can open the camera at a time; only one /camera/capture runs at a time.",
        "While a capture runs, other camera clients see its temporary settings.",
        "depth_raw differs from /camera/depth: it is NOT aligned to color, it lines up pixel by pixel with the left IR image.",
    ],
}
_camera = None
_unavailable = None


def init(camera, unavailable):
    global _camera, _unavailable
    _camera, _unavailable = camera, unavailable


def _pair():
    ok, err = _camera.ensure_started()
    if not ok:
        return None, _unavailable(err)
    p = _camera.ir_pair()
    if p is None:
        return None, _unavailable("no infrared frame yet")
    return p, None


def _headers(resp, fid, ts):
    resp.headers["X-Frame-Id"] = str(fid)
    resp.headers["X-Frame-TS"] = repr(ts)
    em = _camera.emitter()
    resp.headers["X-IR-Emitter"] = "unknown" if em is None else ("on" if em else "off")
    return resp


@bp.route("/camera/ir", methods=["GET"])
def camera_ir():
    """OPTIONAL (FRANKA_CAMERA_IR=1). One raw infrared image as PNG
    (lossless): 8-bit in y8 mode, 16-bit in y16 mode (see /camera/ir/config).
    side=left (default) or right. Not aligned to color. Headers X-Frame-Id / X-Frame-TS (same
    ids as /camera/color and /camera/depth) and X-IR-Emitter (on/off: the dot
    projector shows as a dot pattern). For a guaranteed simultaneous pair use
    /camera/ir_pair."""
    side = request.args.get("side", "left")
    if side not in ("left", "right"):
        return jsonify({"error": "bad_request", "msg": "side must be left or right"}), 400
    p, err = _pair()
    if err is not None:
        return err
    left, right, fid, ts = p
    import cv2
    ok, buf = cv2.imencode(".png", left if side == "left" else right)
    if not ok:
        return jsonify({"error": "png encode failed"}), 500
    resp = Response(buf.tobytes(), mimetype="image/png")
    resp.headers["X-IR-Format"] = _camera.ir_format
    return _headers(resp, fid, ts)


@bp.route("/camera/ir_pair", methods=["GET"])
def camera_ir_pair():
    """OPTIONAL (FRANKA_CAMERA_IR=1). Left and right infrared images and the
    raw depth from the SAME frameset as a compressed .npz: ir_left, ir_right
    (HxW; uint8 in y8, uint16 in y16 mode), ir_format, depth_raw (uint16, NOT
    aligned to color: pixel-registered to the LEFT IR image, same size;
    meters = value * depth_units_m; absent in modes without depth),
    depth_units_m, streams_json (per stream: frame_number, timestamp_ms and
    the camera's metadata exposure_us / laser_power / emitter_mode -- equal
    frame numbers prove one frameset),
    frame_id, ts, emitter_enabled, and the stereo calibration (left/right
    fx fy ppx ppy, right_to_left rotation (column-major) + translation (m),
    baseline_m). Load with numpy.load(io.BytesIO(r.content))."""
    p, err = _pair()
    if err is not None:
        return err
    left, right, fid, ts = p
    fr = _camera.ir_frame() or {}
    if fr.get("id") != fid:              # make sure everything below is from ONE frameset
        fr = {}
    depth = {}
    if "depth_raw" in fr:
        depth = {"depth_raw": fr["depth_raw"], "depth_units_m": np.float64(fr["depth_units_m"])}
    streams = json.dumps(fr.get("streams") or {})
    info = _camera.info().get("infrared") or {}
    em = _camera.emitter()
    extra = {}
    for side in ("left", "right"):
        i = info.get(side) or {}
        for k in ("fx", "fy", "ppx", "ppy"):
            extra[f"{side}_{k}"] = np.float64(i.get(k) if i.get(k) is not None else np.nan)   # NaN: unrectified
    rl = info.get("right_to_left") or {}
    buf = io.BytesIO()
    np.savez_compressed(buf, ir_left=left, ir_right=right, ir_format=np.str_(_camera.ir_format),
                        streams_json=np.str_(streams), **depth,
                        frame_id=np.int64(fid), ts=np.float64(ts),
                        emitter_enabled=np.int8(-1 if em is None else int(em)),
                        right_to_left_rotation=np.array(rl.get("rotation_colmajor") or [np.nan] * 9),
                        right_to_left_translation_m=np.array(rl.get("translation_m") or [np.nan] * 3),
                        baseline_m=np.float64(info.get("baseline_m") if info.get("baseline_m") is not None else np.nan),
                        **extra)
    resp = Response(buf.getvalue(), mimetype="application/octet-stream")
    resp.headers["Content-Disposition"] = f"attachment; filename=ir_pair_{fid}.npz"
    return _headers(resp, fid, ts)


@bp.route("/camera/settings", methods=["GET"])
def camera_settings():
    """OPTIONAL (FRANKA_CAMERA_IR=1). Current depth-sensor settings that
    /camera/capture can change temporarily: visual_preset (+ names),
    emitter_enabled, enable_auto_exposure, exposure (us), gain, laser_power
    (mW), depth_units (m) -- each with value, min, max, step, default."""
    ok, err = _camera.ensure_started()
    if not ok:
        return _unavailable(err)
    return jsonify({"settings": _camera.settings(), "capture_busy": _capture_lock.locked()}), 200


def _matcher(step):
    """True when a frameset's metadata shows the requested settings in effect
    (a setting the camera does not report is not checked here; settle_frames
    covers it)."""
    def ok(streams):
        for name in ("ir_left", "depth"):
            m = streams.get(name)
            if not m:
                continue
            # metadata the camera does not report is null: not checked (settle_frames covers it)
            if "emitter_enabled" in step and m.get("emitter_mode") is not None and \
                    int(bool(step["emitter_enabled"])) != int(m["emitter_mode"] > 0):
                return False
            if "laser_power" in step and m.get("laser_power") is not None and int(step.get("emitter_enabled", 1)) and \
                    abs(m["laser_power"] - float(step["laser_power"])) > 1:
                return False
            if "exposure" in step and m.get("exposure_us") is not None and \
                    abs(m["exposure_us"] - float(step["exposure"])) > max(2.0, 0.02 * float(step["exposure"])):
                return False
        return True
    return ok


@bp.route("/camera/capture", methods=["POST"])
def camera_capture():
    """OPTIONAL (FRANKA_CAMERA_IR=1). Capture with TEMPORARY settings; every
    setting is restored afterwards. JSON body:
      steps: [ {settings}, ... ]  each step starts from the ORIGINAL settings,
             changes these, waits until the frames show them in effect,
             captures, then restores everything (e.g. [{"emitter_enabled": 1},
             {"emitter_enabled": 0}] for an emitter on/off comparison);
             or settings: {...} for a single step
      settings keys: visual_preset (0..5 or custom|default|hand|high_accuracy|
             high_density|medium_density), emitter_enabled (0/1),
             enable_auto_exposure (0/1), exposure (us; turns auto exposure off
             for the step), gain, laser_power (mW), depth_units (m)
      frames: framesets per step (1..30, default 1)
      settle_frames: framesets to skip after the change (default 3)
      timeout_s: per step (default 5)
      streams: subset of ir_left, ir_right, depth_raw, color (default all)
    Returns .npz: s{i}_f{j}_{stream} arrays (ir_* uint8/uint16; depth_raw
    uint16, pixel-registered to the left IR image, meters = value *
    s{i}_depth_units_m; color BGR) -- left IR, right IR and depth of one
    s{i}_f{j} are ONE frameset -- and meta_json: per step the requested and
    applied values, per frame the frame numbers / timestamps / camera
    metadata of every stream, and the restore result (ok + differences).
    409 if another capture runs; 400 on a bad setting (nothing left changed)."""
    body = request.get_json(silent=True)
    if not isinstance(body, dict):
        return jsonify({"error": "bad_request", "msg": "JSON body required"}), 400
    steps = body.get("steps") or [body.get("settings") or {}]
    if not isinstance(steps, list) or not (1 <= len(steps) <= 10) or not all(isinstance(x, dict) for x in steps):
        return jsonify({"error": "bad_request", "msg": "steps must be a list of 1..10 settings objects"}), 400
    try:
        n = int(body.get("frames", 1))
        settle = int(body.get("settle_frames", 3))
        timeout = float(body.get("timeout_s", 5))
    except (TypeError, ValueError):
        return jsonify({"error": "bad_request", "msg": "frames, settle_frames, timeout_s must be numbers"}), 400
    if not (1 <= n <= 30 and 0 <= settle <= 60 and 0.5 <= timeout <= 30):
        return jsonify({"error": "bad_request", "msg": "frames 1..30, settle_frames 0..60, timeout_s 0.5..30"}), 400
    streams = body.get("streams") or ["ir_left", "ir_right", "depth_raw", "color"]
    bad = set(streams) - {"ir_left", "ir_right", "depth_raw", "color"}
    if bad:
        return jsonify({"error": "bad_request", "msg": f"unknown streams {sorted(bad)}"}), 400
    ok, err = _camera.ensure_started()
    if not ok:
        return _unavailable(err)
    if "depth_raw" in streams and body.get("streams") and not _camera.info().get("infrared_mode", {}).get("depth_available"):
        return jsonify({"error": "no_depth", "msg": "depth is off in the current infrared mode (y16 or y8 1280x800)"}), 409
    if not _capture_lock.acquire(blocking=False):
        return jsonify({"error": "busy", "msg": "another capture is running"}), 409
    arrays, meta = {}, {"steps": []}
    try:
        for i, step in enumerate(steps):
            start = _camera.latest()
            after = start["id"] if start else 0
            try:
                saved = _camera.apply_settings(step)
            except ValueError as e:
                return jsonify({"error": "bad_setting", "step": i, "msg": str(e)}), 400
            sm = {"requested": step}
            try:
                cur = _camera.settings() or {}
                sm["applied"] = {k: v["value"] for k, v in cur.items()}
                skipped = _camera.wait_frames(after, settle, timeout) if settle else []
                after2 = skipped[-1]["id"] if skipped else after
                got = _camera.wait_frames(after2, n, timeout, _matcher(step))
                if len(got) < n:
                    sm["error"] = f"the requested settings did not show up in {n} consecutive frames within {timeout} s"
                for j, fr in enumerate(got):
                    for name in streams:
                        if name in fr:
                            arrays[f"s{i}_f{j}_{name}"] = fr[name]
                    sm.setdefault("frames", []).append({"id": fr["id"], "ts": fr["ts"],
                                                        "streams": fr.get("streams") or {}})
                arrays[f"s{i}_depth_units_m"] = np.float64(got[-1].get("depth_units_m", np.nan)) if got else np.float64(np.nan)
            finally:
                sm["restored"] = _camera.restore_settings(saved)
            meta["steps"].append(sm)
            if "error" in sm:
                return jsonify({"error": "not_in_effect", "step": i, "meta": meta}), 504
    finally:
        _capture_lock.release()
    buf = io.BytesIO()
    np.savez_compressed(buf, meta_json=np.str_(json.dumps(meta)), **arrays)
    resp = Response(buf.getvalue(), mimetype="application/octet-stream")
    resp.headers["Content-Disposition"] = "attachment; filename=capture.npz"
    resp.headers["X-Restored"] = "ok" if all(st["restored"]["ok"] for st in meta["steps"]) else "CHECK meta_json"
    return resp


def _remembering_apply(changes):
    """Apply persistent changes; the snapshot of the very first change is kept
    so that restore=1 brings back the settings from before any of them."""
    saved = _camera.apply_settings(changes)
    if _original["saved"] is None:
        _original["saved"] = saved
    return saved


def _settings_reply(extra=None):
    cur = _camera.settings() or {}
    out = {"settings": {k: v["value"] for k, v in cur.items()},
           "visual_preset_name": (cur.get("visual_preset") or {}).get("name"),
           "depth_scale_m": (_camera.device_info() or {}).get("depth_scale_m"),
           "ranges": {k: {kk: v[kk] for kk in ("min", "max", "step", "default")} for k, v in cur.items()},
           "visual_preset_names": list(VISUAL_PRESETS),
           "original_saved": _original["saved"] is not None}
    out.update(extra or {})
    return out


@bp.route("/camera/depth_settings", methods=["GET", "POST"])
def camera_depth_settings():
    """OPTIONAL (FRANKA_CAMERA_IR=1). Read (GET) or change (POST) the depth
    camera settings; every reply reads the values back from the device.
    POST JSON (any subset): emitter_enabled 0/1; enable_auto_exposure 0/1
    (1 = back to auto exposure); exposure (us) and gain (fixing either turns
    auto exposure off unless enable_auto_exposure is given); visual_preset
    ("default" | "high_accuracy" | "high_density" | "hand" |
    "medium_density" | "custom", or 0..5; also "High Accuracy"); laser_power
    (mW, e.g. 90 / 150 / 240); depth_units (m, e.g. 0.0001 -- depth_scale is
    read again). The preset is applied FIRST (it overwrites exposure etc.),
    then the rest. Before the first change the complete original settings
    are saved; POST {"restore": 1} (or ?restore=1) puts them all back.
    Unsupported settings or out-of-range values: 400, nothing changed."""
    ok, err = _camera.ensure_started()
    if not ok:
        return _unavailable(err)
    if request.method == "GET":
        return jsonify(_settings_reply()), 200
    if _capture_lock.locked():
        return jsonify({"error": "busy", "msg": "a capture is running"}), 409
    body = request.get_json(silent=True) or {}
    if not isinstance(body, dict):
        return jsonify({"error": "bad_request", "msg": "JSON object expected"}), 400
    if str(request.args.get("restore", body.get("restore", "0"))) in ("1", "true", "True"):
        if _original["saved"] is None:
            return jsonify(_settings_reply({"restored": False, "msg": "nothing changed since start: nothing to restore"})), 200
        res = _camera.restore_settings(_original["saved"])
        if res["ok"]:
            _original["saved"] = None
        return jsonify(_settings_reply({"restored": res["ok"], "restore_differences": res["differences"]})), \
            (200 if res["ok"] else 500)
    changes = {k: v for k, v in body.items() if k != "restore"}
    if not changes:
        return jsonify({"error": "bad_request", "msg": "nothing to change"}), 400
    try:
        _remembering_apply(changes)
    except ValueError as e:
        return jsonify({"error": "bad_setting", "msg": str(e)}), 400
    return jsonify(_settings_reply({"requested": changes})), 200


def _burst_info(res, start_settings, end_settings):
    info = _camera.info().get("infrared") or {}
    dev = _camera.device_info() or {}
    return {
        "frames": len(res["frames"]), "requested": res.get("want"), "complete": res["complete"],
        "same_frameset_rule": "identical hardware frame timestamps (|dt| < 0.01 ms) of ir_left, ir_right and depth",
        "dropped": res["dropped"], "dropped_examples": res["dropped_frame_numbers"],
        "frame_counter_source": _camera.frame_counter_source(),
        "camera": {k: dev.get(k) for k in ("name", "serial", "firmware", "product_line", "usb_type")},
        "intrinsics": {"ir_left": info.get("left"), "ir_right": info.get("right"), "depth": dev.get("depth_intrinsics")},
        "ir_right_to_left": info.get("right_to_left"), "baseline_m": info.get("baseline_m"),
        "depth_scale_m": dev.get("depth_scale_m"),
        "advanced_mode_enabled": dev.get("advanced_mode_enabled"),
        "advanced_mode_json": dev.get("advanced_mode_json"),
        "advanced_mode_note": dev.get("advanced_mode_note"),
        # NOT per-frame metadata: the device options read just before and after the burst
        "sensor_options_at_start": start_settings, "sensor_options_at_end": end_settings,
        "per_frame_metadata": [f["meta"] for f in res["frames"]],
        "notes": ["ir_left/ir_right: Y8, rectified by the camera; depth: Z16 raw device units taken BEFORE "
                  "alignment, no filters; meters = depth * depth_scale_m; depth is pixel-registered to ir_left",
                  "same frameset = identical hardware frame timestamps. frame_numbers are reported as they come: when "
                  "frame_counter_source is 'host' (the camera's per-frame metadata is not available on this machine) "
                  "they are separate host-side counters per stream and can differ by a constant between depth and IR",
                  "per-frame exposure/gain/laser_power/emitter_mode are null when the camera does not report them "
                  "for that frame (they are never guessed); see sensor_options_at_start/end for the device settings"],
    }


@bp.route("/camera/raw_burst", methods=["GET"])
def camera_raw_burst():
    """OPTIONAL (FRANKA_CAMERA_IR=1). n consecutive raw framesets (n=30
    default, 1..120) as .npz: ir_left, ir_right (n x H x W uint8, Y8
    rectified), depth (n x H x W uint16, raw device units taken BEFORE
    alignment, no filters; pixel-registered to ir_left), frame_numbers and
    timestamps_ms (n x 3: ir_left, ir_right, depth). One row = ONE exposure:
    the three hardware frame timestamps are identical; framesets where they
    differ are dropped and counted. Frame numbers are reported as delivered
    (host-side per-stream counters when the camera's metadata is not
    available -- then they are not comparable across streams), and
    info_json: per-frame metadata (frame number, timestamp, exposure, gain,
    laser power, emitter state -- null where the camera does not report
    them), intrinsics of left IR / right IR / depth, baseline, depth_scale,
    advanced-mode JSON, firmware, model, serial, dropped count, and the
    device settings read just before and after. Needs the default infrared
    mode (y8 848x480 with depth). timeout_s (default 3*n/fps+5)."""
    try:
        n = int(request.args.get("n", "30"))
    except ValueError:
        return jsonify({"error": "bad_request", "msg": "n must be an integer"}), 400
    if not 1 <= n <= 120:
        return jsonify({"error": "bad_request", "msg": "n must be 1..120"}), 400
    ok, err = _camera.ensure_started()
    if not ok:
        return _unavailable(err)
    mode = _camera.info().get("infrared_mode") or {}
    if mode.get("format") != "y8" or list(mode.get("resolution") or []) != [848, 480] or not mode.get("depth_available"):
        return jsonify({"error": "wrong_mode", "msg": "raw_burst needs y8 848x480 with depth; switch with "
                        "/camera/ir/config?format=y8&width=848&height=480&fps=15", "infrared_mode": mode}), 409
    try:
        timeout = float(request.args.get("timeout_s", 3.0 * n / max(mode.get("fps") or 15, 1) + 5))
    except ValueError:
        return jsonify({"error": "bad_request", "msg": "timeout_s must be a number"}), 400
    if not _capture_lock.acquire(blocking=False):
        return jsonify({"error": "busy", "msg": "a capture is running"}), 409
    try:
        start = {k: v["value"] for k, v in (_camera.settings() or {}).items()}
        res = _camera.raw_burst(n, timeout)
        end = {k: v["value"] for k, v in (_camera.settings() or {}).items()}
    finally:
        _capture_lock.release()
    res["want"] = n
    info = _burst_info(res, start, end)
    if not res["complete"]:
        return jsonify({"error": "incomplete", "msg": f"only {len(res['frames'])}/{n} matching framesets in {timeout:.1f} s",
                        "info": {k: v for k, v in info.items() if k != "per_frame_metadata"}}), 504
    F = res["frames"]
    keys = ("ir_left", "ir_right", "depth")
    buf = io.BytesIO()
    np.savez_compressed(
        buf, ir_left=np.stack([f["ir_left"] for f in F]), ir_right=np.stack([f["ir_right"] for f in F]),
        depth=np.stack([f["depth"] for f in F]),
        frame_numbers=np.array([[f["meta"][k]["frame_number"] for k in keys] for f in F], np.int64),
        timestamps_ms=np.array([[f["meta"][k]["timestamp_ms"] for k in keys] for f in F], np.float64),
        stream_order=np.array(keys), info_json=np.str_(json.dumps(info)))
    resp = Response(buf.getvalue(), mimetype="application/octet-stream")
    resp.headers["Content-Disposition"] = f"attachment; filename=raw_burst_{n}.npz"
    resp.headers["X-Frames"] = str(len(F))
    resp.headers["X-Dropped"] = str(res["dropped"])
    return resp


@bp.route("/camera/ir/modes", methods=["GET"])
def camera_ir_modes():
    """OPTIONAL (FRANKA_CAMERA_IR=1). Every infrared mode of the D435:
    {y8: [[w, h, fps]...], y16: [[w, h, fps]...]} plus what each format means."""
    return jsonify({"modes": _camera.IR_MODES,
                    "y8": "8-bit, rectified by the camera, together with depth (same resolution and rate)",
                    "y16": "16-bit, unrectified calibration format; depth is off in this mode"}), 200


@bp.route("/camera/ir/config", methods=["GET"])
def camera_ir_config():
    """OPTIONAL (FRANKA_CAMERA_IR=1). No parameters: the current infrared mode.
    With format=y8|y16 and/or width=&height=&fps=: switch the mode (the camera
    stream restarts; the mode is checked against the device and the previous
    one restored on failure, 400). y8 changes the depth resolution and rate
    with it; y16 turns depth off until you switch back to y8."""
    args = {k: request.args.get(k) for k in ("format", "width", "height", "fps")}
    if any(v is not None for v in args.values()) and _capture_lock.locked():
        return jsonify({"error": "busy", "msg": "a capture is running"}), 409
    if any(v is not None for v in args.values()):
        try:
            ok, err = _camera.set_ir_config(args["format"], args["width"], args["height"], args["fps"])
        except ValueError as e:
            ok, err = False, str(e)
        if not ok:
            return jsonify({"error": "bad_mode", "msg": err, "modes": _camera.IR_MODES}), 400
    info = _camera.info()
    return jsonify({"infrared_mode": info.get("infrared_mode"), "infrared": info.get("infrared")}), 200


@bp.route("/camera/emitter", methods=["GET"])
def camera_emitter():
    """OPTIONAL (FRANKA_CAMERA_IR=1). Without parameters: is the IR dot
    projector on. With on=0|1: switch it. Off gives clean IR images (no dot
    pattern) but worse depth on textureless surfaces; on is the default."""
    on = request.args.get("on")
    if on is not None and _capture_lock.locked():
        return jsonify({"error": "busy", "msg": "a capture is running"}), 409
    if on is not None:
        if on not in ("0", "1"):
            return jsonify({"error": "bad_request", "msg": "on must be 0 or 1"}), 400
        ok, err = _camera.ensure_started()
        if not ok:
            return _unavailable(err)
        try:
            _remembering_apply({"emitter_enabled": 1 if on == "1" else 0})   # restorable via depth_settings restore=1
        except (ValueError, RuntimeError) as e:
            return jsonify({"error": "emitter_failed", "msg": str(e)}), 500
    return jsonify({"emitter_enabled": _camera.emitter()}), 200
