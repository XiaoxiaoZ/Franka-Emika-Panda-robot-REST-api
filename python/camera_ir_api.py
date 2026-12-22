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

import numpy as np
from flask import Blueprint, Response, jsonify, request

bp = Blueprint("camera_ir", __name__)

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
        "GET /camera/ir_pair": "left + right from the SAME frameset as .npz: ir_left, ir_right, ir_format, frame_id, ts, "
                               "emitter_enabled, left_fx..right_ppy (NaN when unrectified), right_to_left_rotation "
                               "(column-major 3x3), right_to_left_translation_m, baseline_m",
        "GET /camera/ir/modes": "every infrared mode the camera offers",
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
        'curl "http://<host>:5000/camera/emitter?on=0"     # no dot pattern in the IR images',
        'curl "http://<host>:5000/camera/ir/config?format=y16&width=1280&height=800&fps=15"   # unrectified 16-bit',
        'curl "http://<host>:5000/camera/ir/config?format=y8&width=848&height=480&fps=15"     # back to the default',
    ],
    "notes": [
        "IR images are NOT aligned to the color image; use the intrinsics/extrinsics in /camera/info -> infrared.",
        "Color stays on in every mode; in y8 1280x800 and y16 the depth endpoints answer 503 and say why.",
        "Only one process can open the camera at a time.",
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
    """OPTIONAL (FRANKA_CAMERA_IR=1). Left and right infrared images from the
    SAME frameset as a compressed .npz: ir_left, ir_right (HxW; uint8 in y8,
    uint16 in y16 mode), ir_format,
    frame_id, ts, emitter_enabled, and the stereo calibration (left/right
    fx fy ppx ppy, right_to_left rotation (column-major) + translation (m),
    baseline_m). Load with numpy.load(io.BytesIO(r.content))."""
    p, err = _pair()
    if err is not None:
        return err
    left, right, fid, ts = p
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
                        frame_id=np.int64(fid), ts=np.float64(ts),
                        emitter_enabled=np.int8(-1 if em is None else int(em)),
                        right_to_left_rotation=np.array(rl.get("rotation_colmajor") or [np.nan] * 9),
                        right_to_left_translation_m=np.array(rl.get("translation_m") or [np.nan] * 3),
                        baseline_m=np.float64(info.get("baseline_m") if info.get("baseline_m") is not None else np.nan),
                        **extra)
    resp = Response(buf.getvalue(), mimetype="application/octet-stream")
    resp.headers["Content-Disposition"] = f"attachment; filename=ir_pair_{fid}.npz"
    return _headers(resp, fid, ts)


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
    if on is not None:
        if on not in ("0", "1"):
            return jsonify({"error": "bad_request", "msg": "on must be 0 or 1"}), 400
        ok, err = _camera.ensure_started()
        if not ok:
            return _unavailable(err)
        ok, err = _camera.set_emitter(on == "1")
        if not ok:
            return jsonify({"error": "emitter_failed", "msg": err}), 500
    return jsonify({"emitter_enabled": _camera.emitter()}), 200
