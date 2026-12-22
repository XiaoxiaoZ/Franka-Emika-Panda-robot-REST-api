"""Intel RealSense D435 access for the REST API.

Grabs color + depth (aligned to color) on a background thread and hands the
latest frames to the Flask endpoints in restful.py, so network clients can
fetch images, depth values, and 3D points with plain HTTP GETs.

Design notes
------------
* LAZY START: constructing RealsenseCamera does not touch the device. The
  pipeline opens on the first camera request (or GET /camera/start). This
  keeps the module import cheap and avoids the Flask debug reloader's
  supervisor process claiming the USB device.
* The grab thread owns the pipeline; endpoints only read the latest frames
  under a lock (same pattern as ForceVisualizer).
* Depth frames are ALIGNED TO COLOR, so pixel (u, v) indexes the same point
  in both images, and deprojection uses the color intrinsics.
* OPTIONAL infrared (ir=True, set by the server from FRANKA_CAMERA_IR=1): the
  left and right IR imagers are also streamed (Y8, depth resolution, same
  frameset, NOT aligned -- they are the stereo pair the depth is computed
  from). Off by default: no IR streams, no extra USB bandwidth, nothing changes.
"""

import glob
import sys
import threading
import time

import numpy as np


def _import_rs():
    """Import pyrealsense2, falling back to user-level site-packages.
    The wheel is installed with `pip install --user` under the franka user,
    but the server usually runs as root (sudo) whose Python doesn't search
    user sites -- so extend sys.path on demand."""
    try:
        import pyrealsense2 as rs
        return rs
    except ModuleNotFoundError:
        for p in glob.glob("/home/*/.local/lib/python3*/site-packages"):
            if p not in sys.path:
                sys.path.append(p)
        import pyrealsense2 as rs
        return rs


def _frame_info(f):
    """Frame number, device timestamp and the per-frame metadata the camera
    reports (what was REALLY in effect for this frame), where available."""
    rs = _import_rs()
    out = {"frame_number": int(f.get_frame_number()), "timestamp_ms": float(f.get_timestamp()),
           "timestamp_domain": str(f.get_frame_timestamp_domain()).split(".")[-1]}
    try:
        out["hw_frame_counter"] = int(f.get_frame_metadata(rs.frame_metadata_value.frame_counter)) \
            if f.supports_frame_metadata(rs.frame_metadata_value.frame_counter) else None
    except Exception:
        out["hw_frame_counter"] = None
    for key, md in (("exposure_us", "actual_exposure"), ("gain", "gain_level"),
                    ("laser_power", "frame_laser_power"), ("emitter_mode", "frame_emitter_mode")):
        out[key] = None                     # not reported for this frame: null, never guessed
        m = getattr(rs.frame_metadata_value, md, None)
        try:
            if m is not None and f.supports_frame_metadata(m):
                out[key] = int(f.get_frame_metadata(m))
        except Exception:
            pass
    return out


# depth-sensor options a capture may change temporarily (API name -> rs.option)
SETTING_OPTIONS = ("visual_preset", "emitter_enabled", "enable_auto_exposure", "exposure", "gain",
                   "laser_power", "depth_units")
VISUAL_PRESETS = ("custom", "default", "hand", "high_accuracy", "high_density", "medium_density")


class RealsenseCamera:
    # infrared modes of the D435 (from its stream profiles): Y8 is rectified by
    # the camera and runs together with depth (same resolution); Y16 is the
    # UNRECTIFIED calibration format -- depth cannot run with it.
    IR_MODES = {
        "y8": [[w, h, f] for w, h in ((424, 240), (480, 270), (640, 360), (640, 480), (848, 480), (1280, 720),
                                      (1280, 800)) for f in (6, 15, 30, 60, 90)
               if not ((w, h) in ((1280, 720), (1280, 800)) and f > 30)],
        "y16": [[640, 400, 15], [1280, 800, 15]],
    }
    DEPTH_RES = {(424, 240), (480, 270), (640, 360), (640, 480), (848, 480), (1280, 720)}

    def __init__(self, width=848, height=480, fps=15, ir=False):
        self.width, self.height, self.fps = width, height, fps
        self.ir = bool(ir)           # optional left/right infrared streams
        self.ir_format = "y8"        # y8 (rectified, with depth) | y16 (unrectified, no depth)
        self.ir_res = None           # (w, h, fps) for IR; None = follow the depth stream (y8)
        self._has_depth = True
        self._has_color = True
        self._gen = 0                # grab-thread generation (see stop())
        self._thread = None
        self._burst = None           # an active raw_burst collector (see raw_burst())
        self._ir_info = None         # IR intrinsics + stereo extrinsics, once streaming
        self._lock = threading.Lock()
        self._frames = None          # {"color": bgr u8, "depth": raw u16, "ts": float}
        self._pipeline = None
        self._align = None
        self._depth_scale = None     # meters per depth unit (D435: 0.001)
        self._intrinsics = None      # color-stream intrinsics (fx, fy, ppx, ppy, ...)
        self._serial = None
        self._depth_res = None   # actual depth-sensor stream resolution
        self._running = False
        self._seq = 0            # frame counter (id for consistency checks)
        self._last_error = None

    # ------------------------------------------------------------------ #
    # lifecycle
    # ------------------------------------------------------------------ #
    def start(self):
        """Open the device and start grabbing. Idempotent.
        The depth stream tries the color resolution first, then falls back to
        common D435 depth modes (align upscales depth to color size anyway).
        Returns (ok, error_message)."""
        with self._lock:
            if self._running:
                return True, None
        pipeline = None
        try:
            rs = _import_rs()
            pipeline = rs.pipeline()
            depth_candidates = [(self.width, self.height),
                                (848, 480), (640, 480), (1280, 720)]
            profile = None
            last_exc = None
            if self.ir and self.ir_format == "y8" and self.ir_res:
                depth_candidates = [self.ir_res[:2]]          # IR and depth share the sensor
            ir_only = self.ir and (self.ir_format == "y16" or
                                   (self.ir_res and tuple(self.ir_res[:2]) not in self.DEPTH_RES))
            if ir_only:
                # y16 (unrectified calibration format) or a Y8 size depth does not
                # have (1280x800 full sensor): no depth; keep color if possible
                iw, ih, ifps = self.ir_res or (1280, 800, 15)
                fmt = rs.format.y16 if self.ir_format == "y16" else rs.format.y8
                for with_color in (True, False):
                    cfg = rs.config()
                    if with_color:
                        cfg.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
                    cfg.enable_stream(rs.stream.infrared, 1, iw, ih, fmt, ifps)
                    cfg.enable_stream(rs.stream.infrared, 2, iw, ih, fmt, ifps)
                    try:
                        profile = pipeline.start(cfg)
                        self._depth_res = None
                        self._has_depth, self._has_color = False, with_color
                        break
                    except Exception as e:
                        last_exc = e
                depth_candidates = []
            # depth (and Y8 IR) rate: the IR mode's when one is set, else the color rate
            sfps = self.ir_res[2] if (self.ir and self.ir_format == "y8" and self.ir_res) else self.fps
            for dw, dh in dict.fromkeys(depth_candidates):
                cfg = rs.config()
                cfg.enable_stream(rs.stream.color, self.width, self.height,
                                  rs.format.bgr8, self.fps)
                cfg.enable_stream(rs.stream.depth, dw, dh,
                                  rs.format.z16, sfps)
                if self.ir:
                    # Y8 IR imagers run at the depth resolution AND rate (same sensor)
                    cfg.enable_stream(rs.stream.infrared, 1, dw, dh, rs.format.y8, sfps)
                    cfg.enable_stream(rs.stream.infrared, 2, dw, dh, rs.format.y8, sfps)
                try:
                    profile = pipeline.start(cfg)
                    self._depth_res = (dw, dh)
                    self._has_depth, self._has_color = True, True
                    break
                except Exception as e:
                    last_exc = e
            if profile is None:
                raise last_exc or RuntimeError("no supported stream combination")
            dev = profile.get_device()
            self._serial = dev.get_info(rs.camera_info.serial_number)
            self._depth_scale = float(dev.first_depth_sensor().get_depth_scale())
            self._intrinsics = profile.get_stream(
                rs.stream.color).as_video_stream_profile().get_intrinsics() if self._has_color else None
            self._align = rs.align(rs.stream.color) if self._has_depth else None
            self._ir_info = self._read_ir_info(rs, profile) if self.ir else None
            self._pipeline = pipeline
            self._running = True
            self._last_error = None
            self._gen += 1
            # the thread owns THIS pipeline and generation: after a restart it
            # cannot read from the new pipeline (no two threads grabbing)
            t = threading.Thread(target=self._loop, args=(pipeline, self._gen), daemon=True,
                                 name=f"realsense-grab-{self._gen}")
            self._thread = t
            t.start()
            return True, None
        except Exception as e:
            self._last_error = str(e)
            if pipeline is not None:
                try:
                    pipeline.stop()
                except Exception:
                    pass
            return False, str(e)

    def stop(self):
        """Stop grabbing and release the USB device. Returns only after the
        grab thread has really exited, so a following start() (mode switch)
        never has two threads grabbing."""
        self._running = False
        self._gen += 1                     # the running thread's generation is now stale
        if self._pipeline is not None:
            try:
                self._pipeline.stop()      # also wakes the thread from wait_for_frames
            except Exception:
                pass
            self._pipeline = None
        t, self._thread = self._thread, None
        if t is not None and t is not threading.current_thread():
            t.join(timeout=6.0)            # wait_for_frames times out after 5 s at worst
            if t.is_alive():
                self._last_error = "previous grab thread did not exit"
        with self._lock:
            self._frames = None

    def _loop(self, pipeline, gen):
        while self._running and gen == self._gen:
            try:
                frames = pipeline.wait_for_frames(timeout_ms=5000)
                if gen != self._gen:       # stopped / restarted while waiting
                    return
                ir = raw = None
                if self.ir:                       # raw IR + raw depth: before alignment
                    l, r = frames.get_infrared_frame(1), frames.get_infrared_frame(2)
                    if l and r:
                        ir = (np.asanyarray(l.get_data()).copy(), np.asanyarray(r.get_data()).copy())
                        raw = {"ir_left": _frame_info(l), "ir_right": _frame_info(r)}
                        d0 = frames.get_depth_frame()
                        if d0:
                            # native depth: same frameset, pixel-registered to the LEFT IR image
                            raw["depth"] = _frame_info(d0)
                            raw["depth_raw"] = np.asanyarray(d0.get_data()).copy()
                        b = self._burst
                        if b is not None and "depth_raw" in raw:
                            # ONE exposure = identical hardware frame timestamps. Frame
                            # numbers cannot tell: without the camera's per-frame metadata
                            # they are host-side counters per stream (offsets of -1/0/+1
                            # between depth and IR were measured, and equal numbers were
                            # seen on frames 67 ms apart).
                            tss = [raw[k]["timestamp_ms"] for k in ("ir_left", "ir_right", "depth")]
                            with b["lock"]:
                                if len(b["frames"]) < b["want"]:
                                    if max(tss) - min(tss) < 0.01:
                                        b["frames"].append({"ir_left": ir[0], "ir_right": ir[1],
                                                            "depth": raw["depth_raw"],
                                                            "meta": {k: raw[k] for k in ("ir_left", "ir_right", "depth")}})
                                    else:
                                        b["dropped"] += 1
                                        b["dropped_frame_numbers"].append(
                                            {k: {"frame_number": raw[k]["frame_number"],
                                                 "timestamp_ms": raw[k]["timestamp_ms"]}
                                             for k in ("ir_left", "ir_right", "depth")})
                                    if len(b["frames"]) >= b["want"]:
                                        b["done"].set()
                if not self._has_depth:              # IR y16 mode: IR (+ color if any)
                    if ir is None:
                        continue
                    c = frames.get_color_frame() if self._has_color else None
                    fr = {"ts": time.time(), "ir_left": ir[0], "ir_right": ir[1],
                          "streams": {k: v for k, v in raw.items() if k != "depth_raw"}}
                    if c:
                        fr["color"] = np.asanyarray(c.get_data()).copy()
                    with self._lock:
                        self._seq += 1
                        fr["id"] = self._seq
                        self._frames = fr
                    continue
                frames = self._align.process(frames)
                c = frames.get_color_frame()
                d = frames.get_depth_frame()
                if not c or not d:
                    continue
                color = np.asanyarray(c.get_data()).copy()
                depth = np.asanyarray(d.get_data()).copy()
                with self._lock:
                    self._seq += 1
                    self._frames = {"color": color, "depth": depth,
                                    "ts": time.time(), "id": self._seq}
                    if ir is not None:
                        self._frames["ir_left"], self._frames["ir_right"] = ir
                        self._frames["counter_source"] = "hardware" if raw["ir_left"].get("hw_frame_counter") is not None else "host"
                        self._frames["streams"] = {k: v for k, v in raw.items() if k != "depth_raw"}
                        if "depth_raw" in raw:
                            self._frames["depth_raw"] = raw["depth_raw"]
                            self._frames["depth_units_m"] = self._depth_scale
            except Exception as e:
                if self._running and gen == self._gen:
                    self._last_error = str(e)
                    time.sleep(0.2)

    def ensure_started(self):
        """(ok, err) -- start if needed and wait briefly for a first frame."""
        ok, err = self.start()
        if not ok:
            return False, err
        for _ in range(40):          # up to ~2 s for the first frame
            if self.latest() is not None:
                return True, None
            time.sleep(0.05)
        return False, self._last_error or "no frames from camera yet"

    # ------------------------------------------------------------------ #
    # data access (lock-protected snapshots)
    # ------------------------------------------------------------------ #
    def latest(self):
        with self._lock:
            return self._frames

    # ------------------------------------------------------------------ #
    # configuration
    # ------------------------------------------------------------------ #
    def supported_modes(self):
        """Common D435 (width, height, fps) modes for the color and depth
        streams. STATIC table on purpose: live device enumeration via
        rs.context() can segfault librealsense when the USB device is in a
        stale state (e.g. right after an unclean worker restart), taking the
        whole server down. set_config() validates the requested mode against
        the real device anyway (with rollback), so this list is guidance."""
        return {
            "color": [[424, 240, f] for f in (6, 15, 30, 60)] +
                     [[640, 360, f] for f in (6, 15, 30, 60)] +
                     [[640, 480, f] for f in (6, 15, 30, 60)] +
                     [[848, 480, f] for f in (6, 15, 30, 60)] +
                     [[1280, 720, f] for f in (6, 15, 30)] +
                     [[1920, 1080, f] for f in (6, 15, 30)],
            "depth": [[424, 240, f] for f in (6, 15, 30, 60, 90)] +
                     [[480, 270, f] for f in (6, 15, 30, 60, 90)] +
                     [[640, 360, f] for f in (6, 15, 30, 60, 90)] +
                     [[640, 480, f] for f in (6, 15, 30, 60, 90)] +
                     [[848, 480, f] for f in (6, 15, 30, 60, 90)] +
                     [[1280, 720, f] for f in (6, 15, 30)],
            "note": "curated common D435 modes; the actual gate is the device "
                    "itself -- /camera/config validates and rolls back on failure",
        }

    def set_config(self, width=None, height=None, fps=None):
        """Apply a new color-stream configuration, restarting the stream to
        validate it against the real device. On failure the previous config is
        restored (and restarted if it was running). Returns (ok, err)."""
        old = (self.width, self.height, self.fps)
        was_running = self._running
        new = (int(width) if width else old[0],
               int(height) if height else old[1],
               int(fps) if fps else old[2])
        if new == old and was_running:
            return True, None
        if was_running:
            self.stop()
        self.width, self.height, self.fps = new
        ok, err = self.ensure_started()
        if not ok:
            # roll back so a bad request can't leave the camera dead
            self.width, self.height, self.fps = old
            if was_running:
                self.ensure_started()
            return False, err
        return True, None

    # ------------------------------------------------------------------ #
    # optional infrared
    # ------------------------------------------------------------------ #
    @staticmethod
    def _read_ir_info(rs, profile):
        """Intrinsics of both IR imagers and the right->left extrinsics."""
        def intr(p):
            try:
                i = p.get_intrinsics()
            except Exception:              # Y16 is unrectified: the SDK has no intrinsics for it
                return {"width": p.width(), "height": p.height(), "intrinsics": None,
                        "note": "unrectified calibration format: no factory intrinsics from the SDK"}
            return {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy,
                    "ppx": i.ppx, "ppy": i.ppy, "model": str(i.model), "coeffs": list(i.coeffs)}
        left = profile.get_stream(rs.stream.infrared, 1).as_video_stream_profile()
        right = profile.get_stream(rs.stream.infrared, 2).as_video_stream_profile()
        try:
            ext = right.get_extrinsics_to(left)
            rot, t = list(ext.rotation), list(ext.translation)
        except Exception:
            rot, t = None, None
        return {"left": intr(left), "right": intr(right),
                "right_to_left": {"rotation_colmajor": rot, "translation_m": t},
                "baseline_m": None if t is None else round(abs(t[0]), 6)}

    # ---- depth-sensor settings (snapshot / temporary change / restore) ----
    def settings(self):
        """Current values + ranges of the depth-sensor options a capture may
        change, plus the visual preset names."""
        rs = _import_rs()
        s = self._depth_sensor()
        if s is None:
            return None
        out = {}
        for name in SETTING_OPTIONS:
            o = getattr(rs.option, name)
            if not s.supports(o):
                continue
            r = s.get_option_range(o)
            out[name] = {"value": float(s.get_option(o)), "min": r.min, "max": r.max, "step": r.step,
                         "default": r.default, "read_only": bool(s.is_option_read_only(o))}
        if "visual_preset" in out:
            v = int(out["visual_preset"]["value"])
            out["visual_preset"]["name"] = VISUAL_PRESETS[v] if 0 <= v < len(VISUAL_PRESETS) else None
            out["visual_preset"]["names"] = list(VISUAL_PRESETS)
        return out

    def _snapshot(self, s, rs):
        """Every writable option of the depth sensor (a preset changes several
        at once, so a restore must cover all of them, not just the asked ones)."""
        snap = {}
        for o in s.get_supported_options():
            try:
                if not s.is_option_read_only(o):
                    snap[o] = s.get_option(o)
            except Exception:
                pass
        return snap

    def _set(self, s, rs, name, value):
        o = getattr(rs.option, name)
        if not s.supports(o):
            raise ValueError(f"{name} is not supported by this camera")
        if name == "visual_preset" and isinstance(value, str):
            value = value.strip().lower().replace(" ", "_").replace("-", "_")   # "High Accuracy" -> high_accuracy
            if value not in VISUAL_PRESETS:
                raise ValueError(f"visual_preset must be one of {list(VISUAL_PRESETS)} or 0..5")
            value = VISUAL_PRESETS.index(value)
        r = s.get_option_range(o)
        v = float(value)
        if not (r.min - 1e-9 <= v <= r.max + 1e-9):
            raise ValueError(f"{name} must be in [{r.min}, {r.max}] (step {r.step})")
        s.set_option(o, v)
        if name == "depth_units":
            self._depth_scale = float(s.get_option(o))

    def apply_settings(self, changes):
        """Apply `changes` (API names, see SETTING_OPTIONS) and return the
        snapshot needed to undo them. Order: visual preset first (it resets
        other options), then manual exposure implies auto exposure off."""
        rs = _import_rs()
        s = self._depth_sensor()
        if s is None:
            raise RuntimeError("camera not streaming")
        unknown = set(changes) - set(SETTING_OPTIONS)
        if unknown:
            raise ValueError(f"unknown settings {sorted(unknown)}; allowed: {list(SETTING_OPTIONS)}")
        snap = self._snapshot(s, rs)
        snap_scale = self._depth_scale
        try:
            if "visual_preset" in changes:
                self._set(s, rs, "visual_preset", changes["visual_preset"])
            if ("exposure" in changes or "gain" in changes) and "enable_auto_exposure" not in changes:
                self._set(s, rs, "enable_auto_exposure", 0)
            for name in SETTING_OPTIONS:
                if name != "visual_preset" and name in changes:
                    self._set(s, rs, name, changes[name])
        except Exception:
            self.restore_settings((snap, snap_scale))
            raise
        return snap, snap_scale

    def restore_settings(self, saved):
        """Put every snapshotted option back (preset first, then the rest) and
        read them back. Returns {"ok": bool, "differences": {...}}."""
        rs = _import_rs()
        snap, scale = saved
        s = self._depth_sensor()
        if s is None:
            return {"ok": False, "differences": "camera not streaming"}
        # preset first (it rewrites other options), auto exposure LAST: writing
        # a manual exposure/gain switches auto exposure off in the firmware
        order = sorted(snap, key=lambda o: 0 if o == rs.option.visual_preset else
                       (2 if o == rs.option.enable_auto_exposure else 1))
        for o in order:
            try:
                if abs(s.get_option(o) - snap[o]) > 1e-9:
                    s.set_option(o, snap[o])
            except Exception:
                pass
        diff = {}
        for o in order:
            try:
                now = s.get_option(o)
                if abs(now - snap[o]) > 1e-6:
                    diff[str(o).split(".")[-1]] = {"wanted": snap[o], "now": now}
            except Exception:
                pass
        self._depth_scale = float(s.get_option(rs.option.depth_units)) if s.supports(rs.option.depth_units) else scale
        return {"ok": not diff, "differences": diff}

    def wait_frames(self, after_id, n, timeout_s, match=None):
        """Collect `n` consecutive framesets newer than `after_id` whose
        metadata satisfies `match(streams) -> bool` (frames still taken with
        the old settings are skipped). Returns the list of frames."""
        got, last, t0 = [], after_id, time.time()
        while len(got) < n and time.time() - t0 < timeout_s:
            fr = self.latest()
            if fr is None or fr.get("id", 0) <= last:
                time.sleep(0.005)
                continue
            last = fr["id"]
            if match is None or match(fr.get("streams") or {}):
                got.append(fr)
            else:
                got = []                      # must be consecutive and all in effect
        return got

    def set_ir_config(self, fmt=None, width=None, height=None, fps=None):
        """Switch the infrared mode (restarts the stream; validated against the
        device, previous mode restored on failure). fmt y8: rectified, with
        depth at the same resolution. fmt y16: unrectified calibration format,
        no depth. Returns (ok, err)."""
        if not self.ir:
            return False, "infrared is not enabled (FRANKA_CAMERA_IR=1)"
        old = (self.ir_format, self.ir_res)
        fmt = fmt or self.ir_format
        if fmt not in self.IR_MODES:
            return False, f"format must be one of {list(self.IR_MODES)}"
        res = None
        if width or height or fps:
            cur = self.ir_res or ((1280, 800, 15) if fmt == "y16" else (self.width, self.height, self.fps))
            res = (int(width or cur[0]), int(height or cur[1]), int(fps or cur[2]))
            if list(res) not in self.IR_MODES[fmt]:
                return False, f"{fmt} supports {self.IR_MODES[fmt]}"
        elif fmt == "y16":
            res = (1280, 800, 15)
        was_running = self._running
        if was_running:
            self.stop()
        self.ir_format, self.ir_res = fmt, res
        ok, err = self.ensure_started()
        if not ok:
            self.ir_format, self.ir_res = old
            if was_running:
                self.ensure_started()
            return False, err
        return True, None

    def raw_burst(self, n, timeout_s):
        """Every frameset from now on until `n` have left IR, right IR and raw
        depth from the SAME exposure -- identical hardware frame timestamps
        (others are dropped and counted).
        Raw depth is taken before alignment: uint16 device units, no filter.
        Returns {"frames": [...], "dropped": k, "dropped_frame_numbers": [...],
        "complete": bool}."""
        b = {"want": int(n), "frames": [], "dropped": 0, "dropped_frame_numbers": [],
             "lock": threading.Lock(), "done": threading.Event()}
        self._burst = b
        try:
            b["done"].wait(timeout_s)
        finally:
            self._burst = None
        with b["lock"]:
            return {"frames": list(b["frames"]), "dropped": b["dropped"],
                    "dropped_frame_numbers": b["dropped_frame_numbers"][:100],
                    "complete": len(b["frames"]) >= b["want"]}

    def frame_counter_source(self):
        """'hardware' if frames carry the camera's frame counter, 'host' if the
        SDK counts per stream on this machine (no UVC metadata)."""
        fr = self.latest() or {}
        rs = _import_rs()
        return fr.get("counter_source") or "unknown"

    def device_info(self):
        """Camera model, serial, firmware, depth intrinsics, depth_scale and the
        advanced-mode JSON (None when advanced mode is disabled -- enabling it
        resets the camera, so that is never done implicitly)."""
        rs = _import_rs()
        if self._pipeline is None:
            return None
        prof = self._pipeline.get_active_profile()
        dev = prof.get_device()
        out = {}
        for key, ci in (("name", "name"), ("serial", "serial_number"), ("firmware", "firmware_version"),
                        ("product_line", "product_line"), ("usb_type", "usb_type_descriptor")):
            try:
                out[key] = dev.get_info(getattr(rs.camera_info, ci))
            except Exception:
                out[key] = None
        try:
            i = prof.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
            out["depth_intrinsics"] = {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy,
                                       "ppx": i.ppx, "ppy": i.ppy, "model": str(i.model), "coeffs": list(i.coeffs)}
        except Exception:
            out["depth_intrinsics"] = None
        out["depth_scale_m"] = float(dev.first_depth_sensor().get_depth_scale())
        try:
            adv = rs.rs400_advanced_mode(dev)
            out["advanced_mode_enabled"] = bool(adv.is_enabled())
            out["advanced_mode_json"] = adv.serialize_json() if adv.is_enabled() else None
            if not adv.is_enabled():
                out["advanced_mode_note"] = "advanced mode is disabled on the camera; enabling it resets the device, " \
                                            "so it is not done automatically"
        except Exception as e:
            out["advanced_mode_enabled"], out["advanced_mode_json"] = None, None
            out["advanced_mode_note"] = f"not available: {e}"
        return out

    def ir_frame(self):
        """The latest frameset with IR (raw depth too when depth runs), or None."""
        fr = self.latest()
        return fr if fr is not None and "ir_left" in fr else None

    def ir_pair(self):
        """(left, right, frame id, ts) of the same frameset, or None."""
        fr = self.latest()
        if fr is None or "ir_left" not in fr:
            return None
        return fr["ir_left"], fr["ir_right"], fr.get("id", 0), fr["ts"]

    def _depth_sensor(self):
        if self._pipeline is None:
            return None
        return self._pipeline.get_active_profile().get_device().first_depth_sensor()

    def emitter(self):
        """Is the IR dot projector on? (None if unknown / not streaming)."""
        try:
            rs = _import_rs()
            s = self._depth_sensor()
            return None if s is None else bool(s.get_option(rs.option.emitter_enabled))
        except Exception:
            return None

    def set_emitter(self, on):
        """Turn the IR dot projector on/off (it shows as a dot pattern in the IR
        images and helps depth on textureless surfaces). Returns (ok, err)."""
        try:
            rs = _import_rs()
            s = self._depth_sensor()
            if s is None:
                return False, "camera not streaming"
            s.set_option(rs.option.emitter_enabled, 1.0 if on else 0.0)
            return True, None
        except Exception as e:
            return False, str(e)

    def info(self):
        """Status + intrinsics dict for /camera/info."""
        fr = self.latest()
        out = {
            "streaming": self._running,
            "has_frame": fr is not None,
            "width": self.width, "height": self.height, "fps": self.fps,
            "serial": self._serial,
            "depth_sensor_res": self._depth_res,  # aligned output is color-sized
            "depth_scale_m": self._depth_scale,
            "last_error": self._last_error,
            "infrared_enabled": self.ir,
        }
        if self.ir:
            out["infrared_mode"] = {
                "format": self.ir_format,
                "rectified": self.ir_format == "y8",
                "resolution": list(self.ir_res[:2]) if self.ir_res else self._depth_res,
                "fps": self.ir_res[2] if self.ir_res else self.fps,
                "depth_available": self._has_depth if self._running else self.ir_format == "y8",
                "note": ("y16: 16-bit UNRECTIFIED calibration format; depth is off in this mode"
                         if self.ir_format == "y16" else
                         "y8 at the full sensor size 1280x800: depth has no such size, so depth is off"
                         if self.ir_res and tuple(self.ir_res[:2]) not in self.DEPTH_RES else
                         "y8: 8-bit, rectified by the camera, same resolution as depth, not aligned to color"),
            }
            if self._ir_info is not None:
                out["infrared"] = {**self._ir_info, "emitter_enabled": self.emitter()}
        if fr is not None:
            out["frame_age_s"] = round(time.time() - fr["ts"], 3)
        i = self._intrinsics
        if i is not None:
            out["intrinsics"] = {
                "fx": i.fx, "fy": i.fy, "ppx": i.ppx, "ppy": i.ppy,
                "model": str(i.model), "coeffs": list(i.coeffs),
                "note": "color-stream intrinsics; depth is aligned to color, "
                        "so (u,v) indexes both images",
            }
        return out

    def depth_at(self, u, v, win=5):
        """Median depth (meters) in a win x win window around pixel (u, v) of
        the aligned depth image, ignoring zero (no-data) pixels. Also returns
        the deprojected 3D point in the CAMERA frame (meters, +z forward).
        Returns dict or None if no frame / no valid depth."""
        fr = self.latest()
        if fr is None or self._depth_scale is None or "depth" not in fr:
            return None
        u, v = int(u), int(v)
        h, w = fr["depth"].shape
        if not (0 <= u < w and 0 <= v < h):
            return {"error": f"pixel out of range (image is {w}x{h})"}
        r = max(1, int(win) // 2)
        patch = fr["depth"][max(0, v - r):v + r + 1, max(0, u - r):u + r + 1]
        valid = patch[patch > 0]
        if valid.size == 0:
            return {"u": u, "v": v, "depth_m": None,
                    "msg": "no valid depth at this pixel (hole/too close/too far)"}
        depth_m = float(np.median(valid)) * self._depth_scale
        out = {"u": u, "v": v, "depth_m": round(depth_m, 4),
               "valid_samples": int(valid.size)}
        if self._intrinsics is not None:
            rs = _import_rs()
            x, y, z = rs.rs2_deproject_pixel_to_point(
                self._intrinsics, [float(u), float(v)], depth_m)
            out["point_camera_m"] = {"x": round(x, 4), "y": round(y, 4),
                                     "z": round(z, 4)}
        return out

    def frame_bundle(self):
        """One CONSISTENT snapshot: color + depth (converted to uint16 mm)
        taken from the same frameset, plus frame id/timestamp and intrinsics.
        Guarantees pixel-level color/depth pairing (single latest() read)."""
        fr = self.latest()
        if fr is None or self._depth_scale is None or "depth" not in fr:
            return None
        mm = np.clip(fr["depth"].astype(np.float32) * (self._depth_scale * 1000.0),
                     0, 65535).astype(np.uint16)
        i = self._intrinsics
        return {"color": fr["color"], "depth_mm": mm,
                "ts": fr["ts"], "id": fr.get("id", 0),
                "fx": i.fx if i else 0.0, "fy": i.fy if i else 0.0,
                "ppx": i.ppx if i else 0.0, "ppy": i.ppy if i else 0.0,
                "depth_scale_m": self._depth_scale}

    def depth_mm(self):
        """Aligned depth converted to uint16 MILLIMETERS (0 = no data)."""
        fr = self.latest()
        if fr is None or self._depth_scale is None or "depth" not in fr:
            return None
        mm = fr["depth"].astype(np.float32) * (self._depth_scale * 1000.0)
        return np.clip(mm, 0, 65535).astype(np.uint16)

    def depth_preview_bgr(self, max_m=4.0):
        """Colorized depth (JET colormap, 0..max_m meters) for human viewing."""
        import cv2
        fr = self.latest()
        if fr is None or self._depth_scale is None or "depth" not in fr:
            return None
        d_m = fr["depth"].astype(np.float32) * self._depth_scale
        norm = np.clip(d_m / max_m, 0, 1)
        img = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_JET)
        img[fr["depth"] == 0] = 0  # no-data -> black
        return img
