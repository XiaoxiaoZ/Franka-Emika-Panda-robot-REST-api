# FrankaServer RESTful API

A Flask-based RESTful API for controlling the Franka Emika Panda robot via ROS + MoveIt.

## Features

- **Robot Control** — gripper width, force-based grasp, Cartesian paths, joint-space paths, emergency stop, error recovery
- **EE force/torque sensing** — real-time `F_ext` force + torque, RViz arrows, tare, and pose-dependent residual compensation
- **Payload identification** — multi-pose estimate of a grasped object's mass and CoM
- **Planning-scene helpers** — add/remove/attach/detach a box for collision avoidance *(basic; see Current State below)*
- **Health probe** — quick `/health` check to diagnose a stuck server without restarting
- **Self-documenting** — `GET /help` returns a machine-readable guide to every endpoint (params, conventions, quickstart)
- **Web control panel** — open `http://<host>:5000/ui` from any browser on the network (phone/tablet/PC, zero install): presets, detect &amp; pick, gripper + force grasp, MoveL jog, live pose/force, STOP
- **RealSense D435 camera** — color JPEG, aligned 16-bit depth PNG, per-pixel depth + 3D point, and intrinsics over plain HTTP (`/camera/*`)

## Endpoints

### State

- `GET /help`
  Full API usage guide as JSON: every endpoint with methods and description
  (auto-generated from the code), plus units/locking/outcome conventions and a
  quickstart. Ideal entry point for programmatic clients and LLM agents.

- `GET /ui`
  Browser control panel (single self-contained page served from `python/webui.html`,
  no install): preset poses, detect &amp; pick (via `/detect_proxy`), gripper open/close
  and force grasp, MoveL jog with adjustable step, force tare, live pose/force status,
  and a STOP button. Anyone who can reach this host can command the robot — keep it
  on a trusted network.

- `GET /detect_proxy`
  Server-side proxy to the vision `/detect` service (avoids browser CORS). Target is
  fixed at server start (`FRANKA_DETECT_URL`, default `http://172.26.0.205:5000/detect`).

### Camera (Intel RealSense D435)

Color + depth over plain HTTP. The device opens lazily on the first request;
depth is **aligned to color**, so pixel `(u,v)` indexes the same point in both
images. Camera endpoints never block robot motion. Needs `pyrealsense2`
(installed user-level; the server extends `sys.path` to find it under sudo).

Default stream: **848×480 @ 15 fps** (both color and depth — matches archived
scans / hand-eye calibration FOV; `ppx≈428`).

- `GET /camera/info` — status, serial, `depth_scale_m`, color intrinsics (`fx, fy, ppx, ppy`, coeffs), frame age.
- `GET /camera/config` — no params: current config + supported (w, h, fps) modes. With `width=&height=&fps=`: restart the stream with the new mode, validated against the device — on failure the previous config is restored (`400`).
- `GET /camera/start` / `GET /camera/stop` — start (idempotent; image endpoints auto-start) / release the USB device.
- `GET /camera/color?format=jpg|png&quality=85` — latest color frame; `format=png` is **lossless** (archival / segmentation). Headers `X-Frame-Id` / `X-Frame-TS` identify the frameset.
- `GET /camera/depth` — latest aligned depth as **16-bit PNG in millimeters** (0 = no data; lossless). Same `X-Frame-Id` / `X-Frame-TS` headers for consistency checks.
- `GET /camera/frame` — color + depth from the **same frameset** in one request (no frame-apart risk): compressed `.npz` with `color_bgr`, `depth_mm`, `frame_id`, `ts`, `fx fy ppx ppy`, `depth_scale_m`. Load with `numpy.load`.
- `GET /camera/depth/preview?max_m=4.0` — colorized depth JPEG for humans (black = no data).
- `GET /camera/depth_at?u=&v=&win=5` — median depth (m) in a window at pixel `(u,v)` plus the deprojected 3D `point_camera_m` (camera frame: x right, y down, z forward).

> D435 minimum range is ~0.28 m at 640×480 — closer surfaces (and shiny metal)
> return no depth (0 / black in the preview).

#### Optional: raw left/right infrared images (extra feature, off by default)

Start the server with `FRANKA_CAMERA_IR=1` to also stream the D435's two
infrared imagers (the stereo pair the depth is computed from). Without it,
nothing changes: no IR streams are opened and these endpoints do not exist.

All of the D435's infrared formats are available, switchable at run time:

| Format | Resolutions | Depth | Notes |
|---|---|---|---|
| `y8` (default) | 424×240 … 1280×720, 6–90 fps (848×480 @ 15 by default) | yes, same resolution and rate | 8-bit, rectified by the camera |
| `y8` | 1280×800 (full sensor), 6–30 fps | no (depth has no such size) | 8-bit, rectified |
| `y16` | 640×400, 1280×800 @ 15 fps | no | 16-bit, **unrectified** calibration format; the SDK gives no intrinsics |

Color stays on in every mode. IR images are **not** aligned to color.

- `GET /camera/ir?side=left|right` — one IR image as lossless PNG (8-bit in `y8`, 16-bit in `y16`). Headers `X-Frame-Id` / `X-Frame-TS` (same ids as color/depth), `X-IR-Format`, `X-IR-Emitter` (on/off).
- `GET /camera/ir_pair` — left and right from the **same frameset** as compressed `.npz`: `ir_left`, `ir_right` (uint8 or uint16), `ir_format`, `frame_id`, `ts`, `emitter_enabled`, intrinsics (`left_fx` … `right_ppy`; NaN when unrectified), `right_to_left_rotation` (column-major), `right_to_left_translation_m`, `baseline_m`.
- `GET /camera/ir/modes` — every infrared mode the camera offers.
- `GET /camera/ir/config` — the current mode; with `format=y8|y16&width=&height=&fps=` switch it. The stream restarts (~1 s), the mode is checked against the device and the previous one is restored on failure (400). While depth is off, the depth endpoints answer 503 and say so.
- `GET /camera/emitter[?on=0|1]` — read or switch the IR dot projector. Off: clean IR images (no dot pattern); on (default): better depth on textureless surfaces.
- `GET /camera/info` then also contains `infrared_mode` and `infrared` (intrinsics, extrinsics, baseline, emitter state).

Raw stereo capture and depth-camera settings (same `FRANKA_CAMERA_IR=1`):

- `GET /camera/raw_burst?n=30` — n consecutive raw framesets (1–120) as `.npz`: `ir_left`, `ir_right` (n×480×848 uint8, Y8 rectified), `depth` (n×480×848 uint16, raw device units taken **before** alignment, no filters, pixel-registered to `ir_left`), `frame_numbers` / `timestamps_ms` (n×3), `info_json` (per-frame metadata — `null` where the camera does not report it, never guessed —, intrinsics of left/right IR and depth, baseline, `depth_scale_m`, advanced-mode JSON, firmware, model, serial, number of dropped framesets, device settings read before and after). Needs the default `y8` 848×480 mode.
  **One row = one exposure:** the three hardware frame timestamps are identical; framesets where they differ are dropped and counted. On this machine the camera's per-frame metadata (UVC metadata) is not available, so the SDK's frame numbers are host-side counters per stream: they are reported as delivered, but can differ by a constant between depth and IR and must not be used to pair frames (`info_json.frame_counter_source` = `host`).
- `GET|POST /camera/depth_settings` — read / change `emitter_enabled`, `enable_auto_exposure` (1 = back to auto), `exposure` (µs), `gain`, `visual_preset` (`default`, `high_accuracy`, `high_density`, …; "High Accuracy" also works), `laser_power` (mW), `depth_units` (m; `depth_scale` is read again). Values are read back from the device; unsupported or out-of-range → 400, nothing changed. The preset is applied first, then the rest. The complete original settings are saved before the first change; `POST /camera/depth_settings?restore=1` puts them all back (auto exposure last, because writing a manual exposure switches it off).
- `POST /camera/capture` — capture with **temporary** settings in steps (e.g. emitter on vs off), restored after each step.

Measured on this camera (D435, fw 5.17.0.10): baseline 50.04 mm; all modes above verified; `raw_burst?n=30` 3.9 s / 17 MB.


- `GET /state`
  Get current pose and gripper state. `gripper`: 1 = open, 0 = closed.
  ```json
  {
    "gripper": 1,
    "orientation": { "x": ..., "y": ..., "z": ..., "w": ... },
    "position":    { "x": ..., "y": ..., "z": ... }
  }
  ```

- `GET /health`
  Probe action-server reachability and internal lock state. Use when the API feels stuck.
  ```json
  {
    "move_server": true,
    "grasp_server": true,
    "lock_busy": false,
    "last_error": null
  }
  ```

### Force (end-effector force visualization)

Visualizes the robot's estimated **external** end-effector wrench (from
`/franka_state_controller/F_ext`, expressed in the `panda_K` frame) as two RViz
arrows — a **force** arrow (green→red) and a **torque/moment** arrow
(blue→magenta) — each with a magnitude label, and exposes the values over HTTP.
Use it to see, e.g., the weight of a grasped object and, for a long/off-center
object, the moment it exerts on the wrist.

> Note: `F_ext` is an *estimate* derived from the joint-torque sensors minus the
> robot's dynamic model, not a wrist force/torque sensor reading. Its residual
> (a few N, a few tenths of N·m) **drifts with arm configuration and motion
> history (joint friction/stiction)**, so the same TCP pose can read differently.
> Treat it as good for contact/collision sensing, not precision metrology, and
> re-tare after large pose changes.

- `GET /force`
  Current external wrench. Returns raw/net `force` and `torque` (net = after
  tare), their magnitudes, `lever_arm` (`|net torque| / |net force|`, ≈ the
  CoM/contact offset from the EE in meters; `null` when force ≈ 0), `frame_id`,
  and `tared`. Lock-free — never blocks on (or blocks) robot motion. `503` until
  the first wrench arrives.
  ```json
  {
    "available": true,
    "frame_id": "panda_K",
    "raw_force":  { "x": 1.5, "y": 0.6, "z": -2.8 },
    "net_force":  { "x": 1.5, "y": 0.6, "z": -2.8 },
    "baseline_force": { "x": 0.0, "y": 0.0, "z": 0.0 },
    "magnitude": 3.2, "raw_magnitude": 3.2,
    "raw_torque":  { "x": -0.22, "y": -0.16, "z": -0.15 },
    "net_torque":  { "x": -0.22, "y": -0.16, "z": -0.15 },
    "baseline_torque": { "x": 0.0, "y": 0.0, "z": 0.0 },
    "torque_magnitude": 0.31, "raw_torque_magnitude": 0.31,
    "lever_arm": 0.098,
    "tared": false
  }
  ```

- `GET /force/tare` / `GET /force/untare`
  Zero / restore the baselines. The estimate carries a non-zero residual with
  nothing held, so **tare with an empty gripper**, then grasp an object to see
  its weight (and moment) on its own. `tare` snapshots **both** force and torque
  baselines; `untare` clears them. `503` if no wrench has arrived yet.

- `GET /force/config?scale=&threshold=&max_force=&torque_scale=&torque_threshold=&max_torque=`
  Tune the visualization (all optional). Force: `scale` = arrow length per
  Newton (default 0.02), `threshold` = hide below this magnitude (default 0.5),
  `max_force` = color saturates to red at this (default 20). Torque:
  `torque_scale` = arrow length per N·m (default 0.15), `torque_threshold`
  (default 0.05), `max_torque` = color saturates to magenta at this (default 2).
  Scales and `max_*` must be `> 0`, thresholds `>= 0`; bad or non-finite values
  return `400`.

**Viewing it in RViz:** add a **MarkerArray** display on topic `/franka_ee_force`
(Displays → Add → "By topic" → `/franka_ee_force`). Two arrows sit at the
end-effector: the **force** arrow (green→red, label in N) points along the
force; the **torque** arrow (blue→magenta, label in N·m) points along the moment
axis (right-hand rule). Each scales with magnitude and hides below its
threshold. Any Fixed Frame works (`panda_K` is in the TF tree).

### Payload identification & residual compensation

Estimate a grasped object's mass/CoM and compensate the pose-dependent `F_ext`
residual. `F_ext` is *estimated* (no wrist FT sensor), ~3–5 N floor that drifts
with arm configuration.

- `GET /force/identify/empty` → `GET /force/identify/loaded` → `GET /force/identify/compute`
  Multi-pose payload identification. `empty` (gripper empty) visits 5 wrist-perturbed
  configs and records the per-pose residual (also installs it as a compensation
  table); then grasp the object and call `loaded` (same configs); `compute` returns
  `mass_kg`, `com_offset_K_m`, per-pose `dF`. Motion routines honor `/control/stop`.
- `GET /force/compensate?on=1/0`
  Enable/disable pose-dependent residual compensation (needs an `identify/empty`
  first). When on, `/force` subtracts the nearest calibrated config's residual so
  `net_force` is the true external/added force — accurate only near the calibrated
  poses. `409` if no calibration.

> `F_ext` **sign**: a hanging object's `raw_force` points along −`panda_K` z
> (opposite gravity-in-EE). Direction checks should use `abs(dot(u_load, gravity))`.

### Control

- `GET /control/plan_cartesian_path?x=<float>&y=<float>&z=<float>`
  Plan and execute a straight-line Cartesian path to the target.
  Optional query params shared with `plan_joint_path`:
  - `auto_recover=0/1` (default 1) — on execute failure, call `/franka_control/error_recovery` and retry
  - `max_retries=N` (default 1) — retries after recovery
  - `preserve_orientation=0/1` (default 1) — keep current wrist orientation vs. reset to canonical `(1,0,0,0)`. Set to 0 when you want the wrist to re-orient.
  - **Explicit TCP orientation target** (overrides `preserve_orientation`): either `roll=&pitch=&yaw=` (degrees, base frame, `sxyz`; gripper straight down = `180,0,0` — `/state.rpy_deg` shows the current values) or a quaternion `qx=&qy=&qz=&qw=`. Partial input returns `400`. For an in-place reorientation call `plan_joint_path` with the current x,y,z (the web UI's "Set orientation" button does exactly this).
  Response includes `outcome`, `attempts`, `recovery_triggered`, `recovery_succeeded`, `fraction`, and (on failure) `last_error` and `moveit_error`.

- `GET /control/plan_joint_path?x=<float>&y=<float>&z=<float>`
  Plan and execute a joint-space path (Pilz LIN with OMPL fallback). Accepts the same auto-recovery and orientation query params as `plan_cartesian_path`.

- `GET /control/go_to_gripper_state?width=<float>`
  Move the gripper to the specified width (meters).

- `GET /control/gripper_open` / `GET /control/gripper_close`
  MoveIt-based gripper control — shortcut for opening (0.1 m) / closing (0.01 m). No force feedback.

- `GET /control/gripper_open_force?width=<m>&speed=<m/s>&timeout=<s>&auto_recover=0/1&max_retries=N`
  Force-based open via `/franka_gripper/move`. Timeout defaults to 10 s; returns 504 on timeout.
  Shares the recovery wrapper with `/control/gripper_grasp` (same query params, same response fields: `outcome`, `attempts`, `recovery_triggered`, `recovery_succeeded`).

- `GET /control/gripper_grasp?width=<m>&speed=<m/s>&force=<N>&eps_in=<m>&eps_out=<m>&timeout=<s>&auto_recover=0/1&max_retries=N`
  Force-based grasp via `/franka_gripper/grasp`. Use `width=0.0` to close until contact; widen `eps_out` (e.g. 0.08) for unknown object widths to get correct success reporting.
  On failure (timeout or action-reported failure), the wrapper optionally calls `/franka_control/error_recovery` and retries up to `max_retries` times.
  **For transit scenarios** (gripper is holding an object mid-transport and you're issuing a new gripper action), pass `max_retries=0` to guarantee no reset-and-retry that might disturb the grasp.
  Outcomes: `success`, `action_timeout` (504), `action_failed` (500), `recovery_failed` (500), `server_unreachable` (503).

- `GET /control/stop`
  Stop any ongoing motion and clear the current plan. Sets a stop flag that suppresses the auto-recovery retry, so the in-flight motion request returns `outcome: stopped` (not `execute_failed`) and does not resume.

- `GET /recover`
  Trigger Franka automatic error recovery. Returns 504 if recovery doesn't complete within 15 s.

### Simulation (planning scene)

- `GET /simulation/add_box` / `GET /simulation/remove_box`
- `GET /simulation/attach_box` / `GET /simulation/detach_box`

See *Current State* below — this API is basic and has known limitations.

## Usage

1. **Start ROS + MoveIt** (one command brings up both the FCI driver and `move_group`):
   ```bash
   sudo -E roslaunch panda_moveit_config franka_control.launch robot_ip:=192.168.1.100
   ```
   - Uses `panda_moveit_config`'s `franka_control.launch`, **not** the one from the `franka_control` package (that one doesn't start `move_group`, and `restful.py` will hang on `waitForService`).
   - `sudo` is required because Franka's FCI needs realtime scheduling permissions.
   - Omit `robot_ip:=...` for simulation mode.

2. **Run the server:**
   ```bash
   python3 python/restful.py
   ```

3. **Call an endpoint:**
   ```bash
   curl -i "http://172.26.0.212:5000/health"
   curl -i "http://172.26.0.212:5000/control/plan_cartesian_path?x=0.3&y=0.4&z=0.3"
   ```

## Configuration

Server bind host and port are configurable via environment variables (defaults shown):

| Variable | Default | Notes |
|---|---|---|
| `FRANKA_RESTFUL_HOST` | `172.26.0.212` | Use `0.0.0.0` to bind all interfaces, `127.0.0.1` to lock to localhost |
| `FRANKA_RESTFUL_PORT` | `5000` | |
| `FRANKA_RESTFUL_DEBUG` | `1` | `0` disables Flask debug + the auto-reloader. The reloader re-imports the module in a child process; singletons (e.g. the force publisher) are guarded to build only in the serving process so RViz sees a single `/franka_ee_force` publisher. |

Example:
```bash
FRANKA_RESTFUL_HOST=0.0.0.0 python3 python/restful.py
```

## Requirements

- Python 3
- Flask
- ROS Noetic (or compatible) with:
  - `franka_ros` / `franka_control`
  - `panda_moveit_config`
  - `moveit_commander` (Python bindings)

## Current State

Some parts of this codebase are known-limited or known-broken. Expect follow-up work:

- **`python/handshake_server.py` — legacy.** A FastAPI state-variable bridge on port 5001. Poll-loops over HTTP back into `restful.py`. Its original use case may no longer apply; kept in place pending a decision to delete or rewrite.
- **Gripper auto-recovery** — implemented as a generic retry wrapper (`_gripper_action_call`). On failure or timeout, optionally calls `/franka_control/error_recovery` and retries the action. Default is one retry. **Context-awareness is the caller's responsibility:** for transit scenarios (gripper already holding an object mid-transport), pass `max_retries=0` to avoid a reset-and-retry that could disturb the grasp.
- **Simulation / scene API — basic.** `/simulation/add_box` hardcodes a single fixed-size cube; `self.box_name` is a single slot that `add_floor()` overwrites, which can cause `/simulation/remove_box` to remove the wrong object. No shape/size/pose parameters. Scene mutations don't take the motion lock. Needs a dedicated redesign pass.

## Joint-space moves (`/control/goto_joints`)

```
curl "http://172.26.0.212:5000/joints"                                              # read (rad + deg, torque, limits)
curl "http://172.26.0.212:5000/control/goto_joints?joints=0,-45,0,-90,0,60,45&unit=deg&dry_run=1"   # preview
curl "http://172.26.0.212:5000/control/goto_joints?joints=0,-45,0,-90,0,60,45&unit=deg"             # move
curl "http://172.26.0.212:5000/control/goto_joints?j7=1.2"                          # change one joint only
```

Planned with Pilz PTP (straight line in joint space, every joint moves
monotonically; OMPL RRTConnect fallback). `velocity` 0.01..0.5 (default 0.2).
The target must be more than 0.02 rad inside the limits (400
`target_near_limit`), and the big-swing guard applies (409 `plan_too_large`
over 100° on J1..J6; `max_joint_travel_deg` to override). `dry_run=1`
returns the planner, duration and per-joint travel without moving.
`/control/stop` and `/control/resume` work as for the other motions.

## This robot's tool (read first)

This Panda has a 20 mm flange adapter, custom fingers and a wrist RealSense D435,
all modelled in the URDF / planning scene since 2026-10-12. The TCP the API
uses is flange + 0.1234 m (stock: 0.1034), i.e. the same TCP target now puts
the hand 2 cm higher than before. See [`docs/robot_setup.md`](docs/robot_setup.md)
for frames, dimensions, the collision model and what clients must adjust.

## Scene API v2 and plan-only checks (`/scene/batch`, `/plan/*`)

For clients that push whole reconstructed scenes (pipeFit) and need
plan-only checks. Nothing under `/scene/*` or `/plan/*` moves the robot or the
gripper. Planning uses move_group's stateless services, so `/plan/*` does not
take the motion lock.

| Endpoint | What it does |
|---|---|
| `GET /scene/info` | planning frame (+ transform to `panda_link0`), URDF/SRDF sha256, groups, `scene_version`, `scene_hash`, `namespace_hashes`, `dirty`, limits, shape types, wrist-camera box, hash spec |
| `POST /scene/batch` | one namespace, `mode` replace / upsert / remove. Fully validated first (any error -> 4xx, scene untouched), then **one** PlanningScene diff, `success` checked and the scene read back; on failure the old state is re-applied, if that fails too the namespace is marked dirty (504 `apply_unconfirmed`) |
| `GET /scene/objects?namespace=&geometry=1` | v2 listing (without these params the old format is unchanged) |
| `DELETE /scene/namespaces/<ns>` | remove a namespace (batch and legacy objects alike); `if_version`, `force_detach` |
| `POST /plan/check_state` | `{joints:[7] \| use_current, gripper_width_m}` -> `valid`, `contacts [{a, b, depth_m, point}]`, `joint_limit_margin_ok` |
| `POST /plan/dry_run` | target `pose` / `joints` / `cartesian`; planner `RRTConnect` (ompl), `PTP` / `LIN` (pilz, pipeline set explicitly); returns the trajectory, duration, per-joint travel, final TCP pose, `would_be_rejected {target_near_limit, near_limit, too_large}`, and an interpolated recheck (`max_step_rad` 0.01) `trajectory_valid` + `contacts`; `plan_id` kept 10 min |
| `POST /plan/ik` | `{pose, seeds, n_solutions, avoid_collisions, gripper_width_m}` -> distinct configurations from the analytic IK (q7 sweep), each collision-checked, nearest to the first seed first |
| `POST /plan/check_trajectory` | `{points [[7]] \| [{t, q}] \| plan_id, max_step_rad, gripper_width_m}` -> `valid`, `first_invalid_index`, `first_invalid_t`, `contacts` |
| `POST /plan/dry_run_sequence` | `{start, gripper_width_m, defaults, steps: [{plan: {...}} \| {gripper_width_m} \| {attach: {id, link, touch_links}} \| {detach: {id}} \| {acm: {entries}}]}`; each step starts where the previous ended, stops at the first failure. attach carries the object in the planning start state; the object's world copy and ACM entries are changed only temporarily under the motion lock and restored in one confirmed diff (failure -> dirty) |
| `POST /scene/objects/<id>/attach`, `/detach` | one confirmed diff (MoveIt-version independent), state updated only after MoveIt accepted it; detach records where MoveIt put the object; also used for legacy objects |
| `GET/POST/DELETE /scene/acm` | allowed pairs; `POST {entries:[{a, b, allowed}]}` reads, merges and writes the whole ACM back, remembering each pair's original value; `DELETE ?namespace=` restores them. SRDF/default entries untouched; entries of removed objects are dropped |
| `GET/POST /scene/padding` | robot-link padding vs world (`{default_m, links}`), persisted |
| `GET /scene/snapshot?namespace=` | complete canonical scene (geometry, meta, client ACM entries, padding, hashes) |
| object `color: [r, g, b, a]` in `/scene/batch` | RViz colour (0..1). Not part of the hash; a colour-only change does not bump the version. Display-only: MoveIt 1 drops colours from its own scene right after publishing them to RViz, so `/get_planning_scene` may not show them -- `GET /scene/objects` does. The API re-sends the full colour table every 2 s and after attach/detach (walls and ceiling included) |
| `GET /scene/unreferenced?prefix=pipefit/meshes&older_than_s=600` | files in `/files` no object or model references; recently used/uploaded ones are marked protected |
| `POST /scene/cleanup` | `{prefix, older_than_s: 600, dry_run: true, models: false}` -- deletes unreferenced, unprotected files (dry run by default) and, with `models`, legacy models no object uses |
| `GET /robot/tf?from=&to=[&joints=]` | nominal FK between two robot links (current or given joints) |
| `GET /robot/description` | URDF, SRDF (+ sha256), joint limits, groups, links |

Objects: `{"id": "pipefit.<scene_id>.<obj>", "frame_id": "panda_link0", "pose":
{"position": [x,y,z], "orientation": [qx,qy,qz,qw]}, "shapes": [...]}`; ids match
`[A-Za-z0-9][A-Za-z0-9._-]{0,63}`, the namespace is everything before the last `.`
and is hierarchical; `builtin` and `manual` are reserved. Shapes (pose relative
to the object): `box` `size [x,y,z]`, `sphere` `radius`, `cylinder` `radius,
length` (axis = shape z, centred), `mesh` `file` (path in `/files`), `scale`,
optional `sha256`. Quaternions are normalised and made w >= 0; rpy is not accepted.
Identical content returns `unchanged: true` without bumping the version;
`if_version` gives optimistic locking; `validate_only: true` checks without committing.

`scene_hash` additionally covers client ACM entries and padding:
`sha256(json({"objects": [per-object dicts], "acm": [[a, b, allowed], ...] sorted, "padding": {"default_m", "links"} (%.6f strings) | null}))`.

**Hash** (clients can verify `namespace_hash` locally):

```python
def f(v, d):                       # number -> string, no "-0.000"
    s = "%.*f" % (d, v); return s[1:] if s.startswith("-") and float(s) == 0 else s
def pose(p):                       # normalise quaternion, w >= 0
    q = p["orientation"]; n = sum(x*x for x in q) ** .5; q = [x/n for x in q]
    q = [-x for x in q] if q[3] < 0 else q
    return {"position": [f(x, 6) for x in p["position"]], "orientation": [f(x, 9) for x in q]}
def dims(s):
    return {"box": s["size"], "sphere": [s["radius"]], "cylinder": [s["radius"], s["length"]],
            "mesh": [s.get("scale", 1.0)]}[s["type"]]
def namespace_hash(objects):       # objects as sent (with mesh sha256 filled in)
    out = [{"id": o["id"], "frame_id": o.get("frame_id", "panda_link0"), "pose": pose(o["pose"]),
            "attached_link": None,
            "shapes": [{"type": s["type"], "dims": [f(x, 6) for x in dims(s)],
                        "pose": pose(s.get("pose") or {"position": [0, 0, 0], "orientation": [0, 0, 0, 1]}),
                        "mesh_sha256": s["sha256"] if s["type"] == "mesh" else None} for s in o["shapes"]]}
           for o in sorted(objects, key=lambda o: o["id"])]
    return "sha256:" + hashlib.sha256(json.dumps(out, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
```

**Safety rules**
- *S1*: `/scene/*` and `/plan/*` never execute or touch the gripper.
- *S2*: a commit holds the motion lock, so motion endpoints get 409 meanwhile; any `/control/*` call may pass `expect_scene_version` (409 `version_conflict` if stale).
- *S4*: while any namespace is dirty, every `/control/*` endpoint except `/control/stop` (and `dry_run=1`) returns 409 `scene_dirty`, until a successful batch or delete on that namespace fully re-synchronises it. Dirty is tracked per namespace, so a batch elsewhere does not clear it.
- *S5*: Flask debug/reloader is OFF by default (`FRANKA_RESTFUL_DEBUG=1` to enable): restart the server after code changes.
- *S6*: scene state lives in `state/` (`FRANKA_STATE_DIR`), not in the `/files` store; the old `data/scene.json` is moved there once.
- No API token (decided 2026-10-11, lab network only).

**Wrist camera**: one built-in object `wrist_camera` attached to `panda_hand`
at startup (namespace `builtin`, cannot be removed through the API), all in the
TCP frame:
- the D435 itself: Intel's own collision box (realsense2_description, 25.05 x 90
  x 25 mm) + 2 mm per side, placed by pipeFit's hand-eye calibration: size
  0.029 x 0.094 x 0.029 m, centre (-0.031, 0.0005, -0.0435);
- its 3D-printed mount (`python/models/panda_realsense_D4xx.stl`, from
  mvp_grasp) as a convex hull, on the hand's -x face with the wide end on the
  camera's back, as in the photo of 2026-10-12 (see `python/models/README.md`).

Mesh collision only tests surfaces: something entirely inside the mount hull is
not reported (irrelevant in practice). Override the camera box with
`FRANKA_WRIST_CAMERA_BOX="sx,sy,sz,cx,cy,cz"`, drop the mount with
`FRANKA_WRIST_MOUNT=0`, or everything with `FRANKA_WRIST_CAMERA=0`.

## File store (`/files`)

A sandboxed HTTP file store on the same server, so other machines (the object
detector, a laptop) can push CAD models that `/scene/models` will reference by
path. Root is `data/` (env `FRANKA_FILES_ROOT`), per-file limit 100 MB
(`FRANKA_FILES_MAX_BYTES`), quota 2 GB (`FRANKA_FILES_QUOTA_BYTES`).

```
curl -T part.stl http://172.26.0.212:5000/files/cad/part.stl      # upload (PUT raw body)
curl http://172.26.0.212:5000/files/cad                           # list a directory (JSON)
curl "http://172.26.0.212:5000/files?q=*.stl"                     # recursive glob search
curl -O http://172.26.0.212:5000/files/cad/part.stl               # download (ETag = sha256)
curl -X DELETE http://172.26.0.212:5000/files/cad/part.stl
curl -X POST "http://172.26.0.212:5000/files/cad?mkdir=1"
```

Paths are restricted to `[A-Za-z0-9][A-Za-z0-9._-]*` components under the root
(no `..`, no dotfiles); uploads are written to a temp file and renamed into place
so readers never see a partial file; `overwrite=0` refuses to replace. The web UI
(`/ui`) has a Files panel for browsing/upload/delete.

## CAD models in the planning scene (`/scene`)

Two layers: **models** (a mesh file from `/files`, parsed once) and **objects**
(instances of a model at a pose). Anything placed here is collision-checked by
MoveIt like the walls and ceiling, and shows up in RViz. State is persisted to
`data/scene.json` and re-applied at server start.

```
# register a model (STL exported in mm -> scale 0.001; convex_hull for heavy CAD)
curl -X POST -H 'Content-Type: application/json' http://172.26.0.212:5000/scene/models \
     -d '{"name":"bracket","file":"cad/bracket.stl","scale":0.001,"collision":"convex_hull"}'
# place it (pose in panda_link0; roll/pitch/yaw in degrees or qx..qw)
curl -X POST -H 'Content-Type: application/json' http://172.26.0.212:5000/scene/objects \
     -d '{"name":"bracket_1","model":"bracket","x":0.55,"y":-0.2,"z":0.02,"yaw":30}'
# detector: replace its whole set after every run (idempotent)
curl -X PUT -H 'Content-Type: application/json' http://172.26.0.212:5000/scene/objects/sync \
     -d '{"source":"detector","objects":[{"name":"det_1","model":"bracket","x":0.5,"y":-0.2,"z":0.02,"yaw":12}]}'
curl http://172.26.0.212:5000/scene/objects                  # everything, incl. built-ins
curl -X PATCH -H 'Content-Type: application/json' http://172.26.0.212:5000/scene/objects/bracket_1 -d '{"x":0.6}'
curl -X POST http://172.26.0.212:5000/scene/objects/bracket_1/attach    # carried by the gripper
curl -X POST http://172.26.0.212:5000/scene/objects/bracket_1/detach
curl -X DELETE http://172.26.0.212:5000/scene/objects/bracket_1
```

- Formats: STL / OBJ / DAE / PLY (all meshes in the file are merged with their
  node transforms). STEP/IGES are refused (415) — export to STL first.
- `sync` only touches objects tagged with its `source`; manual objects, built-in
  safety geometry and objects currently attached to the gripper are left alone.
  Unknown models come back as `404 unknown_model` with the list to register.
- Built-ins (`floor`, `virtual_wall_*`, `virtual_ceiling`) need `force=1` to delete.
- Scene mutations wait up to 5 s for the motion lock (409 `busy` otherwise) so the
  world never changes under a running plan.
- Detailed CAD makes collision checking slow; prefer `collision=convex_hull` or
  a decimated mesh (triangle counts are reported on registration).

## Notes

- **Virtual safety walls + ceiling**: at startup two transparent red walls are added
  to the planning scene at `x = -0.30` and `y = -0.45` (base frame), fencing the arm
  into the working quadrant (the x wall is tight so the wrist cannot swing back
  over the base), plus a ceiling slab whose underside is 5 cm below the
  real ceiling (`VIRTUAL_CEILING_Z = 1.13` m above the base). MoveIt rejects any plan
  that would sweep a link into the regions where people stand or into the ceiling.
  Adjust in `add_virtual_walls()` / `VIRTUAL_CEILING_Z` (franka.py). If the arm is
  already inside the slab when the server starts (e.g. after bumping the ceiling),
  planning from that start state fails — hand-guide it down first.
- **Big-swing guard** (2026-09-17): every motion endpoint rejects a plan whose
  cumulative travel on any joint (except wrist roll J7) exceeds `max_joint_travel_deg` (default 100°,
  `MAX_JOINT_TRAVEL_RAD` in franka.py) with `409 plan_too_large` and the per-joint
  travel, instead of letting a sampling planner spin the base / flip the elbow.
  Pass a bigger value (or `0` to disable) when a large move is intended. Joint-space
  goals for the OMPL planners are solved with the analytical Panda IK
  (`panda_ik.py`, He & Liu 2021) swept over the redundant wrist roll, so every
  configuration for the pose is enumerated and the one closest to the current
  joints (base/elbow weighted 2×, wrist roll 0.15×, all ≥0.05 rad from limits,
  collision-checked) is used — the wrist absorbs yaw changes instead of the base
  swinging. KDL `/compute_ik` is the fallback. The least-travel of 3 plans is executed.
- The API must run in a shell with ROS sourced (`source /opt/ros/noetic/setup.bash` + your workspace).
- Motion endpoints serialize via a non-blocking lock — concurrent motion requests get 409 "Robot is busy" rather than queuing.
- Motions apply an orientation path constraint (±0.5 rad) to prevent mid-path IK flips. Constraint is suppressed when `preserve_orientation=0` (so the wrist is allowed to freely reorient to the new target).
- Motion endpoints auto-recover from reflex errors by default: on execute failure, `/franka_control/error_recovery` is called and the motion is retried once (configurable via `max_retries`). Recovery status is surfaced in the response (`recovery_triggered`, `recovery_succeeded`, `attempts`).
- Auto-recovery is suppressed for **user-initiated stops** (two kinds):
  - `GET /control/stop` → motion request returns `outcome: stopped`.
  - **Pushing the robot by hand** → triggers a `cartesian_reflex` or `joint_reflex`, which the wrapper classifies as external-force and reports as `outcome: stopped_external_force`. Robot does not resume when you let go.
  - Other reflex types (e.g. `joint_motion_generator_position_limits_violation`) are still auto-recovered because they represent controller-internal violations worth retrying.
