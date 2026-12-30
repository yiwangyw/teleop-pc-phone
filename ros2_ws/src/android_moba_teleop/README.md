# Android MOBA teleoperation for the real UR3e

This package is a native-phone presentation adapter for the repository's existing
real-robot Cartesian stack. It does not contain IK, interpolation, a trajectory
buffer, or a controller publisher. Touch input is converted to a complete pose and
handed to `multiview_teleop`, which continues to publish
`/teleop/cartesian_target`, generate its buffered Cartesian reference, solve IK in
MoveIt Servo, and command
`/scaled_joint_trajectory_controller/joint_trajectory`.

The fixed phone rear camera is displayed locally by CameraX. Normal teleoperation
sends JSON controls only. JPEG frames leave the phone only while the operator has
explicitly selected calibration mode.

## Build and provision

Start with the [host setup and robot checks](../../../README.md).
The Android Studio project is [phone/](../../../phone/). Use JDK 21,
Gradle 9.6.0 and Android SDK 36. The app requires Android 10 or later.
With a local Gradle installation, build from the repository root.

```bash
gradle -p phone testDebugUnitTest lintDebug assembleDebug assembleDebugAndroidTest
```

Install the debug app on a dedicated device through Android Studio. Instrumented
tests use an in-memory test activity and can be run with
`gradle -p phone connectedDebugAndroidTest` on a test device.

Choose a private network and restrict inbound TCP 8765 and 8766 to the phone.
The gateway and calibration receiver bind all host interfaces by default.
Set `PC_LAN_HOST` to the reachable IP or DNS name of the PC, then run once.

```bash
scripts/provision_android_moba_tls.sh "${PC_LAN_HOST:?Set PC_LAN_HOST}"
```

Install only `.secrets/android_moba_teleop/ca.crt` as a user CA on the dedicated
device. The app trusts system and user-installed CAs. Keep both private keys
on the PC and transfer the operator token privately. In Settings enter
`wss://<PC_LAN_HOST>:8765` for control, `wss://<PC_LAN_HOST>:8766` for calibration,
the contents of `operator.token` and the physical rear camera ID. The phone stores
these settings in app-private preferences. Remove the CA when retiring the setup.

Match the camera ID in both YAML files under [config/](config/) and rebuild
after edits. The requested resolution is a preference. Calibration uses the
actual CameraX output dimensions. Generate and print the [ChArUco board](../../../calibration/external/README.md)
before continuing.

## Intrinsic calibration

Mount the phone rigidly before hand-eye calibration. Intrinsics can be captured
before an intrinsics file exists:

```bash
scripts/teleop.sh intrinsics
```

In the app select **CALIBRATE**. Show the ChArUco board throughout the image at
varied positions and angles. For each deliberately selected view, run this in a
second terminal with the ROS environment loaded via `scripts/teleop.sh shell`.

```bash
ros2 service call /android_phone_calibration/save_intrinsic_frame \
  std_srvs/srv/Trigger '{}'
```

Collect at least 15 sharp, diverse frames, then stop the receiver and run:

```bash
scripts/teleop.sh solve-intrinsics
```

The capture receiver locks to the first authenticated frame size, and the solver
infers that size from the photos instead of assuming `1920x1080`. Mixed-size photo
sets are rejected. Review the generated calibration report and rejection images.
Do not change the physical camera ID, CameraX resolution, or phone mount afterward.

## Base-to-camera calibration

Start the calibrated robot driver as in the [host guide](../../../README.md).
Attach tag36h11 ID 0 with a measured 80 mm black-square size to the controlled
tool as required by the existing eye-on-base workflow, then launch:

```bash
scripts/teleop.sh calibrate
```

Select **CALIBRATE** in the app. The phone receiver reuses the repository's AprilTag
detector, reads the required frame size from the intrinsic calibration, returns it
to the app, and publishes
`android_phone_camera_optical_frame -> tag_0`. The launch file uses the existing
`easy_handeye2` server with `base`, `ezgripper_tcp`, and eye-on-base settings. Use
the repository's confirmation-gated MoveIt sampler directly from another terminal:

```bash
# Mandatory collision/planning dry run; never moves the robot.
scripts/teleop.sh plan

# Physical motion and sampling; every move/sample still needs its typed confirmation.
scripts/teleop.sh sample
```

Compute the result in the easy_handeye2 GUI and save it as
`ur3e_android_phone`. The runtime configuration loads the resulting file directly
from the isolated calibration home.

For manual collection, move or jog the robot to each pose yourself, wait until it
is completely stationary and the app reports **Tag tracking**, then click
**Take Sample** once in the easy_handeye2 GUI. Use at least 10--15 poses with
substantial, independent roll, pitch, and yaw changes while keeping tag 0 fully
visible. The Android launch synchronizes the robot and phone transforms at their
newest shared TF timestamp and rejects data older than 1.0 second, so a lost or
stalled phone stream cannot silently become a sample.

## Real-robot operation

Stop the calibration launch and keep the driver and External Control program running.
Verify the calibrated TCP guard and clear the swept volume. Then run:

```bash
scripts/teleop.sh phone
```

Phone and desktop teleoperation do not apply the profile's fixed base-frame XYZ
workspace box. XY dragging, camera-depth adjustments, target publication, and
interpolated Servo references can cross those former boundaries. Finite-coordinate and positive
camera-depth checks, TCP validation, feedback/input timeouts, reference lead and
speed limits, MoveIt Servo collision/kinematic checks, and robot safety limits
remain in effect.

Connect from the fixed phone, verify PHONE, ROBOT, and PROGRAM are green, then use
ENABLE. The crosshair is the calibrated projection of `ezgripper_tcp`; after it
turns cyan, acquire the crosshair with a finger and drag it in the image plane at
the current robot-FK optical depth. The grab offset is preserved so the TCP does
not jump under the finger. The right slider integrates camera depth. The inner
ring drags TCP-local Roll; the four outer arcs hold fixed-view Pitch/Yaw (details
below). HOLD, disconnect, an expired input lease, or a motion fault clears phone
input and requests the existing backend hold/pause path. Input release stops new
increments; it does **not** imply instantaneous physical stopping. Existing
interpolation and safe deceleration remain responsible for motion already accepted.

For two-handed operation, the orientation wheel sits on the left and the depth
slider on the right, leaving the center open for TCP dragging. The left hand can
rotate while the right hand drags the TCP or adjusts depth. Each gesture keeps
its own pointer and can be released independently. Connect/Disconnect, Enable,
Hold, gripper, Settings and speed controls share a compact bottom row; action
buttons are 40dp high within the existing scaled 960×540 layout.

Calibration mode displays the acknowledged JPEG frame number, receive rate, and
frame size in the top strip. A rising frame number with a non-tracking tag status
means the WebSocket transport is healthy and the AprilTag is not being detected;
a frozen frame number or an acknowledgement-timeout message indicates the phone
Wi-Fi/TLS path is stalled.

## Fixed-view hybrid orientation (protocol v2)

There is one fixed, screen-aligned rear-camera view, with no view-selection or
view-switching control. All rings move the **end effector**, not the camera/image.

- Inner ring: touch establishes an angle only. Drag counterclockwise/clockwise
  to generate positive/negative relative Roll. A stationary finger generates
  nothing. Lift ends the gesture. Crossing ±π is wrapped to the shortest angular
  displacement. No absolute-angle-to-orientation mapping or hold-to-spin exists.
- Outer arcs: top Pitch Up, bottom Pitch Down, left Yaw Left, right Yaw Right.
  Each generates angular velocity while held, using the gateway's monotonic
  control-loop elapsed time, independent of touch-event frequency. Opposing
  buttons cancel. Directions do not reverse as the tool changes pose.
- Each pointer retains its initial region. An inner drag cannot become an outer
  press. Outer presses remain the same button even when dragged elsewhere.
  Multiple fingers on one arc keep it held until the last one lifts. Roll has
  one owner; another finger can use TCP translation or the depth slider.
- The 248dp control has a Roll annulus at radii 42–72dp, a visible gap, and four
  76° outer arcs at radii 86–118dp. Roll tracking allows radii 32–82dp; entering
  the center or leaving this band pauses tracking and requires a fresh baseline
  on re-entry. A >100ms touch-scheduling gap also resets the angle baseline.
  Circular arrows show drag direction and a highlighted point follows the finger.

### Frames, calibration and fixed direction reference

`B = base`; `E = ezgripper_tcp`; `V` has X screen-right, Y screen-up,
Z toward the observer. `q_BE` and all wire/documented quaternions are **xyzw**.
The existing Hamilton multiplication satisfies `R(q1 ⊗ q2) = R(q1) R(q2)`;
independent matrix tests verify the convention and the combined update:

```text
dq_V  = Q(view Y, yaw) ⊗ Q(view X, pitch)
q_new = normalize(q_BV ⊗ dq_V ⊗ inverse(q_BV) ⊗ q_target ⊗ Q(a_E, roll))
p_new = p_target
```

The target store is read under the existing session lock, never re-anchored to
lagging measured orientation for each increment. Android translation starts
retain the latest target quaternion while keeping the existing measured-position
and optical-depth anchor. The optional preservation flag defaults off for the
desktop controller. The desktop now uses the same hybrid axes from its own main
front-camera calibration: Q/E for TCP-Z Roll, W/S for view Pitch, and A/D for
view Yaw. Desktop Roll remains a held-key rate input.

**Roll axis:** `a_E = [0, 0, 1]`. In
`../ezgripper_description/urdf/ur3e_ezgripper.urdf.xacro`, the mount/body/finger
centers are at TCP Z = −0.178/−0.125/−0.035m and the body-to-TCP transform is
identity. The longitudinal direction is therefore TCP Z, also used by desktop Roll.
`roll_axis` is independently configurable and normalized at load time; neither
the captured `ezgripper_tcp_v1.yaml` nor any TCP/robot definition is changed.

**Fixed calibration:** the file
`calibration/android_phone/runtime_home/.ros2/easy_handeye2/calibrations/ur3e_android_phone.calib`
(relative to repository root) stores `T_BC`, mapping camera-optical coordinates
into base, despite the legacy adapter field name `base_to_camera`. The mapping's
forward/inverse point conversions and the eye-on-base easy_handeye2 publisher
(parent `base`, child optical frame) confirm this direction. For clockwise display rotation γ,
`R_BV = R_BC Rz(-γ) diag(1,-1,-1)`. The default is γ=0°.
The matrix converter may return the simultaneous sign-negated quaternion; `q`
and `−q` represent exactly the same rotation.
CameraX's **actual raw-image-to-preview transform** is classified, including its
determinant, and negotiated during connection. A reflected, skewed, non-quarter-
turn or mismatched preview is rejected; a mirror is never made into a quaternion.
The intrinsic file supplies the actual image size. Quarter-turn support is calibration/configuration
support, not a runtime view switch.

**Direction reference:** algebraic test pose `p_BE = (−0.35, 0, 0.30)m`,
`q_BE = q_BV`, so E is aligned to V and approach +Z points toward the observer.
At this reference, `pitch_sign = −1` tilts approach toward screen-up,
`yaw_sign = +1` tilts it screen-right, and `roll_sign = +1` turns E's X axis
counterclockwise for a counterclockwise finger drag. The signs are fixed at all
orientations. This is a mathematical reference, **not** an asserted reachable or
collision-free robot pose; never command it without planning/clearance checks.

### Parameters and stopping behavior

All gateway values are under `control` in `config/android_moba_teleop.yaml`:

| Parameter | Default | Meaning |
|---|---:|---|
| `pitch_speed_rad_s`, `yaw_speed_rad_s` | 0.1745329252 each | 10°/s outer-button rates |
| `pitch_sign`, `yaw_sign`, `roll_sign` | −1, +1, +1 | Fixed direction signs |
| `roll_sensitivity` | 1.0 | Tool radians per finger radian, no Δt multiplier |
| `roll_axis` | [0, 0, 1] | Approach unit axis in TCP frame |
| `max_increment_rad` | 0.0349066 | Combined increment cap, approximately 2° |
| `max_angular_speed_rad_s` | 1.0 | Combined angular-rate ceiling |
| `pause_reset_s` | 0.10 | Discard delayed increments and reset timing after pauses |
| `input_timeout_s` | 0.5 | Motion lease, independently of the 180s socket timeout |
| `depth_speed_m_s` | 0.05 | Existing depth slider speed |

The shipped phone configuration slows only the Pitch/Yaw buttons to 40% of
their previous rates. Roll keeps its 1:1 finger-to-tool angle mapping and the
original combined limits: a slow 20° inner-ring drag requests 20° of tool Roll
before limiting. Rebuild the ROS package and restart the `phone` launch after
changing this YAML; no Android APK update is needed.

`phone_camera.display_rotation_degrees_cw` defaults to 0. All rates must be finite
and positive; angular rates cannot exceed 1rad/s, increment cap cannot exceed
0.1rad, pause threshold cannot exceed 0.25s, and the input lease must be longer
than the pause threshold and no longer than 1s. Signs must be integers ±1 and the
Roll axis must be finite/nonzero. Defaults retain the existing 25Hz rotation,
50Hz target sampling and downstream 100Hz Cartesian reference loops.

Roll deltas enter a bounded per-tick accumulator and drain exactly once. The sum
of the three incremental angle magnitudes is capped by both increment and
elapsed-time angular-rate limits; excess is dropped, not queued. Rapid movement
may therefore rotate less than the finger's path. A normal lift preserves one
already-generated bounded final delta; touch cancellation drops it. Stationary
Roll cannot keep rotating. Scheduling pauses discard pending Roll and never
catch up missed outer-button time.

HOLD, cancellation, backgrounding (`ON_PAUSE`), connection loss and server disarm
reset pointer ownership. Backgrounding disconnects; foreground/reconnect needs
explicit ENABLE and new touches. The client also cancels after 0.5s without a
server response or a congested outgoing control queue. The server checks its
input lease *before* a late heartbeat can refresh it. Rejected target publication
disarms Android and clears the shared dirty-target retry; asynchronous backend
motion failures are latched until explicit enable. No orientation retry backlog
is retained across recovery. Translation, gripper open/close, robot speed, backend
interruption/interpolation, collision checks, joint limits and singularity
protection continue through the existing pipeline.

### Protocol migration

Install the v2 APK and rebuild/restart the v2 gateway together. A v1 hello or
event is explicitly rejected, not silently interpreted with changed semantics.
The v2 hello includes `display_rotation_degrees_cw` and `preview_mirrored`;
its acknowledgement returns those values plus `view_quaternion_xyzw`/`roll_axis`.
Orientation messages are `orientation_button_down/up` with `action`,
`roll_begin`, `roll_delta` with `delta_angle_rad`, and `roll_end` with optional
boolean `cancelled`. Event IDs are monotonically increasing; duplicates cannot
apply a delta twice. Existing translation, depth, gripper and speed event meanings
are retained. The calibration stream also uses protocol v2.
