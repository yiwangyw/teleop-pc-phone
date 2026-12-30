# Camera calibration

Use the [host environment](../../README.md) and run commands from the repository
root. The ChArUco board is shared by the PC and phone. For Android, follow
the [phone capture workflow](../../ros2_ws/src/android_moba_teleop/README.md)
after printing the board.

## Print the intrinsic target

```bash
conda activate teleop_fps_py312
python calibration/intrinsic/generate_charuco.py
```

Print `charuco_output/charuco_A4.pdf` at 100% with scaling disabled. Measure
the 5 × 7 board before use. Squares should be 30 mm and markers 22 mm.
The full grid measures 150 × 210 mm. Mount it flat.

## Calibrate the PC cameras

Set the [PC camera environment variables](../../ros2_ws/src/multiview_teleop/README.md).
Start with front, then repeat with side using the second set of assignments.
Use a fresh photo folder for each calibration. Top is preview only.

```bash
source .env
role=front
profile=video6
device="${TELEOP_CAMERA_FRONT:?Set the front device}"

# For the second run, replace the above three assignments with these.
# role=side
# profile=video4
# device="${TELEOP_CAMERA_SIDE:?Set the side device}"

base="calibration/intrinsic/$role"
python calibration/intrinsic/capture_photos.py --device "$device" --output "$base/photos"
```

Capture sharp 1920 × 1080 images with Space or S. Cover the image center,
edges and corners from varied distances and angles. Collect at least 15 views
then press Q. Check that focus and zoom remain fixed. Solve and review the
reported errors and rejected frames before proceeding.

```bash
python calibration/intrinsic/calibrate_camera.py \
  --photos "$base/photos" --output "$base" \
  --yaml-name "camera_${profile}_intrinsics.yaml"
```

## Register each fixed camera to the robot base

Use the [robot checks](../../README.md) first. Secure an AprilTag **tag36h11,
ID 0** rigidly to the tool. The black square must measure 80 mm across for
the supplied configuration. The tracker needs to see the entire tag.
Keep the TCP, camera and tag mounts unchanged throughout the procedure.

```bash
export TELEOP_HANDEYE_CAMERA_PROFILE="$profile"
calibration/external/run_external_calibration.sh profile
calibration/external/run_external_calibration.sh launch
```

Confirm the printed device, intrinsic file, optical frame and calibration
name match the physical view. For manual collection use the pendant under
the approved cell procedure. At each stationary pose verify tag tracking
and click **Take Sample** once. Collect at least 10–15 poses with independent
rotation about multiple axes. Review results on held-out poses.

An optional MoveIt sampler is included. With the tracker and calibration GUI
running, start with `calibration/external/run_external_calibration.sh plan`
in another terminal. Review the proposed motion and workcell clearance.
**The `sample` command can move the real arm.** It asks for typed confirmation
for each move, sample and optional return. Keep the operator at the controls.

Compute and save the result in the easy_handeye2 GUI. The launch uses
`eye_on_base`, base frame `base`, tool frame `ezgripper_tcp` and tracking frame
`camera_<profile>_optical_frame`. The expected files are under
`calibration/external/output/runtime_home/.ros2/easy_handeye2/calibrations/`,
named `ur3e_external_video6.calib` and `ur3e_external_video4.calib`.
Stop the calibration launch between cameras. Never relabel a calibration
from a different frame, camera or tool.
