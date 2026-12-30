# PC teleoperation

Complete the [host build and robot setup](../../../README.md). The PC app uses
three fixed V4L2 cameras. Front and side can each be the main control view.
Top provides a live overview. Each camera must support the requested MJPEG
capture mode at 30 fps.

| View | Device environment variable | Calibration profile | Live frame |
| --- | --- | --- | --- |
| Front | `TELEOP_CAMERA_FRONT` | `video6` | 1280 × 720 |
| Side | `TELEOP_CAMERA_SIDE` | `video4` | 640 × 360 |
| Top | `TELEOP_CAMERA_TOP` | `video2` | 640 × 360 |

The profile names are stable identifiers. Linux can assign different video
numbers on every boot. Identify each camera by physically checking the image
before calibration. Put your own device paths in an ignored `.env` file at the
repository root and source it in every terminal that needs cameras.

```bash
ls -l /dev/v4l/by-id/
# Example .env contents, replace each placeholder with its own device.
export TELEOP_CAMERA_FRONT=/dev/v4l/by-id/REPLACE_FRONT
export TELEOP_CAMERA_SIDE=/dev/v4l/by-id/REPLACE_SIDE
export TELEOP_CAMERA_TOP=/dev/v4l/by-id/REPLACE_TOP
```

Follow the [camera calibration guide](../../../calibration/external/README.md).
The GUI requires both front and side calibrations, even if you plan to use
only one main view. Keep the same optical field of view at the scaled sizes.
A cropped image needs a matching calibration.

## Operate

From the repository root, with the robot driver running, the TCP guard valid
and calibration processes stopped, launch the GUI in a separate terminal.

```bash
source .env
scripts/teleop.sh pc
```

Check the camera roles, live feedback, robot program and speed setting.
Select **Enable Teleop**, then focus the main view. Switching views clears
the pending input and changes the motion axes to match the selected view.

| Control | Action |
| --- | --- |
| Left drag | Move in the main image plane at current optical depth |
| Wheel up / down | Move away from / toward the selected camera |
| Q / E | Roll around the tool's local Z axis |
| W / S | Pitch up / down about the view's horizontal axis |
| A / D | Yaw left / right about the view's vertical axis |
| Space / Tab | Close / open the calibrated gripper |
| Hold or Clear Pending | Clear pending Cartesian targets and request a Servo pause |
| Speed | Change the UR speed slider |

Edit [application.yaml](config/application.yaml) for input settings and
[lab_three_rgb.yaml](config/cameras/lab_three_rgb.yaml) for capture modes.
Rebuild after editing packaged files. For a missing image, check device
permissions, capture mode, USB bandwidth and whether a tracker still owns the
camera. For an incorrect projection, stop and check camera identity, mount,
intrinsics, hand-eye frames and the active TCP before resuming.
