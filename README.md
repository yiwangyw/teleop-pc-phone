# Teleop FPS · PC and Android

Control a UR3e with an EZGripper from a keyboard and mouse or a fixed Android
phone. Both interfaces run through the same ROS 2 Jazzy host. Choose **one**
operator at a time.

| Interface | What you need | Guide | Start after setup |
| --- | --- | --- | --- |
| PC | Linux desktop, three USB cameras, keyboard and mouse | [PC setup and controls](ros2_ws/src/multiview_teleop/README.md) | `scripts/teleop.sh pc` |
| Android | Linux host, fixed rear camera on an Android 10+ phone, private LAN | [Phone setup and controls](ros2_ws/src/android_moba_teleop/README.md) | `scripts/teleop.sh phone` |

The phone displays its own CameraX preview. It sends control events over TLS
and only streams JPEGs during calibration. The Android workflow needs no USB
cameras. The PC workflow needs no phone, Android SDK or TLS credentials.

## Build and test without hardware

Use Ubuntu 24.04 with the ROS 2 Jazzy apt repository configured, Conda, and
a clean shell without another ROS workspace sourced. Run commands from this
repository's root.

```bash
sudo apt install git build-essential cmake openssl python3-colcon-common-extensions \
  python3-pyqt5 python3-transforms3d ros-jazzy-desktop ros-jazzy-ur \
  ros-jazzy-moveit ros-jazzy-moveit-servo ros-jazzy-ros2controlcli
conda create -n teleop_fps_py312 python=3.12 pip
conda activate teleop_fps_py312
python -m pip install -r requirements/host.txt
scripts/teleop.sh build
scripts/teleop.sh test
```

The first build downloads the pinned easy_handeye2 revision into `.deps/` and
applies the [calibration patch](ros2_ws/patches/README.md). The host tests
check the installed workspace, then exercise source packages with synthetic
calibration and fake hardware. The [phone guide](ros2_ws/src/android_moba_teleop/README.md)
covers Gradle and the Android tests.

Use `scripts/teleop.sh shell` for an interactive shell with the ROS environment
loaded. Rebuild after changing Python, launch files or packaged YAML. Paths
beginning with `project://` resolve from the checkout containing `ros2_ws/`.
Rebuild if you move the checkout.

## Before connecting hardware

**Research software.** Both front ends omit the fixed XYZ workspace box in
the robot profile. Hold, releasing a control and disconnecting request software
responses. They cannot guarantee an immediate physical stop. The GUI and phone
can change the robot's speed slider. MoveIt Servo uses an approximate collision
model and cannot account for every obstacle.

A qualified operator must assess the complete installation, verify the payload,
active tool center point (TCP), safety planes, stopping distances and safeguards,
and keep the swept volume and gripper clear. Keep a physical emergency stop
accessible. Follow the [UR3e safety instructions](https://www.universal-robots.com/manuals/EN/PDF/SW5_26/user-manual-UR3e-PDF_online/710-943-00_UR3e_User_Manual_en_Global.pdf)
for the installed controller version. Use an isolated control network and one
command source. Verify directions at reduced speed before normal operation.

## Set up the shared robot

1. Configure the robot's External Control URCap with the host address. Create
   an External Control program on the pendant. Set `ROBOT_IP` in your shell to
   the controller address. Extract the factory parameters for this specific arm
   in a sourced terminal.

   ```bash
   source /opt/ros/jazzy/setup.bash
   mkdir -p .ur_calibration
   ros2 launch ur_calibration calibration_correction.launch.py \
     robot_ip:="${ROBOT_IP:?Set ROBOT_IP}" \
     target_filename:="$PWD/.ur_calibration/ur3e.yaml"
   ```

2. For first-time TCP capture, leave the gripper driver disabled. Start the
   UR driver in terminal 1 and confirm the factory calibration check succeeds.

   ```bash
   scripts/teleop.sh driver robot_ip:="${ROBOT_IP:?Set ROBOT_IP}" start_gripper:=false
   ```

   The initial template is deliberately uncalibrated. The TCP guard should
   reject it. With the correct pendant TCP active, live TF feedback and the
   robot stationary, run this in terminal 2 after `scripts/teleop.sh shell`.

   ```bash
   ros2 run ezgripper_description capture_tcp_frame \
     --output "$PWD/ros2_ws/src/ezgripper_description/config/ezgripper_tcp_v1.yaml"
   ```

   This copies the active controller TCP from 50 observations over five seconds.
   It cannot determine whether the pendant TCP was set correctly. Verify it
   independently. Stop the driver and rebuild in a fresh terminal with
   `scripts/teleop.sh build`. Repeat after changing the tool or mount.

3. Check the [gripper settings](ros2_ws/src/ezgripper_ros2/config/ezgripper.yaml)
   and serial permissions. Set `GRIPPER_PORT` to the USB-to-RS485 device.
   Start the combined drivers in terminal 1.

   ```bash
   scripts/teleop.sh driver robot_ip:="${ROBOT_IP:?Set ROBOT_IP}" \
     gripper_port:="${GRIPPER_PORT:?Set GRIPPER_PORT}"
   ```

4. Verify the calibration check and start the pendant External Control program
   when the cell is ready. In a second sourced terminal, check that the scaled
   trajectory controller is active, joint states arrive and TCP validity is true.

   ```bash
   ros2 control list_controllers
   ros2 topic echo /joint_states --once
   ros2 topic echo /ezgripper/tcp_frame_valid --once --qos-durability transient_local
   ```

   **Gripper calibration physically closes the fingers.** With the jaws clear,
   calibrate before requesting open or close.

   ```bash
   ros2 service call /ezgripper/calibrate std_srvs/srv/Trigger '{}'
   ```

5. Complete the camera steps in the chosen interface guide above. Stop all
   calibration launches before starting teleoperation. To end a session, select
   Hold, confirm standstill, stop the front end, stop the pendant program and
   shut down the drivers according to your cell procedure.

## How the code fits together

| Path | Purpose |
| --- | --- |
| [phone/](phone/) | Native Kotlin and Compose client, camera preview and touch gestures |
| [android_moba_teleop](ros2_ws/src/android_moba_teleop/) | Authenticated WebSockets, phone calibration and input handling |
| [multiview_teleop](ros2_ws/src/multiview_teleop/) | Qt desktop UI, shared camera mapping, Cartesian references and ROS backend |
| [teleop_fps_interfaces](ros2_ws/src/teleop_fps_interfaces/) | Cartesian target message |
| [ezgripper_description](ros2_ws/src/ezgripper_description/) | Robot model, MoveIt and TCP validation |
| [ezgripper_ros2](ros2_ws/src/ezgripper_ros2/) | Gripper adapter and UR driver launch |
| [calibration/](calibration/external/README.md) | ChArUco intrinsics, AprilTag tracking and eye-on-base calibration |
| [teleop_recording](ros2_ws/src/teleop_recording/) | Optional CSV recorder on the host |

The host samples changed Cartesian targets at 50 Hz, interpolates a four-sample
window at 100 Hz and sends poses to MoveIt Servo. Servo commands the scaled
joint trajectory controller. See the [Cartesian settings](ros2_ws/src/multiview_teleop/config/cartesian_teleop.yaml)
and [Servo profile](ros2_ws/src/multiview_teleop/config/ur3e_servo.yaml).

**Recording** starts off. In an X11 session use Shift+1 on the host to start
and Shift+2 to save a 50 Hz CSV with joint angles in radians, gripper feedback
and validity flags. Files go to `~/.local/share/teleop-fps/recordings/` unless
you set `TELEOP_RECORDINGS`. The hotkeys require access to the X display.

## License

[Apache-2.0](LICENSE) applies to the project, including the Android client
and scripts, except for [external camera calibration](calibration/external/LICENSE)
(BSD-3-Clause) and the [easy_handeye2 patch](ros2_ws/patches/README.md)
(LGPL v3). Install dependencies separately under their respective terms.
Keep private keys, tokens, local calibrations, images and recordings out of Git.
