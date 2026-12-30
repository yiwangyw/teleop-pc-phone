#!/usr/bin/env python3

import argparse
from datetime import datetime
from pathlib import Path

import cv2


# Keep the same resolution for both calibration and deployment.
FRAME_WIDTH = 1920
FRAME_HEIGHT = 1080
FPS = 30

# ============================================================


def create_unique_filename(save_directory: Path) -> Path:
    """
    Create a unique filename using the current time.

    Example:
    calibration_20260808_193245_123456.png
    """
    while True:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        output_path = save_directory / f"calibration_{timestamp}.png"

        if not output_path.exists():
            return output_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Collect V4L2 calibration photos")
    parser.add_argument("--device", required=True, help="V4L2 device path")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    # Open the USB camera through the Linux V4L2 backend.
    cap = cv2.VideoCapture(args.device, cv2.CAP_V4L2)

    if not cap.isOpened():
        raise RuntimeError(
            f"Could not open {args.device}.\n"
            "Check the camera index and whether another program is using it."
        )

    # MJPEG usually gives better performance for high-resolution USB cameras.
    cap.set(
        cv2.CAP_PROP_FOURCC,
        cv2.VideoWriter_fourcc(*"MJPG"),
    )
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = cap.get(cv2.CAP_PROP_FPS)

    print("=" * 60)
    print(f"Camera: {args.device}")
    print(f"Actual resolution: {actual_width} x {actual_height}")
    print(f"Actual FPS setting: {actual_fps}")
    print(f"Save directory: {args.output}")
    print("=" * 60)
    print("Press Space or s to take a photo.")
    print("Press q or Esc to quit.")

    window_name = "Intrinsic Calibration Photo Capture"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)

    # Only change the display-window size.
    # The saved image still uses the original camera resolution.
    cv2.resizeWindow(window_name, 1280, 720)

    saved_count = 0

    try:
        while True:
            success, frame = cap.read()

            if not success or frame is None:
                print("Warning: failed to read a frame from the camera.")
                continue

            # Make a copy for displaying text.
            # The saved frame will not contain this text.
            display_frame = frame.copy()

            cv2.putText(
                display_frame,
                f"Saved: {saved_count}",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

            cv2.putText(
                display_frame,
                "Space/s: capture | q/Esc: quit",
                (20, 80),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
                cv2.LINE_AA,
            )

            cv2.imshow(window_name, display_frame)

            key = cv2.waitKey(1) & 0xFF

            # q or Esc: exit
            if key == ord("q") or key == 27:
                break

            # Space or s: save the original frame
            if key == ord("s") or key == 32:
                output_path = create_unique_filename(args.output)

                saved = cv2.imwrite(str(output_path), frame)

                if saved:
                    saved_count += 1
                    print(f"[{saved_count}] Saved: {output_path}")
                else:
                    print(f"Failed to save: {output_path}")

    finally:
        cap.release()
        cv2.destroyAllWindows()

    print(f"Finished. Total saved photos: {saved_count}")


if __name__ == "__main__":
    main()