from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

import cv2
import numpy as np

if TYPE_CHECKING:
    from PIL.Image import Image as PILImage


# ============================================================
# ChArUco board parameters
# These values must also be used during camera calibration.
# ============================================================

SQUARES_X = 5
SQUARES_Y = 7

SQUARE_LENGTH_MM = 30.0
MARKER_LENGTH_MM = 22.0

ARUCO_DICTIONARY = cv2.aruco.DICT_4X4_50


# ============================================================
# A4 printing parameters
# ============================================================

DPI = 300

A4_WIDTH_MM = 210.0
A4_HEIGHT_MM = 297.0

OUTPUT_DIRECTORY = Path("charuco_output")
OUTPUT_PNG = OUTPUT_DIRECTORY / "charuco_A4.png"
OUTPUT_PDF = OUTPUT_DIRECTORY / "charuco_A4.pdf"


def mm_to_pixels(length_mm: float, dpi: int) -> int:
    """Convert millimeters to pixels for a given printing DPI."""
    return round(length_mm / 25.4 * dpi)


def create_charuco_board() -> cv2.aruco.CharucoBoard:
    """Create the OpenCV ChArUco board definition."""
    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICTIONARY)

    board = cv2.aruco.CharucoBoard(
        (SQUARES_X, SQUARES_Y),
        SQUARE_LENGTH_MM / 1000.0,
        MARKER_LENGTH_MM / 1000.0,
        dictionary,
    )

    return board


def generate_board_image(
    board: cv2.aruco.CharucoBoard,
) -> np.ndarray:
    """Generate the ChArUco pattern at the correct physical scale."""

    board_width_mm = SQUARES_X * SQUARE_LENGTH_MM
    board_height_mm = SQUARES_Y * SQUARE_LENGTH_MM

    board_width_px = mm_to_pixels(board_width_mm, DPI)
    board_height_px = mm_to_pixels(board_height_mm, DPI)

    board_image = board.generateImage(
        outSize=(board_width_px, board_height_px),
        marginSize=0,
        borderBits=1,
    )

    return board_image


def create_a4_page(board_image: np.ndarray) -> PILImage:
    """Place the ChArUco pattern at the center of an A4 page."""

    from PIL import Image, ImageDraw, ImageFont

    page_width_px = mm_to_pixels(A4_WIDTH_MM, DPI)
    page_height_px = mm_to_pixels(A4_HEIGHT_MM, DPI)

    page = Image.new(
        mode="L",
        size=(page_width_px, page_height_px),
        color=255,
    )

    board_pil = Image.fromarray(board_image)

    board_x = (page_width_px - board_pil.width) // 2

    # Leave slightly more room below the board for information text.
    board_y = mm_to_pixels(25.0, DPI)

    page.paste(board_pil, (board_x, board_y))

    draw = ImageDraw.Draw(page)

    text_y = board_y + board_pil.height + mm_to_pixels(8.0, DPI)

    information = [
        "ChArUco Camera Calibration Board",
        f"Dictionary: DICT_4X4_50",
        f"Squares: {SQUARES_X} x {SQUARES_Y}",
        f"Square length: {SQUARE_LENGTH_MM:.1f} mm",
        f"Marker length: {MARKER_LENGTH_MM:.1f} mm",
        "Print at Actual Size / 100%",
    ]

    font = ImageFont.load_default()

    for line in information:
        draw.text(
            (mm_to_pixels(20.0, DPI), text_y),
            line,
            fill=0,
            font=font,
        )
        text_y += mm_to_pixels(5.0, DPI)

    # Add a 100 mm scale-check line.
    ruler_y = page_height_px - mm_to_pixels(20.0, DPI)
    ruler_start_x = (page_width_px - mm_to_pixels(100.0, DPI)) // 2
    ruler_end_x = ruler_start_x + mm_to_pixels(100.0, DPI)

    line_width = max(1, mm_to_pixels(0.4, DPI))
    tick_height = mm_to_pixels(4.0, DPI)

    draw.line(
        (ruler_start_x, ruler_y, ruler_end_x, ruler_y),
        fill=0,
        width=line_width,
    )

    draw.line(
        (
            ruler_start_x,
            ruler_y - tick_height,
            ruler_start_x,
            ruler_y + tick_height,
        ),
        fill=0,
        width=line_width,
    )

    draw.line(
        (
            ruler_end_x,
            ruler_y - tick_height,
            ruler_end_x,
            ruler_y + tick_height,
        ),
        fill=0,
        width=line_width,
    )

    draw.text(
        (
            ruler_start_x,
            ruler_y + mm_to_pixels(5.0, DPI),
        ),
        "100 mm scale check",
        fill=0,
        font=font,
    )

    return page


def verify_generated_board(
    board: cv2.aruco.CharucoBoard,
    board_image: np.ndarray,
) -> None:
    """Verify that OpenCV can detect markers and ChArUco corners."""

    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICTIONARY)

    detector_parameters = cv2.aruco.DetectorParameters()
    charuco_parameters = cv2.aruco.CharucoParameters()

    detector = cv2.aruco.CharucoDetector(
        board,
        charuco_parameters,
        detector_parameters,
    )

    charuco_corners, charuco_ids, marker_corners, marker_ids = (
        detector.detectBoard(board_image)
    )

    marker_count = 0 if marker_ids is None else len(marker_ids)
    corner_count = 0 if charuco_ids is None else len(charuco_ids)

    expected_corner_count = (SQUARES_X - 1) * (SQUARES_Y - 1)

    print(f"Detected ArUco markers: {marker_count}")
    print(
        f"Detected ChArUco corners: "
        f"{corner_count}/{expected_corner_count}"
    )

    if corner_count != expected_corner_count:
        raise RuntimeError(
            "The generated board could not be fully detected. "
            "Check the installed OpenCV version."
        )


def main() -> None:
    OUTPUT_DIRECTORY.mkdir(parents=True, exist_ok=True)

    board = create_charuco_board()
    board_image = generate_board_image(board)

    verify_generated_board(board, board_image)

    a4_page = create_a4_page(board_image)

    a4_page.save(
        OUTPUT_PNG,
        dpi=(DPI, DPI),
    )

    # Convert to RGB before writing PDF for broader viewer compatibility.
    a4_page.convert("RGB").save(
        OUTPUT_PDF,
        format="PDF",
        resolution=DPI,
    )

    board_width_mm = SQUARES_X * SQUARE_LENGTH_MM
    board_height_mm = SQUARES_Y * SQUARE_LENGTH_MM

    print()
    print("ChArUco board generated successfully.")
    print(f"Physical board size: {board_width_mm:.1f} x "
          f"{board_height_mm:.1f} mm")
    print(f"PNG: {OUTPUT_PNG.resolve()}")
    print(f"PDF: {OUTPUT_PDF.resolve()}")


if __name__ == "__main__":
    main()
