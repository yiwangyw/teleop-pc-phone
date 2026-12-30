"""Fixed view convention; pixel display rotation is clockwise, optical Z forward."""

import math

from multiview_teleop.domain.pose import multiply_quaternions, quaternion_from_axis_angle


def fixed_view_quaternion(
    camera_in_base: tuple[float, float, float, float],
    display_rotation_degrees_cw: int,
) -> tuple[float, float, float, float]:
    if (
        type(display_rotation_degrees_cw) is not int
        or display_rotation_degrees_cw not in (0, 90, 180, 270)
    ):
        raise ValueError("display rotation must be a quarter turn")
    optical_from_view = multiply_quaternions(
        quaternion_from_axis_angle((0.0, 0.0, 1.0), -math.radians(display_rotation_degrees_cw)),
        quaternion_from_axis_angle((1.0, 0.0, 0.0), math.pi),
    )
    return multiply_quaternions(camera_in_base, optical_from_view)
