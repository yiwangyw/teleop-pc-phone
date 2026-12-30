from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from rclpy.clock import ClockType
from rclpy.time import Time

from easy_handeye2.handeye_sampler import HandeyeSampler


def _transform(stamp_ns: int) -> TransformStamped:
    transform = TransformStamped()
    transform.header.stamp.sec = stamp_ns // 1_000_000_000
    transform.header.stamp.nanosec = stamp_ns % 1_000_000_000
    return transform


class _Logger:
    def __init__(self) -> None:
        self.errors: list[str] = []

    def error(self, message: str) -> None:
        self.errors.append(message)


class _Clock:
    clock_type = ClockType.ROS_TIME

    def __init__(self, now_ns: int) -> None:
        self._now = Time(nanoseconds=now_ns, clock_type=self.clock_type)

    def now(self) -> Time:
        return self._now


class _Node:
    def __init__(self, now_ns: int) -> None:
        self.clock = _Clock(now_ns)
        self.logger = _Logger()

    def get_clock(self) -> _Clock:
        return self.clock

    def get_logger(self) -> _Logger:
        return self.logger


class _Buffer:
    def __init__(self, robot_ns: int, tracking_ns: int) -> None:
        self.latest = {
            ("tcp", "base"): _transform(robot_ns),
            ("camera", "tag"): _transform(tracking_ns),
        }
        self.exact_queries: list[tuple[str, str, int]] = []

    def lookup_transform(self, target: str, source: str, time: Time, _timeout):
        if time.nanoseconds == 0:
            return self.latest[(target, source)]
        self.exact_queries.append((target, source, time.nanoseconds))
        result = _transform(time.nanoseconds)
        result.transform.rotation.w = 1.0
        return result


def _sampler(now_ns: int, robot_ns: int, tracking_ns: int) -> HandeyeSampler:
    sampler = HandeyeSampler.__new__(HandeyeSampler)
    sampler.node = _Node(now_ns)
    sampler.handeye_parameters = SimpleNamespace(
        calibration_type="eye_on_base",
        robot_base_frame="base",
        robot_effector_frame="tcp",
        tracking_base_frame="camera",
        tracking_marker_frame="tag",
    )
    sampler.sampling_max_age_s = 0.5
    sampler.tfBuffer = _Buffer(robot_ns, tracking_ns)
    return sampler


def test_latest_common_mode_queries_both_chains_at_older_latest_stamp() -> None:
    sampler = _sampler(
        now_ns=10_100_000_000,
        robot_ns=10_000_000_000,
        tracking_ns=9_850_000_000,
    )

    sample = sampler._get_latest_common_transforms()

    assert sample is not None
    assert sampler.tfBuffer.exact_queries == [
        ("tcp", "base", 9_850_000_000),
        ("camera", "tag", 9_850_000_000),
    ]


def test_latest_common_mode_rejects_stale_input() -> None:
    sampler = _sampler(
        now_ns=10_100_000_000,
        robot_ns=10_000_000_000,
        tracking_ns=9_000_000_000,
    )

    sample = sampler._get_latest_common_transforms()

    assert sample is None
    assert sampler.tfBuffer.exact_queries == []
    assert "stale" in sampler.node.logger.errors[-1]
