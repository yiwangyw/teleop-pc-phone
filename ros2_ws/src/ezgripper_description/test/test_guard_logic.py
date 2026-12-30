import math

from ezgripper_description.guard_logic import (
    Observation,
    TcpGuardStateMachine,
    classify_measurement,
)


def qualify(machine: TcpGuardStateMachine, start: float = 0.0) -> None:
    machine.update(Observation.VALID, start)
    decision = machine.update(Observation.VALID, start + 1.0)
    assert decision.valid


def test_guard_requires_one_second_of_valid_samples() -> None:
    machine = TcpGuardStateMachine()
    assert not machine.update(Observation.VALID, 10.0).valid
    assert not machine.update(Observation.VALID, 10.99).valid
    assert machine.update(Observation.VALID, 11.0).valid


def test_guard_stops_after_five_consecutive_translation_or_rotation_mismatches() -> None:
    machine = TcpGuardStateMachine()
    qualify(machine)
    for index in range(4):
        decision = machine.update(Observation.MISMATCH, 2.0 + index)
        assert decision.valid
    decision = machine.update(Observation.MISMATCH, 6.0)
    assert not decision.valid
    assert decision.consecutive_mismatches == 5


def test_one_matching_sample_resets_mismatch_count() -> None:
    machine = TcpGuardStateMachine()
    qualify(machine)
    for index in range(4):
        machine.update(Observation.MISMATCH, 2.0 + index)
    decision = machine.update(Observation.VALID, 6.0)
    assert decision.valid
    assert decision.consecutive_mismatches == 0


def test_missing_and_stale_tf_invalidate_immediately() -> None:
    for observation in (Observation.MISSING, Observation.STALE):
        machine = TcpGuardStateMachine()
        qualify(machine)
        assert not machine.update(observation, 2.0).valid


def test_recovery_requires_a_new_qualification_window() -> None:
    machine = TcpGuardStateMachine()
    qualify(machine)
    machine.update(Observation.STALE, 2.0)
    assert not machine.update(Observation.VALID, 3.0).valid
    assert not machine.update(Observation.VALID, 3.99).valid
    assert machine.update(Observation.VALID, 4.0).valid


def test_pending_calibration_never_qualifies() -> None:
    machine = TcpGuardStateMachine()
    assert not machine.update(Observation.UNCALIBRATED, 0.0).valid
    assert not machine.update(Observation.UNCALIBRATED, 10.0).valid


def test_measurement_classifier_accepts_errors_at_the_limits() -> None:
    assert classify_measurement(
        authoritative=True,
        transform_available=True,
        age_s=0.5,
        translation_error_m=0.002,
        orientation_error_rad=math.radians(1.0),
    ) is Observation.VALID


def test_measurement_classifier_rejects_excessive_translation() -> None:
    assert classify_measurement(
        authoritative=True,
        transform_available=True,
        age_s=0.1,
        translation_error_m=0.002001,
        orientation_error_rad=0.0,
    ) is Observation.MISMATCH


def test_measurement_classifier_rejects_excessive_rotation() -> None:
    assert classify_measurement(
        authoritative=True,
        transform_available=True,
        age_s=0.1,
        translation_error_m=0.0,
        orientation_error_rad=math.radians(1.001),
    ) is Observation.MISMATCH


def test_measurement_classifier_handles_missing_stale_and_uncalibrated_tf() -> None:
    assert classify_measurement(
        authoritative=True,
        transform_available=False,
    ) is Observation.MISSING
    assert classify_measurement(
        authoritative=True,
        transform_available=True,
        age_s=0.500001,
        translation_error_m=0.0,
        orientation_error_rad=0.0,
    ) is Observation.STALE
    assert classify_measurement(
        authoritative=False,
        transform_available=True,
        age_s=0.0,
        translation_error_m=0.0,
        orientation_error_rad=0.0,
    ) is Observation.UNCALIBRATED
