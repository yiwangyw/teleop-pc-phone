import csv
import re
import signal
import time
from types import SimpleNamespace

import pytest

from teleop_recording import SessionRecorder, interrupt_on_sigterm


@pytest.fixture(autouse=True)
def fake_hotkey(monkeypatch):
    callbacks = []
    def create(start, stop):
        callbacks.append(SimpleNamespace(start=start, stop=stop))
        return SimpleNamespace(close=lambda: None)
    monkeypatch.setattr("teleop_recording.recorder.RecordingHotkey", create)
    return callbacks


def rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def test_session_names_units_reordering_and_final_flush(tmp_path):
    with SessionRecorder("multiview_teleop", ("shoulder", "elbow"), output_directory=tmp_path) as recorder:
        recorder.toggle()
        assert recorder.update_joints(
            ("finger", "elbow", "shoulder"), (0.04, -1.5, 0.25),
            source_timestamp_s=123.5,
        )
        assert recorder.update_gripper(100.0)
    recorder.close()
    result = rows(recorder.path)
    assert re.search(r"teleop_multiview_teleop_\d{8}_\d{6}_\d{6}[+-]\d{4}_", recorder.path.name)
    assert result[0]["joint_valid"] == "0"
    assert result[0]["gripper_state"] == "unknown"
    last = result[-1]
    assert last["source"] == "multiview_teleop"
    assert last["shoulder_rad"] == "0.25"
    assert last["elbow_rad"] == "-1.5"
    assert last["joint_source_timestamp_s"] == "123.5"
    assert last["gripper_position_percent"] == "100.0"
    assert last["gripper_state"] == "open"
    assert last["gripper_valid"] == last["joint_valid"] == "1"
    assert last["gripper_command_closed"] == ""
    assert int(last["unix_time_ns"]) > 0
    assert float(last["elapsed_s"]) >= float(result[0]["elapsed_s"])
    assert recorder.error is None
    assert not recorder._thread.is_alive()


def test_recording_continues_without_input_and_marks_stale_feedback(tmp_path):
    with SessionRecorder(
        "phone", ("joint",), output_directory=tmp_path,
        sample_hz=100, joint_timeout_s=0.02, gripper_timeout_s=0.02,
    ) as recorder:
        recorder.toggle()
        recorder.update_joints(("joint",), (1.0,))
        recorder.update_gripper(0.0)
        time.sleep(0.08)
    result = rows(recorder.path)
    assert len(result) >= 4
    assert result[-1]["joint_valid"] == result[-1]["gripper_valid"] == "0"
    assert result[-1]["joint_rad"] == result[-1]["gripper_position_percent"] == ""
    assert result[-1]["gripper_state"] == "stale"
    assert float(result[-1]["gripper_age_s"]) >= 0.02


def test_invalid_feedback_does_not_replace_valid_data(tmp_path):
    with SessionRecorder("desktop", ("a", "b"), output_directory=tmp_path) as recorder:
        recorder.toggle()
        recorder.update_joints(("a", "b"), (1.0, 2.0))
        recorder.update_gripper(42.0)
        assert not recorder.update_joints(("a",), (0.0,))
        assert not recorder.update_joints(("a", "b"), (0.0, float("nan")))
        assert not recorder.update_joints(("a", "b"), (0.0,))
        assert not recorder.update_joints(("a", "a"), (0.0, 1.0))
        assert not recorder.update_gripper(float("nan"))
    last = rows(recorder.path)[-1]
    assert (last["a_rad"], last["b_rad"]) == ("1.0", "2.0")
    assert last["gripper_position_percent"] == "42.0"
    assert last["gripper_state"] == "partial"


def test_gripper_command_is_distinct_from_measured_feedback(tmp_path):
    with pytest.raises(RuntimeError, match="session failed"):
        with SessionRecorder("phone", ("joint",), output_directory=tmp_path) as recorder:
            recorder.toggle()
            recorder.update_joints(("joint",), (0.0,))
            recorder.update_gripper_command(True)
            raise RuntimeError("session failed")
    last = rows(recorder.path)[-1]
    assert last["gripper_command_closed"] == "1"
    assert last["gripper_position_percent"] == ""
    assert last["gripper_state"] == "unknown"
    assert not recorder._thread.is_alive()


def test_new_sessions_do_not_overwrite_existing_csv(tmp_path):
    with SessionRecorder("desktop", ("j",), output_directory=tmp_path) as first:
        first.toggle()
        first.update_joints(("j",), (1.0,))
    original = first.path.read_bytes()
    with SessionRecorder("desktop", ("j",), output_directory=tmp_path) as second:
        second.toggle()
        second.update_joints(("j",), (2.0,))
    assert first.path != second.path
    assert first.path.read_bytes() == original


def test_sigterm_uses_normal_cleanup_and_restores_previous_handler(tmp_path):
    previous = signal.getsignal(signal.SIGTERM)
    @interrupt_on_sigterm
    def session():
        with SessionRecorder("signal_test", ("j",), output_directory=tmp_path) as recorder:
            recorder.toggle()
            recorder.update_joints(("j",), (1.5,))
            signal.raise_signal(signal.SIGTERM)
    with pytest.raises(KeyboardInterrupt):
        session()
    assert signal.getsignal(signal.SIGTERM) == previous
    result = rows(next(tmp_path.glob("*.csv")))
    assert result[-1]["j_rad"] == "1.5"


def test_write_error_is_reported_and_does_not_block_control_updates(tmp_path, monkeypatch, caplog):
    recorder = SessionRecorder("desktop", ("j",), output_directory=tmp_path)
    recorder.toggle()
    def disk_full():
        raise OSError("disk full")
    monkeypatch.setattr(recorder, "_write_snapshot", disk_full)
    assert recorder.update_joints(("j",), (0.1,))
    recorder.close()
    assert isinstance(recorder.error, OSError)
    assert "CSV recording failed" in caplog.text
    assert recorder._stream.closed


def test_no_file_created_without_hotkey_even_on_shutdown(tmp_path):
    directory = tmp_path / "output"
    with SessionRecorder("idle", ("j",), output_directory=directory) as recorder:
        recorder.update_joints(("j",), (1.0,))
        recorder.update_gripper(100.0)
        assert recorder.path is None
        assert not recorder.recording
    assert not directory.exists()
    assert not recorder.toggle()
    assert not recorder.start()
    recorder.stop()
    assert not directory.exists()


def test_hotkeys_are_idempotent_and_restart_creates_a_new_file(tmp_path, fake_hotkey):
    with SessionRecorder("desktop", ("j",), output_directory=tmp_path) as recorder:
        press = fake_hotkey[-1]
        press.stop()
        assert recorder.path is None
        assert not list(tmp_path.glob("*.csv"))
        recorder.update_joints(("j",), (1.0,))
        assert press.start()
        assert recorder.recording
        first_path = recorder.path
        assert press.start()
        assert recorder.recording
        assert recorder.path == first_path
        recorder.update_joints(("j",), (2.0,))
        press.stop()
        assert not recorder.recording
        assert recorder._stream.closed
        assert rows(first_path)[-1]["j_rad"] == "2.0"
        original = first_path.read_bytes()
        press.stop()
        assert not recorder.recording
        recorder.update_joints(("j",), (3.0,))
        time.sleep(0.04)
        assert first_path.read_bytes() == original
        assert press.start()
        assert recorder.path != first_path
        assert recorder.recording
        press.stop()
        assert rows(recorder.path)[0]["j_rad"] == "3.0"
        assert first_path.read_bytes() == original
        assert float(rows(recorder.path)[0]["elapsed_s"]) < 0.04
    assert len(list(tmp_path.glob("*.csv"))) == 2
