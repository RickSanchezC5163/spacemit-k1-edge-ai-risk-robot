import importlib.util
from pathlib import Path
from unittest import mock


MODULE_PATH = Path(__file__).resolve().parents[1] / "tools" / "k1_task_desktop_dashboard.py"
SPEC = importlib.util.spec_from_file_location("k1_task_desktop_dashboard", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


def test_prepare_persists_hardware_config_and_passes_it_to_child(tmp_path):
    tools_dir = tmp_path / "tools"
    tools_dir.mkdir()
    (tools_dir / "run_k1_semantic_boot_mission.sh").write_text("#!/bin/sh\n", encoding="utf-8")
    state = MODULE.DashboardState(tmp_path)

    with mock.patch.object(MODULE.subprocess, "Popen") as popen:
        popen.return_value.pid = 42
        pid = state.launch_mission_action(
            "prepare", {"arm_mode": "hardware", "arm_port": "/dev/ttyUSB1"}
        )

    assert pid == 42
    assert state.mission_config() == {"arm_mode": "hardware", "arm_port": "/dev/ttyUSB1"}
    env = popen.call_args.kwargs["env"]
    assert env["K1_BOOT_MISSION_ARM_MODE"] == "hardware"
    assert env["K1_ARM_PORT"] == "/dev/ttyUSB1"
    assert env["K1_ARM_NO_RESPONSE_POLICY"] == "continue"


def test_rejects_non_device_arm_port(tmp_path):
    state = MODULE.DashboardState(tmp_path)
    try:
        state.save_mission_config({"arm_mode": "hardware", "arm_port": "ttyUSB1"})
    except ValueError as exc:
        assert "/dev/" in str(exc)
    else:
        raise AssertionError("invalid arm port was accepted")
