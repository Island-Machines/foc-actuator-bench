"""Exercise the real parser and command cleanup without opening any laptop ports."""

import pytest

from actuator_bench import cli
from actuator_bench.acquisition import ConnectRequest, open_controller
from actuator_bench.backends.base import BackendError
from actuator_bench.recorder import CsvRecorder, read_recording


@pytest.mark.parametrize("flag,value", [
    ("--kv", "0"), ("--kt", "-1"), ("--gear", "nan"), ("--efficiency", "101"),
    ("--seconds", "-1"), ("--seconds", "inf"), ("--rate", "0"), ("--rate", "nan"),
    ("--baud", "0"), ("--letter", "AB"), ("--letter", "µ"),
])
def test_invalid_arguments_fail_before_opening_ports(flag, value):
    with pytest.raises(SystemExit) as exc:
        cli.build_parser().parse_args(["monitor", flag, value])
    assert exc.value.code == 2


def test_sim_flag_is_preserved_before_gui():
    assert cli.build_parser().parse_args(["--sim", "gui"]).sim
    assert cli.build_parser().parse_args(["gui", "--sim"]).sim


@pytest.mark.parametrize("command", ["ports", "info", "monitor"])
def test_port_discovery_failure_is_reported_without_traceback(command, monkeypatch, capsys):
    from serial.tools import list_ports

    from actuator_bench import diagnostics

    def denied():
        raise PermissionError("device list denied")

    monkeypatch.setattr(list_ports, "comports", denied)
    monkeypatch.setattr(diagnostics, "setup_logging", lambda *args: None)
    args = [command] if command == "ports" else [command, "--connection", "serial"]
    assert cli.main(args) == 1
    assert "device list denied" in capsys.readouterr().out


def test_global_sim_flag_never_opens_hardware_for_info(monkeypatch):
    from actuator_bench import diagnostics

    monkeypatch.setattr(diagnostics, "setup_logging", lambda *args: None)
    monkeypatch.setattr(cli, "cmd_info", lambda args: args.connection)
    assert cli.main(["--sim", "info"]) == "simulator"


def test_monitor_flushes_short_last_batch_on_link_failure(tmp_path, monkeypatch):
    dev, _ = open_controller(ConnectRequest(mode="simulator"))
    monkeypatch.setattr(cli, "_connect", lambda _: dev)
    read = dev.read_fast
    remaining = [read() for _ in range(3)]

    def drop():
        if remaining:
            return remaining.pop()
        raise BackendError("unplugged")

    monkeypatch.setattr(dev, "read_fast", drop)
    path = tmp_path / "monitor.csv"
    args = cli.build_parser().parse_args(["monitor", "--csv", str(path), "--seconds", "0.5"])
    assert cli.cmd_monitor(args) == 1
    assert len(read_recording(path)[2]) == 3


def test_monitor_does_not_overwrite_a_recording(tmp_path, capsys):
    path = tmp_path / "monitor.csv"
    path.write_text("existing")
    args = cli.build_parser().parse_args(["monitor", "--connection", "simulator", "--csv", str(path),
                                          "--seconds", "0.02"])
    assert cli.cmd_monitor(args) == 1
    assert path.read_text() == "existing"
    assert "monitor.csv" in capsys.readouterr().out


def test_failed_recording_close_still_releases_device(tmp_path, monkeypatch, capsys):
    dev, _ = open_controller(ConnectRequest(mode="simulator"))
    monkeypatch.setattr(cli, "_connect", lambda _: dev)
    released = []
    monkeypatch.setattr(dev, "close", lambda: released.append(True))
    close = CsvRecorder.close

    def disk_full(recorder):
        close(recorder)
        raise OSError("disk full")

    monkeypatch.setattr(CsvRecorder, "close", disk_full)
    args = cli.build_parser().parse_args(["monitor", "--csv", str(tmp_path / "out.csv"), "--seconds", "0.03"])
    assert cli.cmd_monitor(args) == 1
    assert released and "disk full" in capsys.readouterr().out


def test_monitor_checks_known_errors_before_opening_a_board(tmp_path, monkeypatch):
    path = tmp_path / "existing.csv"
    path.touch()
    monkeypatch.setattr(cli, "_connect", lambda args: pytest.fail("opened the port"))
    for options in (["--csv", str(path)], ["--controller", "simplefoc"]):
        args = cli.build_parser().parse_args(["monitor", *options])
        assert cli.cmd_monitor(args) == 1


def test_monitor_records_the_selected_axis_and_device(tmp_path):
    path = tmp_path / "m1.csv"
    args = cli.build_parser().parse_args(["monitor", "--connection", "simulator", "--axis", "1",
                                          "--csv", str(path), "--seconds", "0.02"])
    assert cli.cmd_monitor(args) == 0
    metadata, _, rows = read_recording(path)
    assert metadata["motor_on"] == "axis 1 (M1)"
    assert metadata["serial"] and "Simulator" in metadata["connection"]
    assert rows


def test_write_failure_does_not_report_a_successful_recording(tmp_path, monkeypatch, capsys):
    def fail_write(self, batch):
        raise OSError("disk full")

    monkeypatch.setattr(CsvRecorder, "write", fail_write)
    args = cli.build_parser().parse_args(["monitor", "--connection", "simulator",
                                          "--csv", str(tmp_path / "out.csv"), "--seconds", "0.02"])
    assert cli.cmd_monitor(args) == 1
    text = capsys.readouterr().out
    assert "Saved" not in text and "disk full" in text
