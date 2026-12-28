"""Application lifetime, logging and diagnostics, without touching user settings."""

import logging
import os
import sys

import pytest

from actuator_bench import diagnostics
from actuator_bench.settings import ActuatorProfile, AppSettings


def test_setup_logging_preserves_other_handlers_and_closes_replaced_files(monkeypatch, tmp_path):
    root = logging.getLogger()
    foreign = logging.NullHandler()
    monkeypatch.setattr(root, "handlers", [foreign])
    monkeypatch.setattr(root, "level", root.level)
    monkeypatch.setattr(logging.getLogger("PIL"), "level", logging.getLogger("PIL").level)
    monkeypatch.setattr(diagnostics, "log_dir", lambda: tmp_path)
    try:
        diagnostics.setup_logging()
        first = next(h for h in root.handlers if isinstance(h, logging.FileHandler))
        path = diagnostics.setup_logging()
        assert foreign in root.handlers
        assert first.stream is None
        root.warning("one entry")
        assert path.read_text(encoding="utf-8").count("one entry") == 1
    finally:
        for handler in root.handlers:
            if handler not in (diagnostics.MEMORY_LOG, foreign):
                handler.close()


def test_report_only_includes_current_profile(monkeypatch):
    monkeypatch.setattr(diagnostics, "serial_ports_text", lambda: ["fake serial"])
    settings = AppSettings(profiles=[ActuatorProfile(name="first bench"), ActuatorProfile(name="second bench")],
                           current_profile="second bench")
    report = diagnostics.build_report({"connected": True}, settings)
    assert "second bench" in report and "first bench" not in report
    assert "fake serial" in report and '"connected": true' in report


@pytest.mark.parametrize("interrupt", [False, True])
def test_gui_exit_restores_exception_hook_and_stops_worker(monkeypatch, tmp_path, interrupt):
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    widgets = pytest.importorskip("PySide6.QtWidgets")
    from actuator_bench import app, settings
    from actuator_bench.ui.main_window import MainWindow

    qt = widgets.QApplication.instance() or widgets.QApplication([])

    def previous_hook(*args):
        pass

    monkeypatch.setattr(sys, "excepthook", previous_hook)
    monkeypatch.setattr(settings, "config_dir", lambda: tmp_path)
    monkeypatch.setattr(app, "setup_logging", lambda _: None)
    monkeypatch.setattr(app, "load_settings", lambda: AppSettings(data_dir=str(tmp_path)))
    workers = []

    def event_loop():
        window = next(w for w in qt.topLevelWidgets() if isinstance(w, MainWindow) and w.isVisible())
        workers.append(window.worker)
        if interrupt:
            raise RuntimeError("event loop failed")
        window.close()
        return 0

    monkeypatch.setattr(widgets.QApplication, "exec", staticmethod(event_loop))
    try:
        if interrupt:
            with pytest.raises(RuntimeError, match="event loop failed"):
                app.run_gui(sim=True)
        else:
            assert app.run_gui(sim=True) == 0
        assert workers and not workers[0]._thread.is_alive()
        assert sys.excepthook is previous_hook
    finally:
        for worker in workers:
            worker.shutdown()
        for window in qt.topLevelWidgets():
            if isinstance(window, MainWindow):
                window.close()
