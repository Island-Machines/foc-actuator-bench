"""Start the desktop app."""

from __future__ import annotations

import gc
import logging
import sys
import traceback
import weakref

from . import APP_NAME, __version__
from .diagnostics import setup_logging
from .settings import load_settings

log = logging.getLogger(__name__)


def run_gui(sim: bool = False, debug: bool = False) -> int:
    log_path = setup_logging(debug)
    log.info("%s %s starting (Python %s, %s)", APP_NAME, __version__, sys.version.split()[0], sys.platform)
    import shiboken6
    from PySide6.QtWidgets import QApplication, QMessageBox

    from .ui.main_window import MainWindow
    from .ui.theme import apply_theme

    app = QApplication.instance() or QApplication(sys.argv)
    app.setApplicationName(APP_NAME)
    app.setApplicationDisplayName(APP_NAME)
    app.setApplicationVersion(__version__)
    apply_theme(app)

    settings = load_settings()
    if sim:
        settings.connection_mode = "simulator"
    window = MainWindow(settings, log_path)
    window_ref = weakref.ref(window)  # the handler must not keep the window alive past cleanup

    def excepthook(exc_type, exc, tb):
        log.critical("Unhandled error:\n%s", "".join(traceback.format_exception(exc_type, exc, tb)))
        win = window_ref()
        if win is None:
            return
        win.emergency_stop()
        QMessageBox.critical(win, "Unexpected error",
                             f"{exc_type.__name__}: {exc}\n\nSTOP requested. Check the motor. Details are in the log "
                             "(Help → Save debug report).")

    previous_hook = sys.excepthook
    sys.excepthook = excepthook
    shutdown_worker = window.worker.shutdown
    app.aboutToQuit.connect(shutdown_worker)
    try:
        window.show()
        return app.exec()
    finally:
        # A failed event loop can skip both closeEvent and aboutToQuit.
        sys.excepthook = previous_hook
        app.aboutToQuit.disconnect(shutdown_worker)
        if shiboken6.isValid(window):
            window.close()
            # Release the charts and signal cycles while Qt is still alive.
            shiboken6.delete(window)
        del window, shutdown_worker
        gc.collect()
