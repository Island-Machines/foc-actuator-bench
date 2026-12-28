"""The PySide6 user interface."""

import os

# Select the app's Qt binding before any of the chart modules import pyqtgraph.
os.environ.setdefault("PYQTGRAPH_QT_LIB", "PySide6")
