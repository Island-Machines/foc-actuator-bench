"""Install or repair the launchers' local environment, using only the standard library."""

import importlib.util
import subprocess
import sys
from pathlib import Path


def run(*args):
    return subprocess.call([sys.executable, "-m", *args]) == 0


def main() -> int:
    environment = Path(".venv")
    if (sys.version_info < (3, 10) or sys.prefix == sys.base_prefix
            or Path(sys.prefix).resolve() != environment.resolve()):
        print("Expected Python 3.10 or newer in .venv. Move the old .venv aside and restart.")
        return 1

    requirements = Path("requirements.txt").read_bytes()
    marker = environment / "installed-requirements.txt"
    modules = ("PySide6", "pyqtgraph", "numpy", "serial")
    if (marker.is_file() and marker.read_bytes() == requirements
            and all(importlib.util.find_spec(name) is not None for name in modules)):
        return 0

    # An interrupted venv creation can leave a functional interpreter without pip.
    if importlib.util.find_spec("pip") is None and not run("ensurepip", "--upgrade"):
        print("Could not install pip in .venv. Check your Python installation "
              "(on Debian/Ubuntu install python3-venv), then restart.")
        return 1
    print("Installing the required packages...", flush=True)
    if not run("pip", "install", "--upgrade", "pip") or not run("pip", "install", "-r", "requirements.txt"):
        print("Installation failed. Check your internet connection and start again.")
        return 1
    if not run("pip", "install", "odrive"):
        print("The optional odrive package was unavailable. USB serial still works.")
    marker.write_bytes(requirements)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except OSError as exc:
        sys.exit(f"Cannot set up .venv: {exc}")
