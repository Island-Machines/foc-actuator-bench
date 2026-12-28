"""Exercise setup and recovery in temporary directories without downloads or real hardware."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
LAUNCHERS = ["start_windows.bat"] if sys.platform == "win32" else ["start_linux.sh", "start_mac.command"]


def run_launcher(directory, name, **env):
    shutil.copy(ROOT / name, directory)
    shutil.copy(ROOT / "requirements.txt", directory)
    for setup in ROOT.glob("scripts/*.py"):
        (directory / "scripts").mkdir(exist_ok=True)
        shutil.copy(setup, directory / "scripts")
    command = ["cmd", "/c", name] if name.endswith(".bat") else ["bash", name]
    return subprocess.run([*command, "--version"], cwd=directory, capture_output=True, text=True,
                          env={**os.environ, "PIP_NO_INDEX": "1", **env},
                          stdin=subprocess.DEVNULL, timeout=30, check=False)


@pytest.mark.skipif(sys.platform == "win32", reason="Linux launcher")
def test_linux_venv_failure_preserves_existing_directory(tmp_path):
    saved = tmp_path / ".venv" / "existing.txt"
    saved.parent.mkdir()
    saved.write_text("keep me")
    candidate = tmp_path / "python3.13"
    candidate.write_text('#!/bin/bash\n[ "$1" = -c ] || exit 1\n')
    candidate.chmod(0o755)
    result = run_launcher(tmp_path, "start_linux.sh", PATH=f"{tmp_path}:{os.environ['PATH']}")
    assert result.returncode != 0
    assert saved.read_text() == "keep me"


@pytest.mark.parametrize("name", LAUNCHERS)
def test_interrupted_setup_recovers_pip_and_rechecks_its_cache(tmp_path, name):
    subprocess.run([sys.executable, "-m", "venv", "--without-pip", str(tmp_path / ".venv")], check=True)
    # Local stand-ins record setup steps instead of invoking the real package manager.
    helpers = tmp_path / "fake modules"
    helpers.mkdir()
    (helpers / "ensurepip.py").write_text(
        'from pathlib import Path\n'
        'Path(__file__).with_name("pip.py").write_text("import sys\\nprint(\'pip\', sys.argv[1:])\\n")\n'
        'print("restored pip")\n')
    (helpers / "actuator_bench.py").write_text('import sys\nprint("app", sys.argv[1:])\n')
    for module in ("PySide6", "pyqtgraph", "numpy", "serial"):
        (helpers / f"{module}.py").touch()
    result = run_launcher(tmp_path, name, PYTHONPATH=str(helpers))
    assert result.returncode == 0, result.stdout + result.stderr
    assert "restored pip" in result.stdout
    assert "'-r', 'requirements.txt'" in result.stdout
    assert "app ['--version']" in result.stdout
    again = run_launcher(tmp_path, name, PYTHONPATH=str(helpers))
    assert again.returncode == 0 and "pip ['install'" not in again.stdout
    (helpers / "pyqtgraph.py").unlink()
    repaired = run_launcher(tmp_path, name, PYTHONPATH=str(helpers))
    assert "'-r', 'requirements.txt'" in repaired.stdout
