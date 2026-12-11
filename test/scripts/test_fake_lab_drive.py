"""drive.sh: the process copied into the scratch Drive, with the real Drive's data folders made there, empty."""

import os
import subprocess
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "fake_lab" / "drive.sh"
PROCESS = "data_design_study/261120_"


def _drive(tmp_path: Path) -> subprocess.CompletedProcess:
    """Run the script with the scratch and real Drives under `tmp_path`."""
    env = {**os.environ, "FAKE_LAB_HOME": str(tmp_path / "fake"), "HUSKY_DRIVE_ROOT": str(tmp_path / "real"),
           "FAKE_LAB_PROCESS": PROCESS}
    return subprocess.run([str(SCRIPT)], env=env, capture_output=True, text=True)


def test_the_copy_gets_the_process_and_every_data_folder_empty(tmp_path):
    """Each folder under the real data_experiment/ is made in the copy without its content; the real Drive stays."""
    real, copy = tmp_path / "real", tmp_path / "fake" / "drive"
    (real / PROCESS).mkdir(parents=True)
    (real / PROCESS / "process.json").write_text("{}")
    for folder in ("bar_action_live_replan_exe", "base_exp"):
        (real / "data_experiment" / folder / "20261208").mkdir(parents=True)
    (real / "data_experiment" / "notes.txt").write_text("a file, not a folder")
    before = sorted(real.rglob("*"))
    done = _drive(tmp_path)
    assert done.returncode == 0, done.stderr
    assert (copy / PROCESS / "process.json").is_file()
    made = sorted(path.name for path in (copy / "data_experiment").iterdir())
    assert made == ["bar_action_live_replan_exe", "base_exp"]
    assert not any((copy / "data_experiment" / "base_exp").iterdir()) and sorted(real.rglob("*")) == before


def test_a_drive_without_data_folders_still_copies_the_process(tmp_path):
    """No data_experiment/ on the real Drive: nothing is made, and the script does not fail."""
    real = tmp_path / "real"
    (real / PROCESS).mkdir(parents=True)
    (real / PROCESS / "process.json").write_text("{}")
    done = _drive(tmp_path)
    assert done.returncode == 0, done.stderr
    assert not (tmp_path / "fake" / "drive" / "data_experiment").exists()
