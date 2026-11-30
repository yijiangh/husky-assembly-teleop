"""copy_run.sh: a simulation's run copied from the scratch Drive onto the real one, marked sim, or refused."""

import json
import os
import subprocess
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[2] / "scripts" / "fake_lab" / "copy_run.sh"
PROCESS = "data_design_study/261120_"


def _copy(tmp_path: Path, run: str = "20261123_114137") -> subprocess.CompletedProcess:
    """Run the script with the scratch and real Drives under `tmp_path`."""
    env = {**os.environ, "FAKE_LAB_HOME": str(tmp_path / "fake"), "HUSKY_DRIVE_ROOT": str(tmp_path / "real")}
    return subprocess.run([str(SCRIPT), PROCESS, run], env=env, capture_output=True, text=True)


def _drives(tmp_path: Path, run_json: dict, real_runs: bool = True) -> Path:
    """A scratch run, and the real Drive's process folder (with its runs/ if `real_runs`); the real runs/ folder."""
    source = tmp_path / "fake" / "drive" / PROCESS / "runs" / "20261123_114137"
    source.mkdir(parents=True)
    (source / "run.json").write_text(json.dumps(run_json))
    (source / "events.jsonl").write_text("{}\n")
    real = tmp_path / "real" / PROCESS
    real.mkdir(parents=True)
    (real / "process.json").write_text("{}")
    if real_runs:
        (real / "runs").mkdir()
    return real / "runs"


def test_an_older_run_is_copied_and_marked_sim(tmp_path):
    """Without "environment" the copy says sim; the scratch run is left as it was."""
    runs = _drives(tmp_path, {"name": "20261123_114137"})
    done = _copy(tmp_path)
    assert done.returncode == 0, done.stderr
    assert json.loads((runs / "20261123_114137" / "run.json").read_text())["environment"] == "sim"
    assert (runs / "20261123_114137" / "events.jsonl").is_file()
    assert "environment" not in json.loads(next((tmp_path / "fake").rglob("run.json")).read_text())


def test_a_real_run_an_existing_one_or_no_runs_folder_is_refused(tmp_path):
    """Nothing is copied when the run says real, is there already, or the real process has no runs/ folder."""
    runs = _drives(tmp_path, {"environment": "real"})
    refused = _copy(tmp_path)
    assert refused.returncode != 0 and "says it is a real run" in refused.stderr and not any(runs.iterdir())
    (next((tmp_path / "fake").rglob("run.json"))).write_text(json.dumps({"environment": "sim"}))
    (runs / "20261123_114137").mkdir()
    assert "exists already" in _copy(tmp_path).stderr
    (runs / "20261123_114137").rmdir()
    runs.rmdir()
    assert "no runs/ folder" in _copy(tmp_path).stderr and not runs.exists()
