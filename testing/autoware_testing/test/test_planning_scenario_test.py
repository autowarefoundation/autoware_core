# Copyright 2026 The Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The scenario test wrapper's reading of a run and of a batch, against a fake runner."""

import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from autoware_testing.planning import scenario_test
import pytest

# Stands in for `python -m autoware_carla_scenario.examples.run`: writes what the real runner
# leaves in the directory the run (hydra.run.dir) or the batch (hydra.sweep.dir) is given.
FAKE_RUNNER = r"""
import json, sys
from pathlib import Path
args = sys.argv[1:]
cases = json.loads(Path(__file__).with_name("cases.json").read_text())
dirs = dict(a.split("=", 1) for a in args if a.startswith("hydra."))
if "--multirun" in args:
    out = Path(dirs["hydra.sweep.dir"])
    assert not out.exists() or not any(out.iterdir()), "a batch's directory starts empty"
    out.mkdir(parents=True, exist_ok=True)
    (out / "batch_results.json").write_text(json.dumps(cases))
    sys.exit(0 if all(c["passed"] for c in cases) else 1)
out = Path(dirs["hydra.run.dir"])
(out / "Scenario_result.json").write_text(json.dumps(cases[0]))
sys.exit(0 if cases[0]["passed"] else 1)
"""


def _case(passed, spawn_s):
    return {
        "scenario": "planning/stop_sign_sweep#1",
        "overrides": [f"ego.spawn_s={spawn_s}"],
        "passed": passed,
        "message": "stopped" if passed else "did not stop",
        "elapsed_seconds": 12.5,
    }


@pytest.fixture
def fake_python(tmp_path):
    """A 'python' that runs FAKE_RUNNER whatever module it is asked for."""
    runner = tmp_path / "bin" / "runner.py"
    runner.parent.mkdir()
    runner.write_text(FAKE_RUNNER)
    python = tmp_path / "bin" / "python"
    python.write_text(
        "#!/bin/sh\n"
        f'[ "$1" = -c ] && exec {sys.executable} "$@"\n'  # the wrapper asks for site-packages
        f'shift 2\nexec {sys.executable} {runner} "$@"\n'  # -m <module> <overrides>
    )
    python.chmod(0o755)

    def with_cases(*cases):
        (runner.parent / "cases.json").write_text(json.dumps(list(cases)))
        return python

    return with_cases


def _run(python, tmp_path, *overrides):
    return scenario_test.run_planning_scenario(
        "stop_sign", "pkg:factory", list(overrides), tmp_path / "out", python=python
    )


def _junit(run, tmp_path):
    path = tmp_path / "result.xml"
    scenario_test.write_junit(path, run, "stop_sign")
    suite = ET.parse(path).getroot()
    return suite, [
        (case.get("name"), case.find("failure") is not None) for case in suite.iter("testcase")
    ]


def test_is_multirun():
    assert scenario_test.is_multirun(["--multirun", "scenario=a*"])
    assert scenario_test.is_multirun(["-m"])
    assert not scenario_test.is_multirun(["scenario=a", "map=b"])


def test_a_single_run_reads_its_result(fake_python, tmp_path):
    run = _run(fake_python(_case(True, 29)), tmp_path, "scenario=planning/stop_sign")
    assert run.passed and run.cases is None and run.message == "stopped"
    assert _junit(run, tmp_path)[1] == [("stop_sign", False)]


def test_a_batch_passes_when_every_case_passes(fake_python, tmp_path):
    python = fake_python(_case(True, 29), _case(True, 39))
    run = _run(python, tmp_path, "--multirun", "scenario=planning/stop_sign_sweep*")
    assert run.passed, run.message
    assert run.message == "2/2 cases passed"
    assert any(c.startswith("hydra.sweep.dir=") for c in run.command)
    assert not any(c.startswith("hydra.run.dir=") for c in run.command)
    assert [c["case"] for c in run.summary()["cases"]] == ["ego.spawn_s=29", "ego.spawn_s=39"]
    suite, cases = _junit(run, tmp_path)
    assert suite.get("tests") == "2" and suite.get("failures") == "0"
    assert cases == [("stop_sign[ego.spawn_s=29]", False), ("stop_sign[ego.spawn_s=39]", False)]


def test_a_batch_fails_with_the_cases_that_failed(fake_python, tmp_path):
    python = fake_python(_case(True, 29), _case(False, 39))
    run = _run(python, tmp_path, "--multirun", "scenario=planning/stop_sign_sweep*")
    assert not run.passed
    assert run.message == "1/2 cases passed; failed: [ego.spawn_s=39] did not stop"
    suite, cases = _junit(run, tmp_path)
    assert suite.get("failures") == "1"
    assert cases == [("stop_sign[ego.spawn_s=29]", False), ("stop_sign[ego.spawn_s=39]", True)]


def test_a_batch_without_cases_fails(fake_python, tmp_path):
    run = _run(fake_python(), tmp_path, "--multirun", "scenario=nothing*")
    assert not run.passed and run.message == "0/0 cases passed"
    assert _junit(run, tmp_path)[1] == [("stop_sign", True)]


def test_no_result_fails_as_one_case(tmp_path):
    run = scenario_test.ScenarioRun(
        name="stop_sign", returncode=1, output_dir=tmp_path, wall_time_s=1.0, command=[]
    )
    assert not run.passed and "left no result" in run.message
    assert _junit(run, tmp_path)[1] == [("stop_sign", True)]


def test_skipped(tmp_path):
    path = Path(tmp_path) / "r.xml"
    scenario_test.write_junit(path, None, "stop_sign", skipped="no environment")
    suite = ET.parse(path).getroot()
    assert suite.get("skipped") == "1" and suite.find("testcase/skipped") is not None
