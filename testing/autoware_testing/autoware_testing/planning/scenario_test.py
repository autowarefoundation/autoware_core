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
r"""Run one planning scenario test: the scenario framework's own runner, in its own environment.

The scenario framework (``autoware-carla-scenario``) and the scenario package
(``autoware-eval-scenarios``) live in a pipx-managed virtual environment created on the ROS
Python with ``--system-site-packages``, so ``rclpy``, the message packages and this package
stay importable there. This module finds that environment, runs
``python -m autoware_carla_scenario.examples.run`` in it with the planner pipeline as the
ego's driver policy, and reads back the scenario's result JSON and the planner's per-tick
record. With ``--multirun`` among the overrides the run is a batch, one case per sweep point:
its ``batch_results.json`` is read instead, and the test passes when every case does. It is what ``add_planning_scenario_test()`` (CMake) and the ``planning_scenario``
pytest fixture call.

Command line (``ament_add_test`` runs it, see ``cmake/add_planning_scenario_test.cmake``)::

    python3 -m autoware_testing.planning.scenario_test --name stop_sign \\
        --policy stop_line_pipeline:driver --pythonpath <dir> \\
        --output-dir <dir> --junit <file.xml> -- scenario=planning/stop_sign map=...
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from dataclasses import field
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from typing import Any
from typing import Optional
from typing import Sequence
from xml.sax.saxutils import escape

#: The pipx venv name: ``pipx install autoware-carla-scenario``.
VENV_NAME = "autoware-carla-scenario"
#: Overrides every scenario test passes; ``+planning_test=default`` ships in autoware-eval-scenarios.
DEFAULT_OVERRIDES = ("+planning_test=default",)
#: Where a batch (``--multirun``) writes under the output directory: it has to start empty.
BATCH_SUBDIR = "batch"


def is_multirun(overrides: Sequence[str]) -> bool:
    """Whether *overrides* ask for a batch, as Hydra reads them (``--multirun`` or ``-m``)."""
    return any(o in ("--multirun", "-m") for o in overrides)


class ScenarioEnvironmentMissing(RuntimeError):
    """The scenario environment (the pipx venv) is not installed."""


def find_scenario_python() -> Path:
    """Find the Python of the scenario environment.

    ``AUTOWARE_PLANNING_SCENARIO_PYTHON`` names it directly; otherwise the pipx venv
    ``autoware-carla-scenario`` under ``$PIPX_HOME`` (pipx's default ``~/.local/share/pipx``
    and the system ``/opt/pipx`` are tried as well).
    """
    explicit = os.environ.get("AUTOWARE_PLANNING_SCENARIO_PYTHON")
    if explicit:
        path = Path(explicit)
        if not path.exists():
            raise ScenarioEnvironmentMissing(
                f"AUTOWARE_PLANNING_SCENARIO_PYTHON={path} does not exist"
            )
        return path
    homes = [os.environ.get("PIPX_HOME"), "~/.local/share/pipx", "~/.local/pipx", "/opt/pipx"]
    tried = []
    for home in homes:
        if not home:
            continue
        python = Path(home).expanduser() / "venvs" / VENV_NAME / "bin" / "python"
        tried.append(str(python))
        if python.exists():
            return python
    raise ScenarioEnvironmentMissing(
        "no scenario environment; install it with "
        "`pipx install --system-site-packages autoware-carla-scenario` and "
        "`pipx inject autoware-carla-scenario autoware-eval-scenarios` (tried: "
        + ", ".join(tried)
        + ")"
    )


def _site_packages(python: Path) -> str:
    return subprocess.run(
        [str(python), "-c", "import sysconfig; print(sysconfig.get_paths()['purelib'])"],
        check=True,
        capture_output=True,
        text=True,
        env={"PATH": os.environ.get("PATH", "")},
    ).stdout.strip()


def default_domain_id(name: str) -> int:
    """Pick a ROS domain per test name, so parallel scenario tests do not see each other.

    The planners and their I/O node share one process; the domain only keeps other processes'
    traffic out. 101..200 stays clear of the default domain and of launch_testing's range.
    """
    return 101 + sum(name.encode()) % 100


@dataclass
class ScenarioRun:
    """What one scenario run left behind."""

    name: str
    returncode: int
    output_dir: Path
    wall_time_s: float
    command: list[str]
    #: The scenario's ``*_result.json`` (``passed``, ``message``, ``condition_statuses``, ...).
    result: Optional[dict[str, Any]] = None
    #: One record per planner tick (``PLANNING_SCENARIO_LOG``): what updated, spin times, ...
    planning_records: list[dict[str, Any]] = field(default_factory=list)
    log_path: Optional[Path] = None
    #: A batch's cases, its ``batch_results.json`` entries; ``None`` for a single run.
    cases: Optional[list[dict[str, Any]]] = None

    @property
    def passed(self) -> bool:
        return self.returncode == 0 and bool(self.result and self.result.get("passed"))

    @property
    def message(self) -> str:
        if self.result is not None:
            return str(self.result.get("message", ""))
        return f"the scenario run exited with {self.returncode} and left no result (see {self.log_path})"

    def summary(self) -> dict[str, Any]:
        """Pass/fail plus the timing a planner test is judged on."""
        spins: dict[str, list[float]] = {}
        for record in self.planning_records:
            for key, value in record.items():
                if key.startswith("spin_s."):
                    spins.setdefault(key[len("spin_s.") :], []).append(value)
        summary: dict[str, Any] = {
            "name": self.name,
            "passed": self.passed,
            "message": self.message,
            "sim_time_s": self.result.get("elapsed_seconds") if self.result else None,
            "wall_time_s": round(self.wall_time_s, 3),
            "ticks": len(self.planning_records),
            "spin_s": {
                group: {
                    "first": round(v[0], 4),
                    "max_after_first": round(max(v[1:], default=0.0), 4),
                    "mean_after_first": round(sum(v[1:]) / max(len(v) - 1, 1), 5),
                }
                for group, v in spins.items()
            },
        }
        if self.cases is not None:
            summary["cases"] = [
                {
                    "case": case_label(case),
                    "passed": bool(case.get("passed")),
                    "message": str(case.get("message", "")),
                    "sim_time_s": case.get("elapsed_seconds"),
                }
                for case in self.cases
            ]
        return summary


def case_label(case: dict[str, Any]) -> str:
    """A batch case by its sweep point: ``ego.spawn_s=29,ego.initial_speed_kmh=0``."""
    return ",".join(map(str, case.get("overrides") or [])) or str(case.get("scenario", "?"))


def batch_result(cases: list[dict[str, Any]]) -> dict[str, Any]:
    """The result of a batch as one: passed when it has cases and every one passed."""
    failed = [case for case in cases if not case.get("passed")]
    message = f"{len(cases) - len(failed)}/{len(cases)} cases passed"
    if failed:
        message += "; failed: " + "; ".join(
            f"[{case_label(case)}] {case.get('message', '')}" for case in failed
        )
    return {"passed": bool(cases) and not failed, "message": message, "elapsed_seconds": None}


def run_planning_scenario(
    name: str,
    policy: str,
    overrides: Sequence[str],
    output_dir: Path,
    pythonpath: Sequence[str] = (),
    env: Optional[dict[str, str]] = None,
    timeout_s: float = 600.0,
    domain_id: Optional[int] = None,
    python: Optional[Path] = None,
) -> ScenarioRun:
    """Run one scenario with *policy* (``module:factory``) driving the ego.

    *overrides* are Hydra overrides (``scenario=...``, ``map=...``); ``ego.entity``,
    ``driver.policy`` and ``hydra.run.dir`` are set here, after :data:`DEFAULT_OVERRIDES`.
    *pythonpath* is where *policy*'s module is.
    """
    python = python or find_scenario_python()
    output_dir = Path(output_dir).resolve()
    if output_dir.exists():
        shutil.rmtree(output_dir)
    output_dir.mkdir(parents=True)
    run_env = dict(os.environ)
    # ROS's setup scripts put the ROS site-packages on PYTHONPATH, ahead of the venv's own:
    # the venv's (the scenario framework's pinned dependencies) has to come first.
    run_env["PYTHONPATH"] = os.pathsep.join(
        [_site_packages(python), *map(str, pythonpath)]
        + [p for p in run_env.get("PYTHONPATH", "").split(os.pathsep) if p]
    )
    run_env["PLANNING_SCENARIO_LOG"] = str(output_dir / "planning.jsonl")
    run_env["ROS_DOMAIN_ID"] = str(domain_id if domain_id is not None else default_domain_id(name))
    run_env.setdefault("PYTHONUNBUFFERED", "1")
    run_env.update(env or {})
    overrides = [*DEFAULT_OVERRIDES, *overrides]
    if not any(o.startswith("ego.entity=") for o in overrides):
        overrides.append("ego.entity=carla_driver")
    batch_dir = output_dir / BATCH_SUBDIR if is_multirun(overrides) else None
    command = [
        str(python),
        "-m",
        "autoware_carla_scenario.examples.run",
        *overrides,
        f"driver.policy={policy}",
        f"hydra.sweep.dir={batch_dir}" if batch_dir else f"hydra.run.dir={output_dir}",
    ]
    log_path = output_dir / "scenario.log"
    start = time.monotonic()
    with open(log_path, "w", encoding="utf-8") as log:
        try:
            returncode = subprocess.run(
                command,
                env=run_env,
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=timeout_s,
                check=False,
            ).returncode
        except subprocess.TimeoutExpired:
            log.write(f"\n[scenario_test] killed after {timeout_s} s\n")
            returncode = -1
    run = ScenarioRun(
        name=name,
        returncode=returncode,
        output_dir=output_dir,
        wall_time_s=time.monotonic() - start,
        command=command,
        log_path=log_path,
    )
    if batch_dir is not None:
        batch_results = batch_dir / "batch_results.json"
        if batch_results.exists():
            run.cases = json.loads(batch_results.read_text(encoding="utf-8"))
            run.result = batch_result(run.cases)
    else:
        results = sorted(output_dir.glob("*_result.json"))
        if results:
            run.result = json.loads(results[0].read_text(encoding="utf-8"))
    records = output_dir / "planning.jsonl"
    if records.exists():
        run.planning_records = [
            json.loads(line) for line in records.read_text().splitlines() if line
        ]
    return run


def _attr(text: str) -> str:
    return escape(text, {chr(34): "&quot;"})


def write_junit(path: Path, run: Optional[ScenarioRun], name: str, skipped: str = "") -> None:
    """The format ``ament_add_test``'s RESULT_FILE expects.

    One ``<testcase>`` per scenario, or per case of a batch (``name[case]``).
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    seconds = f"{run.wall_time_s:.3f}" if run else "0"
    tail = ""
    if run is not None and not run.passed and run.log_path and run.log_path.exists():
        tail = "\n".join(run.log_path.read_text(errors="replace").splitlines()[-60:])
    # (name, failure message or None, sim seconds)
    cases: list[tuple[str, Optional[str], str]] = []
    if run is not None and run.cases:
        for case in run.cases:
            failure = None if case.get("passed") else str(case.get("message", ""))
            sim = case.get("elapsed_seconds")
            cases.append((f"{name}[{case_label(case)}]", failure, f"{sim or 0:.3f}"))
    elif run is not None:
        cases.append((name, None if run.passed else run.message, seconds))
    else:
        cases.append((name, None, "0"))
    out = ""
    if run is not None:
        out = f"<system-out>{escape(json.dumps(run.summary(), indent=2))}</system-out>"
    body = []
    for i, (case_name, failure, case_seconds) in enumerate(cases):
        inner = f'<skipped message="{_attr(skipped)}"/>' if skipped else ""
        if failure is not None:
            inner = f'<failure message="{_attr(failure)}">{escape(tail)}</failure>'
        body.append(
            f'<testcase classname="planning_scenario" name="{escape(case_name)}" '
            f'time="{case_seconds}">{inner}{out if i == 0 else ""}</testcase>'
        )
    # A batch that left no result (or a run that failed outside its cases) fails as a whole.
    if run is not None and not run.passed and all(failure is None for _, failure, _ in cases):
        body = [
            f'<testcase classname="planning_scenario" name="{escape(name)}" time="{seconds}">'
            f'<failure message="{_attr(run.message)}">{escape(tail)}</failure>{out}</testcase>'
        ]
    failures = sum("<failure" in case for case in body)
    path.write_text(
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        f'<testsuite name="planning_scenario" tests="{len(body)}" failures="{failures}" '
        f'errors="0" skipped="{int(bool(skipped))}" time="{seconds}">'
        + "".join(body)
        + "</testsuite>\n",
        encoding="utf-8",
    )


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--name", required=True)
    parser.add_argument("--policy", required=True, help="module:factory building the driver")
    parser.add_argument("--pythonpath", action="append", default=[])
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--junit", type=Path)
    parser.add_argument("--timeout", type=float, default=600.0)
    parser.add_argument("--env", action="append", default=[], metavar="KEY=VALUE")
    parser.add_argument("overrides", nargs="*", help="Hydra overrides for the scenario run")
    args = parser.parse_args(argv)
    try:
        python = find_scenario_python()
    except ScenarioEnvironmentMissing as missing:
        # Skipped, not failed, unless the environment is required: a workspace without the
        # scenario environment still builds and runs its other tests.
        print(f"[scenario_test] {missing}", file=sys.stderr)
        if os.environ.get("AUTOWARE_PLANNING_SCENARIO_REQUIRED", "0") == "1":
            return 1
        if args.junit:
            write_junit(args.junit, None, args.name, skipped=str(missing))
        return 0
    env = dict(item.split("=", 1) for item in args.env)
    run = run_planning_scenario(
        args.name,
        args.policy,
        args.overrides,
        args.output_dir,
        pythonpath=args.pythonpath,
        env=env,
        timeout_s=args.timeout,
        python=python,
    )
    if args.junit:
        write_junit(args.junit, run, args.name)
    summary = run.summary()
    (args.output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    print(f"[scenario_test] {'PASSED' if run.passed else 'FAILED'}: {run.message}")
    print(f"[scenario_test] output: {args.output_dir}")
    return 0 if run.passed else 1


if __name__ == "__main__":
    sys.exit(main())
