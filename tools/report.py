"""
    Builds the project, runs every check that exists, and assembles the report
    against the success criteria of docs/project.md.

    This script computes no criterion formula. The numbers come from the C++
    programs (apps/report/accuracy.cpp, apps/report/kitti_run.cpp,
    apps/report/batch_scaling.cpp, benchmarks/ekf_bench.cpp and
    benchmarks/eigen_bench.cpp) and from
    foreign_impl/ref_ekf.py. The
    targets come from include/sensor_fusion/ekf/targets.h. The script runs the
    programs, reads their JSON, compares the numbers with the targets and
    prints them. A result that did not run is never shown as met.

    Usage, from anywhere:
        python tools/report.py [--build-dir DIR] [--oxts DIR] [--seeds N]
                               [--python EXE] [--skip-build] [--strict]
                               [--no-docs] [--plain]

    With rich installed (tools/requirements.txt) the terminal view has
    spinners, a panel and a coloured table; otherwise, or with --plain, it is
    plain text. NO_COLOR and a non-terminal stdout turn colours off.

    Writes docs/report/summary.md, docs/report/accuracy.md,
    docs/report/kitti.md and docs/report/benchmarks.md, and prints one table.
    The benchmarks are built in a separate Release tree, <build>/bench;
    eigen_bench only when CMake finds Eigen there. The
    raw JSON stays in <build>/report/. Exit status: 0 the report was made, 1 the build failed or
    the script itself failed; with --strict, also 1 when a criterion is not met.
"""

import argparse
import contextlib
import dataclasses
import datetime
import json
import os
import pathlib
import platform
import re
import shlex
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ElementTree

try:  # Optional: a nicer terminal view. Without it the output is plain.
    import rich.console
    import rich.markup
except ImportError:
    rich = None

ROOT = pathlib.Path(__file__).resolve().parents[1]
TARGETS_H = ROOT / "include/sensor_fusion/ekf/targets.h"
DOCS_REPORT = ROOT / "docs/report"
DEFAULT_OXTS = "data/kitti/2011_09_26/2011_09_26_drive_0009_sync/oxts"
STDERR_TAIL_LINES = 15

# Statuses. Only MET is green.
MET = "met"
NOT_MET = "not met"
NOT_RUN = "not run"
NOT_MEASURED = "not measured"
STALE = "stale"
PARTIAL = "partial"

COLOURS = {MET: "32", PARTIAL: "33"}  # Everything else is red (31).


# --------------------------------------------------------------------------
# Running steps

@dataclasses.dataclass
class Step:
    name: str
    command: list
    status: str = NOT_RUN  # "ok", "failed" or NOT_RUN.
    exit_code: int | None = None
    seconds: float = 0.0
    reason: str = ""  # Why it did not run, or the tail of its stderr.

    @property
    def ok(self):
        return self.status == "ok"


def run_step(steps, name, command, quiet=True, env=None, stdout_path=None):
    """Runs command from the repository root and records it as a step.

    env adds variables to the environment. With stdout_path, the standard
    output is written to that file instead of being kept as the reason.
    """
    # Paths under the repository are passed relative to it, so the outputs
    # and the committed report do not hold this machine's absolute paths.
    prefix = str(ROOT) + os.sep
    parts = [str(part) for part in command]
    parts = [part[len(prefix):] if part.startswith(prefix) else
             "." if part == str(ROOT) else part for part in parts]
    step = Step(name, parts)
    steps.append(step)
    start = time.monotonic()
    with UI.running(step):
        try:
            result = subprocess.run(step.command, cwd=ROOT, text=True,
                                    capture_output=quiet or stdout_path is not None,
                                    env={**os.environ, **env} if env else None)
        except OSError as error:
            result = None
            step.status = "failed"
            step.reason = str(error)
    step.seconds = time.monotonic() - start
    if result is not None:
        step.exit_code = result.returncode
        step.status = "ok" if result.returncode == 0 else "failed"
        stdout = result.stdout or ""
        if stdout_path is not None:
            pathlib.Path(stdout_path).write_text(stdout)
            stdout = ""
        if quiet:
            output = (result.stderr or "") + stdout
            step.reason = "\n".join(
                output.strip().splitlines()[-STDERR_TAIL_LINES:])
    UI.finished(step)
    return step


def skip_step(steps, name, reason):
    step = Step(name, [], NOT_RUN, reason=reason)
    steps.append(step)
    UI.finished(step)
    return step


def read_json(path):
    try:
        return json.loads(pathlib.Path(path).read_text())
    except (OSError, ValueError):
        return None


def remove(path):
    try:
        pathlib.Path(path).unlink()
    except FileNotFoundError:
        pass


# --------------------------------------------------------------------------
# Environment and targets

def command_output(command):
    try:
        result = subprocess.run(command, cwd=ROOT, text=True,
                                capture_output=True, check=True)
    except (OSError, subprocess.CalledProcessError):
        return None
    return result.stdout.strip()


def cmake_cache(build_dir):
    values = {}
    try:
        text = (build_dir / "CMakeCache.txt").read_text()
    except OSError:
        return values
    for line in text.splitlines():
        match = re.match(r"^([A-Za-z0-9_]+):[A-Z]+=(.*)$", line)
        if match:
            values[match.group(1)] = match.group(2)
    return values


def python_module_version(python, module):
    return command_output(
        [python, "-c", f"import {module}; print({module}.__version__)"])


def cpu_text(scaling):
    """The CPU model as batch_scaling detected it, which is the machine its
    timings come from."""
    if not scaling_valid(scaling):
        return "unknown (batch_scaling did not run)"
    return scaling["machine"].get("cpu_model") or "unknown (not reported by the system)"


def environment(build_dir, python, scaling):
    cache = cmake_cache(build_dir)
    compiler = cache.get("CMAKE_CXX_COMPILER", "")
    compiler_version = None
    if compiler:
        version = command_output([compiler, "--version"])
        compiler_version = version.splitlines()[0] if version else None
    commit = command_output(["git", "rev-parse", "--short", "HEAD"])
    dirty = command_output(["git", "status", "--porcelain",
                            "--untracked-files=no"])
    return {
        "commit": (commit or "unknown") + (" (uncommitted changes)" if dirty else ""),
        "branch": command_output(["git", "rev-parse", "--abbrev-ref", "HEAD"]) or "unknown",
        "date": datetime.date.today().isoformat(),
        "platform": f"{platform.system()} {platform.release()} {platform.machine()}",
        "cpu": cpu_text(scaling),
        "cpu_cores": str(os.cpu_count()),
        "compiler": compiler_version or compiler or "unknown",
        "build_type": cache.get("CMAKE_BUILD_TYPE") or "(none)",
        "cmake": (command_output(["cmake", "--version"]) or "unknown").splitlines()[0],
        "python": command_output([python, "-c", "import platform; print(platform.python_version())"]) or "unknown",
        "filterpy": python_module_version(python, "filterpy") or "not installed",
    }


def read_targets():
    """The kCriterion* constants of targets.h, as floats."""
    text = TARGETS_H.read_text()
    pattern = r"inline\s+constexpr\s+double\s+(kCriterion\w+)\s*=\s*([^;]+);"
    return {name: float(value) for name, value in re.findall(pattern, text)}


# --------------------------------------------------------------------------
# ctest

def read_junit(path):
    """{test name: "passed" | "failed" | "skipped"} from ctest's JUnit file."""
    try:
        tree = ElementTree.parse(path)
    except (OSError, ElementTree.ParseError):
        return {}
    results = {}
    for case in tree.iter("testcase"):
        status = case.get("status")
        if status is None:
            if case.find("failure") is not None or case.find("error") is not None:
                status = "failed"
            elif case.find("skipped") is not None:
                status = "skipped"
            else:
                status = "passed"
        if status == "run":
            status = "passed"
        if status == "fail":
            status = "failed"
        if status == "notrun":
            status = "skipped"
        results[case.get("name")] = status
    return results


# --------------------------------------------------------------------------
# Coverage of the NMEA parser (criterion 6)

NMEA_SOURCES = "include/sensor_fusion/io/nmea/"


def llvm_tool(name):
    """The command that runs an LLVM tool, or None when it is not found.

    On macOS the tools come with Xcode and run through xcrun; elsewhere they
    must be on PATH next to clang++.
    """
    if platform.system() == "Darwin" and command_output(["xcrun", "--find", name]):
        return ["xcrun", name]
    if shutil.which(name):
        return [name]
    return None


def measure_coverage(steps, build_dir):
    """Builds nmea_tests with source-based coverage in its own build directory,
    runs it and returns the llvm-cov summary of NMEA_SOURCES, or None.

    The returned reason says why nothing was measured.
    """
    names = ("coverage configure", "coverage build", "coverage run",
             "coverage merge", "coverage export")
    clang = shutil.which("clang++")
    profdata = llvm_tool("llvm-profdata")
    cov = llvm_tool("llvm-cov")
    missing = [name for name, found in (("clang++", clang), ("llvm-profdata", profdata),
                                        ("llvm-cov", cov)) if not found]
    if missing:
        reason = "not found: " + ", ".join(missing)
        for name in names:
            skip_step(steps, name, reason)
        return None, reason

    cov_dir = build_dir / "coverage"
    raw = cov_dir / "nmea_tests.profraw"
    merged = cov_dir / "nmea_tests.profdata"
    summary = cov_dir / "nmea_coverage.json"
    for path in (raw, merged, summary):
        remove(path)
    program = cov_dir / "nmea_tests"
    commands = [
        ("coverage configure", ["cmake", "-S", ROOT, "-B", cov_dir,
                                "-DCMAKE_CXX_COMPILER=clang++",
                                "-DCMAKE_BUILD_TYPE=Debug",
                                "-DCMAKE_CXX_FLAGS=-fprofile-instr-generate -fcoverage-mapping"],
         {}),
        ("coverage build", ["cmake", "--build", cov_dir, "--target", "nmea_tests",
                            "--parallel"], {}),
        ("coverage run", [program], {"LLVM_PROFILE_FILE": str(raw)}),
        ("coverage merge", profdata + ["merge", "-sparse", raw, "-o", merged], {}),
    ]
    for index, (name, command, env) in enumerate(commands):
        if not run_step(steps, name, command, env=env).ok:
            for later in names[index + 1:]:
                skip_step(steps, later, f"{name} failed")
            return None, f"{name} failed"
    export = cov + ["export", "-summary-only", program,
                    "-instr-profile", merged, NMEA_SOURCES]
    if not run_step(steps, "coverage export", export, stdout_path=summary).ok:
        return None, "coverage export failed"
    try:
        totals = read_json(summary)["data"][0]["totals"]
        return {kind: {"covered": totals[kind]["covered"],
                       "count": totals[kind]["count"]}
                for kind in ("lines", "branches")}, ""
    except (TypeError, KeyError, IndexError):
        return None, "llvm-cov export has no totals"


# --------------------------------------------------------------------------
# Criteria

@dataclasses.dataclass
class Criterion:
    id: str
    target: str
    measured: str
    status: str
    source: str
    note: str = ""


def percent(value):
    return "n/a" if value is None else f"{value * 100:.1f}%"


def times(value):
    return "n/a" if value is None else f"{value:.2f}x"


def criterion_1(compare, targets):
    bound = targets.get("kCriterion1MaxDifference")
    target = "max |own-filterpy| <= " + (f"{bound:g}" if bound is not None else "?")
    source = "filterpy_compare.json"
    if bound is None:
        return Criterion("1", target, "n/a", NOT_RUN, "targets.h",
                         "kCriterion1MaxDifference is missing from targets.h")
    if compare is None:
        return Criterion("1", target, "n/a", NOT_RUN, source,
                         "the filterpy comparison did not run")
    runs = compare.get("runs", {})
    missing = [name for name in ("full", "outage") if name not in runs]
    errors = [f"{name}: {run['error']}" for name, run in runs.items() if "error" in run]
    if missing or errors:
        note = "; ".join(errors + [f"no {name} run" for name in missing])
        return Criterion("1", target, "n/a", NOT_RUN if missing else NOT_MET,
                         source, note)
    values = [value for run in runs.values()
              for value in run["max_abs_diff"].values()]
    if not values or any(value is None for value in values):
        return Criterion("1", target, "n/a", NOT_MET, source,
                         "a difference is missing")
    largest = max(values)
    status = MET if largest <= bound else NOT_MET
    return Criterion("1", target, f"max {largest:.2g}", status, source,
                     "KITTI drive, both runs, position, yaw, speed and std; "
                     f"filterpy {compare.get('filterpy_version', '?')}")


def criterion_from_accuracy(identifier, accuracy, targets, constant, shown,
                            target_text):
    source = "accuracy.json"
    bound = targets.get(constant)
    target = target_text(bound) if bound is not None else "?"
    if accuracy is None:
        return Criterion(identifier, target, "n/a", NOT_RUN, source,
                         "accuracy did not run")
    if accuracy.get("producer") != "accuracy" or accuracy.get("schema") != 1:
        return Criterion(identifier, target, "n/a", STALE, source,
                         "unknown producer or schema")
    entry = accuracy.get("criteria", {}).get(identifier)
    if entry is None:
        return Criterion(identifier, target, "n/a", NOT_RUN, source,
                         f"criterion {identifier} is not in the file")
    seeds = accuracy.get("seeds", 0)
    measured = (f"median {shown(entry.get('median'))}, "
                f"min {shown(entry.get('min'))}, max {shown(entry.get('max'))}, "
                f"{entry.get('seeds_met', 0)}/{seeds} seeds")
    if bound is None or entry.get("target") != bound:
        return Criterion(identifier, target, measured, STALE, source,
                         f"the file was made with target {entry.get('target')}, "
                         f"targets.h has {bound}; rebuild accuracy")
    status = MET if entry.get("verdict") == "met" else NOT_MET
    return Criterion(identifier, target, measured, status, source,
                     "synthetic drive, known start, every seed must meet the target")


def scaling_valid(scaling):
    return (scaling is not None and scaling.get("producer") == "batch_scaling"
            and scaling.get("schema") == 3)


def run_at(scaling, workers):
    """The measured run with this worker count, or None."""
    return next((run for run in scaling["runs"] if run["workers"] == workers), None)


def gigahertz(mhz):
    return f"{mhz / 1000:.1f} GHz"


def machine_text(machine):
    """Describes the CPU from the machine object of batch_scaling.json."""
    logical = machine["logical_cpus"]
    classes = machine["core_classes"]
    model = machine.get("cpu_model")
    head = f"{model} ({machine['os']} {machine['arch']})" if model else \
        f"{machine['os']} {machine['arch']}"
    if not classes:
        text = f"{logical} logical CPUs, core types unknown"
    elif len(classes) == 1:
        physical = classes[0]["physical"]
        text = f"{physical} physical cores, {logical} logical CPUs"
        if classes[0].get("max_mhz"):
            text += f", up to {gigahertz(classes[0]['max_mhz'])}"
    else:
        def group_text(group):
            details = []
            if group["logical"] != group["physical"]:
                details.append(f"{group['logical']} logical")
            if group.get("max_mhz"):
                details.append(f"up to {gigahertz(group['max_mhz'])}")
            return (f"{group['physical']} {group['kind']}"
                    + (f" ({', '.join(details)})" if details else ""))
        text = (" + ".join(group_text(group) for group in classes)
                + f" cores ({logical} logical CPUs)")
    if machine.get("smt") is True:
        text += ", SMT"
    elif machine.get("smt") is False:
        text += ", no SMT"
    if machine["usable_cpus"] != logical:
        text += f"; {machine['usable_cpus']} of them usable by this process"
    return f"{head}: {text}"


def core_limit_text(scaling):
    """Says where workers stop having a fast physical core each, with the
    efficiency measured there."""
    classes = scaling["machine"]["core_classes"]
    usable = scaling["machine"]["usable_cpus"]
    if not classes:
        return ""
    fastest = classes[0]["physical"]
    if fastest >= usable:
        return ""
    if len(classes) > 1:
        where = (f"more than {fastest} workers also run on "
                 + " and ".join(group["kind"] for group in classes[1:]) + " cores"
                 + (" or share physical cores (SMT)"
                    if scaling["machine"].get("smt") else ""))
    else:
        where = f"more than {fastest} workers share physical cores (SMT)"
    run = run_at(scaling, fastest)
    if run is not None:
        where += f"; efficiency at {fastest} workers was {percent(run['efficiency'])}"
    return where


def load_text(scaling):
    """One sentence on the background load sampled by batch_scaling."""
    load = scaling.get("load") or {}
    before = load.get("before_busy_cpus")
    after = load.get("after_busy_cpus")
    if before is None and after is None:
        return "CPU load could not be sampled."
    def shown(value):
        return "n/a" if value is None else f"{value:.2f}"

    text = (f"Other processes kept {shown(before)} of "
            f"{scaling['machine']['logical_cpus']} CPUs busy before the runs "
            f"and {shown(after)} after, ")
    limit = f"{load.get('limit_busy_cpus'):g}"
    if load.get("warning"):
        return text + f"at or above the {limit} limit, so results at high worker counts may be low."
    return text + f"below the {limit} limit."


def sentence(text):
    """text with a capital first letter and a final full stop."""
    return text[:1].upper() + text[1:] + ("" if text.endswith(".") else ".")


def class_rates_text(ceiling):
    """The rate of each core class measured alone, as batch_scaling wrote it."""
    parts = []
    for group in ceiling["classes"]:
        text = f"{group['kind']} {group['core_rate']:.2f} per core"
        if abs(group["solo_rate"] - group["core_rate"]) >= 0.005:
            text += f" (measured {group['solo_rate']:.2f} on CPU {group['solo_cpu']})"
        if group["pair_cpus"]:
            text += f" and +{group['sibling_rate']:.2f} per SMT sibling"
        parts.append(text)
    return "per core class alone: " + ", ".join(parts)


BENCH_BUILDS = ("simd", "scalar")


def bench_valid(bench):
    return bench is not None and bench.get("producer") == "ekf_bench" \
        and bench.get("schema") == 1


def bench_release(bench):
    build = bench["build"]
    return build.get("optimized") is True and build.get("type") == "Release"


def criterion_4(benches, tests, scaling, targets):
    """benches maps "simd" and "scalar" to the JSON of ekf_bench and
    ekf_bench_scalar, or None where that program did not run."""
    bound = targets.get("kCriterion4MinStaticSpeedup")
    target = ("static step > " + (f"{bound:g}" if bound is not None else "?")
              + "x dynamic; SIMD; batch; no hot-path alloc")
    source = "ekf_bench_*.json, ctest.xml, batch_scaling.json"
    if bound is None:
        return Criterion("4", target, "n/a", NOT_RUN, "targets.h",
                         "kCriterion4MinStaticSpeedup is missing from targets.h")
    missing = [name for name in BENCH_BUILDS if benches.get(name) is None]
    if missing:
        return Criterion("4", target, "n/a", NOT_RUN, source,
                         "did not run: " + ", ".join(f"ekf_bench ({m})" for m in missing))
    if not all(bench_valid(benches[name]) for name in BENCH_BUILDS):
        return Criterion("4", target, "n/a", STALE, source,
                         "unknown producer or schema")
    if not all(bench_release(benches[name]) for name in BENCH_BUILDS):
        return Criterion("4", target, "n/a", NOT_MEASURED, source,
                         "ekf_bench was not built as an optimized Release build")

    speedups = {(name, op): benches[name]["static_speedup"][op]
                for name in BENCH_BUILDS for op in ("predict", "update")}
    measured = "static speedup " + "; ".join(
        f"{op} {times(speedups[('simd', op)])} SIMD, {times(speedups[('scalar', op)])} scalar"
        for op in ("predict", "update"))
    parts = []
    status = MET
    slow = [f"{op} ({name})" for (name, op), value in speedups.items() if not value > bound]
    if slow:
        status = NOT_MET
        parts.append("not above the target: " + ", ".join(slow))
    alloc = tests.get("alloc_tests") if tests else None
    if alloc is None:
        status = PARTIAL if status == MET else status
    elif alloc != "passed":
        status = NOT_MET
    parts.append(f"alloc_tests {alloc or 'did not run'}")
    if not scaling_valid(scaling):
        if status == MET:
            status = PARTIAL
        parts.append("batch approach not measured (batch_scaling did not run)")
    simd = benches["simd"]
    parts.append(f"SIMD backend {simd['simd']['backend']}; see benchmarks.md")
    parts.append(machine_text(simd["machine"]))
    return Criterion("4", target, measured, status, source, "; ".join(parts))


def eigen_valid(eigen):
    return eigen is not None and eigen.get("producer") == "eigen_bench" \
        and eigen.get("schema") == 1


def eigen_verdict(eigen, reason, targets):
    """The Eigen half of criterion 5: (status, text). status is MET when the
    filters on Eigen matrices agree with ours and the times were measured in
    an optimized build, NOT_MET when they do not agree, and None when the
    comparison did not run."""
    bound = targets.get("kCriterion5MaxEigenDifference")
    if bound is None:
        return None, "kCriterion5MaxEigenDifference is missing from targets.h"
    if eigen is None:
        return None, f"Eigen comparison did not run: {reason or 'no eigen_bench.json'}"
    if not eigen_valid(eigen):
        return None, "eigen_bench.json has an unknown producer or schema"
    if not eigen["build"]["optimized"]:
        return None, "eigen_bench was not built as an optimized Release build"
    differences = eigen["agreement"]["max_difference"]
    if any(value is None or value > bound for value in differences.values()):
        shown = ", ".join(f"{name} {value if value is not None else 'not finite'}"
                          for name, value in differences.items())
        return NOT_MET, f"the filter on Eigen matrices differs from ours: {shown}; bound {bound:g}"
    steps = {(row["matrices"], row["op"]): row["ns"]["mean"] for row in eigen["steps"]}
    times_text = "; ".join(
        f"{op} {steps[('static', op)]:.0f} ns static, "
        f"{steps[('eigen_fixed', op)]:.0f} ns Eigen fixed "
        f"({times(steps[('eigen_fixed', op)] / steps[('static', op)])})"
        for op in ("predict", "update"))
    largest = max(differences.values())
    return MET, (f"Eigen {eigen['eigen']['version']} ({eigen['eigen']['simd']}): "
                 f"{times_text}; same filter within {largest:.1e} over "
                 f"{eigen['agreement']['seeds']} drives; see benchmarks.md")


def criterion_5(scaling, targets, eigen, eigen_reason):
    bound = targets.get("kCriterion5MinEfficiency")
    target = (f">= {bound * 100:g}% of the hardware ceiling; vs Eigen"
              if bound is not None else "?")
    source = "batch_scaling.json, eigen_bench.json"
    if bound is None:
        return Criterion("5", target, "n/a", NOT_RUN, "targets.h",
                         "kCriterion5MinEfficiency is missing from targets.h")
    if scaling is None:
        return Criterion("5", target, "n/a", NOT_RUN, source,
                         "batch_scaling did not run")
    if not scaling_valid(scaling):
        return Criterion("5", target, "n/a", STALE, source,
                         "unknown producer or schema")
    runs = [run for run in scaling["runs"] if run["workers"] > 1]
    if not runs:
        return Criterion("5", target, "n/a", NOT_MEASURED, source,
                         "only one usable CPU was reported")
    raw = min(runs, key=lambda run: run["efficiency"])
    raw_text = f"raw efficiency min {percent(raw['efficiency'])} at {raw['workers']} workers"
    ceiling = scaling["ceiling"]
    parts = []
    if ceiling["measured"]:
        lowest = min(runs, key=lambda run: run["ceiling_efficiency"])
        measured = (f"min {percent(lowest['ceiling_efficiency'])} of the ceiling "
                    f"at {lowest['workers']} workers")
        status = MET if lowest["ceiling_efficiency"] >= bound else NOT_MET
        parts.append(f"{times(lowest['speedup'])} of a {times(lowest['ceiling_speedup'])} "
                     f"ceiling with {lowest['workers']} workers")
        parts.append(raw_text)
        parts.append(class_rates_text(ceiling))
    else:
        # The ceiling is never above the worker count, so a raw efficiency that
        # meets the target meets it against any ceiling too. Below the target
        # nothing tells the code from the hardware.
        measured = f"raw min {percent(raw['efficiency'])} at {raw['workers']} workers"
        if raw["efficiency"] >= bound:
            status = MET
            parts.append("raw efficiency meets the target, so the share of the "
                         "ceiling does too")
        else:
            status = NOT_MEASURED
            parts.append(ceiling["reason"])
    if raw["busy_workers"] is not None:
        parts.append(f"{raw['busy_workers']:.2f} CPUs busy with {raw['workers']} workers")
    parts.append(machine_text(scaling["machine"]))
    load = load_text(scaling).rstrip(".")
    parts.append(load[:1].lower() + load[1:])
    eigen_status, eigen_text = eigen_verdict(eigen, eigen_reason, targets)
    parts.append(eigen_text)
    # Both halves have to pass. A comparison that did not run leaves the
    # criterion partial at best.
    if NOT_MET in (status, eigen_status):
        status = NOT_MET
    elif status == MET and eigen_status is None:
        status = PARTIAL
    return Criterion("5", target, measured, status, source, "; ".join(parts))


def criterion_6(tests, coverage, coverage_reason, targets):
    bound = targets.get("kCriterion6MinCoverage")
    target = ("NMEA rejects corrupt; tests pass; >= "
              + (f"{bound * 100:g}%" if bound is not None else "?")
              + " lines and branches")
    if not tests:
        return Criterion("6", target, "n/a", NOT_RUN, "ctest.xml",
                         "ctest did not run")
    nmea = tests.get("nmea_tests")
    failed = [name for name, status in tests.items() if status != "passed"]
    passed = len(tests) - len(failed)
    measured = f"nmea_tests {nmea or 'missing'}; {passed}/{len(tests)} tests pass"
    if nmea != "passed" or failed:
        return Criterion("6", target, measured, NOT_MET, "ctest.xml",
                         "failed: " + ", ".join(failed) if failed else "")
    if bound is None:
        return Criterion("6", target, measured, NOT_RUN, "targets.h",
                         "kCriterion6MinCoverage is missing from targets.h")
    if coverage is None:
        return Criterion("6", target, measured, PARTIAL, "ctest.xml",
                         "coverage not measured: " + coverage_reason)

    shares = {}
    for kind, counts in coverage.items():
        shares[kind] = counts["covered"] / counts["count"] if counts["count"] else None
        measured += (f"; {kind} {percent(shares[kind])} "
                     f"({counts['covered']}/{counts['count']})")
    below = [kind for kind, share in shares.items() if share is None or share < bound]
    status = NOT_MET if below else MET
    note = f"llvm-cov of {NMEA_SOURCES} under nmea_tests"
    if below:
        note += "; below target: " + ", ".join(below)
    return Criterion("6", target, measured, status,
                     "ctest.xml, nmea_coverage.json", note)


def criterion_7(figure, targets, eigen, eigen_reason):
    target = "docs, CLI, 3-trajectory figure, report"
    parts = {
        "CLI apps/cli/main.cpp": (ROOT / "apps/cli/main.cpp").is_file(),
        "trajectory figure": figure is not None and figure.is_file(),
        "report docs/report/": True,  # This script writes it.
    }
    present = [name for name, ok in parts.items() if ok]
    missing = [name for name, ok in parts.items() if not ok]
    measured = f"{len(present)}/{len(parts)} parts"
    status = MET if not missing else PARTIAL if present else NOT_MET
    note = "missing: " + ", ".join(missing) if missing else ""
    # The report includes the comparison with Eigen. It counts only when it ran
    # and passed, with the same verdict as criterion 5, not when its JSON is
    # merely well formed.
    eigen_status, eigen_text = eigen_verdict(eigen, eigen_reason, targets)
    if eigen_status != MET:
        label = "Eigen measurements pending" if eigen_status is None else "Eigen comparison not met"
        note += ("; " if note else "") + f"{label}: {eigen_text}"
        if status == MET:
            status = PARTIAL
    return Criterion("7", target, measured, status, "files", note)


def evaluate(targets, accuracy, compare, tests, coverage, coverage_reason, figure,
             scaling, benches, eigen, eigen_reason):
    return [
        criterion_1(compare, targets),
        criterion_from_accuracy(
            "2", accuracy, targets, "kCriterion2MinReduction", percent,
            lambda bound: f">= {bound * 100:g}% below raw GNSS"),
        criterion_from_accuracy(
            "3", accuracy, targets, "kCriterion3MinRatio", times,
            lambda bound: f">= {bound:g}x at reacquisition"),
        criterion_4(benches, tests, scaling, targets),
        criterion_5(scaling, targets, eigen, eigen_reason),
        criterion_6(tests, coverage, coverage_reason, targets),
        criterion_7(figure, targets, eigen, eigen_reason),
    ]


# --------------------------------------------------------------------------
# Output

def terminal_table(criteria, colour):
    header = ("Criterion", "Target", "Measured", "Status", "Source")
    rows = [(c.id, c.target, c.measured, c.status, c.source) for c in criteria]
    widths = [max(len(row[i]) for row in rows + [header]) for i in range(5)]

    def line(row, status=None):
        cells = [cell.ljust(width) for cell, width in zip(row, widths)]
        if status is not None and colour:
            code = COLOURS.get(status, "31")
            cells[3] = f"\033[{code}m{cells[3]}\033[0m"
        return "  ".join(cells).rstrip()

    lines = [line(header), "  ".join("-" * width for width in widths)]
    lines += [line(row, row[3]) for row in rows]
    notes = [f"  {c.id}: {c.note}" for c in criteria if c.note]
    return "\n".join(lines + ([""] + notes if notes else []))


TITLES = {
    "1": "filterpy match",
    "2": "RMSE vs raw GNSS",
    "3": "outage recovery",
    "4": "optimizations",
    "5": "parallel scaling",
    "6": "NMEA parser",
    "7": "deliverables",
}


class PlainUI:
    """Plain text: progress lines on stderr, one table on stdout."""

    @contextlib.contextmanager
    def running(self, step):
        print(f"[report] {step.name}: {shlex.join(step.command)}",
              file=sys.stderr)
        yield

    def finished(self, step):
        if step.status == NOT_RUN:
            print(f"[report] {step.name}: not run ({step.reason})",
                  file=sys.stderr)
        elif not step.ok:
            print(f"[report] {step.name} failed with exit code "
                  f"{step.exit_code}", file=sys.stderr)

    def final(self, env, criteria, failed_steps, docs):
        print()
        print(f"commit {env['commit']}, {env['compiler']}, "
              f"{env['build_type']}, {env['cpu_cores']} cores")
        colour = sys.stdout.isatty() and "NO_COLOR" not in os.environ
        print(terminal_table(criteria, colour))
        if failed_steps:
            print("\nfailed steps: " + ", ".join(failed_steps))
        if docs:
            print(f"\nwrote {docs}")


class RichUI:
    """The same content through rich: spinners, a panel and a table."""

    BADGES = {
        MET: ("✔ MET", "bold white on green"),
        NOT_MET: ("✘ NOT MET", "bold white on red"),
        NOT_RUN: ("⊘ NOT RUN", "bold red"),
        NOT_MEASURED: ("○ NOT MEASURED", "red"),
        STALE: ("⟳ STALE", "bold magenta"),
        PARTIAL: ("◐ PARTIAL", "bold black on yellow"),
    }
    # One cell of the summary bar per criterion.
    BAR = {MET: ("█", "green"), PARTIAL: ("█", "yellow")}
    COUNT_STYLES = {PARTIAL: "yellow", NOT_MET: "red", STALE: "magenta",
                    NOT_RUN: "red", NOT_MEASURED: "red"}

    def __init__(self):
        self.out = rich.console.Console()
        # Wide terminals get a table that still reads as one block.
        self.out.width = min(self.out.width, 120)
        self.err = rich.console.Console(stderr=True)

    @contextlib.contextmanager
    def running(self, step):
        label = f"[bold]{step.name}[/]  [dim]{shlex.join(step.command)}[/]"
        with self.err.status(label, spinner="dots"):
            yield

    def finished(self, step):
        name = f"{step.name:<17}"
        if step.ok:
            self.err.print(f"  [green]✔[/] {name} [dim]{step.seconds:6.1f} s[/]")
        elif step.status == NOT_RUN:
            self.err.print(f"  [yellow]○[/] {name} [dim]skipped: "
                           f"{rich.markup.escape(step.reason)}[/]")
        else:
            self.err.print(f"  [red]✘[/] {name} [red]exit {step.exit_code}[/]"
                           f" [dim]{step.seconds:6.1f} s[/]")
            for line in step.reason.splitlines()[-5:]:
                self.err.print(f"      [dim]{rich.markup.escape(line)}[/]")

    def final(self, env, criteria, failed_steps, docs):
        from rich import box
        from rich.panel import Panel
        from rich.table import Table
        from rich.text import Text

        facts = Table.grid(padding=(0, 2))
        facts.add_column(style="dim", justify="right")
        facts.add_column()
        facts.add_column(style="dim", justify="right")
        facts.add_column()
        pairs = [("commit", env["commit"]), ("branch", env["branch"]),
                 ("compiler", env["compiler"]), ("build", env["build_type"]),
                 ("platform", env["platform"]), ("cpu", env["cpu"]),
                 ("cores", env["cpu_cores"]),
                 ("python", env["python"]), ("filterpy", env["filterpy"])]
        if len(pairs) % 2:
            pairs.append(("", ""))
        for left, right in zip(pairs[0::2], pairs[1::2]):
            facts.add_row(*left, *right)
        self.out.print()
        self.out.print(Panel(
            facts, box=box.ROUNDED, border_style="cyan", padding=(0, 1),
            title="[bold cyan]Sensor Fusion Core[/] · success criteria",
            subtitle=f"[dim]{env['date']}[/]"))

        table = Table(box=box.ROUNDED, header_style="bold cyan",
                      border_style="bright_black", show_lines=True,
                      expand=True)
        # The Source column only fits a wide terminal.
        with_source = self.out.width >= 100
        table.add_column("#", justify="right", style="bold")
        table.add_column("Criterion", ratio=2, min_width=16)
        table.add_column("Measured", ratio=3, min_width=20)
        table.add_column("Status", no_wrap=True)
        if with_source:
            table.add_column("Source", style="dim", no_wrap=True)
        for criterion in criteria:
            text, style = self.BADGES.get(criterion.status,
                                          (criterion.status, "red"))
            measured = Text(criterion.measured)
            if criterion.note:
                measured.append("\n" + criterion.note, style="dim italic")
            title = Text(TITLES.get(criterion.id, ""), style="bold")
            title.append("\n" + criterion.target, style="dim")
            cells = [criterion.id, title, measured,
                     Text(f" {text} ", style=style)]
            if with_source:
                cells.append(criterion.source)
            table.add_row(*cells)
        self.out.print(table)

        counts = {}
        for criterion in criteria:
            counts[criterion.status] = counts.get(criterion.status, 0) + 1
        bar = Text("  ")
        for criterion in criteria:
            glyph, style = self.BAR.get(criterion.status, ("█", "red"))
            bar.append(glyph * 3, style=style)
        bar.append(f"  {counts.get(MET, 0)}/{len(criteria)} met", style="bold")
        for status in (PARTIAL, NOT_MET, STALE, NOT_RUN, NOT_MEASURED):
            if counts.get(status):
                bar.append(f" · {counts[status]} {status}",
                           style=self.COUNT_STYLES[status])
        self.out.print(bar)
        if failed_steps:
            self.out.print(f"  [bold red]failed steps:[/] {', '.join(failed_steps)}")
        if docs:
            self.out.print(f"  [dim]wrote {docs}[/]")
        self.out.print()


UI = PlainUI()


def md_escape(text):
    return str(text).replace("|", "\\|").replace("\n", " ")


def md_table(header, rows):
    lines = ["| " + " | ".join(header) + " |",
             "| " + " | ".join("---" for _ in header) + " |"]
    lines += ["| " + " | ".join(md_escape(cell) for cell in row) + " |"
              for row in rows]
    return "\n".join(lines)


GENERATED = ("<!-- Generated by tools/report.py. Do not edit by hand; "
             "run the script again. -->")


def scaling_md(scaling):
    if not scaling_valid(scaling):
        return []
    ceiling = scaling["ceiling"]
    rows = []
    for run in scaling["runs"]:
        busy = run["busy_workers"]
        rows.append((run["workers"], f"{run['seconds']:.4f}",
                     times(run["speedup"]), percent(run["efficiency"]),
                     f"{busy:.2f}" if busy is not None else "n/a",
                     times(run["ceiling_speedup"]), percent(run["ceiling_efficiency"])))
    if ceiling["measured"]:
        ceiling_text = (f"Ceiling: each core class was measured alone on {ceiling['drives']} "
                        f"drives, {class_rates_text(ceiling).removeprefix('per core class alone: ')}. "
                        "The ceiling for N workers is the sum of the N fastest CPU rates, "
                        "relative to one unrestricted worker; see "
                        "[batch-scaling.md](../batch-scaling.md). ")
    else:
        limit = core_limit_text(scaling)
        ceiling_text = (f"No ceiling: {ceiling['reason']}. "
                        + (f"{sentence(limit)} " if limit else ""))
    return [
        "## Parallel scaling", "",
        f"Static EKF on {scaling['drives']} seeded demo drives with "
        f"{scaling['imu_steps_per_drive']} IMU steps each. "
        f"Times are medians of {scaling['repeats']} runs after warm-up. "
        "The timed section includes launching and joining workers and "
        "allocating and filling trajectories. Input generation is outside the timer.", "",
        md_table(("Workers", "Wall time, s", "Speedup", "Efficiency", "CPUs busy",
                  "Ceiling", "Of ceiling"), rows),
        "",
        f"Machine: {machine_text(scaling['machine'])}. "
        + ceiling_text
        + f"{load_text(scaling)} "
        "The scheduler chooses which CPUs execute the workers. "
        "CPUs busy is process CPU time divided by wall time for the median run. "
        "A value below the worker count indicates time spent waiting or off CPU. "
        "If workers stay busy as efficiency drops, each CPU-second produces less "
        "work than in the baseline. Core speeds and contention for shared resources "
        "can affect that throughput. These timings do not isolate those costs.", "",
    ]


def summary_md(env, criteria, tests, steps, scaling):
    status_mark = {MET: "met", PARTIAL: "**partial**"}
    parts = [GENERATED, "", "# Report summary", "",
             "Success criteria of [docs/project.md](../project.md), measured by "
             "`tools/report.py`. Only `met` is a pass; `not run`, `not measured`, "
             "`stale` and `partial` are not.", "", "## Environment", "",
             md_table(("Key", "Value"), list(env.items())), "",
             "## Criteria", "",
             md_table(("Criterion", "Target", "Measured", "Status", "Source", "Note"),
                      [(c.id, c.target, c.measured,
                        status_mark.get(c.status, f"**{c.status}**"),
                        c.source, c.note) for c in criteria]), "",
             "Details: [accuracy.md](accuracy.md) (synthetic drive, criteria 2 "
             "and 3), [kitti.md](kitti.md) (KITTI drive, criterion 1 and "
             "information metrics) and [benchmarks.md](benchmarks.md) (filter "
             "step and matrix operations, criterion 4; comparison with Eigen, "
             "criterion 5).", ""]
    parts += scaling_md(scaling) + ["## Tests", ""]
    if tests:
        parts.append(md_table(("Test", "Result"), sorted(tests.items())))
    else:
        parts.append("ctest did not run.")
    parts += ["", "## Steps", "",
              md_table(("Step", "Status", "Exit", "Seconds", "Command"),
                       [(s.name, s.status, "" if s.exit_code is None else s.exit_code,
                         f"{s.seconds:.1f}", f"`{shlex.join(s.command)}`"
                         if s.command else s.reason) for s in steps])]
    failed = [s for s in steps if s.status == "failed" and s.reason]
    for step in failed:
        parts += ["", f"### {step.name}: output tail", "", "```text",
                  step.reason, "```"]
    return "\n".join(parts) + "\n"


def accuracy_md(accuracy):
    parts = [GENERATED, "", "# Accuracy on the synthetic drive", ""]
    if accuracy is None:
        return "\n".join(parts + ["`accuracy` did not run.", ""])
    scenario = accuracy.get("scenario", {})
    parts += [f"Program `accuracy`, {accuracy.get('seeds')} seeds, drive "
              f"`{scenario.get('drive')}`, outage "
              f"{scenario.get('outage_start')} s + {scenario.get('outage_duration')} s, "
              f"GNSS every {scenario.get('gnss_period')} s with "
              f"{scenario.get('gnss_noise')} m noise. See "
              "[docs/accuracy.md](../accuracy.md).", "",
              "## Verdicts", "",
              md_table(("Criterion", "Target", "Median", "Min", "Max",
                        "Seeds met", "Verdict"),
                       [(identifier, entry.get("target"), entry.get("median"),
                         entry.get("min"), entry.get("max"),
                         entry.get("seeds_met"), entry.get("verdict"))
                        for identifier, entry in accuracy.get("criteria", {}).items()]),
              "", "## Filter parameters", "",
              md_table(("Parameter", "Value"),
                       list(accuracy.get("ekf", {}).items())),
              "", "## Per seed", ""]

    def fmt(value, digits=3):
        return "n/a" if value is None else f"{value:.{digits}f}"

    rows = []
    for run in accuracy.get("runs", []):
        c2 = run.get("criterion2") or {}
        c3 = run.get("criterion3") or {}
        rows.append((run.get("seed"), fmt(c2.get("raw_gnss_rmse")),
                     fmt(c2.get("filter_rmse")), percent(c2.get("reduction")),
                     fmt(c3.get("t"), 2), fmt(c3.get("filter_error")),
                     fmt(c3.get("imu_only_error")), times(c3.get("ratio"))))
    parts.append(md_table(("Seed", "Raw GNSS RMSE, m", "Filter RMSE, m",
                           "Reduction", "Reacq. t, s", "Filter error, m",
                           "IMU-only error, m", "Ratio"), rows))
    return "\n".join(parts) + "\n"


def kitti_md(metrics, compare, reason, has_figure=False):
    parts = [GENERATED, "", "# KITTI drive", "",
             "Information only: criteria 2 and 3 are judged on the synthetic "
             "drive (see [accuracy.md](accuracy.md)). Criterion 1 uses the "
             "filterpy agreement below. See "
             "[docs/kitti-scenario.md](../kitti-scenario.md).", ""]
    if metrics is None:
        return "\n".join(parts + [f"`kitti_run` did not run: {reason}", ""])
    dataset = metrics.get("dataset", {})
    gnss = metrics.get("gnss", {})
    m = metrics.get("metrics", {})
    reacquisition = m.get("reacquisition") or {}

    def fmt(value, digits=3):
        return "n/a" if value is None else f"{value:.{digits}f}"

    parts += [f"Drive `{dataset.get('oxts')}`, {dataset.get('steps')} steps over "
              f"{fmt(dataset.get('duration_s'), 1)} s; {gnss.get('full_fixes')} fixes, "
              f"{gnss.get('outage_fixes')} with the outage "
              f"[{gnss.get('outage_start_s')}, "
              f"{(gnss.get('outage_start_s') or 0) + (gnss.get('outage_length_s') or 0)}) s.",
              "", "## Metrics (from kitti_metrics.json)", "",
              md_table(("Metric", "Value"), [
                  ("raw GNSS RMSE, m", fmt(m.get("raw_gnss_rmse_m"))),
                  ("filter RMSE, m", fmt(m.get("filter_rmse_m"))),
                  ("filter RMSE reduction", percent(m.get("filter_rmse_reduction"))),
                  ("filter with outage, route RMSE, m", fmt(m.get("filter_outage_rmse_route_m"))),
                  ("filter with outage, window RMSE, m", fmt(m.get("filter_outage_rmse_window_m"))),
                  ("IMU only, window RMSE, m", fmt(m.get("imu_only_window_rmse_m"))),
                  ("reacquisition time, s", fmt(reacquisition.get("t_s"), 2)),
                  ("error at reacquisition, filter, m", fmt(reacquisition.get("filter_error_m"))),
                  ("error at reacquisition, IMU only, m", fmt(reacquisition.get("imu_only_error_m"))),
                  ("reacquisition ratio", times(reacquisition.get("ratio"))),
              ]), "", "## Agreement with filterpy (filterpy_compare.json)", ""]
    if compare is None:
        parts.append("The filterpy comparison did not run.")
    else:
        columns = ("east", "north", "yaw", "v", "std_east", "std_north")
        rows = []
        for name, run in compare.get("runs", {}).items():
            diff = run.get("max_abs_diff")
            rows.append((name, run.get("rows"),
                         *(f"{diff[c]:.2g}" if diff else run.get("error", "n/a")
                           for c in columns)))
        parts += [f"filterpy {compare.get('filterpy_version')}; "
                  "max |own - filterpy| per column.", "",
                  md_table(("Run", "Rows", *columns), rows)]
    if has_figure:
        parts += ["", "## Trajectories", "",
                  "![KITTI trajectories: reference, EKF (C++), and raw GNSS](trajectories.png)"]
    return "\n".join(parts) + "\n"


def benchmarks_md(benches, reason, eigen, eigen_reason):
    return ekf_bench_md(benches, reason).rstrip("\n") + "\n\n" + eigen_md(eigen, eigen_reason)


def eigen_md(eigen, reason):
    parts = ["## Comparison with Eigen", "",
             "Criterion 5. Program `eigen_bench`, built from "
             "`benchmarks/eigen_bench.cpp` in the same Release tree when CMake "
             "finds Eigen. The four filters are the same `PlanarEkfCore` code on "
             "different matrices: `static` and `dynamic` from `include/matrix`, "
             "`eigen_fixed` and `eigen_dynamic` from Eigen through "
             "`benchmarks/eigen_ekf.h`, so the times differ only by the matrix "
             "library. All four are measured in one run, with the plan of "
             "`ekf_bench`.", ""]
    if not eigen_valid(eigen):
        return "\n".join(parts + [f"The comparison did not run: {reason or 'invalid JSON'}.", ""])
    build = eigen["build"]
    conditions = [
        ("CPU", machine_text(eigen["machine"])),
        ("Eigen", f"{eigen['eigen']['version']}, SIMD: {eigen['eigen']['simd']}"),
        ("include/matrix SIMD", f"{eigen['simd']['backend']}, "
                                f"{eigen['simd']['doubles_per_register']} double(s) per register"),
        ("compiler", build["compiler"]),
        ("flags", f"`{build['flags']}`" if build["flags"] else "(none)"),
        ("build type", build["type"] or "(none)"),
        ("auto-vectorization", "on" if build.get("autovectorization", True) else "off"),
    ]
    differences = eigen["agreement"]["max_difference"]
    agreement = ", ".join(f"`{name}` {value:.1e}" if value is not None else f"`{name}` not finite"
                          for name, value in differences.items())
    kinds = ("static", "dynamic", "eigen_fixed", "eigen_dynamic")
    header = ("static, ns", "dynamic, ns", "Eigen fixed, ns", "Eigen dynamic, ns",
              "Eigen fixed / static", "Eigen dynamic / dynamic")

    def stats(row):
        return f"{row['ns']['mean']:.1f} ± {row['ns']['stddev']:.1f}"

    def table_row(rows):
        return [stats(rows[kind]) for kind in kinds] + [
            times(rows["eigen_fixed"]["ns"]["mean"] / rows["static"]["ns"]["mean"]),
            times(rows["eigen_dynamic"]["ns"]["mean"] / rows["dynamic"]["ns"]["mean"])]

    def grouped(key, group):
        result = {}
        for row in eigen[key]:
            result.setdefault(group(row), {})[row["matrices"]] = row
        return result

    step_rows = [[op] + table_row(rows)
                 for op, rows in grouped("steps", lambda row: row["op"]).items()]
    op_rows = [[f"{size}x{size}", op] + table_row(rows)
               for (size, op), rows in grouped(
                   "matrix_ops", lambda row: (row["size"], row["op"])).items()]
    parts += ["### Conditions", "", md_table(("Key", "Value"), conditions), "",
              f"Agreement with the static filter over {eigen['agreement']['seeds']} "
              f"synthetic drives, largest absolute difference of the state, the "
              f"position standard deviations and the biases: {agreement}.", "",
              f"### One filter step ({eigen['state_size']} states)", "",
              md_table(("Step",) + header, step_rows), "",
              "A ratio above 1x means that Eigen is slower.", "",
              "### Matrix operations", "",
              md_table(("Size", "Operation") + header, op_rows), ""]
    return "\n".join(parts)


def ekf_bench_md(benches, reason):
    parts = [GENERATED, "", "# Filter step and matrix benchmarks", "",
             "Criterion 4. Programs `ekf_bench` (SIMD path of `include/matrix`) and "
             "`ekf_bench_scalar` (`MATRIX_USE_SIMD=0`, compiler auto-vectorization "
             "off), the same source `benchmarks/ekf_bench.cpp` built twice in "
             "`<build>/bench`. Times are nanoseconds per call.", ""]
    valid = {name: bench for name, bench in benches.items() if bench_valid(bench)}
    if len(valid) != len(BENCH_BUILDS):
        return "\n".join(parts + [f"The benchmarks did not run: {reason or 'invalid JSON'}.", ""])
    simd, scalar = valid["simd"], valid["scalar"]

    def stats(row):
        ns = row["ns"]
        return f"{ns['mean']:.1f} ± {ns['stddev']:.1f}"

    def rows_by_key(bench, key):
        return {(row["matrices"], row.get("size"), row["op"]): row for row in bench[key]}

    conditions = [("CPU", machine_text(simd["machine"]))]
    for name, bench in (("SIMD build", simd), ("scalar build", scalar)):
        build = bench["build"]
        conditions += [
            (f"{name}: SIMD", f"{bench['simd']['backend']}, "
                              f"{bench['simd']['doubles_per_register']} double(s) per register"),
            (f"{name}: compiler", build["compiler"]),
            (f"{name}: flags", f"`{build['flags']}`" if build["flags"] else "(none)"),
            (f"{name}: build type", build["type"] or "(none)"),
            (f"{name}: auto-vectorization", "on" if build["autovectorization"] else "off"),
        ]
    parts += ["## Conditions", "", md_table(("Key", "Value"), conditions), "",
              f"Each row is {simd['repeats']} timed repeats after {simd['warmup']} "
              "warm-up repeats and a 0.5 s spin-up; mean ± sample standard "
              "deviation of the per-call time of the repeats.", ""]

    steps_simd, steps_scalar = rows_by_key(simd, "steps"), rows_by_key(scalar, "steps")
    step_rows = []
    for op in ("predict", "update"):
        for matrices in ("static", "dynamic"):
            key = (matrices, None, op)
            step_rows.append((op, matrices, stats(steps_simd[key]),
                              stats(steps_scalar[key]),
                              times(steps_scalar[key]["ns"]["mean"] / steps_simd[key]["ns"]["mean"])))
    parts += [f"## One filter step ({simd['state_size']} states)", "",
              "A step starts from a filter primed on 1000 IMU steps of the demo "
              "drive; every repeat starts from a copy of it, made outside the timer.", "",
              md_table(("Step", "Matrices", "SIMD, ns", "Scalar, ns", "Scalar / SIMD"),
                       step_rows), "",
              md_table(("Static speedup (dynamic / static)", "SIMD build", "Scalar build"),
                       [(op, times(simd["static_speedup"][op]),
                         times(scalar["static_speedup"][op]))
                        for op in ("predict", "update")]), ""]

    ops_simd, ops_scalar = rows_by_key(simd, "matrix_ops"), rows_by_key(scalar, "matrix_ops")
    op_rows = []
    for key, row in ops_simd.items():
        other = ops_scalar.get(key)
        if other is None:
            continue
        matrices, size, op = key
        op_rows.append((f"{size}x{size}", op, matrices, stats(row), stats(other),
                        times(other["ns"]["mean"] / row["ns"]["mean"])))
    parts += ["## Matrix operations", "",
              md_table(("Size", "Operation", "Matrices", "SIMD, ns", "Scalar, ns",
                        "Scalar / SIMD"), op_rows), "",
              "The SIMD path covers `add`, `sub`, `scale`, the product (through "
              "`axpy`), the determinant and the inverse. A filter step also runs "
              "Givens rotations (`givens_reduce_row`), `hconcat`/`vconcat` and "
              "scalar code, which have no SIMD path, so the SIMD effect on a whole "
              "step can be smaller than on the matrix operations.", "",
              "## Profiling (Predict and Update)", "",
              "Instruction-level profiling (`valgrind --tool=callgrind` on the "
              "`g++ -O3 -DNDEBUG` build; `perf` was disabled by "
              "`kernel.perf_event_paranoid = 4`) shows where each step spends its "
              "time; see [ekf-profiling.md](../ekf-profiling.md):", "",
              "- **Static `Predict` (7,397 `Ir`/call):** `givens_reduce_row` "
              "takes 63.8% (mostly `std::hypot` in `libm`), `CheckNumerics` / "
              "`RowNorm` 18.4% (30 `std::hypot` calls), and `operator*` 7.1%.",
              "- **Static `Update` (3,702 `Ir`/call):** `RowNorm` + `std::hypot` "
              "(`StateStd` and `CheckNumerics`, 40 `std::hypot` calls) take 51.6%, "
              "and `CorrectPosition` takes 47.9%.",
              "- **Dynamic `Predict` (12,606 `Ir`/call, 1.70x `Ir`):** "
              "`givens_reduce_row` (45.0%), recursive `RowNorm` (24.4%), "
              "non-unrolled `operator*` (15.2%), and 4 heap allocations per step.",
              "- **Dynamic `Update` (9,620 `Ir`/call, 2.60x `Ir`):** "
              "`CorrectPosition` rises to 70.5% due to 12 heap allocations "
              "(`malloc`/`free` + `memset`, ~21% of `Update`) and dynamic "
              "`hconcat`/`vconcat` (17.0%).", "",
              "**Conclusion:** `std::hypot` is the main bottleneck in the static "
              "filter (~40% of `Predict` and ~48% of `Update` instructions), while "
              "the dynamic filter's 1.70x (`Predict`) and 2.60x (`Update`) "
              "instruction overhead comes from heap allocations (12 per `Update` "
              "vs 4 per `Predict`) and lost compile-time unrolling.", ""]
    return "\n".join(parts)


# --------------------------------------------------------------------------

def parse_arguments():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip(),
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build-dir", default="build",
                        help="CMake build directory (default build)")
    parser.add_argument("--oxts", default=DEFAULT_OXTS,
                        help=f"KITTI oxts directory (default {DEFAULT_OXTS})")
    parser.add_argument("--seeds", type=int, default=None,
                        help="seeds for accuracy (default: its own default)")
    parser.add_argument("--python", default=sys.executable,
                        help="Python with numpy, matplotlib and filterpy, "
                             "for ref_ekf.py (default: this one)")
    parser.add_argument("--skip-build", action="store_true",
                        help="do not configure, build, run ctest or measure coverage")
    parser.add_argument("--strict", action="store_true",
                        help="exit 1 when any criterion is not met")
    parser.add_argument("--no-docs", action="store_true",
                        help="print the table only; do not write docs/report")
    parser.add_argument("--plain", action="store_true",
                        help="plain text output even when rich is installed")
    return parser.parse_args()


def main():
    global UI
    args = parse_arguments()
    if rich is not None and not args.plain:
        UI = RichUI()
    build_dir = (ROOT / args.build_dir).resolve()
    out = build_dir / "report"
    out.mkdir(parents=True, exist_ok=True)
    steps = []

    # 1. Build and tests.
    tests = {}
    built = True
    if args.skip_build:
        skip_step(steps, "build", "--skip-build")
        skip_step(steps, "ctest", "--skip-build")
    else:
        configure = run_step(steps, "configure", ["cmake", "-S", ROOT, "-B", build_dir])
        build = run_step(steps, "build", ["cmake", "--build", build_dir, "--parallel"]) \
            if configure.ok else skip_step(steps, "build", "configure failed")
        built = build.ok
        junit = out / "ctest.xml"
        remove(junit)
        if built:
            run_step(steps, "ctest", ["ctest", "--test-dir", build_dir,
                                      "--output-on-failure", "--output-junit",
                                      # ctest resolves it against --test-dir.
                                      os.path.relpath(junit, build_dir)])
            tests = read_junit(junit)
        else:
            skip_step(steps, "ctest", "build failed")

    # 1b. Coverage of the NMEA parser: criterion 6.
    coverage = None
    if args.skip_build:
        coverage_reason = "--skip-build"
        skip_step(steps, "coverage", coverage_reason)
    elif tests.get("nmea_tests") != "passed":
        coverage_reason = "nmea_tests did not pass"
        skip_step(steps, "coverage", coverage_reason)
    else:
        coverage, coverage_reason = measure_coverage(steps, build_dir)

    # 2. Synthetic drive: criteria 2 and 3.
    accuracy = None
    accuracy_program = build_dir / "accuracy"
    if accuracy_program.is_file():
        command = [accuracy_program, "--out", out / "accuracy"]
        if args.seeds is not None:
            command += ["--seeds", args.seeds]
        if run_step(steps, "accuracy", command).ok:
            accuracy = read_json(out / "accuracy" / "accuracy.json")
    else:
        skip_step(steps, "accuracy", f"{accuracy_program} is not built")

    # 3. KITTI drive: criterion 1 and the information metrics.
    kitti = out / "kitti"
    oxts = (ROOT / args.oxts).resolve()
    kitti_program = build_dir / "kitti_run"
    compare_path = kitti / "filterpy_compare.json"
    remove(compare_path)
    metrics = compare = None
    kitti_reason = ""
    figure = None
    if not (oxts / "timestamps.txt").is_file():
        kitti_reason = f"no KITTI oxts data at {oxts} (see data/README.md)"
        for name in ("ref_ekf", "kitti_run", "filterpy compare", "trajectories"):
            skip_step(steps, name, kitti_reason)
    elif python_module_version(args.python, "filterpy") is None:
        kitti_reason = (f"{args.python} cannot import filterpy; install "
                        "tools/requirements.txt or pass --python")
        for name in ("ref_ekf", "kitti_run", "filterpy compare", "trajectories"):
            skip_step(steps, name, kitti_reason)
    elif not kitti_program.is_file():
        kitti_reason = f"{kitti_program} is not built"
        for name in ("ref_ekf", "kitti_run", "filterpy compare", "trajectories"):
            skip_step(steps, name, kitti_reason)
    else:
        ref = [args.python, ROOT / "foreign_impl/ref_ekf.py", oxts, "--out", kitti]
        reference = run_step(steps, "ref_ekf", ref)
        if reference.ok:
            own = run_step(steps, "kitti_run", [
                kitti_program, "--oxts", oxts,
                "--gnss", kitti / "gnss_full.csv",
                "--gnss-outage", kitti / "gnss_outage.csv", "--out", kitti])
            if own.ok:
                metrics = read_json(kitti / "kitti_metrics.json")
                if run_step(steps, "filterpy compare", ref + [
                        "--own", kitti / "kitti_estimates.csv",
                        "--own-outage", kitti / "kitti_estimates_outage.csv",
                        "--json", compare_path]).ok:
                    compare = read_json(compare_path)
                figure_path = (kitti if args.no_docs else DOCS_REPORT) / "trajectories.png"
                if run_step(steps, "trajectories", [
                        args.python, ROOT / "tools/plot_trajectories.py",
                        "--estimates", kitti / "kitti_estimates.csv",
                        "--gnss", kitti / "gnss_full.csv",
                        "--oxts", oxts,
                        "--out", figure_path]).ok:
                    figure = figure_path
            else:
                kitti_reason = "kitti_run failed"
                skip_step(steps, "filterpy compare", kitti_reason)
                skip_step(steps, "trajectories", kitti_reason)
        else:
            kitti_reason = "ref_ekf.py failed"
            skip_step(steps, "kitti_run", kitti_reason)
            skip_step(steps, "filterpy compare", kitti_reason)
            skip_step(steps, "trajectories", kitti_reason)

    # 4. Parallel scaling on the synthetic drive: criterion 5.
    scaling = None
    scaling_program = build_dir / "batch_scaling"
    scaling_out = out / "batch_scaling"
    if not built:
        skip_step(steps, "batch_scaling", "build failed")
    elif scaling_program.is_file():
        if run_step(steps, "batch_scaling",
                    [scaling_program, "--out", scaling_out]).ok:
            scaling = read_json(scaling_out / "batch_scaling.json")
            if scaling_valid(scaling) and (scaling.get("load") or {}).get("warning"):
                print(f"[report] warning: {load_text(scaling)}", file=sys.stderr)
    else:
        skip_step(steps, "batch_scaling", f"{scaling_program} is not built")

    # 5. Filter step and matrix benchmarks: criterion 4. They need an
    # optimized build, so they get their own Release tree with the compiler
    # of the main build.
    benches = {name: None for name in BENCH_BUILDS}
    bench_dir = build_dir / "bench"
    bench_programs = {"simd": bench_dir / "ekf_bench",
                      "scalar": bench_dir / "ekf_bench_scalar"}
    bench_out = out / "ekf_bench"
    bench_reason = ""
    bench_configured = False
    bench_built = not args.skip_build
    if args.skip_build:
        bench_built = all(program.is_file() for program in bench_programs.values())
        if not bench_built:
            bench_reason = "--skip-build and no Release benchmark build"
            skip_step(steps, "bench build", bench_reason)
    else:
        configure_bench = ["cmake", "-S", ROOT, "-B", bench_dir,
                           "-DCMAKE_BUILD_TYPE=Release"]
        compiler = cmake_cache(build_dir).get("CMAKE_CXX_COMPILER")
        if compiler:
            configure_bench.append(f"-DCMAKE_CXX_COMPILER={compiler}")
        bench_configured = run_step(steps, "bench configure", configure_bench).ok
        if bench_configured:
            bench_built = run_step(steps, "bench build", [
                "cmake", "--build", bench_dir, "--parallel",
                "--target", "ekf_bench", "ekf_bench_scalar"]).ok
            if not bench_built:
                bench_reason = "the Release benchmark build failed"
        else:
            bench_built = False
            bench_reason = "the Release benchmark configure failed"
            skip_step(steps, "bench build", bench_reason)
    for name, program in bench_programs.items():
        step_name = f"ekf_bench ({name})"
        if not bench_built:
            skip_step(steps, step_name, bench_reason)
            continue
        json_path = bench_out / f"ekf_bench_{name}.json"
        remove(json_path)
        if run_step(steps, step_name, [program, "--out", bench_out]).ok:
            benches[name] = read_json(json_path)
        elif not bench_reason:
            bench_reason = f"{program.name} failed"

    # 6. Comparison with Eigen: criterion 5. eigen_bench is in the same
    # Release tree, and CMake defines it only when it finds Eigen.
    eigen = None
    eigen_program = bench_dir / "eigen_bench"
    eigen_reason = ""
    if args.skip_build:
        if not eigen_program.is_file():
            eigen_reason = "--skip-build and no eigen_bench in the Release benchmark build"
    elif not bench_configured:
        eigen_reason = "the Release benchmark configure failed"
    elif cmake_cache(bench_dir).get("Eigen3_DIR", "NOTFOUND").endswith("NOTFOUND"):
        eigen_reason = "CMake did not find Eigen3"
    elif not run_step(steps, "eigen build", [
            "cmake", "--build", bench_dir, "--parallel", "--target", "eigen_bench"]).ok:
        eigen_reason = "the eigen_bench build failed"
    if eigen_reason:
        skip_step(steps, "eigen_bench", eigen_reason)
    else:
        eigen_json = bench_out / "eigen_bench.json"
        remove(eigen_json)
        if run_step(steps, "eigen_bench", [eigen_program, "--out", bench_out]).ok:
            eigen = read_json(eigen_json)
        else:
            eigen_reason = "eigen_bench failed"

    # 7. Verdicts and output.
    targets = read_targets()
    criteria = evaluate(targets, accuracy, compare, tests, coverage,
                        coverage_reason, figure, scaling, benches, eigen, eigen_reason)
    env = environment(build_dir, args.python, scaling)
    failed_steps = [s.name for s in steps if s.status == "failed"]

    docs = None
    if not args.no_docs:
        DOCS_REPORT.mkdir(parents=True, exist_ok=True)
        (DOCS_REPORT / "summary.md").write_text(
            summary_md(env, criteria, tests, steps, scaling))
        (DOCS_REPORT / "accuracy.md").write_text(accuracy_md(accuracy))
        (DOCS_REPORT / "kitti.md").write_text(
            kitti_md(metrics, compare, kitti_reason,
                     has_figure=figure is not None and figure.is_file()))
        (DOCS_REPORT / "benchmarks.md").write_text(benchmarks_md(benches, bench_reason, eigen, eigen_reason))
        docs = (f"{DOCS_REPORT.relative_to(ROOT)}/summary.md, accuracy.md, kitti.md, "
                "benchmarks.md")
    UI.final(env, criteria, failed_steps, docs)

    if not built:
        return 1
    if args.strict and any(c.status != MET for c in criteria):
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
