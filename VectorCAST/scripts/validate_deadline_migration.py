"""Execute the migrated deadline tests and original fault mutations in VectorCAST."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
from datetime import datetime, timezone


def run_vectorcast(arguments: list[str], cwd: Path, log: Path, expected_code: int) -> str:
    command = ["C:/VCAST/clicast.exe", "-lc", *arguments]
    with log.open("w", encoding="utf-8") as stream:
        stream.write(subprocess.list2cmdline(command) + "\n")
        stream.write("WORKING_DIRECTORY=" + str(cwd) + "\n")
        stream.flush()
        result = subprocess.run(command, cwd=cwd, stdout=stream,
                                stderr=subprocess.STDOUT, timeout=600)
        stream.write("\nEXIT_CODE=" + str(result.returncode) + "\n")
    output = log.read_text(encoding="utf-8", errors="replace")
    if result.returncode != expected_code:
        raise RuntimeError(f"{log.name} returned {result.returncode}, expected {expected_code}")
    return output


def verify_execution(output: str, names: set[str], expected_failures: set[str]) -> None:
    results = re.findall(r"\[\s*(PASS|FAIL)\s*\]\s+safety_deadline\.\w+ - (\S+)", output)
    if len(results) != len(names) or {name for _, name in results} != names:
        raise RuntimeError("VectorCAST did not execute the complete named test set")
    failures = {name for status, name in results if status == "FAIL"}
    if failures != expected_failures:
        raise RuntimeError("Unexpected failing test set: " + str(sorted(failures)))
    for name in failures:
        block = re.search(r"\[\s*FAIL\s*\][^\n]+ - " + re.escape(name)
                          + r"\r?\n(.*?)(?=\[\s*(?:PASS|FAIL)\s*\]|\[========\])",
                          output, flags=re.S)
        if block is None or "Expected:" not in block[1] or "Actual:" not in block[1]:
            raise RuntimeError("Missing actual assertion mismatch for " + name)


def verify_baseline_report(path: Path) -> None:
    report = path.read_text(encoding="utf-8")
    expected = {"testcases": "34 / 34 PASS", "expecteds": "48 / 48 PASS",
                "statements": "10 / 10 (100%)", "branches": "10 / 10 (100%)"}
    for metric, value in expected.items():
        cell = re.search(r'id="overall-results-' + metric + r'">([^<]+)</td>', report)
        if cell is None or cell[1].strip() != value:
            raise RuntimeError("Baseline full report metric differs: " + metric)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline-dir", required=True)
    parser.add_argument("--work-dir", required=True)
    parser.add_argument("--report-dir", required=True)
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    baseline = Path(args.baseline_dir).resolve()
    work = Path(args.work_dir).resolve()
    reports = Path(args.report_dir).resolve()
    baseline.relative_to(repo / "VectorCAST/CUBE_UnitTests/build")
    work.relative_to(repo / "VectorCAST/CUBE_UnitTests/build")
    reports.relative_to(repo / "VectorCAST/reports")
    work.mkdir(parents=True, exist_ok=False)
    reports.mkdir(parents=True, exist_ok=False)
    os.environ["VECTORCAST_DIR"] = "C:/VCAST"
    os.environ["PATH"] = "C:/VCAST;C:/VCAST/MinGW/bin;" + os.environ["PATH"]
    source = repo / "LTD_MAIN_CPU2/Services/Safety/Core/safety_deadline.c"
    header = repo / "LTD_MAIN_CPU2/Services/Safety/Internal/Core/safety_deadline_internal.h"
    script = repo / "VectorCAST/CUBE_UnitTests/environment/CPU2_DEADLINE/CPU2_DEADLINE.tst"
    environment = script.with_suffix(".env")
    configuration = baseline / "CCAST_.CFG"
    legacy = repo / "LTD_MAIN_CPU2/tests/safety/test_safety_deadline.c"
    mapping = repo / "VectorCAST/inventory/deadline-legacy-equivalence.json"
    legacy_evidence = repo / "VectorCAST/inventory/deadline-legacy-source.txt"
    inputs = {str(path.relative_to(repo)): hashlib.sha256(path.read_bytes()).hexdigest()
              for path in (source, header, script, environment, configuration, legacy_evidence, mapping,
                           Path(__file__).resolve())}
    if legacy.exists():
        inputs[str(legacy.relative_to(repo))] = hashlib.sha256(legacy.read_bytes()).hexdigest()
    names = set(re.findall(r"^TEST.NAME:(.+)$", script.read_text(), flags=re.M))
    if len(names) != 34:
        raise RuntimeError("Review migration mapping before changing the 34-case validation set")
    equivalence = json.loads(mapping.read_text(encoding="utf-8"))
    migration_names = {"MIG_DEADLINE_" + str(index).zfill(2) for index in range(1, 18)}
    if (equivalence["legacySha256"] != hashlib.sha256(legacy_evidence.read_bytes()).hexdigest()
            or (legacy.exists() and legacy.read_bytes() != legacy_evidence.read_bytes())
            or equivalence["originalInvocationVectors"] != 17
            or len(equivalence["mappedVectors"]) != 17
            or {item["test"] for item in equivalence["mappedVectors"]} != migration_names
            or not migration_names.issubset(names)):
        raise RuntimeError("Legacy test mapping is incomplete or its input changed")
    for index, item in enumerate(equivalence["mappedVectors"], 1):
        expected_function = ("SafetyDeadline_Calculate" if index <= 7
                             else "SafetyDeadline_BothTimesAreBefore")
        if item["function"] != expected_function or item["test"] != "MIG_DEADLINE_" + str(index).zfill(2):
            raise RuntimeError("Legacy mapping function or ordering differs")
    text = source.read_text(encoding="utf-8")
    mutations = [
        ("ZERO_DURATION", "    if (duration_ms == UINT64_C(0)) {\n"
         "        return SAFETY_DEADLINE_RESULT_INVALID_ARGUMENT;\n    }\n", "", "MIG_DEADLINE_02"),
        ("RESERVED_END", "    if (start_time_ms >= (UINT64_MAX - duration_ms)) {",
         "    if (start_time_ms > (UINT64_MAX - duration_ms)) {", "MIG_DEADLINE_05"),
        ("RESERVED_WINDOW", "    return ((deadline_ms != UINT64_MAX) &&\n"
         "            (event_capture_time_ms < deadline_ms) &&",
         "    return ((event_capture_time_ms < deadline_ms) &&", "MIG_DEADLINE_15"),
    ]
    tool_paths = [Path("C:/VCAST/clicast.exe"), Path("C:/VCAST/MinGW/bin/gcc.exe")]
    record = {"inputs": inputs, "tool": "VectorCAST 26.sp3 / BUILTIN_MINGW_C",
              "tools": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in tool_paths},
              "compilerVersion": subprocess.check_output([str(tool_paths[1]), "--version"], text=True),
              "environment": {key: os.environ[key] for key in ("VECTORCAST_DIR", "PATH")},
              "startedAt": datetime.now(timezone.utc).isoformat(),
              "baselinePolicy": "fresh environment build, import all 34 cases, execute, export full report",
              "baseline": "pending", "mutations": [], "state": "running"}
    expected_failures = {
        "BASELINE": set(),
        "ZERO_DURATION": {"DEADLINE_ZERO_DURATION", "MIG_DEADLINE_02"},
        "RESERVED_END": {"DEADLINE_RESERVED_END", "DEADLINE_MAX_DURATION", "MIG_DEADLINE_05"},
        "RESERVED_WINDOW": {"WINDOW_RESERVED", "MIG_DEADLINE_15"},
    }
    original_mutations = {
        "ZERO_DURATION": "deadline_zero_duration_accept_must_fail",
        "RESERVED_END": "deadline_reserved_endpoint_accept_must_fail",
        "RESERVED_WINDOW": "deadline_reserved_boundary_compare_accept_must_fail",
    }
    record["expectedFailureSets"] = {key: sorted(value) for key, value in expected_failures.items()}
    try:
        cases = [("BASELINE", None, None, None), *mutations]
        for index, (label, old, new, failure) in enumerate(cases):
            if old is not None and text.count(old) != 1:
                raise RuntimeError("Mutation source fragment changed: " + label)
            directory = work / label
            (directory / "Core").mkdir(parents=True)
            (directory / "Internal/Core").mkdir(parents=True)
            mutated = directory / "Core/safety_deadline.c"
            if old is None:
                shutil.copy2(source, mutated)
            else:
                mutated.write_text(text.replace(old, new, 1), encoding="utf-8")
            shutil.copy2(header, directory / "Internal/Core/safety_deadline_internal.h")
            shutil.copy2(configuration, directory / "CCAST_.CFG")
            env = "DEADLINE_BASELINE" if old is None else "DEADLINE_MUTATION_" + str(index)
            env_script = directory / (env + ".env")
            env_script.write_text("ENVIRO.NEW\nENVIRO.NAME:" + env + "\n"
                                  "ENVIRO.STUB_BY_FUNCTION:safety_deadline\n"
                                  "ENVIRO.WHITE_BOX: YES\nENVIRO.COVERAGE_TYPE: STATEMENT+BRANCH\n"
                                  "ENVIRO.STUB: ALL_BY_PROTOTYPE\n"
                                  "ENVIRO.LIBRARY_STUBS:\nENVIRO.SEARCH_LIST: "
                                  + str(directory / "Core") + "\nENVIRO.END\n", encoding="ascii")
            run_vectorcast(["ENvironment", "Build", str(env_script)], directory,
                           reports / (label + "-build.log"), 0)
            run_vectorcast(["-e", env, "TESt", "Script", "Run", str(script)], directory,
                           reports / (label + "-import.log"), 0)
            output = run_vectorcast(["-e", env, "EXecute", "All", str(reports / (label + ".html"))],
                                    directory, reports / (label + "-execution.log"), 0 if old is None else 28)
            verify_execution(output, names, expected_failures[label])
            run_vectorcast(["-e", env, "Reports", "Custom", "Full",
                            str(reports / (label + "-full.html"))], directory,
                           reports / (label + "-report.log"), 0)
            if old is None:
                verify_baseline_report(reports / (label + "-full.html"))
                record["baseline"] = "34/34 PASS"
                print("VectorCAST fresh baseline 34/34 PASS", flush=True)
                continue
            record["mutations"].append({"name": label, "originalMutationId": original_mutations[label],
                                        "state": "detected", "failingTests": sorted(expected_failures[label]),
                                        "requiredFailure": failure,
                                        "mutatedSourceSha256": hashlib.sha256(mutated.read_bytes()).hexdigest()})
            print("VectorCAST detected mutation " + label, flush=True)
        for name, digest in inputs.items():
            if hashlib.sha256((repo / name).read_bytes()).hexdigest() != digest:
                raise RuntimeError("Input changed during validation: " + name)
        record["state"] = "baseline_and_three_mutations_verified"
    except Exception as error:
        record["state"] = "incomplete"
        record["error"] = str(error)
        raise
    finally:
        record["finishedAt"] = datetime.now(timezone.utc).isoformat()
        record["artifacts"] = {str(path.relative_to(repo)): hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in reports.iterdir() if path.is_file()}
        record["workspaceInputs"] = {str(path.relative_to(repo)): hashlib.sha256(path.read_bytes()).hexdigest()
                                     for path in work.rglob("*")
                                     if path.is_file() and (path.suffix in (".env", ".c", ".h")
                                                            or path.name == "CCAST_.CFG")
                                     and path.parent.name in ("BASELINE", "ZERO_DURATION", "RESERVED_END",
                                                              "RESERVED_WINDOW", "Core")}
        (reports / "migration-validation.json").write_text(json.dumps(record, indent=2), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
