"""Import, execute and verify a complete named VectorCAST test specification."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys

import validate_deadline_migration
from validate_deadline_migration import run_vectorcast


from vectorcast_script import NativeScriptTypes, canonical_script, verify_loaded_script
from vectorcast_case_profiles import (
    ENUM_PROOF_PATH, ENUM_PROOF_SHA256, PROFILE_FILE, PROFILE_SHA256,
    FrozenInputs, SnapshotBoundaryProfile, reviewed_dependency_digests,
)


def case_names(script: str) -> set[str]:
    names = []
    for block in re.findall(r"^TEST.NEW\s*$([\s\S]*?)^TEST.END\s*$", script, re.M):
        if "TEST.COMPOUND_ONLY" in block:
            continue
        match = re.search(r"^TEST.NAME:(.+)$", block, re.M)
        if match is None:
            raise ValueError("Test definition has no name")
        names.append(match[1].strip())
    if not names or any(not name for name in names) or len(names) != len(set(names)):
        raise ValueError("Executable case names must be nonempty and unique")
    return set(names)


def verify_execution(output: str, names: set[str]) -> None:
    results = re.findall(r"^\s*\[\s*(PASS|FAIL)\s*\].* - (\S+)\s*$", output, re.M)
    scenarios = [(status, name) for status, name in results if name in names]
    if len(scenarios) != len(names) or {name for _, name in scenarios} != names:
        raise ValueError("Executed names differ from the complete test specification")
    if any(status != "PASS" for status, _ in results):
        raise ValueError("One or more VectorCAST scenarios failed")


def import_script_text(script: str, existing: set[str]) -> str:
    def replace_definition(match: re.Match[str]) -> str:
        block = match[0]
        name = re.search(r"^TEST.NAME:(.+)$", block, re.M)
        if name is not None and name[1].strip() in existing:
            return block.replace("TEST.NEW", "TEST.REPLACE", 1)
        return block

    return re.sub(r"^TEST.NEW\s*$[\s\S]*?^TEST.END\s*$", replace_definition, script, flags=re.M)


def report_metrics(path: Path, cases: int, comparisons: int) -> dict[str, str]:
    text = path.read_text(encoding="utf-8")
    metrics = {}
    for name in ("testcases", "expecteds", "statements", "branches"):
        cell = re.search(r'id="overall-results-' + name + r'">([^<]+)</td>', text)
        if cell is None:
            raise ValueError("Native full report is missing metric " + name)
        metrics[name] = cell[1].strip()
    if metrics["testcases"] != f"{cases} / {cases} PASS":
        raise ValueError("Native report scenario count or result differs")
    if metrics["expecteds"] != f"{comparisons} / {comparisons} PASS":
        raise ValueError("Native report comparison count or result differs")
    return metrics


def prepare_validation(args, repo, record):
    """Freeze and validate all requested inputs before any external process call."""
    work = args.build_directory.resolve()
    script = args.test_script.resolve()
    work.relative_to(repo / "VectorCAST/CUBE_UnitTests/build")
    script.relative_to(repo / "VectorCAST")
    if args.expected_cases <= 0 or args.expected_comparisons <= 0:
        raise ValueError("Acceptance counts must be positive")
    frozen = FrozenInputs(repo, record["inputs"])
    requested_raw = frozen.read(script)
    requested_text = requested_raw.decode("utf-8").replace("\r\n", "\n").replace("\r", "\n")
    names = case_names(requested_text)
    if len(names) != args.expected_cases:
        raise ValueError("Predeclared scenario count differs from the test specification")
    parameter_file = (work / args.environment / "param.xml").resolve()
    type_file = (work / args.environment / "types.xml").resolve()
    parameter_file.relative_to(work)
    type_file.relative_to(work)
    configuration = work / "CCAST_.CFG"
    for path in (configuration, parameter_file, type_file, Path(__file__).resolve(),
                 Path(validate_deadline_migration.__file__).resolve(),
                 Path(__file__).with_name("vectorcast_script.py"),
                 Path(__file__).with_name("vectorcast_case_profiles.py"),
                 Path(__file__).with_name("vectorcast_global_guard.py")):
        frozen.read(path)
    for path in args.input:
        path.resolve().relative_to(repo)
        frozen.read(path)
    profile = None
    if args.case_profile:
        frozen.read(PROFILE_FILE, PROFILE_SHA256)
        frozen.read(ENUM_PROOF_PATH, ENUM_PROOF_SHA256)
        for path, digest in reviewed_dependency_digests().items():
            frozen.read(path, digest)
        profile = SnapshotBoundaryProfile(parameter_file, type_file)
        record["preflight"] = profile.preflight(
            requested_text, configuration, args.environment,
            args.expected_cases, args.expected_comparisons)
        frozen.read(configuration, profile.configuration_sha256)
        record["caseProfile"] = profile.record()
        record["simpleCaseIsolation"] = {"state": "PENDING_NATIVE_PROCESS_EVIDENCE",
                                         "requiredConfig": "VCAST_USE_COMPOUND_FOR_BATCH: FALSE"}
    else:
        canonical_script(requested_text, NativeScriptTypes(parameter_file, type_file))
    frozen.verify()
    record["expectedNames"] = sorted(names)
    record["requestedTextSha256"] = hashlib.sha256(requested_text.encode("utf-8")).hexdigest()
    return work, requested_text, names, parameter_file, type_file, profile, frozen


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment", required=True)
    parser.add_argument("--build-directory", required=True, type=Path)
    parser.add_argument("--test-script", required=True, type=Path)
    parser.add_argument("--expected-cases", required=True, type=int)
    parser.add_argument("--expected-comparisons", required=True, type=int)
    parser.add_argument("--report-directory", required=True, type=Path)
    parser.add_argument("--input", action="append", default=[], type=Path)
    parser.add_argument("--case-profile", choices=("snapshot-global-boundaries",))
    args = parser.parse_args(argv)
    repo = Path(__file__).resolve().parents[2]
    reports = args.report_directory.resolve()
    reports.relative_to(repo / "VectorCAST/reports")
    reports.mkdir(parents=True, exist_ok=False)
    record = {"environment": args.environment, "state": "running", "inputs": {},
              "expectedCases": args.expected_cases, "expectedComparisons": args.expected_comparisons,
              "startedAt": datetime.now(timezone.utc).isoformat(), "nativeCallCount": 0,
              "python": {"path": sys.executable, "version": sys.version}}

    def native(arguments, log):
        record["nativeCallCount"] += 1
        return run_vectorcast(arguments, work, reports / log, 0)

    try:
        work, requested_text, names, parameter_file, type_file, profile, frozen = prepare_validation(args, repo, record)
        os.environ["VECTORCAST_DIR"] = "C:/VCAST"
        os.environ["PATH"] = "C:/VCAST;C:/VCAST/MinGW/bin;" + os.environ["PATH"]
        record["tools"] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                           for path in (Path("C:/VCAST/clicast.exe"), Path("C:/VCAST/MinGW/bin/gcc.exe"))}
        record["compilerVersion"] = subprocess.check_output(["C:/VCAST/MinGW/bin/gcc.exe", "--version"], encoding="utf-8")
        record["environmentVariables"] = {key: os.environ[key] for key in ("VECTORCAST_DIR", "PATH")}
        frozen.verify()
        native(["-e", args.environment, "TESt", "Script", "Create",
                str(reports / "before-import.tst")], "before-import.log")
        before_text = (reports / "before-import.tst").read_text(encoding="utf-8")
        if profile is not None:
            record["identityBeforeImport"] = profile.verify_before(before_text)
        existing = set(re.findall(r"^TEST.NAME:(.+)$", before_text, re.M))
        import_script = reports / "import-script.tst"
        import_script.write_text(import_script_text(requested_text, existing), encoding="utf-8")
        output = native(["-e", args.environment, "TESt", "Script", "Run", str(import_script)], "import.log")
        if re.search(r"^\(E\)", output, re.M) or "value ignored" in output.lower():
            raise ValueError("VectorCAST ignored or rejected test data during import")
        native(["-e", args.environment, "TESt", "Script", "Create",
                str(reports / "loaded.tst")], "loaded-export.log")
        loaded_text = (reports / "loaded.tst").read_text(encoding="utf-8")
        record["loadedIdentityBeforeExecution"] = (
            profile.verify_complete(loaded_text) if profile is not None else
            verify_loaded_script(requested_text, loaded_text, parameter_file, type_file))
        frozen.verify()
        output = native(["-e", args.environment, "EXecute", "All",
                         str(reports / "execution.html")], "execution.log")
        verify_execution(output, names)
        native(["-e", args.environment, "Reports", "Custom", "Full",
                str(reports / "full-report.html")], "report.log")
        record["metrics"] = report_metrics(reports / "full-report.html", args.expected_cases,
                                            args.expected_comparisons)
        native(["-e", args.environment, "TESt", "Script", "Create",
                str(reports / "exported.tst")], "export.log")
        exported_text = (reports / "exported.tst").read_text(encoding="utf-8")
        if case_names(exported_text) != names:
            raise ValueError("Exported executable case names differ")
        record["loadedIdentityAfterExecution"] = (
            profile.verify_complete(exported_text) if profile is not None else
            verify_loaded_script(requested_text, exported_text, parameter_file, type_file))
        frozen.verify()
        if profile is not None:
            raise ValueError("Native simple-case process isolation evidence is required before PASS; candidate interface pending review")
        record["state"] = "PASS"
    except Exception as error:
        record["state"] = "INCOMPLETE_OR_FAILED"
        record["error"] = str(error)
        (reports / "diagnostic.log").write_text(type(error).__name__ + ": " + str(error) + "\n", encoding="utf-8")
        raise
    finally:
        record["finishedAt"] = datetime.now(timezone.utc).isoformat()
        record["artifacts"] = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in reports.iterdir() if path.is_file()}
        (reports / "results.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(f"{args.environment}: {args.expected_cases} scenarios / {args.expected_comparisons} comparisons PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
