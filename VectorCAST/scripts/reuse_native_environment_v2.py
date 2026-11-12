"""Continue a successful VectorCAST batch using its existing environment.

The existing shared preparation and execution programs perform the import,
compilation, test execution, and verification. This entry point creates their
next configurations from a completed run and records the combined elapsed time.
"""

from __future__ import annotations

import argparse
import copy
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
from pathlib import Path
import re
import subprocess
import sys
import time
import zipfile


sys.dont_write_bytecode = True
REPOSITORY = Path(__file__).resolve().parents[2]
REPORTS = REPOSITORY / "VectorCAST/reports/cpu2-batch18-20261109"
CORE = REPOSITORY / "VectorCAST/scripts/validate_vectorcast_environment.py"
PREPARER = REPORTS / "task-control/prepare_native_cases.py"
SUCCESS = "SHARED_NATIVE_ORIGINAL_CORE_PASS_ACTUAL_IMAGE_WINDOW_PROTECTED_REVIEW_PENDING"
PREPARED = "SHARED_NATIVE_CASES_UC_COMPILED_EXPORTS_EQUIVALENT_MODEL_UNCHANGED_POST_BASELINE_CAPTURED_NO_EXECUTION"


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def reference(path: Path) -> dict:
    path = path.resolve(strict=True)
    return {"path": str(path), "sha256": digest(path)}


def checked_path(ref: dict) -> Path:
    path = Path(ref["path"]).resolve(strict=True)
    expected = ref["sha256"]
    if not re.fullmatch(r"[0-9a-f]{64}", expected) or digest(path) != expected:
        raise ValueError(f"Recorded input changed: {path}")
    return path


def read_reference(ref: dict) -> dict:
    return json.loads(checked_path(ref).read_bytes())


def write_json(path: Path, value: dict) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8", newline="\n")


def require_inputs(pins: dict) -> None:
    for name, expected in pins.items():
        checked_path({"path": name, "sha256": expected})


def work_identities(work: Path) -> dict:
    files = {}
    for path in sorted(work.rglob("*")):
        if path.is_symlink():
            raise ValueError(f"Workspace contains a symbolic link: {path}")
        if path.is_file():
            files[path.relative_to(work).as_posix()] = {"sha256": digest(path), "bytes": path.stat().st_size}
    return files


def preserved_work_identities(runtime: dict) -> dict:
    terminal = runtime["wholeWorkAfter"]
    if not terminal["stableDuringCapture"]:
        raise ValueError("Prior workspace preservation was incomplete")
    archive = checked_path(terminal["archive"])
    files = {}
    with zipfile.ZipFile(archive) as stream:
        for item in stream.infolist():
            if item.is_dir():
                continue
            if item.filename in files:
                raise ValueError(f"Duplicate archived path: {item.filename}")
            data = stream.read(item)
            files[item.filename] = {"sha256": hashlib.sha256(data).hexdigest(), "bytes": len(data)}
    if "files" in terminal and files != terminal["files"]:
        raise ValueError("Prior terminal archive differs from its recorded file identities")
    return files


def verify_existing_cases(previous: dict, candidate: dict) -> None:
    changed = [name for name, definition in previous.items() if candidate.get(name) != definition]
    if changed:
        raise ValueError("Existing case configuration changed or disappeared: " + ", ".join(sorted(changed)))


def verify_existing_features(previous: set[str], candidate: set[str]) -> None:
    missing = previous - candidate
    if missing:
        raise ValueError("Prior script features removed: " + ", ".join(sorted(missing)))


def load_core():
    sys.path.insert(0, str(CORE.parent))
    specification = importlib.util.spec_from_file_location("reuse_original_vectorcast_core", CORE)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def inspect_environment(prior: dict, script: Path | None = None, mapping: Path | None = None,
                        manifest: Path | None = None) -> dict:
    runtime = read_reference(prior)
    if runtime.get("state") != SUCCESS or runtime.get("actualExitCode") != 0:
        raise ValueError("A completed successful protected runtime record is required")
    core_result = read_reference(runtime["coreBusinessResult"])
    if core_result.get("state") != "PASS":
        raise ValueError("Prior original Core result is incomplete or failed")
    preparation = read_reference(runtime["preparationRecord"])
    if preparation.get("state") != PREPARED:
        raise ValueError("Prior case preparation was incomplete")
    preparation_config = read_reference(preparation["config"])
    runtime_config = read_reference(runtime["config"])
    work = Path(preparation_config["work"]).resolve(strict=True)
    environment = preparation_config["environment"]
    if work != Path(runtime_config["work"]).resolve(strict=True):
        raise ValueError("Preparation and runtime refer to different workspaces")
    if not work.is_relative_to(REPOSITORY / "VectorCAST/CUBE_UnitTests/build"):
        raise ValueError("Workspace lies outside the VectorCAST build directory")
    if environment != runtime_config["environment"] or environment != core_result["environment"]:
        raise ValueError("Previous records refer to different environments")
    require_inputs(preparation_config["initialFunctionalInputs"])
    require_inputs(preparation_config["additionalImmutableInputs"])
    checked_path(preparation_config["script"])
    checked_path(preparation_config["mapping"])
    checked_path(preparation_config["candidateManifest"])
    checked_path(runtime["tool"])
    if digest(PREPARER) != preparation["tool"]["sha256"]:
        raise ValueError("The shared preparer changed after the previous run")
    expected_files = preserved_work_identities(runtime)
    actual_files = work_identities(work)
    if expected_files != actual_files:
        differences = sorted(name for name in set(expected_files) | set(actual_files)
                             if expected_files.get(name) != actual_files.get(name))
        raise ValueError("Workspace differs from the previous successful terminal record: " + ", ".join(differences[:12]))
    supplied = (script is not None, mapping is not None, manifest is not None)
    if any(supplied) and not all(supplied):
        raise ValueError("Supply script, mapping, and candidate manifest together")
    selected = {"script": reference(script) if script else preparation_config["script"],
                "mapping": reference(mapping) if mapping else runtime_config["mapping"],
                "candidateManifest": reference(manifest) if manifest else preparation_config["candidateManifest"]}
    core = load_core()
    environment_directory = work / environment
    native = core.NativeScriptTypes(environment_directory / "param.xml", environment_directory / "types.xml")
    previous_features, previous_cases = core.canonical_script(checked_path(preparation_config["script"]).read_text("utf-8"), native)
    candidate_text = checked_path(selected["script"]).read_text("utf-8")
    candidate_features, candidate_cases = core.canonical_script(candidate_text, native)
    verify_existing_features(previous_features, candidate_features)
    verify_existing_cases(previous_cases, candidate_cases)
    candidate_mapping = read_reference(selected["mapping"])
    if len(candidate_cases) != candidate_mapping["caseCount"]:
        raise ValueError("Candidate case count differs from its mapping")
    if set(candidate_cases) != {case["caseId"] for case in candidate_mapping["caseMappings"]}:
        raise ValueError("Candidate case names differ from the execution mapping")
    if candidate_text.count("vCAST_UC_WRITE_EXPECTED(") != candidate_mapping["comparisonCount"]:
        raise ValueError("Candidate comparison count differs from its mapping")
    if set(previous_cases) != set(core_result["expectedNames"]):
        raise ValueError("Previous tested names differ from the preserved input script")
    return {"runtime": runtime, "preparation": preparation, "preparationConfig": preparation_config,
            "runtimeConfig": runtime_config, "selected": selected, "work": work,
            "environment": environment, "existingNames": sorted(previous_cases),
            "candidateCases": len(candidate_cases), "candidateComparisons": candidate_mapping["comparisonCount"],
            "workspaceFileCount": len(actual_files)}


def require_lease(task_id: str, targets: list[Path]) -> None:
    if not re.fullmatch(r"[A-Za-z0-9_-]+", task_id):
        raise ValueError("Invalid task lease ID")
    lease_path = REPOSITORY / "tmp/.cube-task-leases" / (task_id + ".json")
    lease = json.loads(lease_path.read_bytes())
    if lease["status"] != "active" or datetime.fromisoformat(lease["expiresAt"]) <= datetime.now(timezone.utc):
        raise ValueError("Task write lease is inactive or expired")
    for target in targets:
        if not any(target.resolve().is_relative_to(Path(name).resolve()) for name in lease["writePaths"]):
            raise ValueError(f"Task does not hold the write lease for {target}")


def elapsed_seconds(record: dict) -> float:
    return (datetime.fromisoformat(record["finishedAtUtc"]) - datetime.fromisoformat(record["startedAtUtc"])).total_seconds()


def run_shared_tool(tool: dict, config_path: Path, python: Path, task_id: str,
                    log: Path, other_lanes: int | None = None) -> dict:
    tool_path = checked_path(tool)
    argv = [str(python), "-B", "-X", "utf8", str(tool_path), "--config", str(config_path),
            "--config-sha256", digest(config_path), "--tool-sha256", tool["sha256"],
            "--write-lease-task-id", task_id]
    if other_lanes is not None:
        argv.extend(["--other-native-lanes", str(other_lanes)])
    started = time.monotonic()
    with log.open("x", encoding="utf-8") as stream:
        stream.write(subprocess.list2cmdline(argv) + "\nWORKING_DIRECTORY=" + str(REPOSITORY) + "\n")
        stream.flush()
        child = subprocess.run(argv, cwd=REPOSITORY, stdout=stream, stderr=subprocess.STDOUT,
                               creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0), check=False)
        stream.write("\nEXIT_CODE=" + str(child.returncode) + "\n")
    return {"argv": argv, "actualExitCode": child.returncode,
            "elapsedSeconds": time.monotonic() - started, "log": reference(log)}


def run_continuation(prior: dict, details: dict, output: Path, task_id: str, other_lanes: int) -> dict:
    output = output.resolve()
    if not output.is_relative_to(REPORTS) or output == REPORTS:
        raise ValueError("Output must be a new task directory under the existing batch reports")
    require_lease(task_id, [details["work"], output])
    if output.exists():
        raise ValueError("Output already exists. Select a new output directory")
    python = checked_path(details["runtime"]["python"])
    if Path(sys.executable).resolve() != python:
        raise ValueError(f"Use the recorded interpreter: {python}")
    output.mkdir(parents=True)
    started = time.monotonic()
    summary = {"state": "RUNNING", "startedAtUtc": datetime.now(timezone.utc).isoformat(),
               "entryPoint": reference(Path(__file__)), "previousRuntime": prior,
               "argv": list(sys.orig_argv), "cwd": str(Path.cwd()),
               "environment": details["environment"], "work": str(details["work"]),
               "initialBuildCommands": 0, "preservedExistingCases": len(details["existingNames"]),
               "cases": details["candidateCases"], "comparisons": details["candidateComparisons"],
               "workspaceFileCount": details["workspaceFileCount"], "commands": []}
    write_json(output / "summary.json", summary)
    try:
        initial = dict(details["preparationConfig"]["initialFunctionalInputs"])
        initial_record = output / "existing-environment.json"
        write_json(initial_record, {"state": "EXISTING_SUCCESSFUL_WORKSPACE_CONTINUATION",
                                   "previousRuntime": prior, "terminalArchive": details["runtime"]["wholeWorkAfter"]["archive"],
                                   "functionalInputsAfter": initial})
        config = copy.deepcopy(details["preparationConfig"])
        config.update(details["selected"])
        config.update({"output": str(output / "preparation"), "initialRecord": reference(initial_record),
                       "expectedInitialCaseNames": details["existingNames"],
                       "expectedCaseCount": details["candidateCases"], "expectedComparisonCount": details["candidateComparisons"]})
        config["preUcMetadata"] = {path: digest(Path(path)) for path in config["preUcMetadata"]}
        config["additionalImmutableInputs"].update({str(checked_path(prior)): prior["sha256"],
                                                     str(Path(__file__).resolve()): digest(Path(__file__)),
                                                     str(initial_record): digest(initial_record)})
        preparation_config = output / "preparation.config.json"
        write_json(preparation_config, config)
        command = run_shared_tool(reference(PREPARER), preparation_config, python, task_id, output / "prepare.log")
        summary["commands"].append(command)
        write_json(output / "summary.json", summary)
        if command["actualExitCode"]:
            raise RuntimeError("Shared case preparation failed. See prepare.log")
        prepared_path = output / "preparation/invocation.json"
        prepared = json.loads(prepared_path.read_bytes())
        if prepared["state"] != PREPARED:
            raise ValueError("Shared preparer did not produce a completed preparation")
        runtime_config = copy.deepcopy(details["runtimeConfig"])
        for key in ("script", "mapping", "reader", "baselineObservationsRef", "expectedCaseCount", "expectedComparisonCount",
                    "expectedFunctions", "expectedOriginalMetricTotals", "excludedFixtureFunctions"):
            runtime_config[key] = config[key]
        runtime_config.update({"output": str(output / "runtime"), "coreReport": str(output / "core-report"),
                               "preparationRecord": reference(prepared_path), "postPreparationFreeze": prepared["postPreparationFreeze"]})
        runtime_config_path = output / "runtime.config.json"
        write_json(runtime_config_path, runtime_config)
        command = run_shared_tool(details["runtime"]["tool"], runtime_config_path, python, task_id,
                                  output / "execute.log", other_lanes)
        summary["commands"].append(command)
        if command["actualExitCode"]:
            raise RuntimeError("Shared protected execution failed. See execute.log")
        runtime_path = output / "runtime/invocation.json"
        runtime = json.loads(runtime_path.read_bytes())
        if runtime["state"] != SUCCESS or runtime["actualExitCode"] != 0:
            raise ValueError("Shared executor did not produce a completed successful runtime")
        summary.update({"state": "PASS", "preparation": reference(prepared_path), "runtime": reference(runtime_path),
                        "originalCore": runtime["coreBusinessResult"], "metrics": runtime["metrics"],
                        "preparationSeconds": elapsed_seconds(prepared), "executionSeconds": elapsed_seconds(runtime)})
    except (ValueError, OSError, RuntimeError, KeyError) as error:
        summary.update({"state": "FAILED_OR_INCOMPLETE", "error": type(error).__name__ + ": " + str(error)})
    finally:
        summary["elapsedSeconds"] = time.monotonic() - started
        summary["finishedAtUtc"] = datetime.now(timezone.utc).isoformat()
        write_json(output / "summary.json", summary)
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("inspect", "run"))
    parser.add_argument("--prior-runtime", required=True, type=Path)
    parser.add_argument("--prior-runtime-sha256", required=True)
    parser.add_argument("--script", type=Path)
    parser.add_argument("--mapping", type=Path)
    parser.add_argument("--candidate-manifest", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--write-lease-task-id")
    parser.add_argument("--other-native-lanes", type=int, choices=(0, 1))
    args = parser.parse_args()
    if args.action == "run" and any(value is None for value in (args.output, args.write_lease_task_id, args.other_native_lanes)):
        parser.error("run requires output, write-lease-task-id, and other-native-lanes")
    prior = {"path": str(args.prior_runtime.resolve(strict=True)), "sha256": args.prior_runtime_sha256}
    try:
        details = inspect_environment(prior, args.script, args.mapping, args.candidate_manifest)
        if args.action == "inspect":
            print(json.dumps({"state": "REUSABLE", "environment": details["environment"], "work": str(details["work"]),
                              "existingCasesPreserved": len(details["existingNames"]), "candidateCases": details["candidateCases"],
                              "candidateComparisons": details["candidateComparisons"], "workspaceFileCount": details["workspaceFileCount"]}))
            return 0
        summary = run_continuation(prior, details, args.output, args.write_lease_task_id, args.other_native_lanes)
        print(json.dumps({"state": summary["state"], "summary": str(args.output / "summary.json"),
                          "elapsedSeconds": summary["elapsedSeconds"], "error": summary.get("error")}))
        return 0 if summary["state"] == "PASS" else 1
    except (ValueError, OSError, KeyError) as error:
        print(json.dumps({"state": "CANNOT_REUSE", "error": type(error).__name__ + ": " + str(error)}))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
