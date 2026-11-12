"""Map the CPU2 inventory to current native evidence without claiming completion."""

from __future__ import annotations

import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path


def file_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cohort", type=Path, action="append", required=True)
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    inventory_path = repo / "VectorCAST/inventory/cpu2-source-inventory.json"
    inventory = json.loads(inventory_path.read_text(encoding="utf-8"))
    file_records = {entry["path"]: entry for entry in inventory["files"]}
    inventory_names = {name.casefold(): name for name in file_records}
    if len(inventory_names) != len(file_records):
        raise ValueError("Inventory contains ambiguous Windows path identities")
    evidence_by_file = {name: [] for name in file_records}
    included_headers = {name: [] for name in file_records}
    cohort_records = []

    for cohort_path in args.cohort:
        cohort_path = cohort_path.resolve()
        cohort_path.relative_to(repo / "VectorCAST/reports")
        cohort = json.loads(cohort_path.read_text(encoding="utf-8"))
        cohort_records.append({"path": cohort_path.relative_to(repo).as_posix(),
                               "sha256": file_sha256(cohort_path)})
        for environment in cohort["environments"]:
            result_path = repo / environment["resultRecord"]
            result = json.loads(result_path.read_text(encoding="utf-8"))
            result_identity_matches = (
                file_sha256(result_path) == environment["resultRecordSha256"])
            changed_inputs = [name for name, expected in result["inputs"].items()
                              if not (repo / name).is_file()
                              or file_sha256(repo / name) != expected]
            report_path = result_path.parent / "full-report.html"
            report_matches = (file_sha256(report_path)
                              == result["artifacts"]["full-report.html"])
            current = (result_identity_matches and not changed_inputs
                       and report_matches and result["state"] == "PASS")

            for name in result["inputs"]:
                canonical_name = inventory_names.get(name.casefold())
                if canonical_name and Path(name).suffix.lower() == ".h":
                    included_headers[canonical_name].append({
                        "environment": result["environment"], "evidenceCurrent": current})

            for unit_name, unit_totals in environment["unitCoverage"].items():
                candidates = sorted({inventory_names[name.casefold()]
                                     for name in result["inputs"]
                                     if name.casefold() in inventory_names
                                     and Path(name).name.casefold() == unit_name.casefold()})
                if len(candidates) != 1:
                    continue
                evidence_by_file[candidates[0]].append({
                    "environment": result["environment"],
                    "resultRecord": environment["resultRecord"],
                    "resultRecordSha256": environment["resultRecordSha256"],
                    "cases": environment["cases"],
                    "comparisons": environment["comparisons"],
                    "nativeUnitTotals": unit_totals,
                    "evidenceCurrent": current,
                    "changedInputs": changed_inputs,
                    "configurationBoundary": "Only this recorded build and test configuration",
                })

    backlog = []
    for name, source in file_records.items():
        path = repo / name
        inventory_matches = path.is_file() and file_sha256(path) == source["sha256"]
        evidence = evidence_by_file[name]
        suffix = path.suffix.lower()
        status = "IMPLEMENTATION_TEST_AND_OWNERSHIP_REVIEW_PENDING"
        if source["category"] == "vendor_dependency":
            status = "VENDOR_PROVENANCE_AND_LOCAL_MODIFICATION_REVIEW_PENDING"
        elif source["category"] == "generated_mixed_review_required":
            status = "USER_CODE_REGION_AND_TARGET_BOUNDARY_REVIEW_PENDING"
        elif source["category"] == "test_or_candidate":
            status = "CANDIDATE_OR_TEST_INFRASTRUCTURE_SCOPE_REVIEW_PENDING"
        elif suffix == ".h":
            status = "HEADER_IMPLEMENTATION_AND_CONTRACT_REVIEW_PENDING"
        elif suffix == ".s":
            status = "ASSEMBLY_TARGET_BOUNDARY_REVIEW_PENDING"
        if any(item["evidenceCurrent"] for item in evidence):
            status = "SOFTWARE_COVERAGE_RECORDED_REQUIREMENT_AND_VARIANT_REVIEW_PENDING"
            if source["category"] == "test_or_candidate":
                status = "CANDIDATE_COVERAGE_RECORDED_ROLE_REVIEW_PENDING"
        if not inventory_matches:
            status = "INVENTORY_SOURCE_IDENTITY_DRIFT"
        backlog.append({
            "path": name,
            "category": source["category"],
            "sha256": source["sha256"],
            "inventoryMatchesCurrentFile": inventory_matches,
            "lexicalFunctionCandidates": source["functions"],
            "functionReview": "Parser or manual review still required, inactive variants included",
            "status": status,
            "nativeEvidenceByConfiguration": evidence,
            "includedAsHeaderEvidence": included_headers[name],
            "remainingDisposition": [
                "Applicable build variants and product/candidate role",
                "Requirements, oracle review and fault detection obligations",
                "Uncovered inputs, target-dependent behavior and integration interfaces",
            ],
        })

    output = {
        "subject": "CPU2 authored-code test backlog",
        "recordedAtUtc": datetime.now(timezone.utc).isoformat(),
        "inventory": {"path": inventory_path.relative_to(repo).as_posix(),
                      "sha256": file_sha256(inventory_path)},
        "sourceInventoryCounts": inventory["counts"],
        "cohorts": cohort_records,
        "scope": "Every inventory entry is tracked, including vendor provenance and local modifications",
        "interpretation": "Coverage evidence and header inclusion are not completion verdicts",
        "statusCounts": dict(Counter(entry["status"] for entry in backlog)),
        "files": backlog,
    }
    output_path = repo / "VectorCAST/inventory/cpu2-test-backlog.json"
    output_path.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps({"trackedFiles": len(backlog), "statusCounts": output["statusCounts"]}))


if __name__ == "__main__":
    main()
