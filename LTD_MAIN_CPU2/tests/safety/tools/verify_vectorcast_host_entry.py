"""Read the approved VectorCAST replacement for the retired CPU2 host drivers."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path


EVIDENCE_DIRECTORY = "VectorCAST/inventory/cpu2-gate-entry-v15301-p48"
APPROVED_REVIEW_SHA256 = "ff59bd690f03ef74be5adc2d8f519cc041f1c5a8ee2960d0988d70ae298252aa"
VERIFIED_SOURCE_PINS_SHA256 = "1d639b05259c684838844ac19c379b08feca3e7de2c88a109d2761596b0c5a40"
APPROVED_RESULT_PORT_REPLAY_SHA256 = "2c9e9aa39acfa855561255328c492a26b2d63655ba0cefbc5e6257b45c9b615a"
APPROVED_SENSOR_SAFE_TYPED_SHA256 = "b62beec4f2a714527f90264cbf8c26ab856e785a544a65c0d5a367c62ebb4993"
APPROVED_RELAY_ADMISSION_SHA256 = "f591358c8a681295fb411e40c61bdb50c88d94561a3434738f34ba772586b70c"
SCOPE_FIELDS = {
    "currentHostProgramCount": 37,
    "currentGeneratedParamStorageSliceProgramCount": 1,
    "currentPlatformHostProgramCount": 1,
    "currentHostExecutableCount": 39,
}
CONTRACT_SCOPE = "/targetArchitecture/candidateValidationHarnessContract/"
HEADER_REBIND_SHA256 = "95acf1dfc29d5ca2713e3df410ae9907374bca0c70db674c15b127e80a0942fa"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def bound_path(base, path):
    resolved = path.resolve(strict=True)
    require(resolved.is_relative_to(base), f"VectorCAST evidence path escaped {base}: {path}")
    return resolved


def matches_hash(path, expected):
    with path.open("rb") as input_file:
        return hashlib.file_digest(input_file, "sha256").hexdigest() == expected


def read_frozen_json(base, path, expected):
    resolved = bound_path(base, path)
    data = resolved.read_bytes()
    require(hashlib.sha256(data).hexdigest() == expected, f"VectorCAST entry input changed: {path.name}")
    return json.loads(data)


def references(value):
    if isinstance(value, dict):
        if "path" in value and "sha256" in value:
            yield value
        else:
            for child in value.values():
                yield from references(child)
    elif isinstance(value, list):
        for child in value:
            yield from references(child)


def verify_inventories(review, legacy_programs):
    operations = {
        (entry["op"], entry["path"], entry["value"])
        for entry in review["proposedNativeEntryCounters"]["proposedOperations"]
    }
    expected_operations = {
        (op, CONTRACT_SCOPE + name, value)
        for name, old in SCOPE_FIELDS.items()
        for op, value in (("test", old), ("replace", 0))
    }
    require(operations == expected_operations, "Unapproved VectorCAST entry counter changes")

    contracts = review["unchangedContractRows"]
    require(set(contracts) == {str(number) for number in range(1, 40)},
            "VectorCAST entry requires all 39 original test contracts")
    original_programs = {
        contracts[str(number)]["originalProgram"]: Path(
            contracts[str(number)]["originalArchivedMember"]
        ).name
        for number in range(1, 38)
    }
    require(original_programs == legacy_programs and
            contracts["38"]["originalProgram"] == "generated_param_reload_gate_slice" and
            contracts["39"]["originalProgram"] == "fram_platform_host",
            "VectorCAST entry does not match the original program inventory")

    faults = review["currentBehaviorWitnesses"]
    original_ids = set(review["formalRegistryStillInUse"]["frozenIds"])
    require(len(original_ids) == 37 and original_ids == set(faults["exactOriginalIds"]) ==
            set(faults["witnesses"]), "VectorCAST entry requires all 37 original fault witnesses")
    require(
        faults["methodCounts"] == {"CURRENT_VECTORCAST_REPLAY": 37}
        and all(row["method"] == "CURRENT_VECTORCAST_REPLAY" for row in faults["witnesses"].values()),
        "VectorCAST entry requires current native execution for each original fault",
    )
    pending = []
    for number, contract in contracts.items():
        if contract.get("mandatoryIndependentRefreeze"):
            pending.append(f"CT{number}")
        else:
            evidence = contract["currentEvidence"]
            require(evidence["originalCases"] > 0 and evidence["originalComparisons"] > 0,
                    f"CT{number} has no comparisons for the original contract")
    return sorted(pending)


def verify_scope_counts(matrix):
    harness = matrix["targetArchitecture"]["candidateValidationHarnessContract"]
    for field in SCOPE_FIELDS:
        require(type(harness.get(field)) is int and harness[field] == 0,
                f"Scope matrix does not match the approved VectorCAST entry: {field}")


def verify_header_source_transition(root, directory):
    from zipfile import ZipFile

    rebind = read_frozen_json(directory, directory / "private-header-source-transition.json",
                              HEADER_REBIND_SHA256)
    require(rebind["schemaVersion"] == 1, "Unexpected CPU2 private-header transition schema")
    actions = rebind["sourceActions"]
    old = {}
    for relative, action in actions.items():
        path = Path(relative)
        require(path.parts and path.parts[0] == "LTD_MAIN_CPU2" and not path.is_absolute()
                and ".." not in path.parts and path.as_posix() == relative,
                f"Invalid CPU2 private-header source path: {relative}")
        before, after = action["before"], action["after"]
        if before is not None:
            old[relative] = before
        current = root / path
        if after is None:
            require(not current.exists() and not current.is_symlink(),
                    f"Retired CPU2 header remains active: {relative}")
        else:
            require(current.is_file(), f"Missing CPU2 private-header transition input: {relative}")
            actual = bound_path(root / "LTD_MAIN_CPU2", current)
            require(matches_hash(actual, after), f"CPU2 private-header transition input changed: {relative}")

    archive_hash = rebind["predecessorArchiveSha256"]
    archive = bound_path(directory, directory / "artifacts" / archive_hash)
    require(matches_hash(archive, archive_hash), "CPU2 predecessor source archive changed")
    with ZipFile(archive) as contents:
        require(sorted(contents.namelist()) == sorted(old), "CPU2 predecessor source archive inventory changed")
        for relative, digest in old.items():
            require(hashlib.sha256(contents.read(relative)).hexdigest() == digest,
                    f"CPU2 historical source bytes changed: {relative}")

    for relative, digest in rebind["historicalDirectEvidence"].items():
        require(old.get(relative) == digest, f"CPU2 historic direct source predecessor changed: {relative}")
    for name, digest in rebind["supplementalEvidence"].items():
        artifact = bound_path(directory, directory / "artifacts" / digest)
        require(matches_hash(artifact, digest), f"CPU2 private-header supporting evidence changed: {name}")

    for scope in ("entry", "relay"):
        selected = rebind[f"{scope}Changes"]
        require(len(selected) == len(set(selected)) and all(name in old for name in selected),
                f"Invalid CPU2 {scope} header transition inventory")
        rebind[f"{scope}Changes"] = {name: actions[name] for name in selected}
    return rebind


def carry_forward_source_pins(previous, changes, scope):
    current = dict(previous)
    for path, row in changes.items():
        require(current.get(path) == row["before"],
                f"CPU2 {scope} header predecessor differs from its frozen input: {path}")
        if row["after"] is None:
            del current[path]
        else:
            current[path] = row["after"]
    return current


def verify_files(root, directory, review, source_pins, result_port_evidence, sensor_safe_typed_evidence, history):
    original_root = Path(review["proposedNativeEntryCounters"]["currentSource"]["path"]).parents[3]
    verified = set()
    for evidence in (
        review["unchangedContractRows"], review["currentBehaviorWitnesses"],
        result_port_evidence, sensor_safe_typed_evidence,
    ):
        for reference in references(evidence):
            relative = Path(reference["path"]).relative_to(original_root)
            digest = reference["sha256"]
            if history.get(relative.as_posix()) == digest:
                continue  # The authenticated predecessor archive was already checked.
            if relative.parts[0] in ("outputs", "tmp"):
                actual = bound_path(directory, directory / "artifacts" / digest)
            else:
                actual = bound_path(root, root / relative)
            key = (actual, digest)
            if key not in verified:
                require(matches_hash(actual, digest), f"VectorCAST evidence changed: {relative}")
                verified.add(key)

    require(source_pins, "Verified VectorCAST product input list is empty")
    for relative, digest in source_pins.items():
        actual = bound_path(root / "LTD_MAIN_CPU2", root / relative)
        require(matches_hash(actual, digest), f"VectorCAST product input changed: {relative}")


def verify_relay_criteria(root, directory, contracts, pending, typed_source_updates, relay_changes):
    require(pending == ["CT35", "CT36", "CT37"],
            "Unapproved VectorCAST test criteria still require review: " + ", ".join(pending))
    relay_dir = bound_path(directory, directory / "relay-criteria")
    record = read_frozen_json(relay_dir, relay_dir / "admission.json", APPROVED_RELAY_ADMISSION_SHA256)
    require(record["entryReviewSha256"] == APPROVED_REVIEW_SHA256,
            "Relay decision belongs to a different VectorCAST inventory")
    packet = read_frozen_json(relay_dir, relay_dir / "relay-decision-packet.json", record["approvedPacketSha256"])
    peer = read_frozen_json(relay_dir, relay_dir / "independent-review.json", record["independentReviewSha256"])
    require(record["approvedPacketSha256"] == "da9df9af825571a5836d2412b69bc97a4446df41862694ca25718e28b6902e91",
            "Relay decision differs from the user-approved packet")
    require(record["userApproval"]["interaction"] == "request_user_input_async/call_d08a2cc2f2834ec7882e11ff8d3078a6/0",
            "Missing user approval for the three relay criteria")
    require(peer["status"] == "INDEPENDENT_CRITERIA_REVIEW_ACCEPTED" and
            peer["reviewer"] == "/root/ct3537_independent_review" and
            sorted(peer["criteria"]) == pending and
            peer["approval"]["approvedPacket"]["sha256"] == record["approvedPacketSha256"] and
            peer["changeCounts"] == {"values": 52, "reversedCriteria": 1, "extraControls": 2} and
            not peer["formalGateAccepted"], "Missing independent review of the approved relay criteria")
    require(packet["cpu"] == "CPU2" and packet["firmware"] == "V1.53.0.1" and packet["protocol"] == 48,
            "Relay decision belongs to a different firmware or protocol")
    require(set(packet["contracts"]) == set(pending), "Relay decision changed the contract inventory")
    for contract in pending:
        require(packet["contracts"][contract]["proposal"] == contracts[contract[2:]]["currentCandidate"],
                f"{contract} candidate no longer matches the original entry inventory")
    require(record["productInputs"] and record["evidence"], "Missing relay evidence or product inputs")
    require(typed_source_updates.keys() <= record["productInputs"].keys(),
            "Unexpected SensorSafe input in the relay source supplement")
    effective = dict(record["productInputs"])
    for relative, digest in record["productInputs"].items():
        if relative in typed_source_updates:
            update = typed_source_updates[relative]
            require(update["old"] == digest, f"Relay source predecessor changed: {relative}")
            digest = update["new"]
        effective[relative] = digest
    effective = carry_forward_source_pins(effective, relay_changes, "relay")
    for relative, digest in effective.items():
        actual = bound_path(root / "LTD_MAIN_CPU2", root / relative)
        require(matches_hash(actual, digest), f"Relay decision product input changed: {relative}")
    for relative, digest in record["evidence"].items():
        actual = bound_path(root / "VectorCAST", root / relative)
        require(matches_hash(actual, digest), f"Relay decision evidence changed: {relative}")
    print("CPU2_VECTORCAST_RELAY_CRITERIA_VERIFIED contracts=CT35,CT36,CT37", flush=True)


def verify_entry(root, scope_matrix, legacy_programs):
    root = root.resolve(strict=True)
    directory = bound_path(root / "VectorCAST", root / EVIDENCE_DIRECTORY)
    review = read_frozen_json(directory, directory / "current-entry-review.json", APPROVED_REVIEW_SHA256)
    source_pins = read_frozen_json(directory, directory / "verified-source-inputs.json",
                                  VERIFIED_SOURCE_PINS_SHA256)
    result_port_evidence = read_frozen_json(directory, directory / "result-port-full-scan-admission.json",
                                            APPROVED_RESULT_PORT_REPLAY_SHA256)
    sensor_safe_typed_evidence = read_frozen_json(directory, directory / "sensor-safe-typed-admission.json",
                                                APPROVED_SENSOR_SAFE_TYPED_SHA256)
    pending = verify_inventories(review, legacy_programs)
    verify_scope_counts(json.loads(scope_matrix.read_text(encoding="utf-8-sig")))
    rebind = verify_header_source_transition(root, directory)
    source_pins = carry_forward_source_pins(source_pins, rebind["entryChanges"], "entry")
    verify_files(root, directory, review, source_pins, result_port_evidence,
                 sensor_safe_typed_evidence, rebind["historicalDirectEvidence"])
    print("CPU2_VECTORCAST_HOST_ENTRY_INPUTS_VERIFIED contracts=39 faults=37", flush=True)
    if pending:
        verify_relay_criteria(root, directory, review["unchangedContractRows"], pending,
                              sensor_safe_typed_evidence["relaySourceUpdates"], rebind["relayChanges"])

