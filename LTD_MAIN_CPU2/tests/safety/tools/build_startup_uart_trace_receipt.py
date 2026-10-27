#!/usr/bin/env python3
"""Build one gate-neutral startup UART receipt from a strict trace pair."""

from __future__ import annotations

import argparse
import copy
import hashlib
import importlib.util
import json
import os
import re
import stat
import sys
from pathlib import Path
from typing import Any, Callable, Mapping, Sequence


try:
    _CONTRACT = _A0_INJECTED_RECEIPT_CONTRACT
except NameError:
    _CONTRACT_PATH = Path(__file__).resolve().with_name(
        "build_identity_receipt_contract.py"
    )
    _CONTRACT_SPEC = importlib.util.spec_from_file_location(
        "a0_build_identity_receipt_contract_for_uart_trace",
        _CONTRACT_PATH,
    )
    if _CONTRACT_SPEC is None or _CONTRACT_SPEC.loader is None:
        raise ImportError(f"cannot load adjacent receipt contract: {_CONTRACT_PATH}")
    _CONTRACT = importlib.util.module_from_spec(_CONTRACT_SPEC)
    _CONTRACT_SPEC.loader.exec_module(_CONTRACT)

BUILD_IDENTITY_HASH_FIELD = _CONTRACT.BUILD_IDENTITY_HASH_FIELD
STARTUP_UART_RECEIPT_HASH_FIELD = _CONTRACT.STARTUP_UART_RECEIPT_HASH_FIELD
STARTUP_UART_REFERENCE_HASH_FIELDS = _CONTRACT.STARTUP_UART_REFERENCE_HASH_FIELDS
ReceiptContractError = _CONTRACT.ReceiptContractError
build_identity_tuple = _CONTRACT._build_identity_tuple
build_startup_uart_compatibility_receipt = (
    _CONTRACT.build_startup_uart_compatibility_receipt
)
calculate_receipt_hash = _CONTRACT.calculate_receipt_hash
canonical_receipt_json_bytes = _CONTRACT.canonical_json_bytes
parse_strict_json_object = _CONTRACT.parse_strict_json_object
validate_build_identity_receipt = _CONTRACT.validate_build_identity_receipt
validate_startup_uart_pass_status = _CONTRACT.validate_startup_uart_pass_status
validate_startup_uart_receipt = _CONTRACT.validate_startup_uart_receipt


try:
    MODULE_IMPORT_SOURCE_SHA256 = _A0_FROZEN_SOURCE_SHA256
except NameError:
    MODULE_IMPORT_SOURCE_SHA256 = hashlib.sha256(
        Path(__file__).resolve(strict=True).read_bytes()
    ).hexdigest()
TOOL_ID = "a0_startup_uart_trace_receipt_builder"
TOOL_VERSION = "2"
TOOL_REPOSITORY_PATH = (
    "LTD_MAIN_CPU2/tests/safety/tools/"
    "build_startup_uart_trace_receipt.py"
)
INPUT_CONTRACT = "STARTUP_UART_TRACE_PAIR_V2"
INPUT_SCHEMA_VERSION = 2
REPORT_SCHEMA_VERSION = 2
SUMMARY_SCHEMA_VERSION = 1
REPORT_TYPE = "STARTUP_UART_TRACE_COMPARISON_REPORT"
TRACE_DIGEST_SCHEMA = "UART_TRACE_DIGEST_V1"
TRACE_DIGEST_ALGORITHM = "SHA-256"
EVENT_ENCODING = (
    "for_each_sequence_ordered_event:"
    "u32be(record_bytes)||record_bytes;record_bytes="
    "u64be(offset_from_init2)||"
    "u32be(direction_ascii_length)||direction_ascii||"
    "u32be(event_kind_ascii_length)||event_kind_ascii||"
    "u32be(payload_or_error_length)||payload_or_error_bytes"
)
MODE = "host_only_trace_to_receipt"
STATUS = "recorded_unapproved_gate_neutral"
SELF_TEST_MODE = "host_only_synthetic_self_test"
SELF_TEST_STATUS = "passed_gate_neutral"
SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")
UINT64_DECIMAL_PATTERN = re.compile(r"0|[1-9][0-9]*")
LOWER_HEX_PATTERN = re.compile(r"(?:[0-9a-f]{2})*")
UINT64_MAX = (1 << 64) - 1
JCS_SAFE_INTEGER_MAX = (1 << 53) - 1
MAX_EVENT_COUNT = 100_000
MAX_EVENT_DATA_BYTES = 1_048_576
MAX_TOTAL_EVENT_DATA_BYTES = 8_388_608
MAX_ENCODED_TRACE_BYTES = 16_777_216
MAX_INPUT_FILE_BYTES = 33_554_432
KNOWN_ANSWER_TRACE_HEX = (
    "0000001d0000000000000000000000025258000000054259544553000000020102"
)
KNOWN_ANSWER_TRACE_SHA256 = (
    "87ef4120467f36a6901f36074728d4a2d7ac9da78d231200f6e77267cb4ba5b4"
)

INPUT_FIELDS = frozenset(
    {
        "schema_version",
        "contract",
        "port",
        "build_identity_receipt_hash",
        "reference_build_identity_receipt_hash",
        "reference_build_capture_report_hash",
        "reference_firmware_artifact_sha256",
        "test_configuration_hash",
        "time_domain_receipt",
        "timestamp_unit_ns",
        "counter_width_bits",
        "init2_at",
        "baseline_effect_deadline",
        "marker_ready_at",
        "handoff_complete_at",
        "spool_capacity",
        "baseline_events",
        "candidate_events",
        "candidate_spool_samples",
    }
)
REPORT_FIELDS = frozenset(
    {
        "schema_version",
        "report_type",
        "status",
        "tool_id",
        "tool_version",
        "tool_binary_sha256",
        "input_contract",
        "trace_pair_input_sha256",
        "build_receipt_input_sha256",
        "reference_build_receipt_input_sha256",
        "build_identity_receipt_hash",
        "reference_build_identity_receipt_hash",
        "reference_build_capture_report_hash",
        "reference_firmware_artifact_sha256",
        "test_configuration_hash",
        "port",
        "trace_digest_schema",
        "trace_digest_algorithm",
        "event_encoding",
        "baseline_event_count",
        "candidate_event_count",
        "baseline_trace_digest",
        "candidate_trace_digest",
        "comparison_dimensions",
        "ordered_event_stream_equal",
        "pass_status",
        "failure_reasons",
        "startup_uart_compatibility_receipt",
        "generates_formal_evidence",
        "writes_authority",
        "changes_gate_state",
        "report_hash",
    }
)
EVENT_FIELDS = frozenset(
    {
        "sequence",
        "offset_from_init2",
        "direction",
        "event_kind",
        "payload_or_error_hex",
    }
)
SPOOL_SAMPLE_FIELDS = frozenset({"sequence", "occupancy_bytes"})
DIRECTIONS = frozenset({"INTERNAL", "RX", "TX"})
EVENT_KINDS = (
    "BYTES",
    "FRAME_BOUNDARY",
    "ERROR",
    "DIRECTION_CHANGE",
    "STATE_UPDATE",
    "RESPONSE",
    "RETRY",
    "TIMEOUT",
)
DIMENSION_KINDS = (
    ("bytes", "BYTES"),
    ("frame_boundaries", "FRAME_BOUNDARY"),
    ("errors", "ERROR"),
    ("state_updates", "STATE_UPDATE"),
    ("responses", "RESPONSE"),
    ("retries", "RETRY"),
    ("timeouts", "TIMEOUT"),
)
COMPARISON_DIMENSION_FIELDS = frozenset(
    {*[name for name, _ in DIMENSION_KINDS], "directions", "timing"}
)
POSITIVE_CHECKS = (
    "uart_trace_digest_known_answer",
    "deterministic_trace_encoding",
    "equivalent_pair_builds_valid_receipt",
    "equivalent_pair_pass_status",
    "non_equivalent_pair_recorded",
    "late_handoff_recorded_as_failed_pass_status",
    "zero_peak_recorded_as_failed_pass_status",
    "spool_overflow_recorded_as_failed_pass_status",
    "comparison_dimensions_complete",
    "all_event_dimensions_detect_mutation",
    "event_timing_mutation_detected",
    "candidate_digest_bound_to_receipt",
    "reference_build_provenance_bound",
    "caller_inputs_not_mutated",
    "deterministic_report",
    "real_mode_file_round_trip",
    "atomic_new_publish",
)
NEGATIVE_MUTATIONS = (
    "reject_duplicate_json_key",
    "reject_boolean_schema_version",
    "reject_legacy_input_schema_version",
    "reject_unknown_input_field",
    "reject_missing_input_field",
    "reject_wrong_input_contract",
    "reject_cross_identity_input",
    "reject_cross_axis_reference_build",
    "reject_reference_init2_branch_mismatch",
    "reject_reference_build_identity_hash_mismatch",
    "reject_invalid_reference_capture_report_hash",
    "reject_invalid_reference_firmware_artifact_hash",
    "reject_invalid_port",
    "reject_invalid_test_configuration_hash",
    "reject_noncanonical_uint64_time",
    "reject_narrow_counter",
    "reject_empty_trace",
    "reject_noncanonical_sequence",
    "reject_nonconsecutive_sequence",
    "reject_noncanonical_event_offset",
    "reject_nonmonotonic_event_offset",
    "reject_baseline_event_time_overflow",
    "reject_candidate_event_time_overflow",
    "reject_invalid_direction",
    "reject_non_text_direction",
    "reject_invalid_event_kind",
    "reject_uppercase_payload_hex",
    "reject_odd_payload_hex",
    "reject_event_payload_rule",
    "reject_spool_sample_count_mismatch",
    "reject_spool_sample_sequence_mismatch",
    "reject_total_trace_payload_limit",
    "reject_encoded_trace_size_limit",
    "reject_input_file_size_limit",
    "reject_boolean_report_schema_version",
    "reject_legacy_report_schema_version",
    "reject_report_reference_build_input_hash_contradiction",
    "reject_report_reference_build_identity_hash_contradiction",
    "reject_report_reference_capture_hash_contradiction",
    "reject_report_reference_firmware_hash_contradiction",
    "reject_report_digest_contradiction",
    "reject_report_count_contradiction",
    "reject_report_dimension_contradiction",
    "reject_non_text_report_pass_status",
    "reject_existing_output_overwrite",
)


class StartupUartTraceError(ValueError):
    """Raised when trace evidence cannot be converted without ambiguity."""


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise StartupUartTraceError(message)


def _require_exact_fields(
    value: Mapping[str, Any], expected: frozenset[str], label: str
) -> None:
    _require(isinstance(value, dict), f"{label} must be an object")
    actual = frozenset(value)
    _require(
        actual == expected,
        f"{label} fields differ: missing={sorted(expected - actual)}, "
        f"unexpected={sorted(actual - expected, key=repr)}",
    )


def _validate_text(value: Any, label: str) -> str:
    _require(type(value) is str and value not in {"", "N/A"}, f"{label} invalid")
    _require(
        all(
            ord(character) >= 0x20
            and not (0x7F <= ord(character) <= 0x9F)
            for character in value
        ),
        f"{label} contains a control character",
    )
    try:
        value.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise StartupUartTraceError(f"{label} is not UTF-8 text") from exc
    return value


def _validate_uint(value: Any, label: str, *, positive: bool = False) -> int:
    _require(type(value) is int, f"{label} must be an integer")
    _require(0 <= value <= JCS_SAFE_INTEGER_MAX, f"{label} is out of range")
    if positive:
        _require(value > 0, f"{label} must be positive")
    return value


def _validate_uint64_decimal(value: Any, label: str) -> int:
    _require(
        type(value) is str and UINT64_DECIMAL_PATTERN.fullmatch(value) is not None,
        f"{label} must be a canonical unsigned decimal string",
    )
    _require(len(value) <= 20, f"{label} exceeds uint64")
    parsed = int(value, 10)
    _require(parsed <= UINT64_MAX, f"{label} exceeds uint64")
    return parsed


def _validate_sha256(value: Any, label: str) -> str:
    _require(
        type(value) is str and SHA256_PATTERN.fullmatch(value) is not None,
        f"{label} must be a lowercase SHA-256 digest",
    )
    return value


def _canonical_json_bytes(value: Any) -> bytes:
    def validate(node: Any, path: str) -> None:
        if type(node) is bool or node is None:
            return
        if type(node) is int:
            _require(
                -JCS_SAFE_INTEGER_MAX <= node <= JCS_SAFE_INTEGER_MAX,
                f"{path} integer exceeds the exact JSON range",
            )
            return
        if type(node) is str:
            try:
                node.encode("utf-8", errors="strict")
            except UnicodeEncodeError as exc:
                raise StartupUartTraceError(f"{path} is not UTF-8 text") from exc
            return
        if type(node) is list:
            for index, item in enumerate(node):
                validate(item, f"{path}[{index}]")
            return
        if type(node) is dict:
            for key, item in node.items():
                _require(
                    type(key) is str and key.isascii(),
                    f"{path} keys must be ASCII text",
                )
                validate(item, f"{path}.{key}")
            return
        raise StartupUartTraceError(
            f"{path} contains unsupported type {type(node).__name__}"
        )

    validate(value, "document")
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")


def _sha256(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def _u32be(value: int) -> bytes:
    _require(0 <= value <= 0xFFFFFFFF, "encoded field exceeds uint32 length")
    return value.to_bytes(4, byteorder="big", signed=False)


def _u64be(value: int) -> bytes:
    _require(0 <= value <= UINT64_MAX, "encoded timestamp exceeds uint64")
    return value.to_bytes(8, byteorder="big", signed=False)


def _validate_event(event: Any, index: int, label: str) -> dict[str, Any]:
    _require_exact_fields(event, EVENT_FIELDS, f"{label}[{index}]")
    sequence = _validate_uint64_decimal(
        event["sequence"], f"{label}[{index}].sequence"
    )
    _require(sequence == index, f"{label} sequence must start at zero and be contiguous")
    offset_from_init2 = _validate_uint64_decimal(
        event["offset_from_init2"],
        f"{label}[{index}].offset_from_init2",
    )
    direction = event["direction"]
    _require(
        type(direction) is str and direction in DIRECTIONS,
        f"{label}[{index}].direction invalid",
    )
    event_kind = event["event_kind"]
    _require(
        type(event_kind) is str and event_kind in EVENT_KINDS,
        f"{label}[{index}].event_kind invalid",
    )
    data_hex = event["payload_or_error_hex"]
    _require(
        type(data_hex) is str and LOWER_HEX_PATTERN.fullmatch(data_hex) is not None,
        f"{label}[{index}].payload_or_error_hex invalid",
    )
    data_size = len(data_hex) // 2
    _require(
        data_size <= MAX_EVENT_DATA_BYTES,
        f"{label}[{index}] data exceeds the per-event limit",
    )
    if event_kind in {"BYTES", "ERROR", "STATE_UPDATE", "RESPONSE", "RETRY", "TIMEOUT"}:
        _require(data_size > 0, f"{label}[{index}] event data must be non-empty")
    if event_kind in {"FRAME_BOUNDARY", "DIRECTION_CHANGE"}:
        _require(data_size == 0, f"{label}[{index}] event data must be empty")
    if event_kind in {"BYTES", "FRAME_BOUNDARY", "DIRECTION_CHANGE"}:
        _require(direction in {"RX", "TX"}, f"{label}[{index}] direction invalid for kind")
    if event_kind == "RESPONSE":
        _require(direction == "TX", f"{label}[{index}] response must be TX")
    if event_kind in {"STATE_UPDATE", "RETRY", "TIMEOUT"}:
        _require(direction == "INTERNAL", f"{label}[{index}] semantic event must be INTERNAL")
    return {
        "sequence": event["sequence"],
        "offset_from_init2": str(offset_from_init2),
        "direction": direction,
        "event_kind": event_kind,
        "payload_or_error_hex": data_hex,
    }


def _validate_events(value: Any, label: str) -> list[dict[str, Any]]:
    _require(type(value) is list, f"{label} must be an array")
    _require(0 < len(value) <= MAX_EVENT_COUNT, f"{label} count is invalid")
    events = [_validate_event(event, index, label) for index, event in enumerate(value)]
    observed_offsets = [int(event["offset_from_init2"], 10) for event in events]
    _require(
        observed_offsets == sorted(observed_offsets),
        f"{label} offset_from_init2 values must be monotonic",
    )
    total_data_bytes = sum(
        len(str(event["payload_or_error_hex"])) // 2 for event in events
    )
    _validate_total_event_data_bytes(total_data_bytes, label)
    return events


def _validate_total_event_data_bytes(total: int, label: str) -> None:
    _require(
        type(total) is int and 0 <= total <= MAX_TOTAL_EVENT_DATA_BYTES,
        f"{label} total event data exceeds the trace limit",
    )


def _validate_spool_samples(
    value: Any, candidate_events: Sequence[Mapping[str, Any]]
) -> tuple[list[dict[str, Any]], int]:
    _require(type(value) is list, "candidate_spool_samples must be an array")
    _require(
        len(value) == len(candidate_events),
        "candidate_spool_samples must cover every candidate event",
    )
    samples: list[dict[str, Any]] = []
    for index, sample in enumerate(value):
        _require_exact_fields(
            sample, SPOOL_SAMPLE_FIELDS, f"candidate_spool_samples[{index}]"
        )
        sequence = _validate_uint64_decimal(
            sample["sequence"], f"candidate_spool_samples[{index}].sequence"
        )
        _require(
            sequence == index
            and sample["sequence"] == candidate_events[index]["sequence"],
            "candidate spool sample sequence differs from candidate event",
        )
        occupancy = _validate_uint(
            sample["occupancy_bytes"],
            f"candidate_spool_samples[{index}].occupancy_bytes",
        )
        samples.append(
            {"sequence": sample["sequence"], "occupancy_bytes": occupancy}
        )
    peak = max(sample["occupancy_bytes"] for sample in samples)
    return samples, peak


def _validate_build_identity_pair(
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any],
) -> None:
    validate_build_identity_receipt(build_receipt)
    validate_build_identity_receipt(reference_build_receipt)
    _require(
        build_identity_tuple(reference_build_receipt)
        == build_identity_tuple(build_receipt),
        "reference build identity axis differs from candidate",
    )
    _require(
        reference_build_receipt["init2_branch"]
        == build_receipt["init2_branch"],
        "reference build Init2 branch differs from candidate",
    )


def _validate_input(
    trace_pair: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any],
) -> dict[str, Any]:
    _require_exact_fields(trace_pair, INPUT_FIELDS, "trace pair")
    _require(
        type(trace_pair["schema_version"]) is int
        and trace_pair["schema_version"] == INPUT_SCHEMA_VERSION,
        "schema_version invalid",
    )
    _require(
        type(trace_pair["contract"]) is str
        and trace_pair["contract"] == INPUT_CONTRACT,
        "trace pair contract invalid",
    )
    _validate_build_identity_pair(build_receipt, reference_build_receipt)
    _require(
        trace_pair["build_identity_receipt_hash"]
        == build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "trace pair references another build identity",
    )
    for field in STARTUP_UART_REFERENCE_HASH_FIELDS:
        _validate_sha256(trace_pair[field], field)
    _require(
        trace_pair["reference_build_identity_receipt_hash"]
        == reference_build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "trace pair references another reference build identity",
    )
    _require(
        type(trace_pair["port"]) is str
        and trace_pair["port"] in _CONTRACT.UART_PORT_ORDER,
        "trace pair port invalid",
    )
    _validate_sha256(trace_pair["test_configuration_hash"], "test_configuration_hash")
    _validate_text(trace_pair["time_domain_receipt"], "time_domain_receipt")
    _validate_uint(trace_pair["timestamp_unit_ns"], "timestamp_unit_ns", positive=True)
    counter_width = _validate_uint(trace_pair["counter_width_bits"], "counter_width_bits")
    _require(counter_width >= 64, "counter_width_bits must be at least 64")
    time_values = {
        field: _validate_uint64_decimal(trace_pair[field], field)
        for field in (
            "init2_at",
            "baseline_effect_deadline",
            "marker_ready_at",
            "handoff_complete_at",
        )
    }
    _require(
        time_values["init2_at"] <= time_values["marker_ready_at"]
        <= time_values["handoff_complete_at"],
        "marker time is outside the Init2-to-handoff interval",
    )
    _validate_uint(trace_pair["spool_capacity"], "spool_capacity", positive=True)
    baseline_events = _validate_events(trace_pair["baseline_events"], "baseline_events")
    candidate_events = _validate_events(trace_pair["candidate_events"], "candidate_events")
    for label, events in (
        ("baseline_events", baseline_events),
        ("candidate_events", candidate_events),
    ):
        _require(
            all(
                int(event["offset_from_init2"], 10)
                <= UINT64_MAX - time_values["init2_at"]
                for event in events
            ),
            f"{label} contains an event time that exceeds uint64",
        )
    first_event_offset = int(candidate_events[0]["offset_from_init2"], 10)
    first_event_at = time_values["init2_at"] + first_event_offset
    _require(
        time_values["init2_at"] <= first_event_at
        <= time_values["handoff_complete_at"],
        "first candidate event time is outside the Init2-to-handoff interval",
    )
    spool_samples, peak_bytes = _validate_spool_samples(
        trace_pair["candidate_spool_samples"], candidate_events
    )
    normalized = copy.deepcopy(dict(trace_pair))
    normalized["baseline_events"] = baseline_events
    normalized["candidate_events"] = candidate_events
    normalized["candidate_spool_samples"] = spool_samples
    normalized["first_event_at"] = str(first_event_at)
    normalized["peak_bytes"] = peak_bytes
    return normalized


def encode_trace(events: Sequence[Mapping[str, Any]]) -> bytes:
    """Encode validated events using the frozen UART_TRACE_DIGEST_V1 format."""

    encoded = bytearray()
    for index, event in enumerate(events):
        validated = _validate_event(event, index, "events")
        direction = str(validated["direction"]).encode("ascii")
        event_kind = str(validated["event_kind"]).encode("ascii")
        data = bytes.fromhex(str(validated["payload_or_error_hex"]))
        record = b"".join(
            (
                _u64be(int(validated["offset_from_init2"], 10)),
                _u32be(len(direction)),
                direction,
                _u32be(len(event_kind)),
                event_kind,
                _u32be(len(data)),
                data,
            )
        )
        _validate_encoded_trace_size(len(encoded) + 4 + len(record))
        encoded.extend(_u32be(len(record)))
        encoded.extend(record)
    return bytes(encoded)


def _validate_encoded_trace_size(size: int) -> None:
    _require(
        type(size) is int and 0 <= size <= MAX_ENCODED_TRACE_BYTES,
        "encoded trace exceeds the trace limit",
    )


def _dimension_projection(
    events: Sequence[Mapping[str, Any]], event_kind: str
) -> list[tuple[str, str]]:
    return [
        (str(event["direction"]), str(event["payload_or_error_hex"]))
        for event in events
        if event["event_kind"] == event_kind
    ]


def _compare_dimensions(
    baseline_events: Sequence[Mapping[str, Any]],
    candidate_events: Sequence[Mapping[str, Any]],
) -> dict[str, bool]:
    dimensions = {
        name: _dimension_projection(baseline_events, event_kind)
        == _dimension_projection(candidate_events, event_kind)
        for name, event_kind in DIMENSION_KINDS
    }
    dimensions["directions"] = [
        (event["direction"], event["event_kind"])
        for event in baseline_events
    ] == [
        (event["direction"], event["event_kind"])
        for event in candidate_events
    ]
    dimensions["timing"] = [
        event["offset_from_init2"] for event in baseline_events
    ] == [event["offset_from_init2"] for event in candidate_events]
    return {key: dimensions[key] for key in sorted(dimensions)}


def _derive_failure_reasons(
    ordered_equal: bool,
    dimensions: Mapping[str, bool],
    receipt: Mapping[str, Any],
) -> list[str]:
    reasons: list[str] = []
    if not ordered_equal:
        reasons.append("ordered_event_stream_differs")
    for name in sorted(dimensions):
        if not dimensions[name]:
            reasons.append(f"{name}_differ")
    if int(receipt["handoff_complete_at"], 10) > int(
        receipt["baseline_effect_deadline"], 10
    ):
        reasons.append("handoff_after_baseline_effect_deadline")
    if receipt["peak_bytes"] == 0:
        reasons.append("candidate_spool_peak_is_zero")
    if receipt["peak_bytes"] > receipt["spool_capacity"]:
        reasons.append("candidate_spool_capacity_exceeded")
    return reasons


def _calculate_report_hash(report: Mapping[str, Any]) -> str:
    payload = {key: value for key, value in report.items() if key != "report_hash"}
    return _sha256(_canonical_json_bytes(payload))


def validate_trace_comparison_report(
    report: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any],
    reference_build_receipt_input_sha256: str,
) -> None:
    """Validate one generated report and its embedded receipt binding."""

    _require_exact_fields(report, REPORT_FIELDS, "trace comparison report")
    _require(
        type(report["schema_version"]) is int
        and report["schema_version"] == REPORT_SCHEMA_VERSION,
        "trace comparison report schema version differs",
    )
    _require(
        report["report_type"] == REPORT_TYPE
        and report["status"] == STATUS
        and report["tool_id"] == TOOL_ID
        and report["tool_version"] == TOOL_VERSION
        and report["tool_binary_sha256"] == MODULE_IMPORT_SOURCE_SHA256
        and report["input_contract"] == INPUT_CONTRACT,
        "trace comparison report identity differs",
    )
    for field in (
        "trace_pair_input_sha256",
        "build_receipt_input_sha256",
        "reference_build_receipt_input_sha256",
        "build_identity_receipt_hash",
        "reference_build_identity_receipt_hash",
        "reference_build_capture_report_hash",
        "reference_firmware_artifact_sha256",
        "test_configuration_hash",
        "baseline_trace_digest",
        "candidate_trace_digest",
        "report_hash",
    ):
        _validate_sha256(report[field], field)
    _validate_build_identity_pair(build_receipt, reference_build_receipt)
    _require(
        report["build_identity_receipt_hash"]
        == build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "trace comparison report references another build identity",
    )
    _require(
        report["reference_build_receipt_input_sha256"]
        == reference_build_receipt_input_sha256,
        "trace comparison report reference build input hash differs",
    )
    _require(
        report["reference_build_identity_receipt_hash"]
        == reference_build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "trace comparison report references another reference build identity",
    )
    _require(report["port"] in _CONTRACT.UART_PORT_ORDER, "report port invalid")
    _require(
        report["trace_digest_schema"] == TRACE_DIGEST_SCHEMA
        and report["trace_digest_algorithm"] == TRACE_DIGEST_ALGORITHM
        and report["event_encoding"] == EVENT_ENCODING,
        "trace comparison report digest contract differs",
    )
    for field in ("baseline_event_count", "candidate_event_count"):
        _validate_uint(report[field], field, positive=True)
    dimensions = report["comparison_dimensions"]
    _require(
        type(dimensions) is dict
        and frozenset(dimensions) == COMPARISON_DIMENSION_FIELDS
        and all(type(value) is bool for value in dimensions.values()),
        "trace comparison dimensions differ",
    )
    _require(
        type(report["ordered_event_stream_equal"]) is bool,
        "ordered_event_stream_equal must be boolean",
    )
    _require(
        type(report["pass_status"]) is str
        and report["pass_status"] in {"PASS", "FAIL"},
        "pass_status invalid",
    )
    failure_reasons = report["failure_reasons"]
    _require(
        type(failure_reasons) is list
        and all(type(reason) is str and reason for reason in failure_reasons)
        and len(failure_reasons) == len(set(failure_reasons)),
        "failure reasons are invalid",
    )
    for field in (
        "generates_formal_evidence",
        "writes_authority",
        "changes_gate_state",
    ):
        _require(
            type(report[field]) is bool and report[field] is False,
            f"{field} must remain false",
        )
    receipt = report["startup_uart_compatibility_receipt"]
    validate_startup_uart_receipt(receipt, build_receipt)
    _require(
        receipt["port"] == report["port"]
        and receipt["frame_and_error_digest"]
        == report["candidate_trace_digest"],
        "embedded startup UART receipt differs from report",
    )
    _require(
        all(
            receipt[field] == report[field]
            for field in STARTUP_UART_REFERENCE_HASH_FIELDS
        ),
        "embedded startup UART reference provenance differs from report",
    )
    expected_result = (
        "EQUIVALENT" if report["ordered_event_stream_equal"] else "NOT_EQUIVALENT"
    )
    _require(receipt["result"] == expected_result, "embedded receipt result differs")
    if report["ordered_event_stream_equal"]:
        _require(
            report["baseline_event_count"] == report["candidate_event_count"]
            and report["baseline_trace_digest"]
            == report["candidate_trace_digest"]
            and all(dimensions.values()),
            "equivalent trace report contains contradictory comparison data",
        )
    _require(
        failure_reasons
        == _derive_failure_reasons(
            report["ordered_event_stream_equal"], dimensions, receipt
        ),
        "trace comparison failure reasons differ",
    )
    try:
        validate_startup_uart_pass_status(receipt, build_receipt)
        expected_pass_status = "PASS"
    except ReceiptContractError:
        expected_pass_status = "FAIL"
    _require(
        report["pass_status"] == expected_pass_status,
        "trace comparison pass status differs",
    )
    if report["pass_status"] == "PASS":
        _require(
            report["ordered_event_stream_equal"] and not failure_reasons,
            "passing trace report contains a comparison failure",
        )
    _validate_sha256(report.get("report_hash"), "report_hash")
    _require(report["report_hash"] == _calculate_report_hash(report), "report hash differs")


def _build_trace_comparison_from_parsed(
    trace_pair: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any],
    *,
    trace_pair_input_sha256: str,
    build_receipt_input_sha256: str,
    reference_build_receipt_input_sha256: str,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Derive one receipt and its auditable gate-neutral comparison report."""

    trace_pair_before = copy.deepcopy(trace_pair)
    build_receipt_before = copy.deepcopy(build_receipt)
    reference_build_receipt_before = copy.deepcopy(reference_build_receipt)
    normalized = _validate_input(
        trace_pair,
        build_receipt,
        reference_build_receipt,
    )
    _validate_sha256(trace_pair_input_sha256, "trace_pair_input_sha256")
    _validate_sha256(build_receipt_input_sha256, "build_receipt_input_sha256")
    _validate_sha256(
        reference_build_receipt_input_sha256,
        "reference_build_receipt_input_sha256",
    )
    baseline_encoded = encode_trace(normalized["baseline_events"])
    candidate_encoded = encode_trace(normalized["candidate_events"])
    baseline_digest = _sha256(baseline_encoded)
    candidate_digest = _sha256(candidate_encoded)
    ordered_equal = baseline_encoded == candidate_encoded
    result = "EQUIVALENT" if ordered_equal else "NOT_EQUIVALENT"
    receipt = build_startup_uart_compatibility_receipt(
        build_receipt,
        port=normalized["port"],
        reference_build_identity_receipt_hash=normalized[
            "reference_build_identity_receipt_hash"
        ],
        reference_build_capture_report_hash=normalized[
            "reference_build_capture_report_hash"
        ],
        reference_firmware_artifact_sha256=normalized[
            "reference_firmware_artifact_sha256"
        ],
        time_domain_receipt=normalized["time_domain_receipt"],
        timestamp_unit_ns=normalized["timestamp_unit_ns"],
        counter_width_bits=normalized["counter_width_bits"],
        init2_at=normalized["init2_at"],
        first_event_at=normalized["first_event_at"],
        baseline_effect_deadline=normalized["baseline_effect_deadline"],
        marker_ready_at=normalized["marker_ready_at"],
        handoff_complete_at=normalized["handoff_complete_at"],
        spool_capacity=normalized["spool_capacity"],
        peak_bytes=normalized["peak_bytes"],
        frame_and_error_digest=candidate_digest,
        result=result,
    )
    dimensions = _compare_dimensions(
        normalized["baseline_events"], normalized["candidate_events"]
    )
    failure_reasons = _derive_failure_reasons(
        ordered_equal, dimensions, receipt
    )
    try:
        validate_startup_uart_pass_status(receipt, build_receipt)
        pass_status = "PASS"
    except ReceiptContractError:
        pass_status = "FAIL"
    report: dict[str, Any] = {
        "schema_version": REPORT_SCHEMA_VERSION,
        "report_type": REPORT_TYPE,
        "status": STATUS,
        "tool_id": TOOL_ID,
        "tool_version": TOOL_VERSION,
        "tool_binary_sha256": MODULE_IMPORT_SOURCE_SHA256,
        "input_contract": INPUT_CONTRACT,
        "trace_pair_input_sha256": trace_pair_input_sha256,
        "build_receipt_input_sha256": build_receipt_input_sha256,
        "reference_build_receipt_input_sha256": (
            reference_build_receipt_input_sha256
        ),
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "reference_build_identity_receipt_hash": normalized[
            "reference_build_identity_receipt_hash"
        ],
        "reference_build_capture_report_hash": normalized[
            "reference_build_capture_report_hash"
        ],
        "reference_firmware_artifact_sha256": normalized[
            "reference_firmware_artifact_sha256"
        ],
        "test_configuration_hash": normalized["test_configuration_hash"],
        "port": normalized["port"],
        "trace_digest_schema": TRACE_DIGEST_SCHEMA,
        "trace_digest_algorithm": TRACE_DIGEST_ALGORITHM,
        "event_encoding": EVENT_ENCODING,
        "baseline_event_count": len(normalized["baseline_events"]),
        "candidate_event_count": len(normalized["candidate_events"]),
        "baseline_trace_digest": baseline_digest,
        "candidate_trace_digest": candidate_digest,
        "comparison_dimensions": dimensions,
        "ordered_event_stream_equal": ordered_equal,
        "pass_status": pass_status,
        "failure_reasons": failure_reasons,
        "startup_uart_compatibility_receipt": receipt,
        "generates_formal_evidence": False,
        "writes_authority": False,
        "changes_gate_state": False,
        "report_hash": "0" * 64,
    }
    report["report_hash"] = _calculate_report_hash(report)
    validate_trace_comparison_report(
        report,
        build_receipt,
        reference_build_receipt,
        reference_build_receipt_input_sha256,
    )
    _require(trace_pair == trace_pair_before, "trace pair input was mutated")
    _require(build_receipt == build_receipt_before, "build receipt input was mutated")
    _require(
        reference_build_receipt == reference_build_receipt_before,
        "reference build receipt input was mutated",
    )
    return receipt, report


def _validate_input_payload_size(payload: bytes, label: str) -> None:
    _require(type(payload) is bytes, f"{label} payload must be bytes")
    _validate_input_file_size(len(payload), label)


def _validate_input_file_size(size: int, label: str) -> None:
    _require(
        type(size) is int and 0 < size <= MAX_INPUT_FILE_BYTES,
        f"{label} file size is invalid",
    )


def build_trace_comparison_from_payloads(
    trace_pair_payload: bytes,
    build_receipt_payload: bytes,
    reference_build_receipt_payload: bytes,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Parse raw inputs, bind their hashes, and derive a receipt and report."""

    _validate_input_payload_size(trace_pair_payload, "trace pair")
    _validate_input_payload_size(build_receipt_payload, "build receipt")
    _validate_input_payload_size(
        reference_build_receipt_payload,
        "reference build receipt",
    )
    trace_pair = parse_strict_json_object(
        trace_pair_payload, "startup UART trace pair"
    )
    build_receipt = parse_strict_json_object(build_receipt_payload, "build receipt")
    reference_build_receipt = parse_strict_json_object(
        reference_build_receipt_payload,
        "reference build receipt",
    )
    return _build_trace_comparison_from_parsed(
        trace_pair,
        build_receipt,
        reference_build_receipt,
        trace_pair_input_sha256=_sha256(trace_pair_payload),
        build_receipt_input_sha256=_sha256(build_receipt_payload),
        reference_build_receipt_input_sha256=_sha256(
            reference_build_receipt_payload
        ),
    )


def _read_bounded_regular_file(path: Path, label: str) -> bytes:
    """Read one stable regular file without accepting an oversized payload."""

    resolved = path.resolve(strict=True)
    _require(resolved.is_file(), f"{label} path must be a regular file")
    with resolved.open("rb") as stream:
        before = os.fstat(stream.fileno())
        _require(stat.S_ISREG(before.st_mode), f"{label} path must be a regular file")
        _validate_input_file_size(before.st_size, label)
        payload = stream.read(MAX_INPUT_FILE_BYTES + 1)
        after = os.fstat(stream.fileno())
    _require(
        (before.st_dev, before.st_ino, before.st_size, before.st_mtime_ns)
        == (after.st_dev, after.st_ino, after.st_size, after.st_mtime_ns),
        f"{label} changed while being read",
    )
    _validate_input_payload_size(payload, label)
    _require(len(payload) == before.st_size, f"{label} read length differs")
    return payload


def _atomic_write_new(path: Path, payload: bytes) -> None:
    """Publish a complete new file without replacing an existing target."""

    _require(isinstance(path, Path), "output path must be pathlib.Path")
    _require(type(payload) is bytes, "output payload must be bytes")
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.new")
    descriptor: int | None = None
    created_temporary = False
    committed = False
    try:
        descriptor = os.open(
            temporary,
            os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, "O_BINARY", 0),
            0o600,
        )
        created_temporary = True
        with os.fdopen(descriptor, "wb") as stream:
            descriptor = None
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        try:
            os.link(temporary, path)
            committed = True
        except FileExistsError as exc:
            raise StartupUartTraceError(
                f"refusing to overwrite existing output: {path}"
            ) from exc
        except OSError as exc:
            raise StartupUartTraceError(
                f"atomic new-file publication failed: {path}: {exc}"
            ) from exc
    except FileExistsError as exc:
        raise StartupUartTraceError(
            f"temporary output already exists: {temporary}"
        ) from exc
    finally:
        if descriptor is not None:
            os.close(descriptor)
        if created_temporary:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass
            except OSError as exc:
                if not committed:
                    raise StartupUartTraceError(
                        f"temporary output cleanup failed: {temporary}"
                    ) from exc


def _synthetic_build_receipt() -> dict[str, Any]:
    receipt: dict[str, Any] = {
        "build_system": "CMake-Ninja",
        "build_configuration": "debug-Debug",
        "build_configuration_id": "N/A",
        "cpu2_build_variant": "debug",
        "cmake_build_type": "Debug",
        "resolved_defines": [
            {"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": "1"}
        ],
        "init2_branch": "RX_DMA_ENABLED",
        "toolchain_id": {
            "vendor": "synthetic",
            "name": "arm-none-eabi-gcc",
            "version": "synthetic-1",
            "executable_sha256": "1" * 64,
        },
        "source_hash": "2" * 64,
        "canonical_build_recipe_hash": "3" * 64,
        BUILD_IDENTITY_HASH_FIELD: "0" * 64,
    }
    receipt[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(
        receipt, BUILD_IDENTITY_HASH_FIELD
    )
    validate_build_identity_receipt(receipt)
    return receipt


def _synthetic_reference_build_receipt() -> dict[str, Any]:
    receipt = _synthetic_build_receipt()
    receipt["source_hash"] = "a" * 64
    receipt["canonical_build_recipe_hash"] = "b" * 64
    receipt[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(
        receipt,
        BUILD_IDENTITY_HASH_FIELD,
    )
    validate_build_identity_receipt(receipt)
    return receipt


def _event(
    sequence: int,
    offset_from_init2: int,
    direction: str,
    event_kind: str,
    data_hex: str,
) -> dict[str, Any]:
    return {
        "sequence": str(sequence),
        "offset_from_init2": str(offset_from_init2),
        "direction": direction,
        "event_kind": event_kind,
        "payload_or_error_hex": data_hex,
    }


def _synthetic_trace_pair(
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any],
) -> dict[str, Any]:
    events = [
        _event(0, 10, "RX", "BYTES", "010203"),
        _event(1, 20, "RX", "FRAME_BOUNDARY", ""),
        _event(2, 30, "RX", "ERROR", "4f5245"),
        _event(3, 40, "TX", "DIRECTION_CHANGE", ""),
        _event(4, 50, "INTERNAL", "STATE_UPDATE", "5245414459"),
        _event(5, 60, "TX", "RESPONSE", "8100"),
        _event(6, 70, "INTERNAL", "RETRY", "31"),
        _event(7, 80, "INTERNAL", "TIMEOUT", "544f"),
    ]
    return {
        "schema_version": INPUT_SCHEMA_VERSION,
        "contract": INPUT_CONTRACT,
        "port": "UART5",
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "reference_build_identity_receipt_hash": reference_build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "reference_build_capture_report_hash": "5" * 64,
        "reference_firmware_artifact_sha256": "6" * 64,
        "test_configuration_hash": "4" * 64,
        "time_domain_receipt": "synthetic-monotonic-domain",
        "timestamp_unit_ns": 1000,
        "counter_width_bits": 64,
        "init2_at": "100",
        "baseline_effect_deadline": "300",
        "marker_ready_at": "150",
        "handoff_complete_at": "250",
        "spool_capacity": 16,
        "baseline_events": copy.deepcopy(events),
        "candidate_events": copy.deepcopy(events),
        "candidate_spool_samples": [
            {"sequence": "0", "occupancy_bytes": 3},
            {"sequence": "1", "occupancy_bytes": 3},
            {"sequence": "2", "occupancy_bytes": 8},
            {"sequence": "3", "occupancy_bytes": 10},
            {"sequence": "4", "occupancy_bytes": 10},
            {"sequence": "5", "occupancy_bytes": 10},
            {"sequence": "6", "occupancy_bytes": 10},
            {"sequence": "7", "occupancy_bytes": 10},
        ],
    }


def _expect_reject(label: str, operation: Callable[[], Any]) -> None:
    try:
        operation()
    except (StartupUartTraceError, ReceiptContractError):
        return
    raise StartupUartTraceError(f"negative mutation was accepted: {label}")


def _build_for_test(
    trace_pair: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any] | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    if reference_build_receipt is None:
        reference_build_receipt = _synthetic_reference_build_receipt()
    return build_trace_comparison_from_payloads(
        _canonical_json_bytes(trace_pair),
        canonical_receipt_json_bytes(build_receipt),
        canonical_receipt_json_bytes(reference_build_receipt),
    )


def run_self_test(work_root: Path) -> dict[str, Any]:
    build_receipt = _synthetic_build_receipt()
    reference_build_receipt = _synthetic_reference_build_receipt()
    trace_pair = _synthetic_trace_pair(build_receipt, reference_build_receipt)
    known_answer = encode_trace([_event(0, 0, "RX", "BYTES", "0102")])
    _require(
        known_answer.hex() == KNOWN_ANSWER_TRACE_HEX
        and _sha256(known_answer) == KNOWN_ANSWER_TRACE_SHA256,
        "uart_trace_digest_known_answer",
    )
    encoded_a = encode_trace(trace_pair["baseline_events"])
    encoded_b = encode_trace(copy.deepcopy(trace_pair["baseline_events"]))
    _require(encoded_a == encoded_b, "deterministic_trace_encoding")
    trace_before = copy.deepcopy(trace_pair)
    build_before = copy.deepcopy(build_receipt)
    reference_build_before = copy.deepcopy(reference_build_receipt)
    receipt, report = _build_for_test(
        trace_pair,
        build_receipt,
        reference_build_receipt,
    )
    validate_startup_uart_receipt(receipt, build_receipt)
    _require(
        receipt["result"] == "EQUIVALENT",
        "equivalent_pair_builds_valid_receipt",
    )
    validate_startup_uart_pass_status(receipt, build_receipt)
    _require(report["pass_status"] == "PASS", "equivalent_pair_pass_status")

    changed = copy.deepcopy(trace_pair)
    changed["candidate_events"][0]["payload_or_error_hex"] = "010204"
    changed_receipt, changed_report = _build_for_test(changed, build_receipt)
    _require(
        changed_receipt["result"] == "NOT_EQUIVALENT"
        and changed_report["pass_status"] == "FAIL",
        "non_equivalent_pair_recorded",
    )
    late = copy.deepcopy(trace_pair)
    late["handoff_complete_at"] = "350"
    late["baseline_effect_deadline"] = "300"
    late["marker_ready_at"] = "200"
    _, late_report = _build_for_test(late, build_receipt)
    _require(
        late_report["pass_status"] == "FAIL",
        "late_handoff_recorded_as_failed_pass_status",
    )
    zero = copy.deepcopy(trace_pair)
    for sample in zero["candidate_spool_samples"]:
        sample["occupancy_bytes"] = 0
    _, zero_report = _build_for_test(zero, build_receipt)
    _require(
        zero_report["pass_status"] == "FAIL",
        "zero_peak_recorded_as_failed_pass_status",
    )
    overflow = copy.deepcopy(trace_pair)
    overflow["spool_capacity"] = 9
    _, overflow_report = _build_for_test(overflow, build_receipt)
    _require(
        overflow_report["pass_status"] == "FAIL",
        "spool_overflow_recorded_as_failed_pass_status",
    )
    _require(
        tuple(report["comparison_dimensions"])
        == tuple(
            sorted((*[name for name, _ in DIMENSION_KINDS], "directions", "timing"))
        ),
        "comparison_dimensions_complete",
    )

    dimension_by_event = {
        0: "bytes",
        1: "frame_boundaries",
        2: "errors",
        3: "directions",
        4: "state_updates",
        5: "responses",
        6: "retries",
        7: "timeouts",
    }
    for event_index, dimension in dimension_by_event.items():
        dimension_mutation = copy.deepcopy(trace_pair)
        event = dimension_mutation["candidate_events"][event_index]
        if event["payload_or_error_hex"]:
            event["payload_or_error_hex"] += "00"
        else:
            event["direction"] = "TX" if event["direction"] == "RX" else "RX"
        dimension_receipt, dimension_report = _build_for_test(
            dimension_mutation, build_receipt
        )
        _require(
            dimension_receipt["result"] == "NOT_EQUIVALENT"
            and dimension_report["comparison_dimensions"][dimension] is False,
            "all_event_dimensions_detect_mutation",
        )
    timing_mutation = copy.deepcopy(trace_pair)
    timing_mutation["candidate_events"][5]["offset_from_init2"] = "61"
    timing_receipt, timing_report = _build_for_test(timing_mutation, build_receipt)
    _require(
        timing_receipt["result"] == "NOT_EQUIVALENT"
        and timing_report["comparison_dimensions"]["timing"] is False,
        "event_timing_mutation_detected",
    )
    _require(
        receipt["frame_and_error_digest"] == report["candidate_trace_digest"],
        "candidate_digest_bound_to_receipt",
    )
    reference_build_payload = canonical_receipt_json_bytes(
        reference_build_receipt
    )
    _require(
        report["reference_build_receipt_input_sha256"]
        == _sha256(reference_build_payload)
        and all(
            receipt[field] == report[field] == trace_pair[field]
            for field in STARTUP_UART_REFERENCE_HASH_FIELDS
        ),
        "reference_build_provenance_bound",
    )
    _require(
        trace_pair == trace_before
        and build_receipt == build_before
        and reference_build_receipt == reference_build_before,
        "caller_inputs_not_mutated",
    )
    _, repeated_report = _build_for_test(trace_pair, build_receipt)
    _require(report == repeated_report, "deterministic_report")

    try:
        duplicate = parse_strict_json_object(b'{"schema_version":1,"schema_version":1}')
    except ReceiptContractError:
        duplicate = None
    _require(duplicate is None, "reject_duplicate_json_key")
    mutation = copy.deepcopy(trace_pair)
    mutation["schema_version"] = True
    _expect_reject(
        "reject_boolean_schema_version",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["schema_version"] = 1
    _expect_reject(
        "reject_legacy_input_schema_version",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["unexpected"] = 1
    _expect_reject(
        "reject_unknown_input_field", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    del mutation["port"]
    _expect_reject(
        "reject_missing_input_field", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["contract"] = "OTHER"
    _expect_reject(
        "reject_wrong_input_contract", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["build_identity_receipt_hash"] = "7" * 64
    _expect_reject(
        "reject_cross_identity_input", lambda: _build_for_test(mutation, build_receipt)
    )
    cross_axis_reference = copy.deepcopy(reference_build_receipt)
    cross_axis_reference["build_configuration"] = "release-Debug"
    cross_axis_reference["cpu2_build_variant"] = "release"
    cross_axis_reference[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(
        cross_axis_reference,
        BUILD_IDENTITY_HASH_FIELD,
    )
    _expect_reject(
        "reject_cross_axis_reference_build",
        lambda: _build_for_test(
            trace_pair,
            build_receipt,
            cross_axis_reference,
        ),
    )
    mismatched_init2_reference = copy.deepcopy(reference_build_receipt)
    mismatched_init2_reference["resolved_defines"][0]["value"] = "0"
    mismatched_init2_reference["init2_branch"] = "IDLE_DMA_NVIC_DISABLED"
    mismatched_init2_reference[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(
        mismatched_init2_reference,
        BUILD_IDENTITY_HASH_FIELD,
    )
    _expect_reject(
        "reject_reference_init2_branch_mismatch",
        lambda: _build_for_test(
            trace_pair,
            build_receipt,
            mismatched_init2_reference,
        ),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["reference_build_identity_receipt_hash"] = "7" * 64
    _expect_reject(
        "reject_reference_build_identity_hash_mismatch",
        lambda: _build_for_test(
            mutation,
            build_receipt,
            reference_build_receipt,
        ),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["reference_build_capture_report_hash"] = "invalid"
    _expect_reject(
        "reject_invalid_reference_capture_report_hash",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["reference_firmware_artifact_sha256"] = "invalid"
    _expect_reject(
        "reject_invalid_reference_firmware_artifact_hash",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["port"] = "UART3"
    _expect_reject("reject_invalid_port", lambda: _build_for_test(mutation, build_receipt))
    mutation = copy.deepcopy(trace_pair)
    mutation["test_configuration_hash"] = "ABC"
    _expect_reject(
        "reject_invalid_test_configuration_hash",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["init2_at"] = "0100"
    _expect_reject(
        "reject_noncanonical_uint64_time",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["counter_width_bits"] = 32
    _expect_reject(
        "reject_narrow_counter", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"] = []
    mutation["candidate_spool_samples"] = []
    _expect_reject("reject_empty_trace", lambda: _build_for_test(mutation, build_receipt))
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["sequence"] = "00"
    _expect_reject(
        "reject_noncanonical_sequence", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][1]["sequence"] = "2"
    _expect_reject(
        "reject_nonconsecutive_sequence", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["offset_from_init2"] = "010"
    _expect_reject(
        "reject_noncanonical_event_offset",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][1]["offset_from_init2"] = "5"
    _expect_reject(
        "reject_nonmonotonic_event_offset",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["baseline_events"][-1]["offset_from_init2"] = str(UINT64_MAX)
    _expect_reject(
        "reject_baseline_event_time_overflow",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][-1]["offset_from_init2"] = str(UINT64_MAX)
    _expect_reject(
        "reject_candidate_event_time_overflow",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["direction"] = "BOTH"
    _expect_reject(
        "reject_invalid_direction", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["direction"] = []
    _expect_reject(
        "reject_non_text_direction", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["event_kind"] = "PACKET"
    _expect_reject(
        "reject_invalid_event_kind", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["payload_or_error_hex"] = "AA"
    _expect_reject(
        "reject_uppercase_payload_hex", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][0]["payload_or_error_hex"] = "a"
    _expect_reject(
        "reject_odd_payload_hex", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_events"][1]["payload_or_error_hex"] = "00"
    _expect_reject(
        "reject_event_payload_rule", lambda: _build_for_test(mutation, build_receipt)
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_spool_samples"] = mutation["candidate_spool_samples"][:-1]
    _expect_reject(
        "reject_spool_sample_count_mismatch",
        lambda: _build_for_test(mutation, build_receipt),
    )
    mutation = copy.deepcopy(trace_pair)
    mutation["candidate_spool_samples"][1]["sequence"] = "2"
    _expect_reject(
        "reject_spool_sample_sequence_mismatch",
        lambda: _build_for_test(mutation, build_receipt),
    )
    _expect_reject(
        "reject_total_trace_payload_limit",
        lambda: _validate_total_event_data_bytes(
            MAX_TOTAL_EVENT_DATA_BYTES + 1, "synthetic trace"
        ),
    )
    _expect_reject(
        "reject_encoded_trace_size_limit",
        lambda: _validate_encoded_trace_size(MAX_ENCODED_TRACE_BYTES + 1),
    )
    _expect_reject(
        "reject_input_file_size_limit",
        lambda: _validate_input_file_size(MAX_INPUT_FILE_BYTES + 1, "synthetic input"),
    )

    def validate_report_for_test(value: Mapping[str, Any]) -> None:
        validate_trace_comparison_report(
            value,
            build_receipt,
            reference_build_receipt,
            _sha256(reference_build_payload),
        )

    report_mutation = copy.deepcopy(report)
    report_mutation["schema_version"] = True
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_boolean_report_schema_version",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["schema_version"] = 1
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_legacy_report_schema_version",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["reference_build_receipt_input_sha256"] = "f" * 64
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_reference_build_input_hash_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["reference_build_identity_receipt_hash"] = "f" * 64
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_reference_build_identity_hash_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["reference_build_capture_report_hash"] = "f" * 64
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_reference_capture_hash_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["reference_firmware_artifact_sha256"] = "f" * 64
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_reference_firmware_hash_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["baseline_trace_digest"] = "f" * 64
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_digest_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["baseline_event_count"] += 1
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_count_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["comparison_dimensions"]["bytes"] = False
    report_mutation["failure_reasons"] = ["bytes_differ"]
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_report_dimension_contradiction",
        lambda: validate_report_for_test(report_mutation),
    )
    report_mutation = copy.deepcopy(report)
    report_mutation["pass_status"] = []
    report_mutation["report_hash"] = _calculate_report_hash(report_mutation)
    _expect_reject(
        "reject_non_text_report_pass_status",
        lambda: validate_report_for_test(report_mutation),
    )

    build_input = work_root / "real-mode" / "build-receipt.json"
    reference_build_input = work_root / "real-mode" / "reference-build-receipt.json"
    trace_input = work_root / "real-mode" / "trace-pair.json"
    atomic_output = work_root / "real-mode" / "comparison-report.json"
    build_payload = canonical_receipt_json_bytes(build_receipt) + b"\n"
    reference_build_file_payload = reference_build_payload + b"\n"
    trace_payload = _canonical_json_bytes(trace_pair) + b"\n"
    _atomic_write_new(build_input, build_payload)
    _atomic_write_new(reference_build_input, reference_build_file_payload)
    _atomic_write_new(trace_input, trace_payload)
    round_trip_receipt, round_trip_report = build_trace_comparison_from_payloads(
        _read_bounded_regular_file(trace_input, "synthetic trace pair"),
        _read_bounded_regular_file(build_input, "synthetic build receipt"),
        _read_bounded_regular_file(
            reference_build_input,
            "synthetic reference build receipt",
        ),
    )
    _atomic_write_new(
        atomic_output, _canonical_json_bytes(round_trip_report) + b"\n"
    )
    parsed_report = parse_strict_json_object(
        _read_bounded_regular_file(atomic_output, "synthetic comparison report"),
        "synthetic comparison report",
    )
    validate_trace_comparison_report(
        parsed_report,
        build_receipt,
        reference_build_receipt,
        _sha256(reference_build_file_payload),
    )
    _require(
        parsed_report == round_trip_report
        and round_trip_receipt
        == parsed_report["startup_uart_compatibility_receipt"],
        "real_mode_file_round_trip",
    )
    _require(
        atomic_output.read_bytes()
        == _canonical_json_bytes(round_trip_report) + b"\n",
        "atomic_new_publish",
    )
    _expect_reject(
        "reject_existing_output_overwrite",
        lambda: _atomic_write_new(atomic_output, b"changed\n"),
    )

    _require(set(POSITIVE_CHECKS) == {
        "uart_trace_digest_known_answer",
        "deterministic_trace_encoding",
        "equivalent_pair_builds_valid_receipt",
        "equivalent_pair_pass_status",
        "non_equivalent_pair_recorded",
        "late_handoff_recorded_as_failed_pass_status",
        "zero_peak_recorded_as_failed_pass_status",
        "spool_overflow_recorded_as_failed_pass_status",
        "comparison_dimensions_complete",
        "all_event_dimensions_detect_mutation",
        "event_timing_mutation_detected",
        "candidate_digest_bound_to_receipt",
        "reference_build_provenance_bound",
        "caller_inputs_not_mutated",
        "deterministic_report",
        "real_mode_file_round_trip",
        "atomic_new_publish",
    }, "positive self-test declaration differs")

    return {
        "summarySchemaVersion": SUMMARY_SCHEMA_VERSION,
        "toolId": TOOL_ID,
        "toolVersion": TOOL_VERSION,
        "toolPath": TOOL_REPOSITORY_PATH,
        "toolBinarySha256": MODULE_IMPORT_SOURCE_SHA256,
        "mode": SELF_TEST_MODE,
        "status": SELF_TEST_STATUS,
        "inputContract": INPUT_CONTRACT,
        "inputSchemaVersion": INPUT_SCHEMA_VERSION,
        "reportSchemaVersion": REPORT_SCHEMA_VERSION,
        "traceDigestSchema": TRACE_DIGEST_SCHEMA,
        "traceDigestAlgorithm": TRACE_DIGEST_ALGORITHM,
        "eventEncoding": EVENT_ENCODING,
        "eventDirections": sorted(DIRECTIONS),
        "eventKinds": list(EVENT_KINDS),
        "positiveChecks": list(POSITIVE_CHECKS),
        "positiveCheckCount": len(POSITIVE_CHECKS),
        "negativeMutations": list(NEGATIVE_MUTATIONS),
        "negativeMutationCount": len(NEGATIVE_MUTATIONS),
        "consumesProductArtifacts": False,
        "consumesTargetTrace": False,
        "generatesFormalEvidence": False,
        "generatesFormalReceiptSet": False,
        "writesAuthority": False,
        "changesGateState": False,
    }


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    parser.add_argument("--self-test-root", type=Path)
    parser.add_argument("--build-receipt", type=Path)
    parser.add_argument("--reference-build-receipt", type=Path)
    parser.add_argument("--trace-pair", type=Path)
    parser.add_argument("--output", type=Path)
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        _require(args.summary_json, "--self-test requires --summary-json")
        _require(args.self_test_root is not None, "--self-test requires --self-test-root")
        summary = run_self_test(args.self_test_root.resolve(strict=False))
        print(_canonical_json_bytes(summary).decode("utf-8"))
        return 0
    _require(args.summary_json, "real mode requires --summary-json")
    _require(args.build_receipt is not None, "--build-receipt is required")
    _require(
        args.reference_build_receipt is not None,
        "--reference-build-receipt is required",
    )
    _require(args.trace_pair is not None, "--trace-pair is required")
    _require(args.output is not None, "--output is required")
    output = args.output.resolve(strict=False)
    _require(not output.exists(), "comparison report output already exists")
    build_payload = _read_bounded_regular_file(
        args.build_receipt.resolve(strict=True), "build receipt"
    )
    reference_build_payload = _read_bounded_regular_file(
        args.reference_build_receipt.resolve(strict=True),
        "reference build receipt",
    )
    trace_payload = _read_bounded_regular_file(
        args.trace_pair.resolve(strict=True), "startup UART trace pair"
    )
    receipt, report = build_trace_comparison_from_payloads(
        trace_payload,
        build_payload,
        reference_build_payload,
    )
    _atomic_write_new(output, _canonical_json_bytes(report) + b"\n")
    summary = {
        "summarySchemaVersion": SUMMARY_SCHEMA_VERSION,
        "toolId": TOOL_ID,
        "toolVersion": TOOL_VERSION,
        "mode": MODE,
        "status": STATUS,
        "port": receipt["port"],
        "buildIdentityReceiptHash": receipt[BUILD_IDENTITY_HASH_FIELD],
        "referenceBuildIdentityReceiptHash": receipt[
            "reference_build_identity_receipt_hash"
        ],
        "receiptHash": receipt[STARTUP_UART_RECEIPT_HASH_FIELD],
        "reportHash": report["report_hash"],
        "passStatus": report["pass_status"],
        "generatesFormalEvidence": False,
        "generatesFormalReceiptSet": False,
        "writesAuthority": False,
        "changesGateState": False,
    }
    print(_canonical_json_bytes(summary).decode("utf-8"))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, StartupUartTraceError, ReceiptContractError) as exc:
        print(f"STARTUP_UART_TRACE_RECEIPT_ERROR={exc}", file=sys.stderr)
        raise SystemExit(1)
