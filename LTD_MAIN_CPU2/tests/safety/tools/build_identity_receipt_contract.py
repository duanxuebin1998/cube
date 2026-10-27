#!/usr/bin/env python3
"""Validate the host-only A0 evidence receipt contracts and references."""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import re
import sys
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from typing import Any


SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")
DEFINE_NAME_PATTERN = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
UINT64_DECIMAL_PATTERN = re.compile(r"0|[1-9][0-9]*")
UINT64_MAX = (1 << 64) - 1
JCS_SAFE_INTEGER_MAX = (1 << 53) - 1

BUILD_IDENTITY_FIELDS = frozenset(
    {
        "build_system",
        "build_configuration",
        "build_configuration_id",
        "cpu2_build_variant",
        "cmake_build_type",
        "resolved_defines",
        "init2_branch",
        "toolchain_id",
        "source_hash",
        "canonical_build_recipe_hash",
        "build_identity_receipt_hash",
    }
)
BUILD_IDENTITY_HASH_FIELD = "build_identity_receipt_hash"
IDENTITY_SELECTOR_FIELDS = frozenset(
    {
        "build_system",
        "build_configuration_id",
        "cpu2_build_variant",
        "cmake_build_type",
        "build_identity_receipt_hash",
    }
)
FROZEN_EVIDENCE_COVERAGE_FIELDS = frozenset(
    {
        "evidence_id",
        "batch",
        "gate",
        "evidence_kind",
        "requirements",
        "test_configuration_path",
        "test_configuration_hash",
    }
)
DECISION20_APPROVAL_BINDING_FIELDS = frozenset(
    {
        "schema_version",
        "decision_id",
        "status",
        "approved_identity_selectors",
        "frozen_evidence_coverage",
        "decision20_approval_binding_hash",
    }
)
DECISION20_APPROVAL_BINDING_HASH_FIELD = (
    "decision20_approval_binding_hash"
)
DECISION20_APPROVAL_BINDING_SCHEMA_VERSION = 3
PLANNED_IDENTITY_SET_FIELDS = frozenset(
    {
        "schema_version",
        "sorted_build_identity_receipt_hashes",
        "planned_build_identity_set_hash",
    }
)
PLANNED_IDENTITY_SET_HASH_FIELD = "planned_build_identity_set_hash"
STARTUP_UART_RECEIPT_FIELDS = frozenset(
    {
        "schema_version",
        "port",
        "build_identity_receipt_hash",
        "reference_build_identity_receipt_hash",
        "reference_build_capture_report_hash",
        "reference_firmware_artifact_sha256",
        "build_system",
        "build_configuration",
        "build_configuration_id",
        "cpu2_build_variant",
        "cmake_build_type",
        "resolved_cpu2_usart1_command_rx_enabled",
        "init2_branch",
        "toolchain_id",
        "source_hash",
        "canonical_build_recipe_hash",
        "time_domain_receipt",
        "timestamp_unit_ns",
        "counter_width_bits",
        "init2_at",
        "first_event_at",
        "baseline_effect_deadline",
        "marker_ready_at",
        "handoff_complete_at",
        "spool_capacity",
        "peak_bytes",
        "trace_digest_schema",
        "trace_digest_algorithm",
        "frame_and_error_digest",
        "result",
        "startup_uart_compatibility_receipt_hash",
    }
)
STARTUP_UART_RECEIPT_HASH_FIELD = (
    "startup_uart_compatibility_receipt_hash"
)
STARTUP_UART_RECEIPT_SCHEMA_VERSION = 2
STARTUP_UART_REFERENCE_HASH_FIELDS = (
    "reference_build_identity_receipt_hash",
    "reference_build_capture_report_hash",
    "reference_firmware_artifact_sha256",
)
STARTUP_UART_SET_FIELDS = frozenset(
    {
        "schema_version",
        "build_identity_receipt_hash",
        *STARTUP_UART_REFERENCE_HASH_FIELDS,
        "sorted_startup_uart_compatibility_receipt_hashes",
        "startup_uart_compatibility_set_hash",
    }
)
STARTUP_UART_SET_HASH_FIELD = "startup_uart_compatibility_set_hash"
STARTUP_UART_SET_SCHEMA_VERSION = 2
TEST_EVIDENCE_INDEX_FIELDS = frozenset(
    {
        "schema_version",
        "build_identity_receipt_hash",
        "planned_build_identity_set_hash",
        "sorted_evidence_entries",
        "test_evidence_index_hash",
    }
)
TEST_EVIDENCE_INDEX_HASH_FIELD = "test_evidence_index_hash"
TEST_EVIDENCE_INDEX_SCHEMA_VERSION = 2
TEST_EVIDENCE_ENTRY_FIELDS = frozenset(
    {
        "evidence_id",
        "batch",
        "gate",
        "evidence_kind",
        "result",
        "artifact_paths_and_sha256",
        "requirements",
        "test_configuration_path",
        "test_configuration_hash",
    }
)
ARTIFACT_ENTRY_FIELDS = frozenset({"path", "sha256"})
BUILD_ARTIFACT_RECEIPT_FIELDS = frozenset(
    {
        "build_identity_receipt_hash",
        "planned_build_identity_set_hash",
        "elf_sha256",
        "map_sha256",
        "hex_or_bin_sha256",
        "build_log_sha256",
        "async_manifest_hash",
        "build_capture_report_hash",
        "startup_uart_compatibility_set_hash",
        "test_evidence_index_hash",
        "artifact_receipt_hash",
    }
)
BUILD_ARTIFACT_RECEIPT_HASH_FIELD = "artifact_receipt_hash"
POST_SEAL_EVIDENCE_BINDING_FIELDS = frozenset(
    {
        "schema_version",
        "decision20_approval_binding_hash",
        "build_identity_receipt_hash",
        "planned_build_identity_set_hash",
        "test_evidence_index_hash",
        "artifact_receipt_hash",
        "sorted_evidence_ids",
        "post_seal_evidence_binding_hash",
    }
)
POST_SEAL_EVIDENCE_BINDING_HASH_FIELD = (
    "post_seal_evidence_binding_hash"
)
PLANNED_ARTIFACT_PACKAGE_FIELDS = frozenset(
    {
        "build_receipt",
        "uart_receipts",
        "uart_set",
        "evidence_index",
        "artifact_receipt",
        "post_seal_binding",
    }
)
EVIDENCE_PACKAGE_DOCUMENT_FIELDS = frozenset(
    {
        "decision20_approval_binding_hash",
        "planned_identity_set",
        "packages",
    }
)

TOOLCHAIN_ID_FIELDS = frozenset(
    {"vendor", "name", "version", "executable_sha256"}
)
RESOLVED_DEFINE_FIELDS = frozenset({"name", "value"})
BUILD_SYSTEMS = frozenset({"CMake-Ninja", "STM32CubeIDE"})
DECISION20_ID = "decision_20"
DECISION20_STATUSES = frozenset({"open_not_approved", "approved"})
INIT2_BRANCHES = frozenset(
    {"RX_DMA_ENABLED", "IDLE_DMA_NVIC_DISABLED"}
)
UART_PORT_ORDER = ("UART4", "UART5", "USART1", "USART2")
EVIDENCE_RESULTS = frozenset({"passed", "failed", "skipped", "N/A"})
UART_RESULTS = frozenset({"EQUIVALENT", "NOT_EQUIVALENT"})
VALIDATED_CONTRACTS = (
    "BUILD_IDENTITY_RECEIPT",
    "DECISION20_APPROVAL_BINDING",
    "PLANNED_BUILD_IDENTITY_SET",
    "STARTUP_UART_COMPATIBILITY_RECEIPT",
    "STARTUP_UART_COMPATIBILITY_SET",
    "TEST_EVIDENCE_INDEX",
    "BUILD_ARTIFACT_RECEIPT",
    "POST_SEAL_EVIDENCE_BINDING",
)
CANONICALIZATION_SCOPE = (
    "rfc8785_jcs_ascii_key_safe_integer_text_and_uint64_decimal_time_subset"
)


class ReceiptContractError(ValueError):
    """Raised when a receipt violates its frozen host-only contract."""


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ReceiptContractError(message)


def _require_exact_fields(
    value: Mapping[str, Any], expected: frozenset[str], label: str
) -> None:
    _require(
        all(type(key) is str for key in value),
        f"{label} keys must be text",
    )
    actual = frozenset(value)
    _require(
        actual == expected,
        f"{label} fields differ: missing={sorted(expected - actual)}, "
        f"unexpected={sorted(actual - expected, key=repr)}",
    )


def _validate_text(value: Any, label: str, *, allow_na: bool = True) -> str:
    _require(type(value) is str and value != "", f"{label} must be text")
    if not allow_na:
        _require(value != "N/A", f"{label} must not be N/A")
    _require(
        all(
            (ord(character) >= 0x20)
            and not (0x7F <= ord(character) <= 0x9F)
            for character in value),
        f"{label} must not contain control characters",
    )
    try:
        value.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise ReceiptContractError(f"{label} is not valid UTF-8 text") from exc
    return value


def _validate_sha256(value: Any, label: str, *, allow_na: bool = False) -> str:
    if allow_na and value == "N/A":
        return value
    _require(
        type(value) is str and SHA256_PATTERN.fullmatch(value) is not None,
        f"{label} must be lowercase SHA-256 hex",
    )
    return value


def _validate_uint(
    value: Any, label: str, maximum: int = JCS_SAFE_INTEGER_MAX
) -> int:
    _require(
        type(value) is int and 0 <= value <= maximum,
        f"{label} must be an unsigned integer",
    )
    return value


def _validate_uint64_decimal(value: Any, label: str) -> int:
    _require(
        type(value) is str and UINT64_DECIMAL_PATTERN.fullmatch(value) is not None,
        f"{label} must be a canonical unsigned decimal string",
    )
    _require(len(value) <= len(str(UINT64_MAX)), f"{label} exceeds uint64")
    parsed = int(value, 10)
    _require(parsed <= UINT64_MAX, f"{label} exceeds uint64")
    return parsed


def _validate_schema_version(
    value: Any,
    label: str,
    expected: int = 1,
) -> None:
    _require(
        type(value) is int and value == expected,
        f"{label} must be {expected}",
    )


def canonical_json_bytes(value: Any) -> bytes:
    """Return JCS bytes for the integer-and-text subset used by A0 receipts.

    Receipt object keys are frozen ASCII identifiers and this schema permits
    only strings and exactly represented integers. Uint64 time samples use
    canonical decimal strings. For that restricted I-JSON subset, sorted
    compact JSON with UTF-8 string emission is RFC 8785 canonical JSON.
    """

    def validate(node: Any, path: str) -> None:
        if type(node) in (int, str):
            if type(node) is int:
                _require(
                    -JCS_SAFE_INTEGER_MAX <= node <= JCS_SAFE_INTEGER_MAX,
                    f"{path} integer exceeds the JCS exact range",
                )
            if type(node) is str:
                try:
                    node.encode("utf-8", errors="strict")
                except UnicodeEncodeError as exc:
                    raise ReceiptContractError(
                        f"{path} is not valid UTF-8 text"
                    ) from exc
            return
        if isinstance(node, list):
            for index, item in enumerate(node):
                validate(item, f"{path}[{index}]")
            return
        if isinstance(node, dict):
            for key, item in node.items():
                _require(
                    type(key) is str and key.isascii(),
                    f"{path} keys must be ASCII text",
                )
                validate(item, f"{path}.{key}")
            return
        raise ReceiptContractError(
            f"{path} contains an unsupported JSON value: {type(node).__name__}"
        )

    validate(value, "receipt")
    encoded = json.dumps(
        value,
        ensure_ascii=False,
        allow_nan=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8", errors="strict")
    return encoded


def calculate_receipt_hash(
    receipt: Mapping[str, Any], hash_field: str
) -> str:
    """Calculate a receipt hash after excluding its self-hash field."""

    _require(hash_field in receipt, f"receipt lacks {hash_field}")
    payload = {key: value for key, value in receipt.items() if key != hash_field}
    return hashlib.sha256(canonical_json_bytes(payload)).hexdigest()


def _validate_hash_matches(
    receipt: Mapping[str, Any], hash_field: str, label: str
) -> None:
    recorded = _validate_sha256(receipt.get(hash_field), hash_field)
    expected = calculate_receipt_hash(receipt, hash_field)
    _require(recorded == expected, f"{label} self-hash mismatch")


def _validate_toolchain_id(value: Any) -> None:
    _require(isinstance(value, dict), "toolchain_id must be an object")
    _require_exact_fields(value, TOOLCHAIN_ID_FIELDS, "toolchain_id")
    _validate_text(value["vendor"], "toolchain_id.vendor", allow_na=False)
    _validate_text(value["name"], "toolchain_id.name", allow_na=False)
    _validate_text(value["version"], "toolchain_id.version", allow_na=False)
    _validate_sha256(
        value["executable_sha256"], "toolchain_id.executable_sha256"
    )


def _validate_resolved_defines(value: Any) -> dict[str, str]:
    _require(
        isinstance(value, list) and len(value) > 0,
        "resolved_defines must be a non-empty array",
    )
    names: list[str] = []
    result: dict[str, str] = {}
    for index, item in enumerate(value):
        _require(isinstance(item, dict), f"resolved_defines[{index}] invalid")
        _require_exact_fields(
            item, RESOLVED_DEFINE_FIELDS, f"resolved_defines[{index}]"
        )
        name = _validate_text(item["name"], f"resolved_defines[{index}].name")
        _require(
            DEFINE_NAME_PATTERN.fullmatch(name) is not None,
            f"resolved_defines[{index}].name is not a C identifier",
        )
        value_text = item["value"]
        _require(
            type(value_text) is str,
            f"resolved_defines[{index}].value must be text",
        )
        _require(
            all(
                (ord(character) >= 0x20)
                and not (0x7F <= ord(character) <= 0x9F)
                for character in value_text
            ),
            f"resolved_defines[{index}].value contains control characters",
        )
        try:
            value_text.encode("utf-8", errors="strict")
        except UnicodeEncodeError as exc:
            raise ReceiptContractError(
                f"resolved_defines[{index}].value is not valid UTF-8 text"
            ) from exc
        names.append(name)
        result[name] = value_text
    _require(names == sorted(names), "resolved_defines must be sorted by name")
    _require(len(names) == len(set(names)), "resolved_defines must be unique")
    return result


def validate_build_identity_receipt(receipt: Mapping[str, Any]) -> None:
    """Validate one BUILD_IDENTITY_RECEIPT without approving it."""

    _require(isinstance(receipt, dict), "build identity receipt must be an object")
    _require_exact_fields(receipt, BUILD_IDENTITY_FIELDS, "build identity receipt")
    build_system = _validate_text(
        receipt["build_system"], "build_system", allow_na=False
    )
    _require(build_system in BUILD_SYSTEMS, "build_system is not supported")
    _validate_text(
        receipt["build_configuration"],
        "build_configuration",
        allow_na=False,
    )
    configuration_id = _validate_text(
        receipt["build_configuration_id"], "build_configuration_id"
    )
    variant = _validate_text(receipt["cpu2_build_variant"], "cpu2_build_variant")
    cmake_type = _validate_text(receipt["cmake_build_type"], "cmake_build_type")
    if build_system == "CMake-Ninja":
        _require(configuration_id == "N/A", "CMake configuration ID must be N/A")
        _require(variant in {"debug", "release"}, "CMake variant is invalid")
        _require(cmake_type in {"Debug", "Release"}, "CMake build type is invalid")
    else:
        _require(configuration_id != "N/A", "CubeIDE configuration ID is required")
        _require(variant == "N/A", "CubeIDE CPU2 build variant must be N/A")
        _require(cmake_type == "N/A", "CubeIDE CMake build type must be N/A")
    defines = _validate_resolved_defines(receipt["resolved_defines"])
    _require(
        defines.get("CPU2_USART1_COMMAND_RX_ENABLED") in {"0", "1"},
        "resolved USART1 command RX define is required",
    )
    init2_branch = _validate_text(
        receipt["init2_branch"], "init2_branch", allow_na=False
    )
    _require(init2_branch in INIT2_BRANCHES, "init2_branch is invalid")
    expected_branch = (
        "RX_DMA_ENABLED"
        if defines["CPU2_USART1_COMMAND_RX_ENABLED"] == "1"
        else "IDLE_DMA_NVIC_DISABLED"
    )
    _require(init2_branch == expected_branch, "resolved define and Init2 branch differ")
    _validate_toolchain_id(receipt["toolchain_id"])
    _validate_sha256(receipt["source_hash"], "source_hash")
    _validate_sha256(
        receipt["canonical_build_recipe_hash"],
        "canonical_build_recipe_hash",
    )
    _validate_hash_matches(
        receipt, BUILD_IDENTITY_HASH_FIELD, "BUILD_IDENTITY_RECEIPT"
    )


def _build_identity_tuple(receipt: Mapping[str, Any]) -> tuple[str, ...]:
    build_system = str(receipt["build_system"])
    if build_system == "CMake-Ninja":
        return (
            build_system,
            str(receipt["cpu2_build_variant"]),
            str(receipt["cmake_build_type"]),
        )
    return (build_system, str(receipt["build_configuration_id"]))


def _build_identity_approval_tuple(
    receipt: Mapping[str, Any],
) -> tuple[str, ...]:
    return (
        *_build_identity_tuple(receipt),
        str(receipt[BUILD_IDENTITY_HASH_FIELD]),
    )


def _validate_identity_selector(selector: Any, index: int) -> tuple[str, ...]:
    _require(
        isinstance(selector, dict),
        f"approved identity selector[{index}] must be an object",
    )
    _require_exact_fields(
        selector,
        IDENTITY_SELECTOR_FIELDS,
        f"approved identity selector[{index}]",
    )
    build_system = _validate_text(
        selector["build_system"],
        f"approved identity selector[{index}].build_system",
        allow_na=False,
    )
    _require(
        build_system in BUILD_SYSTEMS,
        f"approved identity selector[{index}] build system is unsupported",
    )
    configuration_id = _validate_text(
        selector["build_configuration_id"],
        f"approved identity selector[{index}].build_configuration_id",
    )
    variant = _validate_text(
        selector["cpu2_build_variant"],
        f"approved identity selector[{index}].cpu2_build_variant",
    )
    cmake_type = _validate_text(
        selector["cmake_build_type"],
        f"approved identity selector[{index}].cmake_build_type",
    )
    receipt_hash = _validate_sha256(
        selector["build_identity_receipt_hash"],
        f"approved identity selector[{index}].build_identity_receipt_hash",
    )
    if build_system == "CMake-Ninja":
        _require(
            configuration_id == "N/A",
            "approved CMake selector configuration ID must be N/A",
        )
        _require(
            variant in {"debug", "release"},
            "approved CMake selector variant is invalid",
        )
        _require(
            cmake_type in {"Debug", "Release"},
            "approved CMake selector build type is invalid",
        )
        return (build_system, variant, cmake_type, receipt_hash)
    _require(
        configuration_id != "N/A",
        "approved CubeIDE selector configuration ID is required",
    )
    _require(
        variant == "N/A",
        "approved CubeIDE selector CPU2 build variant must be N/A",
    )
    _require(
        cmake_type == "N/A",
        "approved CubeIDE selector CMake build type must be N/A",
    )
    return (build_system, configuration_id, receipt_hash)


def _validate_sorted_requirements(value: Any, label: str) -> list[str]:
    _require(
        isinstance(value, list) and len(value) > 0,
        f"{label} must be a non-empty array",
    )
    requirements = [
        _validate_text(item, f"{label}[{index}]", allow_na=False)
        for index, item in enumerate(value)
    ]
    _require(len(requirements) == len(set(requirements)), f"{label} repeats")
    _require(
        requirements
        == sorted(requirements, key=lambda item: item.encode("utf-8")),
        f"{label} is not sorted by UTF-8 bytes",
    )
    return requirements


def _validate_frozen_coverage_entry(entry: Any, index: int) -> str:
    _require(
        isinstance(entry, dict),
        f"frozen evidence coverage[{index}] must be an object",
    )
    _require_exact_fields(
        entry,
        FROZEN_EVIDENCE_COVERAGE_FIELDS,
        f"frozen evidence coverage[{index}]",
    )
    evidence_id = _validate_text(
        entry["evidence_id"],
        f"frozen evidence coverage[{index}].evidence_id",
        allow_na=False,
    )
    for field in ("batch", "gate", "evidence_kind"):
        _validate_text(
            entry[field],
            f"frozen evidence coverage[{index}].{field}",
            allow_na=False,
        )
    _validate_sorted_requirements(
        entry["requirements"],
        f"frozen evidence coverage[{index}].requirements",
    )
    _validate_repo_relative_path(
        entry["test_configuration_path"],
        f"frozen evidence coverage[{index}].test_configuration_path",
    )
    _validate_sha256(
        entry["test_configuration_hash"],
        f"frozen evidence coverage[{index}].test_configuration_hash",
    )
    return evidence_id


def validate_decision20_approval_binding(binding: Mapping[str, Any]) -> None:
    """Validate the sealed Decision 20 selector and coverage decision."""

    _require(
        isinstance(binding, dict),
        "Decision 20 approval binding must be an object",
    )
    _require_exact_fields(
        binding,
        DECISION20_APPROVAL_BINDING_FIELDS,
        "Decision 20 approval binding",
    )
    _require(
        type(binding["schema_version"]) is int
        and binding["schema_version"]
        == DECISION20_APPROVAL_BINDING_SCHEMA_VERSION,
        "Decision 20 approval binding schema version is invalid",
    )
    _require(
        binding["decision_id"] == DECISION20_ID,
        "Decision 20 approval binding decision ID is invalid",
    )
    status = binding["status"]
    _require(
        type(status) is str and status in DECISION20_STATUSES,
        "Decision 20 approval binding status is invalid",
    )
    selectors = binding["approved_identity_selectors"]
    coverage = binding["frozen_evidence_coverage"]
    _require(
        isinstance(selectors, list),
        "approved identity selectors must be an array",
    )
    _require(
        isinstance(coverage, list),
        "frozen evidence coverage must be an array",
    )
    selector_keys = [
        _validate_identity_selector(selector, index)
        for index, selector in enumerate(selectors)
    ]
    _require(
        selector_keys == sorted(selector_keys),
        "approved identity selectors are not sorted by identity tuple",
    )
    _require(
        len(selector_keys) == len(set(selector_keys)),
        "approved identity selectors repeat",
    )
    selector_identity_keys = [key[:-1] for key in selector_keys]
    _require(
        len(selector_identity_keys) == len(set(selector_identity_keys)),
        "approved identity selector axes repeat",
    )
    evidence_ids = [
        _validate_frozen_coverage_entry(entry, index)
        for index, entry in enumerate(coverage)
    ]
    _require(
        evidence_ids
        == sorted(evidence_ids, key=lambda value: value.encode("utf-8")),
        "frozen evidence coverage is not sorted by evidence ID",
    )
    _require(
        len(evidence_ids) == len(set(evidence_ids)),
        "frozen evidence coverage IDs repeat",
    )
    if status == "open_not_approved":
        _require(
            len(selectors) == 0 and len(coverage) == 0,
            "open Decision 20 binding must keep selectors and coverage empty",
        )
    else:
        _require(
            len(selectors) > 0,
            "approved Decision 20 binding requires identity selectors",
        )
        _require(
            len(coverage) > 0,
            "approved Decision 20 binding requires frozen evidence coverage",
        )
    _validate_hash_matches(
        binding,
        DECISION20_APPROVAL_BINDING_HASH_FIELD,
        "DECISION20_APPROVAL_BINDING",
    )


def validate_decision20_approved_binding(binding: Mapping[str, Any]) -> None:
    """Require an approved, non-empty Decision 20 binding."""

    validate_decision20_approval_binding(binding)
    _require(
        binding["status"] == "approved",
        "Decision 20 is not approved",
    )


def validate_decision20_selector_coverage(
    binding: Mapping[str, Any],
    build_receipts: Sequence[Mapping[str, Any]],
) -> None:
    """Require selected identities to match the planned receipts exactly."""

    validate_decision20_approved_binding(binding)
    validate_build_identity_receipts(build_receipts)
    selector_keys = [
        _validate_identity_selector(selector, index)
        for index, selector in enumerate(binding["approved_identity_selectors"])
    ]
    receipt_keys = sorted(
        _build_identity_approval_tuple(item) for item in build_receipts
    )
    _require(
        selector_keys == receipt_keys,
        "approved identity selector coverage differs from planned receipts",
    )


def validate_build_identity_receipts(
    receipts: Sequence[Mapping[str, Any]],
) -> None:
    """Validate uniqueness while preserving same-name CubeIDE identities."""

    _require(
        isinstance(receipts, (list, tuple)) and len(receipts) > 0,
        "build identity receipts must be a non-empty sequence",
    )
    hashes: list[str] = []
    identities: list[tuple[str, ...]] = []
    for receipt in receipts:
        validate_build_identity_receipt(receipt)
        hashes.append(str(receipt[BUILD_IDENTITY_HASH_FIELD]))
        identities.append(_build_identity_tuple(receipt))
    _require(len(hashes) == len(set(hashes)), "build identity hashes must be unique")
    _require(
        len(identities) == len(set(identities)),
        "build identity tuples must be unique",
    )


def validate_planned_identity_set(
    receipt: Mapping[str, Any],
    build_receipts: Sequence[Mapping[str, Any]],
) -> None:
    """Validate a synthetic PLANNED_BUILD_IDENTITY_SET relationship."""

    _require(isinstance(receipt, dict), "planned identity set must be an object")
    _require_exact_fields(
        receipt, PLANNED_IDENTITY_SET_FIELDS, "planned identity set"
    )
    _validate_schema_version(receipt["schema_version"], "schema_version")
    validate_build_identity_receipts(build_receipts)
    hashes = receipt["sorted_build_identity_receipt_hashes"]
    _require(
        isinstance(hashes, list) and len(hashes) > 0,
        "planned identity hashes must be a non-empty array",
    )
    for index, value in enumerate(hashes):
        _validate_sha256(value, f"planned identity hash[{index}]")
    _require(hashes == sorted(hashes), "planned identity hashes are not sorted")
    _require(len(hashes) == len(set(hashes)), "planned identity hashes repeat")
    expected = sorted(
        str(item[BUILD_IDENTITY_HASH_FIELD]) for item in build_receipts
    )
    _require(hashes == expected, "planned identity set membership differs")
    _validate_hash_matches(
        receipt, PLANNED_IDENTITY_SET_HASH_FIELD, "PLANNED_BUILD_IDENTITY_SET"
    )


def _resolved_rx_enabled(build_receipt: Mapping[str, Any]) -> int:
    defines = _validate_resolved_defines(build_receipt["resolved_defines"])
    return int(defines["CPU2_USART1_COMMAND_RX_ENABLED"])


def validate_startup_uart_receipt(
    receipt: Mapping[str, Any], build_receipt: Mapping[str, Any]
) -> None:
    """Validate one UART receipt against its referenced build identity."""

    validate_build_identity_receipt(build_receipt)
    _require(isinstance(receipt, dict), "startup UART receipt must be an object")
    _require_exact_fields(
        receipt, STARTUP_UART_RECEIPT_FIELDS, "startup UART receipt"
    )
    _validate_schema_version(
        receipt["schema_version"],
        "schema_version",
        STARTUP_UART_RECEIPT_SCHEMA_VERSION,
    )
    port = _validate_text(receipt["port"], "port")
    _require(port in UART_PORT_ORDER, "startup UART port is invalid")
    repeated_fields = (
        "build_identity_receipt_hash",
        "build_system",
        "build_configuration",
        "build_configuration_id",
        "cpu2_build_variant",
        "cmake_build_type",
        "init2_branch",
        "toolchain_id",
        "source_hash",
        "canonical_build_recipe_hash",
    )
    for field in repeated_fields:
        _require(
            receipt[field] == build_receipt[field],
            f"startup UART repeated identity field differs: {field}",
        )
    enabled = receipt["resolved_cpu2_usart1_command_rx_enabled"]
    _require(type(enabled) is int and enabled in {0, 1}, "resolved RX flag invalid")
    _require(
        enabled == _resolved_rx_enabled(build_receipt),
        "startup UART resolved RX flag differs from build identity",
    )
    for field in STARTUP_UART_REFERENCE_HASH_FIELDS:
        _validate_sha256(receipt[field], field)
    _validate_text(
        receipt["time_domain_receipt"],
        "time_domain_receipt",
        allow_na=False,
    )
    timestamp_unit = _validate_uint(receipt["timestamp_unit_ns"], "timestamp_unit_ns")
    _require(timestamp_unit > 0, "timestamp_unit_ns must be positive")
    width = _validate_uint(receipt["counter_width_bits"], "counter_width_bits")
    _require(width >= 64, "counter_width_bits must be at least 64")
    time_values = {}
    for field in (
        "init2_at",
        "first_event_at",
        "baseline_effect_deadline",
        "marker_ready_at",
        "handoff_complete_at",
    ):
        time_values[field] = _validate_uint64_decimal(receipt[field], field)
    _require(
        time_values["init2_at"] <= time_values["first_event_at"]
        <= time_values["handoff_complete_at"],
        "first event time is outside the Init2-to-handoff interval",
    )
    _require(
        time_values["init2_at"] <= time_values["marker_ready_at"]
        <= time_values["handoff_complete_at"],
        "marker time is outside the Init2-to-handoff interval",
    )
    spool_capacity = _validate_uint(receipt["spool_capacity"], "spool_capacity")
    _require(spool_capacity > 0, "spool_capacity must be positive")
    _validate_uint(receipt["peak_bytes"], "peak_bytes")
    _require(
        receipt["trace_digest_schema"] == "UART_TRACE_DIGEST_V1",
        "trace digest schema is invalid",
    )
    _require(
        receipt["trace_digest_algorithm"] == "SHA-256",
        "trace digest algorithm is invalid",
    )
    _validate_sha256(receipt["frame_and_error_digest"], "frame_and_error_digest")
    uart_result = receipt["result"]
    _require(
        type(uart_result) is str and uart_result in UART_RESULTS,
        "UART result is invalid",
    )
    _validate_hash_matches(
        receipt,
        STARTUP_UART_RECEIPT_HASH_FIELD,
        "STARTUP_UART_COMPATIBILITY_RECEIPT",
    )


def validate_startup_uart_pass_status(
    receipt: Mapping[str, Any], build_receipt: Mapping[str, Any]
) -> None:
    """Check equivalence conditions after accepting a structural receipt."""

    validate_startup_uart_receipt(receipt, build_receipt)
    _require(
        receipt["result"] == "EQUIVALENT",
        "startup UART result is not equivalent",
    )
    _require(
        int(receipt["handoff_complete_at"], 10)
        <= int(receipt["baseline_effect_deadline"], 10),
        "handoff misses baseline effect deadline",
    )
    peak_bytes = int(receipt["peak_bytes"])
    _require(peak_bytes > 0, "peak_bytes must be positive")
    _require(
        peak_bytes <= int(receipt["spool_capacity"]),
        "peak_bytes exceeds spool_capacity",
    )


def validate_startup_uart_set(
    receipt: Mapping[str, Any],
    uart_receipts: Sequence[Mapping[str, Any]],
    build_receipt: Mapping[str, Any],
    *,
    require_equivalent: bool = False,
) -> None:
    """Validate exact four-port coverage and fixed receipt-hash ordering."""

    _require(isinstance(receipt, dict), "startup UART set must be an object")
    _require_exact_fields(receipt, STARTUP_UART_SET_FIELDS, "startup UART set")
    _validate_schema_version(
        receipt["schema_version"],
        "schema_version",
        STARTUP_UART_SET_SCHEMA_VERSION,
    )
    validate_build_identity_receipt(build_receipt)
    _require(
        receipt["build_identity_receipt_hash"]
        == build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "startup UART set references another build identity",
    )
    _require(
        isinstance(uart_receipts, (list, tuple))
        and len(uart_receipts) == len(UART_PORT_ORDER),
        "startup UART set requires exactly four receipts",
    )
    by_port: dict[str, Mapping[str, Any]] = {}
    for item in uart_receipts:
        validate_startup_uart_receipt(item, build_receipt)
        port = str(item["port"])
        _require(port not in by_port, "startup UART port repeats")
        by_port[port] = item
    _require(tuple(by_port) != (), "startup UART receipt list is empty")
    _require(set(by_port) == set(UART_PORT_ORDER), "startup UART coverage differs")
    for field in STARTUP_UART_REFERENCE_HASH_FIELDS:
        expected_reference_hash = by_port[UART_PORT_ORDER[0]][field]
        _validate_sha256(receipt[field], field)
        _require(
            all(
                by_port[port][field] == expected_reference_hash
                for port in UART_PORT_ORDER
            ),
            f"startup UART receipts disagree on reference provenance: {field}",
        )
        _require(
            receipt[field] == expected_reference_hash,
            f"startup UART set reference differs: {field}",
        )
    recorded = receipt["sorted_startup_uart_compatibility_receipt_hashes"]
    _require(isinstance(recorded, list), "startup UART set hashes must be an array")
    expected = [
        str(by_port[port][STARTUP_UART_RECEIPT_HASH_FIELD])
        for port in UART_PORT_ORDER
    ]
    _require(recorded == expected, "startup UART hashes are not in fixed port order")
    if require_equivalent:
        for port in UART_PORT_ORDER:
            validate_startup_uart_pass_status(by_port[port], build_receipt)
    _validate_hash_matches(
        receipt,
        STARTUP_UART_SET_HASH_FIELD,
        "STARTUP_UART_COMPATIBILITY_SET",
    )


def _validate_repo_relative_path(value: Any, label: str) -> str:
    path = _validate_text(value, label, allow_na=False)
    _require("\\" not in path, f"{label} must use POSIX separators")
    _require(not path.startswith("/"), f"{label} must be repository-relative")
    parts = path.split("/")
    _require(
        all(part not in {"", ".", ".."} for part in parts),
        f"{label} contains an invalid path segment",
    )
    _require(not re.match(r"^[A-Za-z]:", path), f"{label} must not use a drive")
    return path


def validate_repo_relative_path(value: Any, label: str = "path") -> str:
    """Validate one repository-relative POSIX path for external tooling."""

    return _validate_repo_relative_path(value, label)


def _validate_evidence_entry(entry: Any, index: int) -> str:
    _require(isinstance(entry, dict), f"evidence entry[{index}] must be an object")
    _require_exact_fields(entry, TEST_EVIDENCE_ENTRY_FIELDS, "evidence entry")
    evidence_id = _validate_text(
        entry["evidence_id"],
        f"evidence entry[{index}].evidence_id",
        allow_na=False,
    )
    for field in ("batch", "gate", "evidence_kind"):
        _validate_text(
            entry[field],
            f"evidence entry[{index}].{field}",
            allow_na=False,
        )
    evidence_result = entry["result"]
    _require(
        type(evidence_result) is str and evidence_result in EVIDENCE_RESULTS,
        "evidence result is invalid",
    )
    artifacts = entry["artifact_paths_and_sha256"]
    _require(isinstance(artifacts, list), "artifact list must be an array")
    if evidence_result == "passed":
        _require(len(artifacts) > 0, "passed evidence requires an artifact")
    artifact_paths: list[str] = []
    artifact_hashes: list[str] = []
    for artifact_index, artifact in enumerate(artifacts):
        _require(isinstance(artifact, dict), "artifact entry must be an object")
        _require_exact_fields(artifact, ARTIFACT_ENTRY_FIELDS, "artifact entry")
        artifact_paths.append(
            _validate_repo_relative_path(
                artifact["path"],
                f"evidence entry[{index}].artifact[{artifact_index}].path",
            )
        )
        artifact_hashes.append(
            _validate_sha256(
                artifact["sha256"],
                f"evidence entry[{index}].artifact[{artifact_index}].sha256",
            )
        )
    _require(
        artifact_paths == sorted(artifact_paths, key=lambda path: path.encode("utf-8")),
        "artifact paths are not sorted by UTF-8 bytes",
    )
    _require(
        len(artifact_paths) == len(set(artifact_paths)),
        "artifact paths repeat",
    )
    _validate_sorted_requirements(entry["requirements"], "requirements")
    test_configuration_path = _validate_repo_relative_path(
        entry["test_configuration_path"],
        f"evidence entry[{index}].test_configuration_path",
    )
    test_configuration_hash = _validate_sha256(
        entry["test_configuration_hash"],
        f"evidence entry[{index}].test_configuration_hash",
    )
    configuration_artifact_indexes = [
        artifact_index
        for artifact_index, artifact_path in enumerate(artifact_paths)
        if artifact_path == test_configuration_path
    ]
    _require(
        len(configuration_artifact_indexes) == 1,
        "test configuration path must appear exactly once in artifact list",
    )
    _require(
        artifact_hashes[configuration_artifact_indexes[0]]
        == test_configuration_hash,
        "test configuration artifact SHA-256 differs",
    )
    if evidence_result == "passed":
        _require(
            any(
                artifact_path != test_configuration_path
                for artifact_path in artifact_paths
            ),
            "passed evidence requires a non-configuration result artifact",
        )
    return evidence_id


def validate_test_evidence_index(
    receipt: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    planned_set: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
) -> None:
    """Validate ordered evidence metadata and identity references."""

    _require(isinstance(receipt, dict), "test evidence index must be an object")
    _require_exact_fields(
        receipt, TEST_EVIDENCE_INDEX_FIELDS, "test evidence index"
    )
    _validate_schema_version(
        receipt["schema_version"],
        "schema_version",
        TEST_EVIDENCE_INDEX_SCHEMA_VERSION,
    )
    validate_build_identity_receipt(build_receipt)
    validate_planned_identity_set(planned_set, planned_build_receipts)
    _require(
        build_receipt[BUILD_IDENTITY_HASH_FIELD]
        in planned_set["sorted_build_identity_receipt_hashes"],
        "test evidence build identity is absent from the planned set",
    )
    _require(
        receipt["build_identity_receipt_hash"]
        == build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "test evidence index references another build identity",
    )
    _require(
        receipt["planned_build_identity_set_hash"]
        == planned_set[PLANNED_IDENTITY_SET_HASH_FIELD],
        "test evidence index references another planned identity set",
    )
    entries = receipt["sorted_evidence_entries"]
    _require(
        isinstance(entries, list) and len(entries) > 0,
        "test evidence entries must be a non-empty array",
    )
    evidence_ids = [
        _validate_evidence_entry(entry, index)
        for index, entry in enumerate(entries)
    ]
    _require(
        evidence_ids
        == sorted(evidence_ids, key=lambda value: value.encode("utf-8")),
        "evidence entries are not sorted by UTF-8 bytes",
    )
    _require(len(evidence_ids) == len(set(evidence_ids)), "evidence IDs repeat")
    _validate_hash_matches(
        receipt, TEST_EVIDENCE_INDEX_HASH_FIELD, "TEST_EVIDENCE_INDEX"
    )


def validate_frozen_evidence_coverage(
    decision20_binding: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
) -> None:
    """Compare one test index with the approved frozen coverage exactly."""

    validate_decision20_approved_binding(decision20_binding)
    entries = evidence_index.get("sorted_evidence_entries")
    _require(
        isinstance(entries, list),
        "test evidence entries must be an array",
    )
    actual_coverage: list[dict[str, Any]] = []
    for index, entry in enumerate(entries):
        _validate_evidence_entry(entry, index)
        actual_coverage.append(
            {
                "evidence_id": entry["evidence_id"],
                "batch": entry["batch"],
                "gate": entry["gate"],
                "evidence_kind": entry["evidence_kind"],
                "requirements": copy.deepcopy(entry["requirements"]),
                "test_configuration_path": entry["test_configuration_path"],
                "test_configuration_hash": entry["test_configuration_hash"],
            }
        )
    _require(
        actual_coverage == decision20_binding["frozen_evidence_coverage"],
        "test evidence index differs from frozen Decision 20 coverage",
    )


def validate_build_artifact_receipt(
    receipt: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
    planned_set: Mapping[str, Any],
    uart_receipts: Sequence[Mapping[str, Any]],
    startup_uart_set: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
) -> None:
    """Validate final artifact hash bindings without accepting artifacts."""

    _require(isinstance(receipt, dict), "build artifact receipt must be an object")
    _require_exact_fields(
        receipt, BUILD_ARTIFACT_RECEIPT_FIELDS, "build artifact receipt"
    )
    validate_build_identity_receipt(build_receipt)
    validate_planned_identity_set(planned_set, planned_build_receipts)
    _require(
        build_receipt[BUILD_IDENTITY_HASH_FIELD]
        in planned_set["sorted_build_identity_receipt_hashes"],
        "artifact build identity is absent from the planned set",
    )
    validate_startup_uart_set(
        startup_uart_set,
        uart_receipts,
        build_receipt,
        require_equivalent=False,
    )
    validate_test_evidence_index(
        evidence_index,
        build_receipt,
        planned_set,
        planned_build_receipts,
    )
    references = {
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "startup_uart_compatibility_set_hash": startup_uart_set[
            STARTUP_UART_SET_HASH_FIELD
        ],
        "test_evidence_index_hash": evidence_index[TEST_EVIDENCE_INDEX_HASH_FIELD],
    }
    for field, expected in references.items():
        _validate_sha256(receipt[field], field)
        _require(receipt[field] == expected, f"artifact receipt reference differs: {field}")
    for field in (
        "elf_sha256",
        "map_sha256",
        "build_log_sha256",
        "async_manifest_hash",
        "build_capture_report_hash",
    ):
        _validate_sha256(receipt[field], field)
    _validate_sha256(
        receipt["hex_or_bin_sha256"], "hex_or_bin_sha256", allow_na=True
    )
    _validate_hash_matches(
        receipt, BUILD_ARTIFACT_RECEIPT_HASH_FIELD, "BUILD_ARTIFACT_RECEIPT"
    )


def validate_build_artifact_pass_status(
    receipt: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
    planned_set: Mapping[str, Any],
    uart_receipts: Sequence[Mapping[str, Any]],
    startup_uart_set: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
) -> None:
    """Check recorded pass statuses after structural validation.

    This does not prove that the evidence index covers every required test.
    The admission caller must separately compare it with a frozen coverage set.
    """

    validate_build_artifact_receipt(
        receipt,
        build_receipt,
        planned_build_receipts,
        planned_set,
        uart_receipts,
        startup_uart_set,
        evidence_index,
    )
    validate_startup_uart_set(
        startup_uart_set,
        uart_receipts,
        build_receipt,
        require_equivalent=True,
    )
    _require(
        all(
            entry["result"] == "passed"
            for entry in evidence_index["sorted_evidence_entries"]
        ),
        "build artifact pass status contains non-passing test evidence",
    )


def validate_post_seal_evidence_binding(
    binding: Mapping[str, Any],
    decision20_approval_binding_hash: str,
    build_receipt: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
    planned_set: Mapping[str, Any],
    uart_receipts: Sequence[Mapping[str, Any]],
    startup_uart_set: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
    artifact_receipt: Mapping[str, Any],
) -> None:
    """Validate the acyclic binding created after the artifact receipt seal."""

    _require(
        isinstance(binding, dict),
        "post-seal evidence binding must be an object",
    )
    _require_exact_fields(
        binding,
        POST_SEAL_EVIDENCE_BINDING_FIELDS,
        "post-seal evidence binding",
    )
    _validate_schema_version(binding["schema_version"], "schema_version")
    _validate_sha256(
        decision20_approval_binding_hash,
        "decision20_approval_binding_hash",
    )
    validate_build_artifact_receipt(
        artifact_receipt,
        build_receipt,
        planned_build_receipts,
        planned_set,
        uart_receipts,
        startup_uart_set,
        evidence_index,
    )
    references = {
        "decision20_approval_binding_hash": decision20_approval_binding_hash,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "test_evidence_index_hash": evidence_index[
            TEST_EVIDENCE_INDEX_HASH_FIELD
        ],
        "artifact_receipt_hash": artifact_receipt[
            BUILD_ARTIFACT_RECEIPT_HASH_FIELD
        ],
    }
    for field, expected in references.items():
        _validate_sha256(binding[field], field)
        _require(
            binding[field] == expected,
            f"post-seal evidence binding reference differs: {field}",
        )
    evidence_ids = binding["sorted_evidence_ids"]
    _require(
        isinstance(evidence_ids, list) and len(evidence_ids) > 0,
        "post-seal evidence IDs must be a non-empty array",
    )
    validated_ids = [
        _validate_text(value, f"post-seal evidence ID[{index}]", allow_na=False)
        for index, value in enumerate(evidence_ids)
    ]
    _require(
        validated_ids
        == sorted(validated_ids, key=lambda value: value.encode("utf-8")),
        "post-seal evidence IDs are not sorted by UTF-8 bytes",
    )
    _require(
        len(validated_ids) == len(set(validated_ids)),
        "post-seal evidence IDs repeat",
    )
    expected_ids = [
        str(entry["evidence_id"])
        for entry in evidence_index["sorted_evidence_entries"]
    ]
    _require(
        validated_ids == expected_ids,
        "post-seal evidence IDs differ from the test evidence index",
    )
    _validate_hash_matches(
        binding,
        POST_SEAL_EVIDENCE_BINDING_HASH_FIELD,
        "POST_SEAL_EVIDENCE_BINDING",
    )


def validate_planned_artifact_graph(
    planned_set: Mapping[str, Any],
    packages: Sequence[Mapping[str, Any]],
    decision20_approval_binding_hash: str,
) -> None:
    """Require exactly one complete structural package per planned identity."""

    _validate_sha256(
        decision20_approval_binding_hash,
        "decision20_approval_binding_hash",
    )
    _require(
        isinstance(packages, (list, tuple)) and len(packages) > 0,
        "planned artifact graph requires a non-empty package sequence",
    )
    build_receipts: list[Mapping[str, Any]] = []
    for index, package in enumerate(packages):
        _require(isinstance(package, dict), f"artifact package[{index}] invalid")
        _require_exact_fields(
            package,
            PLANNED_ARTIFACT_PACKAGE_FIELDS,
            f"artifact package[{index}]",
        )
        build_receipt = package["build_receipt"]
        _require(
            isinstance(build_receipt, dict),
            f"artifact package[{index}].build_receipt invalid",
        )
        build_receipts.append(build_receipt)

    validate_planned_identity_set(planned_set, build_receipts)
    for package in packages:
        validate_build_artifact_receipt(
            package["artifact_receipt"],
            package["build_receipt"],
            build_receipts,
            planned_set,
            package["uart_receipts"],
            package["uart_set"],
            package["evidence_index"],
        )
        validate_post_seal_evidence_binding(
            package["post_seal_binding"],
            decision20_approval_binding_hash,
            package["build_receipt"],
            build_receipts,
            planned_set,
            package["uart_receipts"],
            package["uart_set"],
            package["evidence_index"],
            package["artifact_receipt"],
        )


def validate_evidence_package_document(
    document: Mapping[str, Any],
    *,
    require_pass_status: bool = False,
    decision20_approval_binding: Mapping[str, Any] | None = None,
) -> None:
    """Validate one complete external A0 package document.

    Structural validation accepts faithfully recorded failed or non-equivalent
    evidence.  The optional pass-status layer additionally requires every UART
    receipt and every indexed test result to report success.  Supplying the
    Decision 20 binding separately requires approval and exact selector and
    frozen-evidence coverage; omitting it keeps validation structural only.
    """

    _require(
        type(require_pass_status) is bool,
        "require_pass_status must be boolean",
    )
    _require(isinstance(document, dict), "evidence package document must be an object")
    _require_exact_fields(
        document,
        EVIDENCE_PACKAGE_DOCUMENT_FIELDS,
        "evidence package document",
    )
    planned_set = document["planned_identity_set"]
    packages = document["packages"]
    decision20_hash = _validate_sha256(
        document["decision20_approval_binding_hash"],
        "decision20_approval_binding_hash",
    )
    _require(
        isinstance(planned_set, dict),
        "evidence package planned_identity_set must be an object",
    )
    _require(
        isinstance(packages, list),
        "evidence package packages must be an array",
    )
    validate_planned_artifact_graph(planned_set, packages, decision20_hash)
    if decision20_approval_binding is not None:
        validate_decision20_approved_binding(decision20_approval_binding)
        _require(
            decision20_hash
            == decision20_approval_binding[
                DECISION20_APPROVAL_BINDING_HASH_FIELD
            ],
            "evidence package references another Decision 20 binding",
        )
        build_receipts = [package["build_receipt"] for package in packages]
        validate_decision20_selector_coverage(
            decision20_approval_binding,
            build_receipts,
        )
        for package in packages:
            validate_frozen_evidence_coverage(
                decision20_approval_binding,
                package["evidence_index"],
            )
    if require_pass_status:
        build_receipts = [package["build_receipt"] for package in packages]
        for package in packages:
            validate_build_artifact_pass_status(
                package["artifact_receipt"],
                package["build_receipt"],
                build_receipts,
                planned_set,
                package["uart_receipts"],
                package["uart_set"],
                package["evidence_index"],
            )


def _reject_duplicate_object_pairs(
    pairs: list[tuple[str, Any]],
) -> dict[str, Any]:
    result: dict[str, Any] = {}

    for key, value in pairs:
        if key in result:
            raise ReceiptContractError(
                f"JSON object contains duplicate key: {key}"
            )
        result[key] = value
    return result


def _reject_nonfinite_json_constant(value: str) -> None:
    raise ReceiptContractError(
        f"JSON document contains non-finite number: {value}"
    )


def parse_strict_json_object(
    payload: bytes,
    label: str = "JSON document",
) -> dict[str, Any]:
    """Decode one strict UTF-8 JSON object without ambiguous keys."""

    _require(type(payload) is bytes, f"{label} payload must be bytes")
    _require(len(payload) > 0, f"{label} file is empty")
    _require(
        not payload.startswith(b"\xef\xbb\xbf"),
        f"{label} must not contain a UTF-8 BOM",
    )
    try:
        text = payload.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise ReceiptContractError(
            f"{label} is not strict UTF-8"
        ) from exc
    try:
        document = json.loads(
            text,
            object_pairs_hook=_reject_duplicate_object_pairs,
            parse_constant=_reject_nonfinite_json_constant,
        )
    except json.JSONDecodeError as exc:
        raise ReceiptContractError(
            f"{label} is invalid at line {exc.lineno} column {exc.colno}"
        ) from exc
    _require(
        isinstance(document, dict),
        f"{label} root must be an object",
    )
    return document


def parse_evidence_package_document(payload: bytes) -> dict[str, Any]:
    """Decode strict UTF-8 package JSON while rejecting ambiguous keys."""

    return parse_strict_json_object(payload, "evidence package JSON")


def load_evidence_package_document(path: Path) -> dict[str, Any]:
    """Read one external package without modifying it or any gate state."""

    resolved = path.resolve(strict=True)
    _require(resolved.is_file(), "evidence package path must be a regular file")
    return parse_evidence_package_document(resolved.read_bytes())


def _seal(receipt: dict[str, Any], hash_field: str) -> dict[str, Any]:
    receipt[hash_field] = "0" * 64
    receipt[hash_field] = calculate_receipt_hash(receipt, hash_field)
    return receipt


def build_decision20_approval_binding(
    status: str,
    approved_identity_selectors: Sequence[Mapping[str, Any]],
    frozen_evidence_coverage: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Build a sealed decision record from explicitly supplied selections."""

    selectors = [copy.deepcopy(item) for item in approved_identity_selectors]
    selectors.sort(key=lambda item: _validate_identity_selector(item, 0))
    coverage = [copy.deepcopy(item) for item in frozen_evidence_coverage]
    coverage.sort(key=lambda item: str(item.get("evidence_id", "")).encode("utf-8"))
    binding = {
        "schema_version": DECISION20_APPROVAL_BINDING_SCHEMA_VERSION,
        "decision_id": DECISION20_ID,
        "status": status,
        "approved_identity_selectors": selectors,
        "frozen_evidence_coverage": coverage,
        DECISION20_APPROVAL_BINDING_HASH_FIELD: "0" * 64,
    }
    binding = _seal(binding, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    validate_decision20_approval_binding(binding)
    return binding


def build_planned_identity_set(
    build_receipts: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Build a sealed planned set without choosing its membership."""

    validate_build_identity_receipts(build_receipts)
    receipt = {
        "schema_version": 1,
        "sorted_build_identity_receipt_hashes": sorted(
            str(item[BUILD_IDENTITY_HASH_FIELD]) for item in build_receipts
        ),
        PLANNED_IDENTITY_SET_HASH_FIELD: "0" * 64,
    }
    receipt = _seal(receipt, PLANNED_IDENTITY_SET_HASH_FIELD)
    validate_planned_identity_set(receipt, build_receipts)
    return receipt


def build_startup_uart_compatibility_receipt(
    build_receipt: Mapping[str, Any],
    *,
    port: str,
    reference_build_identity_receipt_hash: str,
    reference_build_capture_report_hash: str,
    reference_firmware_artifact_sha256: str,
    time_domain_receipt: str,
    timestamp_unit_ns: int,
    counter_width_bits: int,
    init2_at: str,
    first_event_at: str,
    baseline_effect_deadline: str,
    marker_ready_at: str,
    handoff_complete_at: str,
    spool_capacity: int,
    peak_bytes: int,
    frame_and_error_digest: str,
    result: str,
) -> dict[str, Any]:
    """Build one sealed UART receipt from independently derived observations."""

    validate_build_identity_receipt(build_receipt)
    receipt = {
        "schema_version": STARTUP_UART_RECEIPT_SCHEMA_VERSION,
        "port": port,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "reference_build_identity_receipt_hash": (
            reference_build_identity_receipt_hash
        ),
        "reference_build_capture_report_hash": (
            reference_build_capture_report_hash
        ),
        "reference_firmware_artifact_sha256": (
            reference_firmware_artifact_sha256
        ),
        "build_system": build_receipt["build_system"],
        "build_configuration": build_receipt["build_configuration"],
        "build_configuration_id": build_receipt[
            "build_configuration_id"
        ],
        "cpu2_build_variant": build_receipt["cpu2_build_variant"],
        "cmake_build_type": build_receipt["cmake_build_type"],
        "resolved_cpu2_usart1_command_rx_enabled": _resolved_rx_enabled(
            build_receipt
        ),
        "init2_branch": build_receipt["init2_branch"],
        "toolchain_id": copy.deepcopy(build_receipt["toolchain_id"]),
        "source_hash": build_receipt["source_hash"],
        "canonical_build_recipe_hash": build_receipt[
            "canonical_build_recipe_hash"
        ],
        "time_domain_receipt": time_domain_receipt,
        "timestamp_unit_ns": timestamp_unit_ns,
        "counter_width_bits": counter_width_bits,
        "init2_at": init2_at,
        "first_event_at": first_event_at,
        "baseline_effect_deadline": baseline_effect_deadline,
        "marker_ready_at": marker_ready_at,
        "handoff_complete_at": handoff_complete_at,
        "spool_capacity": spool_capacity,
        "peak_bytes": peak_bytes,
        "trace_digest_schema": "UART_TRACE_DIGEST_V1",
        "trace_digest_algorithm": "SHA-256",
        "frame_and_error_digest": frame_and_error_digest,
        "result": result,
        STARTUP_UART_RECEIPT_HASH_FIELD: "0" * 64,
    }
    receipt = _seal(receipt, STARTUP_UART_RECEIPT_HASH_FIELD)
    validate_startup_uart_receipt(receipt, build_receipt)
    return receipt


def build_startup_uart_compatibility_set(
    uart_receipts: Sequence[Mapping[str, Any]],
    build_receipt: Mapping[str, Any],
) -> dict[str, Any]:
    """Build the fixed four-port UART receipt set for one identity."""

    by_port: dict[str, Mapping[str, Any]] = {}
    for item in uart_receipts:
        validate_startup_uart_receipt(item, build_receipt)
        port = str(item["port"])
        _require(port not in by_port, "startup UART port repeats")
        by_port[port] = item
    _require(set(by_port) == set(UART_PORT_ORDER), "startup UART coverage differs")
    first_receipt = by_port[UART_PORT_ORDER[0]]
    receipt = {
        "schema_version": STARTUP_UART_SET_SCHEMA_VERSION,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        **{
            field: first_receipt[field]
            for field in STARTUP_UART_REFERENCE_HASH_FIELDS
        },
        "sorted_startup_uart_compatibility_receipt_hashes": [
            by_port[port][STARTUP_UART_RECEIPT_HASH_FIELD]
            for port in UART_PORT_ORDER
        ],
        STARTUP_UART_SET_HASH_FIELD: "0" * 64,
    }
    receipt = _seal(receipt, STARTUP_UART_SET_HASH_FIELD)
    validate_startup_uart_set(receipt, uart_receipts, build_receipt)
    return receipt


def build_test_evidence_index(
    build_receipt: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
    planned_set: Mapping[str, Any],
    evidence_entries: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Build a sealed evidence index from caller-recorded evidence entries."""

    entries = [copy.deepcopy(item) for item in evidence_entries]
    _require(len(entries) > 0, "test evidence entries must be non-empty")
    entries.sort(key=lambda item: str(item.get("evidence_id", "")).encode("utf-8"))
    receipt = {
        "schema_version": TEST_EVIDENCE_INDEX_SCHEMA_VERSION,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "sorted_evidence_entries": entries,
        TEST_EVIDENCE_INDEX_HASH_FIELD: "0" * 64,
    }
    receipt = _seal(receipt, TEST_EVIDENCE_INDEX_HASH_FIELD)
    validate_test_evidence_index(
        receipt,
        build_receipt,
        planned_set,
        planned_build_receipts,
    )
    return receipt


def build_build_artifact_receipt(
    build_receipt: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
    planned_set: Mapping[str, Any],
    uart_receipts: Sequence[Mapping[str, Any]],
    startup_uart_set: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
    *,
    elf_sha256: str,
    map_sha256: str,
    hex_or_bin_sha256: str,
    build_log_sha256: str,
    async_manifest_hash: str,
    build_capture_report_hash: str,
) -> dict[str, Any]:
    """Build the artifact receipt after all referenced records are sealed."""

    receipt = {
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "elf_sha256": elf_sha256,
        "map_sha256": map_sha256,
        "hex_or_bin_sha256": hex_or_bin_sha256,
        "build_log_sha256": build_log_sha256,
        "async_manifest_hash": async_manifest_hash,
        "build_capture_report_hash": build_capture_report_hash,
        "startup_uart_compatibility_set_hash": startup_uart_set[
            STARTUP_UART_SET_HASH_FIELD
        ],
        "test_evidence_index_hash": evidence_index[
            TEST_EVIDENCE_INDEX_HASH_FIELD
        ],
        BUILD_ARTIFACT_RECEIPT_HASH_FIELD: "0" * 64,
    }
    receipt = _seal(receipt, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    validate_build_artifact_receipt(
        receipt,
        build_receipt,
        planned_build_receipts,
        planned_set,
        uart_receipts,
        startup_uart_set,
        evidence_index,
    )
    return receipt


def build_post_seal_evidence_binding(
    decision20_approval_binding_hash: str,
    build_receipt: Mapping[str, Any],
    planned_build_receipts: Sequence[Mapping[str, Any]],
    planned_set: Mapping[str, Any],
    uart_receipts: Sequence[Mapping[str, Any]],
    startup_uart_set: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
    artifact_receipt: Mapping[str, Any],
) -> dict[str, Any]:
    """Bind exact evidence IDs after sealing the artifact receipt."""

    binding = {
        "schema_version": 1,
        "decision20_approval_binding_hash": decision20_approval_binding_hash,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "test_evidence_index_hash": evidence_index[
            TEST_EVIDENCE_INDEX_HASH_FIELD
        ],
        "artifact_receipt_hash": artifact_receipt[
            BUILD_ARTIFACT_RECEIPT_HASH_FIELD
        ],
        "sorted_evidence_ids": [
            entry["evidence_id"]
            for entry in evidence_index["sorted_evidence_entries"]
        ],
        POST_SEAL_EVIDENCE_BINDING_HASH_FIELD: "0" * 64,
    }
    binding = _seal(binding, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    validate_post_seal_evidence_binding(
        binding,
        decision20_approval_binding_hash,
        build_receipt,
        planned_build_receipts,
        planned_set,
        uart_receipts,
        startup_uart_set,
        evidence_index,
        artifact_receipt,
    )
    return binding


def build_evidence_package_document(
    decision20_approval_binding_hash: str,
    planned_set: Mapping[str, Any],
    packages: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """Build the deterministic package index around post-seal bindings."""

    sorted_packages = [copy.deepcopy(item) for item in packages]
    sorted_packages.sort(
        key=lambda item: str(
            item.get("build_receipt", {}).get(BUILD_IDENTITY_HASH_FIELD, "")
        )
    )
    document = {
        "decision20_approval_binding_hash": decision20_approval_binding_hash,
        "planned_identity_set": copy.deepcopy(planned_set),
        "packages": sorted_packages,
    }
    validate_evidence_package_document(document)
    return document


def _build_fixture(
    *,
    build_system: str,
    configuration: str,
    configuration_id: str,
    variant: str,
    cmake_type: str,
    rx_enabled: int,
    salt: str,
) -> dict[str, Any]:
    receipt: dict[str, Any] = {
        "build_system": build_system,
        "build_configuration": configuration,
        "build_configuration_id": configuration_id,
        "cpu2_build_variant": variant,
        "cmake_build_type": cmake_type,
        "resolved_defines": [
            {"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": str(rx_enabled)},
            {"name": "PROJECT_TEST_SALT", "value": salt},
        ],
        "init2_branch": (
            "RX_DMA_ENABLED" if rx_enabled == 1 else "IDLE_DMA_NVIC_DISABLED"
        ),
        "toolchain_id": {
            "vendor": "Arm",
            "name": "GNU Arm Embedded",
            "version": "fixture-1",
            "executable_sha256": hashlib.sha256(
                f"toolchain:{salt}".encode("ascii")
            ).hexdigest(),
        },
        "source_hash": hashlib.sha256(f"source:{salt}".encode("ascii")).hexdigest(),
        "canonical_build_recipe_hash": hashlib.sha256(
            f"recipe:{salt}".encode("ascii")
        ).hexdigest(),
        BUILD_IDENTITY_HASH_FIELD: "0" * 64,
    }
    return _seal(receipt, BUILD_IDENTITY_HASH_FIELD)


def _planned_set_fixture(
    build_receipts: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    return build_planned_identity_set(build_receipts)


def _uart_fixture(
    port: str, build_receipt: Mapping[str, Any], sequence: int
) -> dict[str, Any]:
    receipt: dict[str, Any] = {
        "schema_version": STARTUP_UART_RECEIPT_SCHEMA_VERSION,
        "port": port,
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "reference_build_identity_receipt_hash": hashlib.sha256(
            b"reference-build-identity"
        ).hexdigest(),
        "reference_build_capture_report_hash": hashlib.sha256(
            b"reference-build-capture-report"
        ).hexdigest(),
        "reference_firmware_artifact_sha256": hashlib.sha256(
            b"reference-firmware-artifact"
        ).hexdigest(),
        "build_system": build_receipt["build_system"],
        "build_configuration": build_receipt["build_configuration"],
        "build_configuration_id": build_receipt["build_configuration_id"],
        "cpu2_build_variant": build_receipt["cpu2_build_variant"],
        "cmake_build_type": build_receipt["cmake_build_type"],
        "resolved_cpu2_usart1_command_rx_enabled": _resolved_rx_enabled(
            build_receipt
        ),
        "init2_branch": build_receipt["init2_branch"],
        "toolchain_id": copy.deepcopy(build_receipt["toolchain_id"]),
        "source_hash": build_receipt["source_hash"],
        "canonical_build_recipe_hash": build_receipt[
            "canonical_build_recipe_hash"
        ],
        "time_domain_receipt": "fixture-boot-runtime-epoch",
        "timestamp_unit_ns": 1_000_000,
        "counter_width_bits": 64,
        "init2_at": str(100 + sequence),
        "first_event_at": str(110 + sequence),
        "baseline_effect_deadline": str(300 + sequence),
        "marker_ready_at": str(180 + sequence),
        "handoff_complete_at": str(220 + sequence),
        "spool_capacity": 512,
        "peak_bytes": 64 + sequence,
        "trace_digest_schema": "UART_TRACE_DIGEST_V1",
        "trace_digest_algorithm": "SHA-256",
        "frame_and_error_digest": hashlib.sha256(port.encode("ascii")).hexdigest(),
        "result": "EQUIVALENT",
        STARTUP_UART_RECEIPT_HASH_FIELD: "0" * 64,
    }
    return _seal(receipt, STARTUP_UART_RECEIPT_HASH_FIELD)


def _uart_set_fixture(
    uart_receipts: Sequence[Mapping[str, Any]],
    build_receipt: Mapping[str, Any],
) -> dict[str, Any]:
    by_port = {str(item["port"]): item for item in uart_receipts}
    first_receipt = by_port[UART_PORT_ORDER[0]]
    receipt: dict[str, Any] = {
        "schema_version": STARTUP_UART_SET_SCHEMA_VERSION,
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        **{
            field: first_receipt[field]
            for field in STARTUP_UART_REFERENCE_HASH_FIELDS
        },
        "sorted_startup_uart_compatibility_receipt_hashes": [
            by_port[port][STARTUP_UART_RECEIPT_HASH_FIELD]
            for port in UART_PORT_ORDER
        ],
        STARTUP_UART_SET_HASH_FIELD: "0" * 64,
    }
    return _seal(receipt, STARTUP_UART_SET_HASH_FIELD)


def _evidence_index_fixture(
    build_receipt: Mapping[str, Any], planned_set: Mapping[str, Any]
) -> dict[str, Any]:
    entries = [
        {
            "evidence_id": "A0-build",
            "batch": "A0",
            "gate": "feasibilityGate",
            "evidence_kind": "build",
            "result": "passed",
            "artifact_paths_and_sha256": [
                {
                    "path": "outputs/fixture/build-config.json",
                    "sha256": hashlib.sha256(b"build-config").hexdigest(),
                },
                {
                    "path": "outputs/fixture/build.log",
                    "sha256": hashlib.sha256(b"build-log").hexdigest(),
                }
            ],
            "requirements": ["REQ-SAFETY-MEAS-005"],
            "test_configuration_path": "outputs/fixture/build-config.json",
            "test_configuration_hash": hashlib.sha256(b"build-config").hexdigest(),
        },
        {
            "evidence_id": "A0-uart",
            "batch": "A0",
            "gate": "feasibilityGate",
            "evidence_kind": "target_uart",
            "result": "passed",
            "artifact_paths_and_sha256": [
                {
                    "path": "outputs/fixture/uart-config.json",
                    "sha256": hashlib.sha256(b"uart-config").hexdigest(),
                },
                {
                    "path": "outputs/fixture/uart.bin",
                    "sha256": hashlib.sha256(b"uart-trace").hexdigest(),
                }
            ],
            "requirements": ["REQ-SAFETY-MEAS-005"],
            "test_configuration_path": "outputs/fixture/uart-config.json",
            "test_configuration_hash": hashlib.sha256(b"uart-config").hexdigest(),
        },
    ]
    receipt: dict[str, Any] = {
        "schema_version": TEST_EVIDENCE_INDEX_SCHEMA_VERSION,
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "sorted_evidence_entries": entries,
        TEST_EVIDENCE_INDEX_HASH_FIELD: "0" * 64,
    }
    return _seal(receipt, TEST_EVIDENCE_INDEX_HASH_FIELD)


def _artifact_receipt_fixture(
    build_receipt: Mapping[str, Any],
    planned_set: Mapping[str, Any],
    uart_set: Mapping[str, Any],
    evidence_index: Mapping[str, Any],
) -> dict[str, Any]:
    receipt: dict[str, Any] = {
        "build_identity_receipt_hash": build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "planned_build_identity_set_hash": planned_set[
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "elf_sha256": hashlib.sha256(b"elf").hexdigest(),
        "map_sha256": hashlib.sha256(b"map").hexdigest(),
        "hex_or_bin_sha256": "N/A",
        "build_log_sha256": hashlib.sha256(b"log").hexdigest(),
        "async_manifest_hash": hashlib.sha256(b"manifest").hexdigest(),
        "build_capture_report_hash": hashlib.sha256(b"capture").hexdigest(),
        "startup_uart_compatibility_set_hash": uart_set[
            STARTUP_UART_SET_HASH_FIELD
        ],
        "test_evidence_index_hash": evidence_index[
            TEST_EVIDENCE_INDEX_HASH_FIELD
        ],
        BUILD_ARTIFACT_RECEIPT_HASH_FIELD: "0" * 64,
    }
    return _seal(receipt, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)


def _artifact_package_fixture(
    build_receipt: Mapping[str, Any],
    planned_set: Mapping[str, Any],
    decision20_approval_binding_hash: str,
) -> dict[str, Any]:
    uart_receipts = [
        _uart_fixture(port, build_receipt, index)
        for index, port in enumerate(UART_PORT_ORDER)
    ]
    uart_set = _uart_set_fixture(uart_receipts, build_receipt)
    evidence_index = _evidence_index_fixture(build_receipt, planned_set)
    artifact_receipt = _artifact_receipt_fixture(
        build_receipt,
        planned_set,
        uart_set,
        evidence_index,
    )
    post_seal_binding = _seal(
        {
            "schema_version": 1,
            "decision20_approval_binding_hash": (
                decision20_approval_binding_hash
            ),
            "build_identity_receipt_hash": build_receipt[
                BUILD_IDENTITY_HASH_FIELD
            ],
            "planned_build_identity_set_hash": planned_set[
                PLANNED_IDENTITY_SET_HASH_FIELD
            ],
            "test_evidence_index_hash": evidence_index[
                TEST_EVIDENCE_INDEX_HASH_FIELD
            ],
            "artifact_receipt_hash": artifact_receipt[
                BUILD_ARTIFACT_RECEIPT_HASH_FIELD
            ],
            "sorted_evidence_ids": [
                entry["evidence_id"]
                for entry in evidence_index["sorted_evidence_entries"]
            ],
            POST_SEAL_EVIDENCE_BINDING_HASH_FIELD: "0" * 64,
        },
        POST_SEAL_EVIDENCE_BINDING_HASH_FIELD,
    )
    return {
        "build_receipt": build_receipt,
        "uart_receipts": uart_receipts,
        "uart_set": uart_set,
        "evidence_index": evidence_index,
        "artifact_receipt": artifact_receipt,
        "post_seal_binding": post_seal_binding,
    }


def _expect_rejected(
    label: str,
    action: Callable[[], None],
    expected_message: str | None = None,
) -> None:
    try:
        action()
    except ReceiptContractError as error:
        if expected_message is not None:
            _require(
                expected_message in str(error),
                f"{label} hit an unexpected invariant: {error}",
            )
        return
    raise AssertionError(f"A0 receipt mutation was accepted: {label}")


def run_self_tests() -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Exercise valid synthetic graphs and return named negative mutations."""

    cmake = _build_fixture(
        build_system="CMake-Ninja",
        configuration="Debug/debug",
        configuration_id="N/A",
        variant="debug",
        cmake_type="Debug",
        rx_enabled=1,
        salt="cmake-debug",
    )
    cubeide_a = _build_fixture(
        build_system="STM32CubeIDE",
        configuration="Debug",
        configuration_id="cubeide.debug.100",
        variant="N/A",
        cmake_type="N/A",
        rx_enabled=1,
        salt="cubeide-debug-a",
    )
    cubeide_b = _build_fixture(
        build_system="STM32CubeIDE",
        configuration="Debug",
        configuration_id="cubeide.debug.200",
        variant="N/A",
        cmake_type="N/A",
        rx_enabled=1,
        salt="cubeide-debug-b",
    )
    builds = [cmake, cubeide_a, cubeide_b]
    cmake_cross_axis = _build_fixture(
        build_system="CMake-Ninja",
        configuration="Debug/Release",
        configuration_id="N/A",
        variant="debug",
        cmake_type="Release",
        rx_enabled=1,
        salt="cmake-debug-release",
    )
    planned_set = _planned_set_fixture(builds)
    selectors = [
        {
            "build_system": "CMake-Ninja",
            "build_configuration_id": "N/A",
            "cpu2_build_variant": "debug",
            "cmake_build_type": "Debug",
            "build_identity_receipt_hash": cmake[
                BUILD_IDENTITY_HASH_FIELD
            ],
        },
        {
            "build_system": "STM32CubeIDE",
            "build_configuration_id": "cubeide.debug.100",
            "cpu2_build_variant": "N/A",
            "cmake_build_type": "N/A",
            "build_identity_receipt_hash": cubeide_a[
                BUILD_IDENTITY_HASH_FIELD
            ],
        },
        {
            "build_system": "STM32CubeIDE",
            "build_configuration_id": "cubeide.debug.200",
            "cpu2_build_variant": "N/A",
            "cmake_build_type": "N/A",
            "build_identity_receipt_hash": cubeide_b[
                BUILD_IDENTITY_HASH_FIELD
            ],
        },
    ]
    frozen_coverage = [
        {
            "evidence_id": "A0-build",
            "batch": "A0",
            "gate": "feasibilityGate",
            "evidence_kind": "build",
            "requirements": ["REQ-SAFETY-MEAS-005"],
            "test_configuration_path": "outputs/fixture/build-config.json",
            "test_configuration_hash": hashlib.sha256(
                b"build-config"
            ).hexdigest(),
        },
        {
            "evidence_id": "A0-uart",
            "batch": "A0",
            "gate": "feasibilityGate",
            "evidence_kind": "target_uart",
            "requirements": ["REQ-SAFETY-MEAS-005"],
            "test_configuration_path": "outputs/fixture/uart-config.json",
            "test_configuration_hash": hashlib.sha256(
                b"uart-config"
            ).hexdigest(),
        },
    ]
    decision20_binding = build_decision20_approval_binding(
        "approved",
        selectors,
        frozen_coverage,
    )
    open_decision20_binding = build_decision20_approval_binding(
        "open_not_approved",
        [],
        [],
    )
    decision20_hash = decision20_binding[
        DECISION20_APPROVAL_BINDING_HASH_FIELD
    ]
    uart_receipts = [
        _uart_fixture(port, cmake, index)
        for index, port in enumerate(UART_PORT_ORDER)
    ]
    uart_set = _uart_set_fixture(uart_receipts, cmake)
    evidence_index = _evidence_index_fixture(cmake, planned_set)
    artifact_receipt = _artifact_receipt_fixture(
        cmake, planned_set, uart_set, evidence_index
    )
    post_seal_binding = build_post_seal_evidence_binding(
        decision20_hash,
        cmake,
        builds,
        planned_set,
        uart_receipts,
        uart_set,
        evidence_index,
        artifact_receipt,
    )
    planned_packages = [
        {
            "build_receipt": cmake,
            "uart_receipts": uart_receipts,
            "uart_set": uart_set,
            "evidence_index": evidence_index,
            "artifact_receipt": artifact_receipt,
            "post_seal_binding": post_seal_binding,
        },
        _artifact_package_fixture(cubeide_a, planned_set, decision20_hash),
        _artifact_package_fixture(cubeide_b, planned_set, decision20_hash),
    ]
    evidence_document = build_evidence_package_document(
        decision20_hash,
        planned_set,
        planned_packages,
    )

    positive_labels: list[str] = []
    validate_build_identity_receipts(builds)
    positive_labels.append("build_identity_receipts_valid")
    validate_build_identity_receipts([cmake, cmake_cross_axis])
    positive_labels.append("cmake_cross_axis_identity_structurally_valid")
    _require(
        cubeide_a[BUILD_IDENTITY_HASH_FIELD]
        != cubeide_b[BUILD_IDENTITY_HASH_FIELD],
        "same-name CubeIDE IDs did not produce distinct identities",
    )
    positive_labels.append("same_name_cubeide_ids_distinct")
    validate_decision20_approval_binding(open_decision20_binding)
    positive_labels.append("decision20_open_binding_structurally_valid")
    validate_decision20_approved_binding(decision20_binding)
    positive_labels.append("decision20_approved_binding_valid")
    validate_decision20_selector_coverage(decision20_binding, builds)
    positive_labels.append("decision20_selector_exact_coverage")
    validate_planned_identity_set(planned_set, builds)
    positive_labels.append("planned_identity_set_valid")
    _require(
        planned_set == build_planned_identity_set(builds),
        "public planned identity set builder is not deterministic",
    )
    positive_labels.append("planned_identity_set_builder_deterministic")
    validate_startup_uart_set(
        uart_set,
        uart_receipts,
        cmake,
        require_equivalent=True,
    )
    positive_labels.append("startup_uart_equivalent_set_valid")
    _require(
        all(
            uart_set[field] == uart_receipts[0][field]
            for field in STARTUP_UART_REFERENCE_HASH_FIELDS
        ),
        "startup UART reference provenance was not propagated into the set",
    )
    positive_labels.append("startup_uart_reference_provenance_bound")
    _require(
        uart_set
        == build_startup_uart_compatibility_set(uart_receipts, cmake),
        "public startup UART set builder is not deterministic",
    )
    positive_labels.append("startup_uart_set_builder_deterministic")
    validate_test_evidence_index(evidence_index, cmake, planned_set, builds)
    positive_labels.append("test_evidence_index_valid")
    _require(
        evidence_index
        == build_test_evidence_index(
            cmake,
            builds,
            planned_set,
            evidence_index["sorted_evidence_entries"],
        ),
        "public test evidence index builder is not deterministic",
    )
    positive_labels.append("test_evidence_index_builder_deterministic")
    validate_frozen_evidence_coverage(decision20_binding, evidence_index)
    positive_labels.append("frozen_evidence_coverage_exact")
    validate_build_artifact_receipt(
        artifact_receipt,
        cmake,
        builds,
        planned_set,
        uart_receipts,
        uart_set,
        evidence_index,
    )
    positive_labels.append("build_artifact_reference_graph_valid")
    _require(
        artifact_receipt
        == build_build_artifact_receipt(
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            elf_sha256=artifact_receipt["elf_sha256"],
            map_sha256=artifact_receipt["map_sha256"],
            hex_or_bin_sha256=artifact_receipt["hex_or_bin_sha256"],
            build_log_sha256=artifact_receipt["build_log_sha256"],
            async_manifest_hash=artifact_receipt["async_manifest_hash"],
            build_capture_report_hash=artifact_receipt[
                "build_capture_report_hash"
            ],
        ),
        "public build artifact receipt builder is not deterministic",
    )
    positive_labels.append("build_artifact_receipt_builder_deterministic")
    validate_build_artifact_pass_status(
        artifact_receipt,
        cmake,
        builds,
        planned_set,
        uart_receipts,
        uart_set,
        evidence_index,
    )
    positive_labels.append("build_artifact_pass_status_valid")
    validate_post_seal_evidence_binding(
        post_seal_binding,
        decision20_hash,
        cmake,
        builds,
        planned_set,
        uart_receipts,
        uart_set,
        evidence_index,
        artifact_receipt,
    )
    positive_labels.append("post_seal_evidence_binding_valid")
    _require(
        post_seal_binding
        == build_post_seal_evidence_binding(
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "public post-seal evidence binding builder is not deterministic",
    )
    positive_labels.append("post_seal_binding_builder_deterministic")
    validate_planned_artifact_graph(
        planned_set,
        evidence_document["packages"],
        decision20_hash,
    )
    positive_labels.append("planned_artifact_graph_exact_coverage")
    validate_evidence_package_document(evidence_document)
    positive_labels.append("external_package_document_structurally_valid")
    validate_evidence_package_document(
        evidence_document,
        decision20_approval_binding=decision20_binding,
    )
    positive_labels.append("external_package_decision_and_coverage_valid")
    validate_evidence_package_document(
        evidence_document,
        require_pass_status=True,
        decision20_approval_binding=decision20_binding,
    )
    positive_labels.append("external_package_document_pass_status_valid")
    encoded_evidence_document = json.dumps(
        evidence_document,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    parsed_evidence_document = parse_evidence_package_document(
        encoded_evidence_document
    )
    validate_evidence_package_document(parsed_evidence_document)
    positive_labels.append("external_package_json_parser_valid")

    open_evidence_document = copy.deepcopy(evidence_document)
    open_decision20_hash = open_decision20_binding[
        DECISION20_APPROVAL_BINDING_HASH_FIELD
    ]
    open_evidence_document[
        "decision20_approval_binding_hash"
    ] = open_decision20_hash
    for package in open_evidence_document["packages"]:
        package["post_seal_binding"][
            "decision20_approval_binding_hash"
        ] = open_decision20_hash
        package["post_seal_binding"] = _seal(
            package["post_seal_binding"],
            POST_SEAL_EVIDENCE_BINDING_HASH_FIELD,
        )
    validate_evidence_package_document(open_evidence_document)
    positive_labels.append(
        "open_decision_package_structurally_valid_gate_neutral"
    )

    simple = {"z": [2, 1], "a": {"text": "ok"}}
    _require(
        canonical_json_bytes(simple) == b'{"a":{"text":"ok"},"z":[2,1]}',
        "canonical JSON bytes changed",
    )
    positive_labels.append("canonical_ascii_golden")
    _require(
        canonical_json_bytes({"text": "\x01"}) == b'{"text":"\\u0001"}',
        "canonical JSON control-character escaping changed",
    )
    positive_labels.append("canonical_control_escape_golden")
    _require(
        canonical_json_bytes({"text": "界"})
        == '{"text":"界"}'.encode("utf-8"),
        "canonical JSON UTF-8 encoding changed",
    )
    positive_labels.append("canonical_utf8_golden")
    _require(
        canonical_json_bytes({"text": ""}) == b'{"text":""}',
        "canonical JSON empty-string encoding changed",
    )
    positive_labels.append("canonical_empty_string_golden")
    _require(
        canonical_json_bytes({"value": JCS_SAFE_INTEGER_MAX})
        == f'{{"value":{JCS_SAFE_INTEGER_MAX}}}'.encode("ascii"),
        "canonical JSON safe-integer boundary changed",
    )
    positive_labels.append("canonical_safe_integer_boundary")
    _require(
        canonical_json_bytes({"value": -JCS_SAFE_INTEGER_MAX})
        == f'{{"value":{-JCS_SAFE_INTEGER_MAX}}}'.encode("ascii"),
        "canonical JSON negative safe-integer boundary changed",
    )
    positive_labels.append("canonical_negative_safe_integer_boundary")
    reordered = dict(reversed(list(cmake.items())))
    validate_build_identity_receipt(reordered)
    positive_labels.append("build_identity_field_order_independent")

    empty_define = copy.deepcopy(cmake)
    empty_define["resolved_defines"][1]["value"] = ""
    empty_define = _seal(empty_define, BUILD_IDENTITY_HASH_FIELD)
    validate_build_identity_receipt(empty_define)
    positive_labels.append("empty_resolved_define_value_valid")

    uint64_receipt = copy.deepcopy(uart_receipts[0])
    uint64_receipt["init2_at"] = str(UINT64_MAX - 4)
    uint64_receipt["first_event_at"] = str(UINT64_MAX - 3)
    uint64_receipt["marker_ready_at"] = str(UINT64_MAX - 2)
    uint64_receipt["handoff_complete_at"] = str(UINT64_MAX - 1)
    uint64_receipt["baseline_effect_deadline"] = str(UINT64_MAX)
    uint64_receipt = _seal(uint64_receipt, STARTUP_UART_RECEIPT_HASH_FIELD)
    validate_startup_uart_receipt(uint64_receipt, cmake)
    positive_labels.append("uint64_decimal_time_boundary_valid")

    zero_time_receipt = copy.deepcopy(uart_receipts[0])
    for field in (
        "init2_at",
        "first_event_at",
        "baseline_effect_deadline",
        "marker_ready_at",
        "handoff_complete_at",
    ):
        zero_time_receipt[field] = "0"
    zero_time_receipt = _seal(
        zero_time_receipt,
        STARTUP_UART_RECEIPT_HASH_FIELD,
    )
    validate_startup_uart_receipt(zero_time_receipt, cmake)
    positive_labels.append("uint64_decimal_time_zero_valid")

    non_equivalent_uart_receipts = copy.deepcopy(uart_receipts)
    non_equivalent_uart_receipts[0]["result"] = "NOT_EQUIVALENT"
    non_equivalent_uart_receipts[0] = _seal(
        non_equivalent_uart_receipts[0],
        STARTUP_UART_RECEIPT_HASH_FIELD,
    )
    validate_startup_uart_receipt(non_equivalent_uart_receipts[0], cmake)
    positive_labels.append("uart_non_equivalent_receipt_structurally_valid")
    non_equivalent_uart_set = _uart_set_fixture(
        non_equivalent_uart_receipts,
        cmake,
    )
    validate_startup_uart_set(
        non_equivalent_uart_set,
        non_equivalent_uart_receipts,
        cmake,
        require_equivalent=False,
    )
    positive_labels.append("uart_non_equivalent_set_structurally_valid")

    labels: list[str] = []

    def reject(
        label: str,
        action: Callable[[], None],
        expected_message: str | None = None,
    ) -> None:
        _expect_rejected(label, action, expected_message)
        labels.append(label)

    mutation = copy.deepcopy(decision20_binding)
    mutation["schema_version"] = 2
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_legacy_schema_version",
        lambda: validate_decision20_approval_binding(mutation),
        "schema version is invalid",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["decision_id"] = "decision_19"
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_wrong_decision_id",
        lambda: validate_decision20_approval_binding(mutation),
        "decision ID is invalid",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["status"] = "reviewed"
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_unknown_status",
        lambda: validate_decision20_approval_binding(mutation),
        "status is invalid",
    )
    mutation = copy.deepcopy(open_decision20_binding)
    mutation["approved_identity_selectors"] = [copy.deepcopy(selectors[0])]
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_open_selector_nonempty",
        lambda: validate_decision20_approval_binding(mutation),
        "open Decision 20 binding must keep selectors and coverage empty",
    )
    mutation = copy.deepcopy(open_decision20_binding)
    mutation["frozen_evidence_coverage"] = [
        copy.deepcopy(frozen_coverage[0])
    ]
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_open_coverage_nonempty",
        lambda: validate_decision20_approval_binding(mutation),
        "open Decision 20 binding must keep selectors and coverage empty",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["approved_identity_selectors"] = []
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_approved_selector_empty",
        lambda: validate_decision20_approval_binding(mutation),
        "approved Decision 20 binding requires identity selectors",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["frozen_evidence_coverage"] = []
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_approved_coverage_empty",
        lambda: validate_decision20_approval_binding(mutation),
        "approved Decision 20 binding requires frozen evidence coverage",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["approved_identity_selectors"].reverse()
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_unsorted_selectors",
        lambda: validate_decision20_approval_binding(mutation),
        "selectors are not sorted by identity tuple",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["approved_identity_selectors"] = [
        copy.deepcopy(selectors[0]),
        copy.deepcopy(selectors[0]),
        *copy.deepcopy(selectors[1:]),
    ]
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_duplicate_selector",
        lambda: validate_decision20_approval_binding(mutation),
        "approved identity selectors repeat",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["approved_identity_selectors"][0][
        "build_configuration_id"
    ] = "cmake.debug"
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_cmake_selector_id_not_na",
        lambda: validate_decision20_approval_binding(mutation),
        "approved CMake selector configuration ID must be N/A",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["approved_identity_selectors"][0][
        "build_identity_receipt_hash"
    ] = "A" * 64
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_selector_hash_invalid",
        lambda: validate_decision20_approval_binding(mutation),
        "must be lowercase SHA-256 hex",
    )
    duplicate_axis_selector = copy.deepcopy(selectors[0])
    duplicate_axis_selector["build_identity_receipt_hash"] = "f" * 64
    reject(
        "decision20_duplicate_selector_axis",
        lambda: build_decision20_approval_binding(
            "approved",
            [*selectors, duplicate_axis_selector],
            frozen_coverage,
        ),
        "approved identity selector axes repeat",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["frozen_evidence_coverage"].reverse()
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_unsorted_frozen_coverage",
        lambda: validate_decision20_approval_binding(mutation),
        "frozen evidence coverage is not sorted by evidence ID",
    )
    mutation = copy.deepcopy(decision20_binding)
    mutation["frozen_evidence_coverage"] = [
        copy.deepcopy(frozen_coverage[0]),
        copy.deepcopy(frozen_coverage[0]),
        copy.deepcopy(frozen_coverage[1]),
    ]
    mutation = _seal(mutation, DECISION20_APPROVAL_BINDING_HASH_FIELD)
    reject(
        "decision20_duplicate_frozen_coverage_id",
        lambda: validate_decision20_approval_binding(mutation),
        "frozen evidence coverage IDs repeat",
    )
    incomplete_decision20_binding = build_decision20_approval_binding(
        "approved",
        selectors[:-1],
        frozen_coverage,
    )
    reject(
        "decision20_selector_receipt_coverage_mismatch",
        lambda: validate_decision20_selector_coverage(
            incomplete_decision20_binding,
            builds,
        ),
        "selector coverage differs from planned receipts",
    )
    hash_mismatch_binding = copy.deepcopy(decision20_binding)
    hash_mismatch_binding["approved_identity_selectors"][0][
        "build_identity_receipt_hash"
    ] = "f" * 64
    hash_mismatch_binding = _seal(
        hash_mismatch_binding,
        DECISION20_APPROVAL_BINDING_HASH_FIELD,
    )
    reject(
        "decision20_selector_receipt_hash_mismatch",
        lambda: validate_decision20_selector_coverage(
            hash_mismatch_binding,
            builds,
        ),
        "selector coverage differs from planned receipts",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["batch"] = "B"
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "decision20_frozen_evidence_coverage_mismatch",
        lambda: validate_frozen_evidence_coverage(
            decision20_binding,
            mutation,
        ),
        "test evidence index differs from frozen Decision 20 coverage",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["test_configuration_path"] = (
        "outputs/fixture/aaa-build-config.json"
    )
    mutation["sorted_evidence_entries"][0]["artifact_paths_and_sha256"][0][
        "path"
    ] = "outputs/fixture/aaa-build-config.json"
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "decision20_frozen_test_configuration_path_mismatch",
        lambda: validate_frozen_evidence_coverage(
            decision20_binding,
            mutation,
        ),
        "test evidence index differs from frozen Decision 20 coverage",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["decision20_approval_binding_hash"] = "1" * 64
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_cross_decision_reference",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "decision20_approval_binding_hash",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["build_identity_receipt_hash"] = "2" * 64
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_cross_build_reference",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "build_identity_receipt_hash",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["planned_build_identity_set_hash"] = "3" * 64
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_cross_planned_set_reference",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "planned_build_identity_set_hash",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["test_evidence_index_hash"] = "4" * 64
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_cross_evidence_index_reference",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "test_evidence_index_hash",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["artifact_receipt_hash"] = "5" * 64
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_cross_artifact_reference",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "artifact_receipt_hash",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["sorted_evidence_ids"].reverse()
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_unsorted_evidence_ids",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "post-seal evidence IDs are not sorted",
    )
    mutation = copy.deepcopy(post_seal_binding)
    mutation["sorted_evidence_ids"].pop()
    mutation = _seal(mutation, POST_SEAL_EVIDENCE_BINDING_HASH_FIELD)
    reject(
        "post_seal_evidence_id_coverage_mismatch",
        lambda: validate_post_seal_evidence_binding(
            mutation,
            decision20_hash,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        ),
        "post-seal evidence IDs differ from the test evidence index",
    )
    reject(
        "external_package_open_decision_not_approved",
        lambda: validate_evidence_package_document(
            open_evidence_document,
            decision20_approval_binding=open_decision20_binding,
        ),
        "Decision 20 is not approved",
    )
    reject(
        "external_package_decision_hash_mismatch",
        lambda: validate_evidence_package_document(
            open_evidence_document,
            decision20_approval_binding=decision20_binding,
        ),
        "evidence package references another Decision 20 binding",
    )
    mutation = copy.deepcopy(evidence_document)
    del mutation["packages"][0]["post_seal_binding"]
    reject(
        "external_package_missing_post_seal_binding",
        lambda: validate_evidence_package_document(mutation),
        "artifact package[0] fields differ",
    )

    mutation = copy.deepcopy(cmake)
    del mutation["source_hash"]
    reject("missing_build_field", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["unexpected"] = "value"
    reject("unexpected_build_field", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation[BUILD_IDENTITY_HASH_FIELD] = mutation[BUILD_IDENTITY_HASH_FIELD].upper()
    reject("uppercase_build_hash", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cubeide_a)
    mutation["build_configuration_id"] = "cubeide.debug.999"
    reject("cross_identity_hash_reuse", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["build_configuration_id"] = "cmake.debug"
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("cmake_configuration_id_not_na", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cubeide_a)
    mutation["build_configuration_id"] = "N/A"
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("cubeide_configuration_id_omitted", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cubeide_a)
    mutation["cpu2_build_variant"] = "debug"
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("cubeide_axis_not_na", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["resolved_defines"].reverse()
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("unsorted_resolved_defines", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["resolved_defines"].append(copy.deepcopy(mutation["resolved_defines"][0]))
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("duplicate_resolved_define", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["resolved_defines"][0]["name"] = "not-valid"
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("invalid_resolved_define_name", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["init2_branch"] = "IDLE_DMA_NVIC_DISABLED"
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("define_init2_mismatch", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    del mutation["toolchain_id"]["vendor"]
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("incomplete_toolchain", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cmake)
    mutation["toolchain_id"]["executable_sha256"] = "A" * 64
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject("invalid_toolchain_hash", lambda: validate_build_identity_receipt(mutation))
    mutation = copy.deepcopy(cubeide_b)
    mutation["source_hash"] = hashlib.sha256(b"other-source").hexdigest()
    mutation["build_configuration_id"] = cubeide_a["build_configuration_id"]
    mutation["toolchain_id"] = copy.deepcopy(cubeide_a["toolchain_id"])
    mutation["canonical_build_recipe_hash"] = cubeide_a[
        "canonical_build_recipe_hash"
    ]
    mutation["resolved_defines"] = copy.deepcopy(cubeide_a["resolved_defines"])
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject(
        "duplicate_identity_tuple",
        lambda: validate_build_identity_receipts([cubeide_a, mutation]),
    )
    mutation = copy.deepcopy(cubeide_a)
    mutation["build_configuration"] = "Renamed Debug"
    mutation["source_hash"] = hashlib.sha256(b"renamed-cubeide").hexdigest()
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject(
        "duplicate_cubeide_id_with_renamed_display",
        lambda: validate_build_identity_receipts([cubeide_a, mutation]),
    )
    mutation = copy.deepcopy(cmake)
    mutation["build_configuration"] = "Alias"
    mutation["source_hash"] = hashlib.sha256(b"renamed-cmake").hexdigest()
    mutation = _seal(mutation, BUILD_IDENTITY_HASH_FIELD)
    reject(
        "duplicate_cmake_axes_with_renamed_display",
        lambda: validate_build_identity_receipts([cmake, mutation]),
    )
    mutation = copy.deepcopy(planned_set)
    mutation["sorted_build_identity_receipt_hashes"].reverse()
    mutation = _seal(mutation, PLANNED_IDENTITY_SET_HASH_FIELD)
    reject("unsorted_planned_set", lambda: validate_planned_identity_set(mutation, builds))
    mutation = copy.deepcopy(planned_set)
    mutation["sorted_build_identity_receipt_hashes"].pop()
    mutation = _seal(mutation, PLANNED_IDENTITY_SET_HASH_FIELD)
    reject("incomplete_planned_set", lambda: validate_planned_identity_set(mutation, builds))
    reject(
        "planned_graph_missing_package",
        lambda: validate_planned_artifact_graph(
            planned_set,
            planned_packages[:-1],
            decision20_hash,
        ),
    )
    duplicate_packages = [
        planned_packages[0],
        planned_packages[1],
        copy.deepcopy(planned_packages[1]),
    ]
    reject(
        "planned_graph_duplicate_package",
        lambda: validate_planned_artifact_graph(
            planned_set,
            duplicate_packages,
            decision20_hash,
        ),
    )
    unplanned_build = _build_fixture(
        build_system="CMake-Ninja",
        configuration="Release/Release",
        configuration_id="N/A",
        variant="release",
        cmake_type="Release",
        rx_enabled=0,
        salt="cmake-unplanned-release",
    )
    unplanned_packages = [
        *planned_packages,
        _artifact_package_fixture(
            unplanned_build,
            planned_set,
            decision20_hash,
        ),
    ]
    reject(
        "planned_graph_unplanned_extra_package",
        lambda: validate_planned_artifact_graph(
            planned_set,
            unplanned_packages,
            decision20_hash,
        ),
    )
    mutation = copy.deepcopy(evidence_document)
    del mutation["packages"]
    reject(
        "external_package_missing_root_field",
        lambda: validate_evidence_package_document(mutation),
    )
    mutation = copy.deepcopy(evidence_document)
    mutation["unexpected"] = "value"
    reject(
        "external_package_unexpected_root_field",
        lambda: validate_evidence_package_document(mutation),
    )
    mutation = copy.deepcopy(evidence_document)
    mutation["packages"] = {}
    reject(
        "external_package_packages_not_array",
        lambda: validate_evidence_package_document(mutation),
    )
    reject(
        "external_package_duplicate_json_key",
        lambda: parse_evidence_package_document(
            b'{"planned_identity_set":{},"planned_identity_set":{},"packages":[]}'
        ),
    )
    reject(
        "external_package_utf8_bom",
        lambda: parse_evidence_package_document(
            b'\xef\xbb\xbf{"planned_identity_set":{},"packages":[]}'
        ),
    )
    reject(
        "external_package_nonfinite_number",
        lambda: parse_evidence_package_document(
            b'{"planned_identity_set":NaN,"packages":[]}'
        ),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["schema_version"] = 1
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_legacy_receipt_schema_version",
        lambda: validate_startup_uart_receipt(mutation, cmake),
        "schema_version must be 2",
    )
    for field, label in (
        (
            "reference_build_identity_receipt_hash",
            "uart_reference_build_identity_hash_invalid",
        ),
        (
            "reference_build_capture_report_hash",
            "uart_reference_capture_report_hash_invalid",
        ),
        (
            "reference_firmware_artifact_sha256",
            "uart_reference_firmware_artifact_hash_invalid",
        ),
    ):
        mutation = copy.deepcopy(uart_receipts[0])
        mutation[field] = "invalid"
        mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
        reject(
            label,
            lambda mutation=mutation: validate_startup_uart_receipt(
                mutation, cmake
            ),
        )
    mutation = copy.deepcopy(uart_set)
    mutation["schema_version"] = 1
    mutation = _seal(mutation, STARTUP_UART_SET_HASH_FIELD)
    reject(
        "uart_legacy_set_schema_version",
        lambda: validate_startup_uart_set(mutation, uart_receipts, cmake),
        "schema_version must be 2",
    )
    for field, label in (
        (
            "reference_build_identity_receipt_hash",
            "uart_set_reference_build_identity_mismatch",
        ),
        (
            "reference_build_capture_report_hash",
            "uart_set_reference_capture_report_mismatch",
        ),
        (
            "reference_firmware_artifact_sha256",
            "uart_set_reference_firmware_artifact_mismatch",
        ),
    ):
        mutation = copy.deepcopy(uart_set)
        mutation[field] = "f" * 64
        mutation = _seal(mutation, STARTUP_UART_SET_HASH_FIELD)
        reject(
            label,
            lambda mutation=mutation: validate_startup_uart_set(
                mutation, uart_receipts, cmake
            ),
            "startup UART set reference differs",
        )
    mixed_reference_receipts = copy.deepcopy(uart_receipts)
    mixed_reference_receipts[1]["reference_build_identity_receipt_hash"] = (
        "f" * 64
    )
    mixed_reference_receipts[1] = _seal(
        mixed_reference_receipts[1],
        STARTUP_UART_RECEIPT_HASH_FIELD,
    )
    reject(
        "uart_mixed_reference_provenance",
        lambda: validate_startup_uart_set(
            uart_set, mixed_reference_receipts, cmake
        ),
        "startup UART receipts disagree on reference provenance",
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["build_identity_receipt_hash"] = cubeide_a[BUILD_IDENTITY_HASH_FIELD]
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject("uart_cross_identity_reference", lambda: validate_startup_uart_receipt(mutation, cmake))
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["counter_width_bits"] = 32
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject("uart_narrow_counter", lambda: validate_startup_uart_receipt(mutation, cmake))
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["handoff_complete_at"] = str(
        int(mutation["baseline_effect_deadline"], 10) + 1
    )
    mutation["result"] = "NOT_EQUIVALENT"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    validate_startup_uart_receipt(mutation, cmake)
    positive_labels.append("uart_late_handoff_receipt_structurally_valid")
    mutation["result"] = "EQUIVALENT"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_late_handoff_pass_status",
        lambda: validate_startup_uart_pass_status(mutation, cmake),
        "handoff misses baseline effect deadline",
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["peak_bytes"] = mutation["spool_capacity"] + 1
    mutation["result"] = "NOT_EQUIVALENT"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    validate_startup_uart_receipt(mutation, cmake)
    positive_labels.append("uart_spool_overflow_receipt_structurally_valid")
    mutation["result"] = "EQUIVALENT"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_spool_overflow_pass_status",
        lambda: validate_startup_uart_pass_status(mutation, cmake),
        "peak_bytes exceeds spool_capacity",
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["peak_bytes"] = 0
    mutation["result"] = "NOT_EQUIVALENT"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    validate_startup_uart_receipt(mutation, cmake)
    positive_labels.append("uart_zero_peak_receipt_structurally_valid")
    mutation["result"] = "EQUIVALENT"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_zero_peak_pass_status",
        lambda: validate_startup_uart_pass_status(mutation, cmake),
        "peak_bytes must be positive",
    )
    mutation = copy.deepcopy(uart_set)
    mutation["sorted_startup_uart_compatibility_receipt_hashes"][0:2] = reversed(
        mutation["sorted_startup_uart_compatibility_receipt_hashes"][0:2]
    )
    mutation = _seal(mutation, STARTUP_UART_SET_HASH_FIELD)
    reject(
        "uart_fixed_order_changed",
        lambda: validate_startup_uart_set(mutation, uart_receipts, cmake),
    )
    reject(
        "uart_coverage_missing",
        lambda: validate_startup_uart_set(uart_set, uart_receipts[:-1], cmake),
    )
    reject(
        "uart_non_equivalent_gate",
        lambda: validate_startup_uart_set(
            non_equivalent_uart_set,
            non_equivalent_uart_receipts,
            cmake,
            require_equivalent=True,
        ),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["first_event_at"] = str(int(mutation["init2_at"], 10) - 1)
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_first_event_before_init2",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["marker_ready_at"] = str(int(mutation["init2_at"], 10) - 1)
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_marker_before_init2",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["init2_at"] = "0100"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_leading_zero_time",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["init2_at"] = "1.0"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_time_not_decimal_text",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["baseline_effect_deadline"] = str(UINT64_MAX + 1)
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_time_uint64_overflow",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["first_event_at"] = str(
        int(mutation["handoff_complete_at"], 10) + 1
    )
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_first_event_after_handoff",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["marker_ready_at"] = str(
        int(mutation["handoff_complete_at"], 10) + 1
    )
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_marker_after_handoff",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["result"] = []
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_result_not_text",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(uart_receipts[0])
    mutation["result"] = "passed"
    mutation = _seal(mutation, STARTUP_UART_RECEIPT_HASH_FIELD)
    reject(
        "uart_unknown_result",
        lambda: validate_startup_uart_receipt(mutation, cmake),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["schema_version"] = 1
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "test_evidence_legacy_schema_version",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
        "schema_version must be 2",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"].reverse()
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "unsorted_evidence_entries",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["artifact_paths_and_sha256"][0][
        "path"
    ] = "outputs\\fixture\\build.log"
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "non_posix_artifact_path",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["artifact_paths_and_sha256"][0][
        "path"
    ] = "outputs/fixture/build\n.log"
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "evidence_control_character_path",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["artifact_paths_and_sha256"][0][
        "path"
    ] = "outputs/fixture/build\u0080.log"
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "evidence_c1_control_path",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0][
        "test_configuration_path"
    ] = "../build-config.json"
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "invalid_test_configuration_path",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
        "contains an invalid path segment",
    )
    mutation = copy.deepcopy(evidence_index)
    del mutation["sorted_evidence_entries"][0]["test_configuration_path"]
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "missing_test_configuration_path",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
        "evidence entry fields differ",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["test_configuration_path"] = (
        "outputs/fixture/unindexed-build-config.json"
    )
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "test_configuration_path_not_indexed",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
        "test configuration path must appear exactly once in artifact list",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["test_configuration_hash"] = "f" * 64
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "test_configuration_artifact_hash_mismatch",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
        "test configuration artifact SHA-256 differs",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["planned_build_identity_set_hash"] = "1" * 64
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "evidence_cross_set_reference",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["build_identity_receipt_hash"] = cubeide_a[
        BUILD_IDENTITY_HASH_FIELD
    ]
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "evidence_cross_build_reference",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    other_planned_builds = [cubeide_a]
    other_planned_set = _planned_set_fixture(other_planned_builds)
    mutation = _evidence_index_fixture(cmake, other_planned_set)
    reject(
        "evidence_build_absent_from_planned_set",
        lambda: validate_test_evidence_index(
            mutation,
            cmake,
            other_planned_set,
            other_planned_builds,
        ),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["result"] = []
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "evidence_result_not_text",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["artifact_paths_and_sha256"] = []
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "passed_evidence_without_artifact",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["artifact_paths_and_sha256"] = [
        copy.deepcopy(
            mutation["sorted_evidence_entries"][0][
                "artifact_paths_and_sha256"
            ][0]
        )
    ]
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "passed_evidence_without_result_artifact",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
        "passed evidence requires a non-configuration result artifact",
    )
    mutation = copy.deepcopy(evidence_index)
    mutation["sorted_evidence_entries"][0]["requirements"] = [
        "REQ-Z",
        "REQ-A",
    ]
    mutation = _seal(mutation, TEST_EVIDENCE_INDEX_HASH_FIELD)
    reject(
        "unsorted_evidence_requirements",
        lambda: validate_test_evidence_index(mutation, cmake, planned_set, builds),
    )
    mutation = copy.deepcopy(artifact_receipt)
    mutation["build_identity_receipt_hash"] = cubeide_a[
        BUILD_IDENTITY_HASH_FIELD
    ]
    mutation = _seal(mutation, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    reject(
        "artifact_cross_build_reference",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
    )
    mutation = copy.deepcopy(artifact_receipt)
    mutation["planned_build_identity_set_hash"] = "3" * 64
    mutation = _seal(mutation, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    reject(
        "artifact_cross_planned_set_reference",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
    )
    mutation = copy.deepcopy(artifact_receipt)
    mutation["test_evidence_index_hash"] = "4" * 64
    mutation = _seal(mutation, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    reject(
        "artifact_cross_evidence_index_reference",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
    )
    mutation = copy.deepcopy(artifact_receipt)
    mutation["startup_uart_compatibility_set_hash"] = "2" * 64
    mutation = _seal(mutation, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    reject(
        "artifact_cross_uart_set_reference",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
    )
    invalid_planned_set = copy.deepcopy(planned_set)
    invalid_planned_set[PLANNED_IDENTITY_SET_HASH_FIELD] = "0" * 64
    mutation = _artifact_receipt_fixture(
        cmake,
        invalid_planned_set,
        uart_set,
        evidence_index,
    )
    reject(
        "artifact_invalid_planned_set_child",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            invalid_planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
    )
    invalid_uart_set_self = copy.deepcopy(uart_set)
    invalid_uart_set_self[STARTUP_UART_SET_HASH_FIELD] = "0" * 64
    mutation = _artifact_receipt_fixture(
        cmake,
        planned_set,
        invalid_uart_set_self,
        evidence_index,
    )
    reject(
        "artifact_invalid_uart_set_child",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            invalid_uart_set_self,
            evidence_index,
        ),
    )
    invalid_uart_receipts = copy.deepcopy(uart_receipts)
    invalid_uart_receipts[0][STARTUP_UART_RECEIPT_HASH_FIELD] = "0" * 64
    invalid_uart_set = _uart_set_fixture(invalid_uart_receipts, cmake)
    mutation = _artifact_receipt_fixture(
        cmake,
        planned_set,
        invalid_uart_set,
        evidence_index,
    )
    reject(
        "artifact_invalid_uart_child",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            invalid_uart_receipts,
            invalid_uart_set,
            evidence_index,
        ),
    )
    invalid_evidence_index = copy.deepcopy(evidence_index)
    invalid_evidence_index[TEST_EVIDENCE_INDEX_HASH_FIELD] = "0" * 64
    mutation = _artifact_receipt_fixture(
        cmake,
        planned_set,
        uart_set,
        invalid_evidence_index,
    )
    reject(
        "artifact_invalid_evidence_index_child",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            invalid_evidence_index,
        ),
    )
    mutation = copy.deepcopy(artifact_receipt)
    mutation["elf_sha256"] = "N/A"
    mutation = _seal(mutation, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    reject(
        "artifact_elf_marked_na",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
    )
    mutation = copy.deepcopy(artifact_receipt)
    mutation["build_capture_report_hash"] = "N/A"
    mutation = _seal(mutation, BUILD_ARTIFACT_RECEIPT_HASH_FIELD)
    reject(
        "artifact_capture_report_hash_invalid",
        lambda: validate_build_artifact_receipt(
            mutation,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
        ),
        "build_capture_report_hash must be lowercase SHA-256 hex",
    )
    non_equivalent_artifact = _artifact_receipt_fixture(
        cmake,
        planned_set,
        non_equivalent_uart_set,
        evidence_index,
    )
    validate_build_artifact_receipt(
        non_equivalent_artifact,
        cmake,
        builds,
        planned_set,
        non_equivalent_uart_receipts,
        non_equivalent_uart_set,
        evidence_index,
    )
    positive_labels.append("non_equivalent_artifact_structurally_valid")
    reject(
        "artifact_non_equivalent_uart_pass_status",
        lambda: validate_build_artifact_pass_status(
            non_equivalent_artifact,
            cmake,
            builds,
            planned_set,
            non_equivalent_uart_receipts,
            non_equivalent_uart_set,
            evidence_index,
        ),
    )
    failed_evidence_index = copy.deepcopy(evidence_index)
    failed_evidence_index["sorted_evidence_entries"][0]["result"] = "failed"
    failed_evidence_index = _seal(
        failed_evidence_index,
        TEST_EVIDENCE_INDEX_HASH_FIELD,
    )
    failed_evidence_artifact = _artifact_receipt_fixture(
        cmake,
        planned_set,
        uart_set,
        failed_evidence_index,
    )
    validate_build_artifact_receipt(
        failed_evidence_artifact,
        cmake,
        builds,
        planned_set,
        uart_receipts,
        uart_set,
        failed_evidence_index,
    )
    positive_labels.append("failed_evidence_artifact_structurally_valid")
    reject(
        "artifact_failed_evidence_pass_status",
        lambda: validate_build_artifact_pass_status(
            failed_evidence_artifact,
            cmake,
            builds,
            planned_set,
            uart_receipts,
            uart_set,
            failed_evidence_index,
        ),
    )
    reject(
        "canonical_float_value",
        lambda: canonical_json_bytes({"value": 1.0}),
    )
    reject(
        "canonical_boolean_value",
        lambda: canonical_json_bytes({"value": True}),
    )
    reject(
        "canonical_null_value",
        lambda: canonical_json_bytes({"value": None}),
    )
    reject(
        "canonical_lone_surrogate",
        lambda: canonical_json_bytes({"value": "\ud800"}),
    )
    reject(
        "canonical_unsafe_integer",
        lambda: canonical_json_bytes({"value": JCS_SAFE_INTEGER_MAX + 1}),
    )
    reject(
        "canonical_negative_unsafe_integer",
        lambda: canonical_json_bytes({"value": -JCS_SAFE_INTEGER_MAX - 1}),
    )
    reject(
        "canonical_non_ascii_key",
        lambda: canonical_json_bytes({"界": "value"}),
    )

    _require(
        len(positive_labels) == len(set(positive_labels)),
        "positive check labels repeat",
    )
    _require(len(labels) == len(set(labels)), "negative mutation labels repeat")
    return tuple(positive_labels), tuple(labels)


def build_self_test_summary(
    positive_labels: Sequence[str], negative_labels: Sequence[str]
) -> dict[str, Any]:
    """Return the machine-bound, gate-neutral self-test summary."""

    return {
        "summarySchemaVersion": 1,
        "toolId": "a0_evidence_receipt_contract_self_test",
        "mode": "host_only_synthetic_self_test",
        "status": "implemented_host_only_contract_self_test",
        "path": (
            "LTD_MAIN_CPU2/tests/safety/tools/"
            "build_identity_receipt_contract.py"
        ),
        "validatedContracts": list(VALIDATED_CONTRACTS),
        "canonicalizationScope": CANONICALIZATION_SCOPE,
        "positiveChecks": list(positive_labels),
        "negativeMutationCount": len(negative_labels),
        "negativeMutations": list(negative_labels),
        "generatesRealReceipts": False,
        "changesGateState": False,
    }


def build_package_validation_summary(
    document: Mapping[str, Any],
    *,
    require_pass_status: bool,
) -> dict[str, Any]:
    """Return a gate-neutral summary for one validated external package."""

    return {
        "summarySchemaVersion": 1,
        "toolId": "a0_evidence_package_validator",
        "mode": "host_only_external_package_validation",
        "status": (
            "recorded_pass_status_valid"
            if require_pass_status
            else "structurally_valid"
        ),
        "packageCount": len(document["packages"]),
        "plannedBuildIdentitySetHash": document["planned_identity_set"][
            PLANNED_IDENTITY_SET_HASH_FIELD
        ],
        "recordedPassStatusRequired": require_pass_status,
        "comparesFrozenExpectedCoverage": False,
        "generatesRealReceipts": False,
        "changesGateState": False,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--self-test",
        action="store_true",
        help="run synthetic positive and negative contract tests",
    )
    mode.add_argument(
        "--package",
        type=Path,
        metavar="PATH",
        help="read and validate one external A0 evidence package JSON file",
    )
    parser.add_argument(
        "--require-pass-status",
        action="store_true",
        help="also require all recorded UART and test results to pass",
    )
    parser.add_argument(
        "--summary-json",
        action="store_true",
        help="print only the machine-readable validation summary",
    )
    args = parser.parse_args()
    if args.require_pass_status and args.package is None:
        parser.error("--require-pass-status requires --package")
    return args


def main() -> int:
    args = parse_args()
    if args.self_test:
        positive_labels, negative_labels = run_self_tests()
        summary = build_self_test_summary(positive_labels, negative_labels)
        if args.summary_json:
            print(
                json.dumps(
                    summary,
                    ensure_ascii=False,
                    sort_keys=True,
                    separators=(",", ":"),
                )
            )
        else:
            print(
                "A0 host-only evidence receipt contract self-test passed: "
                f"{len(positive_labels)} named positive checks and "
                f"{len(negative_labels)} named negative mutations; "
                "no real receipt generated; "
                "A0 remains blocked"
            )
        return 0

    try:
        document = load_evidence_package_document(args.package)
        validate_evidence_package_document(
            document,
            require_pass_status=args.require_pass_status,
        )
    except (OSError, ReceiptContractError) as exc:
        print(f"A0 evidence package validation failed: {exc}", file=sys.stderr)
        return 2

    summary = build_package_validation_summary(
        document,
        require_pass_status=args.require_pass_status,
    )
    if args.summary_json:
        print(
            json.dumps(
                summary,
                ensure_ascii=False,
                sort_keys=True,
                separators=(",", ":"),
            )
        )
    else:
        print(
            "A0 external evidence package validation passed: "
            f"{summary['packageCount']} build package(s); "
            f"status={summary['status']}; "
            "recorded content only; no real receipt generated; "
            "A0 remains blocked"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
