#!/usr/bin/env python3

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import os
import re
import sys
import tempfile
from pathlib import Path, PurePosixPath
from typing import Any


GENERATOR_ID = "a0_async_manifest_generator"
GENERATOR_VERSION = "1"
INPUT_SCHEMA_VERSION = 1
MANIFEST_SCHEMA_VERSION = 2
JCS_SAFE_INTEGER_MAX = (1 << 53) - 1

INPUT_FIELDS = frozenset(
    {
        "schema_version",
        "generator_binary_sha256",
        "inventory_input_hash",
        "build_identity_receipt",
        "approved_hook_inventory",
        "compiled_objects",
        "provenance_records",
    }
)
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
BUILD_IDENTITY_COPY_FIELDS = (
    "build_identity_receipt_hash",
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
)
TOOLCHAIN_ID_FIELDS = frozenset(
    {"vendor", "name", "version", "executable_sha256"}
)
RESOLVED_DEFINE_FIELDS = frozenset({"name", "value"})
APPROVED_HOOK_FIELDS = frozenset(
    {
        "activation_kind",
        "activation_ordinal",
        "activation_owner_symbol",
        "activation_source_path",
        "allowed_callees",
        "allowed_side_effects",
        "coverage_ids",
        "cube_mx_hook",
        "entry_symbol",
        "execution_context",
        "gated_action",
        "ordinary_action",
        "owner_generation_receipt",
        "peripheral_or_stream",
        "pre_early_action",
        "priority",
        "queue_capacity",
        "source_path",
        "trip_policy",
        "wcet_or_max_dispatch_latency",
    }
)
HOOK_ARRAY_FIELDS = (
    "allowed_callees",
    "allowed_side_effects",
    "coverage_ids",
)
HOOK_TEXT_FIELDS = (
    "cube_mx_hook",
    "execution_context",
    "gated_action",
    "ordinary_action",
    "owner_generation_receipt",
    "peripheral_or_stream",
    "pre_early_action",
    "priority",
    "queue_capacity",
    "trip_policy",
    "wcet_or_max_dispatch_latency",
)
COMPILED_OBJECT_FIELDS = frozenset(
    {"source_path", "logical_object_path", "object_sha256", "size_bytes"}
)
PROVENANCE_RECORD_FIELDS = frozenset(
    {"entry_symbol", "linked_symbol", "activation_evidence"}
)
MANIFEST_ENVELOPE_FIELDS = frozenset(
    {
        "schema_version",
        "generator_id",
        "generator_version",
        "generator_binary_sha256",
        "inventory_input_hash",
        "build_identity_receipt_hash",
        "entry_count",
        "entries_hash",
        "manifest_hash",
    }
)
MANIFEST_ENTRY_FIELDS = frozenset(
    set(APPROVED_HOOK_FIELDS)
    | set(BUILD_IDENTITY_FIELDS)
    | {"compiled_object", "linked_symbol", "activation_evidence"}
)

SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")
C_IDENTIFIER_PATTERN = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
UNRESOLVED_TOKENS = frozenset({"TBD", "UNKNOWN", "UNSET"})
BUILD_SYSTEMS = frozenset({"CMake-Ninja", "STM32CubeIDE"})
INIT2_BRANCHES = frozenset({"RX_DMA_ENABLED", "IDLE_DMA_NVIC_DISABLED"})
ACTIVATION_KINDS = frozenset(
    {"VECTOR_SLOT", "HAL_WEAK_CALLBACK", "FUNCTION_POINTER"}
)
SOURCE_SUFFIXES = frozenset({".c", ".s"})
OBJECT_SUFFIXES = frozenset({".o", ".obj"})


class ManifestError(ValueError):
    pass


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ManifestError(message)


def _require_exact_fields(value: Any, expected: frozenset[str], label: str) -> dict[str, Any]:
    _require(type(value) is dict, f"{label} must be an object")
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
    return value


def _validate_text(value: Any, label: str, *, allow_na: bool = True) -> str:
    _require(type(value) is str and value != "", f"{label} must be non-empty text")
    if not allow_na:
        _require(value != "N/A", f"{label} must not be N/A")
    _require(
        all(
            ord(character) >= 0x20
            and not (0x7F <= ord(character) <= 0x9F)
            for character in value
        ),
        f"{label} contains control characters",
    )
    try:
        value.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise ManifestError(f"{label} is not valid UTF-8 text") from exc
    return value


def _validate_machine_text(value: Any, label: str, *, allow_na: bool = True) -> str:
    text = _validate_text(value, label, allow_na=allow_na)
    _require(text == text.strip(), f"{label} must not have surrounding whitespace")
    _require(text.upper() not in UNRESOLVED_TOKENS, f"{label} is unresolved")
    return text


def _validate_sha256(value: Any, label: str) -> str:
    _require(
        type(value) is str and SHA256_PATTERN.fullmatch(value) is not None,
        f"{label} must be lowercase SHA-256 hex",
    )
    return value


def _validate_uint(value: Any, label: str, *, minimum: int = 0) -> int:
    _require(
        type(value) is int and minimum <= value <= JCS_SAFE_INTEGER_MAX,
        f"{label} must be an integer in [{minimum}, {JCS_SAFE_INTEGER_MAX}]",
    )
    return value


def _validate_c_identifier(value: Any, label: str) -> str:
    text = _validate_machine_text(value, label, allow_na=False)
    _require(
        C_IDENTIFIER_PATTERN.fullmatch(text) is not None,
        f"{label} must be a C identifier",
    )
    return text


def _validate_repo_relative_path(value: Any, label: str) -> str:
    path = _validate_text(value, label, allow_na=False)
    _require("\\" not in path, f"{label} must use POSIX separators")
    _require(not path.startswith("/"), f"{label} must be repository-relative")
    _require(
        re.match(r"^[A-Za-z]:", path) is None,
        f"{label} must not use a drive",
    )
    parts = path.split("/")
    _require(
        all(part not in {"", ".", ".."} and ":" not in part for part in parts),
        f"{label} contains an invalid path segment",
    )
    return path


def _validate_sorted_text_array(value: Any, label: str) -> list[str]:
    _require(type(value) is list and len(value) > 0, f"{label} must be a non-empty array")
    result = [
        _validate_machine_text(item, f"{label}[{index}]")
        for index, item in enumerate(value)
    ]
    _require(len(result) == len(set(result)), f"{label} contains duplicates")
    _require(
        result == sorted(result, key=lambda item: item.encode("utf-8")),
        f"{label} must be sorted by UTF-8 bytes",
    )
    _require(
        not ({"N/A", "NONE"} & set(result)) or len(result) == 1,
        f"{label} empty token must be the only item",
    )
    return result


def _canonical_json_bytes(value: Any) -> bytes:
    def validate(node: Any, path: str) -> None:
        if type(node) is int:
            _require(
                -JCS_SAFE_INTEGER_MAX <= node <= JCS_SAFE_INTEGER_MAX,
                f"{path} integer exceeds the JCS exact range",
            )
            return
        if type(node) is str:
            try:
                node.encode("utf-8", errors="strict")
            except UnicodeEncodeError as exc:
                raise ManifestError(f"{path} is not valid UTF-8 text") from exc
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
        raise ManifestError(
            f"{path} contains unsupported JSON type {type(node).__name__}"
        )

    validate(value, "document")
    return json.dumps(
        value,
        ensure_ascii=False,
        allow_nan=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8", errors="strict")


def _sha256_jcs(value: Any) -> str:
    return hashlib.sha256(_canonical_json_bytes(value)).hexdigest()


def _validate_build_identity_receipt(value: Any) -> dict[str, Any]:
    receipt = _require_exact_fields(
        value,
        BUILD_IDENTITY_FIELDS,
        "build_identity_receipt",
    )
    build_system = _validate_text(
        receipt["build_system"],
        "build_identity_receipt.build_system",
        allow_na=False,
    )
    _require(build_system in BUILD_SYSTEMS, "build_identity_receipt.build_system is unsupported")
    _validate_text(
        receipt["build_configuration"],
        "build_identity_receipt.build_configuration",
        allow_na=False,
    )
    configuration_id = _validate_text(
        receipt["build_configuration_id"],
        "build_identity_receipt.build_configuration_id",
    )
    variant = _validate_text(
        receipt["cpu2_build_variant"],
        "build_identity_receipt.cpu2_build_variant",
    )
    cmake_type = _validate_text(
        receipt["cmake_build_type"],
        "build_identity_receipt.cmake_build_type",
    )
    if build_system == "CMake-Ninja":
        _require(configuration_id == "N/A", "CMake build_configuration_id must be N/A")
        _require(variant in {"debug", "release"}, "CMake cpu2_build_variant is invalid")
        _require(cmake_type in {"Debug", "Release"}, "CMake cmake_build_type is invalid")
    else:
        _require(configuration_id != "N/A", "CubeIDE build_configuration_id is required")
        _require(variant == "N/A", "CubeIDE cpu2_build_variant must be N/A")
        _require(cmake_type == "N/A", "CubeIDE cmake_build_type must be N/A")

    defines = receipt["resolved_defines"]
    _require(type(defines) is list and len(defines) > 0, "resolved_defines must be a non-empty array")
    define_names: list[str] = []
    define_values: dict[str, str] = {}
    for index, item in enumerate(defines):
        define = _require_exact_fields(
            item,
            RESOLVED_DEFINE_FIELDS,
            f"resolved_defines[{index}]",
        )
        name = _validate_c_identifier(define["name"], f"resolved_defines[{index}].name")
        value_text = define["value"]
        _require(type(value_text) is str, f"resolved_defines[{index}].value must be text")
        if value_text != "":
            _validate_text(value_text, f"resolved_defines[{index}].value")
        define_names.append(name)
        define_values[name] = value_text
    _require(define_names == sorted(define_names), "resolved_defines must be sorted by name")
    _require(len(define_names) == len(set(define_names)), "resolved_defines must be unique")
    _require(
        define_values.get("CPU2_USART1_COMMAND_RX_ENABLED") in {"0", "1"},
        "resolved USART1 command RX define is required",
    )

    init2_branch = _validate_text(
        receipt["init2_branch"],
        "build_identity_receipt.init2_branch",
        allow_na=False,
    )
    _require(init2_branch in INIT2_BRANCHES, "build_identity_receipt.init2_branch is invalid")
    expected_branch = (
        "RX_DMA_ENABLED"
        if define_values["CPU2_USART1_COMMAND_RX_ENABLED"] == "1"
        else "IDLE_DMA_NVIC_DISABLED"
    )
    _require(init2_branch == expected_branch, "resolved define and init2_branch differ")

    toolchain = _require_exact_fields(
        receipt["toolchain_id"],
        TOOLCHAIN_ID_FIELDS,
        "build_identity_receipt.toolchain_id",
    )
    for field in ("vendor", "name", "version"):
        _validate_text(
            toolchain[field],
            f"build_identity_receipt.toolchain_id.{field}",
            allow_na=False,
        )
    _validate_sha256(
        toolchain["executable_sha256"],
        "build_identity_receipt.toolchain_id.executable_sha256",
    )
    _validate_sha256(receipt["source_hash"], "build_identity_receipt.source_hash")
    _validate_sha256(
        receipt["canonical_build_recipe_hash"],
        "build_identity_receipt.canonical_build_recipe_hash",
    )
    recorded_hash = _validate_sha256(
        receipt["build_identity_receipt_hash"],
        "build_identity_receipt.build_identity_receipt_hash",
    )
    payload = {
        key: item
        for key, item in receipt.items()
        if key != "build_identity_receipt_hash"
    }
    _require(
        recorded_hash == _sha256_jcs(payload),
        "BUILD_IDENTITY_RECEIPT self-hash mismatch",
    )
    return receipt


def _validate_approved_hook_inventory(value: Any) -> list[dict[str, Any]]:
    _require(type(value) is list and len(value) > 0, "approved_hook_inventory must be a non-empty array")
    result: list[dict[str, Any]] = []
    keys: list[tuple[str, str]] = []
    symbols: list[str] = []
    for index, item in enumerate(value):
        hook = _require_exact_fields(
            item,
            APPROVED_HOOK_FIELDS,
            f"approved_hook_inventory[{index}]",
        )
        symbol = _validate_c_identifier(
            hook["entry_symbol"],
            f"approved_hook_inventory[{index}].entry_symbol",
        )
        source_path = _validate_repo_relative_path(
            hook["source_path"],
            f"approved_hook_inventory[{index}].source_path",
        )
        _require(
            PurePosixPath(source_path).suffix.lower() in SOURCE_SUFFIXES,
            f"approved_hook_inventory[{index}].source_path must name C or assembly source",
        )
        activation_kind = _validate_machine_text(
            hook["activation_kind"],
            f"approved_hook_inventory[{index}].activation_kind",
            allow_na=False,
        )
        _require(
            activation_kind in ACTIVATION_KINDS,
            f"approved_hook_inventory[{index}].activation_kind is unsupported",
        )
        activation_source_path = _validate_repo_relative_path(
            hook["activation_source_path"],
            f"approved_hook_inventory[{index}].activation_source_path",
        )
        _require(
            PurePosixPath(activation_source_path).suffix.lower() in SOURCE_SUFFIXES,
            f"approved_hook_inventory[{index}].activation_source_path must name C or assembly source",
        )
        _validate_c_identifier(
            hook["activation_owner_symbol"],
            f"approved_hook_inventory[{index}].activation_owner_symbol",
        )
        _validate_uint(
            hook["activation_ordinal"],
            f"approved_hook_inventory[{index}].activation_ordinal",
        )
        for field in HOOK_TEXT_FIELDS:
            _validate_machine_text(
                hook[field],
                f"approved_hook_inventory[{index}].{field}",
            )
        for field in HOOK_ARRAY_FIELDS:
            _validate_sorted_text_array(
                hook[field],
                f"approved_hook_inventory[{index}].{field}",
            )
        keys.append((symbol, source_path))
        symbols.append(symbol)
        result.append(hook)
    _require(keys == sorted(keys), "approved_hook_inventory must be sorted by entry_symbol/source_path")
    _require(len(keys) == len(set(keys)), "approved_hook_inventory contains duplicate entry_symbol/source_path keys")
    _require(len(symbols) == len(set(symbols)), "approved_hook_inventory entry_symbol values must be unique")
    return result


def _validate_compiled_objects(value: Any) -> dict[str, dict[str, Any]]:
    _require(type(value) is list and len(value) > 0, "compiled_objects must be a non-empty array")
    paths: list[str] = []
    result: dict[str, dict[str, Any]] = {}
    logical_paths: list[str] = []
    for index, item in enumerate(value):
        compiled = _require_exact_fields(
            item,
            COMPILED_OBJECT_FIELDS,
            f"compiled_objects[{index}]",
        )
        source_path = _validate_repo_relative_path(
            compiled["source_path"],
            f"compiled_objects[{index}].source_path",
        )
        _require(
            PurePosixPath(source_path).suffix.lower() in SOURCE_SUFFIXES,
            f"compiled_objects[{index}].source_path must name C or assembly source",
        )
        logical_path = _validate_machine_text(
            compiled["logical_object_path"],
            f"compiled_objects[{index}].logical_object_path",
            allow_na=False,
        )
        _require(
            logical_path.startswith("$BUILD/")
            and "\\" not in logical_path
            and PurePosixPath(logical_path.removeprefix("$BUILD/")).suffix.lower()
            in OBJECT_SUFFIXES
            and all(
                part not in {"", ".", ".."} and ":" not in part
                for part in PurePosixPath(
                    logical_path.removeprefix("$BUILD/")
                ).parts
            ),
            f"compiled_objects[{index}].logical_object_path must be a canonical $BUILD object path",
        )
        _validate_sha256(
            compiled["object_sha256"],
            f"compiled_objects[{index}].object_sha256",
        )
        _validate_uint(
            compiled["size_bytes"],
            f"compiled_objects[{index}].size_bytes",
            minimum=1,
        )
        paths.append(source_path)
        logical_paths.append(logical_path)
        result[source_path] = compiled
    _require(paths == sorted(paths), "compiled_objects must be sorted by source_path")
    _require(len(paths) == len(set(paths)), "compiled_objects contains duplicate source_path keys")
    _require(
        len(logical_paths) == len(set(logical_paths)),
        "compiled_objects logical_object_path values must be unique",
    )
    return result


def _validate_provenance_records(value: Any) -> dict[str, dict[str, Any]]:
    _require(type(value) is list and len(value) > 0, "provenance_records must be a non-empty array")
    symbols: list[str] = []
    result: dict[str, dict[str, Any]] = {}
    for index, item in enumerate(value):
        record = _require_exact_fields(
            item,
            PROVENANCE_RECORD_FIELDS,
            f"provenance_records[{index}]",
        )
        entry_symbol = _validate_c_identifier(
            record["entry_symbol"],
            f"provenance_records[{index}].entry_symbol",
        )
        linked_symbol = record["linked_symbol"]
        _require(
            type(linked_symbol) is dict and len(linked_symbol) > 0,
            f"provenance_records[{index}].linked_symbol must be a non-empty object",
        )
        activation_evidence = record["activation_evidence"]
        _require(
            type(activation_evidence) is list and len(activation_evidence) > 0,
            f"provenance_records[{index}].activation_evidence must be a non-empty array",
        )
        _require(
            all(type(item) is dict and len(item) > 0 for item in activation_evidence),
            f"provenance_records[{index}].activation_evidence items must be non-empty objects",
        )
        _canonical_json_bytes(linked_symbol)
        _canonical_json_bytes(activation_evidence)
        symbols.append(entry_symbol)
        result[entry_symbol] = record
    _require(symbols == sorted(symbols), "provenance_records must be sorted by entry_symbol")
    _require(len(symbols) == len(set(symbols)), "provenance_records contains duplicate entry_symbol keys")
    return result


def generate_manifest(input_bundle: Any) -> dict[str, Any]:
    bundle = _require_exact_fields(input_bundle, INPUT_FIELDS, "input_bundle")
    _require(
        type(bundle["schema_version"]) is int
        and bundle["schema_version"] == INPUT_SCHEMA_VERSION,
        f"input_bundle.schema_version must be {INPUT_SCHEMA_VERSION}",
    )
    generator_binary_sha256 = _validate_sha256(
        bundle["generator_binary_sha256"],
        "input_bundle.generator_binary_sha256",
    )
    inventory_input_hash = _validate_sha256(
        bundle["inventory_input_hash"],
        "input_bundle.inventory_input_hash",
    )
    receipt = _validate_build_identity_receipt(bundle["build_identity_receipt"])
    hooks = _validate_approved_hook_inventory(bundle["approved_hook_inventory"])
    compiled_by_source = _validate_compiled_objects(bundle["compiled_objects"])
    provenance_by_symbol = _validate_provenance_records(bundle["provenance_records"])

    hook_sources = {hook["source_path"] for hook in hooks}
    hook_symbols = {hook["entry_symbol"] for hook in hooks}
    compiled_sources = set(compiled_by_source)
    provenance_symbols = set(provenance_by_symbol)
    _require(
        compiled_sources == hook_sources,
        "compiled_objects coverage differs from approved_hook_inventory: "
        f"missing={sorted(hook_sources - compiled_sources)}, "
        f"extra={sorted(compiled_sources - hook_sources)}",
    )
    _require(
        provenance_symbols == hook_symbols,
        "provenance_records coverage differs from approved_hook_inventory: "
        f"missing={sorted(hook_symbols - provenance_symbols)}, "
        f"extra={sorted(provenance_symbols - hook_symbols)}",
    )

    entries: list[dict[str, Any]] = []
    for hook in hooks:
        entry = copy.deepcopy(hook)
        for field in BUILD_IDENTITY_COPY_FIELDS:
            entry[field] = copy.deepcopy(receipt[field])
        compiled = compiled_by_source[hook["source_path"]]
        provenance = provenance_by_symbol[hook["entry_symbol"]]
        entry["compiled_object"] = copy.deepcopy(compiled)
        entry["linked_symbol"] = copy.deepcopy(provenance["linked_symbol"])
        entry["activation_evidence"] = copy.deepcopy(
            provenance["activation_evidence"]
        )
        _require_exact_fields(entry, MANIFEST_ENTRY_FIELDS, "generated manifest entry")
        entries.append(entry)
    entries.sort(
        key=lambda entry: (
            entry["entry_symbol"],
            entry["source_path"],
            entry["peripheral_or_stream"],
        )
    )

    envelope = {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "generator_id": GENERATOR_ID,
        "generator_version": GENERATOR_VERSION,
        "generator_binary_sha256": generator_binary_sha256,
        "inventory_input_hash": inventory_input_hash,
        "build_identity_receipt_hash": receipt["build_identity_receipt_hash"],
        "entry_count": len(entries),
        "entries_hash": _sha256_jcs(entries),
        "manifest_hash": "0" * 64,
    }
    envelope_without_manifest_hash = {
        key: value for key, value in envelope.items() if key != "manifest_hash"
    }
    envelope["manifest_hash"] = _sha256_jcs(
        {"envelope": envelope_without_manifest_hash, "entries": entries}
    )
    _require_exact_fields(envelope, MANIFEST_ENVELOPE_FIELDS, "generated manifest envelope")
    manifest = {"envelope": envelope, "entries": entries}
    _canonical_json_bytes(manifest)
    return manifest


def _reject_duplicate_object_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ManifestError(f"JSON object contains duplicate key: {key}")
        result[key] = value
    return result


def _reject_nonfinite_json_constant(value: str) -> None:
    raise ManifestError(f"JSON contains non-finite number: {value}")


def _reject_json_float(value: str) -> None:
    raise ManifestError(f"JSON contains unsupported floating-point number: {value}")


def _parse_strict_json_object(payload: bytes, label: str) -> dict[str, Any]:
    _require(type(payload) is bytes and len(payload) > 0, f"{label} must be non-empty bytes")
    _require(not payload.startswith(b"\xef\xbb\xbf"), f"{label} must not contain a UTF-8 BOM")
    try:
        text = payload.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise ManifestError(f"{label} is not strict UTF-8") from exc
    try:
        document = json.loads(
            text,
            object_pairs_hook=_reject_duplicate_object_pairs,
            parse_constant=_reject_nonfinite_json_constant,
            parse_float=_reject_json_float,
        )
    except json.JSONDecodeError as exc:
        raise ManifestError(
            f"{label} is invalid at line {exc.lineno} column {exc.colno}"
        ) from exc
    _require(type(document) is dict, f"{label} root must be an object")
    return document


def _atomic_write_new(path: Path, payload: bytes) -> None:
    _require(isinstance(path, Path), "output path must be a pathlib.Path")
    _require(type(payload) is bytes, "output payload must be bytes")
    _require(path.parent.is_dir(), f"output parent directory does not exist: {path.parent}")
    temporary = path.with_name(f".{path.name}.new")
    descriptor: int | None = None
    created_temporary = False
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
        except FileExistsError as exc:
            raise ManifestError(f"refusing to overwrite existing output: {path}") from exc
        except OSError as exc:
            raise ManifestError(f"atomic new-file publication failed: {path}: {exc}") from exc
    except FileExistsError as exc:
        raise ManifestError(f"temporary output already exists: {temporary}") from exc
    finally:
        if descriptor is not None:
            os.close(descriptor)
        if created_temporary:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass


def _sample_build_identity_receipt() -> dict[str, Any]:
    receipt: dict[str, Any] = {
        "build_system": "CMake-Ninja",
        "build_configuration": "synthetic-debug",
        "build_configuration_id": "N/A",
        "cpu2_build_variant": "debug",
        "cmake_build_type": "Debug",
        "resolved_defines": [
            {"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": "0"}
        ],
        "init2_branch": "IDLE_DMA_NVIC_DISABLED",
        "toolchain_id": {
            "vendor": "synthetic-vendor",
            "name": "synthetic-compiler",
            "version": "1",
            "executable_sha256": "1" * 64,
        },
        "source_hash": "2" * 64,
        "canonical_build_recipe_hash": "3" * 64,
        "build_identity_receipt_hash": "0" * 64,
    }
    receipt["build_identity_receipt_hash"] = _sha256_jcs(
        {
            key: value
            for key, value in receipt.items()
            if key != "build_identity_receipt_hash"
        }
    )
    return receipt


def _sample_hook(entry_symbol: str, source_path: str, peripheral: str) -> dict[str, Any]:
    return {
        "activation_kind": "HAL_WEAK_CALLBACK",
        "activation_ordinal": 0,
        "activation_owner_symbol": entry_symbol,
        "activation_source_path": source_path,
        "allowed_callees": ["SafetyAsync_Dispatch"],
        "allowed_side_effects": ["bounded queue write"],
        "coverage_ids": [peripheral],
        "cube_mx_hook": f"USER CODE {entry_symbol}",
        "entry_symbol": entry_symbol,
        "execution_context": "IRQ",
        "gated_action": "safety dispatch",
        "ordinary_action": "ordinary compatible dispatch",
        "owner_generation_receipt": "synthetic owner receipt",
        "peripheral_or_stream": peripheral,
        "pre_early_action": "PRE_EARLY_SUPPRESS",
        "priority": "synthetic priority",
        "queue_capacity": "synthetic bounded capacity",
        "source_path": source_path,
        "trip_policy": "trip before return",
        "wcet_or_max_dispatch_latency": "synthetic bounded latency",
    }


def _sample_input_bundle() -> dict[str, Any]:
    hooks = [
        _sample_hook(
            "SafetyAdc_CompleteCallback",
            "LTD_MAIN_CPU2/Core/Src/stm32h7xx_it.c",
            "ADC",
        ),
        _sample_hook(
            "SafetyTimer_PeriodElapsedCallback",
            "LTD_MAIN_CPU2/Core/Src/main.c",
            "TIM4",
        ),
    ]
    hooks.sort(key=lambda item: (item["entry_symbol"], item["source_path"]))
    compiled_objects = [
        {
            "source_path": "LTD_MAIN_CPU2/Core/Src/main.c",
            "logical_object_path": "$BUILD/LTD_MAIN_CPU2/main.c.obj",
            "object_sha256": "4" * 64,
            "size_bytes": 4096,
        },
        {
            "source_path": "LTD_MAIN_CPU2/Core/Src/stm32h7xx_it.c",
            "logical_object_path": "$BUILD/LTD_MAIN_CPU2/stm32h7xx_it.c.obj",
            "object_sha256": "5" * 64,
            "size_bytes": 8192,
        },
    ]
    compiled_objects.sort(key=lambda item: item["source_path"])
    provenance_records = [
        {
            "entry_symbol": "SafetyAdc_CompleteCallback",
            "linked_symbol": {
                "name": "SafetyAdc_CompleteCallback",
                "object_path": "$BUILD/LTD_MAIN_CPU2/stm32h7xx_it.c.obj",
            },
            "activation_evidence": [
                {
                    "kind": "HAL_WEAK_CALLBACK",
                    "owner_symbol": "SafetyAdc_CompleteCallback",
                    "ordinal": 0,
                }
            ],
        },
        {
            "entry_symbol": "SafetyTimer_PeriodElapsedCallback",
            "linked_symbol": {
                "name": "SafetyTimer_PeriodElapsedCallback",
                "object_path": "$BUILD/LTD_MAIN_CPU2/main.c.obj",
            },
            "activation_evidence": [
                {
                    "kind": "HAL_WEAK_CALLBACK",
                    "owner_symbol": "SafetyTimer_PeriodElapsedCallback",
                    "ordinal": 0,
                }
            ],
        },
    ]
    provenance_records.sort(key=lambda item: item["entry_symbol"])
    return {
        "schema_version": INPUT_SCHEMA_VERSION,
        "generator_binary_sha256": "6" * 64,
        "inventory_input_hash": "7" * 64,
        "build_identity_receipt": _sample_build_identity_receipt(),
        "approved_hook_inventory": hooks,
        "compiled_objects": compiled_objects,
        "provenance_records": provenance_records,
    }


def _expect_rejected(label: str, mutation: Any, negative_checks: list[str]) -> None:
    candidate = _sample_input_bundle()
    mutation(candidate)
    try:
        generate_manifest(candidate)
    except ManifestError:
        negative_checks.append(label)
        return
    raise ManifestError(f"self-test mutation was accepted: {label}")


def run_self_test() -> dict[str, Any]:
    positive_checks: list[str] = []
    negative_checks: list[str] = []
    sample = _sample_input_bundle()
    original = copy.deepcopy(sample)
    first = generate_manifest(sample)
    second = generate_manifest(copy.deepcopy(sample))
    _require(first == second, "self-test deterministic generation failed")
    positive_checks.append("deterministic_generation")
    _require(sample == original, "generate_manifest mutated its input")
    positive_checks.append("caller_input_not_mutated")
    entry_keys = [
        (item["entry_symbol"], item["source_path"], item["peripheral_or_stream"])
        for item in first["entries"]
    ]
    _require(entry_keys == sorted(entry_keys), "self-test entry sorting failed")
    positive_checks.append("canonical_entry_sort")
    drifted = copy.deepcopy(sample)
    drifted["inventory_input_hash"] = "8" * 64
    drifted_manifest = generate_manifest(drifted)
    _require(
        first["envelope"]["manifest_hash"]
        != drifted_manifest["envelope"]["manifest_hash"],
        "self-test input drift did not change manifest hash",
    )
    positive_checks.append("input_drift_changes_manifest")
    hook_drifted = copy.deepcopy(sample)
    hook_drifted["approved_hook_inventory"][0]["ordinary_action"] = (
        "changed ordinary compatible dispatch"
    )
    hook_drifted_manifest = generate_manifest(hook_drifted)
    _require(
        first["envelope"]["entries_hash"]
        != hook_drifted_manifest["envelope"]["entries_hash"],
        "self-test hook drift did not change entries hash",
    )
    positive_checks.append("hook_drift_changes_entries_hash")

    _expect_rejected(
        "reject_duplicate_hook",
        lambda value: value["approved_hook_inventory"].insert(
            1, copy.deepcopy(value["approved_hook_inventory"][0])
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_duplicate_compiled_object",
        lambda value: value["compiled_objects"].insert(
            1, copy.deepcopy(value["compiled_objects"][0])
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_duplicate_provenance",
        lambda value: value["provenance_records"].insert(
            1, copy.deepcopy(value["provenance_records"][0])
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_missing_compiled_object",
        lambda value: value["compiled_objects"].pop(),
        negative_checks,
    )
    _expect_rejected(
        "reject_missing_provenance",
        lambda value: value["provenance_records"].pop(),
        negative_checks,
    )

    def add_extra_compiled(value: dict[str, Any]) -> None:
        value["compiled_objects"].append(
            {
                "source_path": "LTD_MAIN_CPU2/Core/Src/z_extra.c",
                "logical_object_path": "$BUILD/LTD_MAIN_CPU2/z_extra.c.obj",
                "object_sha256": "9" * 64,
                "size_bytes": 1,
            }
        )

    _expect_rejected("reject_extra_compiled_object", add_extra_compiled, negative_checks)

    def add_extra_provenance(value: dict[str, Any]) -> None:
        value["provenance_records"].append(
            {
                "entry_symbol": "ZExtra_Callback",
                "linked_symbol": {"name": "ZExtra_Callback"},
                "activation_evidence": [
                    {
                        "kind": "FUNCTION_POINTER",
                        "owner_symbol": "ZExtra_Callback",
                        "ordinal": 0,
                    }
                ],
            }
        )

    _expect_rejected("reject_extra_provenance", add_extra_provenance, negative_checks)
    _expect_rejected(
        "reject_invalid_hash",
        lambda value: value.__setitem__("generator_binary_sha256", "ABC"),
        negative_checks,
    )
    _expect_rejected(
        "reject_receipt_self_hash_mismatch",
        lambda value: value["build_identity_receipt"].__setitem__("source_hash", "a" * 64),
        negative_checks,
    )
    _expect_rejected(
        "reject_invalid_type",
        lambda value: value["compiled_objects"][0].__setitem__("size_bytes", True),
        negative_checks,
    )
    _expect_rejected(
        "reject_linked_symbol_type",
        lambda value: value["provenance_records"][0].__setitem__(
            "linked_symbol", "SafetyAdc_CompleteCallback"
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_empty_linked_symbol",
        lambda value: value["provenance_records"][0].__setitem__(
            "linked_symbol", {}
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_activation_evidence_type",
        lambda value: value["provenance_records"][0].__setitem__(
            "activation_evidence", {}
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_empty_activation_evidence",
        lambda value: value["provenance_records"][0].__setitem__(
            "activation_evidence", []
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_invalid_activation_kind",
        lambda value: value["approved_hook_inventory"][0].__setitem__(
            "activation_kind", "UNKNOWN_KIND"
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_invalid_activation_ordinal",
        lambda value: value["approved_hook_inventory"][0].__setitem__(
            "activation_ordinal", -1
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_non_jcs_provenance_value",
        lambda value: value["provenance_records"][0]["linked_symbol"].__setitem__(
            "ambiguous", True
        ),
        negative_checks,
    )
    _expect_rejected(
        "reject_extra_field",
        lambda value: value.__setitem__("unexpected", "value"),
        negative_checks,
    )
    _expect_rejected(
        "reject_missing_field",
        lambda value: value.pop("inventory_input_hash"),
        negative_checks,
    )
    _expect_rejected(
        "reject_unsorted_hook_inventory",
        lambda value: value["approved_hook_inventory"].reverse(),
        negative_checks,
    )

    with tempfile.TemporaryDirectory(prefix="a0-async-manifest-") as directory:
        root = Path(directory)
        output = root / "manifest.json"
        payload = _canonical_json_bytes(first)
        _atomic_write_new(output, payload)
        _require(output.read_bytes() == payload, "atomic output differs")
        positive_checks.append("atomic_new_publish")
        try:
            _atomic_write_new(output, b"replacement")
        except ManifestError:
            pass
        else:
            raise ManifestError("existing output was overwritten")
        _require(output.read_bytes() == payload, "existing output content changed")
        _require(not output.with_name(f".{output.name}.new").exists(), "temporary output remains")
        positive_checks.append("existing_output_not_overwritten")

    duplicate_json = b'{"schema_version":1,"schema_version":1}'
    try:
        _parse_strict_json_object(duplicate_json, "self-test JSON")
    except ManifestError:
        negative_checks.append("reject_duplicate_json_key")
    else:
        raise ManifestError("duplicate JSON key was accepted")

    return {
        "schema_version": 1,
        "generator_id": GENERATOR_ID,
        "generator_version": GENERATOR_VERSION,
        "mode": "host_only_synthetic_self_test",
        "positive_checks": positive_checks,
        "negative_checks": negative_checks,
        "positive_count": len(positive_checks),
        "negative_count": len(negative_checks),
        "changes_gate_state": 0,
    }


def _build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate a deterministic A0 asynchronous provenance manifest."
    )
    parser.add_argument("--input", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = _build_argument_parser()
    args = parser.parse_args(argv)
    try:
        if args.self_test:
            _require(args.input is None and args.output is None, "self-test rejects input/output paths")
            _require(args.summary_json, "--self-test requires --summary-json")
            summary = run_self_test()
            print(_canonical_json_bytes(summary).decode("utf-8"))
            return 0
        _require(args.input is not None and args.output is not None, "generation requires --input and --output")
        input_document = _parse_strict_json_object(args.input.read_bytes(), "input JSON")
        manifest = generate_manifest(input_document)
        _atomic_write_new(args.output, _canonical_json_bytes(manifest))
        summary = {
            "schema_version": 1,
            "generator_id": GENERATOR_ID,
            "generator_version": GENERATOR_VERSION,
            "entry_count": manifest["envelope"]["entry_count"],
            "manifest_hash": manifest["envelope"]["manifest_hash"],
        }
        if args.summary_json:
            print(_canonical_json_bytes(summary).decode("utf-8"))
        else:
            print(f"generated manifest {summary['manifest_hash']}")
        return 0
    except (ManifestError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
