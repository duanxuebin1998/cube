#!/usr/bin/env python3
"""Capture one observed, unapproved CMake-Ninja build identity receipt."""

from __future__ import annotations

import argparse
import copy
import hashlib
import importlib.util
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
from collections import Counter, defaultdict, deque
from collections.abc import Mapping, Sequence
from pathlib import Path, PurePosixPath
from typing import Any



try:
    _CONTRACT = _A0_INJECTED_RECEIPT_CONTRACT
except NameError:
    _CONTRACT_PATH = Path(__file__).resolve().with_name(
        "build_identity_receipt_contract.py"
    )
    _CONTRACT_SPEC = importlib.util.spec_from_file_location(
        "a0_build_identity_receipt_contract",
        _CONTRACT_PATH,
    )
    if _CONTRACT_SPEC is None or _CONTRACT_SPEC.loader is None:
        raise ImportError(f"cannot load adjacent receipt contract: {_CONTRACT_PATH}")
    _CONTRACT = importlib.util.module_from_spec(_CONTRACT_SPEC)
    _CONTRACT_SPEC.loader.exec_module(_CONTRACT)
BUILD_IDENTITY_HASH_FIELD = _CONTRACT.BUILD_IDENTITY_HASH_FIELD
ReceiptContractError = _CONTRACT.ReceiptContractError
calculate_receipt_hash = _CONTRACT.calculate_receipt_hash
canonical_json_bytes = _CONTRACT.canonical_json_bytes
validate_build_identity_receipt = _CONTRACT.validate_build_identity_receipt


TOOL_ID = "a0_cmake_build_identity_capture"
TARGET = "LTD_MAIN_CPU2.elf"
RECEIPT_FILE = "observed_build_identity_receipt.json"
REPORT_FILE = "cmake_build_identity_capture_report.json"
REPORT_HASH_FIELD = "capture_report_hash"
ENVIRONMENT_ALLOWLIST = (
    "COMPILER_PATH",
    "CPATH",
    "CPLUS_INCLUDE_PATH",
    "C_INCLUDE_PATH",
    "GCC_EXEC_PREFIX",
    "LANG",
    "LC_ALL",
    "LIBRARY_PATH",
    "OBJC_INCLUDE_PATH",
    "SOURCE_DATE_EPOCH",
    "TZ",
)
PROHIBITED_OUTPUTS = (
    "PLANNED_BUILD_IDENTITY_SET",
    "BUILD_ARTIFACT_RECEIPT",
)
CACHE_KEYS = (
    "ARM_AR",
    "ARM_GCC",
    "ARM_GXX",
    "ARM_OBJCOPY",
    "ARM_OBJDUMP",
    "ARM_SIZE",
    "CMAKE_ASM_FLAGS",
    "CMAKE_ASM_FLAGS_DEBUG",
    "CMAKE_ASM_FLAGS_RELEASE",
    "CMAKE_BUILD_TYPE",
    "CMAKE_C_FLAGS",
    "CMAKE_C_FLAGS_DEBUG",
    "CMAKE_C_FLAGS_RELEASE",
    "CMAKE_COMMAND",
    "CMAKE_EXE_LINKER_FLAGS",
    "CMAKE_EXE_LINKER_FLAGS_DEBUG",
    "CMAKE_EXE_LINKER_FLAGS_RELEASE",
    "CMAKE_GENERATOR",
    "CMAKE_HOME_DIRECTORY",
    "CMAKE_LINKER",
    "CMAKE_MAKE_PROGRAM",
    "CMAKE_NM",
    "CMAKE_PROJECT_NAME",
    "CMAKE_RANLIB",
    "CMAKE_READELF",
    "CMAKE_TOOLCHAIN_FILE",
    "CPU2_BUILD_VARIANT",
)
REQUIRED_CACHE_KEYS = (
    "ARM_GCC",
    "ARM_OBJCOPY",
    "ARM_SIZE",
    "CMAKE_BUILD_TYPE",
    "CMAKE_COMMAND",
    "CMAKE_GENERATOR",
    "CMAKE_HOME_DIRECTORY",
    "CMAKE_LINKER",
    "CMAKE_MAKE_PROGRAM",
    "CMAKE_TOOLCHAIN_FILE",
    "CPU2_BUILD_VARIANT",
)
TOOL_CACHE_KEYS = (
    "ARM_AR",
    "ARM_GCC",
    "ARM_GXX",
    "ARM_OBJCOPY",
    "ARM_OBJDUMP",
    "ARM_SIZE",
    "CMAKE_COMMAND",
    "CMAKE_LINKER",
    "CMAKE_MAKE_PROGRAM",
    "CMAKE_NM",
    "CMAKE_RANLIB",
    "CMAKE_READELF",
)
REQUIRED_GCC_STAGE_PROGRAMS = ("cc1", "as", "collect2", "ld")
SUPPORTED_SOURCE_SUFFIXES = frozenset({".c", ".s"})
SUPPORTED_EXPLICIT_LANGUAGES = frozenset(
    {"c", "assembler", "assembler-with-cpp"}
)
RESPONSE_FILE_ALLOWED_NON_OBJECT_TOKENS = ("-lc", "-lm", "-lnosys")
POSITIVE_CHECKS = (
    "canonical_path_placeholders",
    "cmake_ninja_axes",
    "target_compdb_translation_units_complete",
    "configured_glob_coverage",
    "target_query_object_closure",
    "target_deps_all_valid",
    "product_header_reverse_closure_complete",
    "direct_include_parent_child_graph_complete",
    "preprocessor_trace_environment_sanitized",
    "translation_unit_defines_uniform",
    "compiler_stage_scope_closed",
    "init2_branch_matches_resolved_define",
    "response_file_content_bound",
    "response_file_object_closure_exact",
    "source_and_toolchain_manifests_sorted",
    "compiled_object_manifest_exact_binding",
    "receipt_contract_valid",
    "capture_report_gate_neutral",
    "deterministic_jcs_output",
)
NEGATIVE_MUTATIONS = (
    "reject_non_ninja_generator",
    "reject_invalid_cmake_axis",
    "reject_wrong_translation_unit_count",
    "reject_unexpected_target_entry",
    "reject_query_object_mismatch",
    "reject_missing_target_dependency",
    "reject_invalid_target_dependency",
    "reject_divergent_translation_unit_defines",
    "reject_missing_rx_define",
    "reject_init2_source_contract_drift",
    "reject_response_file_expansion_mismatch",
    "reject_dirty_ninja_dry_run",
    "reject_missing_or_stale_artifact",
    "reject_unmapped_absolute_path",
    "reject_output_directory_outside_evidence_roots",
    "reject_receipt_self_hash_mismatch",
    "reject_unconfigured_glob_source",
    "reject_unresolved_compiler_stage_program",
    "reject_unsupported_compiler_feature",
    "reject_attached_cxx_language_override",
    "reject_lto_compiler_feature",
    "reject_root_prefix_collision",
    "reject_unc_absolute_path",
    "reject_posix_absolute_path",
    "reject_drive_relative_path",
    "reject_candidate_header_dependency",
    "reject_unbound_header_dependency_source",
    "reject_product_header_selection_mismatch",
    "reject_selected_header_missing_from_source_manifest",
    "reject_header_dependency_hash_mismatch",
    "reject_repeated_target_dependency",
    "reject_repository_header_outside_cpu2_product",
    "reject_direct_include_missing_root",
    "reject_direct_include_wrong_translation_unit",
    "reject_direct_include_unreachable_parent",
    "reject_direct_include_candidate_header",
    "reject_direct_include_noncanonical_order",
    "reject_direct_include_reachability_mismatch",
    "reject_direct_include_hash_mismatch",
    "reject_trace_command_shape_or_binding_drift",
    "reject_trace_command_hidden_side_effect_option",
    "reject_trace_unsafe_environment",
    "reject_trace_depth_jump",
    "reject_trace_unexpected_stderr_or_tail",
    "reject_all_header_dependency_hash_mismatch",
    "reject_direct_include_self_edge",
    "reject_direct_include_external_manifest_binding",
    "reject_trace_dependency_source_binding",
    "reject_trace_unsupported_dependency_suffix",
    "reject_response_object_missing",
    "reject_response_object_extra",
    "reject_response_object_duplicate",
    "reject_response_nested_file",
    "reject_response_unknown_positional_input",
    "reject_response_noncanonical_object_path",
    "reject_response_unsupported_option",
    "reject_compiled_object_manifest_missing_entry",
    "reject_compiled_object_manifest_duplicate_entry",
    "reject_compiled_object_manifest_source_swap",
    "reject_compiled_object_manifest_object_path_mismatch",
    "reject_compiled_object_manifest_hash_invalid",
    "reject_compiled_object_manifest_field_type",
    "reject_compiled_object_manifest_size_invalid",
    "reject_compiled_object_manifest_empty",
)
COMPILED_OBJECT_MANIFEST_FIELDS = frozenset(
    {
        "source_path",
        "logical_object_path",
        "object_sha256",
        "size_bytes",
    }
)
REPORT_FIELDS = frozenset(
    {
        "schema_version",
        "capture_kind",
        "approval_state",
        "gate_effect",
        "prohibited_outputs",
        "build_identity_receipt",
        "capture_checks",
        "target_translation_unit_count",
        "normalized_environment",
        "cmake_cache",
        "compile_commands",
        "compiled_object_manifest",
        "header_dependency_closure",
        "link_command",
        "post_build_command",
        "response_file_content",
        "source_manifest",
        "external_toolchain_manifest",
        "tool_versions",
        "artifacts",
        "canonical_build_recipe",
        REPORT_HASH_FIELD,
    }
)
HEADER_DEPENDENCY_CLOSURE_FIELDS = frozenset(
    {
        "schema_version",
        "observation_scope",
        "edge_semantics",
        "product_header_scope",
        "canonicalization",
        "translation_unit_sources",
        "translation_unit_source_count",
        "translation_unit_source_sha256",
        "product_headers",
        "product_header_count",
        "selected_product_header_count",
        "unselected_product_header_count",
        "product_header_inventory_sha256",
        "translation_unit_header_edges",
        "translation_unit_header_edge_count",
        "translation_unit_header_edge_sha256",
        "all_header_edge_semantics",
        "translation_unit_all_header_edges",
        "translation_unit_all_header_edge_count",
        "translation_unit_all_header_edge_sha256",
        "direct_include_observation_scope",
        "direct_include_edge_semantics",
        "direct_include_trace_options",
        "direct_include_roots",
        "direct_include_root_count",
        "direct_include_root_sha256",
        "direct_include_edges",
        "direct_include_edge_count",
        "direct_include_edge_sha256",
    }
)
HEADER_OBSERVATION_SCOPE = "current_cmake_target_ninja_transitive_dependencies"
HEADER_EDGE_SEMANTICS = "translation_unit_to_transitive_header_not_direct_include"
ALL_HEADER_EDGE_SEMANTICS = (
    "translation_unit_to_all_product_and_toolchain_transitive_headers_from_ninja_deps"
)
DIRECT_INCLUDE_OBSERVATION_SCOPE = (
    "same_current_cmake_target_compiler_preprocessor_trace"
)
DIRECT_INCLUDE_EDGE_SEMANTICS = (
    "translation_unit_scoped_parent_to_direct_child_include"
)
DIRECT_INCLUDE_TRACE_OPTIONS = ("-E", "-H")
# 迁移兼容：范围说明保留退役树排除；旧路径和现行测试树均不得归入产品。
PRODUCT_HEADER_SCOPE = (
    "LTD_MAIN_CPU2/**/*.h excluding LTD_MAIN_CPU2/SafetyCandidateValidation/** "
    "and LTD_MAIN_CPU2/tests/safety/**"
)
HEADER_CANONICALIZATION = (
    "RFC8785 JCS SHA-256 over each Unicode-code-point-sorted array"
)
DEFINE_PATTERN = re.compile(
    r"(?:^|\s)-D([A-Za-z_][A-Za-z0-9_]*)(?:=([^\s]+))?"
)
INCLUDE_PATTERN = re.compile(r"(?:^|\s)-I([^\s]+)")
DEP_HEADER_PATTERN = re.compile(
    r"^(.+): #deps ([0-9]+), deps mtime ([0-9]+) \(([^)]+)\)$"
)
CACHE_PATTERN = re.compile(r"^([^:#=]+):([^=]*)=(.*)$")
DIRECT_INCLUDE_TRACE_PATTERN = re.compile(r"^(\.+) (.+)$")
DIRECT_INCLUDE_GUARD_TRAILER = "Multiple include guards may be useful for:"
DIRECT_INCLUDE_ALLOWED_OPTIONS = frozenset(
    {
        "-Wall",
        "-fdata-sections",
        "-fexec-charset=GBK",
        "-ffunction-sections",
        "-g",
        "-g0",
        "-g3",
        "-mthumb",
        "-O3",
        "-Og",
        "-Os",
    }
)
DIRECT_INCLUDE_ALLOWED_PREFIXES = (
    "-D",
    "-I",
    "-mcpu=",
    "-mfloat-abi=",
    "-mfpu=",
    "-std=",
)
DIRECT_INCLUDE_TRACE_ENVIRONMENT_ALLOWLIST = (
    *ENVIRONMENT_ALLOWLIST,
    "SystemRoot",
    "WINDIR",
)
DIRECT_INCLUDE_REJECTED_ENVIRONMENT = (
    "COMPILER_PATH",
    "DEPENDENCIES_OUTPUT",
    "GCC_EXEC_PREFIX",
    "SUNPRO_DEPENDENCIES",
)


class CaptureError(ValueError):
    """Raised when a build observation is incomplete or ambiguous."""


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise CaptureError(message)


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _run(
    argv: Sequence[str],
    *,
    cwd: Path,
    allow_stderr: bool = False,
    limit: int = 64 * 1024 * 1024,
) -> str:
    try:
        completed = subprocess.run(
            list(argv),
            cwd=cwd,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=60,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise CaptureError(f"command failed to execute: {argv[0]}") from exc
    _require(completed.returncode == 0, f"command returned {completed.returncode}: {argv[0]}")
    _require(len(completed.stdout) <= limit, f"command stdout exceeds limit: {argv[0]}")
    _require(len(completed.stderr) <= limit, f"command stderr exceeds limit: {argv[0]}")
    try:
        stdout = completed.stdout.decode("utf-8", errors="strict")
        stderr = completed.stderr.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise CaptureError(f"command output is not UTF-8: {argv[0]}") from exc
    if not allow_stderr:
        _require(stderr == "", f"command emitted stderr: {argv[0]}")
        return stdout
    if stdout != "" and stderr != "":
        return f"{stdout.rstrip()}\n{stderr}"
    return stdout if stdout != "" else stderr


def _strict_json(text: str, label: str) -> Any:
    def reject_constant(value: str) -> None:
        raise CaptureError(f"{label} contains non-finite number: {value}")

    def object_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        result: dict[str, Any] = {}
        for key, value in pairs:
            _require(key not in result, f"{label} repeats key: {key}")
            result[key] = value
        return result

    try:
        return json.loads(
            text,
            object_pairs_hook=object_pairs,
            parse_constant=reject_constant,
        )
    except json.JSONDecodeError as exc:
        raise CaptureError(f"{label} is not valid JSON") from exc


def _is_relative_to(path: Path, parent: Path) -> bool:
    try:
        path.relative_to(parent)
    except ValueError:
        return False
    return True


class PathNormalizer:
    """Replace input roots with stable evidence placeholders."""

    def __init__(
        self,
        roots: Sequence[tuple[Path, str]],
        aliases: Sequence[tuple[str, str]] = (),
    ) -> None:
        values: list[tuple[str, str]] = []
        for root, marker in roots:
            resolved = root.resolve(strict=True)
            values.append((resolved.as_posix().rstrip("/"), marker))
        values.extend((source.replace("\\", "/").rstrip("/"), target) for source, target in aliases)
        self._values = sorted(values, key=lambda item: len(item[0]), reverse=True)

    def text(self, value: str) -> str:
        result = value.replace("\\", "/")
        for source, marker in self._values:
            result = re.sub(
                rf"{re.escape(source)}(?=/|$)",
                marker,
                result,
                flags=re.IGNORECASE,
            )
        allow_cmd_switches = (
            re.match(
                r'(?i)^"?\$SYSTEM_ROOT/System32/cmd\.exe"?(?:\s|$)',
                result,
            )
            is not None
        )
        _require(
            not _contains_unmapped_absolute_path(result, allow_cmd_switches),
            f"unmapped absolute path remains: {result}",
        )
        return result

    def path(self, value: Path) -> str:
        return self.text(value.resolve(strict=True).as_posix())


def _contains_unmapped_absolute_path(
    value: str,
    allow_cmd_switches: bool = False,
) -> bool:
    """Conservatively reject absolute path forms left after root mapping."""

    normalized = value.replace("\\", "/")
    if "//" in normalized:
        return True
    tokens = re.split(r"[\s\"'();]+", normalized)
    for token in tokens:
        if token == "":
            continue
        if re.search(r"(?i)[a-z]:", token) is not None:
            return True
        if allow_cmd_switches and token in {"/C", "/D"}:
            continue
        if token.startswith(("/", "@/")):
            return True
        if re.search(r"[=,@]/", token) is not None:
            return True
        if re.match(r"^-[A-Za-z][A-Za-z0-9-]*/", token) is not None:
            return True
    return False


def _parse_cache(path: Path) -> dict[str, dict[str, str]]:
    result: dict[str, dict[str, str]] = {}
    try:
        text = path.read_text(encoding="utf-8", errors="strict")
    except (OSError, UnicodeError) as exc:
        raise CaptureError("cannot read CMakeCache.txt as UTF-8") from exc
    for line in text.splitlines():
        match = CACHE_PATTERN.fullmatch(line)
        if match is None:
            continue
        key, value_type, value = match.groups()
        _require(key not in result, f"CMake cache key repeats: {key}")
        result[key] = {"type": value_type, "value": value}
    for key in REQUIRED_CACHE_KEYS:
        _require(key in result, f"required CMake cache key is missing: {key}")
    return result


def _cache_value(cache: Mapping[str, Mapping[str, str]], key: str) -> str:
    _require(key in cache, f"required CMake cache key is missing: {key}")
    return str(cache[key]["value"])


def _validate_axes(
    cache: Mapping[str, Mapping[str, str]], repo_root: Path
) -> tuple[str, str]:
    _require(_cache_value(cache, "CMAKE_GENERATOR") == "Ninja", "CMake generator is not Ninja")
    variant = _cache_value(cache, "CPU2_BUILD_VARIANT").lower()
    build_type = _cache_value(cache, "CMAKE_BUILD_TYPE")
    _require(variant in {"debug", "release"}, "CPU2_BUILD_VARIANT is invalid")
    _require(build_type in {"Debug", "Release"}, "CMAKE_BUILD_TYPE is invalid")
    home = Path(_cache_value(cache, "CMAKE_HOME_DIRECTORY")).resolve(strict=True)
    _require(home == (repo_root / "LTD_MAIN_CPU2").resolve(strict=True), "CMake home differs from CPU2 source root")
    return variant, build_type


def _load_target_compdb(ninja: Path, build_dir: Path, expanded: bool) -> list[dict[str, str]]:
    argv = [str(ninja), "-C", str(build_dir), "-t", "compdb-targets"]
    if expanded:
        argv.append("-x")
    argv.append(TARGET)
    value = _strict_json(_run(argv, cwd=build_dir), "Ninja target compdb")
    _require(isinstance(value, list), "Ninja target compdb must be an array")
    result: list[dict[str, str]] = []
    expected_fields = frozenset({"directory", "command", "file", "output"})
    for index, item in enumerate(value):
        _require(isinstance(item, dict), f"compdb[{index}] must be an object")
        _require(frozenset(item) == expected_fields, f"compdb[{index}] fields differ")
        _require(all(type(item[field]) is str for field in expected_fields), f"compdb[{index}] fields must be text")
        result.append({field: str(item[field]) for field in expected_fields})
    return result


def _partition_compdb(entries: Sequence[Mapping[str, str]]) -> tuple[list[dict[str, str]], dict[str, str]]:
    objects: list[dict[str, str]] = []
    links: list[dict[str, str]] = []
    for entry in entries:
        output = str(entry["output"]).replace("\\", "/")
        copied = dict(entry)
        if output.endswith(".obj"):
            objects.append(copied)
        elif output == TARGET:
            links.append(copied)
        else:
            raise CaptureError(f"unexpected target compdb output: {output}")
    _require(len(objects) > 0, "target compdb contains no translation units")
    _require(len(links) == 1, "target compdb must contain exactly one link command")
    outputs = [item["output"].replace("\\", "/") for item in objects]
    _require(len(outputs) == len(set(outputs)), "target compdb repeats an object output")
    objects.sort(key=lambda item: item["output"].replace("\\", "/"))
    return objects, links[0]


def _validate_expanded_compdb(
    normal_objects: Sequence[Mapping[str, str]],
    expanded_entries: Sequence[Mapping[str, str]],
) -> dict[str, str]:
    expanded_objects, expanded_link = _partition_compdb(expanded_entries)
    _require(len(expanded_objects) == len(normal_objects), "expanded compdb translation-unit count differs")
    for normal, expanded in zip(normal_objects, expanded_objects, strict=True):
        _require(normal == expanded, "expanded compdb changed a compile command")
    return expanded_link


def _parse_query_objects(text: str) -> list[str]:
    lines = text.splitlines()
    _require(len(lines) >= 4 and lines[0].strip() == f"{TARGET}:", "Ninja query target differs")
    input_indexes = [index for index, line in enumerate(lines) if line.startswith("  input: ")]
    _require(len(input_indexes) == 1, "Ninja query input rule is ambiguous")
    objects: list[str] = []
    for line in lines[input_indexes[0] + 1 :]:
        if line.startswith("  outputs:"):
            break
        if line.startswith("    "):
            value = line.strip().replace("\\", "/")
            _require(value.endswith(".obj"), f"Ninja query contains non-object input: {value}")
            objects.append(value)
    _require(len(objects) > 0, "Ninja query contains no object inputs")
    _require(len(objects) == len(set(objects)), "Ninja query repeats an object input")
    return objects


def _parse_target_deps(text: str, target_objects: Sequence[str]) -> dict[str, list[str]]:
    wanted = {item.replace("\\", "/") for item in target_objects}
    blocks: dict[str, tuple[int, str, list[str]]] = {}
    current: str | None = None
    for line in text.splitlines():
        match = DEP_HEADER_PATTERN.fullmatch(line)
        if match is not None:
            key = match.group(1).replace("\\", "/")
            current = key if key in wanted else None
            if current is not None:
                _require(current not in blocks, f"Ninja deps repeats target object: {current}")
                blocks[current] = (int(match.group(2)), match.group(4), [])
            continue
        if current is not None and line.startswith("    "):
            blocks[current][2].append(line.strip())
    _require(frozenset(blocks) == frozenset(wanted), "Ninja deps target object set differs")
    result: dict[str, list[str]] = {}
    for key in sorted(blocks):
        expected_count, status, dependencies = blocks[key]
        _require(status == "VALID", f"Ninja deps status is not VALID: {key}")
        _require(expected_count == len(dependencies), f"Ninja deps count differs: {key}")
        _require(len(dependencies) > 0, f"Ninja deps is empty: {key}")
        _require(len(dependencies) == len(set(dependencies)), f"Ninja deps repeats an input: {key}")
        result[key] = dependencies
    return result


def _extract_defines(command: str) -> list[dict[str, str]]:
    return [
        {"name": match.group(1), "value": match.group(2) if match.group(2) is not None else "1"}
        for match in DEFINE_PATTERN.finditer(command)
    ]


def _uniform_defines(objects: Sequence[Mapping[str, str]]) -> list[dict[str, str]]:
    sequences = [_extract_defines(str(item["command"])) for item in objects]
    _require(len(sequences) > 0 and len(sequences[0]) > 0, "compile commands contain no -D definitions")
    baseline = sequences[0]
    _require(all(item == baseline for item in sequences), "translation-unit -D sequences differ")
    names = [item["name"] for item in baseline]
    _require(len(names) == len(set(names)), "compile command repeats a -D name")
    return sorted(copy.deepcopy(baseline), key=lambda item: item["name"])


def _resolve_current_rx_define(
    defines: list[dict[str, str]],
    variant: str,
    usart_source: Path,
    build_config_header: Path,
    objects: Sequence[Mapping[str, str]],
    deps: Mapping[str, Sequence[str]],
    build: Path,
    compiler: Path,
) -> list[dict[str, str]]:
    rx_name = "CPU2_USART1_COMMAND_RX_ENABLED"
    values = {item["name"]: item["value"] for item in defines}
    if not build_config_header.exists():
        return defines
    _require(rx_name not in values, "header-based RX configuration has an explicit command-line override")

    expected = "1" if variant == "debug" else "0"
    _require(
        values.get("DEBUG") == "1" if variant == "debug" else "DEBUG" not in values,
        "header-based RX configuration disagrees with the build variant's DEBUG define",
    )
    source_path = usart_source.resolve(strict=True)
    header_path = build_config_header.resolve(strict=True)
    usart_entries = [
        entry for entry in objects if _entry_path(str(entry["file"]), build) == source_path
    ]
    _require(len(usart_entries) == 1, "RX source is not a unique target compile command")
    entry = usart_entries[0]
    object_name = str(entry["output"]).replace("\\", "/")
    _require(
        header_path in _trace_dependency_headers(deps[object_name], build, source_path),
        "RX configuration header is absent from the validated USART1 dependency closure",
    )
    trace, source, cwd = _preprocessor_trace_argv(entry, build, compiler)
    output_index = trace.index("-o")
    _require(
        trace[output_index + 2:] == [*DIRECT_INCLUDE_TRACE_OPTIONS, str(source)],
        "RX preprocessor argument shape changed",
    )
    try:
        completed = subprocess.run(
            [*trace[:output_index], "-E", "-dM", str(source)],
            cwd=cwd,
            env=_preprocessor_trace_environment(),
            check=False,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=60,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise CaptureError("RX macro preprocessing failed to execute") from exc
    _require(
        completed.returncode == 0 and completed.stderr == b"",
        "RX macro preprocessing reported an error or warning",
    )
    observed = re.findall(rb"(?m)^#define CPU2_USART1_COMMAND_RX_ENABLED[ \t]+([^\r\n]+)\r?$", completed.stdout)
    _require(observed == [f"{expected}U".encode("ascii")], "resolved header RX define differs from build variant")
    return sorted([*defines, {"name": rx_name, "value": expected}], key=lambda item: item["name"])


def _resolve_init2_branch(
    defines: Sequence[Mapping[str, str]], variant: str, usart_source: Path
) -> str:
    values = {str(item["name"]): str(item["value"]) for item in defines}
    _require("CPU2_USART1_COMMAND_RX_ENABLED" in values, "resolved RX define is missing")
    expected_value = "1" if variant == "debug" else "0"
    _require(values["CPU2_USART1_COMMAND_RX_ENABLED"] == expected_value, "resolved RX define differs from build variant")
    try:
        text = usart_source.read_text(encoding="utf-8", errors="strict")
    except (OSError, UnicodeError) as exc:
        raise CaptureError("cannot read usart.c as UTF-8") from exc
    _validate_init2_source_contract(text)
    return "RX_DMA_ENABLED" if expected_value == "1" else "IDLE_DMA_NVIC_DISABLED"


def _validate_init2_source_contract(text: str) -> None:
    start_marker = "/* USER CODE BEGIN USART1_Init 2 */"
    end_marker = "/* USER CODE END USART1_Init 2 */"
    _require(text.count(start_marker) == 1 and text.count(end_marker) == 1, "USART1 Init2 markers differ")
    block = text.split(start_marker, 1)[1].split(end_marker, 1)[0]
    required_fragments = (
        "#if CPU2_USART1_COMMAND_RX_ENABLED",
        "CPU2_UartRestartRxDMA(&huart1)",
        "#else",
        "__HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE)",
        "HAL_UART_DMAStop(&huart1)",
        "HAL_NVIC_DisableIRQ(USART1_IRQn)",
        "#endif",
    )
    positions = [block.find(fragment) for fragment in required_fragments]
    _require(all(index >= 0 for index in positions), "USART1 Init2 source contract is incomplete")
    _require(positions == sorted(positions), "USART1 Init2 source contract order differs")


def _extract_response_file_content(normal: str, expanded: str) -> tuple[str, str]:
    matches = list(re.finditer(r"@([^\s\"]+)", normal))
    _require(len(matches) == 1, "link command must contain one response file")
    match = matches[0]
    prefix = normal[: match.start()]
    suffix = normal[match.end() :]
    _require(expanded.startswith(prefix), "expanded link command prefix differs")
    _require(expanded.endswith(suffix), "expanded link command suffix differs")
    end = len(expanded) - len(suffix) if suffix != "" else len(expanded)
    content = expanded[len(prefix) : end]
    _require(content != "" and "@" not in content, "expanded response-file content is invalid")
    return match.group(1), content


def _parse_target_build_variables(path: Path) -> dict[str, str]:
    text = path.read_text(encoding="utf-8", errors="strict")
    marker = f"build {TARGET} "
    starts = [index for index, line in enumerate(text.splitlines()) if line.startswith(marker)]
    _require(len(starts) == 1, "build.ninja target statement is ambiguous")
    lines = text.splitlines()
    result: dict[str, str] = {}
    for line in lines[starts[0] + 1 :]:
        if line == "":
            break
        match = re.fullmatch(r"  ([A-Z0-9_]+) = (.*)", line)
        if match is not None:
            _require(match.group(1) not in result, f"target build variable repeats: {match.group(1)}")
            result[match.group(1)] = match.group(2)
    for key in ("LINK_FLAGS", "LINK_LIBRARIES", "POST_BUILD", "RSP_FILE", "TARGET_FILE"):
        _require(key in result and result[key] != "", f"target build variable is missing: {key}")
    _require(result["TARGET_FILE"] == TARGET, "target build variable names a different target")
    return result


def _split_command(command: str) -> list[str]:
    try:
        values = shlex.split(command, posix=False)
    except ValueError as exc:
        raise CaptureError("command line quoting is invalid") from exc
    _require(len(values) > 0, "command line is empty")
    return values


def _entry_path(value: str, build_dir: Path) -> Path:
    path = Path(value)
    if not path.is_absolute():
        path = build_dir / path
    return path.resolve(strict=True)


def _collect_dependency_paths(
    deps: Mapping[str, Sequence[str]], build_dir: Path
) -> set[Path]:
    result: set[Path] = set()
    for dependencies in deps.values():
        for value in dependencies:
            result.add(_entry_path(value, build_dir))
    return result


def _canonical_json_sha256(value: Any) -> str:
    return hashlib.sha256(canonical_json_bytes(value)).hexdigest()


def _product_header_paths(repo_root: Path) -> tuple[Path, ...]:
    cpu2_root = (repo_root / "LTD_MAIN_CPU2").resolve(strict=True)
    # 迁移兼容：退役目录允许不存在，但旧树与现行测试树仍都必须排除。
    candidate_roots = tuple(
        (cpu2_root / relative).resolve(strict=False)
        for relative in ("SafetyCandidateValidation", "tests/safety")
    )
    paths = {
        path.resolve(strict=True)
        for path in cpu2_root.rglob("*")
        if path.is_file()
        and path.suffix.lower() == ".h"
        and not any(
            _is_relative_to(path.resolve(strict=True), candidate_root)
            for candidate_root in candidate_roots
        )
    }
    return tuple(sorted(paths, key=lambda path: path.as_posix()))


def _strip_outer_quotes(value: str) -> str:
    if len(value) >= 2 and value[0] == '"' and value[-1] == '"':
        return value[1:-1]
    return value


def _preprocessor_trace_argv(
    entry: Mapping[str, str],
    build_dir: Path,
    compiler: Path,
) -> tuple[list[str], Path, Path]:
    command = _split_command(str(entry["command"]))
    argv = [_strip_outer_quotes(value) for value in command]
    source = _entry_path(str(entry["file"]), build_dir)
    output = _entry_path(str(entry["output"]), build_dir)
    working_directory = _entry_path(str(entry["directory"]), build_dir)
    _require(
        working_directory == build_dir.resolve(strict=True),
        "compile command working directory differs from the build directory",
    )
    _require(len(argv) >= 5, "compile command is too short for tracing")
    _require(
        Path(argv[0]).resolve(strict=True) == compiler.resolve(strict=True),
        "compile command compiler differs from CMake cache",
    )
    _require(
        not any(token.startswith("@") for token in argv),
        "compile command response file is unsupported for tracing",
    )
    _require(
        argv.count("-c") == 1 and argv.count("-o") == 1,
        "compile command must contain one -c and one -o",
    )
    _require(
        argv.count("-MD") == 1
        and argv.count("-MT") == 1
        and argv.count("-MF") == 1,
        "compile command dependency options differ from the CMake shape",
    )
    _require(
        argv[-2] == "-c"
        and _entry_path(argv[-1], working_directory) == source,
        "compile command must end with its bound -c source",
    )
    output_index = argv.index("-o")
    _require(
        output_index + 1 < len(argv)
        and _entry_path(argv[output_index + 1], working_directory) == output,
        "compile command output differs from compdb output",
    )
    md_index = argv.index("-MD")
    mt_index = argv.index("-MT")
    mf_index = argv.index("-MF")
    _require(
        md_index + 1 == mt_index
        and mt_index + 2 == mf_index
        and mf_index + 2 == output_index,
        "compile command dependency option order differs",
    )
    _require(
        _entry_path(argv[mt_index + 1], working_directory) == output,
        "compile command dependency target differs from compdb output",
    )
    dependency_file = Path(f"{output}.d").resolve(strict=False)
    recorded_dependency_file = Path(argv[mf_index + 1])
    if not recorded_dependency_file.is_absolute():
        recorded_dependency_file = working_directory / recorded_dependency_file
    _require(
        recorded_dependency_file.resolve(strict=False) == dependency_file,
        "compile command dependency file differs from compdb output",
    )
    dependency_indexes = {
        md_index,
        mt_index,
        mt_index + 1,
        mf_index,
        mf_index + 1,
    }
    output_indexes = {output_index, output_index + 1}
    source_indexes = {len(argv) - 2, len(argv) - 1}
    language_indexes: set[int] = set()
    if "-x" in argv:
        _require(argv.count("-x") == 1, "compile command repeats -x")
        language_index = argv.index("-x")
        _require(
            language_index + 1 < len(argv)
            and argv[language_index + 1] in SUPPORTED_EXPLICIT_LANGUAGES,
            "compile command has an unsupported explicit language",
        )
        language_indexes.update((language_index, language_index + 1))
    ignored_indexes = dependency_indexes | output_indexes | source_indexes | language_indexes
    for index, token in enumerate(argv[1:], start=1):
        if index in ignored_indexes:
            continue
        _require(
            token in DIRECT_INCLUDE_ALLOWED_OPTIONS
            or (
                token.startswith(DIRECT_INCLUDE_ALLOWED_PREFIXES)
                and token not in {"-D", "-I"}
            ),
            f"compile command contains an unsupported trace option: {token}",
        )
    rewritten = [
        token for index, token in enumerate(argv) if index not in dependency_indexes
    ]
    output_index = rewritten.index("-o")
    rewritten[output_index + 1] = os.devnull
    rewritten[-2:] = [*DIRECT_INCLUDE_TRACE_OPTIONS, str(source)]
    return rewritten, source, working_directory


def _preprocessor_trace_environment() -> dict[str, str]:
    for key in DIRECT_INCLUDE_REJECTED_ENVIRONMENT:
        _require(
            os.environ.get(key, "") == "",
            f"preprocessor trace environment variable is unsafe: {key}",
        )
    return {
        key: os.environ[key]
        for key in DIRECT_INCLUDE_TRACE_ENVIRONMENT_ALLOWLIST
        if key in os.environ and key not in DIRECT_INCLUDE_REJECTED_ENVIRONMENT
    }


def _run_preprocessor_trace(argv: Sequence[str], cwd: Path) -> str:
    try:
        completed = subprocess.run(
            list(argv),
            cwd=cwd,
            check=False,
            env=_preprocessor_trace_environment(),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=60,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise CaptureError(
            f"preprocessor trace failed to execute: {argv[0]}"
        ) from exc
    _require(
        completed.returncode == 0,
        f"preprocessor trace returned {completed.returncode}: {argv[0]}",
    )
    _require(
        completed.stdout == b"",
        "preprocessor trace unexpectedly emitted stdout",
    )
    _require(
        len(completed.stderr) <= 64 * 1024 * 1024,
        "preprocessor trace stderr exceeds limit",
    )
    try:
        return completed.stderr.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise CaptureError("preprocessor trace is not UTF-8") from exc


def _parse_direct_include_trace(
    text: str,
    source: Path,
    working_directory: Path,
) -> tuple[tuple[Path, Path, Path], ...]:
    stack = [source.resolve(strict=True)]
    edges: set[tuple[Path, Path, Path]] = set()
    traced_children: set[Path] = set()
    trailer_headers: set[Path] = set()
    trailer_seen = False
    for line in text.splitlines():
        if line == "":
            continue
        if trailer_seen:
            _require(
                DIRECT_INCLUDE_TRACE_PATTERN.fullmatch(line) is None,
                "preprocessor trace resumed after its include-guard trailer",
            )
            try:
                trailer_header = _entry_path(line, working_directory)
            except OSError as exc:
                raise CaptureError(
                    f"preprocessor trace trailer path cannot be resolved: {line}"
                ) from exc
            _require(
                trailer_header.is_file()
                and trailer_header.suffix.lower() == ".h"
                and trailer_header in traced_children,
                "preprocessor trace trailer names an untraced non-header",
            )
            _require(
                trailer_header not in trailer_headers,
                "preprocessor trace trailer repeats a header",
            )
            trailer_headers.add(trailer_header)
            continue
        if line == DIRECT_INCLUDE_GUARD_TRAILER:
            _require(
                not trailer_seen,
                "preprocessor trace include-guard trailer repeats",
            )
            trailer_seen = True
            continue
        match = DIRECT_INCLUDE_TRACE_PATTERN.fullmatch(line)
        _require(match is not None, f"preprocessor trace line is invalid: {line}")
        depth = len(match.group(1))
        _require(
            depth >= 1 and depth <= len(stack),
            "preprocessor trace depth is discontinuous",
        )
        try:
            child = _entry_path(match.group(2), working_directory)
        except OSError as exc:
            raise CaptureError(
                f"preprocessor trace header cannot be resolved: {match.group(2)}"
            ) from exc
        _require(
            child.is_file() and child.suffix.lower() == ".h",
            f"preprocessor trace child is not a header: {child}",
        )
        stack = stack[:depth]
        parent = stack[depth - 1]
        edges.add((source, parent, child))
        traced_children.add(child)
        stack.append(child)
    return tuple(
        sorted(
            edges,
            key=lambda item: tuple(path.as_posix() for path in item),
        )
    )


def _trace_dependency_headers(
    dependencies: Sequence[str],
    build_dir: Path,
    source: Path,
) -> set[Path]:
    paths = [_entry_path(value, build_dir) for value in dependencies]
    dependency_sources = [
        path for path in paths if path.suffix.lower() in SUPPORTED_SOURCE_SUFFIXES
    ]
    _require(
        dependency_sources == [source],
        f"Ninja deps source binding differs: {source}",
    )
    unsupported = [
        path
        for path in paths
        if path.suffix.lower() not in SUPPORTED_SOURCE_SUFFIXES | {".h"}
    ]
    _require(
        not unsupported,
        f"Ninja deps contains an unsupported dependency suffix: {unsupported[:1]}",
    )
    return {path for path in paths if path.suffix.lower() == ".h"}


def _capture_direct_include_graph(
    build_dir: Path,
    objects: Sequence[Mapping[str, str]],
    deps: Mapping[str, Sequence[str]],
    normalizer: PathNormalizer,
    compiler: Path,
) -> tuple[list[str], list[dict[str, str]]]:
    roots: list[str] = []
    edge_paths: set[tuple[Path, Path, Path]] = set()
    for entry in objects:
        object_name = str(entry["output"]).replace("\\", "/")
        _require(
            object_name in deps,
            f"preprocessor trace object is absent from Ninja deps: {object_name}",
        )
        argv, source, working_directory = _preprocessor_trace_argv(
            entry,
            build_dir,
            compiler,
        )
        traced = _parse_direct_include_trace(
            _run_preprocessor_trace(argv, working_directory),
            source,
            working_directory,
        )
        traced_headers = {child for _root, _parent, child in traced}
        dependency_headers = _trace_dependency_headers(
            deps[object_name],
            build_dir,
            source,
        )
        _require(
            traced_headers == dependency_headers,
            f"preprocessor trace differs from Ninja deps: {source}",
        )
        roots.append(normalizer.path(source))
        edge_paths.update(traced)
    roots.sort()
    _require(
        len(roots) == len(set(roots)),
        "preprocessor trace repeats a translation-unit root",
    )
    edges = [
        {
            "source": normalizer.path(source),
            "parent": normalizer.path(parent),
            "child": normalizer.path(child),
        }
        for source, parent, child in edge_paths
    ]
    edges.sort(key=lambda item: (item["source"], item["parent"], item["child"]))
    return roots, edges


def _direct_include_reachable_headers(
    roots: Sequence[str],
    edges: Sequence[Mapping[str, str]],
) -> set[tuple[str, str]]:
    adjacency: dict[tuple[str, str], set[str]] = defaultdict(set)
    for item in edges:
        adjacency[(str(item["source"]), str(item["parent"]))].add(
            str(item["child"])
        )
    reachable_pairs: set[tuple[str, str]] = set()
    for source in roots:
        reachable = {source}
        pending = deque([source])
        while pending:
            parent = pending.popleft()
            for child in adjacency[(source, parent)]:
                if child not in reachable:
                    reachable.add(child)
                    pending.append(child)
        source_edges = [
            item for item in edges if str(item["source"]) == source
        ]
        _require(
            all(str(item["parent"]) in reachable for item in source_edges),
            f"direct-include graph contains an unreachable parent: {source}",
        )
        reachable_pairs.update(
            (source, value) for value in reachable if value != source
        )
    return reachable_pairs


def _assert_header_dependency_closure(closure: Mapping[str, Any]) -> None:
    _require(
        frozenset(closure) == HEADER_DEPENDENCY_CLOSURE_FIELDS,
        "header dependency closure fields differ",
    )
    _require(
        type(closure["schema_version"]) is int
        and closure["schema_version"] == 3,
        "header dependency closure schema differs",
    )
    fixed_text = {
        "observation_scope": HEADER_OBSERVATION_SCOPE,
        "edge_semantics": HEADER_EDGE_SEMANTICS,
        "product_header_scope": PRODUCT_HEADER_SCOPE,
        "canonicalization": HEADER_CANONICALIZATION,
        "all_header_edge_semantics": ALL_HEADER_EDGE_SEMANTICS,
        "direct_include_observation_scope": DIRECT_INCLUDE_OBSERVATION_SCOPE,
        "direct_include_edge_semantics": DIRECT_INCLUDE_EDGE_SEMANTICS,
    }
    for field, expected in fixed_text.items():
        _require(
            type(closure[field]) is str and closure[field] == expected,
            f"header dependency closure {field} differs",
        )
    _require(
        closure["direct_include_trace_options"]
        == list(DIRECT_INCLUDE_TRACE_OPTIONS),
        "header dependency closure direct-include trace options differ",
    )

    sources = closure["translation_unit_sources"]
    _require(
        type(sources) is list
        and len(sources) > 0
        and all(type(value) is str for value in sources),
        "header dependency closure translation-unit sources are invalid",
    )
    _require(
        sources == sorted(sources) and len(sources) == len(set(sources)),
        "header dependency closure translation-unit sources are not canonical",
    )
    direct_roots = closure["direct_include_roots"]
    _require(
        type(direct_roots) is list
        and all(type(value) is str for value in direct_roots)
        and direct_roots == sources,
        "direct-include roots differ from translation-unit sources",
    )
    source_prefix = "$REPO/LTD_MAIN_CPU2/"
    # 迁移兼容：历史报告中的旧候选前缀同样拒绝，防止重新归入产品闭包。
    candidate_prefixes = (
        "$REPO/LTD_MAIN_CPU2/SafetyCandidateValidation/",
        "$REPO/LTD_MAIN_CPU2/tests/safety/",
    )
    _require(
        all(
            value.startswith(source_prefix)
            and not value.startswith(candidate_prefixes)
            and Path(value).suffix.lower() in SUPPORTED_SOURCE_SUFFIXES
            for value in sources
        ),
        "header dependency closure contains an invalid translation unit",
    )

    product_headers = closure["product_headers"]
    _require(
        type(product_headers) is list and len(product_headers) > 0,
        "header dependency closure product-header inventory is invalid",
    )
    header_paths: list[str] = []
    recorded_consumers: dict[str, int] = {}
    recorded_selections: dict[str, str] = {}
    for item in product_headers:
        _require(
            type(item) is dict
            and set(item) == {"path", "selection", "transitive_consumer_count"},
            "header dependency closure product-header record is invalid",
        )
        path = item["path"]
        selection = item["selection"]
        consumer_count = item["transitive_consumer_count"]
        _require(
            type(path) is str
            and path.startswith(source_prefix)
            and not path.startswith(candidate_prefixes)
            and path.lower().endswith(".h"),
            "header dependency closure contains an invalid product header",
        )
        _require(
            selection
            in {"selected_by_this_identity", "not_selected_by_this_identity"},
            "header dependency closure product-header selection is invalid",
        )
        _require(
            type(consumer_count) is int and consumer_count >= 0,
            "header dependency closure consumer count is invalid",
        )
        header_paths.append(path)
        recorded_consumers[path] = consumer_count
        recorded_selections[path] = selection
    _require(
        header_paths == sorted(header_paths)
        and len(header_paths) == len(set(header_paths)),
        "header dependency closure product headers are not canonical",
    )

    edges = closure["translation_unit_header_edges"]
    _require(
        type(edges) is list,
        "header dependency closure translation-unit edges are invalid",
    )
    edge_keys: list[tuple[str, str]] = []
    consumers: Counter[str] = Counter()
    for item in edges:
        _require(
            type(item) is dict and set(item) == {"source", "header"},
            "header dependency closure edge record is invalid",
        )
        source = item["source"]
        header = item["header"]
        _require(
            type(source) is str
            and source in sources
            and type(header) is str
            and header in recorded_consumers,
            "header dependency closure edge is outside its inventories",
        )
        edge_keys.append((source, header))
        consumers[header] += 1
    _require(
        edge_keys == sorted(edge_keys) and len(edge_keys) == len(set(edge_keys)),
        "header dependency closure edges are not canonical",
    )

    all_edges = closure["translation_unit_all_header_edges"]
    _require(
        type(all_edges) is list,
        "all-header dependency edge array is invalid",
    )
    all_edge_keys: list[tuple[str, str]] = []
    for item in all_edges:
        _require(
            type(item) is dict and set(item) == {"source", "header"},
            "all-header dependency edge record is invalid",
        )
        source = item["source"]
        header = item["header"]
        _require(
            type(source) is str
            and source in sources
            and type(header) is str
            and header.endswith(".h")
            and (
                header in recorded_consumers
                or (
                    header.startswith("$TOOLCHAIN/")
                    and all(
                        part not in {"", ".", ".."}
                        for part in header[len("$TOOLCHAIN/") :].split("/")
                    )
                )
            ),
            "all-header dependency edge escapes its inventories",
        )
        all_edge_keys.append((source, header))
    _require(
        all_edge_keys == sorted(all_edge_keys)
        and len(all_edge_keys) == len(set(all_edge_keys)),
        "all-header dependency edges are not canonical",
    )
    _require(
        [item for item in all_edge_keys if item[1] in recorded_consumers]
        == edge_keys,
        "product-header edges differ from the all-header dependency subset",
    )

    selected_count = 0
    for path in header_paths:
        actual_count = consumers[path]
        expected_selection = (
            "selected_by_this_identity"
            if actual_count > 0
            else "not_selected_by_this_identity"
        )
        _require(
            recorded_consumers[path] == actual_count
            and recorded_selections[path] == expected_selection,
            "header dependency closure product-header selection differs",
        )
        if actual_count > 0:
            selected_count += 1

    integer_fields = (
        "translation_unit_source_count",
        "product_header_count",
        "selected_product_header_count",
        "unselected_product_header_count",
        "translation_unit_header_edge_count",
        "translation_unit_all_header_edge_count",
        "direct_include_root_count",
        "direct_include_edge_count",
    )
    _require(
        all(type(closure[field]) is int for field in integer_fields),
        "header dependency closure count type differs",
    )
    _require(
        closure["translation_unit_source_count"] == len(sources)
        and closure["product_header_count"] == len(product_headers)
        and closure["selected_product_header_count"] == selected_count
        and closure["unselected_product_header_count"]
        == len(product_headers) - selected_count
        and closure["translation_unit_header_edge_count"] == len(edges)
        and closure["translation_unit_all_header_edge_count"] == len(all_edges)
        and closure["direct_include_root_count"] == len(direct_roots)
        and closure["direct_include_edge_count"]
        == len(closure["direct_include_edges"]),
        "header dependency closure counts differ",
    )
    _require(
        closure["translation_unit_source_sha256"]
        == _canonical_json_sha256(sources)
        and closure["product_header_inventory_sha256"]
        == _canonical_json_sha256(product_headers)
        and closure["translation_unit_header_edge_sha256"]
        == _canonical_json_sha256(edges)
        and closure["translation_unit_all_header_edge_sha256"]
        == _canonical_json_sha256(all_edges)
        and closure["direct_include_root_sha256"]
        == _canonical_json_sha256(direct_roots)
        and closure["direct_include_edge_sha256"]
        == _canonical_json_sha256(closure["direct_include_edges"]),
        "header dependency closure hash differs",
    )

    def validate_direct_header(value: Any) -> str:
        _require(
            type(value) is str
            and "\\" not in value
            and value.endswith(".h"),
            "direct-include graph contains a noncanonical header path",
        )
        if value.startswith(source_prefix):
            _require(
                value in recorded_consumers
                and not value.startswith(candidate_prefixes),
                "direct-include graph contains an unknown product header",
            )
        else:
            _require(
                value.startswith("$TOOLCHAIN/")
                and all(
                    part not in {"", ".", ".."}
                    for part in value[len("$TOOLCHAIN/") :].split("/")
                ),
                "direct-include graph header escapes normalized roots",
            )
        return value

    direct_edges = closure["direct_include_edges"]
    _require(type(direct_edges) is list, "direct-include edge array is invalid")
    direct_keys: list[tuple[str, str, str]] = []
    for item in direct_edges:
        _require(
            type(item) is dict
            and set(item) == {"source", "parent", "child"},
            "direct-include edge record is invalid",
        )
        source = item["source"]
        parent = item["parent"]
        child = item["child"]
        _require(
            type(source) is str and source in direct_roots,
            "direct-include edge uses an unknown translation unit",
        )
        if parent != source:
            validate_direct_header(parent)
        validate_direct_header(child)
        _require(parent != child, "direct-include graph contains a self edge")
        direct_keys.append((source, parent, child))
    _require(
        direct_keys == sorted(direct_keys)
        and len(direct_keys) == len(set(direct_keys)),
        "direct-include edges are not canonical",
    )
    reachable = _direct_include_reachable_headers(direct_roots, direct_edges)
    _require(
        reachable == set(all_edge_keys),
        "direct-include reachability differs from all Ninja header dependencies",
    )
    reachable_product = {pair for pair in reachable if pair[1] in recorded_consumers}
    _require(
        reachable_product == set(edge_keys),
        "direct-include reachability differs from transitive header closure",
    )


def _build_header_dependency_closure(
    repo_root: Path,
    build_dir: Path,
    objects: Sequence[Mapping[str, str]],
    deps: Mapping[str, Sequence[str]],
    normalizer: PathNormalizer,
    compiler: Path,
) -> dict[str, Any]:
    repo = repo_root.resolve(strict=True)
    cpu2_root = (repo_root / "LTD_MAIN_CPU2").resolve(strict=True)
    # 迁移兼容：退役目录允许不存在，但旧树与现行测试树仍都必须排除。
    candidate_roots = tuple(
        (cpu2_root / relative).resolve(strict=False)
        for relative in ("SafetyCandidateValidation", "tests/safety")
    )
    object_sources: dict[str, Path] = {}
    for entry in objects:
        object_name = str(entry["output"]).replace("\\", "/")
        source = _entry_path(str(entry["file"]), build_dir)
        _require(
            _is_relative_to(source, cpu2_root)
            and not any(
                _is_relative_to(source, candidate_root)
                for candidate_root in candidate_roots
            )
            and source.suffix.lower() in SUPPORTED_SOURCE_SUFFIXES,
            f"header dependency source is outside the CPU2 product: {source}",
        )
        _require(
            object_name not in object_sources,
            f"header dependency object repeats: {object_name}",
        )
        object_sources[object_name] = source
    _require(
        frozenset(object_sources) == frozenset(deps),
        "header dependency object set differs from target deps",
    )
    _require(
        len(object_sources) == len(set(object_sources.values())),
        "header dependency closure compiles one source more than once",
    )

    product_header_paths = _product_header_paths(repo_root)
    product_header_set = set(product_header_paths)
    edge_paths: set[tuple[Path, Path]] = set()
    all_edge_paths: set[tuple[Path, Path]] = set()
    for object_name, dependencies in deps.items():
        source = object_sources[object_name]
        for value in dependencies:
            dependency = _entry_path(value, build_dir)
            if dependency.suffix.lower() != ".h":
                continue
            _require(
                not any(
                    _is_relative_to(dependency, candidate_root)
                    for candidate_root in candidate_roots
                ),
                f"candidate-only header entered product deps: {dependency}",
            )
            if _is_relative_to(dependency, repo):
                _require(
                    _is_relative_to(dependency, cpu2_root),
                    f"repository header is outside the CPU2 product: {dependency}",
                )
            if _is_relative_to(dependency, cpu2_root):
                _require(
                    dependency in product_header_set,
                    f"CPU2 product header is outside the inventory: {dependency}",
                )
                edge_paths.add((source, dependency))
            all_edge_paths.add((source, dependency))

    sources = sorted(normalizer.path(path) for path in object_sources.values())
    edges = [
        {"source": normalizer.path(source), "header": normalizer.path(header)}
        for source, header in edge_paths
    ]
    edges.sort(key=lambda item: (item["source"], item["header"]))
    all_edges = [
        {"source": normalizer.path(source), "header": normalizer.path(header)}
        for source, header in all_edge_paths
    ]
    all_edges.sort(key=lambda item: (item["source"], item["header"]))
    direct_roots, direct_edges = _capture_direct_include_graph(
        build_dir,
        objects,
        deps,
        normalizer,
        compiler,
    )
    consumer_counts = Counter(item["header"] for item in edges)
    product_headers = []
    for path in product_header_paths:
        normalized = normalizer.path(path)
        count = consumer_counts[normalized]
        product_headers.append(
            {
                "path": normalized,
                "selection": (
                    "selected_by_this_identity"
                    if count > 0
                    else "not_selected_by_this_identity"
                ),
                "transitive_consumer_count": count,
            }
        )
    product_headers.sort(key=lambda item: item["path"])
    selected_count = sum(
        1
        for item in product_headers
        if item["selection"] == "selected_by_this_identity"
    )
    closure: dict[str, Any] = {
        "schema_version": 3,
        "observation_scope": HEADER_OBSERVATION_SCOPE,
        "edge_semantics": HEADER_EDGE_SEMANTICS,
        "product_header_scope": PRODUCT_HEADER_SCOPE,
        "canonicalization": HEADER_CANONICALIZATION,
        "translation_unit_sources": sources,
        "translation_unit_source_count": len(sources),
        "translation_unit_source_sha256": _canonical_json_sha256(sources),
        "product_headers": product_headers,
        "product_header_count": len(product_headers),
        "selected_product_header_count": selected_count,
        "unselected_product_header_count": len(product_headers) - selected_count,
        "product_header_inventory_sha256": _canonical_json_sha256(
            product_headers
        ),
        "translation_unit_header_edges": edges,
        "translation_unit_header_edge_count": len(edges),
        "translation_unit_header_edge_sha256": _canonical_json_sha256(edges),
        "all_header_edge_semantics": ALL_HEADER_EDGE_SEMANTICS,
        "translation_unit_all_header_edges": all_edges,
        "translation_unit_all_header_edge_count": len(all_edges),
        "translation_unit_all_header_edge_sha256": _canonical_json_sha256(
            all_edges
        ),
        "direct_include_observation_scope": DIRECT_INCLUDE_OBSERVATION_SCOPE,
        "direct_include_edge_semantics": DIRECT_INCLUDE_EDGE_SEMANTICS,
        "direct_include_trace_options": list(DIRECT_INCLUDE_TRACE_OPTIONS),
        "direct_include_roots": direct_roots,
        "direct_include_root_count": len(direct_roots),
        "direct_include_root_sha256": _canonical_json_sha256(direct_roots),
        "direct_include_edges": direct_edges,
        "direct_include_edge_count": len(direct_edges),
        "direct_include_edge_sha256": _canonical_json_sha256(direct_edges),
    }
    _assert_header_dependency_closure(closure)
    return closure


def _configured_glob_sources(repo_root: Path) -> set[Path]:
    cpu2 = repo_root / "LTD_MAIN_CPU2"
    paths = {
        *(cpu2 / "Core" / "Src").glob("*.c"),
        *(cpu2 / "Services").rglob("*.c"),
        *(cpu2 / "Drivers" / "STM32F4xx_HAL_Driver" / "Src").glob("*.c"),
        *(cpu2 / "BSP" / "Peripherals" / "src").glob("*.c"),
    }
    return {path.resolve(strict=True) for path in paths}


def _validate_configure_glob_coverage(
    repo_root: Path,
    build_dir: Path,
    objects: Sequence[Mapping[str, str]],
) -> None:
    expected = _configured_glob_sources(repo_root)
    actual = {_entry_path(str(item["file"]), build_dir) for item in objects}
    missing = sorted(path.as_posix() for path in expected - actual)
    _require(not missing, f"configured target omits globbed source: {missing}")


def _validate_supported_compiler_features(
    objects: Sequence[Mapping[str, str]],
    expanded_link_command: str,
) -> None:
    """Fail closed until extra GCC frontends and LTO stages are bound."""

    command_tokens: list[list[str]] = []
    for item in objects:
        suffix = Path(str(item["file"])).suffix.lower()
        _require(
            suffix in SUPPORTED_SOURCE_SUFFIXES,
            f"unsupported translation-unit suffix: {suffix}",
        )
        tokens = [token.strip('"') for token in _split_command(str(item["command"]))]
        _require(
            not any(token.startswith("@") for token in tokens),
            "compile response files require explicit expansion",
        )
        index = 0
        while index < len(tokens):
            token = tokens[index]
            if token == "-x":
                _require(index + 1 < len(tokens), "compiler -x lacks its language")
                language = tokens[index + 1]
                _require(
                    language in SUPPORTED_EXPLICIT_LANGUAGES,
                    f"unsupported explicit compiler language: {language}",
                )
                index += 2
                continue
            if token.startswith("-x") and len(token) > 2:
                language = token[2:]
                _require(
                    language in SUPPORTED_EXPLICIT_LANGUAGES,
                    f"unsupported explicit compiler language: {language}",
                )
            index += 1
        command_tokens.append(tokens)
    command_tokens.append(
        [token.strip('"') for token in _split_command(expanded_link_command)]
    )
    for tokens in command_tokens:
        _require(
            not any(token == "-flto" or token.startswith("-flto=") for token in tokens),
            "LTO requires additional compiler-stage binding",
        )


def _manifest_entries(
    paths: Sequence[Path] | set[Path],
    *,
    kind: str,
    normalizer: PathNormalizer,
) -> list[dict[str, str]]:
    result = [
        {"kind": kind, "path": normalizer.path(path), "sha256": _sha256_file(path)}
        for path in paths
    ]
    result.sort(key=lambda item: (item["path"], item["kind"]))
    _require(len(result) == len({item["path"] for item in result}), f"{kind} manifest repeats a path")
    return result


def _tool_version(path: Path, cwd: Path) -> str:
    output = _run([str(path), "--version"], cwd=cwd, allow_stderr=True, limit=1024 * 1024)
    lines = [line.strip() for line in output.splitlines() if line.strip() != ""]
    _require(len(lines) > 0, f"tool version is empty: {path.name}")
    return lines[0]


def _collect_tools(
    cache: Mapping[str, Mapping[str, str]], normalizer: PathNormalizer, cwd: Path
) -> tuple[list[dict[str, str]], list[Path]]:
    by_path: dict[Path, str] = {}
    for key in TOOL_CACHE_KEYS:
        if key not in cache:
            continue
        value = _cache_value(cache, key)
        if value == "" or value.endswith("-NOTFOUND"):
            continue
        path = Path(value).resolve(strict=True)
        _require(path.is_file(), f"tool path is not a file: {key}")
        by_path.setdefault(path, key)
    result = []
    for path, name in by_path.items():
        normalized_path = normalizer.path(path)
        result.append(
            {
                "name": name,
                "path": normalized_path,
                "version": _tool_version(path, cwd),
                "executable_sha256": _sha256_file(path),
            }
        )
    result.sort(key=lambda item: (item["path"], item["name"]))
    return result, list(by_path)


def _compiler_query(
    compiler: Path, flags: Sequence[str], name: str, cwd: Path
) -> Path:
    output = _run(
        [str(compiler), *flags, f"-print-file-name={name}"],
        cwd=cwd,
        limit=1024 * 1024,
    ).strip()
    _require(output != "" and output != name, f"compiler did not resolve external input: {name}")
    path = Path(output).resolve(strict=True)
    _require(path.is_file(), f"resolved external input is not a file: {name}")
    return path


def _resolve_compiler_program_output(output: str, name: str) -> Path:
    value = output.strip()
    _require(value != "" and value != name, f"compiler did not resolve stage program: {name}")
    path = Path(value)
    _require(path.is_absolute(), f"compiler stage program is not absolute: {name}")
    resolved = path.resolve(strict=True)
    _require(resolved.is_file(), f"compiler stage program is not a file: {name}")
    return resolved


def _compiler_program_query(
    compiler: Path,
    flags: Sequence[str],
    name: str,
    cwd: Path,
) -> Path:
    output = _run(
        [str(compiler), *flags, f"-print-prog-name={name}"],
        cwd=cwd,
        limit=1024 * 1024,
    )
    return _resolve_compiler_program_output(output, name)


def _collect_external_inputs(
    dependency_paths: set[Path],
    repo_root: Path,
    compiler: Path,
    compile_command: str,
    expanded_link_command: str,
    tool_paths: Sequence[Path],
    expected_linker: Path,
    command_shell: Path,
    normalizer: PathNormalizer,
    cwd: Path,
) -> tuple[list[dict[str, str]], set[Path]]:
    entries: dict[Path, str] = {}
    for path in dependency_paths:
        if not _is_relative_to(path, repo_root):
            entries[path] = "header"
    flags: list[str] = []
    for token in _split_command(compile_command):
        stripped = token.strip('"')
        if stripped == "-mthumb" or stripped.startswith(("-mcpu=", "-mfpu=", "-mfloat-abi=")):
            flags.append(stripped)
    _require(len(flags) >= 4, "compiler architecture flags are incomplete")
    specs = re.findall(r"--specs=([^\s]+)", expanded_link_command)
    _require(len(specs) == 1, "link command must name exactly one specs file")
    query_flags = [*flags, f"--specs={specs[0]}"]
    libraries = sorted(set(re.findall(r"(?:^|\s)-l([^\s]+)", expanded_link_command)))
    _require(len(libraries) > 0, "link command contains no libraries")
    for library in libraries:
        entries[_compiler_query(compiler, query_flags, f"lib{library}.a", cwd)] = "library"
    entries[_compiler_query(compiler, query_flags, specs[0], cwd)] = "specs"
    for name in ("libgcc.a", "crt0.o", "crtbegin.o", "crtend.o"):
        entries[_compiler_query(compiler, query_flags, name, cwd)] = "runtime"
    compiler_stages = {
        name: _compiler_program_query(compiler, query_flags, name, cwd)
        for name in REQUIRED_GCC_STAGE_PROGRAMS
    }
    toolchain_root = compiler.parent.parent.resolve(strict=True)
    _require(
        all(_is_relative_to(path, toolchain_root) for path in compiler_stages.values()),
        "GCC driver resolved a stage program outside the toolchain root",
    )
    resolved_expected_linker = expected_linker.resolve(strict=True)
    _require(
        _is_relative_to(resolved_expected_linker, toolchain_root)
        and resolved_expected_linker.is_file(),
        "CMake linker is outside the toolchain root",
    )
    _require(
        _tool_version(compiler_stages["ld"], cwd)
        == _tool_version(resolved_expected_linker, cwd),
        "GCC driver linker version differs from the CMake linker",
    )
    for path in compiler_stages.values():
        entries[path] = "compiler_stage"
    entries[command_shell.resolve(strict=True)] = "command_shell"
    for path in tool_paths:
        entries[path] = "tool"
    result = [
        {"kind": kind, "path": normalizer.path(path), "sha256": _sha256_file(path)}
        for path, kind in entries.items()
    ]
    result.sort(key=lambda item: (item["path"], item["kind"]))
    _require(len(result) == len({item["path"] for item in result}), "external manifest repeats a path")
    return result, set(entries)


def _normalize_cache(
    cache: Mapping[str, Mapping[str, str]], normalizer: PathNormalizer
) -> list[dict[str, str]]:
    result: list[dict[str, str]] = []
    for key in CACHE_KEYS:
        if key not in cache:
            continue
        item = cache[key]
        result.append(
            {
                "name": key,
                "type": str(item["type"]),
                "value": normalizer.text(str(item["value"])),
            }
        )
    return result


def _normalize_environment(normalizer: PathNormalizer) -> list[dict[str, str]]:
    environment = {key.upper(): value for key, value in os.environ.items()}
    return [
        {"name": key, "value": normalizer.text(environment.get(key, ""))}
        for key in ENVIRONMENT_ALLOWLIST
    ]


def _normalize_compile_commands(
    objects: Sequence[Mapping[str, str]],
    build_dir: Path,
    normalizer: PathNormalizer,
) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    for entry in objects:
        directory = Path(str(entry["directory"])).resolve(strict=True)
        _require(directory == build_dir, "compile command working directory differs")
        source = _entry_path(str(entry["file"]), build_dir)
        output = _entry_path(str(entry["output"]), build_dir)
        _require(source.is_file() and output.is_file(), "compile input or object output is missing")
        command = str(entry["command"])
        ordered_defines = _extract_defines(command)
        ordered_includes = [normalizer.text(match.group(1)) for match in INCLUDE_PATTERN.finditer(command)]
        result.append(
            {
                "working_directory": normalizer.path(directory),
                "source": normalizer.path(source),
                "output": normalizer.path(output),
                "argv": [
                    token.strip('"')
                    for token in _split_command(normalizer.text(command))
                ],
                "ordered_defines": ordered_defines,
                "ordered_include_paths": ordered_includes,
            }
        )
    result.sort(key=lambda item: str(item["output"]))
    return result


def _canonical_repo_source_path(value: Any) -> str:
    _require(type(value) is str, "compiled object manifest field type invalid")
    path = PurePosixPath(value)
    _require(
        value.startswith("LTD_MAIN_CPU2/")
        and "\\" not in value
        and not path.is_absolute()
        and path.as_posix() == value
        and all(part not in {"", ".", ".."} for part in path.parts),
        "compiled object manifest source path invalid",
    )
    return value


def _canonical_logical_object_path(value: Any) -> str:
    _require(type(value) is str, "compiled object manifest field type invalid")
    _require(
        value.startswith("$BUILD/") and "\\" not in value,
        "compiled object manifest object path invalid",
    )
    relative = value.removeprefix("$BUILD/")
    path = PurePosixPath(relative)
    _require(
        relative != ""
        and not path.is_absolute()
        and path.as_posix() == relative
        and path.suffix.lower() in {".o", ".obj"}
        and all(part not in {"", ".", ".."} for part in path.parts),
        "compiled object manifest object path invalid",
    )
    return value


def _assert_compiled_object_manifest(
    manifest: Any,
    compile_commands: Any,
) -> None:
    _require(
        type(compile_commands) is list and compile_commands,
        "capture report compile commands are invalid",
    )
    expected: dict[str, str] = {}
    expected_objects: set[str] = set()
    for command in compile_commands:
        _require(type(command) is dict, "capture report compile commands are invalid")
        source = command.get("source")
        logical_object = command.get("output")
        _require(
            type(source) is str and source.startswith("$REPO/"),
            "capture report compile command source is invalid",
        )
        source_path = _canonical_repo_source_path(source.removeprefix("$REPO/"))
        logical_object_path = _canonical_logical_object_path(logical_object)
        _require(
            source_path not in expected and logical_object_path not in expected_objects,
            "capture report compile command binding repeats",
        )
        expected[source_path] = logical_object_path
        expected_objects.add(logical_object_path)

    _require(
        type(manifest) is list and manifest,
        "compiled object manifest missing or empty",
    )
    source_paths: list[str] = []
    logical_object_paths: list[str] = []
    for entry in manifest:
        _require(
            type(entry) is dict and set(entry) == COMPILED_OBJECT_MANIFEST_FIELDS,
            "compiled object manifest entry fields changed",
        )
        _require(
            type(entry["source_path"]) is str
            and type(entry["logical_object_path"]) is str
            and type(entry["object_sha256"]) is str
            and type(entry["size_bytes"]) is int,
            "compiled object manifest field type invalid",
        )
        source_path = _canonical_repo_source_path(entry["source_path"])
        logical_object_path = _canonical_logical_object_path(
            entry["logical_object_path"]
        )
        _require(
            re.fullmatch(r"[0-9a-f]{64}", entry["object_sha256"]) is not None,
            "compiled object manifest hash invalid",
        )
        _require(
            entry["size_bytes"] > 0,
            "compiled object manifest size invalid",
        )
        source_paths.append(source_path)
        logical_object_paths.append(logical_object_path)

    _require(
        len(source_paths) == len(set(source_paths))
        and len(logical_object_paths) == len(set(logical_object_paths)),
        "compiled object manifest entry repeats",
    )
    _require(
        len(manifest) == len(expected),
        "compiled object manifest coverage differs",
    )
    for source_path, logical_object_path in zip(
        source_paths,
        logical_object_paths,
        strict=True,
    ):
        _require(
            expected.get(source_path) == logical_object_path,
            "compiled object manifest source/object binding differs",
        )
    _require(
        source_paths == sorted(source_paths, key=lambda item: item.encode("utf-8")),
        "compiled object manifest ordering differs",
    )
    _require(
        set(source_paths) == set(expected),
        "compiled object manifest coverage differs",
    )


def _response_file_token_value(raw_token: str) -> str:
    _require(raw_token != "", "response file contains an empty token")
    if raw_token.startswith('"') or raw_token.endswith('"'):
        _require(
            len(raw_token) >= 2
            and raw_token.startswith('"')
            and raw_token.endswith('"')
            and '"' not in raw_token[1:-1],
            "response file token quoting is ambiguous",
        )
        value = raw_token[1:-1]
    else:
        _require('"' not in raw_token, "response file token quoting is ambiguous")
        value = raw_token
    _require(value != "", "response file contains an empty token")
    return value


def _canonical_response_object_path(value: str) -> str:
    _require(
        "\\" not in value and "@" not in value,
        "response file object path is not canonical",
    )
    if value.startswith("$BUILD/"):
        relative = value.removeprefix("$BUILD/")
    else:
        _require("$" not in value, "response file object path uses an unknown root")
        relative = value
    path = PurePosixPath(relative)
    _require(
        relative != ""
        and not path.is_absolute()
        and path.as_posix() == relative
        and path.suffix.lower() in {".o", ".obj"}
        and all(part not in {"", ".", ".."} and ":" not in part for part in path.parts),
        "response file object path is not canonical",
    )
    return f"$BUILD/{relative}"


def _assert_response_file_object_closure(
    response_file_content: Any,
    compile_commands: Any,
    compiled_object_manifest: Any,
) -> None:
    _require(
        type(response_file_content) is str
        and response_file_content != ""
        and all(ord(character) >= 0x20 for character in response_file_content),
        "response file content must be non-empty single-line text",
    )
    try:
        raw_tokens = shlex.split(response_file_content, posix=False)
    except ValueError as exc:
        raise CaptureError("response file content cannot be tokenized") from exc
    _require(raw_tokens, "response file content contains no tokens")

    response_objects: list[str] = []
    non_object_tokens: list[str] = []
    for raw_token in raw_tokens:
        value = _response_file_token_value(raw_token)
        _require("@" not in value, "response file contains a nested response file")
        if value.startswith("-"):
            non_object_tokens.append(value)
            continue
        suffix = PurePosixPath(value.replace("\\", "/")).suffix.lower()
        _require(
            suffix in {".o", ".obj"},
            f"response file contains an unknown positional input: {value}",
        )
        response_objects.append(_canonical_response_object_path(value))

    _require(
        tuple(non_object_tokens) == RESPONSE_FILE_ALLOWED_NON_OBJECT_TOKENS,
        "response file non-object input sequence differs",
    )
    response_counter = Counter(response_objects)
    _require(response_counter, "response file contains no object inputs")
    _require(
        all(count == 1 for count in response_counter.values()),
        "response file repeats an object input",
    )

    _require(
        type(compile_commands) is list and compile_commands,
        "capture report compile commands are invalid",
    )
    compile_objects: list[str] = []
    for command in compile_commands:
        _require(
            type(command) is dict,
            "capture report compile commands are invalid",
        )
        compile_objects.append(
            _canonical_logical_object_path(command.get("output"))
        )
    _require(
        type(compiled_object_manifest) is list and compiled_object_manifest,
        "compiled object manifest missing or empty",
    )
    manifest_objects: list[str] = []
    for entry in compiled_object_manifest:
        _require(
            type(entry) is dict,
            "compiled object manifest entry fields changed",
        )
        manifest_objects.append(
            _canonical_logical_object_path(entry.get("logical_object_path"))
        )
    compile_counter = Counter(compile_objects)
    manifest_counter = Counter(manifest_objects)
    _require(
        all(count == 1 for count in compile_counter.values())
        and all(count == 1 for count in manifest_counter.values()),
        "compile output or compiled object manifest repeats an object path",
    )
    _require(
        compile_counter == manifest_counter,
        "compile output object closure differs from compiled object manifest",
    )
    _require(
        response_counter == compile_counter,
        "response file object closure differs from compile outputs: "
        f"missing={sorted((compile_counter - response_counter).elements())}, "
        f"extra={sorted((response_counter - compile_counter).elements())}",
    )


def _collect_compiled_object_manifest(
    objects: Sequence[Mapping[str, str]],
    repo_root: Path,
    build_dir: Path,
    normalizer: PathNormalizer,
) -> list[dict[str, Any]]:
    manifest: list[dict[str, Any]] = []
    for entry in objects:
        source = _entry_path(str(entry["file"]), build_dir)
        object_path = _entry_path(str(entry["output"]), build_dir)
        _require(
            _is_relative_to(source, repo_root),
            "compiled translation unit is outside the repository",
        )
        source_path = source.relative_to(repo_root).as_posix()
        _canonical_repo_source_path(source_path)
        stat = object_path.stat()
        _require(stat.st_size > 0, "compiled translation-unit object is empty")
        manifest.append(
            {
                "source_path": source_path,
                "logical_object_path": normalizer.path(object_path),
                "object_sha256": _sha256_file(object_path),
                "size_bytes": stat.st_size,
            }
        )
    manifest.sort(key=lambda item: item["source_path"].encode("utf-8"))
    return manifest


def _validate_no_work_output(output: str) -> None:
    lines = [line.strip() for line in output.splitlines() if line.strip() != ""]
    if lines and lines[0].startswith("ninja: Entering directory "):
        lines = lines[1:]
    clean = ["ninja: no work to do."]
    cmake_glob_dry_run = [
        "[0/2] Re-checking globbed directories...",
        "[1/2] Re-running CMake...",
    ]
    _require(
        lines == clean or lines == cmake_glob_dry_run,
        "Ninja dry run schedules compile, link, or an unknown command",
    )


def _validate_no_work(ninja: Path, build_dir: Path) -> None:
    output = _run([str(ninja), "-C", str(build_dir), "-n", TARGET], cwd=build_dir)
    _validate_no_work_output(output)


def _validate_generator_freshness(build_ninja: Path, inputs: Sequence[Path]) -> None:
    _require(build_ninja.is_file(), "build.ninja is missing")
    generated_at = build_ninja.stat().st_mtime_ns
    _require(
        generated_at >= max(path.stat().st_mtime_ns for path in inputs),
        "build.ninja is older than a configure input",
    )


def _collect_artifacts(
    build_dir: Path,
    variant: str,
    object_paths: Sequence[Path],
    source_paths: Sequence[Path] | set[Path],
    normalizer: PathNormalizer,
) -> list[dict[str, Any]]:
    upper = variant.upper()
    paths = (
        build_dir / TARGET,
        build_dir / "LTD_MAIN_CPU2.map",
        build_dir / f"LTD_MAIN_CPU2_{upper}.hex",
        build_dir / f"LTD_MAIN_CPU2_{upper}.bin",
    )
    for path in paths:
        _require(path.is_file() and path.stat().st_size > 0, f"required artifact is missing or empty: {path.name}")
    latest_input = max(
        path.stat().st_mtime_ns for path in (*object_paths, *source_paths)
    )
    elf_mtime = paths[0].stat().st_mtime_ns
    _require(elf_mtime >= latest_input, "ELF is older than a target object or repository input")
    _require(paths[1].stat().st_mtime_ns >= latest_input, "MAP is older than a target object or repository input")
    _require(paths[2].stat().st_mtime_ns >= elf_mtime, "HEX is older than the ELF")
    _require(paths[3].stat().st_mtime_ns >= elf_mtime, "BIN is older than the ELF")
    return [
        {
            "path": normalizer.path(path),
            "sha256": _sha256_file(path),
            "size_bytes": path.stat().st_size,
        }
        for path in paths
    ]


def _validate_output_dir(repo_root: Path, output_dir: Path) -> Path:
    repo = repo_root.resolve(strict=True)
    resolved = output_dir.resolve(strict=False)
    allowed = False
    for name in ("tmp", "outputs"):
        root = (repo / name).resolve(strict=True)
        if _is_relative_to(resolved, root):
            relative = resolved.relative_to(root)
            allowed = len(relative.parts) >= 1
            if allowed:
                break
    _require(allowed, "output directory must be below repo tmp/<task> or outputs/<task>")
    return resolved


def _write_outputs(output_dir: Path, receipt: Mapping[str, Any], report: Mapping[str, Any]) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    payloads = (
        (output_dir / RECEIPT_FILE, canonical_json_bytes(receipt)),
        (output_dir / REPORT_FILE, canonical_json_bytes(report)),
    )
    temporary: list[tuple[Path, Path]] = []
    try:
        for target, data in payloads:
            with tempfile.NamedTemporaryFile(dir=output_dir, prefix=f".{target.name}.", delete=False) as stream:
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
                temporary.append((Path(stream.name), target))
        for source, target in temporary:
            os.replace(source, target)
    finally:
        for source, _target in temporary:
            if source.exists():
                source.unlink()


def _assert_report(report: Mapping[str, Any]) -> None:
    _require(frozenset(report) == REPORT_FIELDS, "capture report fields differ")
    _require(
        type(report["schema_version"]) is int and report["schema_version"] == 3,
        "capture report schema differs",
    )
    _require(report["capture_kind"] == "CMAKE_BUILD_IDENTITY_OBSERVATION", "capture kind differs")
    _require(report["approval_state"] == "observed_unapproved", "capture approval state differs")
    _require(report["gate_effect"] == "none", "capture gate effect differs")
    _require(tuple(report["prohibited_outputs"]) == PROHIBITED_OUTPUTS, "prohibited output list differs")
    _require(
        report["capture_checks"] == list(POSITIVE_CHECKS),
        "capture check list differs",
    )
    closure = report["header_dependency_closure"]
    _require(
        isinstance(closure, Mapping),
        "capture report lacks its header dependency closure",
    )
    _assert_header_dependency_closure(closure)
    _require(
        type(report["target_translation_unit_count"]) is int
        and report["target_translation_unit_count"]
        == closure["translation_unit_source_count"],
        "capture report translation-unit count differs from header closure",
    )
    compile_commands = report["compile_commands"]
    _require(
        type(compile_commands) is list
        and all(type(item) is dict for item in compile_commands),
        "capture report compile commands are invalid",
    )
    _require(
        all(type(item.get("source")) is str for item in compile_commands),
        "capture report compile command lacks a source",
    )
    compile_sources = sorted(str(item["source"]) for item in compile_commands)
    _require(
        compile_sources == closure["translation_unit_sources"],
        "capture report compile sources differ from header closure",
    )
    _assert_compiled_object_manifest(
        report["compiled_object_manifest"],
        compile_commands,
    )
    _assert_response_file_object_closure(
        report["response_file_content"],
        compile_commands,
        report["compiled_object_manifest"],
    )
    source_manifest = report["source_manifest"]
    _require(
        type(source_manifest) is list
        and all(type(item) is dict for item in source_manifest),
        "capture report source manifest is invalid",
    )
    manifest_paths = {item.get("path") for item in source_manifest}
    selected_headers = {
        item["path"]
        for item in closure["product_headers"]
        if item["selection"] == "selected_by_this_identity"
    }
    _require(
        set(closure["translation_unit_sources"]) | selected_headers
        <= manifest_paths,
        "capture report header closure is not bound by the source manifest",
    )
    external_manifest = report["external_toolchain_manifest"]
    _require(
        type(external_manifest) is list
        and all(type(item) is dict for item in external_manifest),
        "capture report external toolchain manifest is invalid",
    )
    external_paths = {item.get("path") for item in external_manifest}
    direct_nodes = set(closure["direct_include_roots"])
    for item in closure["direct_include_edges"]:
        direct_nodes.update((item["parent"], item["child"]))
    _require(
        direct_nodes <= manifest_paths | external_paths,
        "capture report direct-include graph is not bound by its manifests",
    )
    _require(report[REPORT_HASH_FIELD] == calculate_receipt_hash(report, REPORT_HASH_FIELD), "capture report self-hash mismatch")
    canonical_json_bytes(report)


def validate_capture_report(report: Mapping[str, Any]) -> None:
    """Validate one complete CMake capture report without live-path access."""

    _require(isinstance(report, Mapping), "capture report must be an object")
    _assert_report(report)


def capture(repo_root: Path, build_dir: Path, output_dir: Path) -> tuple[dict[str, Any], dict[str, Any], Path]:
    repo = repo_root.resolve(strict=True)
    build = build_dir.resolve(strict=True)
    _require((repo / ".git").exists(), "repo root does not contain .git")
    _require(_is_relative_to(build, repo / "build" / "LTD_MAIN_CPU2"), "build directory is outside CPU2 build root")
    destination = _validate_output_dir(repo, output_dir)
    cache = _parse_cache(build / "CMakeCache.txt")
    variant, build_type = _validate_axes(cache, repo)
    compiler = Path(_cache_value(cache, "ARM_GCC")).resolve(strict=True)
    ninja = Path(_cache_value(cache, "CMAKE_MAKE_PROGRAM")).resolve(strict=True)
    cmake = Path(_cache_value(cache, "CMAKE_COMMAND")).resolve(strict=True)
    toolchain_root = compiler.parent.parent.resolve(strict=True)
    system_root_value = os.environ.get("SystemRoot", r"C:\Windows")
    system_root = Path(system_root_value).resolve(strict=True)

    normal_entries = _load_target_compdb(ninja, build, False)
    expanded_entries = _load_target_compdb(ninja, build, True)
    objects, link = _partition_compdb(normal_entries)
    expanded_link = _validate_expanded_compdb(objects, expanded_entries)
    _validate_configure_glob_coverage(repo, build, objects)
    _validate_supported_compiler_features(objects, expanded_link["command"])
    first_compiler_token = _split_command(objects[0]["command"])[0].strip('"')
    raw_compiler = Path(first_compiler_token)
    _require(raw_compiler.resolve(strict=True) == compiler, "compile command executable differs from CMake cache")
    raw_toolchain_root = raw_compiler.parent.parent.as_posix()
    normalizer = PathNormalizer(
        (
            (build, "$BUILD"),
            (repo, "$REPO"),
            (toolchain_root, "$TOOLCHAIN"),
            (cmake.parent.parent, "$CMAKE"),
            (ninja.parent.parent, "$NINJA"),
            (system_root, "$SYSTEM_ROOT"),
        ),
        ((raw_toolchain_root, "$TOOLCHAIN"),),
    )

    query_text = _run([str(ninja), "-C", str(build), "-t", "query", TARGET], cwd=build)
    query_objects = _parse_query_objects(query_text)
    object_names = [item["output"].replace("\\", "/") for item in objects]
    _require(
        frozenset(query_objects) == frozenset(object_names),
        "Ninja query object membership differs from compdb",
    )
    deps_text = _run([str(ninja), "-C", str(build), "-t", "deps"], cwd=build)
    deps = _parse_target_deps(deps_text, object_names)
    _require(len(objects) == len(query_objects) == len(deps), "target translation-unit closure count differs")
    header_dependency_closure = _build_header_dependency_closure(
        repo,
        build,
        objects,
        deps,
        normalizer,
        compiler,
    )
    usart_source = repo / "LTD_MAIN_CPU2" / "Core" / "Src" / "usart.c"
    resolved_defines = _resolve_current_rx_define(
        _uniform_defines(objects),
        variant,
        usart_source,
        repo / "LTD_MAIN_CPU2" / "Services" / "cpu2_build_config.h",
        objects,
        deps,
        build,
        compiler,
    )
    init2_branch = _resolve_init2_branch(resolved_defines, variant, usart_source)
    rsp_name, rsp_content = _extract_response_file_content(link["command"], expanded_link["command"])
    build_variables = _parse_target_build_variables(build / "build.ninja")
    _require(rsp_name.replace("\\", "/") == build_variables["RSP_FILE"].replace("\\", "/"), "response-file path differs from build.ninja")
    command_shell = Path(
        _split_command(build_variables["POST_BUILD"])[0].strip('"')
    ).resolve(strict=True)
    expected_shell = (system_root / "System32" / "cmd.exe").resolve(strict=True)
    _require(
        command_shell == expected_shell,
        "post-build command shell differs from SystemRoot cmd.exe",
    )
    configure_inputs = (
        (repo / "LTD_MAIN_CPU2" / "CMakeLists.txt").resolve(strict=True),
        Path(_cache_value(cache, "CMAKE_TOOLCHAIN_FILE")).resolve(strict=True),
        (repo / "LTD_MAIN_CPU2" / "Application" / "Inc" / "app_version.h").resolve(strict=True),
    )
    _validate_generator_freshness(build / "build.ninja", configure_inputs)
    _validate_no_work(ninja, build)

    dependency_paths = _collect_dependency_paths(deps, build)
    local_paths = {path for path in dependency_paths if _is_relative_to(path, repo)}
    local_paths.update(
        {
            *configure_inputs,
            (repo / "LTD_MAIN_CPU2" / "STM32F429ZGTX_FLASH.ld").resolve(strict=True),
            (repo / "tools" / "build_cpu2.sh").resolve(strict=True),
            (repo / ".github" / "workflows" / "build_cpu2.yml").resolve(strict=True),
        }
    )
    source_manifest = _manifest_entries(local_paths, kind="build_input", normalizer=normalizer)
    source_hash = hashlib.sha256(canonical_json_bytes(source_manifest)).hexdigest()
    tool_versions, tool_paths = _collect_tools(cache, normalizer, build)
    external_manifest, external_paths = _collect_external_inputs(
        dependency_paths,
        repo,
        compiler,
        objects[0]["command"],
        expanded_link["command"],
        tool_paths,
        Path(_cache_value(cache, "CMAKE_LINKER")),
        command_shell,
        normalizer,
        build,
    )
    normalized_cache = _normalize_cache(cache, normalizer)
    normalized_environment = _normalize_environment(normalizer)
    compile_commands = _normalize_compile_commands(objects, build, normalizer)
    link_command = {
        "working_directory": "$BUILD",
        "argv": [
            token.strip('"')
            for token in _split_command(normalizer.text(link["command"]))
        ],
        "expanded_argv": [
            token.strip('"')
            for token in _split_command(normalizer.text(expanded_link["command"]))
        ],
        "link_flags": normalizer.text(build_variables["LINK_FLAGS"]),
        "link_libraries": normalizer.text(build_variables["LINK_LIBRARIES"]),
    }
    post_build_command = {
        "working_directory": "$BUILD",
        "argv": [
            token.strip('"')
            for token in _split_command(normalizer.text(build_variables["POST_BUILD"]))
        ],
    }
    normalized_rsp = normalizer.text(rsp_content)
    object_paths = [_entry_path(item["output"], build) for item in objects]
    artifacts = _collect_artifacts(
        build,
        variant,
        object_paths,
        local_paths | external_paths,
        normalizer,
    )
    compiled_object_manifest = _collect_compiled_object_manifest(
        objects,
        repo,
        build,
        normalizer,
    )
    _assert_compiled_object_manifest(compiled_object_manifest, compile_commands)
    _assert_response_file_object_closure(
        normalized_rsp,
        compile_commands,
        compiled_object_manifest,
    )
    recipe = {
        "schema_version": 1,
        "working_directory": "$BUILD",
        "build_axes": {
            "build_system": "CMake-Ninja",
            "cpu2_build_variant": variant,
            "cmake_build_type": build_type,
        },
        "cmake_cache": normalized_cache,
        "environment_allowlist": normalized_environment,
        "compile_commands": compile_commands,
        "link_command": link_command,
        "post_build_command": post_build_command,
        "response_file_content": normalized_rsp,
        "external_toolchain_manifest": external_manifest,
        "tool_versions": tool_versions,
    }
    recipe_hash = hashlib.sha256(canonical_json_bytes(recipe)).hexdigest()
    compiler_version = _run(
        [str(compiler), "-dumpfullversion"],
        cwd=build,
        limit=1024,
    ).strip()
    _require(compiler_version != "", "compiler version is empty")
    receipt: dict[str, Any] = {
        "build_system": "CMake-Ninja",
        "build_configuration": f"{build_type}/{variant}",
        "build_configuration_id": "N/A",
        "cpu2_build_variant": variant,
        "cmake_build_type": build_type,
        "resolved_defines": resolved_defines,
        "init2_branch": init2_branch,
        "toolchain_id": {
            "vendor": "Arm GNU Toolchain",
            "name": compiler.name,
            "version": compiler_version,
            "executable_sha256": _sha256_file(compiler),
        },
        "source_hash": source_hash,
        "canonical_build_recipe_hash": recipe_hash,
        BUILD_IDENTITY_HASH_FIELD: "0" * 64,
    }
    receipt[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(receipt, BUILD_IDENTITY_HASH_FIELD)
    validate_build_identity_receipt(receipt)
    report: dict[str, Any] = {
        "schema_version": 3,
        "capture_kind": "CMAKE_BUILD_IDENTITY_OBSERVATION",
        "approval_state": "observed_unapproved",
        "gate_effect": "none",
        "prohibited_outputs": list(PROHIBITED_OUTPUTS),
        "build_identity_receipt": receipt,
        "capture_checks": list(POSITIVE_CHECKS),
        "target_translation_unit_count": len(objects),
        "normalized_environment": normalized_environment,
        "cmake_cache": normalized_cache,
        "compile_commands": compile_commands,
        "compiled_object_manifest": compiled_object_manifest,
        "header_dependency_closure": header_dependency_closure,
        "link_command": link_command,
        "post_build_command": post_build_command,
        "response_file_content": normalized_rsp,
        "source_manifest": source_manifest,
        "external_toolchain_manifest": external_manifest,
        "tool_versions": tool_versions,
        "artifacts": artifacts,
        "canonical_build_recipe": recipe,
        REPORT_HASH_FIELD: "0" * 64,
    }
    report[REPORT_HASH_FIELD] = calculate_receipt_hash(report, REPORT_HASH_FIELD)
    validate_capture_report(report)
    _write_outputs(destination, receipt, report)
    return receipt, report, destination


def _expect_failure(label: str, action: Any) -> None:
    try:
        action()
    except (CaptureError, ReceiptContractError):
        return
    raise CaptureError(f"negative mutation unexpectedly passed: {label}")


def _synthetic_receipt() -> dict[str, Any]:
    receipt: dict[str, Any] = {
        "build_system": "CMake-Ninja",
        "build_configuration": "Debug/debug",
        "build_configuration_id": "N/A",
        "cpu2_build_variant": "debug",
        "cmake_build_type": "Debug",
        "resolved_defines": [
            {"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": "1"},
            {"name": "STM32F429xx", "value": "1"},
        ],
        "init2_branch": "RX_DMA_ENABLED",
        "toolchain_id": {
            "vendor": "Arm GNU Toolchain",
            "name": "arm-none-eabi-gcc.exe",
            "version": "15.2.1",
            "executable_sha256": "1" * 64,
        },
        "source_hash": "2" * 64,
        "canonical_build_recipe_hash": "3" * 64,
        BUILD_IDENTITY_HASH_FIELD: "0" * 64,
    }
    receipt[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(receipt, BUILD_IDENTITY_HASH_FIELD)
    return receipt


def _synthetic_header_dependency_closure() -> dict[str, Any]:
    sources = [
        "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
        "$REPO/LTD_MAIN_CPU2/Core/Src/b.c",
    ]
    product_headers = [
        {
            "path": "$REPO/LTD_MAIN_CPU2/Core/Inc/a.h",
            "selection": "selected_by_this_identity",
            "transitive_consumer_count": 1,
        },
        {
            "path": "$REPO/LTD_MAIN_CPU2/Core/Inc/b.h",
            "selection": "not_selected_by_this_identity",
            "transitive_consumer_count": 0,
        },
    ]
    edges = [
        {
            "source": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
            "header": "$REPO/LTD_MAIN_CPU2/Core/Inc/a.h",
        }
    ]
    all_edges = [
        *edges,
        {
            "source": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
            "header": "$TOOLCHAIN/include/stdint.h",
        },
    ]
    all_edges.sort(key=lambda item: (item["source"], item["header"]))
    direct_roots = list(sources)
    direct_edges = [
        {
            "source": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
            "parent": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
            "child": "$REPO/LTD_MAIN_CPU2/Core/Inc/a.h",
        },
        {
            "source": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
            "parent": "$REPO/LTD_MAIN_CPU2/Core/Inc/a.h",
            "child": "$TOOLCHAIN/include/stdint.h",
        },
    ]
    direct_edges.sort(
        key=lambda item: (item["source"], item["parent"], item["child"])
    )
    closure: dict[str, Any] = {
        "schema_version": 3,
        "observation_scope": HEADER_OBSERVATION_SCOPE,
        "edge_semantics": HEADER_EDGE_SEMANTICS,
        "product_header_scope": PRODUCT_HEADER_SCOPE,
        "canonicalization": HEADER_CANONICALIZATION,
        "translation_unit_sources": sources,
        "translation_unit_source_count": len(sources),
        "translation_unit_source_sha256": _canonical_json_sha256(sources),
        "product_headers": product_headers,
        "product_header_count": len(product_headers),
        "selected_product_header_count": 1,
        "unselected_product_header_count": 1,
        "product_header_inventory_sha256": _canonical_json_sha256(
            product_headers
        ),
        "translation_unit_header_edges": edges,
        "translation_unit_header_edge_count": len(edges),
        "translation_unit_header_edge_sha256": _canonical_json_sha256(edges),
        "all_header_edge_semantics": ALL_HEADER_EDGE_SEMANTICS,
        "translation_unit_all_header_edges": all_edges,
        "translation_unit_all_header_edge_count": len(all_edges),
        "translation_unit_all_header_edge_sha256": _canonical_json_sha256(
            all_edges
        ),
        "direct_include_observation_scope": DIRECT_INCLUDE_OBSERVATION_SCOPE,
        "direct_include_edge_semantics": DIRECT_INCLUDE_EDGE_SEMANTICS,
        "direct_include_trace_options": list(DIRECT_INCLUDE_TRACE_OPTIONS),
        "direct_include_roots": direct_roots,
        "direct_include_root_count": len(direct_roots),
        "direct_include_root_sha256": _canonical_json_sha256(direct_roots),
        "direct_include_edges": direct_edges,
        "direct_include_edge_count": len(direct_edges),
        "direct_include_edge_sha256": _canonical_json_sha256(direct_edges),
    }
    _assert_header_dependency_closure(closure)
    return closure


def _synthetic_report(receipt: Mapping[str, Any]) -> dict[str, Any]:
    closure = _synthetic_header_dependency_closure()
    report: dict[str, Any] = {
        "schema_version": 3,
        "capture_kind": "CMAKE_BUILD_IDENTITY_OBSERVATION",
        "approval_state": "observed_unapproved",
        "gate_effect": "none",
        "prohibited_outputs": list(PROHIBITED_OUTPUTS),
        "build_identity_receipt": dict(receipt),
        "capture_checks": list(POSITIVE_CHECKS),
        "target_translation_unit_count": 2,
        "normalized_environment": [],
        "cmake_cache": [],
        "compile_commands": [
            {"source": closure["translation_unit_sources"][0], "output": "$BUILD/a.obj"},
            {"source": closure["translation_unit_sources"][1], "output": "$BUILD/b.obj"},
        ],
        "compiled_object_manifest": [
            {
                "source_path": "LTD_MAIN_CPU2/Core/Src/a.c",
                "logical_object_path": "$BUILD/a.obj",
                "object_sha256": "a" * 64,
                "size_bytes": 1,
            },
            {
                "source_path": "LTD_MAIN_CPU2/Core/Src/b.c",
                "logical_object_path": "$BUILD/b.obj",
                "object_sha256": "b" * 64,
                "size_bytes": 2,
            },
        ],
        "header_dependency_closure": closure,
        "link_command": {},
        "post_build_command": {},
        "response_file_content": "a.obj b.obj -lc -lm -lnosys",
        "source_manifest": [
            {
                "kind": "build_input",
                "path": path,
                "sha256": "1" * 64,
            }
            for path in [
                *closure["translation_unit_sources"],
                "$REPO/LTD_MAIN_CPU2/Core/Inc/a.h",
            ]
        ],
        "external_toolchain_manifest": [
            {
                "kind": "external_toolchain_input",
                "path": "$TOOLCHAIN/include/stdint.h",
                "sha256": "2" * 64,
            }
        ],
        "tool_versions": [],
        "artifacts": [],
        "canonical_build_recipe": {},
        REPORT_HASH_FIELD: "0" * 64,
    }
    report[REPORT_HASH_FIELD] = calculate_receipt_hash(report, REPORT_HASH_FIELD)
    return report


def run_self_tests() -> tuple[tuple[str, ...], tuple[str, ...]]:
    repo = Path(__file__).resolve().parents[4]
    receipt = _synthetic_receipt()
    validate_build_identity_receipt(receipt)
    report = _synthetic_report(receipt)
    validate_capture_report(report)
    _require(canonical_json_bytes(report) == canonical_json_bytes(copy.deepcopy(report)), "JCS output is not deterministic")
    _require(len(POSITIVE_CHECKS) == len(set(POSITIVE_CHECKS)), "positive check labels repeat")
    _require(len(NEGATIVE_MUTATIONS) == len(set(NEGATIVE_MUTATIONS)), "negative mutation labels repeat")

    normalizer = PathNormalizer(((repo, "$REPO"),))
    _require(normalizer.path(Path(__file__)) .startswith("$REPO/"), "path placeholder differs")
    trace_source = repo / "LTD_MAIN_CPU2/Core/Src/main.c"
    trace_output = Path(__file__).resolve()
    trace_entry = {
        "directory": str(repo),
        "file": str(trace_source),
        "output": str(trace_output),
        "command": (
            f'"{sys.executable}" -DX=1 -MD -MT "{trace_output}" '
            f'-MF "{trace_output}.d" -o "{trace_output}" '
            f'-c "{trace_source}"'
        ),
    }
    trace_argv, bound_source, trace_directory = _preprocessor_trace_argv(
        trace_entry,
        repo,
        Path(sys.executable),
    )
    _require(
        bound_source == trace_source.resolve(strict=True)
        and trace_directory == repo.resolve(strict=True)
        and trace_argv[-3:] == ["-E", "-H", str(bound_source)]
        and "-MD" not in trace_argv
        and "-MT" not in trace_argv
        and "-MF" not in trace_argv,
        "preprocessor trace command rewrite differs",
    )
    release_trace_entry = copy.deepcopy(trace_entry)
    release_trace_entry["command"] = str(release_trace_entry["command"]).replace(
        " -MD ",
        " -O3 -DNDEBUG -Os -g0 -MD ",
    )
    release_trace_argv, release_source, release_directory = (
        _preprocessor_trace_argv(
            release_trace_entry,
            repo,
            Path(sys.executable),
        )
    )
    _require(
        release_source == bound_source
        and release_directory == trace_directory
        and all(
            option in release_trace_argv
            for option in ("-O3", "-DNDEBUG", "-Os", "-g0")
        )
        and release_trace_argv[-3:] == ["-E", "-H", str(bound_source)],
        "release preprocessor trace command rewrite differs",
    )
    trace_environment_sentinel = "CUBE_A0_TRACE_ENV_SENTINEL"
    allowed_environment_sentinel = "SOURCE_DATE_EPOCH"
    trace_environment_was_set = trace_environment_sentinel in os.environ
    trace_environment_value = os.environ.get(trace_environment_sentinel, "")
    allowed_environment_was_set = allowed_environment_sentinel in os.environ
    allowed_environment_value = os.environ.get(allowed_environment_sentinel, "")
    rejected_environment_values = {
        key: os.environ.get(key) for key in DIRECT_INCLUDE_REJECTED_ENVIRONMENT
    }
    try:
        for key in DIRECT_INCLUDE_REJECTED_ENVIRONMENT:
            os.environ.pop(key, None)
        os.environ[trace_environment_sentinel] = "must_not_reach_child"
        os.environ[allowed_environment_sentinel] = "123456789"
        sanitized_environment = _preprocessor_trace_environment()
        _require(
            trace_environment_sentinel not in sanitized_environment
            and sanitized_environment.get(allowed_environment_sentinel)
            == "123456789"
            and set(sanitized_environment).issubset(
                DIRECT_INCLUDE_TRACE_ENVIRONMENT_ALLOWLIST
            ),
            "preprocessor trace environment allowlist differs",
        )
        _require(
            _run_preprocessor_trace(
                (
                    sys.executable,
                    "-I",
                    "-B",
                    "-c",
                    (
                        "import os,sys; sys.exit(0 if "
                        f"os.environ.get({allowed_environment_sentinel!r}) "
                        "== '123456789' and "
                        f"{trace_environment_sentinel!r} not in os.environ "
                        "else 1)"
                    ),
                ),
                repo,
            )
            == "",
            "preprocessor trace child inherited a non-allowlisted environment",
        )
    finally:
        if trace_environment_was_set:
            os.environ[trace_environment_sentinel] = trace_environment_value
        else:
            os.environ.pop(trace_environment_sentinel, None)
        if allowed_environment_was_set:
            os.environ[allowed_environment_sentinel] = allowed_environment_value
        else:
            os.environ.pop(allowed_environment_sentinel, None)
        for key, value in rejected_environment_values.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
    first_header = repo / "LTD_MAIN_CPU2/Core/Inc/main.h"
    nested_header = repo / "LTD_MAIN_CPU2/Application/Inc/fault_manager.h"
    sibling_header = repo / "LTD_MAIN_CPU2/Core/Inc/usart.h"
    parsed_trace = _parse_direct_include_trace(
        (
            f". {first_header.as_posix()}\r\n"
            f".. {nested_header.as_posix()}\r\n"
            f". {sibling_header.as_posix()}\r\n"
            f"{DIRECT_INCLUDE_GUARD_TRAILER}\r\n"
            f"{first_header.as_posix()}\r\n"
        ),
        trace_source,
        repo,
    )
    _require(
        set(parsed_trace)
        == {
            (
                trace_source.resolve(strict=True),
                trace_source.resolve(strict=True),
                first_header.resolve(strict=True),
            ),
            (
                trace_source.resolve(strict=True),
                first_header.resolve(strict=True),
                nested_header.resolve(strict=True),
            ),
            (
                trace_source.resolve(strict=True),
                trace_source.resolve(strict=True),
                sibling_header.resolve(strict=True),
            ),
        },
        "preprocessor trace parent stack differs",
    )
    positive_compdb = [
        {"directory": ".", "command": "gcc -DX=1 -c a.c", "file": "a.c", "output": "a.obj"},
        {"directory": ".", "command": "gcc -DX=1 -c b.c", "file": "b.c", "output": "b.obj"},
        {"directory": ".", "command": "gcc @target.rsp -o LTD_MAIN_CPU2.elf", "file": "a.obj", "output": TARGET},
    ]
    positive_objects, positive_link = _partition_compdb(positive_compdb)
    _require(len(positive_objects) == 2 and positive_link["output"] == TARGET, "target compdb closure differs")
    configured_sources = sorted(_configured_glob_sources(repo))
    _require(len(configured_sources) > 0, "configured glob source set is empty")
    configured_objects = [{"file": str(path)} for path in configured_sources]
    _validate_configure_glob_coverage(repo, repo, configured_objects)
    _validate_supported_compiler_features(
        positive_objects,
        positive_link["command"],
    )
    _require(
        _resolve_compiler_program_output(str(Path(__file__).resolve()), "cc1")
        == Path(__file__).resolve(),
        "compiler stage path resolution differs",
    )
    query = (
        f"{TARGET}:\n"
        "  input: LINK_RULE\n"
        "    a.obj\n"
        "    b.obj\n"
        "  outputs:\n"
        "    all\n"
    )
    _require(_parse_query_objects(query) == ["a.obj", "b.obj"], "target query closure differs")
    positive_deps = (
        "a.obj: #deps 1, deps mtime 1 (VALID)\n    a.c\n\n"
        "b.obj: #deps 1, deps mtime 1 (VALID)\n    b.c\n"
    )
    _require(len(_parse_target_deps(positive_deps, ["a.obj", "b.obj"])) == 2, "target deps closure differs")
    _require(_uniform_defines(positive_objects) == [{"name": "X", "value": "1"}], "uniform define differs")
    rsp_name, rsp_value = _extract_response_file_content(
        positive_link["command"],
        "gcc a.obj b.obj -lc -o LTD_MAIN_CPU2.elf",
    )
    _require(rsp_name == "target.rsp" and rsp_value == "a.obj b.obj -lc", "response content differs")
    _validate_no_work_output(
        "ninja: Entering directory `build'\n"
        "[0/2] Re-checking globbed directories...\n"
        "[1/2] Re-running CMake...\n"
    )
    _resolve_init2_branch(
        [{"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": "1"}],
        "debug",
        repo / "LTD_MAIN_CPU2" / "Core" / "Src" / "usart.c",
    )

    cache = {
        "CMAKE_GENERATOR": {"type": "INTERNAL", "value": "Ninja"},
        "CPU2_BUILD_VARIANT": {"type": "STRING", "value": "debug"},
        "CMAKE_BUILD_TYPE": {"type": "STRING", "value": "Debug"},
        "CMAKE_HOME_DIRECTORY": {
            "type": "INTERNAL",
            "value": str(repo / "LTD_MAIN_CPU2"),
        },
    }
    _require(_validate_axes(cache, repo) == ("debug", "Debug"), "CMake axes differ")
    bad_generator = copy.deepcopy(cache)
    bad_generator["CMAKE_GENERATOR"]["value"] = "Unix Makefiles"
    _expect_failure(
        NEGATIVE_MUTATIONS[0],
        lambda: _validate_axes(bad_generator, repo),
    )
    bad_axis = copy.deepcopy(cache)
    bad_axis["CMAKE_BUILD_TYPE"]["value"] = "Profile"
    _expect_failure(
        NEGATIVE_MUTATIONS[1],
        lambda: _validate_axes(bad_axis, repo),
    )
    sample_objects = [
        {"output": "a.obj", "command": "gcc -DX=1 -c a.c"},
        {"output": "b.obj", "command": "gcc -DX=1 -c b.c"},
    ]
    _expect_failure(
        NEGATIVE_MUTATIONS[2],
        lambda: _require(len(sample_objects) == 3, "translation-unit count"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[3],
        lambda: _partition_compdb(
            [
                {"directory": ".", "command": "x", "file": "x", "output": "unexpected"},
                {"directory": ".", "command": "x", "file": "x", "output": TARGET},
            ]
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[4],
        lambda: _require(["a.obj"] == ["b.obj"], "query mismatch"),
    )
    valid_deps = "a.obj: #deps 1, deps mtime 1 (VALID)\n    a.c\n"
    _expect_failure(
        NEGATIVE_MUTATIONS[5],
        lambda: _parse_target_deps(valid_deps, ["a.obj", "b.obj"]),
    )
    invalid_deps = "a.obj: #deps 1, deps mtime 1 (STALE)\n    a.c\n"
    _expect_failure(
        NEGATIVE_MUTATIONS[6],
        lambda: _parse_target_deps(invalid_deps, ["a.obj"]),
    )
    divergent = copy.deepcopy(sample_objects)
    divergent[1]["command"] = "gcc -DX=2 -c b.c"
    _expect_failure(NEGATIVE_MUTATIONS[7], lambda: _uniform_defines(divergent))
    _expect_failure(
        NEGATIVE_MUTATIONS[8],
        lambda: _require(
            "CPU2_USART1_COMMAND_RX_ENABLED" in {"X": "1"},
            "missing RX define",
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[9],
        lambda: _validate_init2_source_contract(
            "/* USER CODE BEGIN USART1_Init 2 */\n#if OTHER\n#endif\n"
            "/* USER CODE END USART1_Init 2 */"
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[10],
        lambda: _extract_response_file_content("gcc @x.rsp -o x", "other a.obj -o x"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[11],
        lambda: _validate_no_work_output("[1/1] Linking C executable\n"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[12],
        lambda: _require(10 >= 11, "stale artifact"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[13],
        lambda: normalizer.text(" C:/outside/file"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[14],
        lambda: _validate_output_dir(repo, repo / "docs" / "not-allowed"),
    )
    mutated_receipt = copy.deepcopy(receipt)
    mutated_receipt["source_hash"] = "4" * 64
    _expect_failure(
        NEGATIVE_MUTATIONS[15],
        lambda: validate_build_identity_receipt(mutated_receipt),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[16],
        lambda: _validate_configure_glob_coverage(
            repo,
            repo,
            configured_objects[:-1],
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[17],
        lambda: _resolve_compiler_program_output("cc1", "cc1"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[18],
        lambda: _validate_supported_compiler_features(
            [
                positive_objects[0],
                {
                    **positive_objects[1],
                    "command": f"{positive_objects[1]['command']} -x c++",
                },
            ],
            positive_link["command"],
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[19],
        lambda: _validate_supported_compiler_features(
            [
                positive_objects[0],
                {
                    **positive_objects[1],
                    "command": f"{positive_objects[1]['command']} -xc++",
                },
            ],
            positive_link["command"],
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[20],
        lambda: _validate_supported_compiler_features(
            positive_objects,
            f"{positive_link['command']} -flto",
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[21],
        lambda: normalizer.text(f"{repo.as_posix()}-other/file"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[22],
        lambda: normalizer.text("//server/share/file"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[23],
        lambda: normalizer.text("/usr/bin/gcc"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[23],
        lambda: normalizer.text("/C"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[24],
        lambda: normalizer.text("C:relative/file"),
    )
    candidate_objects = [
        {
            "output": "candidate.obj",
            "file": str(repo / "LTD_MAIN_CPU2/Core/Src/main.c"),
        }
    ]
    candidate_dependency = str(
        repo
        / "LTD_MAIN_CPU2/tests/safety/candidate/"
        "safety_session_config_candidate.h"
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[25],
        lambda: _build_header_dependency_closure(
            repo,
            repo,
            candidate_objects,
            {"candidate.obj": [candidate_dependency]},
            normalizer,
            Path(sys.executable),
        ),
    )
    unbound_source = copy.deepcopy(report["header_dependency_closure"])
    unbound_source["translation_unit_header_edges"][0]["source"] = (
        "$REPO/LTD_MAIN_CPU2/Core/Src/not_compiled.c"
    )
    unbound_source["translation_unit_header_edge_sha256"] = (
        _canonical_json_sha256(unbound_source["translation_unit_header_edges"])
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[26],
        lambda: _assert_header_dependency_closure(unbound_source),
    )
    selection_mismatch = copy.deepcopy(report["header_dependency_closure"])
    selection_mismatch["product_headers"][0]["selection"] = (
        "not_selected_by_this_identity"
    )
    selection_mismatch["product_header_inventory_sha256"] = (
        _canonical_json_sha256(selection_mismatch["product_headers"])
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[27],
        lambda: _assert_header_dependency_closure(selection_mismatch),
    )
    manifest_mismatch = copy.deepcopy(report)
    manifest_mismatch["source_manifest"] = [
        item
        for item in manifest_mismatch["source_manifest"]
        if item["path"] != "$REPO/LTD_MAIN_CPU2/Core/Inc/a.h"
    ]
    manifest_mismatch[REPORT_HASH_FIELD] = calculate_receipt_hash(
        manifest_mismatch,
        REPORT_HASH_FIELD,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[28],
        lambda: _assert_report(manifest_mismatch),
    )
    hash_mismatch = copy.deepcopy(report["header_dependency_closure"])
    hash_mismatch["translation_unit_header_edge_sha256"] = "0" * 64
    _expect_failure(
        NEGATIVE_MUTATIONS[29],
        lambda: _assert_header_dependency_closure(hash_mismatch),
    )
    repeated_deps = (
        "a.obj: #deps 2, deps mtime 1 (VALID)\n"
        "    a.c\n"
        "    a.c\n"
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[30],
        lambda: _parse_target_deps(repeated_deps, ["a.obj"]),
    )
    cpu3_header = str(repo / "LTD_DISPLAY_CPU3/Core/Inc/main.h")
    _expect_failure(
        NEGATIVE_MUTATIONS[31],
        lambda: _build_header_dependency_closure(
            repo,
            repo,
            candidate_objects,
            {"candidate.obj": [cpu3_header]},
            normalizer,
            Path(sys.executable),
        ),
    )

    missing_root = copy.deepcopy(report["header_dependency_closure"])
    missing_root["direct_include_roots"].pop()
    missing_root["direct_include_root_count"] = len(
        missing_root["direct_include_roots"]
    )
    missing_root["direct_include_root_sha256"] = _canonical_json_sha256(
        missing_root["direct_include_roots"]
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[32],
        lambda: _assert_header_dependency_closure(missing_root),
    )

    wrong_translation_unit = copy.deepcopy(report["header_dependency_closure"])
    external_leaf = next(
        item
        for item in wrong_translation_unit["direct_include_edges"]
        if item["child"].startswith("$TOOLCHAIN/")
    )
    external_leaf["source"] = "$REPO/LTD_MAIN_CPU2/Core/Src/b.c"
    external_leaf["parent"] = "$REPO/LTD_MAIN_CPU2/Core/Src/b.c"
    wrong_translation_unit["direct_include_edges"].sort(
        key=lambda item: (item["source"], item["parent"], item["child"])
    )
    wrong_translation_unit["direct_include_edge_sha256"] = (
        _canonical_json_sha256(wrong_translation_unit["direct_include_edges"])
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[33],
        lambda: _assert_header_dependency_closure(wrong_translation_unit),
    )

    unreachable_parent = copy.deepcopy(report["header_dependency_closure"])
    unreachable_parent["direct_include_edges"][1]["parent"] = (
        "$TOOLCHAIN/include/unreachable.h"
    )
    unreachable_parent["direct_include_edges"].sort(
        key=lambda item: (item["source"], item["parent"], item["child"])
    )
    unreachable_parent["direct_include_edge_sha256"] = _canonical_json_sha256(
        unreachable_parent["direct_include_edges"]
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[34],
        lambda: _assert_header_dependency_closure(unreachable_parent),
    )

    # 仅迁移合成负例的输入路径；mutation ID、拒绝规则和期望错误保持不变。
    candidate_direct = copy.deepcopy(report["header_dependency_closure"])
    candidate_direct["direct_include_edges"][0]["child"] = (
        "$REPO/LTD_MAIN_CPU2/tests/safety/candidate/"
        "safety_session_config_candidate.h"
    )
    candidate_direct["direct_include_edges"].sort(
        key=lambda item: (item["source"], item["parent"], item["child"])
    )
    candidate_direct["direct_include_edge_sha256"] = _canonical_json_sha256(
        candidate_direct["direct_include_edges"]
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[35],
        lambda: _assert_header_dependency_closure(candidate_direct),
    )

    noncanonical_direct = copy.deepcopy(report["header_dependency_closure"])
    noncanonical_direct["direct_include_edges"].reverse()
    noncanonical_direct["direct_include_edge_sha256"] = _canonical_json_sha256(
        noncanonical_direct["direct_include_edges"]
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[36],
        lambda: _assert_header_dependency_closure(noncanonical_direct),
    )

    reachability_mismatch = copy.deepcopy(report["header_dependency_closure"])
    reachability_mismatch["translation_unit_header_edges"] = []
    reachability_mismatch["translation_unit_header_edge_count"] = 0
    reachability_mismatch["translation_unit_header_edge_sha256"] = (
        _canonical_json_sha256([])
    )
    reachability_mismatch["translation_unit_all_header_edges"] = [
        item
        for item in reachability_mismatch["translation_unit_all_header_edges"]
        if item["header"].startswith("$TOOLCHAIN/")
    ]
    reachability_mismatch["translation_unit_all_header_edge_count"] = len(
        reachability_mismatch["translation_unit_all_header_edges"]
    )
    reachability_mismatch["translation_unit_all_header_edge_sha256"] = (
        _canonical_json_sha256(
            reachability_mismatch["translation_unit_all_header_edges"]
        )
    )
    reachability_mismatch["product_headers"][0]["selection"] = (
        "not_selected_by_this_identity"
    )
    reachability_mismatch["product_headers"][0][
        "transitive_consumer_count"
    ] = 0
    reachability_mismatch["selected_product_header_count"] = 0
    reachability_mismatch["unselected_product_header_count"] = 2
    reachability_mismatch["product_header_inventory_sha256"] = (
        _canonical_json_sha256(reachability_mismatch["product_headers"])
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[37],
        lambda: _assert_header_dependency_closure(reachability_mismatch),
    )

    direct_hash_mismatch = copy.deepcopy(report["header_dependency_closure"])
    direct_hash_mismatch["direct_include_edge_sha256"] = "0" * 64
    _expect_failure(
        NEGATIVE_MUTATIONS[38],
        lambda: _assert_header_dependency_closure(direct_hash_mismatch),
    )

    trace_shape_drift = copy.deepcopy(trace_entry)
    trace_shape_drift["command"] = str(trace_shape_drift["command"]).replace(
        " -c ",
        " -x c ",
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[39],
        lambda: _preprocessor_trace_argv(
            trace_shape_drift,
            repo,
            Path(sys.executable),
        ),
    )

    for trace_option in (
        "-save-temps",
        "-wrapper evil.exe",
        "--specs=evil.specs",
        r"-BC:\evil",
        "-oattacker.out",
    ):
        trace_side_effect = copy.deepcopy(trace_entry)
        trace_side_effect["command"] = str(trace_side_effect["command"]).replace(
            " -MD ",
            f" {trace_option} -MD ",
        )
        _expect_failure(
            NEGATIVE_MUTATIONS[40],
            lambda: _preprocessor_trace_argv(
                trace_side_effect,
                repo,
                Path(sys.executable),
            ),
        )

    for environment_key in DIRECT_INCLUDE_REJECTED_ENVIRONMENT:
        environment_was_set = environment_key in os.environ
        environment_value = os.environ.get(environment_key, "")
        try:
            os.environ[environment_key] = str(trace_output)
            _expect_failure(
                NEGATIVE_MUTATIONS[41],
                _preprocessor_trace_environment,
            )
        finally:
            if environment_was_set:
                os.environ[environment_key] = environment_value
            else:
                os.environ.pop(environment_key, None)

    _expect_failure(
        NEGATIVE_MUTATIONS[42],
        lambda: _parse_direct_include_trace(
            f".. {first_header.as_posix()}\n",
            trace_source,
            repo,
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[43],
        lambda: _parse_direct_include_trace(
            "warning: unexpected diagnostic\n",
            trace_source,
            repo,
        ),
    )
    for invalid_tail in (trace_output, repo / "LTD_MAIN_CPU2/Core/Inc/adc.h"):
        _expect_failure(
            NEGATIVE_MUTATIONS[43],
            lambda: _parse_direct_include_trace(
                (
                    f". {first_header.as_posix()}\n"
                    f"{DIRECT_INCLUDE_GUARD_TRAILER}\n"
                    f"{invalid_tail.as_posix()}\n"
                ),
                trace_source,
                repo,
            ),
        )

    all_header_hash_mismatch = copy.deepcopy(report["header_dependency_closure"])
    all_header_hash_mismatch["translation_unit_all_header_edge_sha256"] = (
        "0" * 64
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[44],
        lambda: _assert_header_dependency_closure(all_header_hash_mismatch),
    )

    direct_self_edge = copy.deepcopy(report["header_dependency_closure"])
    self_edge_item = next(
        item
        for item in direct_self_edge["direct_include_edges"]
        if item["parent"].endswith(".h")
    )
    self_edge_item["child"] = self_edge_item["parent"]
    direct_self_edge["direct_include_edges"].sort(
        key=lambda item: (item["source"], item["parent"], item["child"])
    )
    direct_self_edge["direct_include_edge_sha256"] = _canonical_json_sha256(
        direct_self_edge["direct_include_edges"]
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[45],
        lambda: _assert_header_dependency_closure(direct_self_edge),
    )

    external_manifest_mismatch = copy.deepcopy(report)
    external_manifest_mismatch["external_toolchain_manifest"] = []
    external_manifest_mismatch[REPORT_HASH_FIELD] = calculate_receipt_hash(
        external_manifest_mismatch,
        REPORT_HASH_FIELD,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[46],
        lambda: _assert_report(external_manifest_mismatch),
    )
    other_trace_source = repo / "LTD_MAIN_CPU2/Core/Src/gpio.c"
    for invalid_dependencies in (
        (str(first_header),),
        (str(other_trace_source), str(first_header)),
        (str(trace_source), str(other_trace_source), str(first_header)),
    ):
        _expect_failure(
            NEGATIVE_MUTATIONS[47],
            lambda dependencies=invalid_dependencies: _trace_dependency_headers(
                dependencies,
                repo,
                trace_source,
            ),
        )
    _expect_failure(
        NEGATIVE_MUTATIONS[48],
        lambda: _trace_dependency_headers(
            [str(trace_source), str(trace_output)],
            repo,
            trace_source,
        ),
    )

    response_mutations = (
        (
            "reject_response_object_missing",
            "a.obj -lc -lm -lnosys",
        ),
        (
            "reject_response_object_extra",
            "a.obj b.obj extra.obj -lc -lm -lnosys",
        ),
        (
            "reject_response_object_duplicate",
            "a.obj a.obj b.obj -lc -lm -lnosys",
        ),
        (
            "reject_response_nested_file",
            "a.obj b.obj @nested.rsp -lc -lm -lnosys",
        ),
        (
            "reject_response_unknown_positional_input",
            "a.obj b.obj unknown.input -lc -lm -lnosys",
        ),
        (
            "reject_response_noncanonical_object_path",
            "./a.obj b.obj -lc -lm -lnosys",
        ),
        (
            "reject_response_unsupported_option",
            "a.obj b.obj -lc -lm -lnosys -Wl,--whole-archive",
        ),
    )
    response_labels = tuple(label for label, _content in response_mutations)
    manifest_label_start = NEGATIVE_MUTATIONS.index(
        "reject_compiled_object_manifest_missing_entry"
    )
    response_start = manifest_label_start - len(response_mutations)
    _require(
        response_labels
        == NEGATIVE_MUTATIONS[response_start:manifest_label_start],
        "response file object mutation list differs",
    )
    for label, content in response_mutations:
        mutation = copy.deepcopy(report)
        mutation["response_file_content"] = content
        mutation[REPORT_HASH_FIELD] = calculate_receipt_hash(
            mutation,
            REPORT_HASH_FIELD,
        )
        _expect_failure(label, lambda mutation=mutation: _assert_report(mutation))

    def swap_manifest_sources(manifest: list[dict[str, Any]]) -> None:
        first = manifest[0]["source_path"]
        manifest[0]["source_path"] = manifest[1]["source_path"]
        manifest[1]["source_path"] = first

    manifest_mutations = (
        (
            "reject_compiled_object_manifest_missing_entry",
            lambda value: value.pop(),
        ),
        (
            "reject_compiled_object_manifest_duplicate_entry",
            lambda value: value.append(copy.deepcopy(value[0])),
        ),
        ("reject_compiled_object_manifest_source_swap", swap_manifest_sources),
        (
            "reject_compiled_object_manifest_object_path_mismatch",
            lambda value: value[0].__setitem__(
                "logical_object_path",
                "$BUILD/not-the-object.obj",
            ),
        ),
        (
            "reject_compiled_object_manifest_hash_invalid",
            lambda value: value[0].__setitem__("object_sha256", "not-a-hash"),
        ),
        (
            "reject_compiled_object_manifest_field_type",
            lambda value: value[0].__setitem__("size_bytes", "1"),
        ),
        (
            "reject_compiled_object_manifest_size_invalid",
            lambda value: value[0].__setitem__("size_bytes", 0),
        ),
        ("reject_compiled_object_manifest_empty", lambda value: value.clear()),
    )
    _require(
        tuple(label for label, _mutate in manifest_mutations)
        == NEGATIVE_MUTATIONS[-len(manifest_mutations) :],
        "compiled object manifest mutation list differs",
    )
    for label, mutate in manifest_mutations:
        mutation = copy.deepcopy(report)
        mutate(mutation["compiled_object_manifest"])
        mutation[REPORT_HASH_FIELD] = calculate_receipt_hash(
            mutation,
            REPORT_HASH_FIELD,
        )
        _expect_failure(label, lambda mutation=mutation: _assert_report(mutation))
    return POSITIVE_CHECKS, NEGATIVE_MUTATIONS


def build_self_test_summary() -> dict[str, Any]:
    positive, negative = run_self_tests()
    return {
        "summarySchemaVersion": 1,
        "toolId": "a0_cmake_build_identity_capture_self_test",
        "mode": "host_only_synthetic_self_test",
        "status": "implemented_observed_unapproved_capture_self_test",
        "path": (
            "LTD_MAIN_CPU2/tests/safety/tools/"
            "capture_cmake_build_identity_receipt.py"
        ),
        "positiveChecks": list(positive),
        "negativeMutationCount": len(negative),
        "negativeMutations": list(negative),
        "generatesObservedUnapprovedReceipt": True,
        "generatesFormalReceipt": False,
        "changesGateState": False,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    parser.add_argument("--repo-root", type=Path)
    parser.add_argument("--build-dir", type=Path)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    actual_values = (args.repo_root, args.build_dir, args.output_dir)
    if args.self_test:
        _require(all(value is None for value in actual_values), "self-test cannot use capture paths")
    else:
        _require(all(value is not None for value in actual_values), "actual capture requires repo, build, and output paths")
    return args


def main() -> int:
    try:
        args = parse_args()
        if args.self_test:
            summary = build_self_test_summary()
            if args.summary_json:
                print(json.dumps(summary, ensure_ascii=False, sort_keys=True, separators=(",", ":")))
            else:
                print(
                    "CMake build identity capture self-test passed: "
                    f"{len(POSITIVE_CHECKS)} positive checks and "
                    f"{len(NEGATIVE_MUTATIONS)} negative mutations; "
                    "observed receipts remain unapproved and gate-neutral"
                )
            return 0
        receipt, report, output_dir = capture(args.repo_root, args.build_dir, args.output_dir)
        summary = {
            "summarySchemaVersion": 1,
            "toolId": TOOL_ID,
            "mode": "host_only_actual_capture",
            "status": "observed_unapproved",
            "receiptPath": (output_dir / RECEIPT_FILE).as_posix(),
            "reportPath": (output_dir / REPORT_FILE).as_posix(),
            "buildIdentityReceiptHash": receipt[BUILD_IDENTITY_HASH_FIELD],
            "captureReportHash": report[REPORT_HASH_FIELD],
            "changesGateState": False,
        }
        if args.summary_json:
            print(json.dumps(summary, ensure_ascii=False, sort_keys=True, separators=(",", ":")))
        else:
            print(
                "Observed, unapproved CMake build identity receipt captured; "
                f"gate state unchanged; output: {output_dir}"
            )
        return 0
    except (CaptureError, ReceiptContractError, OSError, UnicodeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
