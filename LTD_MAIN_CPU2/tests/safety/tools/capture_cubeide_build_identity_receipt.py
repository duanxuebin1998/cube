#!/usr/bin/env python3
"""Capture one isolated, observed, unapproved CubeIDE build identity."""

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
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path, PurePosixPath
from typing import Any, Callable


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


TOOL_ID = "a0_cubeide_build_identity_capture"
RECEIPT_FILE = "observed_build_identity_receipt.json"
REPORT_FILE = "cubeide_build_identity_capture_report.json"
REPORT_HASH_FIELD = "capture_report_hash"
REPOSITORY_ROOT = Path(__file__).resolve().parents[4]
CPU2_ROOT = REPOSITORY_ROOT / "LTD_MAIN_CPU2"
ALLOWED_EVIDENCE_ROOTS = (
    REPOSITORY_ROOT / "tmp",
    REPOSITORY_ROOT / "outputs",
)
PROHIBITED_OUTPUTS = (
    "PLANNED_BUILD_IDENTITY_SET",
    "BUILD_ARTIFACT_RECEIPT",
)
REQUIRED_GENERATED_FILES = frozenset(
    {"makefile", "objects.list", "objects.mk", "sources.mk"}
)
CORE_ARTIFACT_KINDS = frozenset({"elf", "map"})
SUPPORTED_ARTIFACT_KINDS = frozenset({"bin", "elf", "hex", "map"})
SUPPORTED_SOURCE_SUFFIXES = frozenset({".c", ".s"})
SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")
APPROVED_TOOLCHAIN_CRT_OBJECTS = frozenset(
    {"crt0.o", "crtbegin.o", "crtend.o", "crti.o", "crtn.o"}
)
APPROVED_TOOLCHAIN_LIBRARIES = frozenset(
    {"libc.a", "libc_nano.a", "libgcc.a", "libm.a", "libnosys.a"}
)
LINK_MAP_OBJECT_CLOSURE_FIELDS = frozenset(
    {
        "map_artifact_path",
        "map_artifact_sha256",
        "linked_project_object_manifest",
        "non_project_load_manifest",
    }
)
NON_PROJECT_MAP_LOAD_FIELDS = frozenset(
    {"classification", "name", "load_path_sha256"}
)
CONFIGURATION_ID_PATTERN = re.compile(
    r"com\.st\.stm32cube\.ide\.mcu\.gnu\.managedbuild\.config\.exe\."
    r"(?:debug|release)\.[0-9]+"
)
APPROVED_LINK_OPTIONS = frozenset(
    {
        "--specs=nano.specs",
        "--specs=nosys.specs",
        "-Wl,--end-group",
        "-Wl,--gc-sections",
        "-Wl,--start-group",
        "-lc",
        "-lm",
        "-mcpu=cortex-m4",
        "-mfpu=fpv4-sp-d16",
        "-mfloat-abi=hard",
        "-mthumb",
        "-static",
    }
)
PRINTF_FLOAT_CONFIGURATION_IDS = frozenset(
    {
        "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.257296503",
    }
)
POSITIVE_CHECKS = (
    "configuration_id_exact_binding",
    "cproject_managed_configuration_contract",
    "cproject_build_and_artifact_contract",
    "workspace_configuration_id_witness",
    "build_execution_configuration_id_witness",
    "recipe_signature_binds_configuration_witness",
    "raw_link_input_allowlist",
    "generated_manifest_closure",
    "candidate_sources_excluded",
    "translation_unit_defines_uniform",
    "init2_branch_matches_resolved_define",
    "clean_make_dry_run",
    "artifact_and_generator_freshness",
    "compiled_object_manifest_exact_binding",
    "link_map_project_object_counter_closure",
    "toolchain_identity_and_hashes",
    "receipt_contract_valid",
    "capture_report_gate_neutral",
    "output_directory_confined_and_atomic",
    "deterministic_jcs_output",
)
NEGATIVE_MUTATIONS = (
    "reject_duplicate_configuration_id",
    "reject_unknown_configuration_id",
    "reject_duplicate_same_name_configuration_id",
    "reject_same_name_configuration_id_non_text",
    "reject_report_unknown_configuration_id",
    "reject_display_name_impersonation",
    "reject_cconfiguration_managed_id_mismatch",
    "reject_managed_configuration_name_mismatch",
    "reject_shared_output_recipe_ambiguity",
    "reject_workspace_configuration_id_mismatch",
    "reject_build_execution_configuration_id_mismatch",
    "reject_recipe_signature_mismatch",
    "reject_artifact_contract_mismatch",
    "reject_required_artifact_kind_non_text",
    "reject_missing_generated_makefile",
    "reject_generated_input_omitted_from_source_manifest",
    "reject_objects_list_mismatch",
    "reject_object_path_non_text",
    "reject_translation_unit_object_mismatch",
    "reject_missing_dependency_file",
    "reject_dependency_source_mismatch",
    "reject_candidate_validation_source",
    "reject_divergent_translation_unit_defines",
    "reject_resolved_define_mismatch",
    "reject_init2_branch_mismatch",
    "reject_dirty_make_dry_run",
    "reject_stale_artifact",
    "reject_missing_artifact",
    "reject_compiler_recipe_mismatch",
    "reject_make_tool_mismatch",
    "reject_toolchain_hash_mismatch",
    "reject_unmapped_absolute_path",
    "reject_output_directory_outside_evidence_roots",
    "reject_receipt_self_hash_mismatch",
    "reject_report_self_hash_mismatch",
    "reject_formal_approval_state",
    "reject_gate_state_change",
    "reject_prohibited_output_contract_drift",
    "reject_configuration_fingerprint_recipe_rebinding",
    "reject_generated_manifest_recipe_rebinding",
    "reject_translation_unit_recipe_rebinding",
    "reject_make_dry_run_recipe_rebinding",
    "reject_workspace_witness_recipe_rebinding",
    "reject_build_execution_witness_recipe_rebinding",
    "reject_compiled_object_manifest_missing_entry",
    "reject_compiled_object_manifest_duplicate_entry",
    "reject_compiled_object_manifest_source_swap",
    "reject_compiled_object_manifest_object_path_mismatch",
    "reject_compiled_object_manifest_hash_invalid",
    "reject_compiled_object_manifest_field_type",
    "reject_compiled_object_manifest_size_invalid",
    "reject_compiled_object_manifest_empty",
    "reject_missing_objects_makefile",
    "reject_inactive_objects_makefile_include",
    "reject_external_user_objects",
    "reject_external_libraries",
    "reject_appended_user_objects",
    "reject_appended_libraries",
    "reject_duplicate_objects_makefile_include",
    "reject_aliased_objects_makefile_include",
    "reject_expanded_user_objects",
    "reject_expanded_libraries",
    "reject_hardcoded_link_object",
    "reject_hardcoded_link_library",
    "reject_additional_link_response_file",
    "reject_additional_linker_script",
    "reject_library_search_path",
    "reject_unapproved_specs_file",
    "reject_linker_executable_mismatch",
    "reject_unapproved_printf_float_option",
    "reject_sysroot_override",
    "reject_tool_search_override",
    "reject_single_dash_specs_file",
    "reject_linker_library_long_option",
    "reject_linker_library_path_long_option",
    "reject_linker_just_symbols_input",
    "reject_linker_default_script_input",
    "reject_embedded_linker_script",
    "reject_workspace_language_settings_ambiguous",
    "reject_workspace_preferences_id_mismatch",
    "reject_build_command_id_mismatch",
    "reject_build_stdout_configuration_mismatch",
    "reject_ambiguous_rx_define_default",
    "reject_repository_output_path",
    "reject_link_artifact_older_than_link_input",
    "reject_secondary_artifact_older_than_elf",
    "reject_link_map_project_object_missing",
    "reject_link_map_project_object_extra",
    "reject_link_map_project_object_duplicate",
    "reject_link_map_project_object_noncanonical",
    "reject_link_map_absolute_object_masquerade",
    "reject_link_map_load_format_ambiguity",
    "reject_link_map_unapproved_library",
    "reject_link_map_artifact_hash_mismatch",
    "reject_link_map_non_project_classification_drift",
)
NEGATIVE_EXPECTED_ERRORS = {
    "reject_duplicate_configuration_id": "configuration ID is unknown or duplicated",
    "reject_unknown_configuration_id": "configuration ID is unknown or duplicated",
    "reject_duplicate_same_name_configuration_id": (
        "same-name configuration inventory is invalid"
    ),
    "reject_same_name_configuration_id_non_text": (
        "same-name configuration inventory is invalid"
    ),
    "reject_report_unknown_configuration_id": "unknown configuration ID",
    "reject_display_name_impersonation": "configuration display name differs",
    "reject_cconfiguration_managed_id_mismatch": (
        "source_configuration managed ID differs"
    ),
    "reject_managed_configuration_name_mismatch": (
        "source_configuration managed name differs"
    ),
    "reject_shared_output_recipe_ambiguity": (
        "generated recipe is not uniquely bound to the selected ID"
    ),
    "reject_workspace_configuration_id_mismatch": "workspace witness ID differs",
    "reject_build_execution_configuration_id_mismatch": (
        "build execution witness ID differs"
    ),
    "reject_recipe_signature_mismatch": "recipe signature mismatch",
    "reject_artifact_contract_mismatch": "artifact contract differs from .cproject",
    "reject_required_artifact_kind_non_text": "required artifact kinds differ",
    "reject_missing_generated_makefile": "generated makefile closure is incomplete",
    "reject_generated_input_omitted_from_source_manifest": (
        "source manifest omits generated build files"
    ),
    "reject_objects_list_mismatch": "objects.list differs from translation units",
    "reject_object_path_non_text": "object list is invalid",
    "reject_translation_unit_object_mismatch": "translation unit object mismatch",
    "reject_missing_dependency_file": "translation unit dependency missing",
    "reject_dependency_source_mismatch": "dependency source differs",
    "reject_candidate_validation_source": "candidate source selected",
    "reject_divergent_translation_unit_defines": "translation unit defines diverge",
    "reject_resolved_define_mismatch": "resolved defines differ from recipes",
    "reject_init2_branch_mismatch": "Init2 branch differs",
    "reject_dirty_make_dry_run": "clean make dry-run failed",
    "reject_stale_artifact": "artifact is stale",
    "reject_missing_artifact": "artifact set differs",
    "reject_compiler_recipe_mismatch": "compiler recipe differs from toolchain",
    "reject_make_tool_mismatch": "make tool differs",
    "reject_toolchain_hash_mismatch": "recipe compiler hash differs from toolchain",
    "reject_unmapped_absolute_path": (
        "source_manifest[0].path is not a canonical relative path"
    ),
    "reject_output_directory_outside_evidence_roots": (
        "output directory is outside evidence roots"
    ),
    "reject_receipt_self_hash_mismatch": "BUILD_IDENTITY_RECEIPT self-hash mismatch",
    "reject_report_self_hash_mismatch": "capture report self-hash mismatch",
    "reject_formal_approval_state": "approval state changed",
    "reject_gate_state_change": "capture must be gate-neutral",
    "reject_prohibited_output_contract_drift": "prohibited output contract changed",
    "reject_configuration_fingerprint_recipe_rebinding": (
        "recipe configuration fingerprint differs"
    ),
    "reject_generated_manifest_recipe_rebinding": "recipe generated manifest differs",
    "reject_translation_unit_recipe_rebinding": (
        "recipe translation-unit hashes differ"
    ),
    "reject_make_dry_run_recipe_rebinding": "recipe make dry-run hash differs",
    "reject_workspace_witness_recipe_rebinding": "recipe workspace witness differs",
    "reject_build_execution_witness_recipe_rebinding": (
        "recipe build execution witness differs"
    ),
    "reject_compiled_object_manifest_missing_entry": (
        "compiled object manifest coverage differs"
    ),
    "reject_compiled_object_manifest_duplicate_entry": (
        "compiled object manifest entry repeats"
    ),
    "reject_compiled_object_manifest_source_swap": (
        "compiled object manifest source/object binding differs"
    ),
    "reject_compiled_object_manifest_object_path_mismatch": (
        "compiled object manifest source/object binding differs"
    ),
    "reject_compiled_object_manifest_hash_invalid": (
        "compiled object manifest hash invalid"
    ),
    "reject_compiled_object_manifest_field_type": (
        "compiled object manifest field type invalid"
    ),
    "reject_compiled_object_manifest_size_invalid": (
        "compiled object manifest size invalid"
    ),
    "reject_compiled_object_manifest_empty": (
        "compiled object manifest missing or empty"
    ),
    "reject_missing_objects_makefile": "generated objects.mk is missing",
    "reject_inactive_objects_makefile_include": (
        "makefile must actively include objects.mk exactly once"
    ),
    "reject_external_user_objects": "objects.mk contains an unsupported active statement",
    "reject_external_libraries": "objects.mk contains an unsupported active statement",
    "reject_appended_user_objects": "objects.mk contains an unsupported active statement",
    "reject_appended_libraries": "objects.mk contains an unsupported active statement",
    "reject_duplicate_objects_makefile_include": (
        "makefile must actively include objects.mk exactly once"
    ),
    "reject_aliased_objects_makefile_include": (
        "makefile must actively include objects.mk exactly once"
    ),
    "reject_expanded_user_objects": (
        "expanded link recipe differs or external objects/libraries are present"
    ),
    "reject_expanded_libraries": (
        "expanded link recipe differs or external objects/libraries are present"
    ),
    "reject_hardcoded_link_object": (
        "link recipe contains a hardcoded object or library input"
    ),
    "reject_hardcoded_link_library": (
        "link recipe contains a hardcoded object or library input"
    ),
    "reject_additional_link_response_file": (
        "link recipe must reference objects.list exactly once"
    ),
    "reject_additional_linker_script": (
        "link recipe must reference one linker script"
    ),
    "reject_library_search_path": (
        "link recipe contains an unsupported library search path"
    ),
    "reject_unapproved_specs_file": "link recipe specs set differs",
    "reject_linker_executable_mismatch": (
        "link recipe compiler differs from selected compiler"
    ),
    "reject_unapproved_printf_float_option": (
        "link recipe printf-float option differs"
    ),
    "reject_sysroot_override": "link recipe contains an unsupported option",
    "reject_tool_search_override": "link recipe contains an unsupported option",
    "reject_single_dash_specs_file": "link recipe contains an unsupported option",
    "reject_linker_library_long_option": (
        "link recipe contains an unsupported option"
    ),
    "reject_linker_library_path_long_option": (
        "link recipe contains an unsupported option"
    ),
    "reject_linker_just_symbols_input": (
        "link recipe contains an unsupported option"
    ),
    "reject_linker_default_script_input": (
        "link recipe contains an unsupported option"
    ),
    "reject_embedded_linker_script": (
        "link recipe contains an unsupported option"
    ),
    "reject_workspace_language_settings_ambiguous": (
        "workspace language-settings configuration is ambiguous"
    ),
    "reject_workspace_preferences_id_mismatch": (
        "workspace managed-builder preferences configuration ID differs"
    ),
    "reject_build_command_id_mismatch": "build command configuration ID differs",
    "reject_build_stdout_configuration_mismatch": (
        "build log configuration marker differs"
    ),
    "reject_ambiguous_rx_define_default": "USART1 command RX default is ambiguous",
    "reject_repository_output_path": (
        f"path is outside tmp/ or outputs/: {CPU2_ROOT.resolve(strict=False)}"
    ),
    "reject_link_artifact_older_than_link_input": "artifact is stale: map",
    "reject_secondary_artifact_older_than_elf": "artifact is stale: hex",
    "reject_link_map_project_object_missing": (
        "linked project object manifest is missing object"
    ),
    "reject_link_map_project_object_extra": (
        "linked project object manifest has extra object"
    ),
    "reject_link_map_project_object_duplicate": (
        "linked project object manifest has duplicate object"
    ),
    "reject_link_map_project_object_noncanonical": (
        "link map project object is not a canonical relative path"
    ),
    "reject_link_map_absolute_object_masquerade": (
        "link map LOAD input classification is unsupported"
    ),
    "reject_link_map_load_format_ambiguity": (
        "link map LOAD record format is ambiguous"
    ),
    "reject_link_map_unapproved_library": (
        "link map LOAD input classification is unsupported"
    ),
    "reject_link_map_artifact_hash_mismatch": (
        "link map closure differs from map artifact"
    ),
    "reject_link_map_non_project_classification_drift": (
        "link map non-project classification/name differs"
    ),
}
if set(NEGATIVE_EXPECTED_ERRORS) != set(NEGATIVE_MUTATIONS):
    raise RuntimeError("negative diagnostic oracle differs from mutation manifest")
CONFIGURATION_FIELDS = frozenset(
    {
        "id",
        "name",
        "managed_id",
        "managed_name",
        "artifact_name",
        "artifact_extension",
        "artifact_type",
        "fingerprint_sha256",
    }
)
TRANSLATION_UNIT_FIELDS = frozenset(
    {
        "source",
        "object",
        "dependency",
        "dependency_source",
        "compiler",
        "defines",
        "recipe_sha256",
    }
)
COMPILED_OBJECT_MANIFEST_FIELDS = frozenset(
    {
        "source_path",
        "logical_object_path",
        "object_sha256",
        "size_bytes",
    }
)
RECIPE_INPUT_FIELDS = frozenset(
    {
        "build_execution_recipe_witness_sha256",
        "compiler_sha256",
        "configuration_fingerprint_sha256",
        "generated_manifest_sha256",
        "link_recipe_sha256",
        "make_dry_run_sha256",
        "translation_unit_recipe_sha256",
        "workspace_configuration_witness_sha256",
    }
)
WORKSPACE_CONFIGURATION_WITNESS_FIELDS = frozenset(
    {
        "configuration_id",
        "configuration_name",
        "language_settings_sha256",
        "managed_builder_preferences_sha256",
    }
)
BUILD_EXECUTION_WITNESS_FIELDS = frozenset(
    {
        "actual_link_recipe_sha256",
        "clean_build_target",
        "command_record_sha256",
        "configuration_id",
        "configuration_name",
        "cubeide_executable_sha256",
        "exit_code",
        "exit_code_sha256",
        "project_name",
        "stderr_sha256",
        "stdout_sha256",
    }
)
BUILD_EXECUTION_RECIPE_WITNESS_FIELDS = (
    "actual_link_recipe_sha256",
    "clean_build_target",
    "configuration_id",
    "configuration_name",
    "cubeide_executable_sha256",
    "project_name",
)
BUILD_COMMAND_FIELDS = frozenset(
    {
        "arguments",
        "configurationId",
        "executable",
        "project",
        "workingDirectory",
        "workspace",
    }
)
REPORT_FIELDS = frozenset(
    {
        "schema_version",
        "capture_kind",
        "approval_state",
        "gate_effect",
        "prohibited_outputs",
        "configuration_id",
        "configuration_name",
        "source_configuration",
        "isolated_configuration",
        "isolated_configuration_count",
        "same_name_configuration_ids",
        "recipe_configuration_ids",
        "workspace_configuration_witness",
        "build_execution_witness",
        "artifact_contract",
        "generated_files",
        "objects",
        "translation_units",
        "compiled_object_manifest",
        "link_map_object_closure",
        "resolved_defines",
        "init2_branch",
        "make_dry_run",
        "toolchain",
        "source_manifest",
        "recipe_inputs",
        "recipe_signature",
        "artifacts",
        "output_directory_class",
        "build_identity_receipt",
        REPORT_HASH_FIELD,
    }
)


class CaptureError(ValueError):
    """Raised when a CubeIDE observation cannot be bound unambiguously."""


def require(condition: bool, message: str) -> None:
    """Fail closed when one capture invariant is not satisfied."""

    if not condition:
        raise CaptureError(message)


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path) -> str:
    return sha256_bytes(path.read_bytes())


def local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def strict_json_file(path: Path, size_limit: int = 8 * 1024 * 1024) -> Any:
    data = path.read_bytes()
    require(len(data) <= size_limit, f"JSON input is too large: {path}")
    require(not data.startswith(b"\xef\xbb\xbf"), f"UTF-8 BOM is forbidden: {path}")
    text = data.decode("utf-8", errors="strict")

    def reject_duplicate(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        value: dict[str, Any] = {}
        for key, item in pairs:
            require(key not in value, f"duplicate JSON key: {key}")
            value[key] = item
        return value

    def reject_number(value: str) -> None:
        raise CaptureError(f"unsupported JSON number: {value}")

    return json.loads(
        text,
        object_pairs_hook=reject_duplicate,
        parse_float=reject_number,
        parse_constant=reject_number,
    )


def canonical_xml_node(element: ET.Element) -> dict[str, Any]:
    """Represent one configuration subtree without serialization noise."""

    attributes = {
        local_name(key): value for key, value in sorted(element.attrib.items())
    }
    children = [canonical_xml_node(child) for child in list(element)]
    result: dict[str, Any] = {
        "tag": local_name(element.tag),
        "attributes": attributes,
        "children": children,
    }
    text = (element.text or "").strip()
    if text:
        result["text"] = text
    return result


def parse_cproject_text(text: str) -> list[dict[str, str]]:
    root = ET.fromstring(text)
    records: list[dict[str, str]] = []
    for candidate in root.iter():
        if local_name(candidate.tag) != "cconfiguration":
            continue
        configuration_id = candidate.attrib.get("id", "")
        settings_nodes = [
            node
            for node in list(candidate)
            if local_name(node.tag) == "storageModule"
            and node.attrib.get("moduleId") == "org.eclipse.cdt.core.settings"
        ]
        build_nodes = [
            node
            for node in list(candidate)
            if local_name(node.tag) == "storageModule"
            and node.attrib.get("moduleId") == "cdtBuildSystem"
        ]
        require(
            len(settings_nodes) == 1 and len(build_nodes) == 1,
            f"configuration {configuration_id!r} has ambiguous storage modules",
        )
        managed_nodes = [
            node
            for node in build_nodes[0].iter()
            if local_name(node.tag) == "configuration"
        ]
        require(
            len(managed_nodes) == 1,
            f"configuration {configuration_id!r} has ambiguous managed build nodes",
        )
        managed = managed_nodes[0]
        record = {
            "id": configuration_id,
            "name": settings_nodes[0].attrib.get("name", ""),
            "managed_id": managed.attrib.get("id", ""),
            "managed_name": managed.attrib.get("name", ""),
            "artifact_name": managed.attrib.get("artifactName", ""),
            "artifact_extension": managed.attrib.get("artifactExtension", ""),
            "artifact_type": managed.attrib.get("buildArtefactType", ""),
            "fingerprint_sha256": sha256_bytes(
                canonical_json_bytes(canonical_xml_node(candidate))
            ),
        }
        records.append(record)
    require(records, ".cproject contains no cconfiguration")
    return records


def parse_cproject(path: Path) -> list[dict[str, str]]:
    data = path.read_bytes()
    require(len(data) <= 8 * 1024 * 1024, f".cproject is too large: {path}")
    require(not data.startswith(b"\xef\xbb\xbf"), ".cproject must not have a BOM")
    return parse_cproject_text(data.decode("utf-8", errors="strict"))


def select_configuration(
    configurations: list[dict[str, str]],
    configuration_id: str,
) -> dict[str, str]:
    matches = [
        item for item in configurations if item["id"] == configuration_id
    ]
    require(len(matches) == 1, "configuration ID is unknown or duplicated")
    return matches[0]


def validate_configuration(record: Any, label: str) -> None:
    require(type(record) is dict, f"{label} must be an object")
    require(set(record) == CONFIGURATION_FIELDS, f"{label} fields changed")
    for field in CONFIGURATION_FIELDS:
        require(type(record[field]) is str and record[field], f"{label}.{field} invalid")
    require(
        CONFIGURATION_ID_PATTERN.fullmatch(record["id"]) is not None,
        f"{label}.id is not a CubeIDE configuration ID",
    )
    require(record["managed_id"] == record["id"], f"{label} managed ID differs")
    require(
        record["managed_name"] == record["name"],
        f"{label} managed name differs",
    )
    require(
        record["artifact_name"] == "${ProjName}"
        and record["artifact_extension"] == "elf"
        and record["artifact_type"]
        == "org.eclipse.cdt.build.core.buildArtefactType.exe",
        f"{label} artifact contract changed",
    )
    require(
        SHA256_PATTERN.fullmatch(record["fingerprint_sha256"]) is not None,
        f"{label} fingerprint invalid",
    )


def validate_relative_path(value: Any, label: str) -> str:
    require(type(value) is str and value, f"{label} must be text")
    require("\\" not in value, f"{label} must use POSIX separators")
    path = PurePosixPath(value)
    require(
        not path.is_absolute()
        and ":" not in value
        and all(part not in {"", ".", ".."} for part in path.parts),
        f"{label} is not a canonical relative path",
    )
    return value


# 迁移兼容：保留退役目录名黑名单，同时拒绝现行tests/safety候选路径。
def is_candidate_validation_path(value: str) -> bool:
    parts = PurePosixPath(value).parts
    return (
        "SafetyCandidateValidation" in parts
        or parts[:2] == ("tests", "safety")
        or parts[:3] == ("LTD_MAIN_CPU2", "tests", "safety")
    )


def validate_hash(value: Any, label: str) -> str:
    require(
        type(value) is str and SHA256_PATTERN.fullmatch(value) is not None,
        f"{label} must be lowercase SHA-256",
    )
    return value


def validate_manifest(entries: Any, label: str) -> None:
    require(type(entries) is list and entries, f"{label} must be non-empty")
    paths: list[str] = []
    for index, entry in enumerate(entries):
        require(
            type(entry) is dict and set(entry) == {"path", "sha256"},
            f"{label}[{index}] fields changed",
        )
        paths.append(validate_relative_path(entry["path"], f"{label}[{index}].path"))
        validate_hash(entry["sha256"], f"{label}[{index}].sha256")
    require(paths == sorted(paths) and len(paths) == len(set(paths)), f"{label} not sorted")


def validate_compiled_object_manifest(
    entries: Any,
    translation_units: list[dict[str, Any]],
) -> None:
    expected = {
        PurePosixPath("LTD_MAIN_CPU2", unit["source"]).as_posix(): (
            f"$BUILD/{unit['object']}"
        )
        for unit in translation_units
    }
    require(
        len(expected) == len(translation_units),
        "translation unit source binding repeats",
    )
    require(
        type(entries) is list and entries,
        "compiled object manifest missing or empty",
    )
    source_paths: list[str] = []
    logical_object_paths: list[str] = []
    for entry in entries:
        require(
            type(entry) is dict and set(entry) == COMPILED_OBJECT_MANIFEST_FIELDS,
            "compiled object manifest entry fields changed",
        )
        require(
            type(entry["source_path"]) is str
            and type(entry["logical_object_path"]) is str
            and type(entry["object_sha256"]) is str
            and type(entry["size_bytes"]) is int,
            "compiled object manifest field type invalid",
        )
        source_path = validate_relative_path(
            entry["source_path"],
            "compiled object manifest source_path",
        )
        require(
            source_path.startswith("LTD_MAIN_CPU2/")
            and PurePosixPath(source_path).as_posix() == source_path,
            "compiled object manifest source path invalid",
        )
        logical_object_path = entry["logical_object_path"]
        require(
            logical_object_path.startswith("$BUILD/")
            and "\\" not in logical_object_path,
            "compiled object manifest object path invalid",
        )
        relative_object_path = validate_relative_path(
            logical_object_path.removeprefix("$BUILD/"),
            "compiled object manifest logical object path",
        )
        require(
            PurePosixPath(relative_object_path).as_posix()
            == relative_object_path,
            "compiled object manifest object path invalid",
        )
        require(
            PurePosixPath(relative_object_path).suffix.lower() in {".o", ".obj"},
            "compiled object manifest object path invalid",
        )
        require(
            SHA256_PATTERN.fullmatch(entry["object_sha256"]) is not None,
            "compiled object manifest hash invalid",
        )
        require(
            entry["size_bytes"] > 0,
            "compiled object manifest size invalid",
        )
        source_paths.append(source_path)
        logical_object_paths.append(logical_object_path)

    require(
        len(source_paths) == len(set(source_paths))
        and len(logical_object_paths) == len(set(logical_object_paths)),
        "compiled object manifest entry repeats",
    )
    require(
        len(entries) == len(expected),
        "compiled object manifest coverage differs",
    )
    for source_path, logical_object_path in zip(
        source_paths,
        logical_object_paths,
        strict=True,
    ):
        require(
            expected.get(source_path) == logical_object_path,
            "compiled object manifest source/object binding differs",
        )
    require(
        source_paths
        == sorted(source_paths, key=lambda item: item.encode("utf-8")),
        "compiled object manifest ordering differs",
    )
    require(
        set(source_paths) == set(expected),
        "compiled object manifest coverage differs",
    )


def validate_linked_project_object_manifest(
    entries: Any,
    expected_entries: list[str],
) -> None:
    require(
        type(entries) is list
        and all(type(item) is str for item in entries),
        "linked project object manifest field type invalid",
    )
    for entry in entries:
        require(
            entry.startswith("$BUILD/"),
            "linked project object manifest path invalid",
        )
        relative = validate_relative_path(
            entry.removeprefix("$BUILD/"),
            "linked project object manifest path",
        )
        require(
            PurePosixPath(relative).suffix.lower() in {".o", ".obj"},
            "linked project object manifest path invalid",
        )
    require(
        entries == sorted(entries, key=lambda item: item.encode("utf-8")),
        "linked project object manifest ordering differs",
    )
    expected_counter = Counter(expected_entries)
    actual_counter = Counter(entries)
    require(
        not any(
            actual_counter[path] > expected_counter[path]
            for path in expected_counter
        ),
        "linked project object manifest has duplicate object",
    )
    require(
        not set(actual_counter).difference(expected_counter),
        "linked project object manifest has extra object",
    )
    require(
        not any(
            actual_counter[path] < expected_counter[path]
            for path in expected_counter
        ),
        "linked project object manifest is missing object",
    )
    require(
        actual_counter == expected_counter,
        "linked project object manifest coverage differs",
    )


def validate_non_project_map_load_manifest(entries: Any) -> None:
    require(
        type(entries) is list and entries,
        "link map non-project load manifest missing or empty",
    )
    classification_names = {
        "linker_stubs": frozenset({"linker stubs"}),
        "toolchain_crt_object": APPROVED_TOOLCHAIN_CRT_OBJECTS,
        "toolchain_library": APPROVED_TOOLCHAIN_LIBRARIES,
    }
    for entry in entries:
        require(
            type(entry) is dict and set(entry) == NON_PROJECT_MAP_LOAD_FIELDS,
            "link map non-project load fields changed",
        )
        classification = entry["classification"]
        name = entry["name"]
        require(
            type(classification) is str
            and type(name) is str
            and name in classification_names.get(classification, frozenset()),
            "link map non-project classification/name differs",
        )
        validate_hash(
            entry["load_path_sha256"],
            "link map non-project load path hash",
        )


def validate_link_map_object_closure(
    closure: Any,
    compiled_object_manifest: list[dict[str, Any]],
    map_artifact: dict[str, Any],
) -> None:
    require(
        type(closure) is dict and set(closure) == LINK_MAP_OBJECT_CLOSURE_FIELDS,
        "link map object closure fields changed",
    )
    expected_project_objects = [
        entry["logical_object_path"] for entry in compiled_object_manifest
    ]
    validate_linked_project_object_manifest(
        closure["linked_project_object_manifest"],
        expected_project_objects,
    )
    validate_non_project_map_load_manifest(
        closure["non_project_load_manifest"]
    )
    validate_relative_path(
        closure["map_artifact_path"],
        "link map artifact path",
    )
    validate_hash(
        closure["map_artifact_sha256"],
        "link map artifact hash",
    )
    require(
        closure["map_artifact_path"] == map_artifact["path"]
        and closure["map_artifact_sha256"] == map_artifact["sha256"],
        "link map closure differs from map artifact",
    )


def classify_non_project_map_load(payload: str) -> dict[str, str]:
    if payload == "linker stubs":
        return {
            "classification": "linker_stubs",
            "name": payload,
            "load_path_sha256": sha256_bytes(payload.encode("utf-8")),
        }
    normalized = payload.replace("\\", "/")
    require(
        re.fullmatch(r"[A-Za-z]:/.+", normalized) is not None
        and "/arm-none-eabi/" in normalized.casefold(),
        "link map LOAD input classification is unsupported",
    )
    name = normalized.rsplit("/", 1)[-1]
    if name in APPROVED_TOOLCHAIN_CRT_OBJECTS:
        classification = "toolchain_crt_object"
    elif name in APPROVED_TOOLCHAIN_LIBRARIES:
        classification = "toolchain_library"
    else:
        raise CaptureError("link map LOAD input classification is unsupported")
    return {
        "classification": classification,
        "name": name,
        "load_path_sha256": sha256_bytes(payload.encode("utf-8")),
    }


def parse_link_map_object_closure(
    map_data: bytes,
    map_artifact_path: str,
    expected_project_objects: list[str],
) -> dict[str, Any]:
    require(type(map_data) is bytes and map_data, "link map input is empty")
    require(len(map_data) <= 64 * 1024 * 1024, "link map input is too large")
    require(not map_data.startswith(b"\xef\xbb\xbf"), "link map BOM is forbidden")
    require(b"\x00" not in map_data, "link map contains NUL")
    text = map_data.decode("utf-8", errors="strict")
    lines = text.splitlines()
    marker_indexes = [
        index
        for index, line in enumerate(lines)
        if line == "Linker script and memory map"
    ]
    require(len(marker_indexes) == 1, "link map structure marker differs")
    project_objects: list[str] = []
    non_project_loads: list[dict[str, str]] = []
    load_count = 0
    for index, line in enumerate(lines):
        require(
            re.match(r"^[ \t]+LOAD(?:[ \t]|$)", line) is None,
            "link map LOAD record format is ambiguous",
        )
        if not line.startswith("LOAD"):
            continue
        require(
            index > marker_indexes[0]
            and line.startswith("LOAD ")
            and line == line.rstrip()
            and line.count("\t") == 0,
            "link map LOAD record format is ambiguous",
        )
        payload = line.removeprefix("LOAD ")
        require(
            payload and payload == payload.strip(),
            "link map LOAD record format is ambiguous",
        )
        load_count += 1
        if payload.startswith("./"):
            relative = validate_relative_path(
                payload.removeprefix("./"),
                "link map project object",
            )
            require(
                PurePosixPath(relative).suffix.lower() in {".o", ".obj"},
                "link map project object path invalid",
            )
            project_objects.append(f"$BUILD/{relative}")
        else:
            non_project_loads.append(classify_non_project_map_load(payload))
    require(load_count > 0, "link map LOAD records missing")
    project_objects.sort(key=lambda item: item.encode("utf-8"))
    validate_linked_project_object_manifest(
        project_objects,
        expected_project_objects,
    )
    validate_non_project_map_load_manifest(non_project_loads)
    return {
        "map_artifact_path": validate_relative_path(
            map_artifact_path,
            "link map artifact path",
        ),
        "map_artifact_sha256": sha256_bytes(map_data),
        "linked_project_object_manifest": project_objects,
        "non_project_load_manifest": non_project_loads,
    }


def validate_defines(defines: Any, label: str) -> dict[str, str]:
    require(type(defines) is list and defines, f"{label} must be non-empty")
    names: list[str] = []
    result: dict[str, str] = {}
    for index, entry in enumerate(defines):
        require(
            type(entry) is dict and set(entry) == {"name", "value"},
            f"{label}[{index}] fields changed",
        )
        name = entry["name"]
        value = entry["value"]
        require(
            type(name) is str
            and re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name) is not None
            and type(value) is str,
            f"{label}[{index}] invalid",
        )
        names.append(name)
        result[name] = value
    require(names == sorted(names) and len(names) == len(set(names)), f"{label} not sorted")
    return result


def expected_object_path(source: str) -> str:
    return str(PurePosixPath(source).with_suffix(".o"))


def expected_dependency_path(source: str) -> str:
    return str(PurePosixPath(source).with_suffix(".d"))


def validate_objects_makefile_contract(
    make_text: str,
    objects_text: str | None,
) -> None:
    require(objects_text is not None, "generated objects.mk is missing")
    active_make_lines = [
        line.strip()
        for line in make_text.splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    objects_references = [
        line for line in active_make_lines if "objects.mk" in line.casefold()
    ]
    require(
        objects_references == ["-include objects.mk"],
        "makefile must actively include objects.mk exactly once",
    )
    active_objects_lines = [
        line.strip()
        for line in objects_text.splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    variables: list[str] = []
    for line in active_objects_lines:
        assignment = re.fullmatch(
            r"(USER_OBJS|LIBS)[ \t]*:=[ \t]*",
            line,
        )
        require(
            assignment is not None,
            "objects.mk contains an unsupported active statement",
        )
        variables.append(assignment.group(1))
    require(
        variables == ["USER_OBJS", "LIBS"],
        "objects.mk assignments are missing, repeated, or reordered",
    )


def normalize_recipe_line(line: str) -> str:
    return " ".join(line.strip().split())


def validate_link_recipe_input_contract(
    link_recipe: str,
    expected_compiler_name: str | None = None,
    allow_printf_float: bool = False,
) -> None:
    try:
        tokens = shlex.split(link_recipe, posix=False)
    except ValueError as exc:
        raise CaptureError("link recipe cannot be tokenized") from exc
    require(tokens, "link recipe is empty")
    if expected_compiler_name is not None:
        compiler_token = Path(tokens[0].strip('"')).name
        if compiler_token.casefold().endswith(".exe"):
            compiler_token = compiler_token[:-4]
        require(
            compiler_token == expected_compiler_name,
            "link recipe compiler differs from selected compiler",
        )
    response_files = [
        token[1:].strip('"') for token in tokens if token.startswith("@")
    ]
    require(
        response_files == ["objects.list"],
        "link recipe must reference objects.list exactly once",
    )
    variables = [token for token in tokens if token.startswith("$(")]
    require(
        variables == ["$(USER_OBJS)", "$(LIBS)"],
        "link recipe variables are missing, repeated, or reordered",
    )
    require(
        all("$(" not in token or token in variables for token in tokens),
        "link recipe contains an unsupported variable",
    )
    output_indexes = [index for index, token in enumerate(tokens) if token == "-o"]
    require(
        len(output_indexes) == 1
        and output_indexes[0] + 1 < len(tokens)
        and tokens[output_indexes[0] + 1].strip('"').casefold().endswith(".elf"),
        "link recipe output contract differs",
    )
    linker_script_indexes = [
        index
        for index, token in enumerate(tokens)
        if token == "-T" or (token.startswith("-T") and len(token) > 2)
    ]
    require(
        len(linker_script_indexes) == 1
        and (
            tokens[linker_script_indexes[0]] != "-T"
            or linker_script_indexes[0] + 1 < len(tokens)
        ),
        "link recipe must reference one linker script",
    )
    specs = [token for token in tokens if token.startswith("--specs=")]
    require(
        specs == ["--specs=nosys.specs", "--specs=nano.specs"],
        "link recipe specs set differs",
    )
    require(
        tokens.count("-Wl,--start-group") == 1
        and tokens.count("-Wl,--end-group") == 1
        and tokens.count("-lc") == 1
        and tokens.count("-lm") == 1
        and tokens.index("-Wl,--start-group") < tokens.index("-lc")
        < tokens.index("-lm") < tokens.index("-Wl,--end-group"),
        "link recipe standard library group differs",
    )
    unresolved_symbol_indexes = [
        index for index, token in enumerate(tokens) if token == "-u"
    ]
    if allow_printf_float:
        printf_float_valid = (
            len(unresolved_symbol_indexes) == 1
            and unresolved_symbol_indexes[0] + 1 < len(tokens)
            and tokens[unresolved_symbol_indexes[0] + 1] == "_printf_float"
            and tokens.count("_printf_float") == 1
        )
    else:
        printf_float_valid = (
            not unresolved_symbol_indexes and "_printf_float" not in tokens
        )
    require(
        printf_float_valid,
        "link recipe printf-float option differs",
    )

    structural_indexes = {0}
    for output_index in output_indexes:
        structural_indexes.update({output_index, output_index + 1})
    for linker_script_index in linker_script_indexes:
        structural_indexes.add(linker_script_index)
        if tokens[linker_script_index] == "-T":
            structural_indexes.add(linker_script_index + 1)
    if allow_printf_float:
        structural_indexes.update(
            {
                unresolved_symbol_indexes[0],
                unresolved_symbol_indexes[0] + 1,
            }
        )
    map_option_count = 0
    for index, raw_token in enumerate(tokens):
        token = raw_token.strip('"')
        if index in structural_indexes:
            continue
        if raw_token.startswith("@") or raw_token in variables:
            continue
        require(
            token != "-L" and not token.startswith("-L"),
            "link recipe contains an unsupported library search path",
        )
        require(token != "-Xlinker", "link recipe contains an unsupported linker escape")
        if token in {"-lc", "-lm"}:
            continue
        lowered = token.casefold()
        linker_parts = lowered.split(",") if lowered.startswith("-wl,") else []
        hardcoded_library = lowered.startswith("-l") or any(
            part.startswith("-l") for part in linker_parts
        )
        hardcoded_file = re.search(
            r"\.(?:a|lib|o|obj|so)(?:$|,)",
            lowered,
        ) is not None
        require(
            not hardcoded_library and not hardcoded_file,
            "link recipe contains a hardcoded object or library input",
        )
        require(
            not any(
                part.startswith("@")
                or part == "-t"
                or part.startswith("-t=")
                or part.startswith("--script")
                for part in linker_parts
            ),
            "link recipe contains an unsupported linker escape",
        )
        if raw_token.startswith("-Wl,-Map="):
            map_output = raw_token.split("=", 1)[1].strip('"')
            require(
                map_output != ""
                and "," not in map_output
                and map_output.casefold().endswith(".map"),
                "link recipe map output contract differs",
            )
            map_option_count += 1
            continue
        require(
            token.startswith("-"),
            "link recipe contains an unsupported positional input",
        )
        require(
            raw_token in APPROVED_LINK_OPTIONS,
            "link recipe contains an unsupported option",
        )
    require(map_option_count == 1, "link recipe map output contract differs")


def expanded_link_recipes(output: bytes) -> list[str]:
    require(len(output) <= 8 * 1024 * 1024, "build output is unexpectedly large")
    try:
        text = output.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise CaptureError("build output is not UTF-8") from exc
    return [
        normalize_recipe_line(line)
        for line in text.splitlines()
        if re.search(r'(?:^|\s)-o\s+"?[^"\s]+\.elf"?(?:\s|$)', line)
        is not None
    ]


def validate_expanded_link_recipe(
    link_recipe: str,
    dry_run_stdout: bytes,
    allow_printf_float: bool = False,
) -> str:
    validate_link_recipe_input_contract(
        link_recipe,
        allow_printf_float=allow_printf_float,
    )
    expected = link_recipe
    for variable in ("USER_OBJS", "LIBS"):
        expected = expected.replace(f"$({variable})", "")
    require("$(" not in expected, "link recipe contains an unsupported variable")
    expected = normalize_recipe_line(expected)
    expanded_links = expanded_link_recipes(dry_run_stdout)
    require(
        expanded_links == [expected],
        "expanded link recipe differs or external objects/libraries are present",
    )
    return expected


def validate_workspace_configuration_evidence(
    language_settings_data: bytes,
    managed_builder_preferences_data: bytes,
    configuration_id: str,
    configuration_name: str,
) -> None:
    require(
        len(language_settings_data) <= 8 * 1024 * 1024
        and len(managed_builder_preferences_data) <= 8 * 1024 * 1024,
        "workspace configuration evidence is unexpectedly large",
    )
    require(
        not language_settings_data.startswith(b"\xef\xbb\xbf")
        and not managed_builder_preferences_data.startswith(b"\xef\xbb\xbf"),
        "workspace configuration evidence must not contain a UTF-8 BOM",
    )
    language_text = language_settings_data.decode("utf-8", errors="strict")
    preferences_text = managed_builder_preferences_data.decode(
        "utf-8",
        errors="strict",
    )
    language_root = ET.fromstring(language_text)
    language_configurations = [
        child
        for child in language_root
        if local_name(child.tag) == "configuration"
    ]
    require(
        len(language_configurations) == 1,
        "workspace language-settings configuration is ambiguous",
    )
    language_configuration = language_configurations[0]
    require(
        language_configuration.get("id") == configuration_id,
        "workspace language-settings configuration ID differs",
    )
    require(
        language_configuration.get("name") == configuration_name,
        "workspace language-settings configuration name differs",
    )
    require(
        set(CONFIGURATION_ID_PATTERN.findall(language_text)) == {configuration_id},
        "workspace language-settings contains another configuration ID",
    )
    require(
        set(CONFIGURATION_ID_PATTERN.findall(preferences_text)) == {configuration_id},
        "workspace managed-builder preferences configuration ID differs",
    )


def collect_workspace_configuration_witness(
    workspace_directory: Path,
    isolated_cproject: Path,
    evidence_directory: Path,
    configuration_id: str,
    configuration_name: str,
) -> tuple[dict[str, Any], int]:
    workspace_directory = workspace_directory.resolve(strict=True)
    evidence_root_class(workspace_directory)
    language_settings = (
        workspace_directory
        / ".metadata/.plugins/org.eclipse.cdt.core/"
        "LTD_MAIN_CPU2.language.settings.xml"
    )
    managed_builder_preferences = (
        workspace_directory
        / ".metadata/.plugins/org.eclipse.core.runtime/.settings/"
        "org.eclipse.cdt.managedbuilder.core.prefs"
    )
    require(
        language_settings.is_file() and managed_builder_preferences.is_file(),
        "workspace configuration witness files are missing",
    )
    language_data = language_settings.read_bytes()
    preferences_data = managed_builder_preferences.read_bytes()
    snapshot_language_settings = (
        evidence_directory / "workspace-language-settings.xml"
    )
    snapshot_managed_builder_preferences = (
        evidence_directory / "workspace-managedbuilder.prefs"
    )
    snapshot_isolated_cproject = evidence_directory / "isolated-cproject.xml"
    require(
        snapshot_language_settings.is_file()
        and snapshot_managed_builder_preferences.is_file()
        and snapshot_isolated_cproject.is_file(),
        "workspace configuration witness snapshots are missing",
    )
    require(
        snapshot_language_settings.read_bytes() == language_data
        and snapshot_managed_builder_preferences.read_bytes() == preferences_data
        and snapshot_isolated_cproject.read_bytes() == isolated_cproject.read_bytes(),
        "workspace configuration witness snapshots differ",
    )
    validate_workspace_configuration_evidence(
        language_data,
        preferences_data,
        configuration_id,
        configuration_name,
    )
    witness_mtime_ns = min(
        language_settings.stat().st_mtime_ns,
        managed_builder_preferences.stat().st_mtime_ns,
    )
    require(
        witness_mtime_ns >= isolated_cproject.stat().st_mtime_ns,
        "workspace configuration witness predates isolated .cproject",
    )
    return (
        {
            "configuration_id": configuration_id,
            "configuration_name": configuration_name,
            "language_settings_sha256": sha256_bytes(language_data),
            "managed_builder_preferences_sha256": sha256_bytes(
                preferences_data
            ),
        },
        language_settings.stat().st_mtime_ns,
    )


def validate_build_command_record(
    command: Any,
    configuration_id: str,
    configuration_name: str,
    isolated_root: Path,
    workspace_directory: Path,
) -> Path:
    require(
        type(command) is dict and set(command) == BUILD_COMMAND_FIELDS,
        "build command fields changed",
    )
    for field in (
        "configurationId",
        "executable",
        "project",
        "workingDirectory",
        "workspace",
    ):
        require(
            type(command[field]) is str and command[field],
            f"build command {field} is invalid",
        )
    require(
        command["configurationId"] == configuration_id,
        "build command configuration ID differs",
    )
    require(
        Path(command["project"]).resolve(strict=True) == isolated_root,
        "build command project differs",
    )
    require(
        Path(command["workspace"]).resolve(strict=True) == workspace_directory,
        "build command workspace differs",
    )
    require(
        Path(command["workingDirectory"]).resolve(strict=True)
        == REPOSITORY_ROOT.resolve(strict=True),
        "build command working directory differs",
    )
    expected_arguments = [
        "--launcher.suppressErrors",
        "-nosplash",
        "-application",
        "org.eclipse.cdt.managedbuilder.core.headlessbuild",
        "-data",
        str(workspace_directory),
        "-import",
        str(isolated_root),
        "-cleanBuild",
        f"{isolated_root.name}/{configuration_name}",
    ]
    require(
        command["arguments"] == expected_arguments,
        "build command arguments differ",
    )
    executable = Path(command["executable"]).resolve(strict=True)
    require(executable.is_file(), "CubeIDE executable is missing")
    return executable


def validate_build_stdout(
    stdout_data: bytes,
    configuration_name: str,
    project_name: str,
    link_recipe: str,
    allow_printf_float: bool,
) -> str:
    require(len(stdout_data) <= 8 * 1024 * 1024, "build stdout is unexpectedly large")
    stdout_text = stdout_data.decode("utf-8", errors="strict")
    marker = (
        f"**** Build of configuration {configuration_name} "
        f"for project {project_name} ****"
    )
    require(stdout_text.count(marker) == 1, "build log configuration marker differs")
    actual_build_section = stdout_text.split(marker, maxsplit=1)[1]
    require(
        actual_build_section.count("Build Finished. 0 errors, 0 warnings.") == 1
        and "Build Failed" not in actual_build_section,
        "build log success marker differs",
    )
    return validate_expanded_link_recipe(
        link_recipe,
        stdout_data,
        allow_printf_float,
    )


def collect_build_execution_witness(
    evidence_directory: Path,
    configuration_id: str,
    configuration_name: str,
    isolated_root: Path,
    workspace_directory: Path,
    link_recipe: str,
    allow_printf_float: bool,
) -> dict[str, Any]:
    evidence_directory = evidence_directory.resolve(strict=True)
    evidence_root_class(evidence_directory)
    paths = {
        name: evidence_directory / name
        for name in ("command.json", "exit-code.txt", "stderr.log", "stdout.log")
    }
    require(
        all(path.is_file() for path in paths.values()),
        "build execution witness files are missing",
    )
    command_data = paths["command.json"].read_bytes()
    command = strict_json_file(paths["command.json"])
    executable = validate_build_command_record(
        command,
        configuration_id,
        configuration_name,
        isolated_root,
        workspace_directory,
    )
    exit_code_data = paths["exit-code.txt"].read_bytes()
    require(
        exit_code_data in {b"0", b"0\n", b"0\r\n"},
        "CubeIDE build exit code differs",
    )
    stdout_data = paths["stdout.log"].read_bytes()
    stderr_data = paths["stderr.log"].read_bytes()
    require(len(stderr_data) <= 8 * 1024 * 1024, "build stderr is unexpectedly large")
    stderr_data.decode("utf-8", errors="strict")
    actual_link_recipe = validate_build_stdout(
        stdout_data,
        configuration_name,
        isolated_root.name,
        link_recipe,
        allow_printf_float,
    )
    return {
        "actual_link_recipe_sha256": sha256_bytes(
            actual_link_recipe.encode("utf-8")
        ),
        "clean_build_target": f"{isolated_root.name}/{configuration_name}",
        "command_record_sha256": sha256_bytes(command_data),
        "configuration_id": configuration_id,
        "configuration_name": configuration_name,
        "cubeide_executable_sha256": sha256_file(executable),
        "exit_code": 0,
        "exit_code_sha256": sha256_bytes(exit_code_data),
        "project_name": isolated_root.name,
        "stderr_sha256": sha256_bytes(stderr_data),
        "stdout_sha256": sha256_bytes(stdout_data),
    }


def build_execution_recipe_witness(
    witness: dict[str, Any],
) -> dict[str, Any]:
    return {
        field: witness[field]
        for field in BUILD_EXECUTION_RECIPE_WITNESS_FIELDS
    }


def artifact_freshness_floor_ns(
    kind: str,
    object_latest_ns: int,
    link_input_latest_ns: int,
    elf_mtime_ns: int,
) -> int:
    require(kind in SUPPORTED_ARTIFACT_KINDS, f"unsupported artifact kind: {kind}")
    link_floor_ns = max(object_latest_ns, link_input_latest_ns)
    if kind in {"bin", "hex"}:
        return max(link_floor_ns, elf_mtime_ns)
    return link_floor_ns


def validate_artifact_freshness(
    kind: str,
    artifact_mtime_ns: int,
    object_latest_ns: int,
    link_input_latest_ns: int,
    elf_mtime_ns: int,
) -> None:
    require(
        artifact_mtime_ns
        >= artifact_freshness_floor_ns(
            kind,
            object_latest_ns,
            link_input_latest_ns,
            elf_mtime_ns,
        ),
        f"artifact is stale: {kind}",
    )


def seal_receipt(receipt: dict[str, Any]) -> dict[str, Any]:
    sealed = copy.deepcopy(receipt)
    sealed[BUILD_IDENTITY_HASH_FIELD] = "0" * 64
    sealed[BUILD_IDENTITY_HASH_FIELD] = calculate_receipt_hash(
        sealed,
        BUILD_IDENTITY_HASH_FIELD,
    )
    return sealed


def seal_report(report: dict[str, Any]) -> dict[str, Any]:
    sealed = copy.deepcopy(report)
    sealed[REPORT_HASH_FIELD] = "0" * 64
    payload = {key: value for key, value in sealed.items() if key != REPORT_HASH_FIELD}
    sealed[REPORT_HASH_FIELD] = sha256_bytes(canonical_json_bytes(payload))
    return sealed


def validate_capture_report(report: Any) -> None:
    require(type(report) is dict, "capture report must be an object")
    require(set(report) == REPORT_FIELDS, "capture report fields changed")
    require(report["schema_version"] == 4, "capture report schema changed")
    require(
        report["capture_kind"] == "cubeide_isolated_configuration_observation",
        "capture kind changed",
    )
    require(report["approval_state"] == "observed_unapproved", "approval state changed")
    require(report["gate_effect"] == "none", "capture must be gate-neutral")
    require(
        report["prohibited_outputs"] == list(PROHIBITED_OUTPUTS),
        "prohibited output contract changed",
    )
    configuration_id = report["configuration_id"]
    configuration_name = report["configuration_name"]
    require(
        type(configuration_id) is str
        and CONFIGURATION_ID_PATTERN.fullmatch(configuration_id) is not None,
        "configuration ID is invalid",
    )
    require(type(configuration_name) is str and configuration_name, "configuration name invalid")
    source_configuration = report["source_configuration"]
    isolated_configuration = report["isolated_configuration"]
    validate_configuration(source_configuration, "source_configuration")
    validate_configuration(isolated_configuration, "isolated_configuration")
    require(source_configuration["id"] == configuration_id, "unknown configuration ID")
    require(isolated_configuration["id"] == configuration_id, "isolated ID differs")
    require(
        source_configuration["name"] == configuration_name
        and isolated_configuration["name"] == configuration_name,
        "configuration display name differs",
    )
    require(
        source_configuration["fingerprint_sha256"]
        == isolated_configuration["fingerprint_sha256"],
        "isolated configuration differs from its source definition",
    )
    require(
        type(report["isolated_configuration_count"]) is int
        and report["isolated_configuration_count"] == 1,
        "isolated project must contain exactly one configuration",
    )
    same_name_ids = report["same_name_configuration_ids"]
    require(
        type(same_name_ids) is list
        and all(type(item) is str for item in same_name_ids)
        and same_name_ids == sorted(same_name_ids)
        and len(same_name_ids) == len(set(same_name_ids))
        and configuration_id in same_name_ids,
        "same-name configuration inventory is invalid",
    )
    require(
        report["recipe_configuration_ids"] == [configuration_id],
        "generated recipe is not uniquely bound to the selected ID",
    )
    workspace_witness = report["workspace_configuration_witness"]
    require(
        type(workspace_witness) is dict
        and set(workspace_witness) == WORKSPACE_CONFIGURATION_WITNESS_FIELDS,
        "workspace witness fields changed",
    )
    require(
        workspace_witness["configuration_id"] == configuration_id,
        "workspace witness ID differs",
    )
    require(
        workspace_witness["configuration_name"] == configuration_name,
        "workspace witness name differs",
    )
    for field in (
        "language_settings_sha256",
        "managed_builder_preferences_sha256",
    ):
        validate_hash(workspace_witness[field], f"workspace witness {field}")

    build_execution_witness = report["build_execution_witness"]
    require(
        type(build_execution_witness) is dict
        and set(build_execution_witness) == BUILD_EXECUTION_WITNESS_FIELDS,
        "build execution witness fields changed",
    )
    require(
        build_execution_witness["configuration_id"] == configuration_id,
        "build execution witness ID differs",
    )
    require(
        build_execution_witness["configuration_name"] == configuration_name,
        "build execution witness name differs",
    )
    require(
        build_execution_witness["project_name"] == "LTD_MAIN_CPU2"
        and build_execution_witness["clean_build_target"]
        == f"LTD_MAIN_CPU2/{configuration_name}",
        "build execution witness target differs",
    )
    require(
        type(build_execution_witness["exit_code"]) is int
        and build_execution_witness["exit_code"] == 0,
        "build execution witness exit code differs",
    )
    for field in BUILD_EXECUTION_WITNESS_FIELDS - {
        "clean_build_target",
        "configuration_id",
        "configuration_name",
        "exit_code",
        "project_name",
    }:
        validate_hash(
            build_execution_witness[field],
            f"build execution witness {field}",
        )
    artifact_contract = report["artifact_contract"]
    require(
        type(artifact_contract) is dict
        and set(artifact_contract)
        == {"name", "extension", "type", "required_kinds"},
        "artifact contract fields changed",
    )
    require(
        artifact_contract["name"] == source_configuration["artifact_name"]
        and artifact_contract["extension"]
        == source_configuration["artifact_extension"]
        and artifact_contract["type"] == source_configuration["artifact_type"],
        "artifact contract differs from .cproject",
    )
    required_artifact_kinds = artifact_contract["required_kinds"]
    require(
        type(required_artifact_kinds) is list
        and all(type(item) is str for item in required_artifact_kinds)
        and required_artifact_kinds == sorted(required_artifact_kinds)
        and len(required_artifact_kinds) == len(set(required_artifact_kinds))
        and CORE_ARTIFACT_KINDS.issubset(required_artifact_kinds)
        and set(required_artifact_kinds).issubset(SUPPORTED_ARTIFACT_KINDS),
        "required artifact kinds differ",
    )

    validate_manifest(report["generated_files"], "generated_files")
    generated_paths = {entry["path"] for entry in report["generated_files"]}
    require(
        REQUIRED_GENERATED_FILES.issubset(generated_paths)
        and any(path.endswith("/subdir.mk") for path in generated_paths),
        "generated makefile closure is incomplete",
    )
    objects = report["objects"]
    require(
        type(objects) is list
        and all(type(item) is str for item in objects)
        and objects == sorted(objects)
        and len(objects) == len(set(objects))
        and all(validate_relative_path(item, "objects[]") for item in objects),
        "object list is invalid",
    )
    translation_units = report["translation_units"]
    require(type(translation_units) is list and translation_units, "translation units missing")
    sources: list[str] = []
    unit_objects: list[str] = []
    unit_defines: list[list[dict[str, str]]] = []
    compiler_names: set[str] = set()
    for index, unit in enumerate(translation_units):
        require(
            type(unit) is dict and set(unit) == TRANSLATION_UNIT_FIELDS,
            f"translation_units[{index}] fields changed",
        )
        source = validate_relative_path(
            unit["source"],
            f"translation_units[{index}].source",
        )
        object_path = validate_relative_path(
            unit["object"],
            f"translation_units[{index}].object",
        )
        dependency = validate_relative_path(
            unit["dependency"], f"translation_units[{index}].dependency"
        )
        dependency_source = validate_relative_path(
            unit["dependency_source"],
            f"translation_units[{index}].dependency_source",
        )
        require(
            PurePosixPath(source).suffix.lower() in SUPPORTED_SOURCE_SUFFIXES,
            f"unsupported translation unit: {source}",
        )
        require(
            not is_candidate_validation_path(source),
            "candidate source selected",
        )
        require(
            object_path == expected_object_path(source),
            "translation unit object mismatch",
        )
        require(
            dependency == expected_dependency_path(source),
            "translation unit dependency missing",
        )
        require(dependency_source == source, "dependency source differs")
        require(type(unit["compiler"]) is str and unit["compiler"], "compiler missing")
        validate_hash(unit["recipe_sha256"], "translation unit recipe hash")
        validate_defines(unit["defines"], "translation unit defines")
        sources.append(source)
        unit_objects.append(object_path)
        compiler_names.add(unit["compiler"])
        if PurePosixPath(source).suffix.lower() == ".c":
            unit_defines.append(unit["defines"])
    require(
        sources == sorted(sources) and len(sources) == len(set(sources)),
        "translation units not sorted",
    )
    require(sorted(unit_objects) == objects, "objects.list differs from translation units")
    validate_compiled_object_manifest(
        report["compiled_object_manifest"],
        translation_units,
    )
    require(
        unit_defines
        and all(item == unit_defines[0] for item in unit_defines),
        "translation unit defines diverge",
    )
    resolved_defines = report["resolved_defines"]
    resolved = validate_defines(resolved_defines, "resolved_defines")
    require(unit_defines[0] == resolved_defines, "resolved defines differ from recipes")
    require(
        resolved.get("CPU2_USART1_COMMAND_RX_ENABLED") in {"0", "1"},
        "resolved USART1 define missing",
    )
    expected_branch = (
        "RX_DMA_ENABLED"
        if resolved["CPU2_USART1_COMMAND_RX_ENABLED"] == "1"
        else "IDLE_DMA_NVIC_DISABLED"
    )
    require(report["init2_branch"] == expected_branch, "Init2 branch differs")

    make_dry_run = report["make_dry_run"]
    require(
        type(make_dry_run) is dict
        and set(make_dry_run)
        == {"command", "exit_code", "stdout_sha256", "stderr_sha256", "make_sha256"},
        "make dry-run fields changed",
    )
    require(
        type(make_dry_run["command"]) is list
        and len(make_dry_run["command"]) >= 4
        and all(type(item) is str and item for item in make_dry_run["command"])
        and make_dry_run["command"][-3:] == ["-n", "clean", "all"]
        and type(make_dry_run["exit_code"]) is int
        and make_dry_run["exit_code"] == 0,
        "clean make dry-run failed",
    )
    for field in ("stdout_sha256", "stderr_sha256", "make_sha256"):
        validate_hash(make_dry_run[field], f"make_dry_run.{field}")
    toolchain = report["toolchain"]
    require(
        type(toolchain) is dict
        and set(toolchain)
        == {
            "vendor",
            "compiler_name",
            "compiler_version",
            "compiler_sha256",
            "make_name",
            "make_version",
            "make_sha256",
            "generated_toolchain_version",
        },
        "toolchain fields changed",
    )
    for field in (
        "vendor",
        "compiler_name",
        "compiler_version",
        "make_name",
        "make_version",
        "generated_toolchain_version",
    ):
        require(
            type(toolchain[field]) is str and toolchain[field],
            f"toolchain.{field} invalid",
        )
    validate_hash(toolchain["compiler_sha256"], "toolchain.compiler_sha256")
    validate_hash(toolchain["make_sha256"], "toolchain.make_sha256")
    require(
        compiler_names == {toolchain["compiler_name"]},
        "compiler recipe differs from toolchain",
    )
    require(
        make_dry_run["make_sha256"] == toolchain["make_sha256"],
        "make tool differs",
    )
    generated_version = re.search(
        r"[0-9]+\.[0-9]+",
        toolchain["generated_toolchain_version"],
    )
    actual_version = re.search(r"[0-9]+\.[0-9]+", toolchain["compiler_version"])
    require(
        generated_version is not None
        and actual_version is not None
        and generated_version.group(0) == actual_version.group(0),
        "generated recipe and compiler versions differ",
    )
    validate_manifest(report["source_manifest"], "source_manifest")
    source_paths = {entry["path"] for entry in report["source_manifest"]}
    require(
        set(sources).issubset(source_paths),
        "source manifest omits translation units",
    )
    require(
        {
            PurePosixPath(configuration_name, path).as_posix()
            for path in generated_paths
        }.issubset(source_paths),
        "source manifest omits generated build files",
    )
    require(
        all(not is_candidate_validation_path(path) for path in source_paths),
        "source manifest contains candidate validation inputs",
    )
    recipe_inputs = report["recipe_inputs"]
    require(
        type(recipe_inputs) is dict and set(recipe_inputs) == RECIPE_INPUT_FIELDS,
        "recipe input fields changed",
    )
    validate_hash(report["recipe_signature"], "recipe signature")
    require(
        report["recipe_signature"] == sha256_bytes(canonical_json_bytes(recipe_inputs)),
        "recipe signature mismatch",
    )
    require(
        recipe_inputs["compiler_sha256"] == toolchain["compiler_sha256"],
        "recipe compiler hash differs from toolchain",
    )
    require(
        recipe_inputs["configuration_fingerprint_sha256"]
        == source_configuration["fingerprint_sha256"],
        "recipe configuration fingerprint differs",
    )
    require(
        recipe_inputs["generated_manifest_sha256"]
        == sha256_bytes(canonical_json_bytes(report["generated_files"])),
        "recipe generated manifest differs",
    )
    validate_hash(recipe_inputs["link_recipe_sha256"], "recipe link hash")
    require(
        recipe_inputs["make_dry_run_sha256"] == make_dry_run["stdout_sha256"],
        "recipe make dry-run hash differs",
    )
    require(
        recipe_inputs["translation_unit_recipe_sha256"]
        == [unit["recipe_sha256"] for unit in translation_units],
        "recipe translation-unit hashes differ",
    )
    require(
        recipe_inputs["workspace_configuration_witness_sha256"]
        == sha256_bytes(canonical_json_bytes(workspace_witness)),
        "recipe workspace witness differs",
    )
    require(
        recipe_inputs["build_execution_recipe_witness_sha256"]
        == sha256_bytes(
            canonical_json_bytes(
                build_execution_recipe_witness(build_execution_witness)
            )
        ),
        "recipe build execution witness differs",
    )
    artifacts = report["artifacts"]
    require(type(artifacts) is list and artifacts, "artifacts missing")
    artifact_kinds: list[str] = []
    for index, artifact in enumerate(artifacts):
        require(
            type(artifact) is dict
            and set(artifact) == {"kind", "path", "sha256", "size", "fresh"},
            f"artifacts[{index}] fields changed",
        )
        kind = artifact["kind"]
        require(type(kind) is str and kind, f"artifacts[{index}].kind invalid")
        validate_relative_path(artifact["path"], f"artifacts[{index}].path")
        validate_hash(artifact["sha256"], f"artifacts[{index}].sha256")
        require(type(artifact["size"]) is int and artifact["size"] > 0, "artifact empty")
        require(artifact["fresh"] == "fresh", "artifact is stale")
        artifact_kinds.append(kind)
    require(
        artifact_kinds == sorted(artifact_kinds)
        and len(artifact_kinds) == len(set(artifact_kinds))
        and artifact_kinds == required_artifact_kinds,
        "artifact set differs",
    )
    map_artifacts = [
        artifact for artifact in artifacts if artifact["kind"] == "map"
    ]
    require(len(map_artifacts) == 1, "map artifact set differs")
    validate_link_map_object_closure(
        report["link_map_object_closure"],
        report["compiled_object_manifest"],
        map_artifacts[0],
    )
    require(
        report["output_directory_class"] in {"tmp", "outputs"},
        "output directory is outside evidence roots",
    )
    receipt = report["build_identity_receipt"]
    validate_build_identity_receipt(receipt)
    require(
        receipt["build_system"] == "STM32CubeIDE",
        "receipt build system differs",
    )
    require(
        receipt["build_configuration"] == configuration_name,
        "receipt name differs",
    )
    require(
        receipt["build_configuration_id"] == configuration_id,
        "receipt ID differs",
    )
    require(receipt["resolved_defines"] == resolved_defines, "receipt defines differ")
    require(receipt["init2_branch"] == report["init2_branch"], "receipt Init2 differs")
    require(
        receipt["canonical_build_recipe_hash"] == report["recipe_signature"],
        "receipt recipe differs",
    )
    require(
        receipt["source_hash"]
        == sha256_bytes(canonical_json_bytes(report["source_manifest"])),
        "receipt source hash differs",
    )
    require(
        receipt["toolchain_id"]
        == {
            "vendor": toolchain["vendor"],
            "name": toolchain["compiler_name"],
            "version": toolchain["compiler_version"],
            "executable_sha256": toolchain["compiler_sha256"],
        },
        "receipt toolchain differs",
    )
    validate_hash(report[REPORT_HASH_FIELD], REPORT_HASH_FIELD)
    payload = {key: value for key, value in report.items() if key != REPORT_HASH_FIELD}
    require(
        report[REPORT_HASH_FIELD] == sha256_bytes(canonical_json_bytes(payload)),
        "capture report self-hash mismatch",
    )


def synthetic_configuration(configuration_id: str, name: str) -> dict[str, str]:
    fingerprint = sha256_bytes(f"{configuration_id}|{name}".encode("ascii"))
    return {
        "id": configuration_id,
        "name": name,
        "managed_id": configuration_id,
        "managed_name": name,
        "artifact_name": "${ProjName}",
        "artifact_extension": "elf",
        "artifact_type": "org.eclipse.cdt.build.core.buildArtefactType.exe",
        "fingerprint_sha256": fingerprint,
    }


def synthetic_report() -> dict[str, Any]:
    configuration_id = (
        "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.257296503"
    )
    configuration = synthetic_configuration(configuration_id, "Debug")
    defines = [
        {"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": "1"},
        {"name": "DEBUG", "value": ""},
    ]
    units = [
        {
            "source": "Application/Src/app/app_main.c",
            "object": "Application/Src/app/app_main.o",
            "dependency": "Application/Src/app/app_main.d",
            "dependency_source": "Application/Src/app/app_main.c",
            "compiler": "arm-none-eabi-gcc",
            "defines": copy.deepcopy(defines),
            "recipe_sha256": "1" * 64,
        },
        {
            "source": "Core/Src/main.c",
            "object": "Core/Src/main.o",
            "dependency": "Core/Src/main.d",
            "dependency_source": "Core/Src/main.c",
            "compiler": "arm-none-eabi-gcc",
            "defines": copy.deepcopy(defines),
            "recipe_sha256": "2" * 64,
        },
    ]
    generated_files = [
        {"path": "Application/Src/app/subdir.mk", "sha256": "a" * 64},
        {"path": "Core/Src/subdir.mk", "sha256": "b" * 64},
        {"path": "makefile", "sha256": "c" * 64},
        {"path": "objects.list", "sha256": "d" * 64},
        {"path": "objects.mk", "sha256": "e" * 64},
        {"path": "sources.mk", "sha256": "e" * 64},
    ]
    source_manifest = sorted(
        [
            {"path": "Application/Src/app/app_main.c", "sha256": "3" * 64},
            {"path": "Core/Src/main.c", "sha256": "4" * 64},
            *[
                {
                    "path": PurePosixPath("Debug", item["path"]).as_posix(),
                    "sha256": item["sha256"],
                }
                for item in generated_files
            ],
        ],
        key=lambda item: item["path"],
    )
    toolchain = {
        "vendor": "Arm GNU Toolchain",
        "compiler_name": "arm-none-eabi-gcc",
        "compiler_version": "14.3.1",
        "compiler_sha256": "5" * 64,
        "make_name": "make",
        "make_version": "GNU Make 4.4",
        "make_sha256": "6" * 64,
        "generated_toolchain_version": "GNU Tools for STM32 14.3.rel1",
    }
    make_dry_run = {
        "command": ["make", "-n", "clean", "all"],
        "exit_code": 0,
        "stdout_sha256": "f" * 64,
        "stderr_sha256": "0" * 64,
        "make_sha256": toolchain["make_sha256"],
    }
    workspace_witness = {
        "configuration_id": configuration_id,
        "configuration_name": "Debug",
        "language_settings_sha256": "7" * 64,
        "managed_builder_preferences_sha256": "8" * 64,
    }
    build_execution_witness = {
        "actual_link_recipe_sha256": "9" * 64,
        "clean_build_target": "LTD_MAIN_CPU2/Debug",
        "command_record_sha256": "a" * 64,
        "configuration_id": configuration_id,
        "configuration_name": "Debug",
        "cubeide_executable_sha256": "b" * 64,
        "exit_code": 0,
        "exit_code_sha256": "c" * 64,
        "project_name": "LTD_MAIN_CPU2",
        "stderr_sha256": "d" * 64,
        "stdout_sha256": "e" * 64,
    }
    recipe_inputs = {
        "build_execution_recipe_witness_sha256": sha256_bytes(
            canonical_json_bytes(
                build_execution_recipe_witness(build_execution_witness)
            )
        ),
        "compiler_sha256": toolchain["compiler_sha256"],
        "configuration_fingerprint_sha256": configuration["fingerprint_sha256"],
        "generated_manifest_sha256": sha256_bytes(
            canonical_json_bytes(generated_files)
        ),
        "link_recipe_sha256": "8" * 64,
        "make_dry_run_sha256": make_dry_run["stdout_sha256"],
        "translation_unit_recipe_sha256": [
            unit["recipe_sha256"] for unit in units
        ],
        "workspace_configuration_witness_sha256": sha256_bytes(
            canonical_json_bytes(workspace_witness)
        ),
    }
    recipe_signature = sha256_bytes(canonical_json_bytes(recipe_inputs))
    receipt = seal_receipt(
        {
            "build_system": "STM32CubeIDE",
            "build_configuration": "Debug",
            "build_configuration_id": configuration_id,
            "cpu2_build_variant": "N/A",
            "cmake_build_type": "N/A",
            "resolved_defines": copy.deepcopy(defines),
            "init2_branch": "RX_DMA_ENABLED",
            "toolchain_id": {
                "vendor": toolchain["vendor"],
                "name": toolchain["compiler_name"],
                "version": toolchain["compiler_version"],
                "executable_sha256": toolchain["compiler_sha256"],
            },
            "source_hash": sha256_bytes(canonical_json_bytes(source_manifest)),
            "canonical_build_recipe_hash": recipe_signature,
            BUILD_IDENTITY_HASH_FIELD: "0" * 64,
        }
    )
    return seal_report(
        {
            "schema_version": 4,
            "capture_kind": "cubeide_isolated_configuration_observation",
            "approval_state": "observed_unapproved",
            "gate_effect": "none",
            "prohibited_outputs": list(PROHIBITED_OUTPUTS),
            "configuration_id": configuration_id,
            "configuration_name": "Debug",
            "source_configuration": copy.deepcopy(configuration),
            "isolated_configuration": copy.deepcopy(configuration),
            "isolated_configuration_count": 1,
            "same_name_configuration_ids": sorted(
                [
                    configuration_id,
                    "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.1464277445",
                ]
            ),
            "recipe_configuration_ids": [configuration_id],
            "workspace_configuration_witness": workspace_witness,
            "build_execution_witness": build_execution_witness,
            "artifact_contract": {
                "name": "${ProjName}",
                "extension": "elf",
                "type": "org.eclipse.cdt.build.core.buildArtefactType.exe",
                "required_kinds": ["elf", "hex", "map"],
            },
            "generated_files": generated_files,
            "objects": [
                "Application/Src/app/app_main.o",
                "Core/Src/main.o",
            ],
            "translation_units": units,
            "compiled_object_manifest": [
                {
                    "source_path": "LTD_MAIN_CPU2/Application/Src/app/app_main.c",
                    "logical_object_path": "$BUILD/Application/Src/app/app_main.o",
                    "object_sha256": "7" * 64,
                    "size_bytes": 1,
                },
                {
                    "source_path": "LTD_MAIN_CPU2/Core/Src/main.c",
                    "logical_object_path": "$BUILD/Core/Src/main.o",
                    "object_sha256": "8" * 64,
                    "size_bytes": 2,
                },
            ],
            "link_map_object_closure": {
                "map_artifact_path": "LTD_MAIN_CPU2.map",
                "map_artifact_sha256": "3" * 64,
                "linked_project_object_manifest": [
                    "$BUILD/Application/Src/app/app_main.o",
                    "$BUILD/Core/Src/main.o",
                ],
                "non_project_load_manifest": [
                    {
                        "classification": "toolchain_crt_object",
                        "name": "crt0.o",
                        "load_path_sha256": "4" * 64,
                    },
                    {
                        "classification": "toolchain_library",
                        "name": "libc.a",
                        "load_path_sha256": "5" * 64,
                    },
                    {
                        "classification": "linker_stubs",
                        "name": "linker stubs",
                        "load_path_sha256": "6" * 64,
                    },
                ],
            },
            "resolved_defines": copy.deepcopy(defines),
            "init2_branch": "RX_DMA_ENABLED",
            "make_dry_run": make_dry_run,
            "toolchain": toolchain,
            "source_manifest": source_manifest,
            "recipe_inputs": recipe_inputs,
            "recipe_signature": recipe_signature,
            "artifacts": [
                {
                    "kind": "elf",
                    "path": "LTD_MAIN_CPU2.elf",
                    "sha256": "1" * 64,
                    "size": 1,
                    "fresh": "fresh",
                },
                {
                    "kind": "hex",
                    "path": "LTD_MAIN_CPU2.hex",
                    "sha256": "2" * 64,
                    "size": 1,
                    "fresh": "fresh",
                },
                {
                    "kind": "map",
                    "path": "LTD_MAIN_CPU2.map",
                    "sha256": "3" * 64,
                    "size": 1,
                    "fresh": "fresh",
                },
            ],
            "output_directory_class": "tmp",
            "build_identity_receipt": receipt,
            REPORT_HASH_FIELD: "0" * 64,
        }
    )


def reseal_after_mutation(report: dict[str, Any]) -> dict[str, Any]:
    return seal_report(report)


def reseal_recipe_binding(report: dict[str, Any]) -> None:
    recipe_signature = sha256_bytes(canonical_json_bytes(report["recipe_inputs"]))
    report["recipe_signature"] = recipe_signature
    receipt = copy.deepcopy(report["build_identity_receipt"])
    receipt["canonical_build_recipe_hash"] = recipe_signature
    report["build_identity_receipt"] = seal_receipt(receipt)


def rebind_recipe_input_for_self_test(
    report: dict[str, Any],
    field: str,
    value: Any,
) -> None:
    report["recipe_inputs"][field] = value
    reseal_recipe_binding(report)


def expect_rejected(
    label: str,
    report: dict[str, Any],
) -> None:
    try:
        validate_capture_report(report)
    except (CaptureError, ReceiptContractError) as exc:
        expected_type = (
            ReceiptContractError
            if label == "reject_receipt_self_hash_mismatch"
            else CaptureError
        )
        require(
            type(exc) is expected_type
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"negative mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_configuration_selection_rejected(
    label: str,
    configurations: list[dict[str, str]],
    configuration_id: str,
) -> None:
    try:
        select_configuration(configurations, configuration_id)
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"configuration selection reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_freshness_rejected(
    label: str,
    kind: str,
    artifact_mtime_ns: int,
    object_latest_ns: int,
    link_input_latest_ns: int,
    elf_mtime_ns: int,
) -> None:
    try:
        validate_artifact_freshness(
            kind,
            artifact_mtime_ns,
            object_latest_ns,
            link_input_latest_ns,
            elf_mtime_ns,
        )
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"freshness mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_objects_makefile_rejected(
    label: str,
    make_text: str,
    objects_text: str | None,
) -> None:
    try:
        validate_objects_makefile_contract(make_text, objects_text)
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"objects.mk mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_expanded_link_recipe_rejected(
    label: str,
    link_recipe: str,
    dry_run_stdout: bytes,
) -> None:
    try:
        validate_expanded_link_recipe(link_recipe, dry_run_stdout)
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"expanded link mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_link_recipe_rejected(
    label: str,
    link_recipe: str,
    expected_compiler_name: str | None = None,
) -> None:
    try:
        validate_link_recipe_input_contract(link_recipe, expected_compiler_name)
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"raw link mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_workspace_evidence_rejected(
    label: str,
    language_settings_data: bytes,
    managed_builder_preferences_data: bytes,
    configuration_id: str,
    configuration_name: str,
) -> None:
    try:
        validate_workspace_configuration_evidence(
            language_settings_data,
            managed_builder_preferences_data,
            configuration_id,
            configuration_name,
        )
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"workspace mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_build_command_rejected(
    label: str,
    command: dict[str, Any],
    configuration_id: str,
    configuration_name: str,
    isolated_root: Path,
    workspace_directory: Path,
) -> None:
    try:
        validate_build_command_record(
            command,
            configuration_id,
            configuration_name,
            isolated_root,
            workspace_directory,
        )
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"build command mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_build_stdout_rejected(
    label: str,
    stdout_data: bytes,
    configuration_name: str,
    project_name: str,
    link_recipe: str,
    allow_printf_float: bool = False,
) -> None:
    try:
        validate_build_stdout(
            stdout_data,
            configuration_name,
            project_name,
            link_recipe,
            allow_printf_float,
        )
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"build stdout mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def expect_link_map_rejected(
    label: str,
    map_data: bytes,
    expected_project_objects: list[str],
) -> None:
    try:
        parse_link_map_object_closure(
            map_data,
            "LTD_MAIN_CPU2.map",
            expected_project_objects,
        )
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc) == NEGATIVE_EXPECTED_ERRORS[label],
            f"link map mutation reached the wrong contract path: {label}",
        )
        return
    raise AssertionError(f"negative mutation was accepted: {label}")


def run_self_test() -> dict[str, Any]:
    configuration_id = (
        "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.257296503"
    )
    configuration_xml = (
        f'<cconfiguration id="{configuration_id}">'
        f'<storageModule moduleId="org.eclipse.cdt.core.settings" '
        f'id="{configuration_id}" name="Debug"/>'
        '<storageModule moduleId="cdtBuildSystem">'
        f'<configuration id="{configuration_id}" name="Debug" '
        'artifactName="${ProjName}" artifactExtension="elf" '
        'buildArtefactType="org.eclipse.cdt.build.core.buildArtefactType.exe"/>'
        "</storageModule>"
        "</cconfiguration>"
    )
    source_records = parse_cproject_text(
        "<cproject>"
        + configuration_xml
        + configuration_xml.replace(
            configuration_id,
            "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.1464277445",
        )
        + "</cproject>"
    )
    isolated_records = parse_cproject_text(
        "<cproject>" + configuration_xml + "</cproject>"
    )
    require(
        len(source_records) == 2
        and len(isolated_records) == 1
        and source_records[0] == isolated_records[0],
        "synthetic .cproject exact-ID isolation failed",
    )
    require(
        select_configuration(source_records, configuration_id) == source_records[0],
        "synthetic exact-ID selection failed",
    )
    selection_mutations = (
        (
            "reject_duplicate_configuration_id",
            [*source_records, copy.deepcopy(source_records[0])],
            configuration_id,
        ),
        (
            "reject_unknown_configuration_id",
            source_records,
            "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.999",
        ),
    )
    require(
        [item[0] for item in selection_mutations]
        == list(NEGATIVE_MUTATIONS[:2]),
        "configuration selection mutation manifest changed",
    )
    executed_negative_labels: list[str] = []
    for selection_mutation in selection_mutations:
        expect_configuration_selection_rejected(*selection_mutation)
        executed_negative_labels.append(selection_mutation[0])
    make_fragment = "C_SRCS += \\\n../Core/Src/main.c \\\n../Core/Src/usart.c\n"
    require(
        parse_make_variable(make_fragment, "C_SRCS")
        == ["../Core/Src/main.c", "../Core/Src/usart.c"],
        "synthetic CubeIDE make manifest parsing failed",
    )
    empty_objects_makefile = "USER_OBJS :=\nLIBS :=\n"
    validate_objects_makefile_contract(
        "-include objects.mk\n",
        empty_objects_makefile,
    )
    synthetic_link_recipe = (
        'arm-none-eabi-gcc -o "app.elf" @"objects.list" '
        "$(USER_OBJS) $(LIBS) -mcpu=cortex-m4 -T\"app.ld\" "
        "--specs=nosys.specs -Wl,-Map=\"app.map\" -Wl,--gc-sections "
        "-static --specs=nano.specs -mfpu=fpv4-sp-d16 "
        "-mfloat-abi=hard -mthumb "
        "-Wl,--start-group -lc -lm -Wl,--end-group"
    )
    validate_expanded_link_recipe(
        synthetic_link_recipe,
        (
            b'arm-none-eabi-gcc -o "app.elf" @"objects.list"   '
            b'-mcpu=cortex-m4 -T"app.ld" --specs=nosys.specs '
            b'-Wl,-Map="app.map" -Wl,--gc-sections -static '
            b'--specs=nano.specs -mfpu=fpv4-sp-d16 '
            b'-mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm '
            b'-Wl,--end-group\n'
        ),
    )
    synthetic_printf_float_link_recipe = synthetic_link_recipe.replace(
        "-Wl,--start-group",
        "-u _printf_float -Wl,--start-group",
    )
    synthetic_printf_float_expanded = normalize_recipe_line(
        synthetic_printf_float_link_recipe.replace("$(USER_OBJS)", "").replace(
            "$(LIBS)", ""
        )
    )
    validate_expanded_link_recipe(
        synthetic_printf_float_link_recipe,
        (synthetic_printf_float_expanded + "\n").encode("utf-8"),
        True,
    )
    workspace_language_settings = (
        f'<project><configuration id="{configuration_id}" name="Debug"/>'
        "</project>"
    ).encode("utf-8")
    workspace_preferences = (
        "eclipse.preferences.version=1\n"
        f"properties/LTD_MAIN_CPU2/{configuration_id}={configuration_id}\\=state\n"
    ).encode("utf-8")
    validate_workspace_configuration_evidence(
        workspace_language_settings,
        workspace_preferences,
        configuration_id,
        "Debug",
    )
    synthetic_project = CPU2_ROOT.resolve(strict=True)
    synthetic_workspace = REPOSITORY_ROOT.resolve(strict=True)
    synthetic_command = {
        "executable": str(Path(sys.executable).resolve(strict=True)),
        "arguments": [
            "--launcher.suppressErrors",
            "-nosplash",
            "-application",
            "org.eclipse.cdt.managedbuilder.core.headlessbuild",
            "-data",
            str(synthetic_workspace),
            "-import",
            str(synthetic_project),
            "-cleanBuild",
            "LTD_MAIN_CPU2/Debug",
        ],
        "workingDirectory": str(REPOSITORY_ROOT.resolve(strict=True)),
        "configurationId": configuration_id,
        "project": str(synthetic_project),
        "workspace": str(synthetic_workspace),
    }
    validate_build_command_record(
        synthetic_command,
        configuration_id,
        "Debug",
        synthetic_project,
        synthetic_workspace,
    )
    synthetic_build_stdout = (
        "**** Build of configuration Debug for project LTD_MAIN_CPU2 ****\n"
        + normalize_recipe_line(
            synthetic_link_recipe.replace("$(USER_OBJS)", "").replace(
                "$(LIBS)", ""
            )
        )
        + "\nBuild Finished. 0 errors, 0 warnings.\n"
    ).encode("utf-8")
    validate_build_stdout(
        synthetic_build_stdout,
        "Debug",
        "LTD_MAIN_CPU2",
        synthetic_link_recipe,
        False,
    )
    synthetic_printf_float_build_stdout = (
        "**** Build of configuration Debug for project LTD_MAIN_CPU2 ****\n"
        + synthetic_printf_float_expanded
        + "\nBuild Finished. 0 errors, 0 warnings.\n"
    ).encode("utf-8")
    validate_build_stdout(
        synthetic_printf_float_build_stdout,
        "Debug",
        "LTD_MAIN_CPU2",
        synthetic_printf_float_link_recipe,
        True,
    )
    cp936_header = (
        b"/* \xce\xc4 */\r\n"
        b"#define CPU2_USART1_COMMAND_RX_ENABLED 1U\r\n"
    )
    require(
        parse_rx_define_default(cp936_header) == "1",
        "byte-safe MISRA integer define parsing failed",
    )
    require(
        recipe_executable_name(Path("arm-none-eabi-gcc.exe"))
        == "arm-none-eabi-gcc",
        "Windows recipe executable normalization failed",
    )
    require(
        evidence_root_class(
            REPOSITORY_ROOT / "tmp/safety-cubeide-identity-v1/self-test"
        )
        == "tmp",
        "synthetic output confinement failed",
    )
    atomic_directory = (
        REPOSITORY_ROOT / "tmp/safety-cubeide-identity-v1/tool-self-test"
    )
    atomic_directory.mkdir(parents=True, exist_ok=True)
    atomic_path = atomic_directory / f"atomic-{os.getpid()}.json"
    try:
        atomic_write_new(atomic_path, b"{}")
        require(atomic_path.read_bytes() == b"{}", "atomic output changed")
    finally:
        if atomic_path.exists():
            atomic_path.unlink()

    synthetic_project_objects = [
        "$BUILD/Application/Src/app/app_main.o",
        "$BUILD/Core/Src/main.o",
    ]
    synthetic_map_data = (
        b"Memory Configuration\n\n"
        b"Linker script and memory map\n"
        b"LOAD C:/toolchain/arm-none-eabi/lib/crt0.o\n"
        b"LOAD ./Application/Src/app/app_main.o\n"
        b"LOAD ./Core/Src/main.o\n"
        b"LOAD C:/toolchain/arm-none-eabi/lib/libc.a\n"
        b"LOAD linker stubs\n"
    )
    synthetic_link_map_closure = parse_link_map_object_closure(
        synthetic_map_data,
        "LTD_MAIN_CPU2.map",
        synthetic_project_objects,
    )
    require(
        synthetic_link_map_closure["linked_project_object_manifest"]
        == synthetic_project_objects
        and [
            entry["classification"]
            for entry in synthetic_link_map_closure["non_project_load_manifest"]
        ]
        == ["toolchain_crt_object", "toolchain_library", "linker_stubs"],
        "synthetic link map object closure failed",
    )

    report = synthetic_report()
    validate_capture_report(report)
    require(
        canonical_json_bytes(report) == canonical_json_bytes(copy.deepcopy(report)),
        "canonical report output is not deterministic",
    )

    mutations: list[tuple[str, Callable[[dict[str, Any]], None], bool]] = []

    def add(
        label: str,
        mutate: Callable[[dict[str, Any]], None],
        reseal: bool = True,
    ) -> None:
        mutations.append((label, mutate, reseal))

    def swap_manifest_sources(value: dict[str, Any]) -> None:
        manifest = value["compiled_object_manifest"]
        first = manifest[0]["source_path"]
        manifest[0]["source_path"] = manifest[1]["source_path"]
        manifest[1]["source_path"] = first

    add(
        "reject_duplicate_same_name_configuration_id",
        lambda value: value["same_name_configuration_ids"].append(
            value["configuration_id"]
        ),
    )
    add(
        "reject_same_name_configuration_id_non_text",
        lambda value: value["same_name_configuration_ids"].append(1),
    )
    add(
        "reject_report_unknown_configuration_id",
        lambda value: value.__setitem__(
            "configuration_id",
            "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.999",
        ),
    )
    add(
        "reject_display_name_impersonation",
        lambda value: value.__setitem__("configuration_name", "Release"),
    )
    add(
        "reject_cconfiguration_managed_id_mismatch",
        lambda value: value["source_configuration"].__setitem__(
            "managed_id",
            "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.999",
        ),
    )
    add(
        "reject_managed_configuration_name_mismatch",
        lambda value: value["source_configuration"].__setitem__(
            "managed_name",
            "Release",
        ),
    )
    add(
        "reject_shared_output_recipe_ambiguity",
        lambda value: value["recipe_configuration_ids"].append(
            value["same_name_configuration_ids"][0]
        ),
    )
    add(
        "reject_workspace_configuration_id_mismatch",
        lambda value: value["workspace_configuration_witness"].__setitem__(
            "configuration_id",
            "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.999",
        ),
    )
    add(
        "reject_build_execution_configuration_id_mismatch",
        lambda value: value["build_execution_witness"].__setitem__(
            "configuration_id",
            "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.999",
        ),
    )
    add(
        "reject_recipe_signature_mismatch",
        lambda value: value.__setitem__("recipe_signature", "0" * 64),
    )
    add(
        "reject_artifact_contract_mismatch",
        lambda value: value["artifact_contract"].__setitem__(
            "extension",
            "bin",
        ),
    )
    add(
        "reject_required_artifact_kind_non_text",
        lambda value: value["artifact_contract"]["required_kinds"].append(1),
    )
    add(
        "reject_missing_generated_makefile",
        lambda value: value["generated_files"].__setitem__(
            slice(None),
            [
                item
                for item in value["generated_files"]
                if item["path"] != "makefile"
            ],
        ),
    )
    add(
        "reject_generated_input_omitted_from_source_manifest",
        lambda value: value["source_manifest"].__setitem__(
            slice(None),
            [
                item
                for item in value["source_manifest"]
                if item["path"] != "Debug/objects.mk"
            ],
        ),
    )
    add("reject_objects_list_mismatch", lambda value: value["objects"].pop())
    add(
        "reject_object_path_non_text",
        lambda value: value["objects"].append(1),
    )
    add(
        "reject_translation_unit_object_mismatch",
        lambda value: value["translation_units"][0].__setitem__(
            "object",
            "Core/Src/main.o",
        ),
    )
    add(
        "reject_missing_dependency_file",
        lambda value: value["translation_units"][0].__setitem__(
            "dependency",
            "Application/Src/app/missing.d",
        ),
    )
    add(
        "reject_dependency_source_mismatch",
        lambda value: value["translation_units"][0].__setitem__(
            "dependency_source",
            "Core/Src/main.c",
        ),
    )
    # 仅迁移合成负例输入；用例名称、候选源拒绝和精确期望错误均保留。
    add(
        "reject_candidate_validation_source",
        lambda value: value["translation_units"][0].__setitem__(
            "source",
            "tests/safety/candidate/unsafe.c",
        ),
    )
    add(
        "reject_divergent_translation_unit_defines",
        lambda value: value["translation_units"][1]["defines"][1].__setitem__(
            "value",
            "1",
        ),
    )
    add(
        "reject_resolved_define_mismatch",
        lambda value: value["resolved_defines"][0].__setitem__("value", "0"),
    )
    add(
        "reject_init2_branch_mismatch",
        lambda value: value.__setitem__(
            "init2_branch",
            "IDLE_DMA_NVIC_DISABLED",
        ),
    )
    add(
        "reject_dirty_make_dry_run",
        lambda value: value["make_dry_run"].__setitem__("exit_code", 1),
    )
    add(
        "reject_stale_artifact",
        lambda value: value["artifacts"][0].__setitem__("fresh", "stale"),
    )
    add("reject_missing_artifact", lambda value: value["artifacts"].pop())
    add(
        "reject_compiler_recipe_mismatch",
        lambda value: value["translation_units"][0].__setitem__(
            "compiler",
            "other-gcc",
        ),
    )
    add(
        "reject_make_tool_mismatch",
        lambda value: value["make_dry_run"].__setitem__(
            "make_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_toolchain_hash_mismatch",
        lambda value: value["toolchain"].__setitem__(
            "compiler_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_unmapped_absolute_path",
        lambda value: value["source_manifest"][0].__setitem__(
            "path",
            "D:/outside.c",
        ),
    )
    add(
        "reject_output_directory_outside_evidence_roots",
        lambda value: value.__setitem__(
            "output_directory_class",
            "repository",
        ),
    )
    add(
        "reject_receipt_self_hash_mismatch",
        lambda value: value["build_identity_receipt"].__setitem__(
            "build_identity_receipt_hash",
            "0" * 64,
        ),
    )
    add(
        "reject_report_self_hash_mismatch",
        lambda value: value.__setitem__(REPORT_HASH_FIELD, "0" * 64),
        False,
    )
    add(
        "reject_formal_approval_state",
        lambda value: value.__setitem__("approval_state", "approved"),
    )
    add(
        "reject_gate_state_change",
        lambda value: value.__setitem__("gate_effect", "passed"),
    )
    add(
        "reject_prohibited_output_contract_drift",
        lambda value: value.__setitem__("prohibited_outputs", []),
    )
    add(
        "reject_configuration_fingerprint_recipe_rebinding",
        lambda value: rebind_recipe_input_for_self_test(
            value,
            "configuration_fingerprint_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_generated_manifest_recipe_rebinding",
        lambda value: rebind_recipe_input_for_self_test(
            value,
            "generated_manifest_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_translation_unit_recipe_rebinding",
        lambda value: rebind_recipe_input_for_self_test(
            value,
            "translation_unit_recipe_sha256",
            ["0" * 64, *value["recipe_inputs"]["translation_unit_recipe_sha256"][1:]],
        ),
    )
    add(
        "reject_make_dry_run_recipe_rebinding",
        lambda value: rebind_recipe_input_for_self_test(
            value,
            "make_dry_run_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_workspace_witness_recipe_rebinding",
        lambda value: rebind_recipe_input_for_self_test(
            value,
            "workspace_configuration_witness_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_build_execution_witness_recipe_rebinding",
        lambda value: rebind_recipe_input_for_self_test(
            value,
            "build_execution_recipe_witness_sha256",
            "0" * 64,
        ),
    )
    add(
        "reject_compiled_object_manifest_missing_entry",
        lambda value: value["compiled_object_manifest"].pop(),
    )
    add(
        "reject_compiled_object_manifest_duplicate_entry",
        lambda value: value["compiled_object_manifest"].append(
            copy.deepcopy(value["compiled_object_manifest"][0])
        ),
    )
    add("reject_compiled_object_manifest_source_swap", swap_manifest_sources)
    add(
        "reject_compiled_object_manifest_object_path_mismatch",
        lambda value: value["compiled_object_manifest"][0].__setitem__(
            "logical_object_path",
            "$BUILD/Application/Src/app/not-the-object.o",
        ),
    )
    add(
        "reject_compiled_object_manifest_hash_invalid",
        lambda value: value["compiled_object_manifest"][0].__setitem__(
            "object_sha256",
            "not-a-hash",
        ),
    )
    add(
        "reject_compiled_object_manifest_field_type",
        lambda value: value["compiled_object_manifest"][0].__setitem__(
            "size_bytes",
            "1",
        ),
    )
    add(
        "reject_compiled_object_manifest_size_invalid",
        lambda value: value["compiled_object_manifest"][0].__setitem__(
            "size_bytes",
            0,
        ),
    )
    add(
        "reject_compiled_object_manifest_empty",
        lambda value: value["compiled_object_manifest"].clear(),
    )
    for label, mutate, should_reseal in mutations:
        mutation = copy.deepcopy(report)
        mutate(mutation)
        if should_reseal:
            mutation = reseal_after_mutation(mutation)
        expect_rejected(label, mutation)
        executed_negative_labels.append(label)

    objects_makefile_mutations = (
        (
            "reject_missing_objects_makefile",
            "-include objects.mk\n",
            None,
        ),
        (
            "reject_inactive_objects_makefile_include",
            "# -include objects.mk\n",
            empty_objects_makefile,
        ),
        (
            "reject_external_user_objects",
            "-include objects.mk\n",
            "USER_OBJS := external.o\nLIBS :=\n",
        ),
        (
            "reject_external_libraries",
            "-include objects.mk\n",
            "USER_OBJS :=\nLIBS := -lexternal\n",
        ),
        (
            "reject_appended_user_objects",
            "-include objects.mk\n",
            "USER_OBJS :=\nUSER_OBJS += external.o\nLIBS :=\n",
        ),
        (
            "reject_appended_libraries",
            "-include objects.mk\n",
            "USER_OBJS :=\nLIBS :=\nLIBS += -lexternal\n",
        ),
        (
            "reject_duplicate_objects_makefile_include",
            "-include objects.mk\ninclude objects.mk\n",
            empty_objects_makefile,
        ),
        (
            "reject_aliased_objects_makefile_include",
            "-include objects.mk\n-include ./objects.mk\n",
            empty_objects_makefile,
        ),
    )
    for objects_makefile_mutation in objects_makefile_mutations:
        expect_objects_makefile_rejected(*objects_makefile_mutation)
        executed_negative_labels.append(objects_makefile_mutation[0])

    expanded_link_mutations = (
        (
            "reject_expanded_user_objects",
            synthetic_link_recipe,
            (
                b'arm-none-eabi-gcc -o "app.elf" @"objects.list" '
                b'external.o -mcpu=cortex-m4\n'
            ),
        ),
        (
            "reject_expanded_libraries",
            synthetic_link_recipe,
            (
                b'arm-none-eabi-gcc -o "app.elf" @"objects.list" '
                b'-lexternal -mcpu=cortex-m4\n'
            ),
        ),
    )
    for expanded_link_mutation in expanded_link_mutations:
        expect_expanded_link_recipe_rejected(*expanded_link_mutation)
        executed_negative_labels.append(expanded_link_mutation[0])

    raw_link_mutations = (
        (
            "reject_hardcoded_link_object",
            synthetic_link_recipe.replace(
                '@"objects.list"',
                '@"objects.list" external.o',
            ),
        ),
        (
            "reject_hardcoded_link_library",
            synthetic_link_recipe.replace(
                '@"objects.list"',
                '@"objects.list" -lexternal',
            ),
        ),
        (
            "reject_additional_link_response_file",
            synthetic_link_recipe.replace(
                '@"objects.list"',
                '@"objects.list" @"external.list"',
            ),
        ),
        (
            "reject_additional_linker_script",
            synthetic_link_recipe + ' -T"other.ld"',
        ),
        (
            "reject_library_search_path",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                '-L"external" -Wl,--start-group',
            ),
        ),
        (
            "reject_unapproved_specs_file",
            synthetic_link_recipe.replace(
                "--specs=nano.specs",
                "--specs=external.specs",
            ),
        ),
        (
            "reject_linker_executable_mismatch",
            synthetic_link_recipe.replace(
                "arm-none-eabi-gcc",
                "other-gcc",
                1,
            ),
            "arm-none-eabi-gcc",
        ),
        (
            "reject_unapproved_printf_float_option",
            synthetic_printf_float_link_recipe,
        ),
        (
            "reject_sysroot_override",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "--sysroot=external -Wl,--start-group",
            ),
        ),
        (
            "reject_tool_search_override",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-Bexternal -Wl,--start-group",
            ),
        ),
        (
            "reject_single_dash_specs_file",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-specs=external.specs -Wl,--start-group",
            ),
        ),
        (
            "reject_linker_library_long_option",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-Wl,--library=external -Wl,--start-group",
            ),
        ),
        (
            "reject_linker_library_path_long_option",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-Wl,--library-path=external -Wl,--start-group",
            ),
        ),
        (
            "reject_linker_just_symbols_input",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-Wl,--just-symbols=external.sym -Wl,--start-group",
            ),
        ),
        (
            "reject_linker_default_script_input",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-Wl,--default-script=external.ld -Wl,--start-group",
            ),
        ),
        (
            "reject_embedded_linker_script",
            synthetic_link_recipe.replace(
                "-Wl,--start-group",
                "-Wl,-Tother.ld -Wl,--start-group",
            ),
        ),
    )
    for raw_link_mutation in raw_link_mutations:
        expect_link_recipe_rejected(*raw_link_mutation)
        executed_negative_labels.append(raw_link_mutation[0])

    workspace_mutations = (
        (
            "reject_workspace_language_settings_ambiguous",
            workspace_language_settings.replace(
                b"</project>",
                (
                    f'<configuration id="{configuration_id}" name="Debug"/>'
                    "</project>"
                ).encode("utf-8"),
            ),
            workspace_preferences,
            configuration_id,
            "Debug",
        ),
        (
            "reject_workspace_preferences_id_mismatch",
            workspace_language_settings,
            workspace_preferences.replace(
                configuration_id.encode("ascii"),
                (
                    "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe."
                    "debug.999"
                ).encode("ascii"),
            ),
            configuration_id,
            "Debug",
        ),
    )
    for workspace_mutation in workspace_mutations:
        expect_workspace_evidence_rejected(*workspace_mutation)
        executed_negative_labels.append(workspace_mutation[0])

    command_mutation = copy.deepcopy(synthetic_command)
    command_mutation["configurationId"] = (
        "com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.999"
    )
    expect_build_command_rejected(
        "reject_build_command_id_mismatch",
        command_mutation,
        configuration_id,
        "Debug",
        synthetic_project,
        synthetic_workspace,
    )
    executed_negative_labels.append("reject_build_command_id_mismatch")
    expect_build_stdout_rejected(
        "reject_build_stdout_configuration_mismatch",
        synthetic_build_stdout.replace(
            b"Build of configuration Debug",
            b"Build of configuration Release",
        ),
        "Debug",
        "LTD_MAIN_CPU2",
        synthetic_link_recipe,
    )
    executed_negative_labels.append("reject_build_stdout_configuration_mismatch")

    try:
        parse_rx_define_default(
            b"#define CPU2_USART1_COMMAND_RX_ENABLED 0U\n"
            b"#define CPU2_USART1_COMMAND_RX_ENABLED 1U\n"
        )
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc)
            == NEGATIVE_EXPECTED_ERRORS["reject_ambiguous_rx_define_default"],
            "RX default mutation reached the wrong contract path",
        )
    else:
        raise AssertionError(
            "negative mutation was accepted: reject_ambiguous_rx_define_default"
        )
    executed_negative_labels.append("reject_ambiguous_rx_define_default")

    try:
        evidence_root_class(CPU2_ROOT)
    except CaptureError as exc:
        require(
            type(exc) is CaptureError
            and str(exc)
            == NEGATIVE_EXPECTED_ERRORS["reject_repository_output_path"],
            "output confinement mutation reached the wrong contract path",
        )
    else:
        raise AssertionError(
            "negative mutation was accepted: reject_repository_output_path"
        )
    executed_negative_labels.append("reject_repository_output_path")

    freshness_mutations = (
        (
            "reject_link_artifact_older_than_link_input",
            "map",
            199,
            100,
            200,
            300,
        ),
        (
            "reject_secondary_artifact_older_than_elf",
            "hex",
            299,
            100,
            200,
            300,
        ),
    )
    for freshness_mutation in freshness_mutations:
        expect_freshness_rejected(*freshness_mutation)
        executed_negative_labels.append(freshness_mutation[0])

    link_map_mutations = (
        (
            "reject_link_map_project_object_missing",
            synthetic_map_data.replace(
                b"LOAD ./Application/Src/app/app_main.o\n",
                b"",
            ),
        ),
        (
            "reject_link_map_project_object_extra",
            synthetic_map_data.replace(
                b"LOAD ./Core/Src/main.o\n",
                b"LOAD ./Core/Src/main.o\nLOAD ./Core/Src/extra.o\n",
            ),
        ),
        (
            "reject_link_map_project_object_duplicate",
            synthetic_map_data.replace(
                b"LOAD ./Core/Src/main.o\n",
                b"LOAD ./Core/Src/main.o\nLOAD ./Core/Src/main.o\n",
            ),
        ),
        (
            "reject_link_map_project_object_noncanonical",
            synthetic_map_data.replace(
                b"LOAD ./Application/Src/app/app_main.o\n",
                b"LOAD ./Application/Src/app/../app_main.o\n",
            ),
        ),
        (
            "reject_link_map_absolute_object_masquerade",
            synthetic_map_data.replace(
                b"LOAD ./Application/Src/app/app_main.o\n",
                b"LOAD C:/outside/arm-none-eabi/Application/Src/app/app_main.o\n",
            ),
        ),
        (
            "reject_link_map_load_format_ambiguity",
            synthetic_map_data.replace(
                b"LOAD ./Application/Src/app/app_main.o\n",
                b" LOAD ./Application/Src/app/app_main.o\n",
            ),
        ),
        (
            "reject_link_map_unapproved_library",
            synthetic_map_data.replace(
                b"LOAD C:/toolchain/arm-none-eabi/lib/libc.a\n",
                b"LOAD C:/toolchain/arm-none-eabi/lib/libevil.a\n",
            ),
        ),
    )
    for label, map_data in link_map_mutations:
        expect_link_map_rejected(
            label,
            map_data,
            synthetic_project_objects,
        )
        executed_negative_labels.append(label)

    link_map_report_mutations = (
        (
            "reject_link_map_artifact_hash_mismatch",
            lambda value: value["link_map_object_closure"].__setitem__(
                "map_artifact_sha256",
                "0" * 64,
            ),
        ),
        (
            "reject_link_map_non_project_classification_drift",
            lambda value: value["link_map_object_closure"]
            ["non_project_load_manifest"][0]
            .__setitem__("classification", "toolchain_library"),
        ),
    )
    for label, mutate in link_map_report_mutations:
        mutation = copy.deepcopy(report)
        mutate(mutation)
        expect_rejected(label, reseal_after_mutation(mutation))
        executed_negative_labels.append(label)

    require(
        executed_negative_labels == list(NEGATIVE_MUTATIONS),
        "negative mutation execution order differs from its manifest",
    )

    return {
        "summarySchemaVersion": 1,
        "toolId": "a0_cubeide_build_identity_capture_self_test",
        "mode": "host_only_synthetic_self_test",
        "status": "implemented_observed_unapproved_capture_self_test",
        "path": (
            "LTD_MAIN_CPU2/tests/safety/tools/"
            "capture_cubeide_build_identity_receipt.py"
        ),
        "positiveChecks": list(POSITIVE_CHECKS),
        "negativeMutationCount": len(NEGATIVE_MUTATIONS),
        "negativeMutations": list(NEGATIVE_MUTATIONS),
        "generatesObservedUnapprovedReceipt": True,
        "generatesFormalReceipt": False,
        "changesGateState": False,
    }


def path_is_within(path: Path, parent: Path) -> bool:
    try:
        path.relative_to(parent)
    except ValueError:
        return False
    return True


def evidence_root_class(path: Path) -> str:
    resolved = path.resolve(strict=False)
    for root in ALLOWED_EVIDENCE_ROOTS:
        resolved_root = root.resolve(strict=False)
        if path_is_within(resolved, resolved_root):
            require(
                resolved != resolved_root,
                f"task-specific subdirectory is required below {resolved_root}",
            )
            return root.name
    raise CaptureError(f"path is outside tmp/ or outputs/: {resolved}")


def safe_relative_file(root: Path, relative: str, label: str) -> Path:
    validate_relative_path(relative, label)
    candidate = (root / Path(*PurePosixPath(relative).parts)).resolve(strict=True)
    require(path_is_within(candidate, root.resolve(strict=True)), f"{label} escapes its root")
    require(candidate.is_file(), f"{label} is not a file: {candidate}")
    return candidate


def parse_make_variable(text: str, variable: str) -> list[str]:
    values: list[str] = []
    lines = text.splitlines()
    index = 0
    prefix = f"{variable} +="
    while index < len(lines):
        line = lines[index].strip()
        if not line.startswith(prefix):
            index += 1
            continue
        remainder = line[len(prefix):].strip()
        while True:
            continued = remainder.endswith("\\")
            token = remainder[:-1].strip() if continued else remainder.strip()
            if token:
                values.append(token.strip('"'))
            index += 1
            if not continued or index >= len(lines):
                break
            remainder = lines[index].strip()
    return values


def normalize_build_path(build_directory: Path, value: str, project_root: Path) -> str:
    require(value and "$" not in value, f"unresolved make path: {value}")
    raw = Path(value.replace("/", os.sep))
    resolved = (raw if raw.is_absolute() else build_directory / raw).resolve(strict=True)
    require(path_is_within(resolved, project_root.resolve(strict=True)), f"unmapped path: {value}")
    require(resolved.is_file(), f"build input is not a file: {resolved}")
    return resolved.relative_to(project_root.resolve(strict=True)).as_posix()


def parse_dependency_source(
    dependency_path: Path,
    build_directory: Path,
    project_root: Path,
) -> tuple[str, list[str]]:
    text = dependency_path.read_text(encoding="utf-8", errors="strict")
    logical_lines: list[str] = []
    for line in text.splitlines():
        continued = line.rstrip().endswith("\\")
        logical_lines.append(line.rstrip()[:-1] if continued else line)
        if not continued:
            break
    flattened = " ".join(logical_lines)
    _target, separator, dependency_text = flattened.partition(": ")
    require(separator != "", f"dependency file has no target: {dependency_path}")
    tokens = shlex.split(dependency_text, posix=True)
    require(tokens, f"dependency file is empty: {dependency_path}")
    normalized = [
        normalize_build_path(build_directory, token, project_root) for token in tokens
    ]
    return normalized[0], normalized


def extract_defines(recipe: str) -> list[dict[str, str]]:
    values: dict[str, str] = {}
    for match in re.finditer(
        r"(?:^|\s)-D([A-Za-z_][A-Za-z0-9_]*)(?:=([^\s]+))?",
        recipe,
    ):
        name = match.group(1)
        value = (match.group(2) or "").strip('"')
        require(name not in values, f"compile recipe repeats define: {name}")
        values[name] = value
    return [{"name": name, "value": values[name]} for name in sorted(values)]


def parse_rx_define_default(header_data: bytes) -> str:
    matches = re.findall(
        rb"^[ \t]*#[ \t]*define[ \t]+CPU2_USART1_COMMAND_RX_ENABLED[ \t]+"
        rb"\(?([01])(?:[uU])?\)?[ \t]*\r?$",
        header_data,
        flags=re.MULTILINE,
    )
    values = {match.decode("ascii") for match in matches}
    require(len(values) == 1, "USART1 command RX default is ambiguous")
    return values.pop()


def resolve_rx_define(project_root: Path, defines: list[dict[str, str]]) -> list[dict[str, str]]:
    values = {entry["name"]: entry["value"] for entry in defines}
    if "CPU2_USART1_COMMAND_RX_ENABLED" not in values:
        header = project_root / "Application/Inc/serial_command.h"
        values["CPU2_USART1_COMMAND_RX_ENABLED"] = parse_rx_define_default(
            header.read_bytes()
        )
    require(values["CPU2_USART1_COMMAND_RX_ENABLED"] in {"0", "1"}, "USART1 define invalid")
    return [{"name": name, "value": values[name]} for name in sorted(values)]


def executable_version(path: Path) -> str:
    completed = subprocess.run(
        [str(path), "--version"],
        check=False,
        capture_output=True,
        timeout=30,
    )
    require(completed.returncode == 0, f"version command failed: {path}")
    output = completed.stdout.decode("utf-8", errors="strict").splitlines()
    require(output and output[0].strip(), f"version output is empty: {path}")
    return output[0].strip()


def recipe_executable_name(path: Path) -> str:
    name = path.name
    if name.casefold().endswith(".exe"):
        return name[:-4]
    return name


def atomic_write_new(path: Path, data: bytes) -> None:
    require(not path.exists(), f"refusing to overwrite evidence: {path}")
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    require(not temporary.exists(), f"temporary output already exists: {temporary}")
    try:
        with temporary.open("xb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.link(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


def build_capture_report(args: argparse.Namespace) -> dict[str, Any]:
    source_cproject = args.source_cproject.resolve(strict=True)
    isolated_cproject = args.isolated_cproject.resolve(strict=True)
    build_directory = args.build_directory.resolve(strict=True)
    workspace_directory = args.workspace_directory.resolve(strict=True)
    build_evidence_directory = args.build_evidence_directory.resolve(strict=True)
    output_directory = args.output_directory.resolve(strict=False)
    compiler = args.compiler.resolve(strict=True)
    make_tool = args.make.resolve(strict=True)
    require(
        source_cproject == (CPU2_ROOT / ".cproject").resolve(strict=True),
        "source .cproject differs",
    )
    isolated_root = isolated_cproject.parent.resolve(strict=True)
    evidence_root_class(isolated_root)
    evidence_root_class(workspace_directory)
    evidence_root_class(build_evidence_directory)
    output_class = evidence_root_class(output_directory)
    require(
        build_directory.parent == isolated_root,
        "build directory must be inside isolated project",
    )
    require(compiler.is_file() and make_tool.is_file(), "tool executable is missing")

    source_configurations = parse_cproject(source_cproject)
    isolated_configurations = parse_cproject(isolated_cproject)
    source_configuration = select_configuration(
        source_configurations,
        args.configuration_id,
    )
    require(
        len(isolated_configurations) == 1,
        "isolated project must have one configuration",
    )
    isolated_configuration = isolated_configurations[0]
    require(
        isolated_configuration["id"] == args.configuration_id,
        "isolated configuration ID differs",
    )
    require(
        source_configuration == isolated_configuration,
        "isolated configuration subtree differs",
    )
    isolated_text = isolated_cproject.read_text(encoding="utf-8", errors="strict")
    isolated_id_references = set(CONFIGURATION_ID_PATTERN.findall(isolated_text))
    require(
        isolated_id_references == {args.configuration_id},
        "isolated .cproject still references another build configuration",
    )
    require(
        build_directory.name == source_configuration["name"],
        "build directory name differs",
    )
    workspace_configuration_witness, workspace_generation_floor_ns = (
        collect_workspace_configuration_witness(
            workspace_directory,
            isolated_cproject,
            build_evidence_directory,
            args.configuration_id,
            source_configuration["name"],
        )
    )

    makefile = build_directory / "makefile"
    objects_makefile = build_directory / "objects.mk"
    objects_list_file = build_directory / "objects.list"
    sources_file = build_directory / "sources.mk"
    require(
        makefile.is_file()
        and objects_makefile.is_file()
        and objects_list_file.is_file()
        and sources_file.is_file(),
        "generated build files missing",
    )
    subdir_files = sorted(build_directory.rglob("subdir.mk"))
    require(subdir_files, "generated subdir.mk files missing")
    generated_paths = [
        makefile,
        objects_list_file,
        objects_makefile,
        sources_file,
        *subdir_files,
    ]
    require(
        all(
            path.stat().st_mtime_ns
            >= max(
                isolated_cproject.stat().st_mtime_ns,
                workspace_generation_floor_ns,
            )
            for path in generated_paths
        ),
        "generated makefiles predate the isolated configuration witness",
    )
    generated_files = sorted(
        (
            {
                "path": path.relative_to(build_directory).as_posix(),
                "sha256": sha256_file(path),
            }
            for path in generated_paths
        ),
        key=lambda item: item["path"],
    )

    source_entries: list[str] = []
    object_entries: list[str] = []
    dependency_entries: list[str] = []
    recipe_by_source: dict[str, str] = {}
    for subdir in subdir_files:
        text = subdir.read_text(encoding="utf-8", errors="strict")
        local_sources = []
        for variable in ("C_SRCS", "S_SRCS", "S_UPPER_SRCS"):
            local_sources.extend(parse_make_variable(text, variable))
        local_objects = parse_make_variable(text, "OBJS")
        local_dependencies = []
        for variable in ("C_DEPS", "S_DEPS", "S_UPPER_DEPS"):
            local_dependencies.extend(parse_make_variable(text, variable))
        compile_recipes = [
            line.strip()
            for line in text.splitlines()
            if line.startswith("\t") and " -c " in line and "$<" in line
        ]
        require(
            len(compile_recipes) == (1 if local_sources else 0),
            f"compile recipe count differs: {subdir}",
        )
        normalized_sources = [
            normalize_build_path(build_directory, value, isolated_root)
            for value in local_sources
        ]
        normalized_objects = [
            Path(value.lstrip("./")).as_posix() for value in local_objects
        ]
        normalized_dependencies = [
            Path(value.lstrip("./")).as_posix() for value in local_dependencies
        ]
        require(
            len(normalized_sources) == len(normalized_objects)
            and len(normalized_sources) == len(normalized_dependencies),
            f"source/object/dependency count differs: {subdir}",
        )
        for source in normalized_sources:
            require(source not in recipe_by_source, f"source repeated: {source}")
            recipe_by_source[source] = compile_recipes[0]
        source_entries.extend(normalized_sources)
        object_entries.extend(normalized_objects)
        dependency_entries.extend(normalized_dependencies)
    require(source_entries, "no CubeIDE translation units found")
    require(len(source_entries) == len(set(source_entries)), "translation unit repeated")

    object_list_lines = [
        line.strip().strip('"').lstrip("./")
        for line in objects_list_file.read_text(
            encoding="utf-8",
            errors="strict",
        ).splitlines()
        if line.strip()
    ]
    object_list = sorted(Path(value).as_posix() for value in object_list_lines)
    require(
        sorted(object_entries) == object_list,
        "objects.list differs from generated subdirectories",
    )
    require(
        sorted(dependency_entries)
        == sorted(expected_dependency_path(item) for item in source_entries),
        "dependency paths differ",
    )

    c_defines: list[list[dict[str, str]]] = []
    dependency_inputs: set[str] = set()
    unit_dependency_inputs: dict[str, list[str]] = {}
    translation_units: list[dict[str, Any]] = []
    for source in sorted(source_entries):
        object_path = expected_object_path(source)
        dependency_path = expected_dependency_path(source)
        safe_relative_file(build_directory, object_path, "object")
        dep_file = safe_relative_file(build_directory, dependency_path, "dependency")
        dependency_source, dependencies = parse_dependency_source(
            dep_file,
            build_directory,
            isolated_root,
        )
        require(dependency_source == source, f"dependency source differs: {source}")
        dependency_inputs.update(dependencies)
        unit_dependency_inputs[source] = dependencies
        recipe = recipe_by_source[source]
        compiler_name = shlex.split(recipe, posix=False)[0].strip('"')
        defines = extract_defines(recipe)
        if PurePosixPath(source).suffix.lower() == ".c":
            c_defines.append(defines)
        translation_units.append(
            {
                "source": source,
                "object": object_path,
                "dependency": dependency_path,
                "dependency_source": dependency_source,
                "compiler": Path(compiler_name).name,
                "defines": defines,
                "recipe_sha256": sha256_bytes(recipe.encode("utf-8")),
            }
        )
    require(c_defines and all(item == c_defines[0] for item in c_defines), "C defines diverge")
    resolved_defines = resolve_rx_define(isolated_root, c_defines[0])
    for unit in translation_units:
        unit["defines"] = copy.deepcopy(resolved_defines)

    make_text = makefile.read_text(encoding="utf-8", errors="strict")
    objects_text = objects_makefile.read_text(encoding="utf-8", errors="strict")
    validate_objects_makefile_contract(make_text, objects_text)
    link_recipes = [
        line.strip()
        for line in make_text.splitlines()
        if line.startswith("\t") and " -o " in line and ".elf" in line
    ]
    require(len(link_recipes) == 1, "link recipe is ambiguous")
    compiler_recipe_name = recipe_executable_name(compiler)
    allow_printf_float = args.configuration_id in PRINTF_FLOAT_CONFIGURATION_IDS
    validate_link_recipe_input_contract(
        link_recipes[0],
        compiler_recipe_name,
        allow_printf_float,
    )
    linker_script_match = re.search(
        r'(?:^|\s)-T(?:"([^"]+)"|(\S+))',
        link_recipes[0],
    )
    require(linker_script_match is not None, "link recipe lacks a linker script")
    linker_script = normalize_build_path(
        build_directory,
        linker_script_match.group(1) or linker_script_match.group(2),
        isolated_root,
    )
    toolchain_matches = re.findall(r"^# Toolchain:\s*(.+?)\s*$", make_text, flags=re.MULTILINE)
    require(len(toolchain_matches) == 1, "generated toolchain version is ambiguous")

    project_name = isolated_root.name
    required_artifact_kinds = set(CORE_ARTIFACT_KINDS)
    require(
        parse_make_variable(make_text, "MAP_FILES") == [f"{project_name}.map"],
        "generated map artifact contract differs",
    )
    secondary_variables = {"bin": "OBJCOPY_BIN", "hex": "OBJCOPY_HEX"}
    for kind, variable in secondary_variables.items():
        values = parse_make_variable(make_text, variable)
        require(
            values in ([], [f"{project_name}.{kind}"]),
            f"generated {kind} artifact contract differs",
        )
        if values:
            required_artifact_kinds.add(kind)

    source_inputs = set(source_entries) | dependency_inputs
    source_inputs.add(".cproject")
    source_inputs.add(linker_script)
    source_inputs.update(
        path.relative_to(isolated_root).as_posix() for path in generated_paths
    )
    optional_make_paths: list[Path] = []
    for optional_name in ("makefile.init", "makefile.defs", "makefile.targets"):
        optional_path = isolated_root / optional_name
        if optional_path.is_file():
            optional_make_paths.append(optional_path)
            source_inputs.add(optional_name)
    source_manifest = sorted(
        (
            {
                "path": relative,
                "sha256": sha256_file(
                    safe_relative_file(isolated_root, relative, "source input")
                ),
            }
            for relative in source_inputs
        ),
        key=lambda item: item["path"],
    )
    require(
        all(
            not is_candidate_validation_path(item["path"])
            for item in source_manifest
        ),
        "candidate validation input entered the product build",
    )

    make_command = [str(make_tool), "-n", "clean", "all"]
    completed = subprocess.run(
        make_command,
        cwd=build_directory,
        check=False,
        capture_output=True,
        timeout=120,
    )
    require(completed.returncode == 0, "clean make dry-run failed")
    forced_completed = subprocess.run(
        [str(make_tool), "-n", "-B", "all"],
        cwd=build_directory,
        check=False,
        capture_output=True,
        timeout=120,
    )
    require(forced_completed.returncode == 0, "forced make dry-run failed")
    validate_expanded_link_recipe(
        link_recipes[0],
        forced_completed.stdout,
        allow_printf_float,
    )
    build_execution_witness = collect_build_execution_witness(
        build_evidence_directory,
        args.configuration_id,
        source_configuration["name"],
        isolated_root,
        workspace_directory,
        link_recipes[0],
        allow_printf_float,
    )
    compiler_version = executable_version(compiler)
    make_version = executable_version(make_tool)
    toolchain = {
        "vendor": "Arm GNU Toolchain",
        "compiler_name": compiler_recipe_name,
        "compiler_version": compiler_version,
        "compiler_sha256": sha256_file(compiler),
        "make_name": make_tool.name,
        "make_version": make_version,
        "make_sha256": sha256_file(make_tool),
        "generated_toolchain_version": toolchain_matches[0],
    }
    require(
        {unit["compiler"] for unit in translation_units} == {compiler_recipe_name},
        "generated compiler command differs from selected compiler",
    )
    generated_latest_ns = max(path.stat().st_mtime_ns for path in generated_paths)
    object_times: list[int] = []
    compiled_object_manifest: list[dict[str, Any]] = []
    for unit in translation_units:
        object_file = safe_relative_file(
            build_directory,
            unit["object"],
            "object",
        )
        object_stat = object_file.stat()
        require(
            object_stat.st_size > 0,
            f"translation unit object is empty: {unit['object']}",
        )
        dependency_latest_ns = max(
            safe_relative_file(isolated_root, dependency, "dependency input")
            .stat()
            .st_mtime_ns
            for dependency in unit_dependency_inputs[unit["source"]]
        )
        require(
            object_stat.st_mtime_ns
            >= max(generated_latest_ns, dependency_latest_ns),
            f"translation unit object is stale: {unit['object']}",
        )
        object_times.append(object_stat.st_mtime_ns)
        compiled_object_manifest.append(
            {
                "source_path": PurePosixPath(
                    "LTD_MAIN_CPU2",
                    unit["source"],
                ).as_posix(),
                "logical_object_path": f"$BUILD/{unit['object']}",
                "object_sha256": sha256_file(object_file),
                "size_bytes": object_stat.st_size,
            }
        )
    compiled_object_manifest.sort(
        key=lambda item: item["source_path"].encode("utf-8")
    )
    validate_compiled_object_manifest(compiled_object_manifest, translation_units)
    object_latest_ns = max(object_times)

    linker_script_path = safe_relative_file(
        isolated_root,
        linker_script,
        "linker script",
    )
    link_input_latest_ns = max(
        generated_latest_ns,
        objects_makefile.stat().st_mtime_ns,
        linker_script_path.stat().st_mtime_ns,
        *(path.stat().st_mtime_ns for path in optional_make_paths),
    )
    artifact_paths = {
        kind: build_directory / f"{project_name}.{kind}"
        for kind in required_artifact_kinds
    }
    require(
        all(path.is_file() for path in artifact_paths.values()),
        "required artifact is missing",
    )
    elf_mtime_ns = artifact_paths["elf"].stat().st_mtime_ns
    artifacts: list[dict[str, Any]] = []
    for kind in sorted(required_artifact_kinds):
        path = artifact_paths[kind]
        artifact_mtime_ns = path.stat().st_mtime_ns
        validate_artifact_freshness(
            kind,
            artifact_mtime_ns,
            object_latest_ns,
            link_input_latest_ns,
            elf_mtime_ns,
        )
        artifacts.append(
            {
                "kind": kind,
                "path": path.relative_to(build_directory).as_posix(),
                "sha256": sha256_file(path),
                "size": path.stat().st_size,
                "fresh": "fresh",
            }
        )
    map_artifact_path = artifact_paths["map"]
    link_map_object_closure = parse_link_map_object_closure(
        map_artifact_path.read_bytes(),
        map_artifact_path.relative_to(build_directory).as_posix(),
        [
            entry["logical_object_path"]
            for entry in compiled_object_manifest
        ],
    )

    generated_manifest_hash = sha256_bytes(canonical_json_bytes(generated_files))
    dry_run = {
        "command": [make_tool.name, "-n", "clean", "all"],
        "exit_code": completed.returncode,
        "stdout_sha256": sha256_bytes(completed.stdout),
        "stderr_sha256": sha256_bytes(completed.stderr),
        "make_sha256": toolchain["make_sha256"],
    }
    recipe_inputs = {
        "build_execution_recipe_witness_sha256": sha256_bytes(
            canonical_json_bytes(
                build_execution_recipe_witness(build_execution_witness)
            )
        ),
        "compiler_sha256": toolchain["compiler_sha256"],
        "configuration_fingerprint_sha256": source_configuration["fingerprint_sha256"],
        "generated_manifest_sha256": generated_manifest_hash,
        "link_recipe_sha256": sha256_bytes(link_recipes[0].encode("utf-8")),
        "make_dry_run_sha256": dry_run["stdout_sha256"],
        "translation_unit_recipe_sha256": [
            unit["recipe_sha256"] for unit in translation_units
        ],
        "workspace_configuration_witness_sha256": sha256_bytes(
            canonical_json_bytes(workspace_configuration_witness)
        ),
    }
    recipe_signature = sha256_bytes(canonical_json_bytes(recipe_inputs))
    rx_enabled = dict(
        (entry["name"], entry["value"]) for entry in resolved_defines
    )["CPU2_USART1_COMMAND_RX_ENABLED"]
    init2_branch = "RX_DMA_ENABLED" if rx_enabled == "1" else "IDLE_DMA_NVIC_DISABLED"
    receipt = seal_receipt(
        {
            "build_system": "STM32CubeIDE",
            "build_configuration": source_configuration["name"],
            "build_configuration_id": args.configuration_id,
            "cpu2_build_variant": "N/A",
            "cmake_build_type": "N/A",
            "resolved_defines": resolved_defines,
            "init2_branch": init2_branch,
            "toolchain_id": {
                "vendor": toolchain["vendor"],
                "name": toolchain["compiler_name"],
                "version": toolchain["compiler_version"],
                "executable_sha256": toolchain["compiler_sha256"],
            },
            "source_hash": sha256_bytes(canonical_json_bytes(source_manifest)),
            "canonical_build_recipe_hash": recipe_signature,
            BUILD_IDENTITY_HASH_FIELD: "0" * 64,
        }
    )
    same_name_ids = sorted(
        item["id"]
        for item in source_configurations
        if item["name"] == source_configuration["name"]
    )
    report = seal_report(
        {
            "schema_version": 4,
            "capture_kind": "cubeide_isolated_configuration_observation",
            "approval_state": "observed_unapproved",
            "gate_effect": "none",
            "prohibited_outputs": list(PROHIBITED_OUTPUTS),
            "configuration_id": args.configuration_id,
            "configuration_name": source_configuration["name"],
            "source_configuration": source_configuration,
            "isolated_configuration": isolated_configuration,
            "isolated_configuration_count": len(isolated_configurations),
            "same_name_configuration_ids": same_name_ids,
            "recipe_configuration_ids": [
                workspace_configuration_witness["configuration_id"]
            ],
            "workspace_configuration_witness": workspace_configuration_witness,
            "build_execution_witness": build_execution_witness,
            "artifact_contract": {
                "name": source_configuration["artifact_name"],
                "extension": source_configuration["artifact_extension"],
                "type": source_configuration["artifact_type"],
                "required_kinds": sorted(required_artifact_kinds),
            },
            "generated_files": generated_files,
            "objects": object_list,
            "translation_units": translation_units,
            "compiled_object_manifest": compiled_object_manifest,
            "link_map_object_closure": link_map_object_closure,
            "resolved_defines": resolved_defines,
            "init2_branch": init2_branch,
            "make_dry_run": dry_run,
            "toolchain": toolchain,
            "source_manifest": source_manifest,
            "recipe_inputs": recipe_inputs,
            "recipe_signature": recipe_signature,
            "artifacts": artifacts,
            "output_directory_class": output_class,
            "build_identity_receipt": receipt,
            REPORT_HASH_FIELD: "0" * 64,
        }
    )
    validate_capture_report(report)
    return report


def write_capture(report: dict[str, Any], output_directory: Path) -> dict[str, Any]:
    output_directory = output_directory.resolve(strict=False)
    evidence_root_class(output_directory)
    output_directory.mkdir(parents=True, exist_ok=True)
    receipt_path = output_directory / RECEIPT_FILE
    report_path = output_directory / REPORT_FILE
    require(
        not receipt_path.exists() and not report_path.exists(),
        "refusing to overwrite an existing capture",
    )
    receipt_bytes = canonical_json_bytes(report["build_identity_receipt"])
    report_bytes = canonical_json_bytes(report)
    atomic_write_new(receipt_path, receipt_bytes)
    atomic_write_new(report_path, report_bytes)
    return {
        "summarySchemaVersion": 1,
        "toolId": TOOL_ID,
        "mode": "observed_unapproved_capture",
        "status": "captured_gate_neutral",
        "configurationId": report["configuration_id"],
        "buildIdentityReceiptHash": report["build_identity_receipt"][
            BUILD_IDENTITY_HASH_FIELD
        ],
        "captureReportHash": report[REPORT_HASH_FIELD],
        "receiptPath": receipt_path.relative_to(REPOSITORY_ROOT).as_posix(),
        "reportPath": report_path.relative_to(REPOSITORY_ROOT).as_posix(),
        "generatesFormalReceipt": False,
        "changesGateState": False,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Capture one CubeIDE identity from a pre-generated, single-configuration "
            "isolated project. Shared Debug/Release output is rejected."
        )
    )
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    parser.add_argument("--configuration-id")
    parser.add_argument("--source-cproject", type=Path)
    parser.add_argument("--isolated-cproject", type=Path)
    parser.add_argument("--build-directory", type=Path)
    parser.add_argument("--workspace-directory", type=Path)
    parser.add_argument("--build-evidence-directory", type=Path)
    parser.add_argument("--compiler", type=Path)
    parser.add_argument("--make", type=Path)
    parser.add_argument("--output-directory", type=Path)
    args = parser.parse_args()
    if args.self_test:
        require(args.summary_json, "--self-test requires --summary-json")
        capture_values = (
            args.configuration_id,
            args.source_cproject,
            args.isolated_cproject,
            args.build_directory,
            args.workspace_directory,
            args.build_evidence_directory,
            args.compiler,
            args.make,
            args.output_directory,
        )
        require(
            not any(value is not None for value in capture_values),
            "self-test rejects capture inputs",
        )
        return args
    required = {
        "configuration_id": args.configuration_id,
        "source_cproject": args.source_cproject,
        "isolated_cproject": args.isolated_cproject,
        "build_directory": args.build_directory,
        "workspace_directory": args.workspace_directory,
        "build_evidence_directory": args.build_evidence_directory,
        "compiler": args.compiler,
        "make": args.make,
        "output_directory": args.output_directory,
    }
    missing = sorted(name for name, value in required.items() if value is None)
    require(not missing, f"capture inputs missing: {missing}")
    require(args.summary_json, "capture mode requires --summary-json")
    return args


def main() -> int:
    args = parse_args()
    if args.self_test:
        summary = run_self_test()
    else:
        report = build_capture_report(args)
        summary = write_capture(report, args.output_directory)
    summary_bytes = json.dumps(
        summary,
        ensure_ascii=False,
        allow_nan=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8", errors="strict")
    sys.stdout.buffer.write(summary_bytes + b"\n")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (
        CaptureError,
        ReceiptContractError,
        ET.ParseError,
        UnicodeError,
        OSError,
        subprocess.SubprocessError,
    ) as exc:
        print(f"{TOOL_ID}: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
