#!/usr/bin/env python3
"""Assemble one Decision-20-bound A0 evidence package without changing gates."""

from __future__ import annotations

import sys


if (
    __name__ == "__main__"
    and "--self-test" not in sys.argv
    and not sys.flags.isolated
):
    sys.stderr.write("formal assembly requires isolated Python mode (-I)\n")
    raise SystemExit(2)


import argparse
import contextlib
import copy
import hashlib
import importlib.util
import json
import os
import secrets
import stat
import subprocess
import tempfile
import types
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path, PurePosixPath
from typing import Any, NamedTuple


if os.name == "nt":
    import ctypes
    import msvcrt
    from ctypes import wintypes


_BOOTSTRAP_REPOSITORY_ROOT = Path(__file__).resolve().parents[4]
_BOOTSTRAP_MATRIX_REPOSITORY_PATH = (
    "docs/06_SIL\u529f\u80fd\u5b89\u5168\u8ba4\u8bc1/02_\u8f6f\u4ef6\u67b6\u6784/CPU2\u5b89\u5168\u4ee3\u7801\u8303\u56f4\u77e9\u9635.json"
)
_BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH = (
    "LTD_MAIN_CPU2/tests/safety/tools/"
    "build_startup_uart_trace_receipt.py"
)
_BOOTSTRAP_RECEIPT_CONTRACT_REPOSITORY_PATH = (
    "LTD_MAIN_CPU2/tests/safety/tools/"
    "build_identity_receipt_contract.py"
)
_BOOTSTRAP_CMAKE_CAPTURE_REPOSITORY_PATH = (
    "LTD_MAIN_CPU2/tests/safety/tools/"
    "capture_cmake_build_identity_receipt.py"
)
_BOOTSTRAP_CUBEIDE_CAPTURE_REPOSITORY_PATH = (
    "LTD_MAIN_CPU2/tests/safety/tools/"
    "capture_cubeide_build_identity_receipt.py"
)
_BOOTSTRAP_EXECUTION_SOURCE_PATHS = (
    _BOOTSTRAP_RECEIPT_CONTRACT_REPOSITORY_PATH,
    _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH,
    _BOOTSTRAP_CMAKE_CAPTURE_REPOSITORY_PATH,
    _BOOTSTRAP_CUBEIDE_CAPTURE_REPOSITORY_PATH,
)
_BOOTSTRAP_UART_CLOSURE_LOADER = (
    "isolated_python_windows_locked_handle_snapshot_strict_utf8_compile_exec_no_pyc"
)
_BOOTSTRAP_UART_TRUSTED_RUNTIME_BOUNDARY = (
    "isolated_python_interpreter_and_standard_library_outside_frozen_source_closure"
)
_BOOTSTRAP_UART_AUTHORIZATION_ORDER = (
    "locked_matrix_and_sources_snapshot_verified_before_source_compile_exec"
)
_BOOTSTRAP_EXECUTION_AUTHORIZATION_ORDER = (
    "locked_matrix_and_bootstrap_execution_sources_snapshot_verified_and_"
    "reused_before_each_closure_source_compile_exec"
)
_BOOTSTRAP_UART_PORT_ORDER = ("UART4", "UART5", "USART1", "USART2")


if os.name == "nt":
    class _BootstrapByHandleFileInformation(ctypes.Structure):
        _fields_ = (
            ("file_attributes", wintypes.DWORD),
            ("creation_time", wintypes.FILETIME),
            ("last_access_time", wintypes.FILETIME),
            ("last_write_time", wintypes.FILETIME),
            ("volume_serial_number", wintypes.DWORD),
            ("file_size_high", wintypes.DWORD),
            ("file_size_low", wintypes.DWORD),
            ("number_of_links", wintypes.DWORD),
            ("file_index_high", wintypes.DWORD),
            ("file_index_low", wintypes.DWORD),
        )

    _BOOTSTRAP_KERNEL32 = ctypes.WinDLL("kernel32", use_last_error=True)
    _BOOTSTRAP_CREATE_FILE_W = _BOOTSTRAP_KERNEL32.CreateFileW
    _BOOTSTRAP_CREATE_FILE_W.argtypes = (
        wintypes.LPCWSTR,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.LPVOID,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.HANDLE,
    )
    _BOOTSTRAP_CREATE_FILE_W.restype = wintypes.HANDLE
    _BOOTSTRAP_GET_FILE_INFORMATION_BY_HANDLE = (
        _BOOTSTRAP_KERNEL32.GetFileInformationByHandle
    )
    _BOOTSTRAP_GET_FILE_INFORMATION_BY_HANDLE.argtypes = (
        wintypes.HANDLE,
        ctypes.POINTER(_BootstrapByHandleFileInformation),
    )
    _BOOTSTRAP_GET_FILE_INFORMATION_BY_HANDLE.restype = wintypes.BOOL
    _BOOTSTRAP_CLOSE_HANDLE = _BOOTSTRAP_KERNEL32.CloseHandle
    _BOOTSTRAP_CLOSE_HANDLE.argtypes = (wintypes.HANDLE,)
    _BOOTSTRAP_CLOSE_HANDLE.restype = wintypes.BOOL

    _BOOTSTRAP_INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
    _BOOTSTRAP_GENERIC_READ = 0x80000000
    _BOOTSTRAP_DELETE_ACCESS = 0x00010000
    _BOOTSTRAP_FILE_READ_ATTRIBUTES = 0x00000080
    _BOOTSTRAP_FILE_SHARE_READ = 0x00000001
    _BOOTSTRAP_OPEN_EXISTING = 3
    _BOOTSTRAP_FILE_ATTRIBUTE_DIRECTORY = 0x00000010
    _BOOTSTRAP_FILE_ATTRIBUTE_REPARSE_POINT = 0x00000400
    _BOOTSTRAP_FILE_FLAG_BACKUP_SEMANTICS = 0x02000000
    _BOOTSTRAP_FILE_FLAG_OPEN_REPARSE_POINT = 0x00200000
    _BOOTSTRAP_ERROR_SHARING_VIOLATION = 32


def _bootstrap_strict_json_object(payload: bytes) -> dict[str, Any]:
    """Parse the authority matrix without executing repository modules."""

    if payload.startswith(b"\xef\xbb\xbf"):
        raise ImportError("authority matrix must not contain a UTF-8 BOM")

    def reject_constant(value: str) -> None:
        raise ValueError(f"non-finite JSON value is forbidden: {value}")

    def reject_float(value: str) -> None:
        raise ValueError(f"floating-point JSON value is forbidden: {value}")

    def object_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        result: dict[str, Any] = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f"duplicate JSON key: {key}")
            result[key] = value
        return result

    try:
        parsed = json.loads(
            payload.decode("utf-8", errors="strict"),
            object_pairs_hook=object_pairs,
            parse_constant=reject_constant,
            parse_float=reject_float,
        )
    except (UnicodeDecodeError, ValueError, json.JSONDecodeError) as exc:
        raise ImportError("cannot parse authority matrix before module execution") from exc
    if not isinstance(parsed, dict):
        raise ImportError("authority matrix root must be an object")
    return parsed


def _bootstrap_lexical_file_path(
    repository_root: Path,
    relative_path: str,
) -> tuple[PurePosixPath, Path]:
    pure_relative = PurePosixPath(relative_path)
    if (
        pure_relative.is_absolute()
        or not pure_relative.parts
        or any(part in {"", ".", ".."} for part in pure_relative.parts)
        or "\\" in relative_path
        or any(":" in part for part in pure_relative.parts)
    ):
        raise ImportError(f"authority source path is invalid: {relative_path}")
    candidate = Path(os.path.abspath(repository_root / pure_relative))
    try:
        candidate.relative_to(repository_root)
    except ValueError as exc:
        raise ImportError(f"authority source escapes repository: {relative_path}") from exc
    return pure_relative, candidate


def _bootstrap_handle_value(handle: Any) -> int:
    value = ctypes.cast(handle, ctypes.c_void_p).value
    return 0 if value is None else int(value)


def _bootstrap_close_handle(handle: int) -> None:
    if not _BOOTSTRAP_CLOSE_HANDLE(wintypes.HANDLE(handle)):
        raise ImportError(
            "cannot close authority snapshot handle: "
            f"{ctypes.WinError(ctypes.get_last_error())}"
        )


def _bootstrap_open_handle(
    path: Path,
    *,
    desired_access: int,
    share_mode: int,
    directory: bool,
) -> int:
    flags = _BOOTSTRAP_FILE_FLAG_OPEN_REPARSE_POINT
    if directory:
        flags |= _BOOTSTRAP_FILE_FLAG_BACKUP_SEMANTICS
    handle = _BOOTSTRAP_CREATE_FILE_W(
        str(path),
        desired_access,
        share_mode,
        None,
        _BOOTSTRAP_OPEN_EXISTING,
        flags,
        None,
    )
    value = _bootstrap_handle_value(handle)
    if value == _BOOTSTRAP_INVALID_HANDLE_VALUE:
        raise ImportError(
            f"cannot lock authority path {path}: "
            f"{ctypes.WinError(ctypes.get_last_error())}"
        )
    return value


def _bootstrap_handle_attributes(handle: int, path: Path) -> int:
    information = _BootstrapByHandleFileInformation()
    if not _BOOTSTRAP_GET_FILE_INFORMATION_BY_HANDLE(
        wintypes.HANDLE(handle),
        ctypes.byref(information),
    ):
        raise ImportError(
            f"cannot inspect authority path {path}: "
            f"{ctypes.WinError(ctypes.get_last_error())}"
        )
    return int(information.file_attributes)


def _bootstrap_snapshot_authority_sources(
    repository_root: Path,
    relative_paths: Sequence[str],
    *,
    _after_parent_handles_locked: Callable[[], None] | None = None,
    _after_handles_locked: Callable[[], None] | None = None,
) -> dict[str, bytes]:
    """Read one non-reparse authority set while all paths remain locked."""

    if os.name != "nt":
        raise ImportError("formal authority snapshots require Windows handle locking")
    lexical_root = Path(os.path.abspath(repository_root))
    if not relative_paths or len(relative_paths) != len(set(relative_paths)):
        raise ImportError("authority snapshot paths must be unique and non-empty")

    lexical_files: dict[str, Path] = {}
    directory_paths: set[Path] = set()
    for relative_path in relative_paths:
        pure_relative, candidate = _bootstrap_lexical_file_path(
            lexical_root,
            relative_path,
        )
        lexical_files[relative_path] = candidate
        current_parent = lexical_root
        for part in pure_relative.parts[:-1]:
            current_parent = current_parent / part
            directory_paths.add(current_parent)

    ordered_directories = sorted(
        directory_paths,
        key=lambda path: (len(path.parts), os.path.normcase(str(path))),
    )
    ordered_files = sorted(
        lexical_files.items(),
        key=lambda item: item[0].encode("utf-8"),
    )
    payloads: dict[str, bytes] = {}
    with contextlib.ExitStack() as snapshot_stack:
        for directory_path in ordered_directories:
            directory_handle = _bootstrap_open_handle(
                directory_path,
                desired_access=(
                    _BOOTSTRAP_FILE_READ_ATTRIBUTES | _BOOTSTRAP_DELETE_ACCESS
                ),
                share_mode=_BOOTSTRAP_FILE_SHARE_READ,
                directory=True,
            )
            snapshot_stack.callback(_bootstrap_close_handle, directory_handle)
            attributes = _bootstrap_handle_attributes(
                directory_handle,
                directory_path,
            )
            if (
                (attributes & _BOOTSTRAP_FILE_ATTRIBUTE_DIRECTORY) == 0
                or (attributes & _BOOTSTRAP_FILE_ATTRIBUTE_REPARSE_POINT) != 0
            ):
                raise ImportError(
                    "authority source parent must be a regular non-reparse "
                    f"directory: {directory_path}"
                )

        if _after_parent_handles_locked is not None:
            _after_parent_handles_locked()

        locked_streams: dict[str, Any] = {}
        for relative_path, file_path in ordered_files:
            file_handle = _bootstrap_open_handle(
                file_path,
                desired_access=(
                    _BOOTSTRAP_GENERIC_READ | _BOOTSTRAP_FILE_READ_ATTRIBUTES
                ),
                share_mode=_BOOTSTRAP_FILE_SHARE_READ,
                directory=False,
            )
            try:
                attributes = _bootstrap_handle_attributes(file_handle, file_path)
            except BaseException:
                _bootstrap_close_handle(file_handle)
                raise
            if (
                (attributes & _BOOTSTRAP_FILE_ATTRIBUTE_DIRECTORY) != 0
                or (attributes & _BOOTSTRAP_FILE_ATTRIBUTE_REPARSE_POINT) != 0
            ):
                _bootstrap_close_handle(file_handle)
                raise ImportError(
                    "authority source must be a regular non-reparse file: "
                    f"{relative_path}"
                )
            try:
                descriptor = msvcrt.open_osfhandle(
                    file_handle,
                    os.O_RDONLY | os.O_BINARY,
                )
            except BaseException:
                _bootstrap_close_handle(file_handle)
                raise
            try:
                stream = os.fdopen(descriptor, "rb")
            except BaseException:
                os.close(descriptor)
                raise
            snapshot_stack.callback(stream.close)
            locked_streams[relative_path] = stream

        if _after_handles_locked is not None:
            _after_handles_locked()

        for relative_path, _file_path in ordered_files:
            stream = locked_streams[relative_path]
            opened = os.fstat(stream.fileno())
            payload = stream.read()
            if not stat.S_ISREG(opened.st_mode) or len(payload) != int(opened.st_size):
                raise ImportError(
                    "authority source changed during locked snapshot: "
                    f"{relative_path}"
                )
            payloads[relative_path] = payload
    return payloads


def _preflight_bootstrap_execution_source_authority(
    repository_root: Path,
    matrix_path: Path,
) -> dict[str, bytes]:
    """Hash-authorize the fixed bootstrap source closure before execution."""

    expected_matrix_path = Path(
        os.path.abspath(
            repository_root / PurePosixPath(_BOOTSTRAP_MATRIX_REPOSITORY_PATH)
        )
    )
    if Path(os.path.abspath(matrix_path)) != expected_matrix_path:
        raise ImportError("authority matrix path is not the fixed lexical path")
    snapshot_payloads = _bootstrap_snapshot_authority_sources(
        repository_root,
        (
            _BOOTSTRAP_MATRIX_REPOSITORY_PATH,
            *_BOOTSTRAP_EXECUTION_SOURCE_PATHS,
        ),
    )
    matrix_payload = snapshot_payloads[_BOOTSTRAP_MATRIX_REPOSITORY_PATH]
    matrix = _bootstrap_strict_json_object(matrix_payload)
    try:
        assembler = matrix["targetArchitecture"]["buildIdentityContract"][
            "hostOnlyEvidencePackageAssembler"
        ]
        closure = assembler["formalBootstrapExecutionSourceClosure"]
        uart_node = matrix["targetArchitecture"]["bootAndOrdinaryInitContract"][
            "startupUartCompatibilityContract"
        ]
        declaration = uart_node["hostOnlyTraceReceiptBuilder"]
    except (KeyError, TypeError) as exc:
        raise ImportError(
            "authority matrix lacks formal bootstrap execution source closure"
        ) from exc
    if not isinstance(assembler, dict) or not isinstance(declaration, dict):
        raise ImportError("formal bootstrap execution source authority is invalid")
    if not isinstance(closure, dict) or set(closure) != {
        "loader",
        "dependencyPathsAndSha256",
        "trustedRuntimeBoundary",
        "authorizationOrder",
    }:
        raise ImportError("formal bootstrap execution source closure fields differ")
    if (
        closure.get("loader") != _BOOTSTRAP_UART_CLOSURE_LOADER
        or closure.get("trustedRuntimeBoundary")
        != _BOOTSTRAP_UART_TRUSTED_RUNTIME_BOUNDARY
        or closure.get("authorizationOrder")
        != _BOOTSTRAP_EXECUTION_AUTHORIZATION_ORDER
    ):
        raise ImportError("formal bootstrap execution source closure rule differs")

    source_payloads = {
        relative_path: snapshot_payloads[relative_path]
        for relative_path in _BOOTSTRAP_EXECUTION_SOURCE_PATHS
    }
    expected_dependencies = sorted(
        [
            {
                "path": relative_path,
                "sha256": hashlib.sha256(payload).hexdigest(),
            }
            for relative_path, payload in source_payloads.items()
        ],
        key=lambda item: item["path"].encode("utf-8"),
    )
    dependencies = closure.get("dependencyPathsAndSha256")
    if dependencies != expected_dependencies:
        raise ImportError("formal bootstrap execution source hashes differ")
    builder_hash = hashlib.sha256(
        source_payloads[_BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH]
    ).hexdigest()
    if (
        declaration.get("toolPath")
        != _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH
        or declaration.get("toolBinarySha256") != builder_hash
    ):
        raise ImportError("startup UART builder authority hash differs")
    return snapshot_payloads


def _formal_bootstrap_source_payloads() -> dict[str, bytes]:
    if __name__ != "__main__" or "--self-test" in sys.argv:
        return {}
    # Reject a substituted CLI authority before reading or executing its closure.
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--matrix", type=Path)
    args, _ = parser.parse_known_args()
    expected_matrix = _BOOTSTRAP_REPOSITORY_ROOT / PurePosixPath(
        _BOOTSTRAP_MATRIX_REPOSITORY_PATH
    )
    if args.matrix is not None:
        candidate = (
            args.matrix if args.matrix.is_absolute()
            else _BOOTSTRAP_REPOSITORY_ROOT / args.matrix
        )
        if os.path.normcase(os.path.abspath(candidate)) != os.path.normcase(
            str(expected_matrix)
        ):
            raise ImportError(
                "formal assembly requires the authoritative scope matrix"
            )
    return _preflight_bootstrap_execution_source_authority(
        _BOOTSTRAP_REPOSITORY_ROOT,
        expected_matrix,
    )


def _load_frozen_local_module(
    source_path: Path,
    module_name: str,
    injected_globals: Mapping[str, Any] | None = None,
    source_payload: bytes | None = None,
) -> tuple[types.ModuleType, bytes, str]:
    """Execute exactly one strict UTF-8 source read without using bytecode."""

    try:
        if source_payload is None:
            source_payload = source_path.resolve(strict=True).read_bytes()
        source_text = source_payload.decode("utf-8", errors="strict")
    except (OSError, UnicodeDecodeError) as exc:
        raise ImportError(f"cannot read frozen local module: {source_path}") from exc
    source_sha256 = hashlib.sha256(source_payload).hexdigest()
    module = types.ModuleType(module_name)
    module.__file__ = str(source_path)
    module.__package__ = ""
    if injected_globals is not None:
        module.__dict__.update(injected_globals)
        if module.__dict__.get("_A0_FROZEN_SOURCE_SHA256") is None:
            module.__dict__["_A0_FROZEN_SOURCE_SHA256"] = source_sha256
    try:
        code = compile(
            source_text,
            str(source_path),
            "exec",
            dont_inherit=True,
            optimize=0,
        )
        sys.modules[module_name] = module
        exec(code, module.__dict__)
    except Exception as exc:
        raise ImportError(f"cannot execute frozen local module: {source_path}") from exc
    finally:
        sys.modules.pop(module_name, None)
    return module, source_payload, source_sha256


_FORMAL_BOOTSTRAP_SOURCE_PAYLOADS = _formal_bootstrap_source_payloads()
_CONTRACT_PATH = Path(__file__).resolve().with_name(
    "build_identity_receipt_contract.py"
)
(
    _CONTRACT,
    _CONTRACT_SOURCE_PAYLOAD,
    _CONTRACT_SOURCE_SHA256,
) = _load_frozen_local_module(
    _CONTRACT_PATH,
    "a0_build_identity_receipt_contract",
    source_payload=_FORMAL_BOOTSTRAP_SOURCE_PAYLOADS.get(
        _BOOTSTRAP_RECEIPT_CONTRACT_REPOSITORY_PATH
    ),
)

_UART_TRACE_BUILDER_PATH = Path(__file__).resolve().with_name(
    "build_startup_uart_trace_receipt.py"
)
(
    _UART_TRACE_BUILDER,
    _UART_TRACE_BUILDER_SOURCE_PAYLOAD,
    _UART_TRACE_BUILDER_SOURCE_SHA256,
) = _load_frozen_local_module(
    _UART_TRACE_BUILDER_PATH,
    "a0_startup_uart_trace_receipt_builder_for_formal_assembly",
    {
        "_A0_INJECTED_RECEIPT_CONTRACT": _CONTRACT,
        "_A0_FROZEN_SOURCE_SHA256": None,
    },
    source_payload=_FORMAL_BOOTSTRAP_SOURCE_PAYLOADS.get(
        _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH
    ),
)
if _UART_TRACE_BUILDER.MODULE_IMPORT_SOURCE_SHA256 != _UART_TRACE_BUILDER_SOURCE_SHA256:
    raise ImportError("frozen UART trace builder source hash differs")


def _bootstrap_or_local_source_payload(relative_path: str) -> bytes:
    payload = _FORMAL_BOOTSTRAP_SOURCE_PAYLOADS.get(relative_path)
    if payload is not None:
        return payload
    source_path = _BOOTSTRAP_REPOSITORY_ROOT / PurePosixPath(relative_path)
    try:
        return source_path.resolve(strict=True).read_bytes()
    except OSError as exc:
        raise ImportError(f"cannot read local execution source: {source_path}") from exc


_CMAKE_CAPTURE_SOURCE_PAYLOAD = _bootstrap_or_local_source_payload(
    _BOOTSTRAP_CMAKE_CAPTURE_REPOSITORY_PATH
)
_CMAKE_CAPTURE_SOURCE_SHA256 = hashlib.sha256(
    _CMAKE_CAPTURE_SOURCE_PAYLOAD
).hexdigest()
_CUBEIDE_CAPTURE_SOURCE_PAYLOAD = _bootstrap_or_local_source_payload(
    _BOOTSTRAP_CUBEIDE_CAPTURE_REPOSITORY_PATH
)
_CUBEIDE_CAPTURE_SOURCE_SHA256 = hashlib.sha256(
    _CUBEIDE_CAPTURE_SOURCE_PAYLOAD
).hexdigest()

BUILD_IDENTITY_HASH_FIELD = _CONTRACT.BUILD_IDENTITY_HASH_FIELD
DECISION20_APPROVAL_BINDING_HASH_FIELD = (
    _CONTRACT.DECISION20_APPROVAL_BINDING_HASH_FIELD
)
EVIDENCE_RESULTS = _CONTRACT.EVIDENCE_RESULTS
UART_PORT_ORDER = _CONTRACT.UART_PORT_ORDER
ReceiptContractError = _CONTRACT.ReceiptContractError
_seal = _CONTRACT._seal
build_build_artifact_receipt = _CONTRACT.build_build_artifact_receipt
build_decision20_approval_binding = _CONTRACT.build_decision20_approval_binding
build_evidence_package_document = _CONTRACT.build_evidence_package_document
build_planned_identity_set = _CONTRACT.build_planned_identity_set
build_post_seal_evidence_binding = _CONTRACT.build_post_seal_evidence_binding
build_startup_uart_compatibility_set = (
    _CONTRACT.build_startup_uart_compatibility_set
)
build_test_evidence_index = _CONTRACT.build_test_evidence_index
canonical_json_bytes = _CONTRACT.canonical_json_bytes
parse_strict_json_object = _CONTRACT.parse_strict_json_object
validate_build_identity_receipt = _CONTRACT.validate_build_identity_receipt
validate_decision20_approved_binding = (
    _CONTRACT.validate_decision20_approved_binding
)
validate_decision20_selector_coverage = (
    _CONTRACT.validate_decision20_selector_coverage
)
validate_evidence_package_document = (
    _CONTRACT.validate_evidence_package_document
)
validate_frozen_evidence_coverage = (
    _CONTRACT.validate_frozen_evidence_coverage
)
validate_repo_relative_path = _CONTRACT.validate_repo_relative_path
validate_startup_uart_receipt = _CONTRACT.validate_startup_uart_receipt

StartupUartTraceError = _UART_TRACE_BUILDER.StartupUartTraceError
build_trace_comparison_from_payloads = (
    _UART_TRACE_BUILDER.build_trace_comparison_from_payloads
)


TOOL_ID = "a0_build_identity_evidence_package_assembler"
REPOSITORY_ROOT = _BOOTSTRAP_REPOSITORY_ROOT
AUTHORITATIVE_MATRIX_PATH = REPOSITORY_ROOT / PurePosixPath(
    _BOOTSTRAP_MATRIX_REPOSITORY_PATH
)
DECISION20_BINDING_PATH = (
    "targetArchitecture",
    "buildIdentityContract",
    "decision20ApprovalBinding",
)
STARTUP_UART_CONTRACT_PATH = (
    "targetArchitecture",
    "bootAndOrdinaryInitContract",
    "startupUartCompatibilityContract",
)
RECEIPT_CONTRACT_REPOSITORY_PATH = (
    _BOOTSTRAP_RECEIPT_CONTRACT_REPOSITORY_PATH
)
CAPTURE_VALIDATOR_REPOSITORY_PATHS = {
    "CMake-Ninja": _BOOTSTRAP_CMAKE_CAPTURE_REPOSITORY_PATH,
    "STM32CubeIDE": _BOOTSTRAP_CUBEIDE_CAPTURE_REPOSITORY_PATH,
}
CAPTURE_VALIDATOR_SOURCE_PAYLOADS = {
    "CMake-Ninja": _CMAKE_CAPTURE_SOURCE_PAYLOAD,
    "STM32CubeIDE": _CUBEIDE_CAPTURE_SOURCE_PAYLOAD,
}
STARTUP_UART_EXECUTION_CLOSURE_FIELDS = frozenset(
    {
        "loader",
        "dependencyPathsAndSha256",
        "trustedRuntimeBoundary",
        "authorizationOrder",
    }
)
STARTUP_UART_EXECUTION_DEPENDENCY_FIELDS = frozenset({"path", "sha256"})
STARTUP_UART_EXECUTION_CLOSURE_LOADER = _BOOTSTRAP_UART_CLOSURE_LOADER
STARTUP_UART_EXECUTION_TRUSTED_RUNTIME_BOUNDARY = (
    _BOOTSTRAP_UART_TRUSTED_RUNTIME_BOUNDARY
)
STARTUP_UART_EXECUTION_AUTHORIZATION_ORDER = (
    _BOOTSTRAP_UART_AUTHORIZATION_ORDER
)
FORMAL_BOOTSTRAP_EXECUTION_SOURCE_CLOSURE_LOADER = _BOOTSTRAP_UART_CLOSURE_LOADER
FORMAL_BOOTSTRAP_EXECUTION_SOURCE_TRUSTED_RUNTIME_BOUNDARY = (
    _BOOTSTRAP_UART_TRUSTED_RUNTIME_BOUNDARY
)
FORMAL_BOOTSTRAP_EXECUTION_SOURCE_AUTHORIZATION_ORDER = (
    _BOOTSTRAP_EXECUTION_AUTHORIZATION_ORDER
)
FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PATHS = (
    _BOOTSTRAP_EXECUTION_SOURCE_PATHS
)
FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PAYLOADS = {
    RECEIPT_CONTRACT_REPOSITORY_PATH: _CONTRACT_SOURCE_PAYLOAD,
    _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH: _UART_TRACE_BUILDER_SOURCE_PAYLOAD,
    _BOOTSTRAP_CMAKE_CAPTURE_REPOSITORY_PATH: _CMAKE_CAPTURE_SOURCE_PAYLOAD,
    _BOOTSTRAP_CUBEIDE_CAPTURE_REPOSITORY_PATH: _CUBEIDE_CAPTURE_SOURCE_PAYLOAD,
}
STARTUP_UART_PORT_ORDER = _BOOTSTRAP_UART_PORT_ORDER
DECISION20_IDENTITY_SELECTOR_FIELD_ORDER = (
    "build_system",
    "build_configuration_id",
    "cpu2_build_variant",
    "cmake_build_type",
    "build_identity_receipt_hash",
)
ASYNC_DOMAIN_CONTRACT_PATH = (
    "targetArchitecture",
    "asyncDomainContract",
)
ASYNC_PROVENANCE_VERIFIER_PATH = (
    "LTD_MAIN_CPU2/tests/safety/tools/arm_async_provenance.py"
)
ASYNC_PROVENANCE_VERIFIER_ID = "a0_arm_async_provenance"
ASYNC_PROVENANCE_VERIFIER_VERSION = "1"
STAGING_MANIFEST_SCHEMA_VERSION = 4
STAGING_MANIFEST_FIELDS = frozenset({"schema_version", "packages"})
STAGING_PACKAGE_FIELDS = frozenset(
    {
        "build_receipt_path",
        "build_capture_report_path",
        "startup_uart_trace_binding",
        "evidence_entries",
        "artifact_paths",
        "async_object_paths",
    }
)
STAGING_UART_TRACE_BINDING_FIELDS = frozenset(
    {
        "evidence_id",
        "test_configuration_path",
        "reference_build_receipt_path",
        "reference_build_capture_report_path",
        "reference_firmware_artifact_path",
        "trace_pair_paths",
        "comparison_report_paths",
    }
)
STARTUP_UART_TRACE_EVIDENCE_KIND = "startup_uart_trace_comparison"
STARTUP_UART_REQUIRED_ARTIFACT_COUNT = 4 + (2 * len(STARTUP_UART_PORT_ORDER))
STARTUP_UART_ARTIFACT_INDEX_RULE = (
    "same_evidence_entry_must_index_one_test_configuration_one_reference_"
    "build_receipt_one_reference_capture_report_one_reference_firmware_"
    "artifact_four_unique_trace_pairs_and_four_unique_comparison_reports_by_"
    "repository_path_and_sha256"
)
STARTUP_UART_EVIDENCE_RESULT_RULE = (
    "passed_iff_all_four_replayed_reports_pass_otherwise_failed"
)
STARTUP_UART_FORMAL_BINDING_GATE_BOUNDARY = (
    "implementation_and_synthetic_self_test_only_no_target_trace_no_formal_"
    "package_no_gate_or_admission_change"
)
STARTUP_UART_FORMAL_BINDING_STATUS = (
    "implemented_fail_closed_not_executed"
)
STARTUP_UART_FORMAL_BINDING_RULE = (
    "formal_assembler_staging_v4_must_bind_each_evidence_test_configuration_"
    "path_and_hash_and_for_startup_uart_reference_build_receipt_reference_"
    "capture_report_reference_firmware_artifact_four_trace_pairs_four_reports_"
    "baseline_candidate_digests_and_embedded_receipts_before_gate_use"
)
STAGING_ASYNC_OBJECT_PATH_FIELDS = frozenset(
    {"logical_object_path", "artifact_path"}
)
STAGING_EVIDENCE_ENTRY_FIELDS = frozenset(
    {
        "evidence_id",
        "batch",
        "gate",
        "evidence_kind",
        "result",
        "artifact_paths",
        "requirements",
        "test_configuration_path",
        "test_configuration_hash",
    }
)
STAGING_ARTIFACT_PATH_FIELDS = frozenset(
    {"elf", "map", "hex", "bin", "build_log", "async_manifest"}
)
FIRMWARE_ARTIFACT_ROLES = ("elf", "map", "hex", "bin")
REFERENCE_FIRMWARE_ARTIFACT_ROLES = ("elf", "hex", "bin")
COMPILED_OBJECT_MANIFEST_FIELDS = frozenset(
    {"source_path", "logical_object_path", "object_sha256", "size_bytes"}
)
CMAKE_CANONICAL_RECIPE_FIELDS = frozenset(
    {
        "schema_version",
        "working_directory",
        "build_axes",
        "cmake_cache",
        "environment_allowlist",
        "compile_commands",
        "link_command",
        "post_build_command",
        "response_file_content",
        "external_toolchain_manifest",
        "tool_versions",
    }
)
ASYNC_MANIFEST_FIELDS = frozenset({"envelope", "entries"})
ASYNC_MANIFEST_ENVELOPE_FIELDS = frozenset(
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
ASYNC_MANIFEST_ENVELOPE_FIELD_ORDER = (
    "schema_version",
    "generator_id",
    "generator_version",
    "generator_binary_sha256",
    "inventory_input_hash",
    "build_identity_receipt_hash",
    "entry_count",
    "entries_hash",
    "manifest_hash",
)
ASYNC_MACHINE_INVENTORY_SOURCE_FIELD_ORDER = (
    "path",
    "sha256",
    "size_bytes",
)
ASYNC_MANIFEST_GENERATOR_FIELDS = frozenset(
    {"status", "path", "id", "version", "executionSourceSha256"}
)
ASYNC_MANIFEST_GENERATOR_STATUSES = frozenset(
    {
        "not_implemented_not_approved",
        "implemented_not_approved",
        "approved",
    }
)
ASYNC_MACHINE_INVENTORY_CANONICALIZATION = (
    "对machineInventorySources中的仓库相对POSIX普通文件逐项建立不可变快照，按path的"
    "UTF-8字节序唯一排序后生成[{path,sha256,size_bytes}]；inventory_input_hash="
    "SHA-256(UTF-8(JCS(该数组)))。每个async entry.source_path和activation_source_path"
    "必须各自恰好属于machineInventorySources，且全部机器来源、生成器和formal provenance "
    "verifier文件都纳入封印前后复核"
)
ASYNC_MANIFEST_ENVELOPE_NAME = "ASYNC_MANIFEST_ENVELOPE"
ASYNC_MANIFEST_ENVELOPE_CANONICALIZATION = (
    "根对象字段必须精确为envelope/entries，envelope字段必须精确等于本fields，每个entry"
    "字段必须精确等于manifestFields且复制的完整构建身份与同一BUILD_IDENTITY_RECEIPT逐值"
    "一致；entries按entry_symbol/source_path/peripheral_or_stream字典序唯一排序；"
    "entries_hash=SHA-256(UTF-8(JCS(sorted_entries_array)))；manifest_hash="
    "SHA-256(UTF-8(JCS({envelope_without_manifest_hash,entries:sorted_entries_array})))，"
    "计算时仅排除manifest_hash且envelope中的entries_hash必须等于前述值；"
    "BUILD_ARTIFACT_RECEIPT.async_manifest_hash写入该合同manifest_hash而非JSON文件原始字节hash"
)
ASYNC_MANIFEST_STATUS_NOT_GENERATED = "not_generated_not_reviewed"
ASYNC_MANIFEST_STATUS_FORMAL_APPROVED = "generated_reviewed_approved"
ASYNC_MANIFEST_STATUS_SYNTHETIC_ONLY = "synthetic_test_only"
ASYNC_MANIFEST_STATUSES = frozenset(
    {
        ASYNC_MANIFEST_STATUS_NOT_GENERATED,
        ASYNC_MANIFEST_STATUS_FORMAL_APPROVED,
        ASYNC_MANIFEST_STATUS_SYNTHETIC_ONLY,
    }
)
ASYNC_MANIFEST_ENTRY_FIELDS = frozenset(
    {
        "entry_symbol",
        "source_path",
        "activation_kind",
        "activation_source_path",
        "activation_owner_symbol",
        "activation_ordinal",
        "peripheral_or_stream",
        "execution_context",
        "priority",
        "queue_capacity",
        "wcet_or_max_dispatch_latency",
        "pre_early_action",
        "ordinary_action",
        "gated_action",
        "allowed_side_effects",
        "allowed_callees",
        "owner_generation_receipt",
        "trip_policy",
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
        "cube_mx_hook",
        "coverage_ids",
        "compiled_object",
        "linked_symbol",
        "activation_evidence",
    }
)
ASYNC_MANIFEST_IDENTITY_FIELDS = frozenset(
    {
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
    }
)
ASYNC_DERIVED_PROVENANCE_FIELDS = frozenset(
    {"compiled_object", "linked_symbol", "activation_evidence"}
)
ASYNC_APPROVED_HOOK_INVENTORY_FIELDS = (
    ASYNC_MANIFEST_ENTRY_FIELDS
    - ASYNC_MANIFEST_IDENTITY_FIELDS
    - ASYNC_DERIVED_PROVENANCE_FIELDS
)
ASYNC_ACTIVATION_KINDS = frozenset(
    {"VECTOR_SLOT", "HAL_WEAK_CALLBACK", "FUNCTION_POINTER"}
)
ASYNC_SORTED_TEXT_ARRAY_FIELDS = (
    "allowed_side_effects",
    "allowed_callees",
    "coverage_ids",
)
ASYNC_DETERMINED_TEXT_FIELDS = (
    "priority",
    "queue_capacity",
    "wcet_or_max_dispatch_latency",
)
ASYNC_UNRESOLVED_TOKENS = frozenset({"TBD", "UNKNOWN", "UNSET"})
ASYNC_SOURCE_SUFFIXES = frozenset({".c", ".s"})
SELF_TEST_POSITIVE_CHECKS = (
    "synthetic_only_contract_package_assembled",
    "synthetic_startup_uart_trace_binding_valid",
    "synthetic_startup_uart_raw_artifacts_indexed",
    "synthetic_startup_uart_reference_provenance_bound",
    "synthetic_startup_uart_reports_recomputed",
    "formal_replay_uses_frozen_builder_not_ambient_global",
    "formal_replay_uses_frozen_contract_not_ambient_globals",
    "synthetic_startup_uart_embedded_receipts_bound",
    "synthetic_startup_uart_test_configuration_bound",
    "synthetic_generic_test_configuration_bound",
    "shared_test_configuration_role_deduplicated_only",
    "synthetic_capture_report_and_artifacts_valid",
    "formal_capture_validators_use_frozen_sources_and_contract",
    "synthetic_cubeide_capture_relations_valid",
    "synthetic_async_manifest_contract_valid",
    "synthetic_elf_map_only_artifact_receipt_valid",
    "synthetic_expected_coverage_compared",
    "synthetic_post_seal_bindings_valid",
    "synthetic_pre_post_file_hashes_equal",
    "synthetic_canonical_output_deterministic",
    "synthetic_atomic_output_published",
    "formal_async_execution_sources_authorized_before_compile_exec",
    "formal_vector_provenance_generator_replay",
)
SELF_TEST_NEGATIVE_MUTATIONS = (
    "reject_non_isolated_formal_cli_before_repository_imports",
    "reject_formal_api_without_locked_bootstrap_snapshot",
    "reject_self_signed_matrix_cli",
    "reject_non_authoritative_matrix_path",
    "reject_open_decision20_binding",
    "reject_approved_empty_selector",
    "reject_approved_empty_coverage",
    "reject_selector_receipt_mismatch",
    "reject_decision20_selector_field_declaration_drift",
    "reject_build_identity_field_declaration_drift",
    "reject_planned_identity_set_field_declaration_drift",
    "reject_startup_uart_set_field_declaration_drift",
    "reject_test_evidence_index_field_declaration_drift",
    "reject_test_evidence_entry_field_declaration_drift",
    "reject_build_artifact_receipt_field_declaration_drift",
    "reject_post_seal_binding_field_declaration_drift",
    "reject_startup_uart_formal_binding_rule_drift",
    "reject_staging_schema_v3",
    "reject_staging_unknown_field",
    "reject_evidence_missing_test_configuration_path",
    "reject_generic_test_configuration_not_indexed",
    "reject_generic_test_configuration_hash_mismatch",
    "reject_generic_passed_evidence_without_result_artifact",
    "reject_test_configuration_path_cross_evidence_reuse",
    "reject_uart_test_configuration_path_mismatch",
    "reject_uart_trace_binding_unknown_field",
    "reject_uart_reference_binding_field_missing",
    "reject_uart_trace_port_coverage_gap",
    "reject_uart_trace_evidence_id_missing",
    "reject_uart_trace_artifact_not_indexed",
    "reject_uart_trace_extra_artifact_indexed",
    "reject_uart_reference_artifact_not_indexed",
    "reject_uart_test_configuration_not_indexed",
    "reject_uart_test_configuration_hash_mismatch",
    "reject_uart_reference_build_axis_mismatch",
    "reject_uart_reference_capture_identity_mismatch",
    "reject_uart_reference_firmware_artifact_mismatch",
    "reject_uart_trace_reference_build_hash_mismatch",
    "reject_uart_trace_reference_capture_hash_mismatch",
    "reject_uart_trace_reference_firmware_hash_mismatch",
    "reject_uart_report_test_configuration_hash_mismatch",
    "reject_uart_trace_duplicate_json_key",
    "reject_uart_trace_report_mismatch",
    "reject_uart_trace_report_noncanonical_bytes",
    "reject_uart_trace_evidence_result_mismatch",
    "reject_uart_trace_tool_authority_hash_mismatch",
    "reject_uart_trace_contract_authority_hash_mismatch",
    "reject_uart_execution_closure_missing_dependency",
    "reject_uart_authority_before_source_execution",
    "reject_capture_validator_authority_before_source_execution",
    "reject_uart_bootstrap_write_or_retarget_during_locked_snapshot",
    "reject_formal_authority_retarget_between_bootstrap_and_assembly",
    "reject_missing_staging_artifact",
    "reject_empty_build_log",
    "reject_wrong_elf_type",
    "reject_cross_role_file_reuse",
    "reject_cross_identity_file_reuse",
    "reject_capture_artifact_mismatch",
    "reject_cmake_source_hash_mismatch",
    "reject_cmake_recipe_component_mismatch",
    "reject_async_envelope_field_declaration_drift",
    "reject_async_manifest_envelope_name_drift",
    "reject_async_manifest_envelope_canonicalization_drift",
    "reject_async_machine_inventory_field_declaration_drift",
    "reject_async_machine_inventory_canonicalization_drift",
    "reject_async_machine_inventory_non_text",
    "reject_async_machine_inventory_unsorted",
    "reject_async_machine_inventory_duplicate",
    "reject_async_machine_inventory_missing_source",
    "reject_async_manifest_generator_field_declaration_drift",
    "reject_async_manifest_generator_execution_source_hash_before_execution",
    "reject_async_provenance_verifier_execution_source_hash_before_execution",
    "reject_async_manifest_status_unknown",
    "reject_async_manifest_status_state_mismatch",
    "reject_async_manifest_generator_not_approved",
    "reject_formal_provenance_verifier_not_approved",
    "reject_async_manifest_unknown_field",
    "reject_async_manifest_envelope_unknown_field",
    "reject_async_manifest_entry_unknown_field",
    "reject_async_manifest_schema_mismatch",
    "reject_async_manifest_empty_generator_id",
    "reject_async_manifest_generator_hash_mismatch",
    "reject_async_manifest_inventory_hash_mismatch",
    "reject_async_manifest_entry_count_mismatch",
    "reject_async_manifest_unsorted_entries",
    "reject_async_manifest_entries_hash_mismatch",
    "reject_async_manifest_manifest_hash_mismatch",
    "reject_async_manifest_identity_mismatch",
    "reject_async_manifest_entry_identity_mismatch",
    "reject_async_execution_context_type",
    "reject_async_empty_priority",
    "reject_async_side_effects_not_array",
    "reject_async_callees_not_array",
    "reject_async_duplicate_entry_owner",
    "reject_async_entry_source_outside_machine_inventory",
    "reject_async_missing_source_file",
    "reject_async_empty_approved_inventory",
    "reject_async_minimum_coverage_gap",
    "reject_empty_passed_evidence_artifact",
    "reject_reparse_path",
    "reject_post_seal_lexical_retarget",
    "reject_async_inventory_source_post_seal_drift",
    "reject_async_generator_post_seal_drift",
    "reject_async_verifier_post_seal_drift",
    "reject_uart_trace_post_seal_drift",
    "reject_uart_trace_builder_post_seal_drift",
    "reject_uart_trace_contract_post_seal_drift",
    "reject_capture_validator_post_seal_drift",
    "reject_input_drift_before_publication_lock",
    "reject_input_write_during_atomic_publication",
    "reject_input_delete_during_atomic_publication",
    "reject_input_replace_during_atomic_publication",
    "reject_input_parent_replace_during_atomic_publication",
    "reject_input_parent_reparse_during_atomic_publication",
    "recover_input_lock_close_failure_after_commit",
    "reject_temp_write_reopen_before_atomic_rename",
    "reject_output_parent_replacement",
    "reject_output_parent_reparse",
    "reject_atomic_publish_existing_target",
    "reject_open_osfhandle_baseexception_temp_leak",
    "reject_fstat_baseexception_handle_leak",
    "reject_fdopen_baseexception_handle_leak",
    "recover_rename_success_then_keyboard_interrupt",
    "recover_close_after_commit_oserror",
    "reject_post_rename_payload_drift_as_committed",
    "recover_parent_close_after_commit_error",
    "reject_parent_handle_close_failure_during_unwind",
    "reject_competing_target_parent_close_failure_as_precommit",
    "reject_pre_rename_same_identity_hardlink_as_committed",
    "reject_temp_absence_permission_error_as_committed",
    "reject_keyboard_interrupt_partial_output",
    "reject_selector_stale_after_resigned_build_identity",
    "reject_formal_staged_object_capture_mismatch",
    "reject_formal_map_provenance_mismatch",
    "reject_formal_manifest_generator_replay_mismatch",
)


class AssemblyError(ValueError):
    """Raised when staging inputs cannot form one stable evidence package."""


class CommittedOutputCleanupError(AssemblyError):
    """Raised when publication committed but handle cleanup is uncertain."""


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise AssemblyError(message)


def _bounded_exception_summary(error: BaseException) -> str:
    text = " ".join(str(error).split())
    if len(text) > 256:
        text = text[:256] + "..."
    if not text:
        text = "<empty>"
    return f"{type(error).__name__}: {text}"


def _require_exact_fields(
    value: Mapping[str, Any], expected: frozenset[str], label: str
) -> None:
    actual = frozenset(value)
    _require(
        all(type(key) is str for key in value),
        f"{label} keys must be text",
    )
    _require(
        actual == expected,
        f"{label} fields differ: missing={sorted(expected - actual)}, "
        f"unexpected={sorted(actual - expected, key=repr)}",
    )


def _validate_text(value: Any, label: str) -> str:
    _require(type(value) is str and value != "", f"{label} must be text")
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
        raise AssemblyError(f"{label} is not valid UTF-8 text") from exc
    return value


def _sha256_bytes(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


class FileSnapshot(NamedTuple):
    """One immutable read of a lexical repository path."""

    relative_path: str
    lexical_path: Path
    resolved_target: Path
    data: bytes
    sha256: str
    size: int
    device: int
    inode: int


class DirectorySnapshot(NamedTuple):
    """Physical identity of one lexical output-directory component."""

    lexical_path: Path
    resolved_target: Path
    device: int
    inode: int
    volume_serial_number: int | None
    file_index: int | None


class OutputPathBinding(NamedTuple):
    """Output path bound to an unchanged repository directory chain."""

    repository_root: Path
    relative_path: str
    path: Path
    parent_chain: tuple[DirectorySnapshot, ...]


class AsyncManifestContract(NamedTuple):
    """Machine-checkable async entry and minimum-coverage authority."""

    allowed_execution_contexts: tuple[str, ...]
    approved_hook_inventory_fields: tuple[str, ...]
    approved_hook_inventory: tuple[dict[str, Any], ...]
    minimum_coverage_ids: tuple[str, ...]
    inventory_source_classes: tuple[str, ...]
    machine_inventory_sources: tuple[str, ...]
    manifest_generator_status: str
    manifest_generator_path: str
    manifest_generator_id: str
    manifest_generator_version: str
    manifest_generator_execution_source_sha256: str
    provenance_verifier_status: str
    provenance_verifier_path: str
    provenance_verifier_id: str
    provenance_verifier_version: str
    provenance_verifier_execution_source_sha256: str
    manifest_status: str


class FormalAsyncSelfTestFixture(NamedTuple):
    """Inputs retained for positive and negative formal async integration tests."""

    package: dict[str, Any]
    manifest: dict[str, Any]
    build_receipt: dict[str, Any]
    capture_compiled_objects: dict[str, dict[str, Any]]
    snapshots: dict[str, FileSnapshot]
    contract: AsyncManifestContract


class WindowsHandleIdentity(NamedTuple):
    """Stable Win32 file identity and attributes read from an open handle."""

    volume_serial_number: int
    file_index: int
    attributes: int


if os.name == "nt":
    class _ByHandleFileInformation(ctypes.Structure):
        _fields_ = (
            ("file_attributes", wintypes.DWORD),
            ("creation_time", wintypes.FILETIME),
            ("last_access_time", wintypes.FILETIME),
            ("last_write_time", wintypes.FILETIME),
            ("volume_serial_number", wintypes.DWORD),
            ("file_size_high", wintypes.DWORD),
            ("file_size_low", wintypes.DWORD),
            ("number_of_links", wintypes.DWORD),
            ("file_index_high", wintypes.DWORD),
            ("file_index_low", wintypes.DWORD),
        )

    class _FileDispositionInformationEx(ctypes.Structure):
        _fields_ = (("flags", wintypes.DWORD),)

    class _FileRenameInformationEx(ctypes.Structure):
        _fields_ = (
            ("flags", wintypes.DWORD),
            ("root_directory", wintypes.HANDLE),
            ("file_name_length", wintypes.DWORD),
            ("file_name", wintypes.WCHAR * 1),
        )

    _KERNEL32 = ctypes.WinDLL("kernel32", use_last_error=True)
    _CREATE_FILE_W = _KERNEL32.CreateFileW
    _CREATE_FILE_W.argtypes = (
        wintypes.LPCWSTR,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.LPVOID,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.HANDLE,
    )
    _CREATE_FILE_W.restype = wintypes.HANDLE
    _GET_FILE_INFORMATION_BY_HANDLE = _KERNEL32.GetFileInformationByHandle
    _GET_FILE_INFORMATION_BY_HANDLE.argtypes = (
        wintypes.HANDLE,
        ctypes.POINTER(_ByHandleFileInformation),
    )
    _GET_FILE_INFORMATION_BY_HANDLE.restype = wintypes.BOOL
    _SET_FILE_INFORMATION_BY_HANDLE = _KERNEL32.SetFileInformationByHandle
    _SET_FILE_INFORMATION_BY_HANDLE.argtypes = (
        wintypes.HANDLE,
        ctypes.c_int,
        wintypes.LPVOID,
        wintypes.DWORD,
    )
    _SET_FILE_INFORMATION_BY_HANDLE.restype = wintypes.BOOL
    _CLOSE_HANDLE = _KERNEL32.CloseHandle
    _CLOSE_HANDLE.argtypes = (wintypes.HANDLE,)
    _CLOSE_HANDLE.restype = wintypes.BOOL

    _INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
    _GENERIC_READ = 0x80000000
    _GENERIC_WRITE = 0x40000000
    _DELETE_ACCESS = 0x00010000
    _FILE_READ_ATTRIBUTES = 0x00000080
    _FILE_SHARE_READ = 0x00000001
    _FILE_SHARE_WRITE = 0x00000002
    _FILE_SHARE_DELETE = 0x00000004
    _CREATE_NEW = 1
    _OPEN_EXISTING = 3
    _FILE_ATTRIBUTE_DIRECTORY = 0x00000010
    _FILE_ATTRIBUTE_NORMAL = 0x00000080
    _FILE_ATTRIBUTE_REPARSE_POINT = 0x00000400
    _FILE_FLAG_BACKUP_SEMANTICS = 0x02000000
    _FILE_FLAG_OPEN_REPARSE_POINT = 0x00200000
    _FILE_DISPOSITION_INFO_EX_CLASS = 21
    _FILE_RENAME_INFO_CLASS = 3
    _FILE_RENAME_INFO_EX_CLASS = 22
    _FILE_DISPOSITION_FLAG_DELETE = 0x00000001
    _FILE_DISPOSITION_FLAG_POSIX_SEMANTICS = 0x00000002
    _FILE_DISPOSITION_FLAG_IGNORE_READONLY_ATTRIBUTE = 0x00000010
    _ERROR_FILE_EXISTS = 80
    _ERROR_ALREADY_EXISTS = 183
    _ERROR_SHARING_VIOLATION = 32
    _ERROR_INVALID_HANDLE = 6


def _is_relative_to(path: Path, parent: Path) -> bool:
    try:
        path.relative_to(parent)
    except ValueError:
        return False
    return True


def _validate_snapshot_relative_path(value: Any, label: str) -> str:
    relative = validate_repo_relative_path(value, label)
    _require(
        all(":" not in part for part in PurePosixPath(relative).parts),
        f"{label} must not use a Windows alternate data stream",
    )
    return relative


def _validate_logical_object_path(value: Any, label: str) -> str:
    logical = _validate_text(value, label)
    _require(
        logical.startswith("$BUILD/")
        and "\\" not in logical
        and PurePosixPath(logical.removeprefix("$BUILD/")).suffix.lower()
        in {".o", ".obj"}
        and all(
            part not in {"", ".", ".."}
            for part in PurePosixPath(
                logical.removeprefix("$BUILD/")
            ).parts
        ),
        f"{label} must be a canonical $BUILD object path",
    )
    return logical


def _is_reparse_stat(value: os.stat_result) -> bool:
    attributes = int(getattr(value, "st_file_attributes", 0))
    flag = int(getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0x400))
    return stat.S_ISLNK(value.st_mode) or (attributes & flag) != 0


def _inspect_repository_file(
    repository_root: Path,
    relative: str,
    label: str,
) -> tuple[Path, Path, os.stat_result]:
    relative = _validate_snapshot_relative_path(relative, label)
    current = repository_root
    try:
        for index, part in enumerate(PurePosixPath(relative).parts):
            current = current / part
            inspected = os.lstat(current)
            _require(
                not _is_reparse_stat(inspected),
                f"{label} contains a symlink or reparse point: {part}",
            )
            if index + 1 < len(PurePosixPath(relative).parts):
                _require(
                    stat.S_ISDIR(inspected.st_mode),
                    f"{label} has a non-directory path component: {part}",
                )
    except OSError as exc:
        raise AssemblyError(f"{label} does not exist: {relative}") from exc
    _require(
        stat.S_ISREG(inspected.st_mode),
        f"{label} must resolve to a regular file",
    )
    resolved = current.resolve(strict=True)
    _require(
        _is_relative_to(resolved, repository_root),
        f"{label} resolves outside the repository",
    )
    return current, resolved, inspected


def _snapshot_repository_file(
    repository_root: Path,
    relative: str,
    label: str,
) -> FileSnapshot:
    lexical_path, resolved_target, before = _inspect_repository_file(
        repository_root,
        relative,
        label,
    )
    try:
        with lexical_path.open("rb") as stream:
            opened = os.fstat(stream.fileno())
            _require(
                stat.S_ISREG(opened.st_mode),
                f"{label} opened object is not a regular file",
            )
            data = stream.read()
    except OSError as exc:
        raise AssemblyError(f"{label} cannot be read: {relative}") from exc
    lexical_path_after, resolved_after, after = _inspect_repository_file(
        repository_root,
        relative,
        label,
    )
    _require(lexical_path_after == lexical_path, f"{label} lexical path changed")
    _require(
        resolved_after == resolved_target,
        f"{label} resolved target changed while snapshotting",
    )
    before_identity = (int(before.st_dev), int(before.st_ino))
    opened_identity = (int(opened.st_dev), int(opened.st_ino))
    after_identity = (int(after.st_dev), int(after.st_ino))
    _require(
        before_identity == opened_identity == after_identity,
        f"{label} physical file changed while snapshotting",
    )
    _require(
        int(opened.st_size) == len(data) == int(after.st_size),
        f"{label} size changed while snapshotting",
    )
    return FileSnapshot(
        relative_path=relative,
        lexical_path=lexical_path,
        resolved_target=resolved_target,
        data=data,
        sha256=_sha256_bytes(data),
        size=len(data),
        device=int(opened.st_dev),
        inode=int(opened.st_ino),
    )


def _repository_relative_argument(
    repository_root: Path,
    value: Path,
    label: str,
) -> str:
    candidate = value if value.is_absolute() else repository_root / value
    absolute = Path(os.path.abspath(candidate))
    try:
        relative = absolute.relative_to(repository_root).as_posix()
    except ValueError as exc:
        raise AssemblyError(f"{label} must stay inside the repository") from exc
    return _validate_snapshot_relative_path(relative, label)


def _authoritative_matrix_argument(value: Path) -> Path:
    candidate = value if value.is_absolute() else REPOSITORY_ROOT / value
    absolute = Path(os.path.abspath(candidate))
    _require(
        os.path.normcase(str(absolute))
        == os.path.normcase(str(AUTHORITATIVE_MATRIX_PATH)),
        "formal assembly requires the authoritative scope matrix",
    )
    return AUTHORITATIVE_MATRIX_PATH


def _load_json_bytes(payload: bytes, label: str) -> dict[str, Any]:
    try:
        return parse_strict_json_object(payload, label)
    except ReceiptContractError as exc:
        raise AssemblyError(str(exc)) from exc


def _load_snapshot_json(snapshot: FileSnapshot, label: str) -> dict[str, Any]:
    return _load_json_bytes(snapshot.data, label)


def _validate_matrix_field_declaration(
    value: Any,
    expected: frozenset[str],
    label: str,
) -> None:
    _require(
        isinstance(value, list)
        and all(type(item) is str for item in value)
        and len(value) == len(set(value))
        and frozenset(value) == expected,
        f"{label} differ",
    )


def _validate_build_identity_matrix_fields(node: Mapping[str, Any]) -> None:
    receipt_fields = node.get("receiptFields")
    receipt_identity = node.get("receiptIdentity")
    _require(
        isinstance(receipt_fields, list)
        and all(type(item) is str for item in receipt_fields)
        and len(receipt_fields) == len(set(receipt_fields))
        and type(receipt_identity) is str
        and receipt_identity == BUILD_IDENTITY_HASH_FIELD
        and receipt_identity not in receipt_fields
        and frozenset((*receipt_fields, receipt_identity))
        == _CONTRACT.BUILD_IDENTITY_FIELDS,
        "matrix build identity receipt fields differ",
    )
    declarations = (
        (
            "plannedIdentitySet",
            "fields",
            _CONTRACT.PLANNED_IDENTITY_SET_FIELDS,
            "matrix planned identity set fields",
        ),
        (
            "startupUartCompatibilitySet",
            "fields",
            _CONTRACT.STARTUP_UART_SET_FIELDS,
            "matrix startup UART set fields",
        ),
        (
            "testEvidenceIndex",
            "fields",
            _CONTRACT.TEST_EVIDENCE_INDEX_FIELDS,
            "matrix test evidence index fields",
        ),
        (
            "testEvidenceIndex",
            "entryFields",
            _CONTRACT.TEST_EVIDENCE_ENTRY_FIELDS,
            "matrix test evidence entry fields",
        ),
        (
            "artifactReceipt",
            "fields",
            _CONTRACT.BUILD_ARTIFACT_RECEIPT_FIELDS,
            "matrix build artifact receipt fields",
        ),
        (
            "postSealEvidenceBinding",
            "fields",
            _CONTRACT.POST_SEAL_EVIDENCE_BINDING_FIELDS,
            "matrix post-seal binding fields",
        ),
    )
    for object_field, field, expected, label in declarations:
        declaration = node.get(object_field)
        _require(
            isinstance(declaration, dict),
            f"{label} container is invalid",
        )
        _validate_matrix_field_declaration(
            declaration.get(field),
            expected,
            label,
        )


def _extract_decision20_binding(matrix: Mapping[str, Any]) -> dict[str, Any]:
    node: Any = matrix
    traversed: list[str] = []
    for field in DECISION20_BINDING_PATH[:-1]:
        traversed.append(field)
        _require(
            isinstance(node, dict) and field in node,
            "matrix lacks " + ".".join(traversed),
        )
        node = node[field]
    _require(isinstance(node, dict), "matrix build identity contract must be an object")
    _validate_build_identity_matrix_fields(node)
    _require(
        node.get("decision20IdentitySelectorFields")
        == list(DECISION20_IDENTITY_SELECTOR_FIELD_ORDER),
        "matrix Decision 20 identity selector fields differ",
    )
    binding_field = DECISION20_BINDING_PATH[-1]
    _require(
        binding_field in node and isinstance(node[binding_field], dict),
        "matrix Decision 20 approval binding must be an object",
    )
    return copy.deepcopy(node[binding_field])


def _validate_startup_uart_trace_tool_authority(
    matrix: Mapping[str, Any],
    builder_snapshot: FileSnapshot,
    contract_snapshot: FileSnapshot,
) -> Mapping[str, Any]:
    """Authorize exact replay source hashes before executing either source."""

    node: Any = matrix
    traversed: list[str] = []
    for field in STARTUP_UART_CONTRACT_PATH:
        traversed.append(field)
        _require(
            isinstance(node, dict) and field in node,
            "matrix lacks " + ".".join(traversed),
        )
        node = node[field]
    _require(
        isinstance(node, dict),
        "matrix startup UART compatibility contract must be an object",
    )
    _require(
        node.get("formalComparisonBindingStatus")
        == STARTUP_UART_FORMAL_BINDING_STATUS
        and node.get("formalComparisonBindingRule")
        == STARTUP_UART_FORMAL_BINDING_RULE,
        "matrix startup UART formal comparison binding differs",
    )
    declaration = node.get("hostOnlyTraceReceiptBuilder")
    _require(
        isinstance(declaration, dict),
        "matrix startup UART trace builder declaration is invalid",
    )
    _require(
        declaration.get("toolPath")
        == _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH
        and declaration.get("toolBinarySha256") == builder_snapshot.sha256,
        "matrix startup UART trace builder binary hash differs",
    )
    closure = node.get("formalReplayExecutionClosure")
    _require(
        isinstance(closure, dict),
        "matrix startup UART replay execution closure is invalid",
    )
    _require_exact_fields(
        closure,
        STARTUP_UART_EXECUTION_CLOSURE_FIELDS,
        "matrix startup UART replay execution closure",
    )
    _require(
        closure["loader"] == STARTUP_UART_EXECUTION_CLOSURE_LOADER
        and closure["trustedRuntimeBoundary"]
        == STARTUP_UART_EXECUTION_TRUSTED_RUNTIME_BOUNDARY
        and closure["authorizationOrder"]
        == STARTUP_UART_EXECUTION_AUTHORIZATION_ORDER,
        "matrix startup UART replay execution closure rule differs",
    )
    expected_dependencies = sorted(
        [
            {
                "path": builder_snapshot.relative_path,
                "sha256": builder_snapshot.sha256,
            },
            {
                "path": contract_snapshot.relative_path,
                "sha256": contract_snapshot.sha256,
            },
        ],
        key=lambda item: item["path"].encode("utf-8"),
    )
    dependencies = closure["dependencyPathsAndSha256"]
    _require(
        isinstance(dependencies, list)
        and all(isinstance(item, dict) for item in dependencies),
        "matrix startup UART replay dependency closure is invalid",
    )
    for index, dependency in enumerate(dependencies):
        _require_exact_fields(
            dependency,
            STARTUP_UART_EXECUTION_DEPENDENCY_FIELDS,
            f"matrix startup UART replay dependency[{index}]",
        )
    _require(
        dependencies == expected_dependencies
        and builder_snapshot.relative_path
        == _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH
        and contract_snapshot.relative_path == RECEIPT_CONTRACT_REPOSITORY_PATH,
        "matrix startup UART replay dependency closure differs",
    )
    return node


def _validate_bootstrap_execution_source_authority(
    matrix: Mapping[str, Any],
    snapshots: Mapping[str, FileSnapshot],
) -> None:
    """Bind the fixed repository sources snapshotted during bootstrap."""

    try:
        declaration = matrix["targetArchitecture"]["buildIdentityContract"][
            "hostOnlyEvidencePackageAssembler"
        ]
    except (KeyError, TypeError) as exc:
        raise AssemblyError(
            "matrix lacks formal bootstrap execution source authority"
        ) from exc
    _require(
        isinstance(declaration, dict),
        "matrix formal bootstrap execution source authority is invalid",
    )
    closure = declaration.get("formalBootstrapExecutionSourceClosure")
    _require(
        isinstance(closure, dict),
        "matrix formal bootstrap execution source closure is invalid",
    )
    _require_exact_fields(
        closure,
        STARTUP_UART_EXECUTION_CLOSURE_FIELDS,
        "matrix formal bootstrap execution source closure",
    )
    _require(
        closure["loader"] == FORMAL_BOOTSTRAP_EXECUTION_SOURCE_CLOSURE_LOADER
        and closure["trustedRuntimeBoundary"]
        == FORMAL_BOOTSTRAP_EXECUTION_SOURCE_TRUSTED_RUNTIME_BOUNDARY
        and closure["authorizationOrder"]
        == FORMAL_BOOTSTRAP_EXECUTION_SOURCE_AUTHORIZATION_ORDER,
        "matrix formal bootstrap execution source closure rule differs",
    )
    expected_dependencies = sorted(
        [
            {
                "path": relative_path,
                "sha256": _snapshot_for(
                    snapshots,
                    relative_path,
                    "formal bootstrap execution source dependency",
                ).sha256,
            }
            for relative_path in FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PATHS
        ],
        key=lambda item: item["path"].encode("utf-8"),
    )
    dependencies = closure["dependencyPathsAndSha256"]
    _require(
        isinstance(dependencies, list)
        and all(isinstance(item, dict) for item in dependencies),
        "matrix formal bootstrap execution source dependencies are invalid",
    )
    for index, dependency in enumerate(dependencies):
        _require_exact_fields(
            dependency,
            STARTUP_UART_EXECUTION_DEPENDENCY_FIELDS,
            f"matrix formal bootstrap execution source dependency[{index}]",
        )
    _require(
        dependencies == expected_dependencies,
        "matrix formal bootstrap execution source dependency closure differs",
    )


def _validate_startup_uart_trace_tool_metadata(
    authority: Mapping[str, Any],
    builder_snapshot: FileSnapshot,
    contract_module: types.ModuleType,
    builder_module: types.ModuleType,
) -> None:
    """Validate metadata only after source hashes have authorized execution."""

    declaration = authority["hostOnlyTraceReceiptBuilder"]
    expected_text = {
        "toolId": builder_module.TOOL_ID,
        "toolVersion": builder_module.TOOL_VERSION,
        "toolPath": builder_module.TOOL_REPOSITORY_PATH,
        "inputContract": builder_module.INPUT_CONTRACT,
    }
    for field, expected in expected_text.items():
        _require(
            declaration.get(field) == expected,
            f"matrix startup UART trace builder {field} differs",
        )
    _require(
        declaration.get("inputSchemaVersion")
        == builder_module.INPUT_SCHEMA_VERSION
        and declaration.get("reportSchemaVersion")
        == builder_module.REPORT_SCHEMA_VERSION,
        "matrix startup UART trace builder schema versions differ",
    )
    _require(
        builder_snapshot.relative_path
        == builder_module.TOOL_REPOSITORY_PATH
        and builder_snapshot.sha256
        == builder_module.MODULE_IMPORT_SOURCE_SHA256
        and declaration.get("toolBinarySha256") == builder_snapshot.sha256,
        "matrix startup UART trace builder binary hash differs",
    )
    _require(
        tuple(contract_module.UART_PORT_ORDER) == STARTUP_UART_PORT_ORDER
        and builder_module._CONTRACT is contract_module
        and builder_module.ReceiptContractError
        is contract_module.ReceiptContractError,
        "startup UART frozen builder did not retain its frozen contract",
    )


def _validate_machine_text(value: Any, label: str) -> str:
    text = _validate_text(value, label)
    _require(text == text.strip(), f"{label} must not have surrounding whitespace")
    _require(
        text.upper() not in ASYNC_UNRESOLVED_TOKENS,
        f"{label} is unresolved",
    )
    return text


def _validate_sorted_machine_text_array(
    value: Any,
    label: str,
) -> list[str]:
    _require(
        isinstance(value, list) and value,
        f"{label} must be a non-empty text array",
    )
    items = [
        _validate_machine_text(item, f"{label}[{index}]")
        for index, item in enumerate(value)
    ]
    _require(len(items) == len(set(items)), f"{label} repeats")
    _require(
        items == sorted(items, key=lambda item: item.encode("utf-8")),
        f"{label} is not sorted by UTF-8 bytes",
    )
    _require(
        not ({"N/A", "NONE"} & set(items)) or len(items) == 1,
        f"{label} explicit empty token must be the only item",
    )
    return items


def _validate_inventory_source_classes(value: Any) -> tuple[str, ...]:
    _require(
        isinstance(value, list) and len(value) > 0,
        "matrix inventory source classes must be a non-empty text array",
    )
    items = tuple(
        _validate_machine_text(
            item,
            f"matrix inventory source classes[{index}]",
        )
        for index, item in enumerate(value)
    )
    _require(
        len(items) == len(set(items)),
        "matrix inventory source classes repeat",
    )
    return items


def _validate_machine_inventory_sources(value: Any) -> tuple[str, ...]:
    _require(
        isinstance(value, list),
        "matrix machine inventory sources must be an array",
    )
    sources: list[str] = []
    for index, item in enumerate(value):
        relative = _validate_snapshot_relative_path(
            item,
            f"matrix machine inventory sources[{index}]",
        )
        _require(
            PurePosixPath(relative).suffix.lower() in ASYNC_SOURCE_SUFFIXES,
            f"matrix machine inventory sources[{index}] must name a C or assembly source file",
        )
        sources.append(relative)
    _require(
        sources == sorted(sources, key=lambda item: item.encode("utf-8")),
        "matrix machine inventory sources are not sorted by UTF-8 bytes",
    )
    _require(
        len(sources) == len(set(sources)),
        "matrix machine inventory sources repeat",
    )
    return tuple(sources)


def _validate_manifest_generator(
    value: Any,
    machine_inventory_sources: tuple[str, ...],
) -> tuple[str, str, str, str, str]:
    _require(isinstance(value, dict), "matrix manifest generator must be an object")
    _require_exact_fields(
        value,
        ASYNC_MANIFEST_GENERATOR_FIELDS,
        "matrix manifest generator",
    )
    status = _validate_machine_text(value["status"], "matrix manifest generator.status")
    _require(
        status in ASYNC_MANIFEST_GENERATOR_STATUSES,
        "matrix manifest generator status is unsupported",
    )
    path = _validate_machine_text(value["path"], "matrix manifest generator.path")
    generator_id = _validate_machine_text(value["id"], "matrix manifest generator.id")
    version = _validate_machine_text(value["version"], "matrix manifest generator.version")
    execution_source_sha256 = _validate_machine_text(
        value["executionSourceSha256"],
        "matrix manifest generator.executionSourceSha256",
    )
    if status in {"approved", "implemented_not_approved"}:
        _require(
            status != "approved" or len(machine_inventory_sources) > 0,
            "approved async manifest generator requires machine inventory sources",
        )
        _require(
            "N/A" not in {path, generator_id, version, execution_source_sha256},
            "implemented async manifest generator fields must not be N/A",
        )
        _require(
            len(execution_source_sha256) == 64
            and all(
                character in "0123456789abcdef"
                for character in execution_source_sha256
            ),
            "matrix manifest generator.executionSourceSha256 must be lower-case SHA-256",
        )
        path = _validate_snapshot_relative_path(
            path,
            "matrix manifest generator.path",
        )
    else:
        _require(
            len(machine_inventory_sources) == 0,
            "unapproved async manifest generator requires empty machine inventory sources",
        )
        _require(
            {path, generator_id, version, execution_source_sha256} == {"N/A"},
            "unapproved async manifest generator fields must be N/A",
        )
    return status, path, generator_id, version, execution_source_sha256


def _validate_provenance_verifier(
    value: Any,
) -> tuple[str, str, str, str, str]:
    _require(
        isinstance(value, dict),
        "matrix formal provenance verifier must be an object",
    )
    _require_exact_fields(
        value,
        ASYNC_MANIFEST_GENERATOR_FIELDS,
        "matrix formal provenance verifier",
    )
    status = _validate_machine_text(
        value["status"],
        "matrix formal provenance verifier.status",
    )
    _require(
        status in ASYNC_MANIFEST_GENERATOR_STATUSES,
        "matrix formal provenance verifier status is unsupported",
    )
    path = _validate_machine_text(
        value["path"],
        "matrix formal provenance verifier.path",
    )
    verifier_id = _validate_machine_text(
        value["id"],
        "matrix formal provenance verifier.id",
    )
    version = _validate_machine_text(
        value["version"],
        "matrix formal provenance verifier.version",
    )
    execution_source_sha256 = _validate_machine_text(
        value["executionSourceSha256"],
        "matrix formal provenance verifier.executionSourceSha256",
    )
    if status in {"approved", "implemented_not_approved"}:
        _require(
            path == ASYNC_PROVENANCE_VERIFIER_PATH
            and verifier_id == ASYNC_PROVENANCE_VERIFIER_ID
            and version == ASYNC_PROVENANCE_VERIFIER_VERSION,
            "implemented formal provenance verifier identity differs",
        )
        _require(
            len(execution_source_sha256) == 64
            and all(
                character in "0123456789abcdef"
                for character in execution_source_sha256
            ),
            "matrix formal provenance verifier.executionSourceSha256 must be lower-case SHA-256",
        )
        path = _validate_snapshot_relative_path(
            path,
            "matrix formal provenance verifier.path",
        )
    else:
        _require(
            {path, verifier_id, version, execution_source_sha256} == {"N/A"},
            "unimplemented formal provenance verifier fields must be N/A",
        )
    return status, path, verifier_id, version, execution_source_sha256


def _validate_async_manifest_state(contract: AsyncManifestContract) -> None:
    open_state = contract.manifest_status == ASYNC_MANIFEST_STATUS_NOT_GENERATED
    if open_state:
        state_is_consistent = (
            contract.manifest_generator_status
            in {
                "not_implemented_not_approved",
                "implemented_not_approved",
            }
            and contract.provenance_verifier_status
            in {
                "not_implemented_not_approved",
                "implemented_not_approved",
            }
            and not contract.machine_inventory_sources
            and not contract.approved_hook_inventory
        )
    else:
        state_is_consistent = (
            contract.manifest_generator_status == "approved"
            and (
                contract.manifest_status == ASYNC_MANIFEST_STATUS_SYNTHETIC_ONLY
                or contract.provenance_verifier_status == "approved"
            )
            and bool(contract.machine_inventory_sources)
            and bool(contract.approved_hook_inventory)
        )
    _require(
        state_is_consistent,
        "matrix async manifest status conflicts with generator and inventory state",
    )


def _validate_async_hook_fields(
    value: Mapping[str, Any],
    contract: AsyncManifestContract,
    label: str,
) -> tuple[str, str]:
    _require_exact_fields(
        value,
        ASYNC_APPROVED_HOOK_INVENTORY_FIELDS,
        label,
    )
    entry_symbol = _validate_machine_text(
        value["entry_symbol"],
        f"{label}.entry_symbol",
    )
    _require(
        entry_symbol != "N/A"
        and _CONTRACT.DEFINE_NAME_PATTERN.fullmatch(entry_symbol) is not None,
        f"{label}.entry_symbol must be a C identifier",
    )
    source_path = _validate_snapshot_relative_path(
        value["source_path"],
        f"{label}.source_path",
    )
    _require(
        PurePosixPath(source_path).suffix.lower() in ASYNC_SOURCE_SUFFIXES,
        f"{label}.source_path must name a C or assembly source file",
    )
    activation_kind = _validate_machine_text(
        value["activation_kind"],
        f"{label}.activation_kind",
    )
    _require(
        activation_kind in ASYNC_ACTIVATION_KINDS,
        f"{label}.activation_kind is unsupported",
    )
    activation_source_path = _validate_snapshot_relative_path(
        value["activation_source_path"],
        f"{label}.activation_source_path",
    )
    _require(
        PurePosixPath(activation_source_path).suffix.lower()
        in ASYNC_SOURCE_SUFFIXES,
        f"{label}.activation_source_path must name a C or assembly source file",
    )
    _require(
        source_path in contract.machine_inventory_sources
        and activation_source_path in contract.machine_inventory_sources,
        f"{label} source is outside machine inventory sources",
    )
    activation_owner_symbol = _validate_machine_text(
        value["activation_owner_symbol"],
        f"{label}.activation_owner_symbol",
    )
    _require(
        _CONTRACT.DEFINE_NAME_PATTERN.fullmatch(activation_owner_symbol)
        is not None,
        f"{label}.activation_owner_symbol must be a C identifier",
    )
    _require(
        type(value["activation_ordinal"]) is int
        and value["activation_ordinal"] >= 0,
        f"{label}.activation_ordinal must be a non-negative integer",
    )
    for field in (
        "peripheral_or_stream",
        "pre_early_action",
        "ordinary_action",
        "gated_action",
        "owner_generation_receipt",
        "trip_policy",
        "cube_mx_hook",
        *ASYNC_DETERMINED_TEXT_FIELDS,
    ):
        _validate_machine_text(value[field], f"{label}.{field}")
    execution_context = _validate_machine_text(
        value["execution_context"],
        f"{label}.execution_context",
    )
    _require(
        execution_context in contract.allowed_execution_contexts,
        f"{label}.execution_context is not allowed",
    )
    arrays = {
        field: _validate_sorted_machine_text_array(
            value[field],
            f"{label}.{field}",
        )
        for field in ASYNC_SORTED_TEXT_ARRAY_FIELDS
    }
    coverage_ids = arrays["coverage_ids"]
    _require(
        set(coverage_ids).issubset(contract.minimum_coverage_ids)
        and not ({"N/A", "NONE"} & set(coverage_ids)),
        f"{label}.coverage_ids contains an unknown coverage ID",
    )
    return entry_symbol, source_path


def _extract_async_manifest_contract(
    matrix: Mapping[str, Any],
) -> AsyncManifestContract:
    node: Any = matrix
    traversed: list[str] = []
    for field in ASYNC_DOMAIN_CONTRACT_PATH:
        traversed.append(field)
        _require(
            isinstance(node, dict) and field in node,
            "matrix lacks " + ".".join(traversed),
        )
        node = node[field]
    _require(isinstance(node, dict), "matrix async domain contract must be an object")
    manifest_fields = node.get("manifestFields")
    _require(
        isinstance(manifest_fields, list)
        and all(type(item) is str for item in manifest_fields)
        and len(manifest_fields) == len(set(manifest_fields))
        and frozenset(manifest_fields) == ASYNC_MANIFEST_ENTRY_FIELDS,
        "matrix async manifest fields differ",
    )
    envelope_contract = node.get("manifestEnvelope")
    _require(
        isinstance(envelope_contract, dict),
        "matrix async manifest envelope must be an object",
    )
    _require_exact_fields(
        envelope_contract,
        frozenset({"name", "fields", "canonicalization"}),
        "matrix async manifest envelope",
    )
    _require(
        envelope_contract["fields"]
        == list(ASYNC_MANIFEST_ENVELOPE_FIELD_ORDER),
        "matrix async manifest envelope fields differ",
    )
    _require(
        envelope_contract["name"] == ASYNC_MANIFEST_ENVELOPE_NAME,
        "matrix async manifest envelope name differs",
    )
    _require(
        envelope_contract["canonicalization"]
        == ASYNC_MANIFEST_ENVELOPE_CANONICALIZATION,
        "matrix async manifest envelope canonicalization differs",
    )
    _require(
        node.get("machineInventorySourceFields")
        == list(ASYNC_MACHINE_INVENTORY_SOURCE_FIELD_ORDER),
        "matrix machine inventory source fields differ",
    )
    _require(
        node.get("machineInventoryCanonicalization")
        == ASYNC_MACHINE_INVENTORY_CANONICALIZATION,
        "matrix machine inventory canonicalization differs",
    )
    inventory_source_classes = _validate_inventory_source_classes(
        node.get("inventorySourceClasses")
    )
    machine_inventory_sources = _validate_machine_inventory_sources(
        node.get("machineInventorySources")
    )
    (
        manifest_generator_status,
        manifest_generator_path,
        manifest_generator_id,
        manifest_generator_version,
        manifest_generator_execution_source_sha256,
    ) = _validate_manifest_generator(
        node.get("manifestGenerator"),
        machine_inventory_sources,
    )
    (
        provenance_verifier_status,
        provenance_verifier_path,
        provenance_verifier_id,
        provenance_verifier_version,
        provenance_verifier_execution_source_sha256,
    ) = _validate_provenance_verifier(
        node.get("formalProvenanceVerifier"),
    )
    manifest_status = _validate_machine_text(
        node.get("manifestStatus"),
        "matrix async manifest status",
    )
    _require(
        manifest_status in ASYNC_MANIFEST_STATUSES,
        "matrix async manifest status is unsupported",
    )
    inventory_fields = node.get("approvedHookInventoryFields")
    _require(
        isinstance(inventory_fields, list)
        and all(type(item) is str for item in inventory_fields)
        and len(inventory_fields) == len(set(inventory_fields))
        and frozenset(inventory_fields)
        == ASYNC_APPROVED_HOOK_INVENTORY_FIELDS,
        "matrix approved hook inventory fields differ",
    )
    allowed_contexts = tuple(
        _validate_sorted_machine_text_array(
            node.get("allowedExecutionContexts"),
            "matrix allowed execution contexts",
        )
    )
    minimum_coverage_ids = tuple(
        _validate_sorted_machine_text_array(
            node.get("minimumCoverageIds"),
            "matrix minimum coverage IDs",
        )
    )
    inventory = node.get("approvedHookInventory")
    _require(
        isinstance(inventory, list),
        "matrix approved hook inventory must be an array",
    )
    provisional = AsyncManifestContract(
        allowed_execution_contexts=allowed_contexts,
        approved_hook_inventory_fields=tuple(inventory_fields),
        approved_hook_inventory=(),
        minimum_coverage_ids=minimum_coverage_ids,
        inventory_source_classes=inventory_source_classes,
        machine_inventory_sources=machine_inventory_sources,
        manifest_generator_status=manifest_generator_status,
        manifest_generator_path=manifest_generator_path,
        manifest_generator_id=manifest_generator_id,
        manifest_generator_version=manifest_generator_version,
        manifest_generator_execution_source_sha256=(
            manifest_generator_execution_source_sha256
        ),
        provenance_verifier_status=provenance_verifier_status,
        provenance_verifier_path=provenance_verifier_path,
        provenance_verifier_id=provenance_verifier_id,
        provenance_verifier_version=provenance_verifier_version,
        provenance_verifier_execution_source_sha256=(
            provenance_verifier_execution_source_sha256
        ),
        manifest_status=manifest_status,
    )
    inventory_keys: list[tuple[str, str]] = []
    approved_inventory: list[dict[str, Any]] = []
    for index, item in enumerate(inventory):
        _require(
            isinstance(item, dict),
            f"matrix approved hook inventory[{index}] must be an object",
        )
        inventory_key = _validate_async_hook_fields(
            item,
            provisional,
            f"matrix approved hook inventory[{index}]",
        )
        _require(
            inventory_key[1] in machine_inventory_sources,
            f"matrix approved hook inventory[{index}] source is outside machine inventory sources",
        )
        inventory_keys.append(inventory_key)
        approved_inventory.append(copy.deepcopy(item))
    _require(
        inventory_keys == sorted(inventory_keys),
        "matrix approved hook inventory is not sorted",
    )
    _require(
        len({key[0] for key in inventory_keys}) == len(inventory_keys),
        "matrix approved hook inventory entry symbols repeat",
    )
    contract = provisional._replace(
        approved_hook_inventory=tuple(approved_inventory)
    )
    _validate_async_manifest_state(contract)
    return contract


def _require_async_manifest_authority_approved(
    contract: AsyncManifestContract,
    *,
    allow_synthetic_provenance: bool,
) -> None:
    _require(
        contract.manifest_generator_status == "approved",
        "matrix async manifest generator is not approved",
    )
    _require(
        len(contract.machine_inventory_sources) > 0,
        "matrix machine inventory sources are empty",
    )
    if contract.manifest_status == ASYNC_MANIFEST_STATUS_SYNTHETIC_ONLY:
        _require(
            allow_synthetic_provenance,
            "synthetic-only async provenance cannot be used for formal assembly",
        )
        return
    _require(
        contract.manifest_status == ASYNC_MANIFEST_STATUS_FORMAL_APPROVED,
        "matrix async manifest is not formally approved",
    )
    _require(
        contract.provenance_verifier_status == "approved",
        "matrix formal provenance verifier is not approved",
    )


def _validate_staging_manifest(manifest: Mapping[str, Any]) -> None:
    _require(isinstance(manifest, dict), "staging manifest must be an object")
    _require_exact_fields(manifest, STAGING_MANIFEST_FIELDS, "staging manifest")
    _require(
        type(manifest["schema_version"]) is int
        and manifest["schema_version"] == STAGING_MANIFEST_SCHEMA_VERSION,
        "staging manifest schema_version must be 4",
    )
    packages = manifest["packages"]
    _require(
        isinstance(packages, list) and len(packages) > 0,
        "staging packages must be a non-empty array",
    )
    build_paths: list[str] = []
    configuration_by_evidence_id: dict[str, tuple[str, str]] = {}
    configuration_path_owners: dict[str, str] = {}
    for package_index, package in enumerate(packages):
        _require(
            isinstance(package, dict),
            f"staging package[{package_index}] must be an object",
        )
        _require_exact_fields(
            package,
            STAGING_PACKAGE_FIELDS,
            f"staging package[{package_index}]",
        )
        build_path = _validate_snapshot_relative_path(
            package["build_receipt_path"],
            f"staging package[{package_index}].build_receipt_path",
        )
        build_paths.append(build_path)
        _validate_snapshot_relative_path(
            package["build_capture_report_path"],
            f"staging package[{package_index}].build_capture_report_path",
        )
        uart_binding = package["startup_uart_trace_binding"]
        _require(
            isinstance(uart_binding, dict),
            f"staging package[{package_index}].startup_uart_trace_binding "
            "must be an object",
        )
        _require_exact_fields(
            uart_binding,
            STAGING_UART_TRACE_BINDING_FIELDS,
            f"staging package[{package_index}].startup_uart_trace_binding",
        )
        binding_evidence_id = _validate_text(
            uart_binding["evidence_id"],
            f"staging package[{package_index}].startup_uart_trace_binding."
            "evidence_id",
        )
        required_uart_artifact_paths = [
            _validate_snapshot_relative_path(
                uart_binding["test_configuration_path"],
                f"staging package[{package_index}].startup_uart_trace_binding."
                "test_configuration_path",
            )
        ]
        for reference_path_field in (
            "reference_build_receipt_path",
            "reference_build_capture_report_path",
            "reference_firmware_artifact_path",
        ):
            required_uart_artifact_paths.append(
                _validate_snapshot_relative_path(
                    uart_binding[reference_path_field],
                    f"staging package[{package_index}]."
                    "startup_uart_trace_binding."
                    f"{reference_path_field}",
                )
            )
        for path_map_field in (
            "trace_pair_paths",
            "comparison_report_paths",
        ):
            path_map = uart_binding[path_map_field]
            _require(
                isinstance(path_map, dict),
                f"staging package[{package_index}].startup_uart_trace_binding."
                f"{path_map_field} must be an object",
            )
            _require(
                frozenset(path_map) == frozenset(STARTUP_UART_PORT_ORDER),
                f"staging package[{package_index}] UART trace path coverage differs",
            )
            for port in STARTUP_UART_PORT_ORDER:
                required_uart_artifact_paths.append(
                    _validate_snapshot_relative_path(
                        path_map[port],
                        f"staging package[{package_index}]."
                        f"startup_uart_trace_binding.{path_map_field}.{port}",
                    )
                )
        _require(
            len(required_uart_artifact_paths)
            == len(set(required_uart_artifact_paths)),
            f"staging package[{package_index}] UART trace binding paths repeat",
        )
        entries = package["evidence_entries"]
        _require(
            isinstance(entries, list) and len(entries) > 0,
            f"staging package[{package_index}] evidence entries must be non-empty",
        )
        evidence_ids: list[str] = []
        for entry_index, entry in enumerate(entries):
            _require(
                isinstance(entry, dict),
                f"staging evidence[{entry_index}] must be an object",
            )
            _require_exact_fields(
                entry,
                STAGING_EVIDENCE_ENTRY_FIELDS,
                f"staging evidence[{entry_index}]",
            )
            evidence_id = _validate_text(
                entry["evidence_id"],
                f"staging evidence[{entry_index}].evidence_id",
            )
            evidence_ids.append(evidence_id)
            for field in ("batch", "gate", "evidence_kind"):
                _validate_text(
                    entry[field],
                    f"staging evidence[{entry_index}].{field}",
                )
            _require(
                type(entry["result"]) is str
                and entry["result"] in EVIDENCE_RESULTS,
                f"staging evidence[{entry_index}] result is invalid",
            )
            configuration_path = _validate_snapshot_relative_path(
                entry["test_configuration_path"],
                f"staging evidence[{entry_index}].test_configuration_path",
            )
            configuration_hash = _CONTRACT._validate_sha256(
                entry["test_configuration_hash"],
                f"staging evidence[{entry_index}].test_configuration_hash",
            )
            expected_configuration = configuration_by_evidence_id.get(
                evidence_id
            )
            if expected_configuration is None:
                configuration_by_evidence_id[evidence_id] = (
                    configuration_path,
                    configuration_hash,
                )
            else:
                _require(
                    expected_configuration
                    == (configuration_path, configuration_hash),
                    f"staging evidence {evidence_id} configuration binding "
                    "differs across packages",
                )
            path_owner = configuration_path_owners.get(configuration_path)
            _require(
                path_owner is None or path_owner == evidence_id,
                "staging test configuration path is reused by another "
                "evidence ID",
            )
            configuration_path_owners[configuration_path] = evidence_id
            artifact_paths = entry["artifact_paths"]
            _require(
                isinstance(artifact_paths, list),
                f"staging evidence[{entry_index}] artifact_paths must be an array",
            )
            if entry["result"] == "passed":
                _require(
                    len(artifact_paths) > 0,
                    f"staging evidence[{entry_index}] passed result needs an artifact",
                )
            validated_artifact_paths = [
                _validate_snapshot_relative_path(
                    artifact_path,
                    f"staging evidence[{entry_index}].artifact_paths[{artifact_index}]",
                )
                for artifact_index, artifact_path in enumerate(artifact_paths)
            ]
            _require(
                len(validated_artifact_paths)
                == len(set(validated_artifact_paths)),
                f"staging evidence[{entry_index}] artifact paths repeat",
            )
            _require(
                validated_artifact_paths.count(configuration_path) == 1,
                f"staging evidence[{entry_index}] test configuration must be "
                "indexed exactly once",
            )
            if entry["result"] == "passed":
                _require(
                    any(
                        artifact_path != configuration_path
                        for artifact_path in validated_artifact_paths
                    ),
                    f"staging evidence[{entry_index}] passed result needs a "
                    "non-configuration artifact",
                )
            _require(
                isinstance(entry["requirements"], list),
                f"staging evidence[{entry_index}].requirements must be an array",
            )
        _require(
            len(evidence_ids) == len(set(evidence_ids)),
            f"staging package[{package_index}] evidence IDs repeat",
        )
        binding_entries = [
            entry
            for entry in entries
            if entry["evidence_id"] == binding_evidence_id
        ]
        _require(
            len(binding_entries) == 1,
            f"staging package[{package_index}] UART trace evidence ID is absent",
        )
        binding_entry = binding_entries[0]
        _require(
            binding_entry["evidence_kind"]
            == STARTUP_UART_TRACE_EVIDENCE_KIND,
            f"staging package[{package_index}] UART trace evidence kind differs",
        )
        _require(
            binding_entry["result"] in {"passed", "failed"},
            f"staging package[{package_index}] UART trace evidence result "
            "must be passed or failed",
        )
        _require(
            uart_binding["test_configuration_path"]
            == binding_entry["test_configuration_path"],
            f"staging package[{package_index}] UART trace test configuration "
            "path differs from the evidence entry",
        )
        indexed_artifact_paths = binding_entry["artifact_paths"]
        required_uart_artifact_set = set(required_uart_artifact_paths)
        _require(
            len(indexed_artifact_paths) == STARTUP_UART_REQUIRED_ARTIFACT_COUNT
            and len(set(indexed_artifact_paths))
            == STARTUP_UART_REQUIRED_ARTIFACT_COUNT
            and set(indexed_artifact_paths) == required_uart_artifact_set,
            f"staging package[{package_index}] UART trace artifacts must be "
            "the exact twelve-file configuration/reference/trace/report set",
        )
        artifact_paths = package["artifact_paths"]
        _require(
            isinstance(artifact_paths, dict),
            f"staging package[{package_index}].artifact_paths must be an object",
        )
        _require_exact_fields(
            artifact_paths,
            STAGING_ARTIFACT_PATH_FIELDS,
            f"staging package[{package_index}].artifact_paths",
        )
        for field in ("elf", "map", "build_log", "async_manifest"):
            _validate_snapshot_relative_path(
                artifact_paths[field],
                f"staging package[{package_index}].artifact_paths.{field}",
            )
        for field in ("hex", "bin"):
            if artifact_paths[field] == "N/A":
                continue
            _validate_snapshot_relative_path(
                artifact_paths[field],
                f"staging package[{package_index}].artifact_paths.{field}",
            )
        async_objects = package["async_object_paths"]
        _require(
            isinstance(async_objects, list),
            f"staging package[{package_index}].async_object_paths must be an array",
        )
        object_keys: list[str] = []
        object_artifacts: list[str] = []
        for object_index, object_record in enumerate(async_objects):
            _require(
                isinstance(object_record, dict),
                f"staging package[{package_index}].async_object_paths[{object_index}] must be an object",
            )
            _require_exact_fields(
                object_record,
                STAGING_ASYNC_OBJECT_PATH_FIELDS,
                f"staging package[{package_index}].async_object_paths[{object_index}]",
            )
            object_keys.append(
                _validate_logical_object_path(
                    object_record["logical_object_path"],
                    f"staging package[{package_index}].async_object_paths[{object_index}].logical_object_path",
                )
            )
            object_artifacts.append(
                _validate_snapshot_relative_path(
                    object_record["artifact_path"],
                    f"staging package[{package_index}].async_object_paths[{object_index}].artifact_path",
                )
            )
        _require(
            object_keys == sorted(object_keys, key=lambda item: item.encode("utf-8"))
            and len(object_keys) == len(set(object_keys)),
            f"staging package[{package_index}] async object paths are not uniquely sorted",
        )
        _require(
            len(object_artifacts) == len(set(object_artifacts)),
            f"staging package[{package_index}] async object artifacts repeat",
        )
    _require(
        len(build_paths) == len(set(build_paths)),
        "staging build receipt paths repeat",
    )


def _manifest_file_owners(
    manifest: Mapping[str, Any],
) -> list[tuple[str, str]]:
    owners: list[tuple[str, str]] = []
    configuration_owners: dict[str, str] = {}
    for package_index, package in enumerate(manifest["packages"]):
        owners.append(
            (
                package["build_receipt_path"],
                f"package[{package_index}].build_receipt",
            )
        )
        owners.append(
            (
                package["build_capture_report_path"],
                f"package[{package_index}].build_capture_report",
            )
        )
        for entry_index, entry in enumerate(package["evidence_entries"]):
            configuration_path = entry["test_configuration_path"]
            configuration_owners.setdefault(
                configuration_path,
                (
                    f"shared_test_configuration[{entry['evidence_id']}]"
                ),
            )
            for artifact_index, value in enumerate(entry["artifact_paths"]):
                if value == configuration_path:
                    continue
                owners.append(
                    (
                        value,
                        (
                            f"package[{package_index}].evidence[{entry_index}]."
                            f"artifact[{artifact_index}]"
                        ),
                    )
                )
        for field, value in package["artifact_paths"].items():
            if field in {"hex", "bin"} and value == "N/A":
                continue
            owners.append(
                (
                    value,
                    f"package[{package_index}].artifact.{field}",
                )
            )
        for object_index, object_record in enumerate(
            package["async_object_paths"]
        ):
            owners.append(
                (
                    object_record["artifact_path"],
                    f"package[{package_index}].async_object[{object_index}]",
                )
            )
    owners.extend(
        (path, configuration_owners[path])
        for path in sorted(configuration_owners, key=lambda item: item.encode("utf-8"))
    )
    return owners


def _physical_key(snapshot: FileSnapshot) -> tuple[Any, ...]:
    if snapshot.inode != 0:
        return ("inode", snapshot.device, snapshot.inode)
    return ("target", os.path.normcase(str(snapshot.resolved_target)))


def _snapshot_owned_files(
    repository_root: Path,
    owners: Sequence[tuple[str, str]],
    initial: Sequence[tuple[FileSnapshot, str]] = (),
) -> dict[str, FileSnapshot]:
    snapshots: dict[str, FileSnapshot] = {}
    lexical_owners: dict[str, str] = {}
    physical_owners: dict[tuple[Any, ...], str] = {}
    for snapshot, owner in initial:
        _require(
            snapshot.relative_path not in lexical_owners,
            f"physical path reused across roles: "
            f"{lexical_owners.get(snapshot.relative_path)} and {owner}",
        )
        physical = _physical_key(snapshot)
        _require(
            physical not in physical_owners,
            f"physical file reused across roles: "
            f"{physical_owners.get(physical)} and {owner}",
        )
        snapshots[snapshot.relative_path] = snapshot
        lexical_owners[snapshot.relative_path] = owner
        physical_owners[physical] = owner
    for raw_relative, owner in owners:
        relative = _validate_snapshot_relative_path(raw_relative, owner)
        _require(
            relative not in lexical_owners,
            f"physical path reused across roles: {lexical_owners.get(relative)} and {owner}",
        )
        snapshot = _snapshot_repository_file(repository_root, relative, owner)
        physical = _physical_key(snapshot)
        _require(
            physical not in physical_owners,
            f"physical file reused across roles: {physical_owners.get(physical)} and {owner}",
        )
        snapshots[relative] = snapshot
        lexical_owners[relative] = owner
        physical_owners[physical] = owner
    return snapshots


def _snapshot_async_authority_files(
    repository_root: Path,
    contract: AsyncManifestContract,
    snapshots: dict[str, FileSnapshot],
    *,
    allow_synthetic_provenance: bool,
) -> None:
    _require_async_manifest_authority_approved(
        contract,
        allow_synthetic_provenance=allow_synthetic_provenance,
    )
    physical_owners = {
        _physical_key(snapshot): relative
        for relative, snapshot in snapshots.items()
    }
    authorities: tuple[tuple[str, str], ...] = (
        (contract.manifest_generator_path, "async manifest generator"),
        *(
            (relative, f"async machine inventory source {relative}")
            for relative in contract.machine_inventory_sources
        ),
    )
    if contract.manifest_status == ASYNC_MANIFEST_STATUS_FORMAL_APPROVED:
        authorities = (
            *authorities,
            (
                contract.provenance_verifier_path,
                "async ARM provenance verifier",
            ),
        )
    for relative, label in authorities:
        _require(
            relative not in snapshots,
            f"{label} reuses a staged role",
        )
        snapshot = _snapshot_repository_file(repository_root, relative, label)
        _require(snapshot.size > 0, f"{label} is empty")
        physical = _physical_key(snapshot)
        _require(
            physical not in physical_owners,
            f"{label} aliases another bound path",
        )
        snapshots[relative] = snapshot
        physical_owners[physical] = relative
    _validate_async_execution_source_authorities(contract, snapshots)


def _validate_async_execution_source_authorities(
    contract: AsyncManifestContract,
    snapshots: Mapping[str, FileSnapshot],
) -> None:
    generator_snapshot = _snapshot_for(
        snapshots,
        contract.manifest_generator_path,
        "async manifest generator",
    )
    _require(
        generator_snapshot.sha256
        == contract.manifest_generator_execution_source_sha256,
        "async manifest generator execution source differs from matrix authority",
    )
    if contract.manifest_status != ASYNC_MANIFEST_STATUS_FORMAL_APPROVED:
        return
    verifier_snapshot = _snapshot_for(
        snapshots,
        contract.provenance_verifier_path,
        "async ARM provenance verifier",
    )
    _require(
        verifier_snapshot.sha256
        == contract.provenance_verifier_execution_source_sha256,
        "async ARM provenance verifier execution source differs from matrix authority",
    )


def _execute_authorized_formal_async_module(
    contract: AsyncManifestContract,
    snapshots: Mapping[str, FileSnapshot],
    role: str,
    instance: str,
) -> types.ModuleType:
    """Execute one frozen async tool only after both source authorities pass."""

    _require_async_manifest_authority_approved(
        contract,
        allow_synthetic_provenance=False,
    )
    _validate_async_execution_source_authorities(contract, snapshots)
    if role == "manifest_generator":
        relative_path = contract.manifest_generator_path
        label = "async manifest generator"
    elif role == "provenance_verifier":
        relative_path = contract.provenance_verifier_path
        label = "async ARM provenance verifier"
    else:
        raise AssemblyError("unsupported formal async execution role")
    return _execute_python_snapshot(
        _snapshot_for(snapshots, relative_path, label),
        label,
        instance,
    )


def _machine_inventory_input_records(
    contract: AsyncManifestContract,
    snapshots: Mapping[str, FileSnapshot],
) -> list[dict[str, Any]]:
    return [
        {
            "path": relative,
            "sha256": _snapshot_for(
                snapshots,
                relative,
                f"async machine inventory source {relative}",
            ).sha256,
            "size_bytes": _snapshot_for(
                snapshots,
                relative,
                f"async machine inventory source {relative}",
            ).size,
        }
        for relative in contract.machine_inventory_sources
    ]


def _machine_inventory_input_hash(
    contract: AsyncManifestContract,
    snapshots: Mapping[str, FileSnapshot],
) -> str:
    records = _machine_inventory_input_records(contract, snapshots)
    for index, record in enumerate(records):
        _require_exact_fields(
            record,
            frozenset(ASYNC_MACHINE_INVENTORY_SOURCE_FIELD_ORDER),
            f"async machine inventory input[{index}]",
        )
    return _sha256_bytes(canonical_json_bytes(records))


def _snapshot_async_source_files(
    repository_root: Path,
    manifest: Mapping[str, Any],
    snapshots: dict[str, FileSnapshot],
    contract: AsyncManifestContract,
) -> None:
    source_paths: set[str] = set()
    for package_index, package in enumerate(manifest["packages"]):
        async_snapshot = _snapshot_for(
            snapshots,
            package["artifact_paths"]["async_manifest"],
            f"staging package[{package_index}].artifact_paths.async_manifest",
        )
        async_manifest = _load_snapshot_json(
            async_snapshot,
            f"async manifest[{package_index}] JSON",
        )
        entries = async_manifest.get("entries")
        _require(
            isinstance(entries, list),
            f"async manifest[{package_index}] entries must be an array",
        )
        for entry_index, entry in enumerate(entries):
            _require(
                isinstance(entry, dict) and "source_path" in entry,
                f"async manifest[{package_index}] entry[{entry_index}] lacks source_path",
            )
            for field in ("source_path", "activation_source_path"):
                _require(
                    field in entry,
                    f"async manifest[{package_index}] entry[{entry_index}] lacks {field}",
                )
                source_path = _validate_snapshot_relative_path(
                    entry[field],
                    (
                        f"async manifest[{package_index}] "
                        f"entry[{entry_index}].{field}"
                    ),
                )
                _require(
                    source_path in contract.machine_inventory_sources,
                    f"async manifest[{package_index}] entry[{entry_index}] {field} is outside machine inventory sources",
                )
                source_paths.add(source_path)
    for relative in sorted(source_paths, key=lambda item: item.encode("utf-8")):
        snapshot = _snapshot_for(
            snapshots,
            relative,
            f"async source file {relative}",
        )
        _require(snapshot.size > 0, f"async source file {relative} is empty")


def _snapshot_for(
    snapshots: Mapping[str, FileSnapshot],
    value: Any,
    label: str,
) -> FileSnapshot:
    relative = _validate_snapshot_relative_path(value, label)
    _require(relative in snapshots, f"{label} is absent from the frozen snapshot")
    return snapshots[relative]


def _verify_snapshots_unchanged(
    repository_root: Path,
    snapshots: Mapping[str, FileSnapshot],
) -> None:
    for relative in sorted(snapshots, key=lambda item: item.encode("utf-8")):
        expected = snapshots[relative]
        current = _snapshot_repository_file(
            repository_root,
            relative,
            f"post-seal file {relative}",
        )
        unchanged = (
            current.resolved_target == expected.resolved_target
            and current.size == expected.size
            and current.sha256 == expected.sha256
            and _physical_key(current) == _physical_key(expected)
        )
        _require(
            unchanged,
            f"staging file changed after receipt seal: {relative}",
        )


def _build_evidence_entries(
    staging_entries: Sequence[Mapping[str, Any]],
    snapshots: Mapping[str, FileSnapshot],
) -> list[dict[str, Any]]:
    entries: list[dict[str, Any]] = []
    for entry_index, entry in enumerate(staging_entries):
        configuration_relative = _validate_snapshot_relative_path(
            entry["test_configuration_path"],
            f"staging evidence[{entry_index}].test_configuration_path",
        )
        configuration_snapshot = _snapshot_for(
            snapshots,
            configuration_relative,
            f"staging evidence[{entry_index}].test_configuration_path",
        )
        _require(
            configuration_snapshot.size > 0,
            f"staging evidence[{entry_index}] test configuration is empty",
        )
        _require(
            configuration_snapshot.sha256
            == entry["test_configuration_hash"],
            f"staging evidence[{entry_index}] test configuration artifact "
            "hash differs",
        )
        artifact_bindings: list[dict[str, str]] = []
        for artifact_index, value in enumerate(entry["artifact_paths"]):
            relative = _validate_snapshot_relative_path(
                value,
                f"staging evidence[{entry_index}].artifact_paths[{artifact_index}]",
            )
            snapshot = _snapshot_for(
                snapshots,
                relative,
                f"staging evidence[{entry_index}].artifact_paths[{artifact_index}]",
            )
            if entry["result"] == "passed":
                _require(
                    snapshot.size > 0,
                    f"staging evidence[{entry_index}] passed artifact is empty",
                )
            artifact_bindings.append(
                {"path": relative, "sha256": snapshot.sha256}
            )
        artifact_bindings.sort(
            key=lambda item: item["path"].encode("utf-8")
        )
        configuration_artifacts = [
            item
            for item in artifact_bindings
            if item["path"] == configuration_relative
        ]
        _require(
            configuration_artifacts
            == [
                {
                    "path": configuration_relative,
                    "sha256": configuration_snapshot.sha256,
                }
            ],
            f"staging evidence[{entry_index}] test configuration artifact "
            "binding differs",
        )
        entries.append(
            {
                "evidence_id": entry["evidence_id"],
                "batch": entry["batch"],
                "gate": entry["gate"],
                "evidence_kind": entry["evidence_kind"],
                "result": entry["result"],
                "artifact_paths_and_sha256": artifact_bindings,
                "requirements": sorted(
                    copy.deepcopy(entry["requirements"]),
                    key=lambda item: str(item).encode("utf-8"),
                ),
                "test_configuration_path": configuration_relative,
                "test_configuration_hash": entry["test_configuration_hash"],
            }
        )
    return entries


def _validate_startup_uart_trace_binding(
    package: Mapping[str, Any],
    build_snapshot: FileSnapshot,
    build_receipt: Mapping[str, Any],
    snapshots: Mapping[str, FileSnapshot],
    uart_receipt_contract: types.ModuleType,
    uart_trace_builder: types.ModuleType,
    capture_validators: Mapping[str, types.ModuleType],
) -> list[dict[str, Any]]:
    """Validate one reference image and replay four frozen trace pairs."""

    binding = package["startup_uart_trace_binding"]
    evidence_id = binding["evidence_id"]
    matching_entries = [
        entry
        for entry in package["evidence_entries"]
        if entry["evidence_id"] == evidence_id
    ]
    _require(
        len(matching_entries) == 1,
        "startup UART trace evidence ID is absent",
    )
    evidence_entry = matching_entries[0]
    _require(
        binding["test_configuration_path"]
        == evidence_entry["test_configuration_path"],
        "startup UART test configuration path differs from evidence entry",
    )
    configuration_snapshot = _snapshot_for(
        snapshots,
        binding["test_configuration_path"],
        "startup_uart_trace_binding.test_configuration_path",
    )
    _require(
        configuration_snapshot.size > 0,
        "startup UART test configuration artifact is empty",
    )
    _require(
        configuration_snapshot.sha256
        == evidence_entry["test_configuration_hash"],
        "startup UART test configuration artifact hash differs",
    )

    reference_build_snapshot = _snapshot_for(
        snapshots,
        binding["reference_build_receipt_path"],
        "startup_uart_trace_binding.reference_build_receipt_path",
    )
    reference_build_receipt = _load_snapshot_json(
        reference_build_snapshot,
        "startup UART reference build receipt",
    )
    uart_receipt_contract.validate_build_identity_receipt(
        reference_build_receipt
    )
    _require(
        uart_receipt_contract._build_identity_tuple(reference_build_receipt)
        == uart_receipt_contract._build_identity_tuple(build_receipt),
        "startup UART reference build axis differs from candidate",
    )
    _require(
        reference_build_receipt["init2_branch"]
        == build_receipt["init2_branch"],
        "startup UART reference Init2 branch differs from candidate",
    )

    reference_capture_snapshot = _snapshot_for(
        snapshots,
        binding["reference_build_capture_report_path"],
        "startup_uart_trace_binding.reference_build_capture_report_path",
    )
    reference_capture_report = _load_snapshot_json(
        reference_capture_snapshot,
        "startup UART reference build capture report",
    )
    (
        reference_capture_report_hash,
        reference_capture_artifacts,
        _reference_capture_compiled_objects,
    ) = _validate_capture_report(
        reference_capture_report,
        reference_build_receipt,
        capture_validators,
    )
    reference_firmware_snapshot = _snapshot_for(
        snapshots,
        binding["reference_firmware_artifact_path"],
        "startup_uart_trace_binding.reference_firmware_artifact_path",
    )
    reference_firmware_role = PurePosixPath(
        reference_firmware_snapshot.relative_path
    ).suffix.lower().lstrip(".")
    _require(
        reference_firmware_role in REFERENCE_FIRMWARE_ARTIFACT_ROLES,
        "startup UART reference firmware artifact type is unsupported",
    )
    _require(
        reference_firmware_role in reference_capture_artifacts,
        "startup UART reference firmware artifact is absent from capture report",
    )
    _validate_firmware_artifact(
        reference_firmware_role,
        reference_firmware_snapshot,
        reference_capture_artifacts[reference_firmware_role],
    )

    receipts: list[dict[str, Any]] = []
    reports: list[dict[str, Any]] = []
    for port in uart_receipt_contract.UART_PORT_ORDER:
        trace_snapshot = _snapshot_for(
            snapshots,
            binding["trace_pair_paths"][port],
            f"startup_uart_trace_binding.trace_pair_paths.{port}",
        )
        report_snapshot = _snapshot_for(
            snapshots,
            binding["comparison_report_paths"][port],
            f"startup_uart_trace_binding.comparison_report_paths.{port}",
        )
        observed_report = _load_snapshot_json(
            report_snapshot,
            f"startup UART comparison report.{port}",
        )
        try:
            expected_receipt, expected_report = (
                uart_trace_builder.build_trace_comparison_from_payloads(
                    trace_snapshot.data,
                    build_snapshot.data,
                    reference_build_snapshot.data,
                )
            )
        except (
            uart_trace_builder.StartupUartTraceError,
            uart_trace_builder.ReceiptContractError,
            uart_receipt_contract.ReceiptContractError,
        ) as exc:
            raise AssemblyError(str(exc)) from exc
        _require(
            expected_report["port"] == port,
            f"startup UART trace path for {port} contains another port",
        )
        _require(
            observed_report == expected_report,
            f"startup UART comparison report for {port} differs from "
            "deterministic replay",
        )
        expected_report_payload = (
            uart_trace_builder._canonical_json_bytes(expected_report) + b"\n"
        )
        _require(
            report_snapshot.data == expected_report_payload,
            f"startup UART comparison report for {port} is not the canonical "
            "single-output publication",
        )
        _require(
            expected_report["test_configuration_hash"]
            == evidence_entry["test_configuration_hash"],
            f"startup UART test configuration hash for {port} differs",
        )
        _require(
            expected_report["reference_build_receipt_input_sha256"]
            == reference_build_snapshot.sha256
            and expected_report["reference_build_identity_receipt_hash"]
            == reference_build_receipt[BUILD_IDENTITY_HASH_FIELD]
            and expected_report["reference_build_capture_report_hash"]
            == reference_capture_report_hash
            and expected_report["reference_firmware_artifact_sha256"]
            == reference_firmware_snapshot.sha256,
            f"startup UART reference provenance for {port} differs",
        )
        _require(
            expected_report["startup_uart_compatibility_receipt"]
            == expected_receipt,
            f"startup UART embedded receipt for {port} differs",
        )
        receipts.append(expected_receipt)
        reports.append(expected_report)

    expected_result = (
        "passed"
        if all(report["pass_status"] == "PASS" for report in reports)
        else "failed"
    )
    _require(
        evidence_entry["result"] == expected_result,
        "startup UART trace evidence result differs from four-port reports",
    )
    for receipt in receipts:
        uart_receipt_contract.validate_startup_uart_receipt(
            receipt,
            build_receipt,
        )
    return receipts


_SELF_TEST_CAPTURE_MODULES: dict[str, Any] = {}


def _load_capture_module_for_self_test(build_system: str) -> types.ModuleType:
    """Load a capture validator only for synthetic host-side fixture creation."""

    if build_system in _SELF_TEST_CAPTURE_MODULES:
        return _SELF_TEST_CAPTURE_MODULES[build_system]
    _require(
        build_system in CAPTURE_VALIDATOR_REPOSITORY_PATHS,
        "capture report build system is unsupported",
    )
    relative_path = CAPTURE_VALIDATOR_REPOSITORY_PATHS[build_system]
    module, _payload, _sha256 = _load_frozen_local_module(
        REPOSITORY_ROOT / PurePosixPath(relative_path),
        f"a0_capture_validator_{build_system.lower().replace('-', '_')}",
        {"_A0_INJECTED_RECEIPT_CONTRACT": _CONTRACT},
        source_payload=CAPTURE_VALIDATOR_SOURCE_PAYLOADS[build_system],
    )
    _SELF_TEST_CAPTURE_MODULES[build_system] = module
    return module


def _execute_python_snapshot(
    snapshot: FileSnapshot,
    label: str,
    instance: str,
    *,
    injected_globals: Mapping[str, Any] | None = None,
) -> types.ModuleType:
    try:
        source = snapshot.data.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise AssemblyError(f"{label} is not strict UTF-8") from exc
    module_name = (
        "_a0_snapshot_"
        + instance
        + "_"
        + snapshot.sha256[:16]
    )
    module = types.ModuleType(module_name)
    module.__file__ = str(snapshot.lexical_path)
    module.__package__ = ""
    if injected_globals is not None:
        module.__dict__.update(injected_globals)
    try:
        code = compile(
            source,
            snapshot.relative_path,
            "exec",
            dont_inherit=True,
            optimize=0,
        )
        sys.modules[module_name] = module
        exec(code, module.__dict__)
    except Exception as exc:
        raise AssemblyError(f"cannot execute {label}: {exc}") from exc
    finally:
        sys.modules.pop(module_name, None)
    return module


def _load_frozen_uart_trace_builder(
    builder_snapshot: FileSnapshot,
    contract_snapshot: FileSnapshot,
) -> tuple[types.ModuleType, types.ModuleType]:
    """Load the UART replay implementation and its contract from snapshots."""

    contract_module = _execute_python_snapshot(
        contract_snapshot,
        "startup UART receipt contract snapshot",
        "startup_uart_receipt_contract",
    )
    builder_module = _execute_python_snapshot(
        builder_snapshot,
        "startup UART trace builder snapshot",
        "startup_uart_trace_builder",
        injected_globals={
            "_A0_INJECTED_RECEIPT_CONTRACT": contract_module,
            "_A0_FROZEN_SOURCE_SHA256": builder_snapshot.sha256,
        },
    )
    _require(
        builder_module.MODULE_IMPORT_SOURCE_SHA256 == builder_snapshot.sha256,
        "startup UART frozen builder source hash differs",
    )
    return contract_module, builder_module


def _load_frozen_capture_validators(
    snapshots: Mapping[str, FileSnapshot],
    receipt_contract: types.ModuleType,
) -> dict[str, types.ModuleType]:
    """Execute capture validators only from authorized source snapshots."""

    modules: dict[str, types.ModuleType] = {}
    for build_system, relative_path in CAPTURE_VALIDATOR_REPOSITORY_PATHS.items():
        snapshot = _snapshot_for(
            snapshots,
            relative_path,
            f"{build_system} capture validator authority",
        )
        modules[build_system] = _execute_python_snapshot(
            snapshot,
            f"{build_system} capture validator snapshot",
            f"capture_validator_{build_system.lower().replace('-', '_')}",
            injected_globals={
                "_A0_INJECTED_RECEIPT_CONTRACT": receipt_contract,
            },
        )
    return modules


def _capture_artifacts(
    report: Mapping[str, Any],
    build_system: str,
) -> dict[str, dict[str, Any]]:
    raw_artifacts = report.get("artifacts")
    _require(isinstance(raw_artifacts, list), "capture report artifacts must be an array")
    artifacts: dict[str, dict[str, Any]] = {}
    for index, item in enumerate(raw_artifacts):
        _require(isinstance(item, dict), f"capture artifact[{index}] must be an object")
        if build_system == "CMake-Ninja":
            _require(
                set(item) == {"path", "sha256", "size_bytes"},
                f"CMake capture artifact[{index}] fields differ",
            )
            path = _validate_text(item["path"], f"capture artifact[{index}].path")
            role = PurePosixPath(path).suffix.lower().lstrip(".")
            size = item["size_bytes"]
        else:
            _require(
                set(item) == {"kind", "path", "sha256", "size", "fresh"},
                f"CubeIDE capture artifact[{index}] fields differ",
            )
            role = _validate_text(item["kind"], f"capture artifact[{index}].kind")
            path = _validate_text(item["path"], f"capture artifact[{index}].path")
            size = item["size"]
        _require(role in FIRMWARE_ARTIFACT_ROLES, "capture artifact type is unsupported")
        _require(role not in artifacts, "capture artifact type repeats")
        _CONTRACT._validate_sha256(item["sha256"], f"capture artifact[{index}].sha256")
        _require(type(size) is int and size > 0, "capture artifact is empty")
        artifacts[role] = {"path": path, "sha256": item["sha256"], "size": size}
    _require("elf" in artifacts and "map" in artifacts, "capture report lacks ELF or MAP")
    return artifacts


def _capture_compiled_objects(
    report: Mapping[str, Any],
) -> dict[str, dict[str, Any]]:
    raw_manifest = report.get("compiled_object_manifest")
    _require(
        isinstance(raw_manifest, list) and raw_manifest,
        "capture report compiled object manifest must be non-empty",
    )
    records: dict[str, dict[str, Any]] = {}
    logical_paths: set[str] = set()
    ordered_sources: list[str] = []
    for index, item in enumerate(raw_manifest):
        _require(
            isinstance(item, dict),
            f"compiled object manifest[{index}] must be an object",
        )
        _require_exact_fields(
            item,
            COMPILED_OBJECT_MANIFEST_FIELDS,
            f"compiled object manifest[{index}]",
        )
        source_path = _validate_snapshot_relative_path(
            item["source_path"],
            f"compiled object manifest[{index}].source_path",
        )
        _require(
            source_path.startswith("LTD_MAIN_CPU2/")
            and PurePosixPath(source_path).suffix.lower()
            in ASYNC_SOURCE_SUFFIXES,
            f"compiled object manifest[{index}] source path is outside CPU2",
        )
        logical_path = _validate_logical_object_path(
            item["logical_object_path"],
            f"compiled object manifest[{index}].logical_object_path",
        )
        _CONTRACT._validate_sha256(
            item["object_sha256"],
            f"compiled object manifest[{index}].object_sha256",
        )
        _require(
            type(item["size_bytes"]) is int and item["size_bytes"] > 0,
            f"compiled object manifest[{index}] object is empty",
        )
        _require(
            source_path not in records and logical_path not in logical_paths,
            "capture report compiled object mapping repeats",
        )
        ordered_sources.append(source_path)
        logical_paths.add(logical_path)
        records[source_path] = copy.deepcopy(item)
    _require(
        ordered_sources
        == sorted(ordered_sources, key=lambda item: item.encode("utf-8")),
        "capture report compiled object manifest is not sorted",
    )
    return records


def _expected_cmake_recipe(
    report: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
) -> dict[str, Any]:
    return {
        "schema_version": 1,
        "working_directory": "$BUILD",
        "build_axes": {
            "build_system": build_receipt["build_system"],
            "cpu2_build_variant": build_receipt["cpu2_build_variant"],
            "cmake_build_type": build_receipt["cmake_build_type"],
        },
        "cmake_cache": report["cmake_cache"],
        "environment_allowlist": report["normalized_environment"],
        "compile_commands": report["compile_commands"],
        "link_command": report["link_command"],
        "post_build_command": report["post_build_command"],
        "response_file_content": report["response_file_content"],
        "external_toolchain_manifest": report["external_toolchain_manifest"],
        "tool_versions": report["tool_versions"],
    }


def _validate_cmake_capture_identity_relations(
    report: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
) -> None:
    source_manifest = report.get("source_manifest")
    _require(isinstance(source_manifest, list), "CMake source manifest is invalid")
    _require(
        build_receipt["source_hash"]
        == _sha256_bytes(canonical_json_bytes(source_manifest)),
        "CMake capture source hash differs from source manifest",
    )
    recipe = report.get("canonical_build_recipe")
    _require(isinstance(recipe, dict), "CMake canonical recipe is invalid")
    _require_exact_fields(recipe, CMAKE_CANONICAL_RECIPE_FIELDS, "CMake recipe")
    expected_recipe = _expected_cmake_recipe(report, build_receipt)
    _require(
        recipe == expected_recipe,
        "CMake canonical recipe differs from capture report components",
    )
    _require(
        build_receipt["build_configuration"]
        == (
            f"{build_receipt['cmake_build_type']}/"
            f"{build_receipt['cpu2_build_variant']}"
        )
        and build_receipt["build_configuration_id"] == "N/A",
        "CMake receipt build axes differ",
    )
    _require(
        isinstance(report["compile_commands"], list)
        and all(isinstance(command, dict) for command in report["compile_commands"])
        and isinstance(report["link_command"], dict)
        and isinstance(report["post_build_command"], dict),
        "CMake capture command structure differs",
    )
    _require(
        all(
            command.get("working_directory") == "$BUILD"
            for command in report["compile_commands"]
        )
        and report["link_command"].get("working_directory") == "$BUILD"
        and report["post_build_command"].get("working_directory") == "$BUILD",
        "CMake capture working directory differs",
    )
    _require(
        build_receipt["canonical_build_recipe_hash"]
        == _sha256_bytes(canonical_json_bytes(recipe)),
        "CMake receipt recipe hash differs from canonical recipe",
    )


def _validate_cubeide_capture_identity_relations(
    report: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
) -> None:
    source_manifest = report.get("source_manifest")
    recipe_inputs = report.get("recipe_inputs")
    _require(isinstance(source_manifest, list), "CubeIDE source manifest is invalid")
    _require(isinstance(recipe_inputs, dict), "CubeIDE recipe inputs are invalid")
    recipe_signature = report.get("recipe_signature")
    _require(
        build_receipt["source_hash"]
        == _sha256_bytes(canonical_json_bytes(source_manifest)),
        "CubeIDE capture source hash differs from source manifest",
    )
    _require(
        recipe_signature == _sha256_bytes(canonical_json_bytes(recipe_inputs))
        and build_receipt["canonical_build_recipe_hash"] == recipe_signature,
        "CubeIDE receipt recipe hash differs from recipe inputs",
    )
    _require(
        build_receipt["build_system"] == "STM32CubeIDE"
        and build_receipt["build_configuration"] == report["configuration_name"]
        and build_receipt["build_configuration_id"] == report["configuration_id"]
        and build_receipt["cpu2_build_variant"] == "N/A"
        and build_receipt["cmake_build_type"] == "N/A",
        "CubeIDE receipt build axes differ",
    )
    _require(
        build_receipt["resolved_defines"] == report["resolved_defines"]
        and build_receipt["init2_branch"] == report["init2_branch"],
        "CubeIDE receipt resolved configuration differs",
    )
    toolchain = report["toolchain"]
    _require(
        build_receipt["toolchain_id"]
        == {
            "vendor": toolchain["vendor"],
            "name": toolchain["compiler_name"],
            "version": toolchain["compiler_version"],
            "executable_sha256": toolchain["compiler_sha256"],
        },
        "CubeIDE receipt toolchain differs",
    )


def _validate_capture_report(
    report: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    capture_validators: Mapping[str, types.ModuleType],
) -> tuple[
    str,
    dict[str, dict[str, Any]],
    dict[str, dict[str, Any]],
]:
    build_system = str(build_receipt["build_system"])
    _require(
        build_system in capture_validators,
        "capture report build system is unsupported",
    )
    module = capture_validators[build_system]
    try:
        module.validate_capture_report(report)
    except Exception as exc:
        raise AssemblyError(f"build capture report is invalid: {exc}") from exc
    _require(
        report.get("build_identity_receipt") == build_receipt
        and canonical_json_bytes(report["build_identity_receipt"])
        == canonical_json_bytes(build_receipt),
        "capture report build identity receipt differs byte-for-byte",
    )
    if build_system == "CMake-Ninja":
        _validate_cmake_capture_identity_relations(report, build_receipt)
    else:
        _validate_cubeide_capture_identity_relations(report, build_receipt)
    report_hash = report.get("capture_report_hash")
    _CONTRACT._validate_sha256(report_hash, "capture_report_hash")
    return (
        str(report_hash),
        _capture_artifacts(report, build_system),
        _capture_compiled_objects(report),
    )


def _validate_firmware_artifact(
    role: str,
    snapshot: FileSnapshot,
    capture_record: Mapping[str, Any],
) -> None:
    _require(snapshot.size > 0, f"{role.upper()} artifact is empty")
    _require(
        PurePosixPath(snapshot.relative_path).suffix.lower() == f".{role}",
        f"{role.upper()} artifact type differs from its path",
    )
    _require(
        PurePosixPath(str(capture_record["path"])).name
        == PurePosixPath(snapshot.relative_path).name,
        f"{role.upper()} artifact path differs from capture report",
    )
    _require(
        snapshot.sha256 == capture_record["sha256"]
        and snapshot.size == capture_record["size"],
        f"{role.upper()} artifact differs from capture report",
    )
    if role == "elf":
        _require(snapshot.data.startswith(b"\x7fELF"), "ELF artifact magic is invalid")
    if role == "hex":
        try:
            lines = snapshot.data.decode("ascii", errors="strict").splitlines()
        except UnicodeDecodeError as exc:
            raise AssemblyError("HEX artifact is not ASCII Intel HEX") from exc
        records = [line for line in lines if line]
        _require(len(records) > 0, "HEX artifact format is invalid")
        for line in records:
            _require(line.startswith(":"), "HEX artifact format is invalid")
            try:
                record = bytes.fromhex(line[1:])
            except ValueError as exc:
                raise AssemblyError("HEX artifact format is invalid") from exc
            _require(
                len(record) >= 5
                and len(record) == int(record[0]) + 5
                and sum(record) % 256 == 0,
                "HEX artifact format is invalid",
            )


def _bind_staged_async_objects(
    package: Mapping[str, Any],
    capture_compiled_objects: Mapping[str, Mapping[str, Any]],
    snapshots: Mapping[str, FileSnapshot],
    contract: AsyncManifestContract,
) -> tuple[list[dict[str, Any]], dict[str, FileSnapshot]]:
    required_sources = {
        str(item[field])
        for item in contract.approved_hook_inventory
        for field in ("source_path", "activation_source_path")
    }
    _require(required_sources, "async provenance source set is empty")
    missing_sources = required_sources - set(capture_compiled_objects)
    _require(
        not missing_sources,
        "async source is absent from capture compiled translation units: "
        + repr(sorted(missing_sources)),
    )
    expected_records = [
        copy.deepcopy(capture_compiled_objects[source])
        for source in sorted(required_sources, key=lambda item: item.encode("utf-8"))
    ]
    expected_logical = {
        str(record["logical_object_path"]): record
        for record in expected_records
    }
    staged_records = package["async_object_paths"]
    staged_logical = {
        str(record["logical_object_path"]): str(record["artifact_path"])
        for record in staged_records
    }
    _require(
        set(staged_logical) == set(expected_logical),
        "staged async objects differ from required compiled object closure",
    )
    object_snapshots: dict[str, FileSnapshot] = {}
    for logical_path in sorted(
        staged_logical, key=lambda item: item.encode("utf-8")
    ):
        capture_record = expected_logical[logical_path]
        snapshot = _snapshot_for(
            snapshots,
            staged_logical[logical_path],
            f"staged async object {logical_path}",
        )
        _require(
            snapshot.sha256 == capture_record["object_sha256"]
            and snapshot.size == capture_record["size_bytes"],
            f"staged async object differs from capture report: {logical_path}",
        )
        object_snapshots[logical_path] = snapshot
    return expected_records, object_snapshots


def _replay_manifest_generator(
    snapshots: Mapping[str, FileSnapshot],
    contract: AsyncManifestContract,
    input_bundle: Mapping[str, Any],
) -> dict[str, Any]:
    input_bytes = canonical_json_bytes(input_bundle)
    outputs: list[dict[str, Any]] = []
    for replay_index in range(2):
        module = _execute_authorized_formal_async_module(
            contract,
            snapshots,
            "manifest_generator",
            f"generator_{replay_index}",
        )
        _require(
            getattr(module, "GENERATOR_ID", None)
            == contract.manifest_generator_id
            and getattr(module, "GENERATOR_VERSION", None)
            == contract.manifest_generator_version,
            "async manifest generator identity differs from matrix authority",
        )
        generate_manifest = getattr(module, "generate_manifest", None)
        _require(
            callable(generate_manifest),
            "async manifest generator lacks generate_manifest",
        )
        replay_input = _load_json_bytes(
            input_bytes,
            f"async generator replay input[{replay_index}]",
        )
        try:
            output = generate_manifest(replay_input)
        except Exception as exc:
            raise AssemblyError(
                f"async manifest generator replay failed: {exc}"
            ) from exc
        _require(
            isinstance(output, dict),
            "async manifest generator returned a non-object",
        )
        canonical_json_bytes(output)
        _require(
            canonical_json_bytes(replay_input) == input_bytes,
            "async manifest generator mutated its input",
        )
        outputs.append(output)
    _require(
        canonical_json_bytes(outputs[0]) == canonical_json_bytes(outputs[1]),
        "async manifest generator replay is nondeterministic",
    )
    return outputs[0]


def _verify_formal_async_provenance(
    package: Mapping[str, Any],
    manifest: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    capture_compiled_objects: Mapping[str, Mapping[str, Any]],
    snapshots: Mapping[str, FileSnapshot],
    contract: AsyncManifestContract,
) -> None:
    _validate_async_execution_source_authorities(contract, snapshots)
    compiled_records, object_snapshots = _bind_staged_async_objects(
        package,
        capture_compiled_objects,
        snapshots,
        contract,
    )
    compiled_by_source = {
        str(record["source_path"]): record for record in compiled_records
    }
    elf_snapshot = _snapshot_for(
        snapshots,
        package["artifact_paths"]["elf"],
        "formal async provenance ELF",
    )
    map_snapshot = _snapshot_for(
        snapshots,
        package["artifact_paths"]["map"],
        "formal async provenance MAP",
    )
    verifier_snapshot = _snapshot_for(
        snapshots,
        contract.provenance_verifier_path,
        "async ARM provenance verifier",
    )
    verifier = _execute_authorized_formal_async_module(
        contract,
        snapshots,
        "provenance_verifier",
        "provenance_verifier",
    )
    verify = getattr(verifier, "verify_async_provenance", None)
    _require(
        callable(verify)
        and getattr(verifier, "VERIFIER_ID", None)
        == contract.provenance_verifier_id
        and getattr(verifier, "VERIFIER_VERSION", None)
        == contract.provenance_verifier_version,
        "async ARM provenance verifier API or identity differs",
    )
    provenance_records: list[dict[str, Any]] = []
    for entry_index, hook in enumerate(contract.approved_hook_inventory):
        entry_source = str(hook["source_path"])
        activation_source = str(hook["activation_source_path"])
        entry_record = compiled_by_source[entry_source]
        activation_record = compiled_by_source[activation_source]
        entry_logical = str(entry_record["logical_object_path"])
        activation_logical = str(
            activation_record["logical_object_path"]
        )
        descriptor = {
            "activation_kind": hook["activation_kind"],
            "entry_symbol": hook["entry_symbol"],
            "entry_source_path": entry_source,
            "entry_object_logical_path": entry_logical,
            "activation_source_path": activation_source,
            "activation_object_logical_path": activation_logical,
            "activation_owner_symbol": hook["activation_owner_symbol"],
            "activation_ordinal": hook["activation_ordinal"],
        }
        try:
            result = verify(
                object_snapshots[entry_logical].data,
                object_snapshots[activation_logical].data,
                elf_snapshot.data,
                map_snapshot.data,
                descriptor,
            )
        except Exception as exc:
            raise AssemblyError(
                f"async provenance verification failed for entry[{entry_index}]: {exc}"
            ) from exc
        _require(
            isinstance(result, dict)
            and result.get("entry_symbol") == hook["entry_symbol"]
            and result.get("activation_kind") == hook["activation_kind"],
            f"async provenance result[{entry_index}] identity differs",
        )
        entry_object = result.get("entry_object")
        _require(
            isinstance(entry_object, dict)
            and entry_object.get("logical_path") == entry_logical
            and entry_object.get("sha256")
            == entry_record["object_sha256"]
            and entry_object.get("size_bytes") == entry_record["size_bytes"],
            f"async provenance result[{entry_index}] object binding differs",
        )
        activation_object = result.get("activation_object")
        final_elf = result.get("final_elf")
        final_map = result.get("final_map")
        _require(
            isinstance(activation_object, dict)
            and activation_object.get("logical_path") == activation_logical
            and activation_object.get("sha256")
            == activation_record["object_sha256"]
            and activation_object.get("size_bytes")
            == activation_record["size_bytes"],
            f"async provenance result[{entry_index}] activation object binding differs",
        )
        _require(
            isinstance(final_elf, dict)
            and final_elf.get("sha256") == elf_snapshot.sha256
            and final_elf.get("size_bytes") == elf_snapshot.size,
            f"async provenance result[{entry_index}] final ELF binding differs",
        )
        _require(
            isinstance(final_map, dict)
            and final_map.get("format") == "GNU_LD_TEXT_MAP"
            and final_map.get("sha256") == map_snapshot.sha256
            and final_map.get("size_bytes") == map_snapshot.size,
            f"async provenance result[{entry_index}] final MAP binding differs",
        )
        linked_symbol = result.get("linked_symbol")
        activation_evidence = result.get("activation_evidence")
        _require(
            isinstance(linked_symbol, dict)
            and isinstance(activation_evidence, list)
            and activation_evidence,
            f"async provenance result[{entry_index}] evidence is invalid",
        )
        linked_provider = linked_symbol.get("provider")
        _require(
            isinstance(linked_provider, dict)
            and linked_provider.get("object_logical_path") == entry_logical,
            f"async provenance result[{entry_index}] entry provider differs",
        )
        _require(
            all(
                isinstance(item, dict)
                and item.get("kind") == hook["activation_kind"]
                and item.get("owner_symbol") == hook["activation_owner_symbol"]
                and item.get("owner_source_path") == activation_source
                and item.get("owner_object_logical_path") == activation_logical
                and isinstance(item.get("owner_provider"), dict)
                and item["owner_provider"].get("object_logical_path")
                == activation_logical
                for item in activation_evidence
            ),
            f"async provenance result[{entry_index}] activation provider differs",
        )
        canonical_json_bytes(linked_symbol)
        canonical_json_bytes(activation_evidence)
        bound_activation_evidence = [
            {
                "evidence_kind": "PROVENANCE_INPUT_BINDING",
                "activation_object": copy.deepcopy(activation_object),
                "final_elf": copy.deepcopy(final_elf),
                "final_map": copy.deepcopy(final_map),
                "verifier": {
                    "path": contract.provenance_verifier_path,
                    "sha256": verifier_snapshot.sha256,
                    "size_bytes": verifier_snapshot.size,
                },
            },
            *copy.deepcopy(activation_evidence),
        ]
        provenance_records.append(
            {
                "entry_symbol": hook["entry_symbol"],
                "linked_symbol": copy.deepcopy(linked_symbol),
                "activation_evidence": bound_activation_evidence,
            }
        )
    provenance_records.sort(
        key=lambda item: str(item["entry_symbol"]).encode("utf-8")
    )
    entry_sources = {
        str(item["source_path"])
        for item in contract.approved_hook_inventory
    }
    generator_input = {
        "schema_version": 1,
        "generator_binary_sha256": _snapshot_for(
            snapshots,
            contract.manifest_generator_path,
            "async manifest generator",
        ).sha256,
        "inventory_input_hash": _machine_inventory_input_hash(
            contract,
            snapshots,
        ),
        "build_identity_receipt": copy.deepcopy(build_receipt),
        "approved_hook_inventory": copy.deepcopy(
            list(contract.approved_hook_inventory)
        ),
        "compiled_objects": [
            copy.deepcopy(compiled_by_source[source])
            for source in sorted(
                entry_sources, key=lambda item: item.encode("utf-8")
            )
        ],
        "provenance_records": provenance_records,
    }
    generated = _replay_manifest_generator(
        snapshots,
        contract,
        generator_input,
    )
    _require(
        canonical_json_bytes(generated) == canonical_json_bytes(manifest),
        "staged async manifest differs from deterministic generator replay",
    )


def _validate_async_manifest(
    snapshot: FileSnapshot,
    build_receipt: Mapping[str, Any],
    snapshots: Mapping[str, FileSnapshot],
    contract: AsyncManifestContract,
) -> tuple[str, dict[str, Any]]:
    _require(
        len(contract.approved_hook_inventory) > 0,
        "matrix approved hook inventory is empty",
    )
    manifest = _load_snapshot_json(snapshot, "async manifest JSON")
    _require_exact_fields(manifest, ASYNC_MANIFEST_FIELDS, "async manifest")
    canonical_json_bytes(manifest)
    envelope = manifest.get("envelope")
    entries = manifest.get("entries")
    _require(isinstance(envelope, dict), "async manifest envelope must be an object")
    _require(isinstance(entries, list) and entries, "async manifest entries must be non-empty")
    _require_exact_fields(
        envelope,
        ASYNC_MANIFEST_ENVELOPE_FIELDS,
        "async manifest envelope",
    )
    _require(
        type(envelope["schema_version"]) is int
        and envelope["schema_version"] == 2,
        "async manifest schema_version is unsupported",
    )
    _require(
        _validate_text(envelope["generator_id"], "async manifest generator_id")
        == contract.manifest_generator_id,
        "async manifest generator_id differs from matrix authority",
    )
    _require(
        _validate_text(
            envelope["generator_version"],
            "async manifest generator_version",
        )
        == contract.manifest_generator_version,
        "async manifest generator_version differs from matrix authority",
    )
    for field in (
        "generator_binary_sha256",
        "inventory_input_hash",
        "build_identity_receipt_hash",
        "entries_hash",
        "manifest_hash",
    ):
        _CONTRACT._validate_sha256(
            envelope[field],
            f"async manifest envelope.{field}",
        )
    generator_snapshot = _snapshot_for(
        snapshots,
        contract.manifest_generator_path,
        "async manifest generator",
    )
    _require(
        envelope["generator_binary_sha256"] == generator_snapshot.sha256,
        "async manifest generator binary hash differs",
    )
    _require(
        envelope["inventory_input_hash"]
        == _machine_inventory_input_hash(contract, snapshots),
        "async manifest inventory input hash differs",
    )
    _require(
        envelope.get("build_identity_receipt_hash")
        == build_receipt[BUILD_IDENTITY_HASH_FIELD],
        "async manifest build identity differs",
    )
    _require(
        type(envelope["entry_count"]) is int
        and envelope["entry_count"] == len(entries),
        "async manifest entry_count differs",
    )
    sort_keys: list[tuple[str, str, str]] = []
    owner_symbols: list[str] = []
    hook_inventory: list[dict[str, Any]] = []
    covered_ids: set[str] = set()
    copied_identity_fields = (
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
    for index, entry in enumerate(entries):
        _require(
            isinstance(entry, dict),
            f"async manifest entry[{index}] must be an object",
        )
        _require_exact_fields(
            entry,
            ASYNC_MANIFEST_ENTRY_FIELDS,
            f"async manifest entry[{index}]",
        )
        entry_symbol = _validate_text(
            entry["entry_symbol"],
            f"async manifest entry[{index}].entry_symbol",
        )
        source_path = _validate_snapshot_relative_path(
            entry["source_path"],
            f"async manifest entry[{index}].source_path",
        )
        _require(
            source_path in contract.machine_inventory_sources,
            f"async manifest entry[{index}] source is outside machine inventory sources",
        )
        peripheral = _validate_text(
            entry["peripheral_or_stream"],
            f"async manifest entry[{index}].peripheral_or_stream",
        )
        sort_keys.append((entry_symbol, source_path, peripheral))
        hook_projection = {
            field: copy.deepcopy(entry[field])
            for field in ASYNC_APPROVED_HOOK_INVENTORY_FIELDS
        }
        owner_symbol, owner_source = _validate_async_hook_fields(
            hook_projection,
            contract,
            f"async manifest entry[{index}]",
        )
        _require(
            (owner_symbol, owner_source) == (entry_symbol, source_path),
            f"async manifest entry[{index}] owner projection differs",
        )
        source_snapshot = _snapshot_for(
            snapshots,
            source_path,
            f"async manifest entry[{index}].source_path",
        )
        _require(
            source_snapshot.size > 0,
            f"async manifest entry[{index}] source file is empty",
        )
        activation_source_path = _validate_snapshot_relative_path(
            entry["activation_source_path"],
            f"async manifest entry[{index}].activation_source_path",
        )
        activation_source_snapshot = _snapshot_for(
            snapshots,
            activation_source_path,
            f"async manifest entry[{index}].activation_source_path",
        )
        _require(
            activation_source_snapshot.size > 0,
            f"async manifest entry[{index}] activation source file is empty",
        )
        compiled_object = entry["compiled_object"]
        _require(
            isinstance(compiled_object, dict),
            f"async manifest entry[{index}].compiled_object must be an object",
        )
        _require_exact_fields(
            compiled_object,
            COMPILED_OBJECT_MANIFEST_FIELDS,
            f"async manifest entry[{index}].compiled_object",
        )
        _require(
            compiled_object["source_path"] == source_path,
            f"async manifest entry[{index}] compiled object source differs",
        )
        _validate_logical_object_path(
            compiled_object["logical_object_path"],
            f"async manifest entry[{index}].compiled_object.logical_object_path",
        )
        _CONTRACT._validate_sha256(
            compiled_object["object_sha256"],
            f"async manifest entry[{index}].compiled_object.object_sha256",
        )
        _require(
            type(compiled_object["size_bytes"]) is int
            and compiled_object["size_bytes"] > 0,
            f"async manifest entry[{index}] compiled object is empty",
        )
        _require(
            isinstance(entry["linked_symbol"], dict),
            f"async manifest entry[{index}].linked_symbol must be an object",
        )
        _require(
            isinstance(entry["activation_evidence"], list)
            and entry["activation_evidence"],
            f"async manifest entry[{index}].activation_evidence must be non-empty",
        )
        canonical_json_bytes(entry["linked_symbol"])
        canonical_json_bytes(entry["activation_evidence"])
        owner_symbols.append(owner_symbol)
        hook_inventory.append(hook_projection)
        covered_ids.update(entry["coverage_ids"])
        _require(
            entry["build_identity_receipt_hash"]
            == build_receipt[BUILD_IDENTITY_HASH_FIELD],
            f"async manifest entry[{index}] build identity differs",
        )
        _require(
            all(
                entry[field] == build_receipt[field]
                for field in copied_identity_fields
            ),
            f"async manifest entry[{index}] receipt fields differ",
        )
    _require(
        sort_keys == sorted(sort_keys) and len(sort_keys) == len(set(sort_keys)),
        "async manifest entries are not uniquely sorted",
    )
    _require(
        len(owner_symbols) == len(set(owner_symbols)),
        "async manifest entry symbols have multiple owners",
    )
    _require(
        hook_inventory == list(contract.approved_hook_inventory),
        "async manifest hook inventory differs from matrix approval",
    )
    _require(
        covered_ids == set(contract.minimum_coverage_ids),
        "async manifest minimum coverage differs",
    )
    expected_entries_hash = _sha256_bytes(canonical_json_bytes(entries))
    _require(
        envelope["entries_hash"] == expected_entries_hash,
        "async manifest entries_hash differs",
    )
    envelope_without_manifest_hash = {
        key: value
        for key, value in envelope.items()
        if key != "manifest_hash"
    }
    expected_manifest_hash = _sha256_bytes(
        canonical_json_bytes(
            {
                "envelope": envelope_without_manifest_hash,
                "entries": entries,
            }
        )
    )
    _require(
        envelope["manifest_hash"] == expected_manifest_hash,
        "async manifest manifest_hash differs",
    )
    return str(envelope["manifest_hash"]), manifest


def _validate_package_artifacts(
    package: Mapping[str, Any],
    build_receipt: Mapping[str, Any],
    capture_artifacts: Mapping[str, Mapping[str, Any]],
    capture_compiled_objects: Mapping[str, Mapping[str, Any]],
    snapshots: Mapping[str, FileSnapshot],
    async_contract: AsyncManifestContract,
) -> dict[str, str]:
    staged_roles = {
        role
        for role in FIRMWARE_ARTIFACT_ROLES
        if package["artifact_paths"][role] != "N/A"
    }
    _require(
        staged_roles == set(capture_artifacts),
        "staged firmware artifacts differ from capture report",
    )
    hashes: dict[str, str] = {}
    for role in sorted(staged_roles):
        snapshot = _snapshot_for(
            snapshots,
            package["artifact_paths"][role],
            f"artifact_paths.{role}",
        )
        _validate_firmware_artifact(role, snapshot, capture_artifacts[role])
        hashes[role] = snapshot.sha256
    build_log = _snapshot_for(
        snapshots,
        package["artifact_paths"]["build_log"],
        "artifact_paths.build_log",
    )
    _require(build_log.size > 0, "build log must not be empty")
    async_manifest = _snapshot_for(
        snapshots,
        package["artifact_paths"]["async_manifest"],
        "artifact_paths.async_manifest",
    )
    async_manifest_hash, parsed_async_manifest = _validate_async_manifest(
        async_manifest,
        build_receipt,
        snapshots,
        async_contract,
    )
    if (
        async_contract.manifest_status
        == ASYNC_MANIFEST_STATUS_FORMAL_APPROVED
    ):
        _verify_formal_async_provenance(
            package,
            parsed_async_manifest,
            build_receipt,
            capture_compiled_objects,
            snapshots,
            async_contract,
        )
    hashes["build_log"] = build_log.sha256
    hashes["async_manifest"] = async_manifest_hash
    return hashes


def _build_document(
    decision20_binding: Mapping[str, Any],
    manifest: Mapping[str, Any],
    snapshots: Mapping[str, FileSnapshot],
    async_contract: AsyncManifestContract,
    uart_receipt_contract: types.ModuleType,
    uart_trace_builder: types.ModuleType,
    capture_validators: Mapping[str, types.ModuleType],
) -> dict[str, Any]:
    validate_decision20_approved_binding(decision20_binding)
    package_inputs: list[
        tuple[
            Mapping[str, Any],
            dict[str, Any],
            list[dict[str, Any]],
            str,
            dict[str, dict[str, Any]],
            dict[str, dict[str, Any]],
        ]
    ] = []
    build_receipts: list[dict[str, Any]] = []
    for package_index, staging_package in enumerate(manifest["packages"]):
        build_snapshot = _snapshot_for(
            snapshots,
            staging_package["build_receipt_path"],
            f"staging package[{package_index}].build_receipt_path",
        )
        build_receipt = _load_snapshot_json(
            build_snapshot,
            f"build receipt[{package_index}]",
        )
        validate_build_identity_receipt(build_receipt)
        capture_snapshot = _snapshot_for(
            snapshots,
            staging_package["build_capture_report_path"],
            f"staging package[{package_index}].build_capture_report_path",
        )
        capture_report = _load_snapshot_json(
            capture_snapshot,
            f"build capture report[{package_index}]",
        )
        (
            capture_report_hash,
            capture_artifacts,
            capture_compiled_objects,
        ) = _validate_capture_report(
            capture_report,
            build_receipt,
            capture_validators,
        )
        uart_receipts = _validate_startup_uart_trace_binding(
            staging_package,
            build_snapshot,
            build_receipt,
            snapshots,
            uart_receipt_contract,
            uart_trace_builder,
            capture_validators,
        )
        build_receipts.append(build_receipt)
        package_inputs.append(
            (
                staging_package,
                build_receipt,
                uart_receipts,
                capture_report_hash,
                capture_artifacts,
                capture_compiled_objects,
            )
        )

    validate_decision20_selector_coverage(
        decision20_binding,
        build_receipts,
    )
    planned_set = build_planned_identity_set(build_receipts)
    packages: list[dict[str, Any]] = []
    decision20_hash = decision20_binding[
        DECISION20_APPROVAL_BINDING_HASH_FIELD
    ]
    for (
        staging_package,
        build_receipt,
        uart_receipts,
        capture_report_hash,
        capture_artifacts,
        capture_compiled_objects,
    ) in package_inputs:
        uart_set = uart_receipt_contract.build_startup_uart_compatibility_set(
            uart_receipts,
            build_receipt,
        )
        evidence_entries = _build_evidence_entries(
            staging_package["evidence_entries"],
            snapshots,
        )
        evidence_index = build_test_evidence_index(
            build_receipt,
            build_receipts,
            planned_set,
            evidence_entries,
        )
        validate_frozen_evidence_coverage(
            decision20_binding,
            evidence_index,
        )
        artifact_hashes = _validate_package_artifacts(
            staging_package,
            build_receipt,
            capture_artifacts,
            capture_compiled_objects,
            snapshots,
            async_contract,
        )
        artifact_receipt = build_build_artifact_receipt(
            build_receipt,
            build_receipts,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            elf_sha256=artifact_hashes["elf"],
            map_sha256=artifact_hashes["map"],
            hex_or_bin_sha256=(
                artifact_hashes.get("hex")
                or artifact_hashes.get("bin")
                or "N/A"
            ),
            build_log_sha256=artifact_hashes["build_log"],
            async_manifest_hash=artifact_hashes["async_manifest"],
            build_capture_report_hash=capture_report_hash,
        )
        post_seal_binding = build_post_seal_evidence_binding(
            decision20_hash,
            build_receipt,
            build_receipts,
            planned_set,
            uart_receipts,
            uart_set,
            evidence_index,
            artifact_receipt,
        )
        packages.append(
            {
                "build_receipt": build_receipt,
                "uart_receipts": uart_receipts,
                "uart_set": uart_set,
                "evidence_index": evidence_index,
                "artifact_receipt": artifact_receipt,
                "post_seal_binding": post_seal_binding,
            }
        )
    document = build_evidence_package_document(
        decision20_hash,
        planned_set,
        packages,
    )
    validate_evidence_package_document(
        document,
        decision20_approval_binding=decision20_binding,
    )
    return document


def _validated_bootstrap_authority_payloads(
    value: Mapping[str, bytes] | None,
    *,
    allow_synthetic: bool,
) -> dict[str, bytes] | None:
    """Validate the first-stage snapshot supplied to the assembly core."""

    if value is None:
        _require(
            allow_synthetic,
            "formal assembly requires locked bootstrap authority snapshots",
        )
        return None
    expected_paths = {
        _BOOTSTRAP_MATRIX_REPOSITORY_PATH,
        *FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PATHS,
    }
    _require(
        isinstance(value, Mapping) and set(value) == expected_paths,
        "formal bootstrap authority snapshot paths differ",
    )
    payloads = dict(value)
    _require(
        all(type(payload) is bytes for payload in payloads.values()),
        "formal bootstrap authority snapshot payloads must be bytes",
    )
    return payloads


def _require_bootstrap_snapshot_match(
    snapshot: FileSnapshot,
    bootstrap_payloads: Mapping[str, bytes] | None,
) -> None:
    if bootstrap_payloads is None:
        return
    _require(
        snapshot.data == bootstrap_payloads[snapshot.relative_path],
        "formal bootstrap authority changed before assembly snapshot: "
        f"{snapshot.relative_path}",
    )


def assemble_document_from_paths(
    repository_root: Path,
    matrix_path: Path,
    staging_manifest_path: Path,
    *,
    post_seal_hook: Callable[[], None] | None = None,
    output_binding: OutputPathBinding | None = None,
    before_publication_lock_hook: Callable[[], None] | None = None,
    during_publication_lock_hook: Callable[[Path], None] | None = None,
    _allow_synthetic_async_provenance: bool = False,
    _bootstrap_authority_payloads: Mapping[str, bytes] | None = None,
    _before_second_stage_snapshot_hook: Callable[[], None] | None = None,
) -> tuple[dict[str, Any], bytes, int]:
    """Assemble in memory and reject any input file drift after sealing."""

    bootstrap_payloads = _validated_bootstrap_authority_payloads(
        _bootstrap_authority_payloads,
        allow_synthetic=_allow_synthetic_async_provenance,
    )
    repository_root = repository_root.resolve(strict=True)
    _require(repository_root.is_dir(), "repository root must be a directory")
    matrix_relative = _repository_relative_argument(
        repository_root,
        matrix_path,
        "matrix path",
    )
    staging_relative = _repository_relative_argument(
        repository_root,
        staging_manifest_path,
        "staging manifest path",
    )
    if _before_second_stage_snapshot_hook is not None:
        _before_second_stage_snapshot_hook()
    matrix_snapshot = _snapshot_repository_file(
        repository_root,
        matrix_relative,
        "matrix path",
    )
    _require_bootstrap_snapshot_match(matrix_snapshot, bootstrap_payloads)
    staging_snapshot = _snapshot_repository_file(
        repository_root,
        staging_relative,
        "staging manifest path",
    )
    matrix = _load_snapshot_json(matrix_snapshot, "matrix JSON")
    manifest = _load_snapshot_json(
        staging_snapshot,
        "staging manifest JSON",
    )
    _validate_staging_manifest(manifest)
    decision20_binding = _extract_decision20_binding(matrix)
    try:
        validate_decision20_approved_binding(decision20_binding)
    except ReceiptContractError as exc:
        raise AssemblyError(str(exc)) from exc
    async_contract = _extract_async_manifest_contract(matrix)
    snapshots = _snapshot_owned_files(
        repository_root,
        (
            *_manifest_file_owners(manifest),
            (
                _UART_TRACE_BUILDER.TOOL_REPOSITORY_PATH,
                "authority.startup_uart_trace_builder",
            ),
            (
                RECEIPT_CONTRACT_REPOSITORY_PATH,
                "authority.startup_uart_receipt_contract",
            ),
            *(
                (relative_path, f"authority.capture_validator.{build_system}")
                for build_system, relative_path in (
                    CAPTURE_VALIDATOR_REPOSITORY_PATHS.items()
                )
            ),
        ),
        initial=(
            (matrix_snapshot, "authority.matrix"),
            (staging_snapshot, "authority.staging_manifest"),
        ),
    )
    builder_snapshot = _snapshot_for(
        snapshots,
        _UART_TRACE_BUILDER.TOOL_REPOSITORY_PATH,
        "startup UART trace builder authority",
    )
    contract_snapshot = _snapshot_for(
        snapshots,
        RECEIPT_CONTRACT_REPOSITORY_PATH,
        "startup UART receipt contract authority",
    )
    for relative_path in FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PATHS:
        _require_bootstrap_snapshot_match(
            _snapshot_for(
                snapshots,
                relative_path,
                "formal bootstrap execution source dependency",
            ),
            bootstrap_payloads,
        )
    _validate_bootstrap_execution_source_authority(matrix, snapshots)
    uart_trace_authority = _validate_startup_uart_trace_tool_authority(
        matrix,
        builder_snapshot,
        contract_snapshot,
    )
    (
        frozen_uart_receipt_contract,
        frozen_uart_trace_builder,
    ) = _load_frozen_uart_trace_builder(
        builder_snapshot,
        contract_snapshot,
    )
    frozen_capture_validators = _load_frozen_capture_validators(
        snapshots,
        frozen_uart_receipt_contract,
    )
    _validate_startup_uart_trace_tool_metadata(
        uart_trace_authority,
        builder_snapshot,
        frozen_uart_receipt_contract,
        frozen_uart_trace_builder,
    )
    _snapshot_async_authority_files(
        repository_root,
        async_contract,
        snapshots,
        allow_synthetic_provenance=_allow_synthetic_async_provenance,
    )
    _snapshot_async_source_files(
        repository_root,
        manifest,
        snapshots,
        async_contract,
    )
    try:
        document = _build_document(
            decision20_binding,
            manifest,
            snapshots,
            async_contract,
            frozen_uart_receipt_contract,
            frozen_uart_trace_builder,
            frozen_capture_validators,
        )
        package_bytes = canonical_json_bytes(document)
    except ReceiptContractError as exc:
        raise AssemblyError(str(exc)) from exc
    if post_seal_hook is not None:
        post_seal_hook()
    _verify_snapshots_unchanged(repository_root, snapshots)
    parsed = _load_json_bytes(package_bytes, "assembled evidence package JSON")
    try:
        validate_evidence_package_document(
            parsed,
            decision20_approval_binding=decision20_binding,
        )
    except ReceiptContractError as exc:
        raise AssemblyError(str(exc)) from exc
    _require(parsed == document, "assembled package canonical round-trip differs")
    if output_binding is not None:
        if before_publication_lock_hook is not None:
            before_publication_lock_hook()
        _write_new_file(
            output_binding,
            package_bytes,
            before_atomic_rename_hook=during_publication_lock_hook,
            input_snapshots=snapshots,
        )
    return document, package_bytes, len(snapshots)


def _windows_handle_value(handle: Any) -> int:
    value = handle if isinstance(handle, int) else handle.value
    _require(value is not None, "Win32 returned an invalid null handle")
    return int(value)


def _windows_handle_identity(handle: int) -> WindowsHandleIdentity:
    _require(os.name == "nt", "Win32 handle identity is unavailable")
    information = _ByHandleFileInformation()
    if not _GET_FILE_INFORMATION_BY_HANDLE(
        wintypes.HANDLE(handle),
        ctypes.byref(information),
    ):
        raise AssemblyError(
            f"cannot query Win32 handle identity: {ctypes.WinError(ctypes.get_last_error())}"
        )
    return WindowsHandleIdentity(
        volume_serial_number=int(information.volume_serial_number),
        file_index=(
            (int(information.file_index_high) << 32)
            | int(information.file_index_low)
        ),
        attributes=int(information.file_attributes),
    )


def _windows_close_handle(handle: int) -> None:
    if not _CLOSE_HANDLE(wintypes.HANDLE(handle)):
        raise AssemblyError(
            f"cannot close Win32 handle: {ctypes.WinError(ctypes.get_last_error())}"
        )


def _windows_handle_is_closed(handle: int) -> bool:
    information = _ByHandleFileInformation()
    if _GET_FILE_INFORMATION_BY_HANDLE(
        wintypes.HANDLE(handle),
        ctypes.byref(information),
    ):
        return False
    return ctypes.get_last_error() == _ERROR_INVALID_HANDLE


def _windows_open_path_handle(
    path: Path,
    *,
    desired_access: int,
    share_delete: bool,
    directory: bool,
) -> int:
    _require(os.name == "nt", "Win32 path locking is unavailable")
    share_mode = _FILE_SHARE_READ | _FILE_SHARE_WRITE
    if share_delete:
        share_mode |= _FILE_SHARE_DELETE
    flags = _FILE_FLAG_OPEN_REPARSE_POINT
    if directory:
        flags |= _FILE_FLAG_BACKUP_SEMANTICS
    handle = _CREATE_FILE_W(
        str(path),
        desired_access,
        share_mode,
        None,
        _OPEN_EXISTING,
        flags,
        None,
    )
    value = _windows_handle_value(handle)
    if value == _INVALID_HANDLE_VALUE:
        raise AssemblyError(
            f"cannot lock output path {path}: {ctypes.WinError(ctypes.get_last_error())}"
        )
    return value


def _windows_open_locked_input_stream(expected: FileSnapshot) -> Any:
    """Open one frozen input without sharing write or delete access."""

    _require(os.name == "nt", "Win32 input locking is unavailable")
    handle = _CREATE_FILE_W(
        str(expected.lexical_path),
        _GENERIC_READ | _FILE_READ_ATTRIBUTES,
        _FILE_SHARE_READ,
        None,
        _OPEN_EXISTING,
        _FILE_FLAG_OPEN_REPARSE_POINT,
        None,
    )
    value = _windows_handle_value(handle)
    if value == _INVALID_HANDLE_VALUE:
        raise AssemblyError(
            "cannot lock frozen input "
            f"{expected.relative_path}: {ctypes.WinError(ctypes.get_last_error())}"
        )
    try:
        identity = _windows_handle_identity(value)
        _require(
            (identity.attributes & _FILE_ATTRIBUTE_DIRECTORY) == 0
            and (identity.attributes & _FILE_ATTRIBUTE_REPARSE_POINT) == 0,
            f"frozen input is not a regular non-reparse file: "
            f"{expected.relative_path}",
        )
        descriptor = msvcrt.open_osfhandle(
            value,
            os.O_RDONLY | os.O_BINARY,
        )
    except BaseException:
        _windows_close_handle(value)
        raise
    try:
        stream = os.fdopen(descriptor, "rb")
    except BaseException:
        os.close(descriptor)
        raise
    try:
        opened = os.fstat(stream.fileno())
        payload = stream.read()
        _require(
            stat.S_ISREG(opened.st_mode)
            and not _is_reparse_stat(opened)
            and (int(opened.st_dev), int(opened.st_ino))
            == (expected.device, expected.inode)
            and int(opened.st_size) == expected.size
            and payload == expected.data
            and _sha256_bytes(payload) == expected.sha256,
            f"frozen input changed before publication: {expected.relative_path}",
        )
        stream.seek(0)
        return stream
    except BaseException:
        stream.close()
        raise


def _windows_snapshot_directory_identity(path: Path) -> WindowsHandleIdentity:
    handle = _windows_open_path_handle(
        path,
        desired_access=0,
        share_delete=True,
        directory=True,
    )
    try:
        identity = _windows_handle_identity(handle)
        _require(
            (identity.attributes & _FILE_ATTRIBUTE_DIRECTORY) != 0
            and (identity.attributes & _FILE_ATTRIBUTE_REPARSE_POINT) == 0,
            "output parent contains a non-directory or reparse point",
        )
        return identity
    finally:
        _windows_close_handle(handle)


def _snapshot_output_parent_chain(
    repository_root: Path,
    relative_path: str,
) -> tuple[DirectorySnapshot, ...]:
    relative = PurePosixPath(relative_path)
    current = repository_root
    chain: list[DirectorySnapshot] = []
    for index, part in enumerate((None, *relative.parts[:-1])):
        if index > 0:
            _require(part is not None, "output directory component is invalid")
            current = current / part
        try:
            before = os.lstat(current)
        except OSError as exc:
            raise AssemblyError("output parent directory does not exist") from exc
        _require(
            stat.S_ISDIR(before.st_mode) and not _is_reparse_stat(before),
            "output parent contains a non-directory or reparse point",
        )
        windows_identity = (
            _windows_snapshot_directory_identity(current)
            if os.name == "nt"
            else None
        )
        try:
            resolved = current.resolve(strict=True)
            after = os.lstat(current)
        except OSError as exc:
            raise AssemblyError("output parent directory changed") from exc
        _require(
            stat.S_ISDIR(after.st_mode)
            and not _is_reparse_stat(after)
            and (int(before.st_dev), int(before.st_ino))
            == (int(after.st_dev), int(after.st_ino)),
            "output parent directory changed",
        )
        _require(
            resolved == repository_root or _is_relative_to(resolved, repository_root),
            "output parent resolves outside the repository",
        )
        chain.append(
            DirectorySnapshot(
                lexical_path=current,
                resolved_target=resolved,
                device=int(after.st_dev),
                inode=int(after.st_ino),
                volume_serial_number=(
                    windows_identity.volume_serial_number
                    if windows_identity is not None
                    else None
                ),
                file_index=(
                    windows_identity.file_index
                    if windows_identity is not None
                    else None
                ),
            )
        )
    return tuple(chain)


def _verify_output_binding(
    binding: OutputPathBinding,
    *,
    require_target_absent: bool,
) -> None:
    _require(
        binding.repository_root.is_absolute()
        and binding.path
        == binding.repository_root / PurePosixPath(binding.relative_path),
        "output path binding differs",
    )
    current_chain = _snapshot_output_parent_chain(
        binding.repository_root,
        binding.relative_path,
    )
    _require(
        current_chain == binding.parent_chain,
        "output parent directory chain changed",
    )
    if require_target_absent:
        _require(
            not os.path.lexists(binding.path),
            "refusing to overwrite output package",
        )


def _resolve_output_path(
    repository_root: Path,
    value: Path,
) -> OutputPathBinding:
    repository_root = repository_root.resolve(strict=True)
    candidate = value if value.is_absolute() else repository_root / value
    absolute = Path(os.path.abspath(candidate))
    try:
        relative = absolute.relative_to(repository_root)
    except ValueError as exc:
        raise AssemblyError("output path must stay inside the repository") from exc
    _require(
        len(relative.parts) >= 3 and relative.parts[0] in {"tmp", "outputs"},
        "output path must be under tmp/<task-id>/ or outputs/<task-id>/",
    )
    _validate_snapshot_relative_path(relative.as_posix(), "output path")
    _require(not os.path.lexists(absolute), "refusing to overwrite output package")
    binding = OutputPathBinding(
        repository_root=repository_root,
        relative_path=relative.as_posix(),
        path=absolute,
        parent_chain=_snapshot_output_parent_chain(
            repository_root,
            relative.as_posix(),
        ),
    )
    _verify_output_binding(binding, require_target_absent=True)
    return binding


@contextlib.contextmanager
def _lock_output_parent_chain(
    binding: OutputPathBinding,
    *,
    committed_identity: Callable[[], tuple[int, int] | None] | None = None,
    commit_witnessed: Callable[[], bool] | None = None,
    expected_sha256: str | None = None,
    input_snapshots: Mapping[str, FileSnapshot] | None = None,
) -> Any:
    _require(
        os.name == "nt",
        "formal atomic publication requires Windows directory sharing locks",
    )
    handles: list[int] = []
    input_streams: list[Any] = []
    try:
        expected_directories = {
            expected.lexical_path: expected for expected in binding.parent_chain
        }
        if input_snapshots is not None:
            for relative in sorted(
                input_snapshots,
                key=lambda item: item.encode("utf-8"),
            ):
                for expected in _snapshot_output_parent_chain(
                    binding.repository_root,
                    relative,
                ):
                    existing = expected_directories.get(expected.lexical_path)
                    _require(
                        existing is None or existing == expected,
                        "input/output parent directory identity differs",
                    )
                    expected_directories[expected.lexical_path] = expected
        for expected in sorted(
            expected_directories.values(),
            key=lambda item: str(item.lexical_path).encode("utf-8"),
        ):
            handle = _windows_open_path_handle(
                expected.lexical_path,
                desired_access=_FILE_READ_ATTRIBUTES | _DELETE_ACCESS,
                share_delete=False,
                directory=True,
            )
            handles.append(handle)
            identity = _windows_handle_identity(handle)
            _require(
                (identity.attributes & _FILE_ATTRIBUTE_DIRECTORY) != 0
                and (identity.attributes & _FILE_ATTRIBUTE_REPARSE_POINT) == 0,
                "output parent contains a non-directory or reparse point",
            )
            _require(
                identity.volume_serial_number == expected.volume_serial_number
                and identity.file_index == expected.file_index,
                "output parent directory chain changed",
            )
        if input_snapshots is not None:
            for relative in sorted(
                input_snapshots,
                key=lambda item: item.encode("utf-8"),
            ):
                input_streams.append(
                    _windows_open_locked_input_stream(input_snapshots[relative])
                )
        _verify_output_binding(binding, require_target_absent=True)
        if input_snapshots is not None:
            _verify_snapshots_unchanged(
                binding.repository_root,
                input_snapshots,
            )
        yield
    finally:
        active_exception = sys.exc_info()[1]
        close_error: BaseException | None = None
        for stream in reversed(input_streams):
            try:
                stream.close()
            except BaseException as exc:
                if not stream.closed:
                    close_error = exc
        for handle in reversed(handles):
            try:
                _windows_close_handle(handle)
            except AssemblyError as exc:
                if not _windows_handle_is_closed(handle):
                    close_error = exc
        if close_error is not None:
            expected_identity = (
                committed_identity() if committed_identity is not None else None
            )
            final_hash = _bound_final_sha256_if_owned(
                binding,
                expected_identity,
            )
            witnessed = (
                commit_witnessed() if commit_witnessed is not None else False
            )
            if (
                witnessed
                and expected_sha256 is not None
                and final_hash == expected_sha256
            ):
                raise CommittedOutputCleanupError(
                    "output committed but parent handle cleanup failed; "
                    f"final_path={binding.relative_path}; "
                    f"final_sha256={final_hash}; do not retry publication"
                ) from close_error
            message = "pre-commit output parent handle cleanup failed"
            if active_exception is not None:
                message += (
                    " while unwinding another failure; original_failure="
                    + _bounded_exception_summary(active_exception)
                )
            raise AssemblyError(message) from close_error


def _windows_create_exclusive_temporary(
    path: Path,
) -> tuple[Path, int, int, tuple[int, int]]:
    _require(os.name == "nt", "Win32 exclusive temporary creation is unavailable")
    for _ in range(128):
        temporary = path.parent / (
            f".{path.name}.{secrets.token_hex(16)}.tmp"
        )
        handle = _CREATE_FILE_W(
            str(temporary),
            _GENERIC_READ | _GENERIC_WRITE | _DELETE_ACCESS,
            0,
            None,
            _CREATE_NEW,
            _FILE_ATTRIBUTE_NORMAL,
            None,
        )
        value = _windows_handle_value(handle)
        if value == _INVALID_HANDLE_VALUE:
            error = ctypes.get_last_error()
            if error in {_ERROR_FILE_EXISTS, _ERROR_ALREADY_EXISTS}:
                continue
            raise AssemblyError(
                "cannot create exclusive output temporary: "
                f"{ctypes.WinError(error)}"
            )
        try:
            descriptor = msvcrt.open_osfhandle(
                value,
                os.O_RDWR | os.O_BINARY,
            )
        except BaseException as exc:
            close_error: AssemblyError | None = None
            delete_error: OSError | None = None
            try:
                _windows_close_handle(value)
            except AssemblyError as close_exc:
                close_error = close_exc
            if close_error is None or _windows_handle_is_closed(value):
                try:
                    temporary.unlink()
                except OSError as cleanup_exc:
                    delete_error = cleanup_exc
            if delete_error is not None:
                message = "exclusive temp descriptor conversion deletion failed: " + str(
                    delete_error
                )
                if close_error is not None:
                    message += "; handle_cleanup_failure=" + str(close_error)
                raise AssemblyError(message) from delete_error
            if close_error is not None:
                raise AssemblyError(
                    "exclusive temp descriptor conversion handle cleanup failed: "
                    + str(close_error)
                ) from close_error
            if os.path.lexists(temporary):
                raise AssemblyError(
                    "exclusive temp descriptor conversion cleanup left a file"
                ) from exc
            raise
        try:
            opened = os.fstat(descriptor)
            identity = (int(opened.st_dev), int(opened.st_ino))
            handle_identity = _windows_handle_identity(value)
            _require(
                (handle_identity.attributes & _FILE_ATTRIBUTE_DIRECTORY) == 0
                and (
                    handle_identity.attributes
                    & _FILE_ATTRIBUTE_REPARSE_POINT
                )
                == 0,
                "temporary output is not a regular non-reparse file",
            )
        except BaseException as exc:
            close_error: OSError | None = None
            delete_error: OSError | None = None
            try:
                os.close(descriptor)
            except OSError as close_exc:
                close_error = close_exc
            if close_error is None or _windows_handle_is_closed(value):
                try:
                    temporary.unlink()
                except OSError as cleanup_exc:
                    delete_error = cleanup_exc
            if delete_error is not None:
                message = "exclusive temp identity capture deletion failed: " + str(
                    delete_error
                )
                if close_error is not None:
                    message += "; handle_cleanup_failure=" + str(close_error)
                raise AssemblyError(message) from delete_error
            if close_error is not None:
                raise AssemblyError(
                    "exclusive temp identity capture handle cleanup failed: "
                    + str(close_error)
                ) from close_error
            if os.path.lexists(temporary):
                raise AssemblyError(
                    "exclusive temp identity capture cleanup left a file"
                ) from exc
            raise
        return temporary, descriptor, value, identity
    raise AssemblyError("cannot allocate a unique output temporary name")


def _windows_delete_opened_temporary_link(handle: int, path: Path) -> None:
    disposition = _FileDispositionInformationEx(
        flags=(
            _FILE_DISPOSITION_FLAG_DELETE
            | _FILE_DISPOSITION_FLAG_IGNORE_READONLY_ATTRIBUTE
        )
    )
    if not _SET_FILE_INFORMATION_BY_HANDLE(
        wintypes.HANDLE(handle),
        _FILE_DISPOSITION_INFO_EX_CLASS,
        ctypes.byref(disposition),
        ctypes.sizeof(disposition),
    ):
        raise AssemblyError(
            "cannot remove locked output temporary link: "
            f"{ctypes.WinError(ctypes.get_last_error())}"
        )


def _windows_rename_opened_temporary(
    handle: int,
    destination: Path,
) -> None:
    encoded_name = str(destination).encode("utf-16-le")
    name_offset = _FileRenameInformationEx.file_name.offset
    buffer = ctypes.create_string_buffer(
        ctypes.sizeof(_FileRenameInformationEx) + len(encoded_name)
    )
    information = _FileRenameInformationEx.from_buffer(buffer)
    information.flags = 0
    information.root_directory = None
    information.file_name_length = len(encoded_name)
    ctypes.memmove(
        ctypes.addressof(buffer) + name_offset,
        encoded_name,
        len(encoded_name),
    )
    for information_class in (
        _FILE_RENAME_INFO_EX_CLASS,
        _FILE_RENAME_INFO_CLASS,
    ):
        if _SET_FILE_INFORMATION_BY_HANDLE(
            wintypes.HANDLE(handle),
            information_class,
            buffer,
            len(buffer),
        ):
            return
        error = ctypes.get_last_error()
        if information_class != _FILE_RENAME_INFO_EX_CLASS or error != 87:
            raise AssemblyError(
                "atomic output rename failed without overwrite: "
                f"{ctypes.WinError(error)}"
            )
    raise AssemblyError("atomic output rename is unsupported")


def _same_physical_identity(
    value: os.stat_result,
    expected: tuple[int, int],
) -> bool:
    return (int(value.st_dev), int(value.st_ino)) == expected


def _path_is_proven_absent(path: Path) -> bool:
    try:
        os.lstat(path)
    except FileNotFoundError:
        return True
    except OSError as exc:
        if getattr(exc, "winerror", None) in {2, 3}:
            return True
        raise AssemblyError(
            "cannot prove output temporary path is absent"
        ) from exc
    return False


def _unlink_bound_file_if_owned(
    binding: OutputPathBinding,
    path: Path,
    expected_identity: tuple[int, int] | None,
) -> None:
    if not _bound_file_is_owned(binding, path, expected_identity):
        return
    try:
        os.unlink(path)
    except OSError as exc:
        raise AssemblyError(
            "cannot remove owned output temporary: " + str(exc)
        ) from exc


def _bound_file_is_owned(
    binding: OutputPathBinding,
    path: Path,
    expected_identity: tuple[int, int] | None,
) -> bool:
    if expected_identity is None:
        return False
    try:
        _verify_output_binding(binding, require_target_absent=False)
        inspected = os.lstat(path)
    except (AssemblyError, OSError):
        return False
    return (
        stat.S_ISREG(inspected.st_mode)
        and not _is_reparse_stat(inspected)
        and _same_physical_identity(inspected, expected_identity)
    )


def _bound_final_sha256_if_owned(
    binding: OutputPathBinding,
    expected_identity: tuple[int, int] | None,
    stream: Any = None,
) -> str | None:
    if expected_identity is None:
        return None
    if stream is not None and not stream.closed:
        try:
            _verify_output_binding(binding, require_target_absent=False)
            inspected = os.lstat(binding.path)
            opened = os.fstat(stream.fileno())
            if not (
                stat.S_ISREG(inspected.st_mode)
                and not _is_reparse_stat(inspected)
                and _same_physical_identity(inspected, expected_identity)
                and _same_physical_identity(opened, expected_identity)
            ):
                return None
            stream.seek(0)
            return _sha256_bytes(stream.read())
        except (AssemblyError, OSError, ValueError):
            return None
    try:
        snapshot = _snapshot_repository_file(
            binding.repository_root,
            binding.relative_path,
            "published output",
        )
    except (AssemblyError, OSError):
        return None
    if (snapshot.device, snapshot.inode) != expected_identity:
        return None
    return snapshot.sha256


def _write_new_file(
    binding: OutputPathBinding,
    payload: bytes,
    *,
    after_temp_write_hook: Callable[[], None] | None = None,
    before_atomic_rename_hook: Callable[[Path], None] | None = None,
    input_snapshots: Mapping[str, FileSnapshot] | None = None,
) -> None:
    path = binding.path
    expected_sha256 = _sha256_bytes(payload)
    _verify_output_binding(binding, require_target_absent=True)
    _require(path.parent.is_dir(), "output parent directory must already exist")
    temporary: Path | None = None
    temporary_identity: tuple[int, int] | None = None
    temporary_handle: int | None = None
    descriptor: int | None = None
    stream: Any = None
    published = False
    commit_witness = False
    with _lock_output_parent_chain(
        binding,
        committed_identity=lambda: temporary_identity,
        commit_witnessed=lambda: commit_witness,
        expected_sha256=expected_sha256,
        input_snapshots=input_snapshots,
    ):
        try:
            (
                temporary,
                descriptor,
                temporary_handle,
                temporary_identity,
            ) = (
                _windows_create_exclusive_temporary(path)
            )
            stream = os.fdopen(descriptor, "w+b")
            descriptor = None
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
            _verify_output_binding(binding, require_target_absent=True)
            if after_temp_write_hook is not None:
                after_temp_write_hook()
            temporary_stat = os.lstat(temporary)
            _require(
                stat.S_ISREG(temporary_stat.st_mode)
                and not _is_reparse_stat(temporary_stat)
                and _same_physical_identity(temporary_stat, temporary_identity)
                and int(temporary_stat.st_size) == len(payload),
                "temporary output changed before publication",
            )
            stream.seek(0)
            recorded = stream.read()
            _require(
                recorded == payload
                and _sha256_bytes(recorded) == _sha256_bytes(payload),
                "temporary output differs from sealed package bytes",
            )
            if before_atomic_rename_hook is not None:
                before_atomic_rename_hook(temporary)
            _windows_rename_opened_temporary(
                temporary_handle,
                path,
            )
            published = True
            commit_witness = True
            stream.close()
            stream = None
        except BaseException as exc:
            committed_sha256 = _bound_final_sha256_if_owned(
                binding,
                temporary_identity,
                stream,
            )
            absence_error: AssemblyError | None = None
            if not commit_witness and temporary is not None:
                try:
                    temporary_is_absent = _path_is_proven_absent(temporary)
                except AssemblyError as path_exc:
                    temporary_is_absent = False
                    absence_error = path_exc
                if (
                    temporary_is_absent
                    and committed_sha256 == expected_sha256
                ):
                    commit_witness = True
            if descriptor is not None:
                try:
                    os.close(descriptor)
                except OSError:
                    pass
                descriptor = None
            committed = (
                commit_witness and committed_sha256 == expected_sha256
            )
            if committed:
                published = True
                close_error: BaseException | None = None
                if stream is not None and not stream.closed:
                    try:
                        stream.close()
                    except BaseException as close_exc:
                        if not stream.closed:
                            close_error = close_exc
                if stream is not None and stream.closed:
                    stream = None
                if close_error is not None or stream is not None:
                    raise CommittedOutputCleanupError(
                        "output committed but handle cleanup failed; "
                        f"final_path={binding.relative_path}; "
                        f"final_sha256={committed_sha256}; "
                        "do not retry publication"
                    ) from (close_error or exc)
                return
            if published:
                if stream is not None and not stream.closed:
                    try:
                        stream.close()
                    except BaseException:
                        pass
                raise AssemblyError(
                    "output rename completed but final identity and payload "
                    "hash could not be verified; "
                    f"final_path={binding.relative_path}; "
                    f"expected_sha256={expected_sha256}"
                ) from exc
            close_error = None
            delete_error: AssemblyError | None = None
            if stream is not None and not stream.closed:
                if (
                    temporary is not None
                    and temporary_handle is not None
                    and _bound_file_is_owned(
                        binding,
                        temporary,
                        temporary_identity,
                    )
                ):
                    try:
                        _windows_delete_opened_temporary_link(
                            temporary_handle,
                            temporary,
                        )
                    except AssemblyError as cleanup_exc:
                        delete_error = cleanup_exc
                try:
                    stream.close()
                except BaseException as close_exc:
                    if not stream.closed:
                        close_error = close_exc
                if stream.closed:
                    stream = None
            if close_error is not None or stream is not None:
                message = "pre-commit output handle cleanup failed"
                if delete_error is not None:
                    message += "; deletion_failure=" + str(delete_error)
                raise AssemblyError(message) from (close_error or exc)
            if temporary is not None:
                # The CRT stream owns the exclusive Win32 handle. Close it above
                # before falling back to an identity-checked pathname unlink.
                try:
                    _unlink_bound_file_if_owned(
                        binding,
                        temporary,
                        temporary_identity,
                    )
                except AssemblyError as fallback_exc:
                    message = "pre-commit temporary fallback deletion failed: " + str(
                        fallback_exc
                    )
                    if delete_error is not None:
                        message += "; locked_deletion_failure=" + str(delete_error)
                    raise AssemblyError(message) from fallback_exc
                if delete_error is not None and _path_is_proven_absent(temporary):
                    # The fallback removed the owned link; preserve the original
                    # operation failure instead of re-raising a recovered cleanup.
                    delete_error = None
            if delete_error is not None:
                raise AssemblyError(
                    "pre-commit temporary deletion failed: " + str(delete_error)
                ) from delete_error
            leftovers = []
            if temporary is not None and not _path_is_proven_absent(temporary):
                leftovers.append(temporary)
            if leftovers:
                raise AssemblyError(
                    "atomic output cleanup left a bound file: "
                    + ", ".join(str(value) for value in leftovers)
                ) from exc
            if absence_error is not None:
                raise absence_error from exc
            raise


def _synthetic_build_receipt() -> dict[str, Any]:
    receipt = {
        "build_system": "CMake-Ninja",
        "build_configuration": "Debug/debug",
        "build_configuration_id": "N/A",
        "cpu2_build_variant": "debug",
        "cmake_build_type": "Debug",
        "resolved_defines": [
            {"name": "CPU2_USART1_COMMAND_RX_ENABLED", "value": "1"}
        ],
        "init2_branch": "RX_DMA_ENABLED",
        "toolchain_id": {
            "vendor": "Synthetic",
            "name": "Synthetic GCC",
            "version": "1",
            "executable_sha256": _sha256_bytes(b"synthetic-toolchain"),
        },
        "source_hash": "0" * 64,
        "canonical_build_recipe_hash": "0" * 64,
        BUILD_IDENTITY_HASH_FIELD: "0" * 64,
    }
    provisional = _seal(receipt, BUILD_IDENTITY_HASH_FIELD)
    report = _load_capture_module_for_self_test(
        "CMake-Ninja"
    )._synthetic_report(provisional)
    _complete_synthetic_cmake_report(report, provisional)
    receipt["source_hash"] = _sha256_bytes(
        canonical_json_bytes(report["source_manifest"])
    )
    receipt["canonical_build_recipe_hash"] = _sha256_bytes(
        canonical_json_bytes(report["canonical_build_recipe"])
    )
    return _seal(receipt, BUILD_IDENTITY_HASH_FIELD)


def _synthetic_uart_trace_pair(
    port: str,
    build_receipt: Mapping[str, Any],
    reference_build_receipt: Mapping[str, Any],
    reference_build_capture_report_hash: str,
    reference_firmware_artifact_sha256: str,
    sequence: int,
    test_configuration_hash: str,
) -> dict[str, Any]:
    init2_at = 100 + (sequence * 100)
    events = [
        {
            "sequence": "0",
            "offset_from_init2": "10",
            "direction": "RX",
            "event_kind": "BYTES",
            "payload_or_error_hex": f"{sequence + 1:02x}02",
        },
        {
            "sequence": "1",
            "offset_from_init2": "20",
            "direction": "RX",
            "event_kind": "FRAME_BOUNDARY",
            "payload_or_error_hex": "",
        },
    ]
    return {
        "schema_version": _UART_TRACE_BUILDER.INPUT_SCHEMA_VERSION,
        "contract": _UART_TRACE_BUILDER.INPUT_CONTRACT,
        "port": port,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "reference_build_identity_receipt_hash": reference_build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "reference_build_capture_report_hash": (
            reference_build_capture_report_hash
        ),
        "reference_firmware_artifact_sha256": (
            reference_firmware_artifact_sha256
        ),
        "test_configuration_hash": test_configuration_hash,
        "time_domain_receipt": "synthetic-time-domain",
        "timestamp_unit_ns": 1_000_000,
        "counter_width_bits": 64,
        "init2_at": str(init2_at),
        "baseline_effect_deadline": str(init2_at + 200),
        "marker_ready_at": str(init2_at + 80),
        "handoff_complete_at": str(init2_at + 120),
        "spool_capacity": 512,
        "baseline_events": copy.deepcopy(events),
        "candidate_events": copy.deepcopy(events),
        "candidate_spool_samples": [
            {"sequence": "0", "occupancy_bytes": 2},
            {"sequence": "1", "occupancy_bytes": 2},
        ],
    }


def _complete_synthetic_cmake_report(
    report: dict[str, Any],
    build_receipt: Mapping[str, Any],
) -> None:
    for command in report["compile_commands"]:
        command["working_directory"] = "$BUILD"
    report["link_command"] = {"working_directory": "$BUILD"}
    report["post_build_command"] = {"working_directory": "$BUILD"}
    report["canonical_build_recipe"] = _expected_cmake_recipe(
        report,
        build_receipt,
    )


def _synthetic_capture_report(
    build_receipt: Mapping[str, Any],
    evidence_root: Path,
    *,
    artifact_stem: str = "firmware",
) -> dict[str, Any]:
    module = _load_capture_module_for_self_test("CMake-Ninja")
    report = module._synthetic_report(build_receipt)
    _complete_synthetic_cmake_report(report, build_receipt)
    report["artifacts"] = [
        {
            "path": f"$BUILD/{name}",
            "sha256": _sha256_bytes((evidence_root / name).read_bytes()),
            "size_bytes": (evidence_root / name).stat().st_size,
        }
        for name in (
            f"{artifact_stem}.elf",
            f"{artifact_stem}.map",
            f"{artifact_stem}.hex",
            f"{artifact_stem}.bin",
        )
    ]
    return _seal(report, "capture_report_hash")


def _synthetic_async_manifest(
    build_receipt: Mapping[str, Any],
    *,
    generator_binary_sha256: str,
    inventory_input_hash: str,
) -> dict[str, Any]:
    identity_fields = {
        field: copy.deepcopy(build_receipt[field])
        for field in (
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
    }
    entries: list[dict[str, Any]] = []
    for entry_symbol, source_path, peripheral, coverage_id in (
        (
            "ADC_IRQHandler",
            "LTD_MAIN_CPU2/Core/Src/stm32f4xx_it.c",
            "ADC1",
            "ADC",
        ),
        (
            "TIM4_IRQHandler",
            "LTD_MAIN_CPU2/Core/Src/stm32f4xx_it.c",
            "TIM4",
            "TIM4",
        ),
    ):
        entry = {
            "entry_symbol": entry_symbol,
            "source_path": source_path,
            "activation_kind": "VECTOR_SLOT",
            "activation_source_path": source_path,
            "activation_owner_symbol": "g_pfnVectors",
            "activation_ordinal": 0,
            "peripheral_or_stream": peripheral,
            "execution_context": "IRQ",
            "priority": "synthetic-priority",
            "queue_capacity": "synthetic-bounded-capacity",
            "wcet_or_max_dispatch_latency": "synthetic-bounded-latency",
            "pre_early_action": "PRE_EARLY_SUPPRESS",
            "ordinary_action": "ordinary-compatible-dispatch",
            "gated_action": "safety-domain-dispatch",
            "allowed_side_effects": ["synthetic-bounded-side-effect"],
            "allowed_callees": ["SyntheticAsync_Dispatch"],
            "owner_generation_receipt": "synthetic-owner-generation",
            "trip_policy": "trip-before-return",
            "coverage_ids": [coverage_id],
            "build_identity_receipt_hash": build_receipt[
                BUILD_IDENTITY_HASH_FIELD
            ],
            "cube_mx_hook": "synthetic-user-code-hook",
            "compiled_object": {
                "source_path": source_path,
                "logical_object_path": "$BUILD/a.obj",
                "object_sha256": "a" * 64,
                "size_bytes": 1,
            },
            "linked_symbol": {
                "name": entry_symbol,
                "binding": "GLOBAL",
                "type": "FUNC",
            },
            "activation_evidence": [
                {
                    "evidence_kind": "SYNTHETIC_ONLY",
                    "entry_symbol": entry_symbol,
                }
            ],
            **copy.deepcopy(identity_fields),
        }
        entries.append(entry)
    entries.sort(
        key=lambda entry: (
            entry["entry_symbol"],
            entry["source_path"],
            entry["peripheral_or_stream"],
        )
    )
    envelope = {
        "schema_version": 2,
        "generator_id": "synthetic-async-inventory-generator",
        "generator_version": "1",
        "generator_binary_sha256": generator_binary_sha256,
        "inventory_input_hash": inventory_input_hash,
        "build_identity_receipt_hash": build_receipt[
            BUILD_IDENTITY_HASH_FIELD
        ],
        "entry_count": len(entries),
        "entries_hash": _sha256_bytes(canonical_json_bytes(entries)),
        "manifest_hash": "0" * 64,
    }
    manifest = {"envelope": envelope, "entries": entries}
    _reseal_async_manifest(manifest)
    return manifest


def _synthetic_async_domain_contract(
    manifest: Mapping[str, Any],
    *,
    machine_inventory_sources: Sequence[str],
    manifest_generator_path: str,
    provenance_verifier_execution_source_sha256: str,
) -> dict[str, Any]:
    return {
        "inventorySourceClasses": ["synthetic source inventory"],
        "machineInventorySourceFields": list(
            ASYNC_MACHINE_INVENTORY_SOURCE_FIELD_ORDER
        ),
        "machineInventorySources": list(machine_inventory_sources),
        "machineInventoryCanonicalization": ASYNC_MACHINE_INVENTORY_CANONICALIZATION,
        "manifestGenerator": {
            "status": "approved",
            "path": manifest_generator_path,
            "id": manifest["envelope"]["generator_id"],
            "version": manifest["envelope"]["generator_version"],
            "executionSourceSha256": manifest["envelope"][
                "generator_binary_sha256"
            ],
        },
        "formalProvenanceVerifier": {
            "status": "implemented_not_approved",
            "path": ASYNC_PROVENANCE_VERIFIER_PATH,
            "id": ASYNC_PROVENANCE_VERIFIER_ID,
            "version": ASYNC_PROVENANCE_VERIFIER_VERSION,
            "executionSourceSha256": (
                provenance_verifier_execution_source_sha256
            ),
        },
        "manifestFields": sorted(ASYNC_MANIFEST_ENTRY_FIELDS),
        "manifestEnvelope": {
            "name": ASYNC_MANIFEST_ENVELOPE_NAME,
            "fields": list(ASYNC_MANIFEST_ENVELOPE_FIELD_ORDER),
            "canonicalization": ASYNC_MANIFEST_ENVELOPE_CANONICALIZATION,
        },
        "manifestStatus": ASYNC_MANIFEST_STATUS_SYNTHETIC_ONLY,
        "allowedExecutionContexts": ["IRQ"],
        "approvedHookInventoryFields": sorted(
            ASYNC_APPROVED_HOOK_INVENTORY_FIELDS
        ),
        "minimumCoverageIds": ["ADC", "TIM4"],
        "approvedHookInventory": [
            {
                field: copy.deepcopy(entry[field])
                for field in ASYNC_APPROVED_HOOK_INVENTORY_FIELDS
            }
            for entry in manifest["entries"]
        ],
    }


def _reseal_async_manifest(manifest: dict[str, Any]) -> None:
    entries = manifest["entries"]
    envelope = manifest["envelope"]
    envelope["entries_hash"] = _sha256_bytes(canonical_json_bytes(entries))
    envelope_without_manifest_hash = {
        key: value
        for key, value in envelope.items()
        if key != "manifest_hash"
    }
    envelope["manifest_hash"] = _sha256_bytes(
        canonical_json_bytes(
            {
                "envelope": envelope_without_manifest_hash,
                "entries": entries,
            }
        )
    )


def _build_formal_vector_self_test_fixture(
    repository_root: Path,
    evidence_root: Path,
    build_receipt: dict[str, Any],
) -> FormalAsyncSelfTestFixture:
    generator_relative = (
        "LTD_MAIN_CPU2/tests/safety/tools/"
        "generate_async_manifest.py"
    )
    verifier_relative = ASYNC_PROVENANCE_VERIFIER_PATH
    host_tool_root = Path(__file__).resolve().parent
    tool_payloads = {
        generator_relative: (host_tool_root / "generate_async_manifest.py").read_bytes(),
        verifier_relative: (host_tool_root / "arm_async_provenance.py").read_bytes(),
    }
    for relative, payload in tool_payloads.items():
        target = repository_root / PurePosixPath(relative)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(payload)

    snapshots: dict[str, FileSnapshot] = {}

    def snapshot(relative: str, label: str) -> FileSnapshot:
        value = _snapshot_repository_file(repository_root, relative, label)
        snapshots[relative] = value
        return value

    generator_snapshot = snapshot(generator_relative, "formal generator fixture")
    verifier_snapshot = snapshot(verifier_relative, "formal verifier fixture")
    entry_source = "LTD_MAIN_CPU2/Core/Src/a.c"
    activation_source = "LTD_MAIN_CPU2/Core/Src/b.c"
    hook = {
        "activation_kind": "VECTOR_SLOT",
        "activation_ordinal": 3,
        "activation_owner_symbol": "g_vectors",
        "activation_source_path": activation_source,
        "allowed_callees": ["SafetyEntry"],
        "allowed_side_effects": ["synthetic_vector_dispatch"],
        "coverage_ids": ["ADC"],
        "cube_mx_hook": "synthetic startup vector",
        "entry_symbol": "SafetyEntry",
        "execution_context": "IRQ",
        "gated_action": "dispatch synthetic safety event",
        "ordinary_action": "dispatch synthetic ordinary event",
        "owner_generation_receipt": "synthetic generation receipt",
        "peripheral_or_stream": "synthetic vector slot 3",
        "pre_early_action": "hard inhibit",
        "priority": "synthetic priority",
        "queue_capacity": "one fixed event",
        "source_path": entry_source,
        "trip_policy": "trip before return",
        "wcet_or_max_dispatch_latency": "synthetic bounded latency",
    }
    async_node = {
        "inventorySourceClasses": ["synthetic startup vector"],
        "machineInventorySourceFields": list(
            ASYNC_MACHINE_INVENTORY_SOURCE_FIELD_ORDER
        ),
        "machineInventorySources": [entry_source, activation_source],
        "machineInventoryCanonicalization": ASYNC_MACHINE_INVENTORY_CANONICALIZATION,
        "manifestGenerator": {
            "status": "approved",
            "path": generator_relative,
            "id": "a0_async_manifest_generator",
            "version": "1",
            "executionSourceSha256": generator_snapshot.sha256,
        },
        "formalProvenanceVerifier": {
            "status": "approved",
            "path": verifier_relative,
            "id": ASYNC_PROVENANCE_VERIFIER_ID,
            "version": ASYNC_PROVENANCE_VERIFIER_VERSION,
            "executionSourceSha256": verifier_snapshot.sha256,
        },
        "manifestFields": sorted(ASYNC_MANIFEST_ENTRY_FIELDS),
        "manifestEnvelope": {
            "name": ASYNC_MANIFEST_ENVELOPE_NAME,
            "fields": list(ASYNC_MANIFEST_ENVELOPE_FIELD_ORDER),
            "canonicalization": ASYNC_MANIFEST_ENVELOPE_CANONICALIZATION,
        },
        "manifestStatus": ASYNC_MANIFEST_STATUS_FORMAL_APPROVED,
        "allowedExecutionContexts": ["IRQ"],
        "approvedHookInventoryFields": sorted(
            ASYNC_APPROVED_HOOK_INVENTORY_FIELDS
        ),
        "minimumCoverageIds": ["ADC"],
        "approvedHookInventory": [hook],
    }
    contract = _extract_async_manifest_contract(
        {"targetArchitecture": {"asyncDomainContract": async_node}}
    )
    verifier = _execute_authorized_formal_async_module(
        contract,
        snapshots,
        "provenance_verifier",
        "formal_fixture_verifier",
    )
    build_fixture = getattr(verifier, "build_synthetic_fixture", None)
    verify = getattr(verifier, "verify_async_provenance", None)
    _require(
        callable(build_fixture) and callable(verify),
        "formal verifier fixture API changed",
    )
    entry_object, activation_object, final_elf, final_map, descriptor = build_fixture(
        "VECTOR_SLOT"
    )
    entry_logical = str(descriptor["entry_object_logical_path"])
    activation_logical = str(descriptor["activation_object_logical_path"])
    descriptor = {
        **descriptor,
        "entry_source_path": entry_source,
        "activation_source_path": activation_source,
    }
    source_payloads = {
        entry_source: b"void SafetyEntry(void) {}\n",
        activation_source: b"void SyntheticVectorOwner(void) {}\n",
    }
    for relative, payload in source_payloads.items():
        source = repository_root / PurePosixPath(relative)
        source.parent.mkdir(parents=True, exist_ok=True)
        source.write_bytes(payload)
        snapshot(relative, f"formal source fixture {relative}")

    entry_object_relative = "outputs/synthetic/formal-entry.obj"
    activation_object_relative = "outputs/synthetic/formal-activation.obj"
    final_elf_relative = "outputs/synthetic/formal-firmware.elf"
    final_map_relative = "outputs/synthetic/formal-firmware.map"
    for relative, payload, label in (
        (entry_object_relative, entry_object, "formal entry object fixture"),
        (
            activation_object_relative,
            activation_object,
            "formal activation object fixture",
        ),
        (final_elf_relative, final_elf, "formal final ELF fixture"),
        (final_map_relative, final_map, "formal final MAP fixture"),
    ):
        path = repository_root / PurePosixPath(relative)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(payload)
        snapshot(relative, label)

    entry_snapshot = snapshots[entry_object_relative]
    activation_snapshot = snapshots[activation_object_relative]
    final_elf_snapshot = snapshots[final_elf_relative]
    compiled_objects = {
        entry_source: {
            "source_path": entry_source,
            "logical_object_path": entry_logical,
            "object_sha256": entry_snapshot.sha256,
            "size_bytes": entry_snapshot.size,
        },
        activation_source: {
            "source_path": activation_source,
            "logical_object_path": activation_logical,
            "object_sha256": activation_snapshot.sha256,
            "size_bytes": activation_snapshot.size,
        },
    }
    result = verify(
        entry_object,
        activation_object,
        final_elf,
        final_map,
        descriptor,
    )
    _require(isinstance(result, dict), "formal verifier fixture returned non-object")
    bound_evidence = [
        {
            "evidence_kind": "PROVENANCE_INPUT_BINDING",
            "activation_object": copy.deepcopy(result["activation_object"]),
            "final_elf": copy.deepcopy(result["final_elf"]),
            "final_map": copy.deepcopy(result["final_map"]),
            "verifier": {
                "path": verifier_relative,
                "sha256": verifier_snapshot.sha256,
                "size_bytes": verifier_snapshot.size,
            },
        },
        *copy.deepcopy(result["activation_evidence"]),
    ]
    generator_input = {
        "schema_version": 1,
        "generator_binary_sha256": generator_snapshot.sha256,
        "inventory_input_hash": _machine_inventory_input_hash(
            contract,
            snapshots,
        ),
        "build_identity_receipt": copy.deepcopy(build_receipt),
        "approved_hook_inventory": [copy.deepcopy(hook)],
        "compiled_objects": [copy.deepcopy(compiled_objects[entry_source])],
        "provenance_records": [
            {
                "entry_symbol": hook["entry_symbol"],
                "linked_symbol": copy.deepcopy(result["linked_symbol"]),
                "activation_evidence": bound_evidence,
            }
        ],
    }
    generator = _execute_authorized_formal_async_module(
        contract,
        snapshots,
        "manifest_generator",
        "formal_fixture_generator",
    )
    generate_manifest = getattr(generator, "generate_manifest", None)
    _require(callable(generate_manifest), "formal generator fixture API changed")
    manifest = generate_manifest(generator_input)
    _require(isinstance(manifest, dict), "formal generator fixture returned non-object")
    manifest_relative = "outputs/synthetic/formal-async-manifest.json"
    _write_json(repository_root / PurePosixPath(manifest_relative), manifest)
    manifest_snapshot = snapshot(manifest_relative, "formal async manifest fixture")
    manifest_hash, parsed_manifest = _validate_async_manifest(
        manifest_snapshot,
        build_receipt,
        snapshots,
        contract,
    )
    _require(
        manifest_hash == manifest["envelope"]["manifest_hash"]
        and parsed_manifest == manifest,
        "formal async manifest fixture validation differs",
    )
    package = {
        "artifact_paths": {
            "elf": final_elf_relative,
            "map": final_map_relative,
        },
        "async_object_paths": [
            {
                "logical_object_path": entry_logical,
                "artifact_path": entry_object_relative,
            },
            {
                "logical_object_path": activation_logical,
                "artifact_path": activation_object_relative,
            },
        ],
    }
    return FormalAsyncSelfTestFixture(
        package=package,
        manifest=manifest,
        build_receipt=build_receipt,
        capture_compiled_objects=compiled_objects,
        snapshots=snapshots,
        contract=contract,
    )


def _create_test_reparse_directory(target: Path, link: Path) -> bool:
    if os.name == "nt":
        completed = subprocess.run(
            ["cmd.exe", "/d", "/c", "mklink", "/J", str(link), str(target)],
            check=False,
            capture_output=True,
        )
        return completed.returncode == 0 and link.exists()
    try:
        os.symlink(target, link, target_is_directory=True)
    except OSError:
        return False
    return link.is_symlink()


def _remove_test_reparse_directory(path: Path) -> None:
    if os.name == "nt":
        path.rmdir()
    else:
        path.unlink()


def _write_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(canonical_json_bytes(value))


def _expect_rejected(
    label: str,
    action: Callable[[], None],
    expected_message: str,
) -> None:
    try:
        action()
    except (AssemblyError, ReceiptContractError) as exc:
        _require(
            expected_message in str(exc),
            f"{label} hit an unexpected invariant: {exc}",
        )
        return
    raise AssertionError(f"synthetic assembler mutation was accepted: {label}")


def run_self_tests() -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Run synthetic assembly and exact fail-closed mutations."""

    formal_assemble_document_from_paths = globals()[
        "assemble_document_from_paths"
    ]

    def assemble_document_from_paths(
        repository_root: Path,
        matrix_path: Path,
        staging_manifest_path: Path,
        *,
        post_seal_hook: Callable[[], None] | None = None,
        output_binding: OutputPathBinding | None = None,
        before_publication_lock_hook: Callable[[], None] | None = None,
        during_publication_lock_hook: Callable[[Path], None] | None = None,
    ) -> tuple[dict[str, Any], bytes, int]:
        return formal_assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_manifest_path,
            post_seal_hook=post_seal_hook,
            output_binding=output_binding,
            before_publication_lock_hook=before_publication_lock_hook,
            during_publication_lock_hook=during_publication_lock_hook,
            _allow_synthetic_async_provenance=True,
        )

    positive_labels: list[str] = []
    negative_labels: list[str] = []
    with tempfile.TemporaryDirectory(prefix="a0-identity-assembler-") as raw_root:
        repository_root = Path(raw_root).resolve(strict=True)
        evidence_root = repository_root / "outputs" / "synthetic"
        evidence_root.mkdir(parents=True, exist_ok=True)
        build_receipt = _synthetic_build_receipt()
        build_receipt_path = evidence_root / "build-receipt.json"
        _write_json(build_receipt_path, build_receipt)
        reference_build_receipt = copy.deepcopy(build_receipt)
        reference_build_receipt["toolchain_id"] = {
            "vendor": "Synthetic",
            "name": "Synthetic GCC",
            "version": "reference-1",
            "executable_sha256": _sha256_bytes(
                b"synthetic-reference-toolchain"
            ),
        }
        reference_build_receipt = _seal(
            reference_build_receipt,
            BUILD_IDENTITY_HASH_FIELD,
        )
        reference_build_receipt_path = (
            evidence_root / "reference-build-receipt.json"
        )
        _write_json(reference_build_receipt_path, reference_build_receipt)
        builder_fixture_path = (
            repository_root
            / PurePosixPath(_UART_TRACE_BUILDER.TOOL_REPOSITORY_PATH)
        )
        builder_fixture_path.parent.mkdir(parents=True, exist_ok=True)
        builder_fixture_path.write_bytes(_UART_TRACE_BUILDER_SOURCE_PAYLOAD)
        contract_fixture_path = (
            repository_root / PurePosixPath(RECEIPT_CONTRACT_REPOSITORY_PATH)
        )
        contract_fixture_path.write_bytes(_CONTRACT_SOURCE_PAYLOAD)
        capture_fixture_paths: dict[str, Path] = {}
        for build_system, relative_path in (
            CAPTURE_VALIDATOR_REPOSITORY_PATHS.items()
        ):
            capture_fixture_path = repository_root / PurePosixPath(relative_path)
            capture_fixture_path.write_bytes(
                CAPTURE_VALIDATOR_SOURCE_PAYLOADS[build_system]
            )
            capture_fixture_paths[build_system] = capture_fixture_path
        payloads = {
            "firmware.elf": b"\x7fELFsynthetic-elf",
            "firmware.map": b"synthetic-map\n",
            "firmware.hex": b":00000001FF\n",
            "firmware.bin": b"\x01\x02synthetic-bin",
            "reference-firmware.elf": b"\x7fELFsynthetic-reference-elf",
            "reference-firmware.map": b"synthetic-reference-map\n",
            "reference-firmware.hex": b":00000001FF\n",
            "reference-firmware.bin": b"\x03\x04synthetic-reference-bin",
            "build.log": b"synthetic-build-log",
            "test.log": b"synthetic-test-log",
        }
        for name, payload in payloads.items():
            (evidence_root / name).write_bytes(payload)
        capture_report = _synthetic_capture_report(
            build_receipt,
            evidence_root,
        )
        capture_report_path = evidence_root / "capture-report.json"
        _write_json(capture_report_path, capture_report)
        reference_capture_report = _synthetic_capture_report(
            reference_build_receipt,
            evidence_root,
            artifact_stem="reference-firmware",
        )
        reference_capture_report_path = (
            evidence_root / "reference-capture-report.json"
        )
        _write_json(
            reference_capture_report_path,
            reference_capture_report,
        )
        reference_firmware_artifact_path = (
            evidence_root / "reference-firmware.elf"
        )
        test_configuration_payload = (
            b'{"fixture":"startup-uart-reference-provenance-v2"}\n'
        )
        test_configuration_path = evidence_root / "uart-test-configuration.json"
        test_configuration_path.write_bytes(test_configuration_payload)
        test_configuration_hash = _sha256_bytes(test_configuration_payload)
        generic_configuration_payload = b'{"fixture":"generic-evidence-v1"}\n'
        generic_configuration_path = (
            evidence_root / "generic-test-configuration.json"
        )
        generic_configuration_path.write_bytes(generic_configuration_payload)
        generic_configuration_hash = _sha256_bytes(
            generic_configuration_payload
        )
        trace_pair_paths: dict[str, str] = {}
        comparison_report_paths: dict[str, str] = {}
        expected_uart_receipts: dict[str, dict[str, Any]] = {}
        expected_uart_reports: dict[str, dict[str, Any]] = {}
        for index, port in enumerate(STARTUP_UART_PORT_ORDER):
            trace_pair = _synthetic_uart_trace_pair(
                port,
                build_receipt,
                reference_build_receipt,
                reference_capture_report["capture_report_hash"],
                _sha256_bytes(reference_firmware_artifact_path.read_bytes()),
                index,
                test_configuration_hash,
            )
            trace_path = evidence_root / f"{port.lower()}-trace-pair.json"
            _write_json(trace_path, trace_pair)
            receipt, report = build_trace_comparison_from_payloads(
                trace_path.read_bytes(),
                build_receipt_path.read_bytes(),
                reference_build_receipt_path.read_bytes(),
            )
            report_path = evidence_root / f"{port.lower()}-comparison-report.json"
            report_path.write_bytes(
                _UART_TRACE_BUILDER._canonical_json_bytes(report) + b"\n"
            )
            trace_pair_paths[port] = trace_path.relative_to(
                repository_root
            ).as_posix()
            comparison_report_paths[port] = report_path.relative_to(
                repository_root
            ).as_posix()
            expected_uart_receipts[port] = receipt
            expected_uart_reports[port] = report
        async_source_path = (
            repository_root
            / "LTD_MAIN_CPU2/Core/Src/stm32f4xx_it.c"
        )
        async_source_path.parent.mkdir(parents=True, exist_ok=True)
        async_source_payload = (
            b"void ADC_IRQHandler(void) {}\n"
            b"void TIM4_IRQHandler(void) {}\n"
        )
        async_source_path.write_bytes(async_source_payload)
        async_source_relative = async_source_path.relative_to(
            repository_root
        ).as_posix()
        generator_path = evidence_root / "synthetic-async-generator.py"
        generator_payload = b"#!/usr/bin/env python3\n# synthetic generator\n"
        generator_path.write_bytes(generator_payload)
        generator_relative = generator_path.relative_to(repository_root).as_posix()
        provenance_verifier_execution_source_sha256 = _sha256_bytes(
            (Path(__file__).resolve().parent / "arm_async_provenance.py").read_bytes()
        )
        inventory_input_hash = _sha256_bytes(
            canonical_json_bytes(
                [
                    {
                        "path": async_source_relative,
                        "sha256": _sha256_bytes(async_source_payload),
                        "size_bytes": len(async_source_payload),
                    }
                ]
            )
        )
        async_manifest_path = evidence_root / "async-manifest.json"
        async_manifest = _synthetic_async_manifest(
            build_receipt,
            generator_binary_sha256=_sha256_bytes(generator_payload),
            inventory_input_hash=inventory_input_hash,
        )
        _write_json(async_manifest_path, async_manifest)
        coverage = [
            {
                "evidence_id": "A0-synthetic",
                "batch": "A0",
                "gate": "feasibilityGate",
                "evidence_kind": STARTUP_UART_TRACE_EVIDENCE_KIND,
                "requirements": ["REQ-SAFETY-MEAS-005"],
                "test_configuration_path": (
                    test_configuration_path.relative_to(
                        repository_root
                    ).as_posix()
                ),
                "test_configuration_hash": test_configuration_hash,
            },
            {
                "evidence_id": "Z0-synthetic-log",
                "batch": "A0",
                "gate": "feasibilityGate",
                "evidence_kind": "host_test_log",
                "requirements": ["REQ-SAFETY-MEAS-005"],
                "test_configuration_path": (
                    generic_configuration_path.relative_to(
                        repository_root
                    ).as_posix()
                ),
                "test_configuration_hash": generic_configuration_hash,
            },
        ]
        selector = {
            "build_system": "CMake-Ninja",
            "build_configuration_id": "N/A",
            "cpu2_build_variant": "debug",
            "cmake_build_type": "Debug",
            "build_identity_receipt_hash": build_receipt[
                BUILD_IDENTITY_HASH_FIELD
            ],
        }
        approved_binding = build_decision20_approval_binding(
            "approved",
            [selector],
            coverage,
        )
        matrix = {
            "targetArchitecture": {
                "buildIdentityContract": {
                    "decision20ApprovalBinding": approved_binding,
                    "decision20IdentitySelectorFields": list(
                        DECISION20_IDENTITY_SELECTOR_FIELD_ORDER
                    ),
                    "receiptFields": sorted(
                        _CONTRACT.BUILD_IDENTITY_FIELDS
                        - {BUILD_IDENTITY_HASH_FIELD}
                    ),
                    "receiptIdentity": BUILD_IDENTITY_HASH_FIELD,
                    "plannedIdentitySet": {
                        "fields": sorted(_CONTRACT.PLANNED_IDENTITY_SET_FIELDS)
                    },
                    "startupUartCompatibilitySet": {
                        "fields": sorted(_CONTRACT.STARTUP_UART_SET_FIELDS)
                    },
                    "testEvidenceIndex": {
                        "fields": sorted(_CONTRACT.TEST_EVIDENCE_INDEX_FIELDS),
                        "entryFields": sorted(
                            _CONTRACT.TEST_EVIDENCE_ENTRY_FIELDS
                        ),
                    },
                    "artifactReceipt": {
                        "fields": sorted(
                            _CONTRACT.BUILD_ARTIFACT_RECEIPT_FIELDS
                        )
                    },
                    "postSealEvidenceBinding": {
                        "fields": sorted(
                            _CONTRACT.POST_SEAL_EVIDENCE_BINDING_FIELDS
                        )
                    },
                    "hostOnlyEvidencePackageAssembler": {
                        "formalBootstrapExecutionSourceClosure": {
                            "loader": (
                                FORMAL_BOOTSTRAP_EXECUTION_SOURCE_CLOSURE_LOADER
                            ),
                            "dependencyPathsAndSha256": sorted(
                                [
                                    {
                                        "path": relative_path,
                                        "sha256": _sha256_bytes(payload),
                                    }
                                    for relative_path, payload in (
                                        FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PAYLOADS.items()
                                    )
                                ],
                                key=lambda item: item["path"].encode("utf-8"),
                            ),
                            "trustedRuntimeBoundary": (
                                FORMAL_BOOTSTRAP_EXECUTION_SOURCE_TRUSTED_RUNTIME_BOUNDARY
                            ),
                            "authorizationOrder": (
                                FORMAL_BOOTSTRAP_EXECUTION_SOURCE_AUTHORIZATION_ORDER
                            ),
                        }
                    },
                },
                "bootAndOrdinaryInitContract": {
                    "startupUartCompatibilityContract": {
                        "formalComparisonBindingStatus": (
                            STARTUP_UART_FORMAL_BINDING_STATUS
                        ),
                        "formalComparisonBindingRule": (
                            STARTUP_UART_FORMAL_BINDING_RULE
                        ),
                        "formalReplayExecutionClosure": {
                            "loader": STARTUP_UART_EXECUTION_CLOSURE_LOADER,
                            "dependencyPathsAndSha256": sorted(
                                [
                                    {
                                        "path": (
                                            RECEIPT_CONTRACT_REPOSITORY_PATH
                                        ),
                                        "sha256": _CONTRACT_SOURCE_SHA256,
                                    },
                                    {
                                        "path": (
                                            _UART_TRACE_BUILDER.TOOL_REPOSITORY_PATH
                                        ),
                                        "sha256": (
                                            _UART_TRACE_BUILDER_SOURCE_SHA256
                                        ),
                                    },
                                ],
                                key=lambda item: item["path"].encode("utf-8"),
                            ),
                            "trustedRuntimeBoundary": (
                                STARTUP_UART_EXECUTION_TRUSTED_RUNTIME_BOUNDARY
                            ),
                            "authorizationOrder": (
                                STARTUP_UART_EXECUTION_AUTHORIZATION_ORDER
                            ),
                        },
                        "hostOnlyTraceReceiptBuilder": {
                            "toolId": _UART_TRACE_BUILDER.TOOL_ID,
                            "toolVersion": _UART_TRACE_BUILDER.TOOL_VERSION,
                            "toolPath": _UART_TRACE_BUILDER.TOOL_REPOSITORY_PATH,
                            "toolBinarySha256": (
                                _UART_TRACE_BUILDER.MODULE_IMPORT_SOURCE_SHA256
                            ),
                            "inputContract": _UART_TRACE_BUILDER.INPUT_CONTRACT,
                            "inputSchemaVersion": (
                                _UART_TRACE_BUILDER.INPUT_SCHEMA_VERSION
                            ),
                            "reportSchemaVersion": (
                                _UART_TRACE_BUILDER.REPORT_SCHEMA_VERSION
                            ),
                        },
                    }
                },
                "asyncDomainContract": _synthetic_async_domain_contract(
                    async_manifest,
                    machine_inventory_sources=[async_source_relative],
                    manifest_generator_path=generator_relative,
                    provenance_verifier_execution_source_sha256=(
                        provenance_verifier_execution_source_sha256
                    ),
                ),
            }
        }
        matrix_path = evidence_root / "matrix.json"
        _write_json(matrix_path, matrix)
        uart_evidence_artifact_paths = sorted(
            [
                test_configuration_path.relative_to(repository_root).as_posix(),
                reference_build_receipt_path.relative_to(
                    repository_root
                ).as_posix(),
                reference_capture_report_path.relative_to(
                    repository_root
                ).as_posix(),
                reference_firmware_artifact_path.relative_to(
                    repository_root
                ).as_posix(),
                *trace_pair_paths.values(),
                *comparison_report_paths.values(),
            ],
            key=lambda item: item.encode("utf-8"),
        )
        staging = {
            "schema_version": STAGING_MANIFEST_SCHEMA_VERSION,
            "packages": [
                {
                    "build_receipt_path": build_receipt_path.relative_to(
                        repository_root
                    ).as_posix(),
                    "build_capture_report_path": capture_report_path.relative_to(
                        repository_root
                    ).as_posix(),
                    "startup_uart_trace_binding": {
                        "evidence_id": "A0-synthetic",
                        "test_configuration_path": (
                            test_configuration_path.relative_to(
                                repository_root
                            ).as_posix()
                        ),
                        "reference_build_receipt_path": (
                            reference_build_receipt_path.relative_to(
                                repository_root
                            ).as_posix()
                        ),
                        "reference_build_capture_report_path": (
                            reference_capture_report_path.relative_to(
                                repository_root
                            ).as_posix()
                        ),
                        "reference_firmware_artifact_path": (
                            reference_firmware_artifact_path.relative_to(
                                repository_root
                            ).as_posix()
                        ),
                        "trace_pair_paths": trace_pair_paths,
                        "comparison_report_paths": comparison_report_paths,
                    },
                    "evidence_entries": [
                        {
                            "evidence_id": "A0-synthetic",
                            "batch": "A0",
                            "gate": "feasibilityGate",
                            "evidence_kind": STARTUP_UART_TRACE_EVIDENCE_KIND,
                            "result": "passed",
                            "artifact_paths": uart_evidence_artifact_paths,
                            "requirements": ["REQ-SAFETY-MEAS-005"],
                            "test_configuration_path": (
                                test_configuration_path.relative_to(
                                    repository_root
                                ).as_posix()
                            ),
                            "test_configuration_hash": test_configuration_hash,
                        },
                        {
                            "evidence_id": "Z0-synthetic-log",
                            "batch": "A0",
                            "gate": "feasibilityGate",
                            "evidence_kind": "host_test_log",
                            "result": "passed",
                            "artifact_paths": [
                                generic_configuration_path.relative_to(
                                    repository_root
                                ).as_posix(),
                                (evidence_root / "test.log")
                                .relative_to(repository_root)
                                .as_posix()
                            ],
                            "requirements": ["REQ-SAFETY-MEAS-005"],
                            "test_configuration_path": (
                                generic_configuration_path.relative_to(
                                    repository_root
                                ).as_posix()
                            ),
                            "test_configuration_hash": generic_configuration_hash,
                        }
                    ],
                    "artifact_paths": {
                        "elf": (evidence_root / "firmware.elf")
                        .relative_to(repository_root)
                        .as_posix(),
                        "map": (evidence_root / "firmware.map")
                        .relative_to(repository_root)
                        .as_posix(),
                        "hex": (evidence_root / "firmware.hex")
                        .relative_to(repository_root)
                        .as_posix(),
                        "bin": (evidence_root / "firmware.bin")
                        .relative_to(repository_root)
                        .as_posix(),
                        "build_log": (evidence_root / "build.log")
                        .relative_to(repository_root)
                        .as_posix(),
                        "async_manifest": (
                            evidence_root / "async-manifest.json"
                        )
                        .relative_to(repository_root)
                        .as_posix(),
                    },
                    "async_object_paths": [],
                }
            ],
        }
        staging_path = evidence_root / "staging.json"
        _write_json(staging_path, staging)
        document, package_bytes, bound_file_count = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
        )
        positive_labels.append("synthetic_only_contract_package_assembled")
        assembled_package = document["packages"][0]
        assembled_uart_receipts = assembled_package["uart_receipts"]
        _require(
            [receipt["port"] for receipt in assembled_uart_receipts]
            == list(STARTUP_UART_PORT_ORDER),
            "synthetic startup UART receipt order differs",
        )
        positive_labels.append("synthetic_startup_uart_trace_binding_valid")
        assembled_evidence_entry = assembled_package["evidence_index"][
            "sorted_evidence_entries"
        ][0]
        indexed_artifacts = {
            artifact["path"]: artifact["sha256"]
            for artifact in assembled_evidence_entry[
                "artifact_paths_and_sha256"
            ]
        }
        required_uart_paths = {
            test_configuration_path.relative_to(repository_root).as_posix(),
            reference_build_receipt_path.relative_to(
                repository_root
            ).as_posix(),
            reference_capture_report_path.relative_to(
                repository_root
            ).as_posix(),
            reference_firmware_artifact_path.relative_to(
                repository_root
            ).as_posix(),
            *trace_pair_paths.values(),
            *comparison_report_paths.values(),
        }
        _require(
            required_uart_paths <= set(indexed_artifacts),
            "synthetic UART raw artifacts are absent from the evidence index",
        )
        positive_labels.append("synthetic_startup_uart_raw_artifacts_indexed")
        _require(
            all(
                receipt["reference_build_identity_receipt_hash"]
                == reference_build_receipt[BUILD_IDENTITY_HASH_FIELD]
                and receipt["reference_build_capture_report_hash"]
                == reference_capture_report["capture_report_hash"]
                and receipt["reference_firmware_artifact_sha256"]
                == _sha256_bytes(reference_firmware_artifact_path.read_bytes())
                for receipt in assembled_uart_receipts
            )
            and assembled_package["uart_set"][
                "reference_build_identity_receipt_hash"
            ]
            == reference_build_receipt[BUILD_IDENTITY_HASH_FIELD]
            and assembled_package["uart_set"][
                "reference_build_capture_report_hash"
            ]
            == reference_capture_report["capture_report_hash"]
            and assembled_package["uart_set"][
                "reference_firmware_artifact_sha256"
            ]
            == _sha256_bytes(reference_firmware_artifact_path.read_bytes()),
            "synthetic startup UART reference provenance differs",
        )
        positive_labels.append(
            "synthetic_startup_uart_reference_provenance_bound"
        )
        _require(
            all(
                _load_json_bytes(
                    (
                        repository_root
                        / PurePosixPath(comparison_report_paths[port])
                    ).read_bytes(),
                    f"synthetic UART report {port}",
                )
                == expected_uart_reports[port]
                for port in STARTUP_UART_PORT_ORDER
            ),
            "synthetic startup UART reports differ from replayed reports",
        )
        positive_labels.append("synthetic_startup_uart_reports_recomputed")
        ambient_replay = _UART_TRACE_BUILDER.build_trace_comparison_from_payloads

        def reject_ambient_replay(*_args: Any, **_kwargs: Any) -> Any:
            raise AssertionError("ambient UART replay function was used")

        _UART_TRACE_BUILDER.build_trace_comparison_from_payloads = (
            reject_ambient_replay
        )
        try:
            _, frozen_replay_bytes, _ = assemble_document_from_paths(
                repository_root,
                matrix_path,
                staging_path,
            )
        finally:
            _UART_TRACE_BUILDER.build_trace_comparison_from_payloads = ambient_replay
        _require(
            frozen_replay_bytes == package_bytes,
            "frozen UART replay differs after ambient module mutation",
        )
        positive_labels.append(
            "formal_replay_uses_frozen_builder_not_ambient_global"
        )
        ambient_contract_globals = {
            "UART_PORT_ORDER": globals()["UART_PORT_ORDER"],
            "validate_startup_uart_receipt": globals()[
                "validate_startup_uart_receipt"
            ],
            "build_startup_uart_compatibility_set": globals()[
                "build_startup_uart_compatibility_set"
            ],
        }

        def reject_ambient_contract(*_args: Any, **_kwargs: Any) -> Any:
            raise AssertionError("ambient UART receipt contract was used")

        globals()["UART_PORT_ORDER"] = ("AMBIENT_MUTATION",)
        globals()["validate_startup_uart_receipt"] = reject_ambient_contract
        globals()["build_startup_uart_compatibility_set"] = (
            reject_ambient_contract
        )
        try:
            _, frozen_contract_bytes, _ = assemble_document_from_paths(
                repository_root,
                matrix_path,
                staging_path,
            )
        finally:
            globals().update(ambient_contract_globals)
        _require(
            frozen_contract_bytes == package_bytes,
            "frozen UART contract differs after ambient global mutation",
        )
        positive_labels.append(
            "formal_replay_uses_frozen_contract_not_ambient_globals"
        )
        _require(
            all(
                assembled_uart_receipts[index]
                == expected_uart_reports[port][
                    "startup_uart_compatibility_receipt"
                ]
                == expected_uart_receipts[port]
                for index, port in enumerate(STARTUP_UART_PORT_ORDER)
            ),
            "synthetic startup UART embedded receipts differ",
        )
        positive_labels.append(
            "synthetic_startup_uart_embedded_receipts_bound"
        )
        configuration_relative = test_configuration_path.relative_to(
            repository_root
        ).as_posix()
        _require(
            assembled_evidence_entry["test_configuration_hash"]
            == test_configuration_hash
            == indexed_artifacts[configuration_relative]
            and all(
                report["test_configuration_hash"]
                == test_configuration_hash
                for report in expected_uart_reports.values()
            ),
            "synthetic startup UART test configuration binding differs",
        )
        positive_labels.append(
            "synthetic_startup_uart_test_configuration_bound"
        )
        generic_evidence_entry = assembled_package["evidence_index"][
            "sorted_evidence_entries"
        ][1]
        generic_configuration_relative = (
            generic_configuration_path.relative_to(repository_root).as_posix()
        )
        _require(
            generic_evidence_entry["test_configuration_path"]
            == generic_configuration_relative
            and generic_evidence_entry["test_configuration_hash"]
            == generic_configuration_hash
            and {
                item["path"]: item["sha256"]
                for item in generic_evidence_entry[
                    "artifact_paths_and_sha256"
                ]
            }[generic_configuration_relative]
            == generic_configuration_hash,
            "synthetic generic test configuration binding differs",
        )
        positive_labels.append("synthetic_generic_test_configuration_bound")
        repeated_configuration_manifest = copy.deepcopy(staging)
        repeated_configuration_manifest["packages"].append(
            copy.deepcopy(staging["packages"][0])
        )
        repeated_owner_paths = [
            path for path, _ in _manifest_file_owners(
                repeated_configuration_manifest
            )
        ]
        _require(
            repeated_owner_paths.count(configuration_relative) == 1
            and repeated_owner_paths.count(generic_configuration_relative) == 1
            and repeated_owner_paths.count(
                (evidence_root / "test.log")
                .relative_to(repository_root)
                .as_posix()
            )
            == 2,
            "shared configuration de-duplication changed ordinary artifact "
            "ownership",
        )
        positive_labels.append(
            "shared_test_configuration_role_deduplicated_only"
        )
        _require(
            assembled_package["artifact_receipt"][
                "build_capture_report_hash"
            ]
            == capture_report["capture_report_hash"],
            "synthetic artifact receipt lacks the capture report binding",
        )
        positive_labels.append("synthetic_capture_report_and_artifacts_valid")
        ambient_spec_from_file_location = importlib.util.spec_from_file_location
        ambient_self_test_capture_modules = dict(_SELF_TEST_CAPTURE_MODULES)

        def reject_live_capture_validator_load(*_args: Any, **_kwargs: Any) -> Any:
            raise AssertionError("active-path capture validator load was used")

        _SELF_TEST_CAPTURE_MODULES.clear()
        importlib.util.spec_from_file_location = reject_live_capture_validator_load
        try:
            _, frozen_capture_package_bytes, _ = assemble_document_from_paths(
                repository_root,
                matrix_path,
                staging_path,
            )
        finally:
            importlib.util.spec_from_file_location = (
                ambient_spec_from_file_location
            )
            _SELF_TEST_CAPTURE_MODULES.clear()
            _SELF_TEST_CAPTURE_MODULES.update(ambient_self_test_capture_modules)
        _require(
            frozen_capture_package_bytes == package_bytes,
            "frozen capture validator execution changed package bytes",
        )
        positive_labels.append(
            "formal_capture_validators_use_frozen_sources_and_contract"
        )
        cubeide_module = _load_capture_module_for_self_test("STM32CubeIDE")
        cubeide_report = cubeide_module.synthetic_report()
        _validate_capture_report(
            cubeide_report,
            cubeide_report["build_identity_receipt"],
            {"STM32CubeIDE": cubeide_module},
        )
        positive_labels.append("synthetic_cubeide_capture_relations_valid")
        _require(
            document["packages"][0]["artifact_receipt"][
                "async_manifest_hash"
            ]
            == async_manifest["envelope"]["manifest_hash"],
            "synthetic artifact receipt lacks the async manifest binding",
        )
        positive_labels.append("synthetic_async_manifest_contract_valid")
        elf_map_staging = copy.deepcopy(staging)
        elf_map_staging["packages"][0]["artifact_paths"]["hex"] = "N/A"
        elf_map_staging["packages"][0]["artifact_paths"]["bin"] = "N/A"
        elf_map_report = copy.deepcopy(capture_report)
        elf_map_report["artifacts"] = [
            artifact
            for artifact in elf_map_report["artifacts"]
            if PurePosixPath(artifact["path"]).suffix.lower()
            in {".elf", ".map"}
        ]
        elf_map_report = _seal(elf_map_report, "capture_report_hash")
        _write_json(capture_report_path, elf_map_report)
        _write_json(staging_path, elf_map_staging)
        try:
            elf_map_document, _, _ = assemble_document_from_paths(
                repository_root,
                matrix_path,
                staging_path,
            )
            _require(
                elf_map_document["packages"][0]["artifact_receipt"][
                    "hex_or_bin_sha256"
                ]
                == "N/A",
                "ELF+MAP-only receipt did not record N/A firmware hash",
            )
        finally:
            _write_json(capture_report_path, capture_report)
            _write_json(staging_path, staging)
        positive_labels.append("synthetic_elf_map_only_artifact_receipt_valid")
        validate_evidence_package_document(
            document,
            decision20_approval_binding=approved_binding,
        )
        positive_labels.append("synthetic_expected_coverage_compared")
        _require(
            len(document["packages"]) == 1
            and "post_seal_binding" in document["packages"][0],
            "synthetic package lacks its post-seal binding",
        )
        positive_labels.append("synthetic_post_seal_bindings_valid")
        _require(bound_file_count == 30, "synthetic bound file count differs")
        positive_labels.append("synthetic_pre_post_file_hashes_equal")
        _, second_package_bytes, _ = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
        )
        _require(
            package_bytes == second_package_bytes,
            "synthetic package bytes are not deterministic",
        )
        positive_labels.append("synthetic_canonical_output_deterministic")
        atomic_output = evidence_root / "atomic-output.json"
        atomic_binding = _resolve_output_path(repository_root, atomic_output)
        _, atomic_package_bytes, _ = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
            output_binding=atomic_binding,
        )
        _require(
            atomic_package_bytes == package_bytes
            and atomic_output.read_bytes() == package_bytes,
            "synthetic atomic output differs",
        )
        atomic_output.unlink()
        positive_labels.append("synthetic_atomic_output_published")

        formal_fixture = _build_formal_vector_self_test_fixture(
            repository_root,
            evidence_root,
            build_receipt,
        )
        positive_labels.append(
            "formal_async_execution_sources_authorized_before_compile_exec"
        )
        _verify_formal_async_provenance(
            formal_fixture.package,
            formal_fixture.manifest,
            formal_fixture.build_receipt,
            formal_fixture.capture_compiled_objects,
            formal_fixture.snapshots,
            formal_fixture.contract,
        )
        positive_labels.append("formal_vector_provenance_generator_replay")

        def reject(label: str, action: Callable[[], None], message: str) -> None:
            _expect_rejected(label, action, message)
            negative_labels.append(label)

        isolation_marker = evidence_root / "non-isolated-shadow-executed.txt"
        isolation_fixture = (
            builder_fixture_path.parent
            / "assemble_build_identity_evidence_package.py"
        )
        isolation_shadow = builder_fixture_path.parent / "argparse.py"
        isolation_fixture.write_bytes(Path(__file__).resolve().read_bytes())
        isolation_shadow.write_text(
            "from pathlib import Path\n"
            f"Path({str(isolation_marker)!r}).write_text("
            "'executed', encoding='utf-8')\n"
            "raise SystemExit(73)\n",
            encoding="utf-8",
        )
        try:
            non_isolated_rejection = subprocess.run(
                [
                    sys.executable,
                    "-B",
                    str(isolation_fixture),
                    "--matrix",
                    str(matrix_path),
                    "--staging-manifest",
                    str(staging_path),
                    "--output",
                    str(evidence_root / "non-isolated-output.json"),
                    "--summary-json",
                ],
                cwd=repository_root,
                check=False,
                capture_output=True,
                timeout=15,
            )
            _require(
                non_isolated_rejection.returncode == 2
                and b"formal assembly requires isolated Python mode (-I)"
                in non_isolated_rejection.stderr
                and not os.path.lexists(isolation_marker),
                "non-isolated formal CLI executed a repository import",
            )
        finally:
            isolation_shadow.unlink()
            isolation_fixture.unlink()
            if os.path.lexists(isolation_marker):
                isolation_marker.unlink()
        negative_labels.append(
            "reject_non_isolated_formal_cli_before_repository_imports"
        )
        reject(
            "reject_formal_api_without_locked_bootstrap_snapshot",
            lambda: formal_assemble_document_from_paths(
                repository_root,
                matrix_path,
                staging_path,
            ),
            "formal assembly requires locked bootstrap authority snapshots",
        )

        cli_rejection = subprocess.run(
            [
                sys.executable,
                "-I",
                "-B",
                str(Path(__file__).resolve()),
                "--matrix",
                str(matrix_path),
                "--staging-manifest",
                str(staging_path),
                "--output",
                str(evidence_root / "forbidden-cli-output.json"),
                "--summary-json",
            ],
            cwd=REPOSITORY_ROOT,
            check=False,
            capture_output=True,
            timeout=15,
        )
        _require(
            cli_rejection.returncode != 0
            and b"formal assembly requires the authoritative scope matrix"
            in cli_rejection.stderr,
            "self-signed matrix CLI was not rejected by the trust root",
        )
        negative_labels.append("reject_self_signed_matrix_cli")
        reject(
            "reject_non_authoritative_matrix_path",
            lambda: _authoritative_matrix_argument(
                AUTHORITATIVE_MATRIX_PATH.with_name("self-signed-matrix.json")
            ),
            "authoritative scope matrix",
        )

        open_binding = build_decision20_approval_binding(
            "open_not_approved", [], []
        )
        open_matrix = copy.deepcopy(matrix)
        open_matrix["targetArchitecture"]["buildIdentityContract"][
            "decision20ApprovalBinding"
        ] = open_binding
        _write_json(matrix_path, open_matrix)
        reject(
            "reject_open_decision20_binding",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "Decision 20 is not approved",
        )
        invalid_binding = copy.deepcopy(approved_binding)
        invalid_binding["approved_identity_selectors"] = []
        invalid_binding = _seal(
            invalid_binding,
            DECISION20_APPROVAL_BINDING_HASH_FIELD,
        )
        invalid_matrix = copy.deepcopy(matrix)
        invalid_matrix["targetArchitecture"]["buildIdentityContract"][
            "decision20ApprovalBinding"
        ] = invalid_binding
        _write_json(matrix_path, invalid_matrix)
        reject(
            "reject_approved_empty_selector",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "approved Decision 20 binding requires identity selectors",
        )
        invalid_binding = copy.deepcopy(approved_binding)
        invalid_binding["frozen_evidence_coverage"] = []
        invalid_binding = _seal(
            invalid_binding,
            DECISION20_APPROVAL_BINDING_HASH_FIELD,
        )
        invalid_matrix = copy.deepcopy(matrix)
        invalid_matrix["targetArchitecture"]["buildIdentityContract"][
            "decision20ApprovalBinding"
        ] = invalid_binding
        _write_json(matrix_path, invalid_matrix)
        reject(
            "reject_approved_empty_coverage",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "approved Decision 20 binding requires frozen evidence coverage",
        )
        mismatched_binding = build_decision20_approval_binding(
            "approved",
            [
                {
                    "build_system": "CMake-Ninja",
                    "build_configuration_id": "N/A",
                    "cpu2_build_variant": "release",
                    "cmake_build_type": "Release",
                    "build_identity_receipt_hash": build_receipt[
                        BUILD_IDENTITY_HASH_FIELD
                    ],
                }
            ],
            coverage,
        )
        mismatched_matrix = copy.deepcopy(matrix)
        mismatched_matrix["targetArchitecture"]["buildIdentityContract"][
            "decision20ApprovalBinding"
        ] = mismatched_binding
        _write_json(matrix_path, mismatched_matrix)
        reject(
            "reject_selector_receipt_mismatch",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "selector coverage differs from planned receipts",
        )
        _write_json(matrix_path, matrix)
        selector_field_drift_matrix = copy.deepcopy(matrix)
        selector_field_drift_matrix["targetArchitecture"][
            "buildIdentityContract"
        ]["decision20IdentitySelectorFields"] = ["bogus"]
        _write_json(matrix_path, selector_field_drift_matrix)
        try:
            reject(
                "reject_decision20_selector_field_declaration_drift",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "matrix Decision 20 identity selector fields differ",
            )
        finally:
            _write_json(matrix_path, matrix)
        field_declaration_mutations = (
            (
                "reject_build_identity_field_declaration_drift",
                ("receiptFields",),
                "matrix build identity receipt fields differ",
            ),
            (
                "reject_planned_identity_set_field_declaration_drift",
                ("plannedIdentitySet", "fields"),
                "matrix planned identity set fields differ",
            ),
            (
                "reject_startup_uart_set_field_declaration_drift",
                ("startupUartCompatibilitySet", "fields"),
                "matrix startup UART set fields differ",
            ),
            (
                "reject_test_evidence_index_field_declaration_drift",
                ("testEvidenceIndex", "fields"),
                "matrix test evidence index fields differ",
            ),
            (
                "reject_test_evidence_entry_field_declaration_drift",
                ("testEvidenceIndex", "entryFields"),
                "matrix test evidence entry fields differ",
            ),
            (
                "reject_build_artifact_receipt_field_declaration_drift",
                ("artifactReceipt", "fields"),
                "matrix build artifact receipt fields differ",
            ),
            (
                "reject_post_seal_binding_field_declaration_drift",
                ("postSealEvidenceBinding", "fields"),
                "matrix post-seal binding fields differ",
            ),
        )
        for label, path, expected_message in field_declaration_mutations:
            declaration_matrix = copy.deepcopy(matrix)
            declaration_node = declaration_matrix["targetArchitecture"][
                "buildIdentityContract"
            ]
            for component in path[:-1]:
                declaration_node = declaration_node[component]
            declaration_node[path[-1]] = ["bogus"]
            _write_json(matrix_path, declaration_matrix)
            try:
                reject(
                    label,
                    lambda: assemble_document_from_paths(
                        repository_root,
                        matrix_path,
                        staging_path,
                    ),
                    expected_message,
                )
            finally:
                _write_json(matrix_path, matrix)
        drifted_uart_rule_matrix = copy.deepcopy(matrix)
        drifted_uart_rule_matrix["targetArchitecture"][
            "bootAndOrdinaryInitContract"
        ][
            "startupUartCompatibilityContract"
        ]["formalComparisonBindingRule"] = "staging_v2_rule"
        _write_json(matrix_path, drifted_uart_rule_matrix)
        try:
            reject(
                "reject_startup_uart_formal_binding_rule_drift",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "matrix startup UART formal comparison binding differs",
            )
        finally:
            _write_json(matrix_path, matrix)
        legacy_staging = copy.deepcopy(staging)
        legacy_staging["schema_version"] = 3
        _write_json(staging_path, legacy_staging)
        reject(
            "reject_staging_schema_v3",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "staging manifest schema_version must be 4",
        )
        invalid_staging = copy.deepcopy(staging)
        invalid_staging["unexpected"] = "value"
        _write_json(staging_path, invalid_staging)
        reject(
            "reject_staging_unknown_field",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "staging manifest fields differ",
        )
        missing_configuration_path = copy.deepcopy(staging)
        del missing_configuration_path["packages"][0]["evidence_entries"][1][
            "test_configuration_path"
        ]
        _write_json(staging_path, missing_configuration_path)
        reject(
            "reject_evidence_missing_test_configuration_path",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "staging evidence[1] fields differ",
        )
        unindexed_generic_configuration = copy.deepcopy(staging)
        unindexed_generic_configuration["packages"][0]["evidence_entries"][1][
            "artifact_paths"
        ].remove(
            generic_configuration_path.relative_to(repository_root).as_posix()
        )
        _write_json(staging_path, unindexed_generic_configuration)
        reject(
            "reject_generic_test_configuration_not_indexed",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "test configuration must be indexed exactly once",
        )
        mismatched_generic_configuration = copy.deepcopy(staging)
        mismatched_generic_configuration["packages"][0]["evidence_entries"][1][
            "test_configuration_hash"
        ] = "f" * 64
        _write_json(staging_path, mismatched_generic_configuration)
        reject(
            "reject_generic_test_configuration_hash_mismatch",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "test configuration artifact hash differs",
        )
        configuration_only_passed_evidence = copy.deepcopy(staging)
        configuration_only_entry = configuration_only_passed_evidence[
            "packages"
        ][0]["evidence_entries"][1]
        configuration_only_entry["artifact_paths"] = [
            configuration_only_entry["test_configuration_path"]
        ]
        _write_json(staging_path, configuration_only_passed_evidence)
        reject(
            "reject_generic_passed_evidence_without_result_artifact",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "passed result needs a non-configuration artifact",
        )
        cross_evidence_configuration = copy.deepcopy(staging)
        cross_evidence_configuration["packages"][0]["evidence_entries"][1][
            "test_configuration_path"
        ] = test_configuration_path.relative_to(repository_root).as_posix()
        cross_evidence_configuration["packages"][0]["evidence_entries"][1][
            "test_configuration_hash"
        ] = test_configuration_hash
        cross_evidence_configuration["packages"][0]["evidence_entries"][1][
            "artifact_paths"
        ][0] = test_configuration_path.relative_to(repository_root).as_posix()
        _write_json(staging_path, cross_evidence_configuration)
        reject(
            "reject_test_configuration_path_cross_evidence_reuse",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "test configuration path is reused by another evidence ID",
        )
        mismatched_uart_configuration_path = copy.deepcopy(staging)
        mismatched_uart_configuration_path["packages"][0][
            "startup_uart_trace_binding"
        ]["test_configuration_path"] = (
            generic_configuration_path.relative_to(repository_root).as_posix()
        )
        _write_json(staging_path, mismatched_uart_configuration_path)
        reject(
            "reject_uart_test_configuration_path_mismatch",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "UART trace test configuration path differs from the evidence entry",
        )
        unknown_uart_binding = copy.deepcopy(staging)
        unknown_uart_binding["packages"][0][
            "startup_uart_trace_binding"
        ]["unexpected"] = "value"
        _write_json(staging_path, unknown_uart_binding)
        reject(
            "reject_uart_trace_binding_unknown_field",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "startup_uart_trace_binding fields differ",
        )
        missing_reference_binding = copy.deepcopy(staging)
        del missing_reference_binding["packages"][0][
            "startup_uart_trace_binding"
        ]["reference_build_receipt_path"]
        _write_json(staging_path, missing_reference_binding)
        reject(
            "reject_uart_reference_binding_field_missing",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "startup_uart_trace_binding fields differ",
        )
        missing_uart_port = copy.deepcopy(staging)
        del missing_uart_port["packages"][0][
            "startup_uart_trace_binding"
        ]["trace_pair_paths"]["UART4"]
        _write_json(staging_path, missing_uart_port)
        reject(
            "reject_uart_trace_port_coverage_gap",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "UART trace path coverage differs",
        )
        missing_uart_evidence = copy.deepcopy(staging)
        missing_uart_evidence["packages"][0][
            "startup_uart_trace_binding"
        ]["evidence_id"] = "A0-missing"
        _write_json(staging_path, missing_uart_evidence)
        reject(
            "reject_uart_trace_evidence_id_missing",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "UART trace evidence ID is absent",
        )
        unindexed_uart_trace = copy.deepcopy(staging)
        unindexed_uart_trace["packages"][0]["evidence_entries"][0][
            "artifact_paths"
        ].remove(trace_pair_paths["UART4"])
        _write_json(staging_path, unindexed_uart_trace)
        reject(
            "reject_uart_trace_artifact_not_indexed",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "UART trace artifacts must be the exact twelve-file",
        )
        extra_uart_artifact = copy.deepcopy(staging)
        extra_uart_artifact["packages"][0]["evidence_entries"][0][
            "artifact_paths"
        ].append((evidence_root / "test.log").relative_to(repository_root).as_posix())
        _write_json(staging_path, extra_uart_artifact)
        reject(
            "reject_uart_trace_extra_artifact_indexed",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "UART trace artifacts must be the exact twelve-file",
        )
        unindexed_reference_artifact = copy.deepcopy(staging)
        unindexed_reference_artifact["packages"][0]["evidence_entries"][0][
            "artifact_paths"
        ].remove(
            reference_build_receipt_path.relative_to(
                repository_root
            ).as_posix()
        )
        _write_json(staging_path, unindexed_reference_artifact)
        reject(
            "reject_uart_reference_artifact_not_indexed",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "UART trace artifacts must be the exact twelve-file",
        )
        unindexed_uart_configuration = copy.deepcopy(staging)
        unindexed_uart_configuration["packages"][0]["evidence_entries"][0][
            "artifact_paths"
        ].remove(
            test_configuration_path.relative_to(repository_root).as_posix()
        )
        _write_json(staging_path, unindexed_uart_configuration)
        reject(
            "reject_uart_test_configuration_not_indexed",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "test configuration must be indexed exactly once",
        )
        _write_json(staging_path, staging)
        original_configuration_payload = test_configuration_path.read_bytes()
        test_configuration_path.write_bytes(
            original_configuration_payload + b"drift"
        )
        try:
            reject(
                "reject_uart_test_configuration_hash_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "test configuration artifact hash differs",
            )
        finally:
            test_configuration_path.write_bytes(original_configuration_payload)

        cross_axis_reference_receipt = copy.deepcopy(reference_build_receipt)
        cross_axis_reference_receipt["build_configuration"] = "Debug/release"
        cross_axis_reference_receipt["cpu2_build_variant"] = "release"
        cross_axis_reference_receipt = _seal(
            cross_axis_reference_receipt,
            BUILD_IDENTITY_HASH_FIELD,
        )
        _write_json(
            reference_build_receipt_path,
            cross_axis_reference_receipt,
        )
        try:
            reject(
                "reject_uart_reference_build_axis_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "reference build axis differs from candidate",
            )
        finally:
            _write_json(
                reference_build_receipt_path,
                reference_build_receipt,
            )

        mismatched_reference_capture = copy.deepcopy(reference_capture_report)
        mismatched_reference_capture["build_identity_receipt"] = copy.deepcopy(
            build_receipt
        )
        mismatched_reference_capture = _seal(
            mismatched_reference_capture,
            "capture_report_hash",
        )
        _write_json(
            reference_capture_report_path,
            mismatched_reference_capture,
        )
        try:
            reject(
                "reject_uart_reference_capture_identity_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "capture report build identity receipt differs",
            )
        finally:
            _write_json(
                reference_capture_report_path,
                reference_capture_report,
            )

        original_reference_firmware_payload = (
            reference_firmware_artifact_path.read_bytes()
        )
        reference_firmware_artifact_path.write_bytes(
            b"\x7fELFsynthetic-reference-elf-drift"
        )
        try:
            reject(
                "reject_uart_reference_firmware_artifact_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "ELF artifact differs from capture report",
            )
        finally:
            reference_firmware_artifact_path.write_bytes(
                original_reference_firmware_payload
            )

        uart4_trace_path = repository_root / PurePosixPath(
            trace_pair_paths["UART4"]
        )
        uart4_report_path = (
            repository_root
            / PurePosixPath(comparison_report_paths["UART4"])
        )
        original_uart4_trace_payload = uart4_trace_path.read_bytes()
        original_uart4_report_payload = uart4_report_path.read_bytes()
        mismatched_reference_build_trace = _load_json_bytes(
            original_uart4_trace_payload,
            "synthetic UART4 trace pair",
        )
        mismatched_reference_build_trace[
            "reference_build_identity_receipt_hash"
        ] = "f" * 64
        _write_json(uart4_trace_path, mismatched_reference_build_trace)
        try:
            reject(
                "reject_uart_trace_reference_build_hash_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "trace pair references another reference build identity",
            )
        finally:
            uart4_trace_path.write_bytes(original_uart4_trace_payload)

        for reference_field, label in (
            (
                "reference_build_capture_report_hash",
                "reject_uart_trace_reference_capture_hash_mismatch",
            ),
            (
                "reference_firmware_artifact_sha256",
                "reject_uart_trace_reference_firmware_hash_mismatch",
            ),
        ):
            mismatched_reference_trace = _load_json_bytes(
                original_uart4_trace_payload,
                "synthetic UART4 trace pair",
            )
            mismatched_reference_trace[reference_field] = "f" * 64
            _write_json(uart4_trace_path, mismatched_reference_trace)
            _, mismatched_reference_report = (
                build_trace_comparison_from_payloads(
                    uart4_trace_path.read_bytes(),
                    build_receipt_path.read_bytes(),
                    reference_build_receipt_path.read_bytes(),
                )
            )
            uart4_report_path.write_bytes(
                _UART_TRACE_BUILDER._canonical_json_bytes(
                    mismatched_reference_report
                )
                + b"\n"
            )
            try:
                reject(
                    label,
                    lambda: assemble_document_from_paths(
                        repository_root, matrix_path, staging_path
                    ),
                    "reference provenance for UART4 differs",
                )
            finally:
                uart4_trace_path.write_bytes(original_uart4_trace_payload)
                uart4_report_path.write_bytes(original_uart4_report_payload)

        mismatched_configuration_trace = _load_json_bytes(
            original_uart4_trace_payload,
            "synthetic UART4 trace pair",
        )
        mismatched_configuration_trace["test_configuration_hash"] = "f" * 64
        _write_json(uart4_trace_path, mismatched_configuration_trace)
        _, mismatched_configuration_report = build_trace_comparison_from_payloads(
            uart4_trace_path.read_bytes(),
            build_receipt_path.read_bytes(),
            reference_build_receipt_path.read_bytes(),
        )
        uart4_report_path.write_bytes(
            _UART_TRACE_BUILDER._canonical_json_bytes(
                mismatched_configuration_report
            )
            + b"\n"
        )
        try:
            reject(
                "reject_uart_report_test_configuration_hash_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "test configuration hash for UART4 differs",
            )
        finally:
            uart4_trace_path.write_bytes(original_uart4_trace_payload)
            uart4_report_path.write_bytes(original_uart4_report_payload)

        uart4_trace_path.write_bytes(
            b'{"schema_version":1,' + original_uart4_trace_payload[1:]
        )
        try:
            reject(
                "reject_uart_trace_duplicate_json_key",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "duplicate key",
            )
        finally:
            uart4_trace_path.write_bytes(original_uart4_trace_payload)

        mismatched_uart4_report = copy.deepcopy(expected_uart_reports["UART4"])
        mismatched_uart4_report["failure_reasons"] = ["tampered"]
        uart4_report_path.write_bytes(
            _UART_TRACE_BUILDER._canonical_json_bytes(mismatched_uart4_report)
            + b"\n"
        )
        try:
            reject(
                "reject_uart_trace_report_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "differs from deterministic replay",
            )
        finally:
            uart4_report_path.write_bytes(original_uart4_report_payload)

        uart4_report_path.write_bytes(
            original_uart4_report_payload.rstrip(b"\n") + b" \n"
        )
        try:
            reject(
                "reject_uart_trace_report_noncanonical_bytes",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "canonical single-output publication",
            )
        finally:
            uart4_report_path.write_bytes(original_uart4_report_payload)

        mismatched_uart_result = copy.deepcopy(staging)
        mismatched_uart_result["packages"][0]["evidence_entries"][0][
            "result"
        ] = "failed"
        _write_json(staging_path, mismatched_uart_result)
        reject(
            "reject_uart_trace_evidence_result_mismatch",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "evidence result differs from four-port reports",
        )
        _write_json(staging_path, staging)

        mismatched_uart_tool_matrix = copy.deepcopy(matrix)
        mismatched_uart_tool_matrix["targetArchitecture"][
            "bootAndOrdinaryInitContract"
        ]["startupUartCompatibilityContract"][
            "hostOnlyTraceReceiptBuilder"
        ]["toolBinarySha256"] = "0" * 64
        _write_json(matrix_path, mismatched_uart_tool_matrix)
        try:
            reject(
                "reject_uart_trace_tool_authority_hash_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "trace builder binary hash differs",
            )
        finally:
            _write_json(matrix_path, matrix)
        mismatched_uart_contract_matrix = copy.deepcopy(matrix)
        execution_dependencies = mismatched_uart_contract_matrix[
            "targetArchitecture"
        ]["bootAndOrdinaryInitContract"]["startupUartCompatibilityContract"][
            "formalReplayExecutionClosure"
        ]["dependencyPathsAndSha256"]
        next(
            item
            for item in execution_dependencies
            if item["path"] == RECEIPT_CONTRACT_REPOSITORY_PATH
        )["sha256"] = "0" * 64
        _write_json(matrix_path, mismatched_uart_contract_matrix)
        try:
            reject(
                "reject_uart_trace_contract_authority_hash_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "replay dependency closure differs",
            )
        finally:
            _write_json(matrix_path, matrix)
        missing_uart_closure_dependency = copy.deepcopy(matrix)
        missing_uart_closure_dependency["targetArchitecture"][
            "bootAndOrdinaryInitContract"
        ]["startupUartCompatibilityContract"][
            "formalReplayExecutionClosure"
        ]["dependencyPathsAndSha256"].pop()
        _write_json(matrix_path, missing_uart_closure_dependency)
        try:
            reject(
                "reject_uart_execution_closure_missing_dependency",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "replay dependency closure differs",
            )
        finally:
            _write_json(matrix_path, matrix)
        authority_execution_marker = evidence_root / "unauthorized-executed.txt"
        approved_builder_payload = builder_fixture_path.read_bytes()
        unauthorized_builder_prefix = (
            "from pathlib import Path\n"
            f"Path({str(authority_execution_marker)!r}).write_text("
            "'executed', encoding='utf-8')\n"
        ).encode("utf-8")
        builder_fixture_path.write_bytes(
            unauthorized_builder_prefix + approved_builder_payload
        )
        try:
            reject(
                "reject_uart_authority_before_source_execution",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "formal bootstrap execution source dependency closure differs",
            )
            _require(
                not os.path.lexists(authority_execution_marker),
                "unauthorized UART builder executed before hash rejection",
            )
        finally:
            builder_fixture_path.write_bytes(approved_builder_payload)
            if os.path.lexists(authority_execution_marker):
                authority_execution_marker.unlink()

        capture_execution_marker = (
            evidence_root / "unauthorized-capture-validator-executed.txt"
        )
        cmake_capture_fixture_path = capture_fixture_paths["CMake-Ninja"]
        approved_cmake_capture_payload = cmake_capture_fixture_path.read_bytes()
        unauthorized_capture_prefix = (
            "from pathlib import Path\n"
            f"Path({str(capture_execution_marker)!r}).write_text("
            "'executed', encoding='utf-8')\n"
        ).encode("utf-8")
        cmake_capture_fixture_path.write_bytes(
            unauthorized_capture_prefix + approved_cmake_capture_payload
        )
        try:
            reject(
                "reject_capture_validator_authority_before_source_execution",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "formal bootstrap execution source dependency closure differs",
            )
            _require(
                not os.path.lexists(capture_execution_marker),
                "unauthorized capture validator executed before hash rejection",
            )
        finally:
            cmake_capture_fixture_path.write_bytes(
                approved_cmake_capture_payload
            )
            if os.path.lexists(capture_execution_marker):
                capture_execution_marker.unlink()

        locked_builder_replacement = evidence_root / "locked-builder-replacement.py"
        locked_replacement_payload = b"raise RuntimeError('replacement')\n"
        locked_builder_replacement.write_bytes(locked_replacement_payload)
        locked_parent_path = builder_fixture_path.parent
        locked_parent_replacement = locked_parent_path.with_name("host-replaced")
        locked_mutation_succeeded = {
            "write": False,
            "file": False,
            "parent": False,
        }
        locked_mutation_errors: dict[
            str,
            tuple[int | None, int | None],
        ] = {}

        def attempt_locked_parent_retarget() -> None:
            try:
                os.replace(locked_parent_path, locked_parent_replacement)
            except OSError as exc:
                locked_mutation_errors["parent"] = (exc.winerror, exc.errno)
            else:
                locked_mutation_succeeded["parent"] = True

        def attempt_locked_file_mutation() -> None:
            try:
                builder_fixture_path.write_bytes(b"raise RuntimeError('write')\n")
            except OSError as exc:
                locked_mutation_errors["write"] = (exc.winerror, exc.errno)
            else:
                locked_mutation_succeeded["write"] = True
            try:
                os.replace(locked_builder_replacement, builder_fixture_path)
            except OSError as exc:
                locked_mutation_errors["file"] = (exc.winerror, exc.errno)
            else:
                locked_mutation_succeeded["file"] = True

        try:
            locked_bootstrap_payloads = _bootstrap_snapshot_authority_sources(
                repository_root,
                _BOOTSTRAP_EXECUTION_SOURCE_PATHS,
                _after_parent_handles_locked=attempt_locked_parent_retarget,
                _after_handles_locked=attempt_locked_file_mutation,
            )
        finally:
            if locked_mutation_succeeded["parent"]:
                os.replace(locked_parent_replacement, locked_parent_path)
            if (
                locked_mutation_succeeded["write"]
                or locked_mutation_succeeded["file"]
            ):
                builder_fixture_path.write_bytes(approved_builder_payload)
            if os.path.lexists(locked_builder_replacement):
                locked_builder_replacement.unlink()
        _require(
            not any(locked_mutation_succeeded.values()),
            "locked bootstrap authority path accepted a concurrent retarget",
        )
        _require(
            locked_mutation_errors
            == {
                "write": (None, 13),
                "file": (_BOOTSTRAP_ERROR_SHARING_VIOLATION, 13),
                "parent": (_BOOTSTRAP_ERROR_SHARING_VIOLATION, 13),
            },
            "locked bootstrap mutation did not fail with a sharing violation: "
            f"{locked_mutation_errors}",
        )
        _require(
            locked_bootstrap_payloads
            == FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PAYLOADS,
            "locked bootstrap authority snapshot bytes changed",
        )
        parent_control_moved = False
        try:
            os.replace(locked_parent_path, locked_parent_replacement)
            parent_control_moved = True
        finally:
            if parent_control_moved:
                os.replace(locked_parent_replacement, locked_parent_path)
        _require(
            parent_control_moved,
            "unlocked bootstrap parent rename control did not execute",
        )
        builder_fixture_path.write_bytes(b"unlocked-write-control\n")
        _require(
            builder_fixture_path.read_bytes() == b"unlocked-write-control\n",
            "unlocked bootstrap write control did not execute",
        )
        builder_fixture_path.write_bytes(approved_builder_payload)
        locked_builder_replacement.write_bytes(locked_replacement_payload)
        os.replace(locked_builder_replacement, builder_fixture_path)
        _require(
            builder_fixture_path.read_bytes() == locked_replacement_payload,
            "unlocked bootstrap replacement control did not execute",
        )
        builder_fixture_path.write_bytes(approved_builder_payload)
        negative_labels.append(
            "reject_uart_bootstrap_write_or_retarget_during_locked_snapshot"
        )

        bootstrap_marker = evidence_root / "bootstrap-unauthorized-executed.txt"
        malicious_builder_prefix = (
            "from pathlib import Path\n"
            f"Path({str(bootstrap_marker)!r}).write_text("
            "'executed', encoding='utf-8')\n"
        ).encode("utf-8")
        malicious_builder_payload = (
            malicious_builder_prefix + approved_builder_payload
        )
        malicious_builder_hash = _sha256_bytes(malicious_builder_payload)
        malicious_matrix = copy.deepcopy(matrix)
        malicious_uart_authority = malicious_matrix["targetArchitecture"][
            "bootAndOrdinaryInitContract"
        ]["startupUartCompatibilityContract"]
        malicious_uart_authority["hostOnlyTraceReceiptBuilder"][
            "toolBinarySha256"
        ] = malicious_builder_hash
        for dependency in malicious_uart_authority[
            "formalReplayExecutionClosure"
        ]["dependencyPathsAndSha256"]:
            if dependency["path"] == _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH:
                dependency["sha256"] = malicious_builder_hash
        malicious_assembly_closure = malicious_matrix["targetArchitecture"][
            "buildIdentityContract"
        ]["hostOnlyEvidencePackageAssembler"][
            "formalBootstrapExecutionSourceClosure"
        ]
        for dependency in malicious_assembly_closure[
            "dependencyPathsAndSha256"
        ]:
            if dependency["path"] == _BOOTSTRAP_UART_BUILDER_REPOSITORY_PATH:
                dependency["sha256"] = malicious_builder_hash

        bootstrap_matrix_path = repository_root / PurePosixPath(
            _BOOTSTRAP_MATRIX_REPOSITORY_PATH
        )
        bootstrap_matrix_path.parent.mkdir(parents=True)
        _write_json(bootstrap_matrix_path, matrix)
        bootstrap_authority_payloads = {
            _BOOTSTRAP_MATRIX_REPOSITORY_PATH: bootstrap_matrix_path.read_bytes(),
            **{
                relative_path: (
                    repository_root / PurePosixPath(relative_path)
                ).read_bytes()
                for relative_path in FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PATHS
            },
        }

        def retarget_between_bootstrap_and_assembly() -> None:
            _write_json(bootstrap_matrix_path, malicious_matrix)
            builder_fixture_path.write_bytes(malicious_builder_payload)

        try:
            reject(
                "reject_formal_authority_retarget_between_bootstrap_and_assembly",
                lambda: formal_assemble_document_from_paths(
                    repository_root,
                    bootstrap_matrix_path,
                    staging_path,
                    _allow_synthetic_async_provenance=True,
                    _bootstrap_authority_payloads=bootstrap_authority_payloads,
                    _before_second_stage_snapshot_hook=(
                        retarget_between_bootstrap_and_assembly
                    ),
                ),
                "formal bootstrap authority changed before assembly snapshot",
            )
            _require(
                not os.path.lexists(bootstrap_marker),
                "retargeted formal authority executed after bootstrap",
            )
        finally:
            builder_fixture_path.write_bytes(approved_builder_payload)
            if os.path.lexists(bootstrap_marker):
                bootstrap_marker.unlink()
            if os.path.lexists(bootstrap_matrix_path):
                bootstrap_matrix_path.unlink()
            current_parent = bootstrap_matrix_path.parent
            while current_parent != repository_root:
                current_parent.rmdir()
                current_parent = current_parent.parent

        matrix_docs_target = repository_root / "bootstrap-matrix-docs-target"
        target_matrix_relative = PurePosixPath(
            _BOOTSTRAP_MATRIX_REPOSITORY_PATH
        ).relative_to("docs")
        target_matrix_path = matrix_docs_target / target_matrix_relative
        _write_json(target_matrix_path, malicious_matrix)
        docs_reparse_path = repository_root / "docs"
        _require(
            _create_test_reparse_directory(
                matrix_docs_target,
                docs_reparse_path,
            ),
            "platform cannot create the bootstrap matrix reparse fixture",
        )
        assembler_fixture_path = (
            builder_fixture_path.parent
            / "assemble_build_identity_evidence_package.py"
        )
        assembler_fixture_path.write_bytes(Path(__file__).resolve().read_bytes())
        bootstrap_output_parent = repository_root / "tmp" / "bootstrap-test"
        bootstrap_output_parent.mkdir(parents=True)
        builder_fixture_path.write_bytes(malicious_builder_payload)
        try:
            bootstrap_process = subprocess.run(
                [
                    sys.executable,
                    "-I",
                    "-B",
                    str(assembler_fixture_path),
                    "--summary-json",
                    "--matrix",
                    str(
                        repository_root
                        / PurePosixPath(_BOOTSTRAP_MATRIX_REPOSITORY_PATH)
                    ),
                    "--staging-manifest",
                    str(staging_path),
                    "--output",
                    str(bootstrap_output_parent / "package.json"),
                ],
                check=False,
                capture_output=True,
            )
            _require(
                bootstrap_process.returncode != 0
                and not os.path.lexists(bootstrap_marker),
                "reparsed authority matrix executed an unauthorized UART source",
            )
        finally:
            builder_fixture_path.write_bytes(approved_builder_payload)
            if os.path.lexists(bootstrap_marker):
                bootstrap_marker.unlink()
            assembler_fixture_path.unlink()
            _remove_test_reparse_directory(docs_reparse_path)
        missing_staging = copy.deepcopy(staging)
        missing_staging["packages"][0]["artifact_paths"][
            "elf"
        ] = "outputs/synthetic/missing.elf"
        _write_json(staging_path, missing_staging)
        reject(
            "reject_missing_staging_artifact",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "missing.elf",
        )
        _write_json(staging_path, staging)

        build_log_path = evidence_root / "build.log"
        build_log_payload = build_log_path.read_bytes()
        build_log_path.write_bytes(b"")
        try:
            reject(
                "reject_empty_build_log",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "build log must not be empty",
            )
        finally:
            build_log_path.write_bytes(build_log_payload)

        elf_path = evidence_root / "firmware.elf"
        elf_payload = elf_path.read_bytes()
        bad_elf_payload = b"not-an-elf"
        elf_path.write_bytes(bad_elf_payload)
        bad_type_report = copy.deepcopy(capture_report)
        bad_type_report["artifacts"][0]["sha256"] = _sha256_bytes(
            bad_elf_payload
        )
        bad_type_report["artifacts"][0]["size_bytes"] = len(bad_elf_payload)
        bad_type_report = _seal(bad_type_report, "capture_report_hash")
        _write_json(capture_report_path, bad_type_report)
        try:
            reject(
                "reject_wrong_elf_type",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "ELF artifact magic is invalid",
            )
        finally:
            elf_path.write_bytes(elf_payload)
            _write_json(capture_report_path, capture_report)

        reused_role_staging = copy.deepcopy(staging)
        linked_map_path = evidence_root / "firmware-hardlink.map"
        os.link(elf_path, linked_map_path)
        reused_role_staging["packages"][0]["artifact_paths"]["map"] = (
            linked_map_path.relative_to(repository_root).as_posix()
        )
        _write_json(staging_path, reused_role_staging)
        reject(
            "reject_cross_role_file_reuse",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "physical file reused across roles",
        )
        _write_json(staging_path, staging)

        second_build_receipt_path = evidence_root / "build-receipt-2.json"
        _write_json(second_build_receipt_path, build_receipt)
        second_capture_report_path = evidence_root / "capture-report-2.json"
        os.link(capture_report_path, second_capture_report_path)
        reused_identity_staging = copy.deepcopy(staging)
        second_package = copy.deepcopy(staging["packages"][0])
        second_package["build_receipt_path"] = (
            second_build_receipt_path.relative_to(repository_root).as_posix()
        )
        second_package["build_capture_report_path"] = (
            second_capture_report_path.relative_to(repository_root).as_posix()
        )
        reused_identity_staging["packages"].append(second_package)
        _write_json(staging_path, reused_identity_staging)
        reject(
            "reject_cross_identity_file_reuse",
            lambda: assemble_document_from_paths(
                repository_root, matrix_path, staging_path
            ),
            "physical file reused across roles",
        )
        _write_json(staging_path, staging)

        mismatched_report = copy.deepcopy(capture_report)
        mismatched_report["artifacts"][0]["sha256"] = "f" * 64
        mismatched_report = _seal(mismatched_report, "capture_report_hash")
        _write_json(capture_report_path, mismatched_report)
        try:
            reject(
                "reject_capture_artifact_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "ELF artifact differs from capture report",
            )
        finally:
            _write_json(capture_report_path, capture_report)

        source_mismatch_report = copy.deepcopy(capture_report)
        source_mismatch_report["source_manifest"][0]["sha256"] = "e" * 64
        source_mismatch_report = _seal(
            source_mismatch_report,
            "capture_report_hash",
        )
        _write_json(capture_report_path, source_mismatch_report)
        try:
            reject(
                "reject_cmake_source_hash_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "CMake capture source hash differs from source manifest",
            )
        finally:
            _write_json(capture_report_path, capture_report)

        recipe_mismatch_report = copy.deepcopy(capture_report)
        recipe_mismatch_report["canonical_build_recipe"][
            "working_directory"
        ] = "$OTHER"
        recipe_mismatch_report = _seal(
            recipe_mismatch_report,
            "capture_report_hash",
        )
        _write_json(capture_report_path, recipe_mismatch_report)
        try:
            reject(
                "reject_cmake_recipe_component_mismatch",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "CMake canonical recipe differs from capture report components",
            )
        finally:
            _write_json(capture_report_path, capture_report)

        envelope_field_drift_matrix = copy.deepcopy(matrix)
        envelope_field_drift_matrix["targetArchitecture"][
            "asyncDomainContract"
        ]["manifestEnvelope"]["fields"] = ["bogus"]
        _write_json(matrix_path, envelope_field_drift_matrix)
        try:
            reject(
                "reject_async_envelope_field_declaration_drift",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "matrix async manifest envelope fields differ",
            )
        finally:
            _write_json(matrix_path, matrix)

        def reject_async_matrix(
            label: str,
            mutated_matrix: Mapping[str, Any],
            message: str,
        ) -> None:
            _write_json(matrix_path, mutated_matrix)
            try:
                reject(
                    label,
                    lambda: assemble_document_from_paths(
                        repository_root,
                        matrix_path,
                        staging_path,
                    ),
                    message,
                )
            finally:
                _write_json(matrix_path, matrix)

        envelope_name_matrix = copy.deepcopy(matrix)
        envelope_name_matrix["targetArchitecture"]["asyncDomainContract"][
            "manifestEnvelope"
        ]["name"] = "DRIFTED_ASYNC_MANIFEST_ENVELOPE"
        reject_async_matrix(
            "reject_async_manifest_envelope_name_drift",
            envelope_name_matrix,
            "matrix async manifest envelope name differs",
        )

        envelope_canonicalization_matrix = copy.deepcopy(matrix)
        envelope_canonicalization_matrix["targetArchitecture"][
            "asyncDomainContract"
        ]["manifestEnvelope"]["canonicalization"] += " drift"
        reject_async_matrix(
            "reject_async_manifest_envelope_canonicalization_drift",
            envelope_canonicalization_matrix,
            "matrix async manifest envelope canonicalization differs",
        )

        inventory_field_matrix = copy.deepcopy(matrix)
        inventory_field_matrix["targetArchitecture"]["asyncDomainContract"][
            "machineInventorySourceFields"
        ] = ["bogus"]
        reject_async_matrix(
            "reject_async_machine_inventory_field_declaration_drift",
            inventory_field_matrix,
            "matrix machine inventory source fields differ",
        )

        inventory_canonicalization_matrix = copy.deepcopy(matrix)
        inventory_canonicalization_matrix["targetArchitecture"][
            "asyncDomainContract"
        ]["machineInventoryCanonicalization"] += " drift"
        reject_async_matrix(
            "reject_async_machine_inventory_canonicalization_drift",
            inventory_canonicalization_matrix,
            "matrix machine inventory canonicalization differs",
        )

        non_text_inventory_matrix = copy.deepcopy(matrix)
        non_text_inventory_matrix["targetArchitecture"]["asyncDomainContract"][
            "machineInventorySources"
        ] = [123]
        reject_async_matrix(
            "reject_async_machine_inventory_non_text",
            non_text_inventory_matrix,
            "matrix machine inventory sources[0] must be text",
        )

        unsorted_inventory_matrix = copy.deepcopy(matrix)
        unsorted_inventory_matrix["targetArchitecture"]["asyncDomainContract"][
            "machineInventorySources"
        ] = ["z.c", "a.c"]
        reject_async_matrix(
            "reject_async_machine_inventory_unsorted",
            unsorted_inventory_matrix,
            "matrix machine inventory sources are not sorted",
        )

        duplicate_inventory_matrix = copy.deepcopy(matrix)
        duplicate_inventory_matrix["targetArchitecture"]["asyncDomainContract"][
            "machineInventorySources"
        ] = [async_source_relative, async_source_relative]
        reject_async_matrix(
            "reject_async_machine_inventory_duplicate",
            duplicate_inventory_matrix,
            "matrix machine inventory sources repeat",
        )

        missing_machine_source = "LTD_MAIN_CPU2/Core/Src/does_not_exist.c"
        missing_inventory_matrix = copy.deepcopy(matrix)
        missing_inventory_matrix["targetArchitecture"]["asyncDomainContract"][
            "machineInventorySources"
        ] = sorted(
            [async_source_relative, missing_machine_source],
            key=lambda item: item.encode("utf-8"),
        )
        reject_async_matrix(
            "reject_async_machine_inventory_missing_source",
            missing_inventory_matrix,
            "async machine inventory source "
            + missing_machine_source
            + " does not exist",
        )

        generator_field_matrix = copy.deepcopy(matrix)
        generator_field_matrix["targetArchitecture"]["asyncDomainContract"][
            "manifestGenerator"
        ]["unexpected"] = "value"
        reject_async_matrix(
            "reject_async_manifest_generator_field_declaration_drift",
            generator_field_matrix,
            "matrix manifest generator fields differ",
        )

        def marker_snapshot(
            snapshot: FileSnapshot,
            marker_path: Path,
        ) -> FileSnapshot:
            payload = (
                "from pathlib import Path\n"
                f"Path({str(marker_path)!r}).write_text("
                "'executed', encoding='utf-8')\n"
            ).encode("utf-8")
            return snapshot._replace(
                data=payload,
                sha256=_sha256_bytes(payload),
                size=len(payload),
            )

        generator_marker = evidence_root / "async-generator-executed.txt"
        verifier_marker = evidence_root / "async-verifier-executed.txt"
        formal_generator_relative = formal_fixture.contract.manifest_generator_path
        formal_verifier_relative = formal_fixture.contract.provenance_verifier_path
        generator_mismatch_snapshots = dict(formal_fixture.snapshots)
        mismatched_generator = marker_snapshot(
            generator_mismatch_snapshots[formal_generator_relative],
            generator_marker,
        )
        authorized_verifier = marker_snapshot(
            generator_mismatch_snapshots[formal_verifier_relative],
            verifier_marker,
        )
        generator_mismatch_snapshots[formal_generator_relative] = mismatched_generator
        generator_mismatch_snapshots[formal_verifier_relative] = authorized_verifier
        generator_mismatch_contract = formal_fixture.contract._replace(
            provenance_verifier_execution_source_sha256=(
                authorized_verifier.sha256
            )
        )
        reject(
            "reject_async_manifest_generator_execution_source_hash_before_execution",
            lambda: _execute_authorized_formal_async_module(
                generator_mismatch_contract,
                generator_mismatch_snapshots,
                "provenance_verifier",
                "rejected_generator_authority_verifier",
            ),
            "async manifest generator execution source differs from matrix authority",
        )
        _require(
            not os.path.lexists(generator_marker)
            and not os.path.lexists(verifier_marker),
            "async source executed before generator authority was complete",
        )

        verifier_mismatch_snapshots = dict(formal_fixture.snapshots)
        authorized_generator = marker_snapshot(
            verifier_mismatch_snapshots[formal_generator_relative],
            generator_marker,
        )
        mismatched_verifier = marker_snapshot(
            verifier_mismatch_snapshots[formal_verifier_relative],
            verifier_marker,
        )
        verifier_mismatch_snapshots[formal_generator_relative] = authorized_generator
        verifier_mismatch_snapshots[formal_verifier_relative] = mismatched_verifier
        verifier_mismatch_contract = formal_fixture.contract._replace(
            manifest_generator_execution_source_sha256=(
                authorized_generator.sha256
            )
        )
        reject(
            "reject_async_provenance_verifier_execution_source_hash_before_execution",
            lambda: _execute_authorized_formal_async_module(
                verifier_mismatch_contract,
                verifier_mismatch_snapshots,
                "manifest_generator",
                "rejected_verifier_authority_generator",
            ),
            "async ARM provenance verifier execution source differs from matrix authority",
        )
        _require(
            not os.path.lexists(generator_marker)
            and not os.path.lexists(verifier_marker),
            "async source executed before verifier authority was complete",
        )

        unknown_status_matrix = copy.deepcopy(matrix)
        unknown_status_matrix["targetArchitecture"]["asyncDomainContract"][
            "manifestStatus"
        ] = "invalid_status"
        reject_async_matrix(
            "reject_async_manifest_status_unknown",
            unknown_status_matrix,
            "matrix async manifest status is unsupported",
        )

        mismatched_status_matrix = copy.deepcopy(matrix)
        mismatched_status_matrix["targetArchitecture"]["asyncDomainContract"][
            "manifestStatus"
        ] = ASYNC_MANIFEST_STATUS_NOT_GENERATED
        reject_async_matrix(
            "reject_async_manifest_status_state_mismatch",
            mismatched_status_matrix,
            "matrix async manifest status conflicts with generator and inventory state",
        )

        unapproved_generator_matrix = copy.deepcopy(matrix)
        unapproved_async_contract = unapproved_generator_matrix[
            "targetArchitecture"
        ]["asyncDomainContract"]
        unapproved_async_contract["machineInventorySources"] = []
        unapproved_async_contract["approvedHookInventory"] = []
        unapproved_async_contract["manifestGenerator"] = {
            "status": "not_implemented_not_approved",
            "path": "N/A",
            "id": "N/A",
            "version": "N/A",
            "executionSourceSha256": "N/A",
        }
        unapproved_async_contract["manifestStatus"] = (
            ASYNC_MANIFEST_STATUS_NOT_GENERATED
        )
        reject_async_matrix(
            "reject_async_manifest_generator_not_approved",
            unapproved_generator_matrix,
            "matrix async manifest generator is not approved",
        )

        formal_approved_matrix = copy.deepcopy(matrix)
        formal_approved_matrix["targetArchitecture"]["asyncDomainContract"][
            "manifestStatus"
        ] = ASYNC_MANIFEST_STATUS_FORMAL_APPROVED
        reject_async_matrix(
            "reject_formal_provenance_verifier_not_approved",
            formal_approved_matrix,
            "matrix async manifest status conflicts with generator and inventory state",
        )

        def reject_async_manifest(
            label: str,
            mutated_manifest: Mapping[str, Any],
            message: str,
        ) -> None:
            _write_json(async_manifest_path, mutated_manifest)
            try:
                reject(
                    label,
                    lambda: assemble_document_from_paths(
                        repository_root, matrix_path, staging_path
                    ),
                    message,
                )
            finally:
                _write_json(async_manifest_path, async_manifest)

        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["unexpected"] = "value"
        reject_async_manifest(
            "reject_async_manifest_unknown_field",
            mutated_async,
            "async manifest fields differ",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["unexpected"] = "value"
        reject_async_manifest(
            "reject_async_manifest_envelope_unknown_field",
            mutated_async,
            "async manifest envelope fields differ",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["unexpected"] = "value"
        reject_async_manifest(
            "reject_async_manifest_entry_unknown_field",
            mutated_async,
            "async manifest entry[0] fields differ",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["schema_version"] = 1
        reject_async_manifest(
            "reject_async_manifest_schema_mismatch",
            mutated_async,
            "async manifest schema_version is unsupported",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["generator_id"] = ""
        reject_async_manifest(
            "reject_async_manifest_empty_generator_id",
            mutated_async,
            "async manifest generator_id must be text",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["generator_binary_sha256"] = "0" * 64
        reject_async_manifest(
            "reject_async_manifest_generator_hash_mismatch",
            mutated_async,
            "async manifest generator binary hash differs",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["inventory_input_hash"] = "0" * 64
        reject_async_manifest(
            "reject_async_manifest_inventory_hash_mismatch",
            mutated_async,
            "async manifest inventory input hash differs",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["entry_count"] += 1
        reject_async_manifest(
            "reject_async_manifest_entry_count_mismatch",
            mutated_async,
            "async manifest entry_count differs",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"].reverse()
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_manifest_unsorted_entries",
            mutated_async,
            "async manifest entries are not uniquely sorted",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["entries_hash"] = "f" * 64
        reject_async_manifest(
            "reject_async_manifest_entries_hash_mismatch",
            mutated_async,
            "async manifest entries_hash differs",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["manifest_hash"] = "f" * 64
        reject_async_manifest(
            "reject_async_manifest_manifest_hash_mismatch",
            mutated_async,
            "async manifest manifest_hash differs",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["envelope"]["build_identity_receipt_hash"] = "f" * 64
        reject_async_manifest(
            "reject_async_manifest_identity_mismatch",
            mutated_async,
            "async manifest build identity differs",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["build_system"] = "STM32CubeIDE"
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_manifest_entry_identity_mismatch",
            mutated_async,
            "async manifest entry[0] receipt fields differ",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["execution_context"] = 123
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_execution_context_type",
            mutated_async,
            "execution_context must be text",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["priority"] = ""
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_empty_priority",
            mutated_async,
            "priority must be text",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["allowed_side_effects"] = "NONE"
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_side_effects_not_array",
            mutated_async,
            "allowed_side_effects must be a non-empty text array",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["allowed_callees"] = 1
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_callees_not_array",
            mutated_async,
            "allowed_callees must be a non-empty text array",
        )
        mutated_async = copy.deepcopy(async_manifest)
        second_owner = copy.deepcopy(mutated_async["entries"][0])
        second_owner["peripheral_or_stream"] = "ADC2"
        mutated_async["entries"].append(second_owner)
        mutated_async["entries"].sort(
            key=lambda entry: (
                entry["entry_symbol"],
                entry["source_path"],
                entry["peripheral_or_stream"],
            )
        )
        mutated_async["envelope"]["entry_count"] = len(
            mutated_async["entries"]
        )
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_duplicate_entry_owner",
            mutated_async,
            "entry symbols have multiple owners",
        )
        mutated_async = copy.deepcopy(async_manifest)
        mutated_async["entries"][0]["source_path"] = (
            "LTD_MAIN_CPU2/Core/Src/does_not_exist.c"
        )
        mutated_async["entries"].sort(
            key=lambda entry: (
                entry["entry_symbol"],
                entry["source_path"],
                entry["peripheral_or_stream"],
            )
        )
        _reseal_async_manifest(mutated_async)
        reject_async_manifest(
            "reject_async_entry_source_outside_machine_inventory",
            mutated_async,
            "source_path is outside machine inventory sources",
        )

        missing_source_manifest = copy.deepcopy(async_manifest)
        for entry in missing_source_manifest["entries"]:
            entry["source_path"] = missing_machine_source
            entry["activation_source_path"] = missing_machine_source
        missing_source_manifest["entries"].sort(
            key=lambda entry: (
                entry["entry_symbol"],
                entry["source_path"],
                entry["peripheral_or_stream"],
            )
        )
        _reseal_async_manifest(missing_source_manifest)
        missing_source_matrix = copy.deepcopy(matrix)
        missing_source_contract = missing_source_matrix["targetArchitecture"][
            "asyncDomainContract"
        ]
        missing_source_contract["machineInventorySources"] = [
            missing_machine_source
        ]
        for item in missing_source_contract["approvedHookInventory"]:
            item["source_path"] = missing_machine_source
            item["activation_source_path"] = missing_machine_source
        _write_json(async_manifest_path, missing_source_manifest)
        _write_json(matrix_path, missing_source_matrix)
        try:
            reject(
            "reject_async_missing_source_file",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "does not exist",
            )
        finally:
            _write_json(async_manifest_path, async_manifest)
            _write_json(matrix_path, matrix)
        empty_inventory_matrix = copy.deepcopy(matrix)
        empty_inventory_matrix["targetArchitecture"]["asyncDomainContract"][
            "approvedHookInventory"
        ] = []
        _write_json(matrix_path, empty_inventory_matrix)
        try:
            reject(
                "reject_async_empty_approved_inventory",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "matrix async manifest status conflicts with generator and inventory state",
            )
        finally:
            _write_json(matrix_path, matrix)
        coverage_gap_manifest = copy.deepcopy(async_manifest)
        coverage_gap_manifest["entries"][0]["coverage_ids"] = ["TIM4"]
        _reseal_async_manifest(coverage_gap_manifest)
        coverage_gap_matrix = copy.deepcopy(matrix)
        coverage_gap_matrix["targetArchitecture"]["asyncDomainContract"] = (
            _synthetic_async_domain_contract(
                coverage_gap_manifest,
                machine_inventory_sources=[async_source_relative],
                manifest_generator_path=generator_relative,
                provenance_verifier_execution_source_sha256=(
                    provenance_verifier_execution_source_sha256
                ),
            )
        )
        _write_json(async_manifest_path, coverage_gap_manifest)
        _write_json(matrix_path, coverage_gap_matrix)
        try:
            reject(
                "reject_async_minimum_coverage_gap",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "async manifest minimum coverage differs",
            )
        finally:
            _write_json(async_manifest_path, async_manifest)
            _write_json(matrix_path, matrix)

        test_log_path = evidence_root / "test.log"
        test_log_payload = test_log_path.read_bytes()
        test_log_path.write_bytes(b"")
        try:
            reject(
                "reject_empty_passed_evidence_artifact",
                lambda: assemble_document_from_paths(
                    repository_root, matrix_path, staging_path
                ),
                "passed artifact is empty",
            )
        finally:
            test_log_path.write_bytes(test_log_payload)

        reparse_path = repository_root / "outputs" / "synthetic-junction"
        _require(
            _create_test_reparse_directory(evidence_root, reparse_path),
            "platform cannot create a reparse point for its supported-path test",
        )
        try:
            reject(
                "reject_reparse_path",
                lambda: _snapshot_repository_file(
                    repository_root,
                    "outputs/synthetic-junction/firmware.bin",
                    "reparse fixture",
                ),
                "symlink or reparse point",
            )
        finally:
            _remove_test_reparse_directory(reparse_path)

        mutable_path = evidence_root / "test.log"
        original_payload = mutable_path.read_bytes()
        backup_path = evidence_root / "test.log.original"

        def retarget_after_seal() -> None:
            os.replace(mutable_path, backup_path)
            mutable_path.write_bytes(original_payload)

        def assemble_with_retarget() -> None:
            try:
                assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                    post_seal_hook=retarget_after_seal,
                )
            finally:
                if mutable_path.exists():
                    mutable_path.unlink()
                if backup_path.exists():
                    os.replace(backup_path, mutable_path)

        reject(
            "reject_post_seal_lexical_retarget",
            assemble_with_retarget,
            "staging file changed after receipt seal",
        )

        def reject_authority_post_seal_drift(
            label: str,
            path: Path,
        ) -> None:
            original = path.read_bytes()
            changed = original + b"# post-seal drift\n"

            def change_after_seal() -> None:
                path.write_bytes(changed)

            try:
                reject(
                    label,
                    lambda: assemble_document_from_paths(
                        repository_root,
                        matrix_path,
                        staging_path,
                        post_seal_hook=change_after_seal,
                    ),
                    "staging file changed after receipt seal",
                )
            finally:
                path.write_bytes(original)

        reject_authority_post_seal_drift(
            "reject_async_inventory_source_post_seal_drift",
            async_source_path,
        )
        reject_authority_post_seal_drift(
            "reject_async_generator_post_seal_drift",
            generator_path,
        )
        formal_verifier_path = repository_root / PurePosixPath(
            formal_fixture.contract.provenance_verifier_path
        )
        formal_verifier_payload = formal_verifier_path.read_bytes()
        formal_verifier_path.write_bytes(
            formal_verifier_payload + b"# post-seal drift\n"
        )
        try:
            reject(
                "reject_async_verifier_post_seal_drift",
                lambda: _verify_snapshots_unchanged(
                    repository_root,
                    formal_fixture.snapshots,
                ),
                "staging file changed after receipt seal",
            )
        finally:
            formal_verifier_path.write_bytes(formal_verifier_payload)
        reject_authority_post_seal_drift(
            "reject_uart_trace_post_seal_drift",
            repository_root / PurePosixPath(trace_pair_paths["UART4"]),
        )
        reject_authority_post_seal_drift(
            "reject_uart_trace_builder_post_seal_drift",
            builder_fixture_path,
        )
        reject_authority_post_seal_drift(
            "reject_uart_trace_contract_post_seal_drift",
            contract_fixture_path,
        )
        reject_authority_post_seal_drift(
            "reject_capture_validator_post_seal_drift",
            capture_fixture_paths["CMake-Ninja"],
        )

        publication_drift_output = evidence_root / "input-drift-output.json"
        publication_drift_binding = _resolve_output_path(
            repository_root,
            publication_drift_output,
        )
        publication_trace_path = repository_root / PurePosixPath(
            trace_pair_paths["UART4"]
        )
        publication_trace_payload = publication_trace_path.read_bytes()

        def change_input_before_publication_lock() -> None:
            publication_trace_path.write_bytes(publication_trace_payload + b"drift")

        try:
            reject(
                "reject_input_drift_before_publication_lock",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                    output_binding=publication_drift_binding,
                    before_publication_lock_hook=(
                        change_input_before_publication_lock
                    ),
                ),
                "frozen input changed before publication",
            )
        finally:
            publication_trace_path.write_bytes(publication_trace_payload)
        _require(
            not os.path.lexists(publication_drift_output),
            "input drift published a final package",
        )

        def require_kernel_sharing_denial(
            action: Callable[[], None],
            label: str,
        ) -> None:
            try:
                action()
            except OSError as exc:
                _require(
                    getattr(exc, "winerror", None) in {5, 32},
                    f"{label} failed for a reason other than Win32 sharing",
                )
                return
            raise AssemblyError(f"{label} was not blocked by the kernel lock")

        locked_input_output = evidence_root / "locked-input-output.json"
        locked_input_binding = _resolve_output_path(
            repository_root,
            locked_input_output,
        )
        input_write_attack_blocked = False

        def attempt_locked_input_write(_temporary: Path) -> None:
            nonlocal input_write_attack_blocked
            handle = _CREATE_FILE_W(
                str(publication_trace_path),
                _GENERIC_WRITE,
                _FILE_SHARE_READ | _FILE_SHARE_WRITE | _FILE_SHARE_DELETE,
                None,
                _OPEN_EXISTING,
                _FILE_ATTRIBUTE_NORMAL,
                None,
            )
            value = _windows_handle_value(handle)
            if value == _INVALID_HANDLE_VALUE:
                error = ctypes.get_last_error()
                _require(
                    error == _ERROR_SHARING_VIOLATION,
                    "input write attack failed for a reason other than sharing",
                )
                input_write_attack_blocked = True
                return
            _windows_close_handle(value)
            raise AssertionError("frozen input accepted a second Win32 writer")

        _, locked_input_package_bytes, _ = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
            output_binding=locked_input_binding,
            during_publication_lock_hook=attempt_locked_input_write,
        )
        _require(
            input_write_attack_blocked
            and locked_input_package_bytes == package_bytes
            and locked_input_output.read_bytes() == package_bytes,
            "input lock attack changed the published package",
        )
        locked_input_output.unlink()
        negative_labels.append("reject_input_write_during_atomic_publication")

        locked_delete_output = evidence_root / "locked-delete-output.json"
        locked_delete_binding = _resolve_output_path(
            repository_root,
            locked_delete_output,
        )
        input_delete_attack_blocked = False

        def attempt_locked_input_delete(_temporary: Path) -> None:
            nonlocal input_delete_attack_blocked
            require_kernel_sharing_denial(
                lambda: publication_trace_path.unlink(),
                "input deletion during atomic publication",
            )
            input_delete_attack_blocked = True

        _, locked_delete_package_bytes, _ = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
            output_binding=locked_delete_binding,
            during_publication_lock_hook=attempt_locked_input_delete,
        )
        _require(
            input_delete_attack_blocked
            and publication_trace_path.read_bytes() == publication_trace_payload
            and locked_delete_package_bytes == package_bytes
            and locked_delete_output.read_bytes() == package_bytes,
            "input delete attack changed an input or published package",
        )
        locked_delete_output.unlink()
        negative_labels.append("reject_input_delete_during_atomic_publication")

        replacement_input_path = evidence_root / "replacement-trace.json"
        replacement_input_path.write_bytes(publication_trace_payload + b"replace")
        locked_replace_output = evidence_root / "locked-replace-output.json"
        locked_replace_binding = _resolve_output_path(
            repository_root,
            locked_replace_output,
        )
        input_replace_attack_blocked = False

        def attempt_locked_input_replace(_temporary: Path) -> None:
            nonlocal input_replace_attack_blocked
            require_kernel_sharing_denial(
                lambda: os.replace(
                    replacement_input_path,
                    publication_trace_path,
                ),
                "input replacement during atomic publication",
            )
            input_replace_attack_blocked = True

        _, locked_replace_package_bytes, _ = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
            output_binding=locked_replace_binding,
            during_publication_lock_hook=attempt_locked_input_replace,
        )
        _require(
            input_replace_attack_blocked
            and replacement_input_path.is_file()
            and publication_trace_path.read_bytes() == publication_trace_payload
            and locked_replace_package_bytes == package_bytes
            and locked_replace_output.read_bytes() == package_bytes,
            "input replacement attack changed an input or published package",
        )
        replacement_input_path.unlink()
        locked_replace_output.unlink()
        negative_labels.append("reject_input_replace_during_atomic_publication")

        input_parent = builder_fixture_path.parent
        input_parent_backup = input_parent.with_name(
            input_parent.name + ".replacement-backup"
        )
        input_parent_output = evidence_root / "input-parent-output.json"
        input_parent_binding = _resolve_output_path(
            repository_root,
            input_parent_output,
        )
        input_parent_attack_blocked = False

        def attempt_input_parent_replace(_temporary: Path) -> None:
            nonlocal input_parent_attack_blocked
            require_kernel_sharing_denial(
                lambda: os.replace(input_parent, input_parent_backup),
                "input parent replacement during atomic publication",
            )
            input_parent_attack_blocked = True

        _, input_parent_package_bytes, _ = assemble_document_from_paths(
            repository_root,
            matrix_path,
            staging_path,
            output_binding=input_parent_binding,
            during_publication_lock_hook=attempt_input_parent_replace,
        )
        _require(
            input_parent_attack_blocked
            and input_parent.is_dir()
            and not os.path.lexists(input_parent_backup)
            and input_parent_package_bytes == package_bytes
            and input_parent_output.read_bytes() == package_bytes,
            "input parent replacement attack changed the publication",
        )
        input_parent_output.unlink()
        negative_labels.append(
            "reject_input_parent_replace_during_atomic_publication"
        )

        reparse_target = evidence_root / "input-parent-reparse-target"
        reparse_target.mkdir()
        prepared_input_reparse = evidence_root / "prepared-input-parent-reparse"
        _require(
            _create_test_reparse_directory(
                reparse_target,
                prepared_input_reparse,
            ),
            "platform cannot create the input-parent reparse fixture",
        )
        reparse_output = evidence_root / "input-parent-reparse-output.json"
        reparse_binding = _resolve_output_path(
            repository_root,
            reparse_output,
        )
        input_parent_reparse_attack_blocked = False

        def perform_input_parent_reparse_swap() -> None:
            os.replace(input_parent, input_parent_backup)
            os.replace(prepared_input_reparse, input_parent)

        def attempt_input_parent_reparse(_temporary: Path) -> None:
            nonlocal input_parent_reparse_attack_blocked
            require_kernel_sharing_denial(
                perform_input_parent_reparse_swap,
                "input parent reparse swap during atomic publication",
            )
            input_parent_reparse_attack_blocked = True

        try:
            _, reparse_package_bytes, _ = assemble_document_from_paths(
                repository_root,
                matrix_path,
                staging_path,
                output_binding=reparse_binding,
                during_publication_lock_hook=attempt_input_parent_reparse,
            )
        finally:
            if os.path.lexists(input_parent_backup):
                if os.path.lexists(input_parent):
                    _remove_test_reparse_directory(input_parent)
                os.replace(input_parent_backup, input_parent)
        _require(
            input_parent_reparse_attack_blocked
            and input_parent.is_dir()
            and not os.path.lexists(input_parent_backup)
            and _is_reparse_stat(os.lstat(prepared_input_reparse))
            and reparse_package_bytes == package_bytes
            and reparse_output.read_bytes() == package_bytes,
            "input parent reparse swap changed the publication",
        )
        reparse_output.unlink()
        _remove_test_reparse_directory(prepared_input_reparse)
        reparse_target.rmdir()
        negative_labels.append(
            "reject_input_parent_reparse_during_atomic_publication"
        )

        input_close_output = evidence_root / "input-close-output.json"
        input_close_binding = _resolve_output_path(
            repository_root,
            input_close_output,
        )
        original_open_locked_input = globals()[
            "_windows_open_locked_input_stream"
        ]
        injected_input_streams: list[Any] = []

        class FailingInputClose:
            def __init__(self, stream: Any) -> None:
                self.stream = stream

            @property
            def closed(self) -> bool:
                return self.stream.closed

            def close(self) -> None:
                raise OSError("injected input stream close failure")

        def open_failing_input(expected: FileSnapshot) -> Any:
            wrapper = FailingInputClose(original_open_locked_input(expected))
            injected_input_streams.append(wrapper)
            return wrapper

        globals()["_windows_open_locked_input_stream"] = open_failing_input
        try:
            try:
                assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                    output_binding=input_close_binding,
                )
            except CommittedOutputCleanupError as exc:
                _require(
                    "do not retry publication" in str(exc),
                    "input close failure lost committed classification",
                )
            else:
                raise AssertionError(
                    "input close failure did not report committed cleanup"
                )
        finally:
            globals()["_windows_open_locked_input_stream"] = (
                original_open_locked_input
            )
            for wrapper in injected_input_streams:
                wrapper.stream.close()
        _require(
            input_close_output.read_bytes() == package_bytes
            and not list(evidence_root.glob(f".{input_close_output.name}.*.tmp")),
            "input close failure lost committed output or left a temporary",
        )
        input_close_output.unlink()
        negative_labels.append("recover_input_lock_close_failure_after_commit")

        temp_write_output = evidence_root / "temp-write-attack-output.json"
        temp_write_binding = _resolve_output_path(
            repository_root,
            temp_write_output,
        )
        temp_write_attack_blocked = False

        def attempt_temp_write_reopen(temporary: Path) -> None:
            nonlocal temp_write_attack_blocked
            handle = _CREATE_FILE_W(
                str(temporary),
                _GENERIC_WRITE,
                _FILE_SHARE_READ | _FILE_SHARE_WRITE | _FILE_SHARE_DELETE,
                None,
                _OPEN_EXISTING,
                _FILE_ATTRIBUTE_NORMAL,
                None,
            )
            value = _windows_handle_value(handle)
            if value == _INVALID_HANDLE_VALUE:
                error = ctypes.get_last_error()
                _require(
                    error == _ERROR_SHARING_VIOLATION,
                    "temp write reopen failed for a reason other than sharing",
                )
                temp_write_attack_blocked = True
                return
            try:
                descriptor = msvcrt.open_osfhandle(
                    value,
                    os.O_WRONLY | os.O_BINARY,
                )
            except BaseException:
                _windows_close_handle(value)
                raise
            with os.fdopen(descriptor, "wb") as attack_stream:
                attack_stream.write(b"X" * len(package_bytes))
                attack_stream.flush()
                os.fsync(attack_stream.fileno())
            raise AssertionError(
                "exclusive temp handle allowed a second Win32 writer"
            )

        _write_new_file(
            temp_write_binding,
            package_bytes,
            before_atomic_rename_hook=attempt_temp_write_reopen,
        )
        _require(
            temp_write_attack_blocked
            and temp_write_output.read_bytes() == package_bytes
            and not list(
                evidence_root.glob(f".{temp_write_output.name}.*.tmp")
            ),
            "temp write attack changed final bytes or left a temporary",
        )
        temp_write_output.unlink()
        negative_labels.append(
            "reject_temp_write_reopen_before_atomic_rename"
        )

        replacement_parent = evidence_root / "replacement-output-parent"
        replacement_parent.mkdir()
        replacement_backup = evidence_root / "replacement-output-parent.original"
        replacement_output = replacement_parent / "package.json"
        replacement_binding = _resolve_output_path(
            repository_root,
            replacement_output,
        )
        parent_lock_isolation_blocked = False
        with _lock_output_parent_chain(replacement_binding):
            require_kernel_sharing_denial(
                lambda: os.replace(replacement_parent, replacement_backup),
                "output parent replacement before temp creation",
            )
            parent_lock_isolation_blocked = True
        _require(
            parent_lock_isolation_blocked
            and replacement_parent.is_dir()
            and not os.path.lexists(replacement_backup),
            "parent-chain handle did not independently block replacement",
        )
        parent_attack_blocked = False

        def replace_output_parent() -> None:
            nonlocal parent_attack_blocked
            require_kernel_sharing_denial(
                lambda: os.replace(replacement_parent, replacement_backup),
                "output parent replacement",
            )
            parent_attack_blocked = True
            raise AssemblyError(
                "output parent replacement was blocked by the kernel lock"
            )

        def publish_with_replaced_parent() -> None:
            _write_new_file(
                replacement_binding,
                package_bytes,
                after_temp_write_hook=replace_output_parent,
            )

        reject(
            "reject_output_parent_replacement",
            publish_with_replaced_parent,
            "blocked by the kernel lock",
        )
        _require(
            parent_attack_blocked
            and not os.path.lexists(replacement_output)
            and not os.path.lexists(replacement_backup)
            and not list(replacement_parent.glob(".*.tmp")),
            "parent replacement attack was not blocked and cleaned",
        )
        os.replace(replacement_parent, replacement_backup)
        os.replace(replacement_backup, replacement_parent)

        junction_parent = evidence_root / "junction-output-parent"
        junction_parent.mkdir()
        junction_backup = evidence_root / "junction-output-parent.original"
        junction_target = evidence_root / "junction-output-target"
        junction_target.mkdir()
        junction_output = junction_parent / "package.json"
        junction_binding = _resolve_output_path(
            repository_root,
            junction_output,
        )
        junction_lock_isolation_blocked = False
        with _lock_output_parent_chain(junction_binding):
            require_kernel_sharing_denial(
                lambda: os.replace(junction_parent, junction_backup),
                "output parent junction replacement before temp creation",
            )
            junction_lock_isolation_blocked = True
        _require(
            junction_lock_isolation_blocked
            and junction_parent.is_dir()
            and not os.path.lexists(junction_backup),
            "parent-chain handle did not independently block junction replacement",
        )
        junction_attack_blocked = False

        def replace_output_parent_with_reparse() -> None:
            nonlocal junction_attack_blocked
            require_kernel_sharing_denial(
                lambda: os.replace(junction_parent, junction_backup),
                "output parent junction replacement",
            )
            junction_attack_blocked = True
            raise AssemblyError(
                "output parent junction replacement was blocked by the kernel lock"
            )

        def publish_through_reparse_parent() -> None:
            _write_new_file(
                junction_binding,
                package_bytes,
                after_temp_write_hook=replace_output_parent_with_reparse,
            )

        reject(
            "reject_output_parent_reparse",
            publish_through_reparse_parent,
            "blocked by the kernel lock",
        )
        _require(
            junction_attack_blocked
            and not os.path.lexists(junction_output)
            and not os.path.lexists(junction_backup)
            and not list(junction_parent.glob(".*.tmp")),
            "junction replacement attack was not blocked and cleaned",
        )
        os.replace(junction_parent, junction_backup)
        _require(
            _create_test_reparse_directory(junction_target, junction_parent),
            "platform cannot create an output-parent reparse point after unlock",
        )
        _remove_test_reparse_directory(junction_parent)
        os.replace(junction_backup, junction_parent)

        competing_output = evidence_root / "competing-output.json"
        competing_payload = b"synthetic-competing-writer"
        competing_binding = _resolve_output_path(
            repository_root,
            competing_output,
        )

        def create_competing_output() -> None:
            competing_output.write_bytes(competing_payload)

        reject(
            "reject_atomic_publish_existing_target",
            lambda: _write_new_file(
                competing_binding,
                package_bytes,
                after_temp_write_hook=create_competing_output,
            ),
            "atomic output rename failed without overwrite",
        )
        _require(
            competing_output.read_bytes() == competing_payload
            and not list(
                evidence_root.glob(f".{competing_output.name}.*.tmp")
            ),
            "atomic output rename overwrote the target or left a temporary",
        )
        competing_output.unlink()

        open_osfhandle_output = (
            evidence_root / "open-osfhandle-interrupted-output.json"
        )
        open_osfhandle_binding = _resolve_output_path(
            repository_root,
            open_osfhandle_output,
        )
        original_open_osfhandle = msvcrt.open_osfhandle
        captured_raw_handles: list[int] = []

        def interrupt_open_osfhandle_ownership(
            handle: int,
            *args: Any,
            **kwargs: Any,
        ) -> Any:
            del args, kwargs
            captured_raw_handles.append(handle)
            raise KeyboardInterrupt("synthetic open_osfhandle interruption")

        msvcrt.open_osfhandle = interrupt_open_osfhandle_ownership
        try:
            try:
                _write_new_file(open_osfhandle_binding, package_bytes)
            except KeyboardInterrupt:
                pass
            else:
                raise AssertionError(
                    "open_osfhandle interruption did not propagate"
                )
        finally:
            msvcrt.open_osfhandle = original_open_osfhandle
        _require(
            len(captured_raw_handles) == 1
            and _windows_handle_is_closed(captured_raw_handles[0])
            and not os.path.lexists(open_osfhandle_output)
            and not list(
                evidence_root.glob(
                    f".{open_osfhandle_output.name}.*.tmp"
                )
            ),
            "open_osfhandle interruption leaked a handle, temp, or final",
        )
        negative_labels.append(
            "reject_open_osfhandle_baseexception_temp_leak"
        )

        fstat_output = evidence_root / "fstat-interrupted-output.json"
        fstat_binding = _resolve_output_path(
            repository_root,
            fstat_output,
        )
        original_fstat = os.fstat
        fstat_descriptors: list[int] = []

        def interrupt_identity_fstat(descriptor: int) -> Any:
            fstat_descriptors.append(descriptor)
            raise KeyboardInterrupt("synthetic fstat interruption")

        os.fstat = interrupt_identity_fstat
        try:
            try:
                _write_new_file(fstat_binding, package_bytes)
            except KeyboardInterrupt:
                pass
            else:
                raise AssertionError("fstat interruption did not propagate")
        finally:
            os.fstat = original_fstat
        _require(
            len(fstat_descriptors) == 1,
            "fstat interruption did not capture exactly one descriptor",
        )
        try:
            original_fstat(fstat_descriptors[0])
        except OSError:
            fstat_descriptor_closed = True
        else:
            fstat_descriptor_closed = False
        _require(
            fstat_descriptor_closed
            and not os.path.lexists(fstat_output)
            and not list(
                evidence_root.glob(f".{fstat_output.name}.*.tmp")
            ),
            "fstat interruption leaked a descriptor, temp, or final",
        )
        negative_labels.append("reject_fstat_baseexception_handle_leak")

        fdopen_output = evidence_root / "fdopen-interrupted-output.json"
        fdopen_binding = _resolve_output_path(
            repository_root,
            fdopen_output,
        )
        original_fdopen = os.fdopen
        captured_descriptors: list[int] = []

        def interrupt_before_fdopen_ownership(
            descriptor: int,
            *args: Any,
            **kwargs: Any,
        ) -> Any:
            del args, kwargs
            captured_descriptors.append(descriptor)
            raise KeyboardInterrupt("synthetic fdopen interruption")

        os.fdopen = interrupt_before_fdopen_ownership
        try:
            try:
                _write_new_file(
                    fdopen_binding,
                    package_bytes,
                )
            except KeyboardInterrupt:
                pass
            else:
                raise AssertionError("fdopen interruption did not propagate")
        finally:
            os.fdopen = original_fdopen
        _require(
            len(captured_descriptors) == 1,
            "fdopen interruption did not capture exactly one descriptor",
        )
        try:
            os.fstat(captured_descriptors[0])
        except OSError:
            descriptor_closed = True
        else:
            descriptor_closed = False
        _require(
            descriptor_closed
            and not os.path.lexists(fdopen_output)
            and not list(
                evidence_root.glob(f".{fdopen_output.name}.*.tmp")
            ),
            "fdopen interruption leaked a descriptor, temp, or final",
        )
        negative_labels.append("reject_fdopen_baseexception_handle_leak")

        rename_interrupt_output = (
            evidence_root / "rename-interrupt-output.json"
        )
        rename_interrupt_binding = _resolve_output_path(
            repository_root,
            rename_interrupt_output,
        )
        original_atomic_rename = _windows_rename_opened_temporary

        def rename_then_interrupt(handle: int, destination: Path) -> None:
            original_atomic_rename(handle, destination)
            raise KeyboardInterrupt("synthetic post-rename interruption")

        globals()["_windows_rename_opened_temporary"] = rename_then_interrupt
        try:
            _write_new_file(
                rename_interrupt_binding,
                package_bytes,
            )
        finally:
            globals()["_windows_rename_opened_temporary"] = (
                original_atomic_rename
            )
        _require(
            rename_interrupt_output.read_bytes() == package_bytes
            and not list(
                evidence_root.glob(
                    f".{rename_interrupt_output.name}.*.tmp"
                )
            ),
            "post-rename interruption lost or changed committed output",
        )
        rename_interrupt_output.unlink()
        negative_labels.append(
            "recover_rename_success_then_keyboard_interrupt"
        )

        close_error_output = evidence_root / "close-error-output.json"
        close_error_binding = _resolve_output_path(
            repository_root,
            close_error_output,
        )

        class CloseThenRaiseStream:
            def __init__(self, wrapped: Any) -> None:
                self._wrapped = wrapped

            @property
            def closed(self) -> bool:
                return bool(self._wrapped.closed)

            def close(self) -> None:
                self._wrapped.close()
                raise OSError("synthetic error after real stream close")

            def __getattr__(self, name: str) -> Any:
                return getattr(self._wrapped, name)

        def fdopen_with_close_error(
            descriptor: int,
            *args: Any,
            **kwargs: Any,
        ) -> CloseThenRaiseStream:
            return CloseThenRaiseStream(
                original_fdopen(descriptor, *args, **kwargs)
            )

        os.fdopen = fdopen_with_close_error
        try:
            _write_new_file(close_error_binding, package_bytes)
        finally:
            os.fdopen = original_fdopen
        _require(
            close_error_output.read_bytes() == package_bytes
            and not list(
                evidence_root.glob(f".{close_error_output.name}.*.tmp")
            ),
            "close-after-commit error lost or changed committed output",
        )
        close_error_output.unlink()
        negative_labels.append("recover_close_after_commit_oserror")

        payload_drift_output = evidence_root / "payload-drift-output.json"
        payload_drift_binding = _resolve_output_path(
            repository_root,
            payload_drift_output,
        )
        drifted_payload = b"synthetic post-rename payload drift"
        payload_drift_identities: list[tuple[int, int]] = []

        class CloseThenDriftThenRaiseStream:
            def __init__(self, wrapped: Any) -> None:
                self._wrapped = wrapped

            @property
            def closed(self) -> bool:
                return bool(self._wrapped.closed)

            def close(self) -> None:
                self._wrapped.close()
                before = os.lstat(payload_drift_output)
                payload_drift_identities.append(
                    (int(before.st_dev), int(before.st_ino))
                )
                payload_drift_output.write_bytes(drifted_payload)
                after = os.lstat(payload_drift_output)
                payload_drift_identities.append(
                    (int(after.st_dev), int(after.st_ino))
                )
                raise OSError(
                    "synthetic error after close and post-rename payload drift"
                )

            def __getattr__(self, name: str) -> Any:
                return getattr(self._wrapped, name)

        def fdopen_with_post_rename_drift(
            descriptor: int,
            *args: Any,
            **kwargs: Any,
        ) -> CloseThenDriftThenRaiseStream:
            return CloseThenDriftThenRaiseStream(
                original_fdopen(descriptor, *args, **kwargs)
            )

        os.fdopen = fdopen_with_post_rename_drift
        payload_drift_message = ""
        payload_drift_was_misclassified_committed = False
        try:
            try:
                _write_new_file(payload_drift_binding, package_bytes)
            except AssemblyError as exc:
                payload_drift_message = str(exc)
                payload_drift_was_misclassified_committed = isinstance(
                    exc,
                    CommittedOutputCleanupError,
                )
            else:
                raise AssertionError(
                    "post-rename payload drift was accepted as committed"
                )
        finally:
            os.fdopen = original_fdopen
        _require(
            not payload_drift_was_misclassified_committed
            and len(payload_drift_identities) == 2
            and payload_drift_identities[0] == payload_drift_identities[1]
            and (
                "output rename completed but final identity and payload hash "
                "could not be verified"
                in payload_drift_message
            )
            and "do not retry publication" not in payload_drift_message
            and payload_drift_output.read_bytes() == drifted_payload
            and not list(
                evidence_root.glob(f".{payload_drift_output.name}.*.tmp")
            ),
            "post-rename payload drift was lost or misclassified as committed",
        )
        payload_drift_output.unlink()
        negative_labels.append(
            "reject_post_rename_payload_drift_as_committed"
        )

        parent_close_output = evidence_root / "parent-close-output.json"
        parent_close_binding = _resolve_output_path(
            repository_root,
            parent_close_output,
        )
        original_close_handle = _windows_close_handle

        def parent_close_then_raise(handle: int) -> None:
            original_close_handle(handle)
            if os.path.lexists(parent_close_output):
                raise AssemblyError(
                    "synthetic error after real parent handle close"
                )

        globals()["_windows_close_handle"] = parent_close_then_raise
        try:
            _write_new_file(parent_close_binding, package_bytes)
        finally:
            globals()["_windows_close_handle"] = original_close_handle
        _require(
            parent_close_output.read_bytes() == package_bytes
            and not list(
                evidence_root.glob(f".{parent_close_output.name}.*.tmp")
            ),
            "parent-close error lost or changed committed output",
        )
        parent_close_output.unlink()
        negative_labels.append("recover_parent_close_after_commit_error")

        unwind_close_output = evidence_root / "unwind-close-output.json"
        unwind_close_binding = _resolve_output_path(
            repository_root,
            unwind_close_output,
        )
        original_open_path_handle = _windows_open_path_handle
        locked_parent_handles: set[int] = set()
        leaked_parent_handles: list[int] = []
        unwind_started = False
        close_failure_injected = False

        def track_locked_parent_handle(
            path: Path,
            *,
            desired_access: int,
            share_delete: bool,
            directory: bool,
        ) -> int:
            handle = original_open_path_handle(
                path,
                desired_access=desired_access,
                share_delete=share_delete,
                directory=directory,
            )
            if (
                directory
                and not share_delete
                and (desired_access & _DELETE_ACCESS) != 0
            ):
                locked_parent_handles.add(handle)
            return handle

        def fail_one_parent_close_during_unwind(handle: int) -> None:
            nonlocal close_failure_injected
            if (
                unwind_started
                and handle in locked_parent_handles
                and not close_failure_injected
            ):
                close_failure_injected = True
                leaked_parent_handles.append(handle)
                raise AssemblyError(
                    "synthetic valid parent handle close failure"
                )
            original_close_handle(handle)

        def fail_after_temp_write() -> None:
            nonlocal unwind_started
            unwind_started = True
            raise AssemblyError("synthetic body failure")

        globals()["_windows_open_path_handle"] = track_locked_parent_handle
        globals()["_windows_close_handle"] = (
            fail_one_parent_close_during_unwind
        )
        unwind_close_message = ""
        leaked_parent_handle_was_open = False
        try:
            try:
                _write_new_file(
                    unwind_close_binding,
                    package_bytes,
                    after_temp_write_hook=fail_after_temp_write,
                )
            except AssemblyError as exc:
                unwind_close_message = str(exc)
            else:
                raise AssertionError(
                    "parent close failure during unwind was accepted"
                )
        finally:
            globals()["_windows_open_path_handle"] = (
                original_open_path_handle
            )
            globals()["_windows_close_handle"] = original_close_handle
            for handle in leaked_parent_handles:
                if not _windows_handle_is_closed(handle):
                    leaked_parent_handle_was_open = True
                    original_close_handle(handle)
        _require(
            close_failure_injected
            and len(leaked_parent_handles) == 1
            and leaked_parent_handle_was_open
            and "pre-commit output parent handle cleanup failed"
            in unwind_close_message
            and (
                "original_failure=AssemblyError: synthetic body failure"
                in unwind_close_message
            )
            and not os.path.lexists(unwind_close_output)
            and not list(
                evidence_root.glob(f".{unwind_close_output.name}.*.tmp")
            ),
            "parent close failure during unwind was hidden or leaked output",
        )
        negative_labels.append(
            "reject_parent_handle_close_failure_during_unwind"
        )

        competing_close_output = evidence_root / "competing-close-output.json"
        competing_close_binding = _resolve_output_path(
            repository_root,
            competing_close_output,
        )
        competing_payload = b"synthetic competing writer"
        competing_parent_handles: set[int] = set()
        competing_leaked_handles: list[int] = []
        competing_unwind_started = False
        competing_close_failure_injected = False

        def track_competing_parent_handle(
            path: Path,
            *,
            desired_access: int,
            share_delete: bool,
            directory: bool,
        ) -> int:
            handle = original_open_path_handle(
                path,
                desired_access=desired_access,
                share_delete=share_delete,
                directory=directory,
            )
            if (
                directory
                and not share_delete
                and (desired_access & _DELETE_ACCESS) != 0
            ):
                competing_parent_handles.add(handle)
            return handle

        def fail_competing_parent_close(handle: int) -> None:
            nonlocal competing_close_failure_injected
            if (
                competing_unwind_started
                and handle in competing_parent_handles
                and not competing_close_failure_injected
            ):
                competing_close_failure_injected = True
                competing_leaked_handles.append(handle)
                raise AssemblyError(
                    "synthetic competing parent handle close failure"
                )
            original_close_handle(handle)

        def publish_competing_target(_temporary: Path) -> None:
            nonlocal competing_unwind_started
            competing_close_output.write_bytes(competing_payload)
            competing_unwind_started = True

        globals()["_windows_open_path_handle"] = track_competing_parent_handle
        globals()["_windows_close_handle"] = fail_competing_parent_close
        competing_close_message = ""
        competing_was_misclassified_committed = False
        competing_leaked_handle_was_open = False
        try:
            try:
                _write_new_file(
                    competing_close_binding,
                    package_bytes,
                    before_atomic_rename_hook=publish_competing_target,
                )
            except AssemblyError as exc:
                competing_close_message = str(exc)
                competing_was_misclassified_committed = isinstance(
                    exc,
                    CommittedOutputCleanupError,
                )
            else:
                raise AssertionError(
                    "competing target plus parent close failure was accepted"
                )
        finally:
            globals()["_windows_open_path_handle"] = (
                original_open_path_handle
            )
            globals()["_windows_close_handle"] = original_close_handle
            for handle in competing_leaked_handles:
                if not _windows_handle_is_closed(handle):
                    competing_leaked_handle_was_open = True
                    original_close_handle(handle)
        _require(
            competing_close_failure_injected
            and len(competing_leaked_handles) == 1
            and competing_leaked_handle_was_open
            and not competing_was_misclassified_committed
            and "pre-commit output parent handle cleanup failed"
            in competing_close_message
            and "do not retry publication" not in competing_close_message
            and competing_close_output.read_bytes() == competing_payload
            and not list(
                evidence_root.glob(f".{competing_close_output.name}.*.tmp")
            ),
            "competing target was overwritten or misclassified as committed",
        )
        competing_close_output.unlink()
        negative_labels.append(
            "reject_competing_target_parent_close_failure_as_precommit"
        )

        hardlink_output = evidence_root / "hardlink-precommit-output.json"
        hardlink_binding = _resolve_output_path(
            repository_root,
            hardlink_output,
        )
        hardlink_parent_handles: set[int] = set()
        hardlink_leaked_handles: list[int] = []
        hardlink_temporary_paths: list[Path] = []
        hardlink_temporary_identity: tuple[int, int] | None = None
        hardlink_unwind_started = False
        hardlink_close_failure_injected = False

        def track_hardlink_parent_handle(
            path: Path,
            *,
            desired_access: int,
            share_delete: bool,
            directory: bool,
        ) -> int:
            handle = original_open_path_handle(
                path,
                desired_access=desired_access,
                share_delete=share_delete,
                directory=directory,
            )
            if (
                directory
                and not share_delete
                and (desired_access & _DELETE_ACCESS) != 0
            ):
                hardlink_parent_handles.add(handle)
            return handle

        def fail_hardlink_parent_close(handle: int) -> None:
            nonlocal hardlink_close_failure_injected
            if (
                hardlink_unwind_started
                and handle in hardlink_parent_handles
                and not hardlink_close_failure_injected
            ):
                hardlink_close_failure_injected = True
                hardlink_leaked_handles.append(handle)
                raise AssemblyError(
                    "synthetic hardlink parent handle close failure"
                )
            original_close_handle(handle)

        def link_temp_to_final_then_fail(temporary: Path) -> None:
            nonlocal hardlink_temporary_identity, hardlink_unwind_started
            inspected = os.lstat(temporary)
            hardlink_temporary_identity = (
                int(inspected.st_dev),
                int(inspected.st_ino),
            )
            hardlink_temporary_paths.append(temporary)
            os.link(temporary, hardlink_output)
            hardlink_unwind_started = True
            raise AssemblyError("synthetic pre-rename hardlink failure")

        globals()["_windows_open_path_handle"] = track_hardlink_parent_handle
        globals()["_windows_close_handle"] = fail_hardlink_parent_close
        hardlink_message = ""
        hardlink_was_misclassified_committed = False
        hardlink_leaked_handle_was_open = False
        try:
            try:
                _write_new_file(
                    hardlink_binding,
                    package_bytes,
                    before_atomic_rename_hook=link_temp_to_final_then_fail,
                )
            except AssemblyError as exc:
                hardlink_message = str(exc)
                hardlink_was_misclassified_committed = isinstance(
                    exc,
                    CommittedOutputCleanupError,
                )
            else:
                raise AssertionError(
                    "pre-rename same-identity hardlink was accepted as committed"
                )
        finally:
            globals()["_windows_open_path_handle"] = original_open_path_handle
            globals()["_windows_close_handle"] = original_close_handle
            for handle in hardlink_leaked_handles:
                if not _windows_handle_is_closed(handle):
                    hardlink_leaked_handle_was_open = True
                    original_close_handle(handle)
        hardlink_final_stat = os.lstat(hardlink_output)
        _require(
            hardlink_close_failure_injected
            and len(hardlink_leaked_handles) == 1
            and hardlink_leaked_handle_was_open
            and not hardlink_was_misclassified_committed
            and "pre-commit output parent handle cleanup failed"
            in hardlink_message
            and "do not retry publication" not in hardlink_message
            and hardlink_temporary_identity is not None
            and _same_physical_identity(
                hardlink_final_stat,
                hardlink_temporary_identity,
            )
            and hardlink_output.read_bytes() == package_bytes
            and len(hardlink_temporary_paths) == 1
            and not os.path.lexists(hardlink_temporary_paths[0])
            and not list(
                evidence_root.glob(f".{hardlink_output.name}.*.tmp")
            ),
            "pre-rename same-identity hardlink was misclassified or leaked its temp",
        )
        hardlink_output.unlink()
        negative_labels.append(
            "reject_pre_rename_same_identity_hardlink_as_committed"
        )

        permission_output = evidence_root / "permission-precommit-output.json"
        permission_binding = _resolve_output_path(
            repository_root,
            permission_output,
        )
        original_lstat = os.lstat
        permission_temporary: Path | None = None
        deny_temporary_lstat_once = False

        def deny_one_temporary_lstat(path: Any) -> Any:
            nonlocal deny_temporary_lstat_once
            if (
                permission_temporary is not None
                and Path(path) == permission_temporary
                and deny_temporary_lstat_once
            ):
                deny_temporary_lstat_once = False
                raise PermissionError(
                    "synthetic temporary lstat permission failure"
                )
            return original_lstat(path)

        def fail_before_rename_with_lstat_denied(temporary: Path) -> None:
            nonlocal permission_temporary, deny_temporary_lstat_once
            permission_temporary = temporary
            os.link(temporary, permission_output)
            deny_temporary_lstat_once = True
            raise AssemblyError("synthetic pre-rename permission fixture")

        os.lstat = deny_one_temporary_lstat
        permission_message = ""
        permission_was_misclassified_committed = False
        try:
            try:
                _write_new_file(
                    permission_binding,
                    package_bytes,
                    before_atomic_rename_hook=(
                        fail_before_rename_with_lstat_denied
                    ),
                )
            except AssemblyError as exc:
                permission_message = str(exc)
                permission_was_misclassified_committed = isinstance(
                    exc,
                    CommittedOutputCleanupError,
                )
            else:
                raise AssertionError(
                    "temporary lstat permission failure was accepted"
                )
        finally:
            os.lstat = original_lstat
        _require(
            permission_temporary is not None
            and not permission_was_misclassified_committed
            and "cannot prove output temporary path is absent"
            in permission_message
            and "do not retry publication" not in permission_message
            and permission_output.read_bytes() == package_bytes
            and not os.path.lexists(permission_temporary)
            and not list(
                evidence_root.glob(f".{permission_output.name}.*.tmp")
            ),
            "temporary lstat permission failure was misclassified or leaked output",
        )
        permission_output.unlink()
        negative_labels.append(
            "reject_temp_absence_permission_error_as_committed"
        )

        interrupted_output = evidence_root / "interrupted-output.json"
        interrupted_binding = _resolve_output_path(
            repository_root,
            interrupted_output,
        )

        def interrupt_after_temp_write() -> None:
            raise KeyboardInterrupt("synthetic interruption")

        try:
            _write_new_file(
                interrupted_binding,
                package_bytes,
                after_temp_write_hook=interrupt_after_temp_write,
            )
        except KeyboardInterrupt:
            pass
        else:
            raise AssertionError("KeyboardInterrupt did not stop output publication")
        _require(
            not os.path.lexists(interrupted_output)
            and not list(
                evidence_root.glob(f".{interrupted_output.name}.*.tmp")
            ),
            "interrupted atomic output left a final or temporary file",
        )
        negative_labels.append("reject_keyboard_interrupt_partial_output")

        resigned_receipt = copy.deepcopy(build_receipt)
        resigned_report = copy.deepcopy(capture_report)
        resigned_report["source_manifest"][0]["sha256"] = "2" * 64
        resigned_receipt["source_hash"] = _sha256_bytes(
            canonical_json_bytes(resigned_report["source_manifest"])
        )
        resigned_receipt = _seal(
            resigned_receipt,
            BUILD_IDENTITY_HASH_FIELD,
        )
        resigned_report["build_identity_receipt"] = copy.deepcopy(
            resigned_receipt
        )
        resigned_report = _seal(resigned_report, "capture_report_hash")
        resigned_async = copy.deepcopy(async_manifest)
        resigned_async["envelope"]["build_identity_receipt_hash"] = (
            resigned_receipt[BUILD_IDENTITY_HASH_FIELD]
        )
        for entry in resigned_async["entries"]:
            entry["build_identity_receipt_hash"] = resigned_receipt[
                BUILD_IDENTITY_HASH_FIELD
            ]
            entry["source_hash"] = resigned_receipt["source_hash"]
        _reseal_async_manifest(resigned_async)
        original_uart_payloads: dict[Path, bytes] = {}
        resigned_uart_payloads: dict[Path, bytes] = {}
        resigned_build_payload = canonical_json_bytes(resigned_receipt)
        for port in STARTUP_UART_PORT_ORDER:
            trace_path = repository_root / PurePosixPath(
                trace_pair_paths[port]
            )
            report_path = repository_root / PurePosixPath(
                comparison_report_paths[port]
            )
            original_uart_payloads[trace_path] = trace_path.read_bytes()
            original_uart_payloads[report_path] = report_path.read_bytes()
            trace_pair = _load_json_bytes(
                original_uart_payloads[trace_path],
                "synthetic UART trace pair",
            )
            trace_pair["build_identity_receipt_hash"] = resigned_receipt[
                BUILD_IDENTITY_HASH_FIELD
            ]
            resigned_trace_payload = canonical_json_bytes(trace_pair)
            _, resigned_uart_report = build_trace_comparison_from_payloads(
                resigned_trace_payload,
                resigned_build_payload,
                reference_build_receipt_path.read_bytes(),
            )
            resigned_uart_payloads[trace_path] = resigned_trace_payload
            resigned_uart_payloads[report_path] = (
                _UART_TRACE_BUILDER._canonical_json_bytes(
                    resigned_uart_report
                )
                + b"\n"
            )
        try:
            _write_json(build_receipt_path, resigned_receipt)
            _write_json(capture_report_path, resigned_report)
            _write_json(async_manifest_path, resigned_async)
            for uart_path, payload in resigned_uart_payloads.items():
                uart_path.write_bytes(payload)
            reject(
                "reject_selector_stale_after_resigned_build_identity",
                lambda: assemble_document_from_paths(
                    repository_root,
                    matrix_path,
                    staging_path,
                ),
                "selector coverage differs from planned receipts",
            )
        finally:
            _write_json(build_receipt_path, build_receipt)
            _write_json(capture_report_path, capture_report)
            _write_json(async_manifest_path, async_manifest)
            for uart_path, payload in original_uart_payloads.items():
                uart_path.write_bytes(payload)

        mismatched_objects = copy.deepcopy(
            formal_fixture.capture_compiled_objects
        )
        formal_entry_source = formal_fixture.contract.approved_hook_inventory[0][
            "source_path"
        ]
        mismatched_objects[formal_entry_source]["object_sha256"] = "0" * 64
        reject(
            "reject_formal_staged_object_capture_mismatch",
            lambda: _verify_formal_async_provenance(
                formal_fixture.package,
                formal_fixture.manifest,
                formal_fixture.build_receipt,
                mismatched_objects,
                formal_fixture.snapshots,
                formal_fixture.contract,
            ),
            "staged async object differs from capture report",
        )
        mismatched_map_snapshots = dict(formal_fixture.snapshots)
        formal_map_relative = formal_fixture.package["artifact_paths"]["map"]
        formal_map_snapshot = mismatched_map_snapshots[formal_map_relative]
        mismatched_map_bytes = formal_map_snapshot.data.replace(
            b"synthetic/entry.o",
            b"synthetic/decoy.o",
            1,
        )
        _require(
            mismatched_map_bytes != formal_map_snapshot.data,
            "formal MAP self-test mutation did not apply",
        )
        mismatched_map_snapshots[formal_map_relative] = formal_map_snapshot._replace(
            data=mismatched_map_bytes,
            sha256=_sha256_bytes(mismatched_map_bytes),
            size=len(mismatched_map_bytes),
        )
        reject(
            "reject_formal_map_provenance_mismatch",
            lambda: _verify_formal_async_provenance(
                formal_fixture.package,
                formal_fixture.manifest,
                formal_fixture.build_receipt,
                formal_fixture.capture_compiled_objects,
                mismatched_map_snapshots,
                formal_fixture.contract,
            ),
            "MAP_PROVIDER_OBJECT",
        )
        replay_mismatch = copy.deepcopy(formal_fixture.manifest)
        replay_mismatch["entries"][0]["linked_symbol"]["name"] = (
            "TamperedSafetyEntry"
        )
        _reseal_async_manifest(replay_mismatch)
        reject(
            "reject_formal_manifest_generator_replay_mismatch",
            lambda: _verify_formal_async_provenance(
                formal_fixture.package,
                replay_mismatch,
                formal_fixture.build_receipt,
                formal_fixture.capture_compiled_objects,
                formal_fixture.snapshots,
                formal_fixture.contract,
            ),
            "staged async manifest differs from deterministic generator replay",
        )

    _require(
        tuple(positive_labels) == SELF_TEST_POSITIVE_CHECKS,
        "assembler positive self-test list differs: "
        f"expected={SELF_TEST_POSITIVE_CHECKS!r}, actual={tuple(positive_labels)!r}",
    )
    _require(
        tuple(negative_labels) == SELF_TEST_NEGATIVE_MUTATIONS,
        "assembler negative self-test list differs: "
        f"expected={SELF_TEST_NEGATIVE_MUTATIONS!r}, actual={tuple(negative_labels)!r}",
    )
    return tuple(positive_labels), tuple(negative_labels)


def build_self_test_summary(
    positive_labels: Sequence[str],
    negative_labels: Sequence[str],
) -> dict[str, Any]:
    """Return a gate-neutral summary for synthetic assembler tests."""

    return {
        "summarySchemaVersion": 1,
        "toolId": f"{TOOL_ID}_self_test",
        "mode": "host_only_synthetic_self_test",
        "status": "implemented_fail_closed_post_seal_assembler",
        "path": (
            "LTD_MAIN_CPU2/tests/safety/tools/"
            "assemble_build_identity_evidence_package.py"
        ),
        "stagingManifestSchemaVersion": STAGING_MANIFEST_SCHEMA_VERSION,
        "stagingManifestFields": sorted(STAGING_MANIFEST_FIELDS),
        "stagingPackageFields": sorted(STAGING_PACKAGE_FIELDS),
        "startupUartTraceBindingFields": sorted(
            STAGING_UART_TRACE_BINDING_FIELDS
        ),
        "startupUartPortOrder": list(STARTUP_UART_PORT_ORDER),
        "startupUartEvidenceKind": STARTUP_UART_TRACE_EVIDENCE_KIND,
        "startupUartRequiredArtifactCount": STARTUP_UART_REQUIRED_ARTIFACT_COUNT,
        "startupUartArtifactIndexRule": STARTUP_UART_ARTIFACT_INDEX_RULE,
        "startupUartEvidenceResultRule": STARTUP_UART_EVIDENCE_RESULT_RULE,
        "startupUartFormalBindingGateBoundary": (
            STARTUP_UART_FORMAL_BINDING_GATE_BOUNDARY
        ),
        "formalBootstrapExecutionSourceClosure": {
            "loader": FORMAL_BOOTSTRAP_EXECUTION_SOURCE_CLOSURE_LOADER,
            "dependencyPathsAndSha256": sorted(
                [
                    {
                        "path": relative_path,
                        "sha256": _sha256_bytes(payload),
                    }
                    for relative_path, payload in (
                        FORMAL_BOOTSTRAP_EXECUTION_SOURCE_PAYLOADS.items()
                    )
                ],
                key=lambda item: item["path"].encode("utf-8"),
            ),
            "trustedRuntimeBoundary": (
                FORMAL_BOOTSTRAP_EXECUTION_SOURCE_TRUSTED_RUNTIME_BOUNDARY
            ),
            "authorizationOrder": (
                FORMAL_BOOTSTRAP_EXECUTION_SOURCE_AUTHORIZATION_ORDER
            ),
        },
        "positiveChecks": list(positive_labels),
        "negativeMutationCount": len(negative_labels),
        "negativeMutations": list(negative_labels),
        "comparesFrozenExpectedCoverage": True,
        "rehashesActualFilesBeforeAndAfterSeal": True,
        "locksInputsThroughAtomicPublish": True,
        "generatesRealReceipts": False,
        "changesGateState": False,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    parser.add_argument("--matrix", type=Path)
    parser.add_argument("--staging-manifest", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    _require(args.summary_json, "--summary-json is required")
    actual_values = (args.matrix, args.staging_manifest, args.output)
    if args.self_test:
        _require(
            not any(value is not None for value in actual_values),
            "self-test rejects assembly inputs",
        )
        return args
    missing = [
        name
        for name, value in (
            ("matrix", args.matrix),
            ("staging_manifest", args.staging_manifest),
            ("output", args.output),
        )
        if value is None
    ]
    _require(not missing, f"assembly inputs missing: {missing}")
    return args


def main() -> int:
    args = parse_args()
    if args.self_test:
        positive_labels, negative_labels = run_self_tests()
        summary = build_self_test_summary(positive_labels, negative_labels)
    else:
        repository_root = REPOSITORY_ROOT
        matrix_path = _authoritative_matrix_argument(args.matrix)
        output_binding = _resolve_output_path(repository_root, args.output)
        document, package_bytes, bound_file_count = assemble_document_from_paths(
            repository_root,
            matrix_path,
            args.staging_manifest,
            output_binding=output_binding,
            _bootstrap_authority_payloads=_FORMAL_BOOTSTRAP_SOURCE_PAYLOADS,
        )
        output_path = output_binding.path
        summary = {
            "summarySchemaVersion": 1,
            "toolId": TOOL_ID,
            "mode": "approved_decision20_package_assembly",
            "status": "assembled_gate_neutral",
            "outputPath": output_path.relative_to(repository_root).as_posix(),
            "outputSha256": _sha256_bytes(package_bytes),
            "packageCount": len(document["packages"]),
            "plannedBuildIdentitySetHash": document["planned_identity_set"][
                _CONTRACT.PLANNED_IDENTITY_SET_HASH_FIELD
            ],
            "decision20ApprovalBindingHash": document[
                "decision20_approval_binding_hash"
            ],
            "boundFileCount": bound_file_count,
            "stagingManifestSchemaVersion": STAGING_MANIFEST_SCHEMA_VERSION,
            "stagingManifestFields": sorted(STAGING_MANIFEST_FIELDS),
            "stagingPackageFields": sorted(STAGING_PACKAGE_FIELDS),
            "startupUartTraceBindingFields": sorted(
                STAGING_UART_TRACE_BINDING_FIELDS
            ),
            "startupUartPortOrder": list(STARTUP_UART_PORT_ORDER),
            "startupUartEvidenceKind": STARTUP_UART_TRACE_EVIDENCE_KIND,
            "startupUartRequiredArtifactCount": (
                STARTUP_UART_REQUIRED_ARTIFACT_COUNT
            ),
            "startupUartArtifactIndexRule": STARTUP_UART_ARTIFACT_INDEX_RULE,
            "startupUartEvidenceResultRule": STARTUP_UART_EVIDENCE_RESULT_RULE,
            "startupUartFormalBindingGateBoundary": (
                STARTUP_UART_FORMAL_BINDING_GATE_BOUNDARY
            ),
            "comparesFrozenExpectedCoverage": True,
            "rehashesActualFilesBeforeAndAfterSeal": True,
            "locksInputsThroughAtomicPublish": True,
            "generatesRealReceipts": True,
            "changesGateState": False,
        }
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
    except (AssemblyError, ReceiptContractError, OSError, UnicodeError) as exc:
        print(f"{TOOL_ID}: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
