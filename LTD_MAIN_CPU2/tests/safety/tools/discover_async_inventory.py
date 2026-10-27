#!/usr/bin/env python3
"""Discover CPU2 asynchronous entry candidates without granting approval."""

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
import tempfile
from pathlib import Path, PurePosixPath
from typing import Any, Callable, Mapping, Sequence


MODULE_IMPORT_SOURCE_SHA256 = hashlib.sha256(
    Path(__file__).resolve(strict=True).read_bytes()
).hexdigest()
TOOL_ID = "a0_async_inventory_discovery"
TOOL_VERSION = "3"
REPORT_SCHEMA_VERSION = 3
SUMMARY_SCHEMA_VERSION = 2
EXPECTED_VECTOR_SLOT_COUNT = 107
CANDIDATE_RELATION_SOURCE_DERIVATION = (
    "union_of_observed_entry_activation_dma_pendsv_and_callback_pointer_"
    "relation_source_paths_without_using_nvic_configuration_relations"
)
SUPPORTED_RELATIONSHIP_KINDS = (
    "CALLBACK_FIELD_REFERENCE",
    "DMA_INSTANCE",
    "DMA_IRQ_DISPATCH",
    "DMA_PERIPHERAL_LINK",
    "HAL_CALLBACK_CALLSITE",
    "HAL_CALLBACK_REGISTRATION",
    "HANDLER_DEFINITION",
    "NVIC_CONFIGURATION",
    "PENDSV_PRODUCER",
    "VECTOR_SLOT",
)
MODE = "host_only_current_tree_observation"
STATUS = "observed_unapproved_gate_neutral"
CAPTURE_VALIDATORS = {
    "CMake-Ninja": (
        "capture_cmake_build_identity_receipt.py",
        3,
    ),
    "STM32CubeIDE": (
        "capture_cubeide_build_identity_receipt.py",
        4,
    ),
}
SOURCE_SUFFIXES = frozenset({".c", ".s"})
CONTROL_WORDS = frozenset(
    {
        "if",
        "for",
        "while",
        "switch",
        "return",
        "sizeof",
        "_Static_assert",
    }
)
POSITIVE_CHECKS = (
    "deterministic_discovery",
    "caller_input_not_mutated",
    "strong_vector_handler_discovery",
    "static_vector_decoy_not_promoted",
    "multi_owner_hal_callback_discovery",
    "pendsv_producer_discovery",
    "dma_irq_gap_discovery",
    "dma_peripheral_link_observation",
    "nested_callback_pointer_observation",
    "callback_registration_observation",
    "multiline_async_definition_discovery",
    "weak_suffix_not_promoted",
    "pendsv_equivalent_forms_discovery",
    "dma_reverse_closure_classification",
    "repository_build_input_binding",
    "candidate_relation_source_projection",
    "candidate_relation_source_projection_ignores_nvic_configuration_relations",
    "canonical_report_hash_round_trip",
    "atomic_new_publish",
)
NEGATIVE_MUTATIONS = (
    "duplicate_vector_definition_classified_unresolved",
    "missing_vector_table",
    "duplicate_dma_stream",
    "pendsv_outside_function_classified_unresolved",
    "unterminated_block_comment",
    "invalid_compiled_source_path",
    "duplicate_compiled_source",
    "source_hash_mismatch",
    "repository_build_input_hash_mismatch",
    "duplicate_json_key",
    "existing_output_not_overwritten",
    "truncated_vector_table",
    "unsupported_vector_slot_expression",
    "multiple_vector_tables",
    "unparsed_async_definition_classified_unresolved",
    "assembly_async_definition_classified_unresolved",
    "unsupported_pendsv_expression_classified_unresolved",
    "dma_handle_multiple_streams_classified_unresolved",
    "dma_orphan_link_classified_unresolved",
    "dma_orphan_dispatch_classified_unresolved",
    "noncanonical_repository_path",
    "report_hash_mutation_detected",
    "candidate_relation_source_outside_compiled_snapshot",
    "candidate_relation_unresolved_record_invalid",
)
LIMITATIONS = (
    "raw_source_lexical_observation_does_not_select_preprocessor_branches",
    "observed_candidates_are_not_approved_hooks_or_machine_inventory_authority",
    "nvic_priority_sources_and_irq_enablement_call_state_are_observed_but_nvic_configuration_relations_do_not_select_candidate_relation_sources",
    "source_function_pointer_observation_is_limited_to_callback_named_fields_and_hal_registration_calls",
    "header_macro_inline_and_preprocessor_generated_async_entries_require_binary_provenance",
    "dma_peripheral_identity_and_control_flow_require_branch_and_binary_provenance",
    "priority_queue_wcet_side_effect_and_coverage_policy_require_review",
    "retained_owner_relations_require_per_identity_object_elf_map_provenance",
)


class DiscoveryError(ValueError):
    """表示异步发现输入或观察结果不满足失败关闭合同。"""


def _require(condition: bool, message: str) -> None:
    """在合同不满足时统一抛出可预测异常。"""

    if not condition:
        raise DiscoveryError(message)


def _reject_duplicate_pairs(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    """严格 JSON 解析时拒绝重复键。"""

    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise DiscoveryError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _reject_float(value: str) -> None:
    """观察合同不接受浮点数。"""

    raise DiscoveryError(f"JSON floating-point value is unsupported: {value}")


def _reject_constant(value: str) -> None:
    """观察合同不接受 NaN 或 Infinity。"""

    raise DiscoveryError(f"JSON non-finite value is unsupported: {value}")


def _parse_strict_json(payload: bytes, label: str) -> dict[str, Any]:
    """按 UTF-8、无重复键且无浮点的受限 JSON 读取对象。"""

    try:
        text = payload.decode("utf-8", errors="strict")
        value = json.loads(
            text,
            object_pairs_hook=_reject_duplicate_pairs,
            parse_float=_reject_float,
            parse_constant=_reject_constant,
        )
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise DiscoveryError(f"{label} is not strict UTF-8 JSON") from exc
    _require(type(value) is dict, f"{label} must be a JSON object")
    return value


def _validate_jcs_subset(value: Any, label: str = "value") -> None:
    """限制报告值类型，保证规范 JSON 重放无歧义。"""

    if type(value) is str:
        _require("\x00" not in value, f"{label} contains NUL")
        return
    if type(value) is bool:
        return
    if type(value) is int:
        _require(
            -(2**53) + 1 <= value <= (2**53) - 1,
            f"{label} integer is outside the JCS-safe range",
        )
        return
    if type(value) is list:
        for index, item in enumerate(value):
            _validate_jcs_subset(item, f"{label}[{index}]")
        return
    if type(value) is dict:
        for key, item in value.items():
            _require(type(key) is str, f"{label} has a non-text key")
            _validate_jcs_subset(item, f"{label}.{key}")
        return
    raise DiscoveryError(f"{label} has unsupported type {type(value).__name__}")


def _canonical_json_bytes(value: Any) -> bytes:
    """为当前受限数据类型生成确定性 UTF-8 JSON。"""

    _validate_jcs_subset(value)
    return json.dumps(
        value,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")


def _sha256(data: bytes) -> str:
    """返回小写 SHA-256。"""

    return hashlib.sha256(data).hexdigest()


def _calculate_report_hash(report: Mapping[str, Any]) -> str:
    """计算排除 report_hash 自身后的规范报告哈希。"""

    payload = {key: value for key, value in report.items() if key != "report_hash"}
    return _sha256(_canonical_json_bytes(payload))


def _validate_report_hash(report: Mapping[str, Any]) -> None:
    """复核报告自哈希及字段形态。"""

    digest = report.get("report_hash")
    _require(
        type(digest) is str and re.fullmatch(r"[0-9a-f]{64}", digest) is not None,
        "report_hash is invalid",
    )
    _require(digest == _calculate_report_hash(report), "report_hash differs")


def _line_number(text: str, offset: int) -> int:
    """把字符偏移转换为一基行号。"""

    return text.count("\n", 0, offset) + 1


def _validate_repo_path(value: Any, label: str) -> str:
    """校验 capture 中的仓库相对 POSIX 源码路径。"""

    _require(type(value) is str and value != "", f"{label} must be non-empty text")
    _require("\\" not in value and not value.startswith("/"), f"{label} is not relative POSIX")
    _require(
        re.search(r"[<>:\"|?*\x00]", value) is None,
        f"{label} contains a Windows-forbidden path character",
    )
    path = PurePosixPath(value)
    _require(
        not path.is_absolute()
        and path.as_posix() == value
        and all(part not in ("", ".", "..") for part in path.parts),
        f"{label} is not normalized",
    )
    _require(
        len(path.parts) > 1 and path.parts[0] == "LTD_MAIN_CPU2",
        f"{label} must stay under LTD_MAIN_CPU2",
    )
    _require(path.suffix.lower() in SOURCE_SUFFIXES, f"{label} is not C or assembly")
    return path.as_posix()


def _validate_repo_manifest_path(value: Any, label: str) -> str:
    """校验 source manifest 中的仓库相对 POSIX 路径。"""

    _require(type(value) is str and value != "", f"{label} must be non-empty text")
    _require("\\" not in value and not value.startswith("/"), f"{label} is not relative POSIX")
    _require(
        re.search(r"[<>:\"|?*\x00]", value) is None,
        f"{label} contains a Windows-forbidden path character",
    )
    path = PurePosixPath(value)
    _require(
        not path.is_absolute()
        and path.as_posix() == value
        and all(part not in ("", ".", "..") for part in path.parts),
        f"{label} is not normalized",
    )
    return path.as_posix()


def _is_reparse_point(path: Path) -> bool:
    """在 Windows 上识别符号链接和其它 reparse point。"""

    info = path.lstat()
    attributes = getattr(info, "st_file_attributes", 0)
    reparse_flag = getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0x400)
    return path.is_symlink() or bool(attributes & reparse_flag)


def _require_no_reparse_chain(path: Path, label: str) -> Path:
    """在解析路径前逐段拒绝符号链接、junction 和其它 reparse point。"""

    absolute = Path(os.path.abspath(os.fspath(path)))
    current = Path(absolute.anchor)
    for part in absolute.parts[1:]:
        current /= part
        _require(current.exists(), f"{label} path component is missing: {current}")
        _require(
            not _is_reparse_point(current),
            f"{label} path component is a reparse point: {current}",
        )
    return absolute


def _read_regular_file(path: Path, label: str) -> bytes:
    """读取非链接普通文件，拒绝路径替换入口。"""

    absolute = _require_no_reparse_chain(path, label)
    _require(absolute.is_file(), f"{label} is not a regular file: {absolute}")
    return absolute.read_bytes()


def _mask_c_source(data: bytes) -> str:
    """屏蔽注释、字符串和非 ASCII 字节，同时保持偏移和换行。"""

    result = bytearray(b" " * len(data))
    state = "normal"
    index = 0
    while index < len(data):
        current = data[index]
        following = data[index + 1] if index + 1 < len(data) else None
        if current in (10, 13):
            result[index] = current
        if state == "normal":
            if current == 47 and following == 47:
                state = "line_comment"
                index += 2
                continue
            if current == 47 and following == 42:
                state = "block_comment"
                index += 2
                continue
            if current == 34:
                state = "string"
                index += 1
                continue
            if current == 39:
                state = "character"
                index += 1
                continue
            if current < 128:
                result[index] = current
            index += 1
            continue
        if state == "line_comment":
            if current in (10, 13):
                state = "normal"
            index += 1
            continue
        if state == "block_comment":
            if current == 42 and following == 47:
                state = "normal"
                index += 2
                continue
            index += 1
            continue
        if current == 92 and following is not None:
            if following in (10, 13):
                result[index + 1] = following
            index += 2
            continue
        if (state == "string" and current == 34) or (
            state == "character" and current == 39
        ):
            state = "normal"
        index += 1
    _require(state != "block_comment", "C source has an unterminated block comment")
    _require(state not in ("string", "character"), "C source has an unterminated literal")
    return result.decode("ascii")


ASYNC_FUNCTION_NAME = re.compile(
    r"(?:\([ \t\r\n]*)?\b(?P<name>(?:[A-Za-z_][A-Za-z0-9_]*Handler|"
    r"HAL_[A-Za-z0-9_]+Callback))\b(?:[ \t\r\n]*\))?[ \t\r\n]*\("
)
ASYNC_NAME_FRAGMENT = (
    r"(?P<name>(?:[A-Za-z_][A-Za-z0-9_]*Handler|"
    r"HAL_[A-Za-z0-9_]+Callback))"
)
WEAK_SUFFIX_DECLARATION = re.compile(
    r"\b" + ASYNC_NAME_FRAGMENT + r"\s*\([^;{}]*\)\s*"
    r"__attribute__\s*\(\([^;{}]*\b(?:weak|__weak__)\b[^;{}]*\)\)\s*;"
)
WEAK_PREFIX_DECLARATION = re.compile(
    r"\b(?:__weak|__weak__|__WEAK)\b[^;{}]*\b"
    + ASYNC_NAME_FRAGMENT
    + r"\s*\([^;{}]*\)\s*;"
)
WEAK_PRAGMA_DECLARATION = re.compile(
    r"(?m)^[ \t]*#[ \t]*pragma[ \t]+weak[ \t]+" + ASYNC_NAME_FRAGMENT + r"\b"
)
ASSEMBLY_ASYNC_LABEL = re.compile(
    r"(?m)^[ \t]*(?P<name>(?:[A-Za-z_][A-Za-z0-9_]*Handler|"
    r"HAL_[A-Za-z0-9_]+Callback)):[ \t]*"
)


def _matching_brace(text: str, opening: int) -> int:
    """寻找已屏蔽 C 文本中函数体的配对右花括号。"""

    depth = 0
    for index in range(opening, len(text)):
        if text[index] == "{":
            depth += 1
        elif text[index] == "}":
            depth -= 1
            if depth == 0:
                return index
    raise DiscoveryError("C function body has an unmatched opening brace")


def _top_level_blocks(masked: str) -> list[tuple[int, int, int]]:
    """线性枚举顶层花括号块及其当前声明起点。"""

    blocks: list[tuple[int, int, int]] = []
    statement_start = 0
    index = 0
    while index < len(masked):
        current = masked[index]
        if current == ";":
            statement_start = index + 1
        elif current == "{":
            closing = _matching_brace(masked, index)
            blocks.append((statement_start, index, closing))
            statement_start = closing + 1
            index = closing
        elif current == "}":
            raise DiscoveryError("C source has an unmatched closing brace")
        index += 1
    return blocks


def _matching_open_paren(text: str, closing: int) -> int | None:
    """从右括号反向寻找同层左括号。"""

    depth = 0
    for index in range(closing, -1, -1):
        if text[index] == ")":
            depth += 1
        elif text[index] == "(":
            depth -= 1
            if depth == 0:
                return index
    return None


def _strip_trailing_gcc_attributes(header: str) -> str:
    """移除函数参数之后的 GCC __attribute__((...)) 后缀。"""

    result = header.rstrip()
    while result.endswith(")"):
        opening = _matching_open_paren(result, len(result) - 1)
        if opening is None:
            break
        prefix = result[:opening].rstrip()
        name_match = re.search(r"\b__attribute__$", prefix)
        if name_match is None:
            break
        result = prefix[: name_match.start()].rstrip()
    return result


def _parse_function_header(header: str) -> dict[str, Any] | None:
    """解析一个顶层块前的函数头；不支持的声明返回 None。"""

    candidate_start = 0
    for directive in re.finditer(
        r"(?m)^[ \t]*\#[^\r\n]*(?:\r?\n|$)", header
    ):
        candidate_start = directive.end()
    candidate = header[candidate_start:]
    core = _strip_trailing_gcc_attributes(candidate)
    if not core.endswith(")"):
        return None
    parameter_opening = _matching_open_paren(core, len(core) - 1)
    if parameter_opening is None:
        return None
    before_parameters = core[:parameter_opening].rstrip()
    name_match = re.search(r"([A-Za-z_][A-Za-z0-9_]*)$", before_parameters)
    if name_match is None:
        return None
    name = name_match.group(1)
    if name in CONTROL_WORDS:
        return None
    prefix = before_parameters[: name_match.start()].strip()
    if prefix == "" or re.fullmatch(r"[A-Za-z0-9_\s*]+", prefix) is None:
        return None
    suffix = candidate[len(core) :]
    return {
        "header_offset": candidate_start + len(candidate) - len(candidate.lstrip()),
        "is_static": int(re.search(r"\bstatic\b", prefix) is not None),
        "is_weak": int(
            re.search(r"\b(?:__weak|__weak__|__WEAK)\b", prefix) is not None
            or re.search(r"\b(?:weak|__weak__)\b", suffix) is not None
        ),
        "name": name,
    }


def _parse_functions(path: str, masked: str) -> list[dict[str, Any]]:
    """从已屏蔽文本提取顶层函数名、正文范围和定义位置。"""

    functions: list[dict[str, Any]] = []
    for statement_start, opening, closing in _top_level_blocks(masked):
        header = masked[statement_start:opening]
        parsed = _parse_function_header(header)
        if parsed is None:
            continue
        header_start = statement_start + int(parsed["header_offset"])
        functions.append(
            {
                "name": parsed["name"],
                "source_path": path,
                "source_line": _line_number(masked, header_start),
                "header_start": header_start,
                "body_start": opening + 1,
                "body_end": closing,
                "is_weak": parsed["is_weak"],
                "is_static": parsed["is_static"],
            }
        )
    return functions


def _owner_at(functions: Sequence[Mapping[str, Any]], offset: int) -> str | None:
    """返回包含指定源码偏移的函数 owner。"""

    for function in functions:
        if int(function["body_start"]) <= offset < int(function["body_end"]):
            return str(function["name"])
    return None


def _parse_vector_table(path: str, text: str) -> list[dict[str, Any]]:
    """从启动汇编的 g_pfnVectors 解析向量槽位。"""

    start_match = re.search(r"(?m)^g_pfnVectors:\s*$", text)
    _require(start_match is not None, "startup source lacks g_pfnVectors")
    end_match = re.search(
        r"(?m)^\s*\.size\s+g_pfnVectors\s*,",
        text[start_match.end() :],
    )
    _require(end_match is not None, "startup source lacks g_pfnVectors size")
    end = start_match.end() + end_match.start()
    section = text[start_match.end() : end]
    slots: list[dict[str, Any]] = []
    for line_match in re.finditer(r"(?m)^[^\r\n]*", section):
        raw_line = line_match.group(0)
        code = re.sub(r"/\*.*?\*/", "", raw_line).strip()
        if re.match(r"^\.word\b", code) is None:
            continue
        operand = re.fullmatch(
            r"\.word\s+([A-Za-z_][A-Za-z0-9_]*|0)", code
        )
        _require(operand is not None, f"unsupported vector slot syntax: {code}")
        ordinal = len(slots)
        slots.append(
            {
                "activation_ordinal": ordinal,
                "activation_owner_symbol": "g_pfnVectors",
                "activation_source_path": path,
                "source_line": _line_number(
                    text, start_match.end() + line_match.start()
                ),
                "target_symbol": operand.group(1),
            }
        )
    _require(
        len(slots) == EXPECTED_VECTOR_SLOT_COUNT,
        "g_pfnVectors slot count differs from the STM32F429 contract",
    )
    return slots


def _find_occurrences(
    masked: str,
    functions: Sequence[Mapping[str, Any]],
    pattern: re.Pattern[str],
) -> list[tuple[re.Match[str], str, int]]:
    """查找正则命中并绑定所在函数和一基行号。"""

    result: list[tuple[re.Match[str], str, int]] = []
    for match in pattern.finditer(masked):
        owner = _owner_at(functions, match.start())
        if owner is not None:
            result.append((match, owner, _line_number(masked, match.start())))
    return result


def _is_function_header_offset(
    functions: Sequence[Mapping[str, Any]], offset: int
) -> bool:
    """判断命中是否属于已解析函数的声明头而不是函数体。"""

    return any(
        int(function["header_start"]) <= offset < int(function["body_start"])
        for function in functions
    )


def _find_bound_occurrences(
    path: str,
    masked: str,
    functions: Sequence[Mapping[str, Any]],
    pattern: re.Pattern[str],
    unresolved: list[dict[str, Any]],
    category: str,
    *,
    ignore_function_headers: bool = False,
) -> list[tuple[re.Match[str], str, int]]:
    """绑定词法命中的 owner，并把无法绑定的命中显式保留为未决项。"""

    bound = _find_occurrences(masked, functions, pattern)
    bound_offsets = {match.start() for match, _owner, _line in bound}
    for match in pattern.finditer(masked):
        if match.start() in bound_offsets:
            continue
        if ignore_function_headers and _is_function_header_offset(
            functions, match.start()
        ):
            continue
        unresolved.append(
            {
                "code": "LEXICAL_OWNER_UNPARSED",
                "subject": (
                    f"{category}:{path}:{_line_number(masked, match.start())}"
                ),
            }
        )
    return bound


def _sort_unique_dicts(
    values: Sequence[dict[str, Any]],
    key: Callable[[dict[str, Any]], tuple[Any, ...]],
    label: str,
) -> list[dict[str, Any]]:
    """按稳定键排序并拒绝重复观察。"""

    ordered = sorted(values, key=key)
    keys = [key(value) for value in ordered]
    _require(len(keys) == len(set(keys)), f"duplicate {label}")
    return ordered


def _matching_close_paren(text: str, opening: int) -> int | None:
    """从左括号正向寻找同层右括号。"""

    depth = 0
    for index in range(opening, len(text)):
        if text[index] == "(":
            depth += 1
        elif text[index] == ")":
            depth -= 1
            if depth == 0:
                return index
    return None


def _strip_expression_wrappers(expression: str) -> str:
    """移除包围整个表达式的括号和简单 C 类型转换。"""

    result = expression.strip()
    changed = True
    while changed and result != "":
        changed = False
        if result.startswith("("):
            closing = _matching_close_paren(result, 0)
            if closing == len(result) - 1:
                result = result[1:-1].strip()
                changed = True
                continue
            if closing is not None and closing + 1 < len(result):
                cast_text = result[1:closing].strip()
                if re.fullmatch(
                    r"(?:(?:const|volatile|signed|unsigned|short|long)\s+)*"
                    r"(?:struct\s+)?[A-Za-z_][A-Za-z0-9_]*(?:\s*\*)*",
                    cast_text,
                ) is not None:
                    result = result[closing + 1 :].strip()
                    changed = True
    return result


def _split_top_level_bitwise_or(expression: str) -> list[str] | None:
    """按顶层单竖线拆分表达式；逻辑或或括号错误返回 None。"""

    parts: list[str] = []
    start = 0
    depth = 0
    for index, current in enumerate(expression):
        if current == "(":
            depth += 1
        elif current == ")":
            depth -= 1
            if depth < 0:
                return None
        elif current == "|" and depth == 0:
            if (index > 0 and expression[index - 1] == "|") or (
                index + 1 < len(expression) and expression[index + 1] == "|"
            ):
                return None
            parts.append(expression[start:index].strip())
            start = index + 1
    if depth != 0:
        return None
    parts.append(expression[start:].strip())
    if any(part == "" for part in parts):
        return None
    return parts


def _is_pendsv_mask_set_expression(expression: str) -> bool:
    """只接受能由显式 OR 项确定设置 PendSV 位的表达式。"""

    normalized = _strip_expression_wrappers(expression)
    parts = _split_top_level_bitwise_or(normalized)
    if parts is None:
        return False
    for part in parts:
        term = _strip_expression_wrappers(part)
        if term == "SCB_ICSR_PENDSVSET_Msk":
            return True
        if re.fullmatch(
            r"1(?:U|UL|ULL|L|LU|LLU)?\s*<<\s*SCB_ICSR_PENDSVSET_Pos",
            term,
        ) is not None:
            return True
        literal = re.fullmatch(
            r"(?P<value>0[xX][0-9A-Fa-f]+|[0-9]+)(?:U|UL|ULL|L|LU|LLU)?",
            term,
        )
        if literal is not None and (int(literal.group("value"), 0) & 0x10000000) != 0:
            return True
    return False


def _is_exact_pendsv_irq_expression(expression: str) -> bool:
    """只接受括号或简单类型转换包围的精确 PendSV IRQ。"""

    return _strip_expression_wrappers(expression) == "PendSV_IRQn"


def _discover_from_sources(source_bytes: Mapping[str, bytes]) -> dict[str, Any]:
    """对冻结源码快照执行门禁中立的异步候选发现。"""

    original = copy.deepcopy(dict(source_bytes))
    masked_by_path: dict[str, str] = {}
    functions_by_path: dict[str, list[dict[str, Any]]] = {}
    weak_declarations_by_path: dict[str, set[str]] = {}
    assembly_by_path: dict[str, str] = {}
    startup_tables: list[tuple[str, str]] = []
    for path in sorted(source_bytes, key=lambda item: item.encode("utf-8")):
        suffix = PurePosixPath(path).suffix.lower()
        if suffix == ".c":
            masked = _mask_c_source(source_bytes[path])
            masked_by_path[path] = masked
            functions_by_path[path] = _parse_functions(path, masked)
            weak_declarations_by_path[path] = {
                match.group("name")
                for pattern in (
                    WEAK_SUFFIX_DECLARATION,
                    WEAK_PREFIX_DECLARATION,
                    WEAK_PRAGMA_DECLARATION,
                )
                for match in pattern.finditer(masked)
            }
        elif suffix == ".s":
            text = source_bytes[path].decode("latin-1")
            assembly_by_path[path] = text
            if re.search(r"(?m)^g_pfnVectors:\s*$", text):
                startup_tables.append((path, text))
    _require(len(startup_tables) == 1, "exactly one startup vector table is required")

    definitions: dict[str, list[dict[str, Any]]] = {}
    for functions in functions_by_path.values():
        for function in functions:
            definitions.setdefault(str(function["name"]), []).append(function)

    vector_slots = _parse_vector_table(*startup_tables[0])
    unresolved: list[dict[str, Any]] = []
    for path, functions in functions_by_path.items():
        weak_declarations = weak_declarations_by_path[path]
        for function in functions:
            name = str(function["name"])
            if function["is_weak"] == 0 and name in weak_declarations:
                function["is_weak"] = 1
                unresolved.append(
                    {
                        "code": "ASYNC_DEFINITION_HAS_WEAK_DECLARATION",
                        "subject": f"{name}:{path}:{function['source_line']}",
                    }
                )
    for path, masked in masked_by_path.items():
        parsed_openings = {
            int(function["body_start"]) - 1 for function in functions_by_path[path]
        }
        for statement_start, opening, _closing in _top_level_blocks(masked):
            if opening in parsed_openings:
                continue
            previous_block_end = max(
                masked.rfind("}", 0, opening),
                masked.rfind("{", 0, opening),
            )
            header_start = min(statement_start, previous_block_end + 1)
            header = masked[header_start:opening]
            for match in ASYNC_FUNCTION_NAME.finditer(header):
                unresolved.append(
                    {
                        "code": "ASYNC_FUNCTION_DEFINITION_UNPARSED",
                        "subject": (
                            f"{match.group('name')}:{path}:"
                            f"{_line_number(masked, header_start + match.start('name'))}"
                        ),
                    }
                )
    for path, text in assembly_by_path.items():
        weak_symbols: set[str] = set()
        for weak_match in re.finditer(
            r"(?m)^[ \t]*\.weak[ \t]+(?P<symbols>[^\r\n]+)", text
        ):
            symbols = re.split(
                r"@|//|/\*|#|;", weak_match.group("symbols"), maxsplit=1
            )[0]
            weak_symbols.update(
                re.findall(r"[A-Za-z_][A-Za-z0-9_]*", symbols)
            )
        for match in ASSEMBLY_ASYNC_LABEL.finditer(text):
            name = match.group("name")
            if name == "Default_Handler" or name in weak_symbols:
                continue
            unresolved.append(
                {
                    "code": "ASSEMBLY_ASYNC_DEFINITION_REQUIRES_BINARY_PROVENANCE",
                    "subject": f"{name}:{path}:{_line_number(text, match.start('name'))}",
                }
            )
    priority_records: dict[str, list[dict[str, Any]]] = {}
    priority_pattern = re.compile(
        r"HAL_NVIC_SetPriority\s*\(\s*"
        r"(?P<irq>[A-Za-z_][A-Za-z0-9_]*_IRQn)\s*,\s*"
        r"(?P<preempt>[A-Za-z0-9_]+)\s*,\s*(?P<sub>[A-Za-z0-9_]+)\s*\)"
    )
    enabled_irqs: set[str] = set()
    enable_pattern = re.compile(
        r"HAL_NVIC_EnableIRQ\s*\(\s*(?P<irq>[A-Za-z_][A-Za-z0-9_]*_IRQn)\s*\)"
    )
    for path, masked in masked_by_path.items():
        functions = functions_by_path[path]
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            priority_pattern,
            unresolved,
            "NVIC_PRIORITY",
        ):
            priority_records.setdefault(match.group("irq"), []).append(
                {
                    "owner_symbol": owner,
                    "preempt_priority": match.group("preempt"),
                    "source_line": line,
                    "source_path": path,
                    "sub_priority": match.group("sub"),
                }
            )
        for match, _owner, _line in _find_bound_occurrences(
            path,
            masked,
            functions,
            enable_pattern,
            unresolved,
            "NVIC_ENABLE",
        ):
            enabled_irqs.add(match.group("irq"))

    hook_candidates: list[dict[str, Any]] = []
    vector_symbols: set[str] = set()
    for slot in vector_slots:
        symbol = str(slot["target_symbol"])
        named_items = definitions.get(symbol, [])
        static_items = [
            item
            for item in named_items
            if item["is_weak"] == 0 and item["is_static"] == 1
        ]
        items = [
            item
            for item in named_items
            if item["is_weak"] == 0 and item["is_static"] == 0
        ]
        if not symbol.endswith("Handler"):
            continue
        if static_items:
            unresolved.append(
                {
                    "code": "VECTOR_HANDLER_STATIC_LEXICAL_DEFINITION",
                    "subject": symbol,
                }
            )
        if len(items) > 1:
            unresolved.append(
                {
                    "code": "VECTOR_HANDLER_MULTIPLE_LEXICAL_DEFINITIONS",
                    "subject": symbol,
                }
            )
            continue
        if len(items) != 1:
            continue
        vector_symbols.add(symbol)
        definition = items[0]
        if symbol.endswith("_IRQHandler"):
            irq_name = symbol[: -len("_IRQHandler")] + "_IRQn"
        else:
            irq_name = symbol[: -len("_Handler")] + "_IRQn"
        priorities = sorted(
            priority_records.get(irq_name, []),
            key=lambda item: (
                item["source_path"],
                item["source_line"],
                item["owner_symbol"],
            ),
        )
        hook_candidates.append(
            {
                "activations": [
                    {
                        "activation_kind": "VECTOR_SLOT",
                        "activation_ordinal": slot["activation_ordinal"],
                        "activation_owner_symbol": slot["activation_owner_symbol"],
                        "activation_source_path": slot["activation_source_path"],
                        "source_line": slot["source_line"],
                    }
                ],
                "candidate_class": "STRONG_VECTOR_HANDLER",
                "classification_state": "observed_unapproved",
                "entry_symbol": symbol,
                "observed_priorities": priorities,
                "source_line": definition["source_line"],
                "source_path": definition["source_path"],
            }
        )

    callback_definitions = []
    for name, items in definitions.items():
        if not (
            name.startswith("HAL_")
            and name.endswith("Callback")
            and "Register" not in name
        ):
            continue
        callback_definitions.extend(
            item
            for item in items
            if item["is_weak"] == 0 and item["is_static"] == 0
        )
    callback_names = sorted({str(item["name"]) for item in callback_definitions})
    for name in callback_names:
        if len([item for item in callback_definitions if item["name"] == name]) > 1:
            unresolved.append(
                {
                    "code": "HAL_CALLBACK_MULTIPLE_LEXICAL_DEFINITIONS",
                    "subject": name,
                }
            )
    callback_call_patterns = {
        name: re.compile(rf"\b{re.escape(name)}\s*\(") for name in callback_names
    }
    for definition in sorted(
        callback_definitions,
        key=lambda item: (item["name"], item["source_path"], item["source_line"]),
    ):
        name = str(definition["name"])
        activations: list[dict[str, Any]] = []
        for path, masked in masked_by_path.items():
            functions = functions_by_path[path]
            for _match, owner, line in _find_bound_occurrences(
                path,
                masked,
                functions,
                callback_call_patterns[name],
                unresolved,
                f"HAL_CALLBACK:{name}",
                ignore_function_headers=True,
            ):
                if owner == name:
                    continue
                activations.append(
                    {
                        "activation_kind": "HAL_WEAK_CALLBACK",
                        "activation_ordinal": 0,
                        "activation_owner_symbol": owner,
                        "activation_source_path": path,
                        "source_line": line,
                    }
                )
        activations = _sort_unique_dicts(
            activations,
            lambda item: (
                item["activation_source_path"],
                item["activation_owner_symbol"],
                item["source_line"],
            ),
            f"activation for {name}",
        )
        hook_candidates.append(
            {
                "activations": activations,
                "candidate_class": "HAL_CALLBACK_OVERRIDE",
                "classification_state": "observed_unapproved",
                "entry_symbol": name,
                "observed_priorities": [],
                "source_line": definition["source_line"],
                "source_path": definition["source_path"],
            }
        )

    pendsv_patterns = (
        (
            "SCB_ICSR_WRITE",
            re.compile(
                r"SCB\s*->\s*ICSR\s*"
                r"(?P<operator><<=|>>=|\|=|&=|\^=|\+=|-=|\*=|/=|%=|=)\s*"
                r"(?P<expression>[^;{}]+);"
            ),
            None,
            _is_pendsv_mask_set_expression,
        ),
        (
            "NVIC_SET_PENDING_IRQ",
            re.compile(
                r"\bNVIC_SetPendingIRQ\s*\((?P<expression>[^;{}]*)\)\s*;"
            ),
            "PendSV_IRQn",
            _is_exact_pendsv_irq_expression,
        ),
    )
    pendsv_token_pattern = re.compile(r"\bSCB_ICSR_PENDSVSET_Msk\b")
    pendsv_producers: list[dict[str, Any]] = []
    for path, masked in masked_by_path.items():
        functions = functions_by_path[path]
        covered_spans: list[tuple[int, int]] = []
        for (
            expression_kind,
            pendsv_pattern,
            required_token,
            expression_validator,
        ) in pendsv_patterns:
            for match in pendsv_pattern.finditer(masked):
                expression = match.group("expression")
                if required_token is not None and required_token not in expression:
                    continue
                covered_spans.append((match.start(), match.end()))
                line = _line_number(masked, match.start())
                if expression_kind == "NVIC_SET_PENDING_IRQ":
                    unresolved.append(
                        {
                            "code": (
                                "PENDSV_NVIC_SET_PENDING_API_INEFFECTIVE"
                                if expression_validator(expression)
                                else "PENDSV_EXPRESSION_UNSUPPORTED"
                            ),
                            "subject": f"{expression_kind}:{path}:{line}",
                        }
                    )
                    continue
                if match.group("operator") not in {"=", "|="} or not expression_validator(
                    expression
                ):
                    unresolved.append(
                        {
                            "code": "PENDSV_EXPRESSION_UNSUPPORTED",
                            "subject": f"{expression_kind}:{path}:{line}",
                        }
                    )
                    continue
                owner = _owner_at(functions, match.start())
                if owner is None:
                    unresolved.append(
                        {
                            "code": "LEXICAL_OWNER_UNPARSED",
                            "subject": f"PENDSV_PRODUCER:{path}:{line}",
                        }
                    )
                    continue
                pendsv_producers.append(
                    {
                        "classification_state": "observed_unapproved",
                        "expression_kind": expression_kind,
                        "owner_symbol": owner,
                        "source_line": line,
                        "source_path": path,
                    }
                )
        increment_patterns = (
            re.compile(
                r"SCB\s*->\s*ICSR\s*(?P<operator>\+\+|--)\s*;"
            ),
            re.compile(
                r"(?P<operator>\+\+|--)\s*SCB\s*->\s*ICSR\s*;"
            ),
        )
        for increment_pattern in increment_patterns:
            for match in increment_pattern.finditer(masked):
                line = _line_number(masked, match.start())
                covered_spans.append((match.start(), match.end()))
                unresolved.append(
                    {
                        "code": "PENDSV_EXPRESSION_UNSUPPORTED",
                        "subject": (
                            f"SCB_ICSR_{match.group('operator')}:{path}:{line}"
                        ),
                    }
                )
        for token in pendsv_token_pattern.finditer(masked):
            if any(start <= token.start() < end for start, end in covered_spans):
                continue
            unresolved.append(
                {
                    "code": "PENDSV_EXPRESSION_UNSUPPORTED",
                    "subject": (
                        f"PENDSV_MASK_REFERENCE:{path}:"
                        f"{_line_number(masked, token.start())}"
                    ),
                }
            )
    pendsv_producers = _sort_unique_dicts(
        pendsv_producers,
        lambda item: (
            item["source_path"],
            item["source_line"],
            item["owner_symbol"],
            item["expression_kind"],
        ),
        "PendSV producer",
    )

    dma_pattern = re.compile(
        r"\b(?P<handle>[A-Za-z_][A-Za-z0-9_]*)\.Instance\s*=\s*"
        r"(?P<stream>DMA[12]_Stream[0-7])\s*;"
    )
    dma_link_pattern = re.compile(
        r"\b__HAL_LINKDMA\s*\(\s*"
        r"(?P<peripheral>[A-Za-z_][A-Za-z0-9_]*)\s*,\s*"
        r"(?P<field>[A-Za-z_][A-Za-z0-9_]*)\s*,\s*"
        r"(?P<handle>[A-Za-z_][A-Za-z0-9_]*)\s*\)"
    )
    dma_dispatch_pattern = re.compile(
        r"\bHAL_DMA_IRQHandler\s*\(\s*&\s*"
        r"(?P<handle>[A-Za-z_][A-Za-z0-9_]*)\s*\)"
    )
    dma_links: list[dict[str, Any]] = []
    dma_dispatches: list[dict[str, Any]] = []
    for path, masked in masked_by_path.items():
        functions = functions_by_path[path]
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            dma_link_pattern,
            unresolved,
            "DMA_LINK",
        ):
            dma_links.append(
                {
                    "classification_state": "observed_lexical_unapproved",
                    "dma_field": match.group("field"),
                    "dma_handle": match.group("handle"),
                    "owner_symbol": owner,
                    "peripheral_handle_lexeme": match.group("peripheral"),
                    "peripheral_identity_state": (
                        "unresolved_requires_branch_and_binary_provenance"
                    ),
                    "source_line": line,
                    "source_path": path,
                }
            )
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            dma_dispatch_pattern,
            unresolved,
            "DMA_IRQ_DISPATCH",
        ):
            dma_dispatches.append(
                {
                    "dma_handle": match.group("handle"),
                    "irq_handler_symbol": owner,
                    "source_line": line,
                    "source_path": path,
                }
            )
    dma_links = _sort_unique_dicts(
        dma_links,
        lambda item: (
            item["dma_handle"],
            item["peripheral_handle_lexeme"],
            item["dma_field"],
            item["source_path"],
            item["source_line"],
        ),
        "DMA peripheral link",
    )
    dma_dispatches = _sort_unique_dicts(
        dma_dispatches,
        lambda item: (
            item["dma_handle"],
            item["irq_handler_symbol"],
            item["source_path"],
            item["source_line"],
        ),
        "DMA IRQ dispatch",
    )
    dma_streams: list[dict[str, Any]] = []
    for path, masked in masked_by_path.items():
        functions = functions_by_path[path]
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            dma_pattern,
            unresolved,
            "DMA_INSTANCE",
        ):
            stream = match.group("stream")
            irq = stream + "_IRQn"
            handler = stream + "_IRQHandler"
            dma_streams.append(
                {
                    "classification_state": "observed_unapproved",
                    "handle": match.group("handle"),
                    "irq_enable_call_observed": int(irq in enabled_irqs),
                    "irq_handler": handler,
                    "irq_handler_state": (
                        "strong_product_definition"
                        if handler in vector_symbols
                        else "weak_default_or_unobserved"
                    ),
                    "irq_dispatches": [
                        item
                        for item in dma_dispatches
                        if item["dma_handle"] == match.group("handle")
                    ],
                    "observed_priorities": sorted(
                        priority_records.get(irq, []),
                        key=lambda item: (
                            item["source_path"],
                            item["source_line"],
                            item["owner_symbol"],
                        ),
                    ),
                    "owner_symbol": owner,
                    "peripheral_links": [
                        item
                        for item in dma_links
                        if item["dma_handle"] == match.group("handle")
                    ],
                    "source_line": line,
                    "source_path": path,
                    "stream": stream,
                }
            )
    dma_streams = _sort_unique_dicts(
        dma_streams,
        lambda item: (item["stream"], item["handle"]),
        "DMA stream configuration",
    )
    _require(
        len({item["stream"] for item in dma_streams}) == len(dma_streams),
        "duplicate DMA stream configuration",
    )
    streams_by_handle: dict[str, set[str]] = {}
    for item in dma_streams:
        streams_by_handle.setdefault(str(item["handle"]), set()).add(
            str(item["stream"])
        )
    for handle, streams in streams_by_handle.items():
        if len(streams) > 1:
            unresolved.append(
                {
                    "code": "DMA_HANDLE_MULTIPLE_STREAMS",
                    "subject": f"{handle}:{','.join(sorted(streams))}",
                }
            )
    observed_dma_handles = set(streams_by_handle)
    for item in dma_links:
        if item["dma_handle"] not in observed_dma_handles:
            unresolved.append(
                {
                    "code": "DMA_LINK_HANDLE_INSTANCE_UNOBSERVED",
                    "subject": (
                        f"{item['dma_handle']}:{item['source_path']}:"
                        f"{item['source_line']}"
                    ),
                }
            )
    for item in dma_dispatches:
        if item["dma_handle"] not in observed_dma_handles:
            unresolved.append(
                {
                    "code": "DMA_DISPATCH_HANDLE_INSTANCE_UNOBSERVED",
                    "subject": (
                        f"{item['dma_handle']}:{item['source_path']}:"
                        f"{item['source_line']}"
                    ),
                }
            )

    callback_slot = (
        r"(?<![A-Za-z0-9_])(?P<slot>[A-Za-z_][A-Za-z0-9_]*"
        r"(?:(?:\s*(?:->|\.)\s*[A-Za-z_][A-Za-z0-9_]*)|"
        r"(?:\s*\[\s*[A-Za-z0-9_]+\s*\]))*"
        r"\s*(?:->|\.)\s*[A-Za-z_][A-Za-z0-9_]*Callback)\b"
    )
    pointer_assignment_pattern = re.compile(
        callback_slot + r"\s*=\s*"
        r"(?P<target>[A-Za-z_][A-Za-z0-9_]*)\s*;"
    )
    pointer_call_pattern = re.compile(callback_slot + r"\s*\(")
    registration_pattern = re.compile(
        r"\b(?P<registration>HAL_[A-Za-z0-9_]*"
        r"(?:RegisterCallback|RegisterRxEventCallback))\s*\("
        r"(?P<arguments>[^;{}()]*(?:\([^()]*\)[^;{}()]*)*)\)"
    )
    pointer_assignments: list[dict[str, Any]] = []
    pointer_calls: list[dict[str, Any]] = []
    registration_calls: list[dict[str, Any]] = []
    for path, masked in masked_by_path.items():
        functions = functions_by_path[path]
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            pointer_assignment_pattern,
            unresolved,
            "FUNCTION_POINTER_ASSIGNMENT",
        ):
            pointer_assignments.append(
                {
                    "owner_symbol": owner,
                    "slot_expression": re.sub(r"\s+", "", match.group("slot")),
                    "source_line": line,
                    "source_path": path,
                    "target_symbol": match.group("target"),
                }
            )
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            pointer_call_pattern,
            unresolved,
            "FUNCTION_POINTER_CALL",
        ):
            pointer_calls.append(
                {
                    "owner_symbol": owner,
                    "slot_expression": re.sub(r"\s+", "", match.group("slot")),
                    "source_line": line,
                    "source_path": path,
                }
            )
        for match, owner, line in _find_bound_occurrences(
            path,
            masked,
            functions,
            registration_pattern,
            unresolved,
            "CALLBACK_REGISTRATION",
            ignore_function_headers=True,
        ):
            registration = match.group("registration")
            if owner == registration:
                continue
            operation = "UNREGISTER" if "UnRegister" in registration else "REGISTER"
            argument_identifiers = re.findall(
                r"(?:^|,)\s*([A-Za-z_][A-Za-z0-9_]*)\s*(?=,|$)",
                match.group("arguments"),
            )
            callback_target = (
                argument_identifiers[-1]
                if operation == "REGISTER" and argument_identifiers
                else "N/A"
            )
            registration_calls.append(
                {
                    "callback_target_symbol": callback_target,
                    "operation": operation,
                    "owner_symbol": owner,
                    "registration_symbol": registration,
                    "source_line": line,
                    "source_path": path,
                }
            )
            if operation == "REGISTER" and callback_target == "N/A":
                unresolved.append(
                    {
                        "code": "CALLBACK_REGISTRATION_TARGET_UNRESOLVED",
                        "subject": f"{path}:{line}:{registration}",
                    }
                )
    pointer_assignments = _sort_unique_dicts(
        pointer_assignments,
        lambda item: (
            item["source_path"],
            item["source_line"],
            item["slot_expression"],
            item["target_symbol"],
        ),
        "function-pointer assignment",
    )
    pointer_calls = _sort_unique_dicts(
        pointer_calls,
        lambda item: (
            item["source_path"],
            item["source_line"],
            item["slot_expression"],
        ),
        "function-pointer call",
    )
    registration_calls = _sort_unique_dicts(
        registration_calls,
        lambda item: (
            item["source_path"],
            item["source_line"],
            item["registration_symbol"],
            item["operation"],
            item["callback_target_symbol"],
        ),
        "callback registration call",
    )

    for symbol in ("SVC_Handler", "DebugMon_Handler"):
        if symbol in vector_symbols:
            unresolved.append(
                {
                    "code": "VECTOR_HANDLER_POLICY_UNRESOLVED",
                    "subject": symbol,
                }
            )
    for item in hook_candidates:
        if item["candidate_class"] != "HAL_CALLBACK_OVERRIDE":
            continue
        owners = {
            (activation["activation_source_path"], activation["activation_owner_symbol"])
            for activation in item["activations"]
        }
        owner_count = len(owners)
        if owner_count == 0:
            unresolved.append(
                {
                    "code": "HAL_CALLBACK_OWNER_UNOBSERVED",
                    "subject": item["entry_symbol"],
                }
            )
        elif owner_count > 1:
            unresolved.append(
                {
                    "code": "HAL_CALLBACK_MULTIPLE_LEXICAL_OWNERS",
                    "subject": item["entry_symbol"],
                }
            )
    for item in dma_streams:
        if (
            item["irq_enable_call_observed"] == 0
            or item["irq_handler_state"] != "strong_product_definition"
        ):
            unresolved.append(
                {
                    "code": "DMA_STREAM_IRQ_NOT_OBSERVED",
                    "subject": item["stream"],
                }
            )
        if len(item["peripheral_links"]) == 0:
            unresolved.append(
                {
                    "code": "DMA_STREAM_PERIPHERAL_LINK_UNOBSERVED",
                    "subject": item["stream"],
                }
            )
        elif len(item["peripheral_links"]) > 1:
            unresolved.append(
                {
                    "code": "DMA_STREAM_MULTIPLE_PERIPHERAL_LINKS",
                    "subject": item["stream"],
                }
            )
        if (
            item["irq_enable_call_observed"] == 1
            and len(item["irq_dispatches"]) == 0
        ):
            unresolved.append(
                {
                    "code": "DMA_STREAM_IRQ_DISPATCH_UNOBSERVED",
                    "subject": item["stream"],
                }
            )
        if any(
            dispatch["irq_handler_symbol"] != item["irq_handler"]
            for dispatch in item["irq_dispatches"]
        ):
            unresolved.append(
                {
                    "code": "DMA_STREAM_IRQ_DISPATCH_MISMATCH",
                    "subject": item["stream"],
                }
            )
    if pointer_assignments or pointer_calls or registration_calls:
        unresolved.append(
            {
                "code": "FUNCTION_POINTER_REQUIRES_BINARY_PROVENANCE",
                "subject": "compiled_identity",
            }
        )
    unresolved = _sort_unique_dicts(
        unresolved,
        lambda item: (item["code"], item["subject"]),
        "unresolved classification",
    )
    hook_candidates = _sort_unique_dicts(
        hook_candidates,
        lambda item: (item["entry_symbol"], item["source_path"], item["source_line"]),
        "hook candidate",
    )
    _require(dict(source_bytes) == original, "discovery mutated caller source bytes")
    return {
        "observed_callback_registration_calls": registration_calls,
        "observed_dma_irq_dispatches": dma_dispatches,
        "observed_dma_peripheral_links": dma_links,
        "observed_dma_streams": dma_streams,
        "observed_function_pointer_assignments": pointer_assignments,
        "observed_function_pointer_calls": pointer_calls,
        "observed_hook_candidates": hook_candidates,
        "observed_pendsv_producers": pendsv_producers,
        "unresolved_classifications": unresolved,
        "vector_slot_count": len(vector_slots),
    }


def _verify_bound_files_unchanged(
    bound_files: Mapping[Path, bytes], label: str
) -> None:
    """复核本次执行依赖的脚本字节在使用期间未变化。"""

    for path, expected in bound_files.items():
        current = _read_regular_file(path, f"{label} {path.name}")
        _require(current == expected, f"{label} changed during execution: {path}")


def _load_capture_validator(
    script_dir: Path, build_system: str
) -> tuple[Any, dict[str, Any], dict[Path, bytes]]:
    """按构建系统加载校验器，并冻结校验器及其共享合同字节。"""

    validator_name, _schema = CAPTURE_VALIDATORS[build_system]
    path = script_dir / validator_name
    contract_path = script_dir / "build_identity_receipt_contract.py"
    bound_files = {
        path: _read_regular_file(path, "capture validator"),
        contract_path: _read_regular_file(
            contract_path, "build identity receipt contract"
        ),
    }
    spec = importlib.util.spec_from_file_location(
        f"async_discovery_{validator_name.replace('.', '_')}", path
    )
    _require(spec is not None and spec.loader is not None, "cannot load capture validator")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    _verify_bound_files_unchanged(bound_files, "capture validation dependency")
    binding = {
        "receipt_contract": {
            "path": (
                "LTD_MAIN_CPU2/tests/safety/tools/"
                "build_identity_receipt_contract.py"
            ),
            "sha256": _sha256(bound_files[contract_path]),
            "size_bytes": len(bound_files[contract_path]),
        },
        "validator": {
            "path": (
                "LTD_MAIN_CPU2/tests/safety/tools/" + validator_name
            ),
            "sha256": _sha256(bound_files[path]),
            "size_bytes": len(bound_files[path]),
        },
    }
    return module, binding, bound_files


def _capture_source_hashes(
    report: Mapping[str, Any], build_system: str
) -> dict[str, str]:
    """把两类 capture 的 source manifest 路径归一到仓库相对路径。"""

    entries = report.get("source_manifest")
    _require(type(entries) is list, "capture report lacks source_manifest")
    hashes: dict[str, str] = {}
    for index, entry in enumerate(entries):
        _require(type(entry) is dict, f"source_manifest[{index}] is not an object")
        raw_path = entry.get("path")
        digest = entry.get("sha256")
        _require(type(raw_path) is str and type(digest) is str, "invalid source manifest entry")
        if raw_path.startswith("$REPO/"):
            normalized = raw_path[len("$REPO/") :]
        elif build_system == "STM32CubeIDE":
            normalized = (
                raw_path
                if raw_path.startswith("LTD_MAIN_CPU2/")
                else f"LTD_MAIN_CPU2/{raw_path}"
            )
        else:
            continue
        normalized = _validate_repo_manifest_path(
            normalized, f"source_manifest[{index}].path"
        )
        _require(
            re.fullmatch(r"[0-9a-f]{64}", digest) is not None,
            f"source_manifest[{index}].sha256 is invalid",
        )
        previous = hashes.get(normalized)
        _require(
            previous is None or previous == digest,
            f"source manifest path has conflicting hashes: {normalized}",
        )
        hashes[normalized] = digest
    return hashes


def _snapshot_repository_build_inputs(
    repo_root: Path,
    report: Mapping[str, Any],
    build_system: str,
) -> tuple[list[dict[str, Any]], dict[str, str]]:
    """复核 capture 中全部仓库内构建输入，防止头文件或生成输入漂移。"""

    source_hashes = _capture_source_hashes(report, build_system)
    _require(source_hashes, "capture report has no repository build inputs")
    root = _require_no_reparse_chain(repo_root, "repository root")
    _require(root.is_dir(), "repository root is not a directory")
    snapshots: list[dict[str, Any]] = []
    for relative in sorted(source_hashes, key=lambda item: item.encode("utf-8")):
        candidate = _require_no_reparse_chain(
            root / Path(*PurePosixPath(relative).parts),
            f"repository build input {relative}",
        )
        try:
            candidate.relative_to(root)
        except ValueError as exc:
            raise DiscoveryError(
                f"repository build input escapes repository: {relative}"
            ) from exc
        payload = _read_regular_file(candidate, f"repository build input {relative}")
        digest = _sha256(payload)
        _require(
            source_hashes[relative] == digest,
            f"repository build input hash differs from capture: {relative}",
        )
        snapshots.append(
            {"path": relative, "sha256": digest, "size_bytes": len(payload)}
        )
    return snapshots, source_hashes


def _snapshot_compiled_sources(
    repo_root: Path,
    report: Mapping[str, Any],
    build_system: str,
) -> tuple[list[dict[str, Any]], dict[str, bytes]]:
    """按 capture 编译清单冻结全量产品 TU 原始字节。"""

    compiled = report.get("compiled_object_manifest")
    _require(type(compiled) is list and compiled, "capture report lacks compiled objects")
    source_hashes = _capture_source_hashes(report, build_system)
    paths: list[str] = []
    for index, item in enumerate(compiled):
        _require(type(item) is dict, f"compiled_object_manifest[{index}] is not an object")
        paths.append(
            _validate_repo_path(
                item.get("source_path"),
                f"compiled_object_manifest[{index}].source_path",
            )
        )
    _require(len(paths) == len(set(paths)), "duplicate compiled source path")
    snapshots: list[dict[str, Any]] = []
    source_bytes: dict[str, bytes] = {}
    root = _require_no_reparse_chain(repo_root, "repository root")
    _require(root.is_dir(), "repository root is not a directory")
    for relative in sorted(paths, key=lambda item: item.encode("utf-8")):
        resolved = _require_no_reparse_chain(
            root / Path(*PurePosixPath(relative).parts),
            f"compiled source {relative}",
        )
        try:
            resolved.relative_to(root)
        except ValueError as exc:
            raise DiscoveryError(f"compiled source escapes repository: {relative}") from exc
        payload = _read_regular_file(resolved, f"compiled source {relative}")
        digest = _sha256(payload)
        _require(
            source_hashes.get(relative) == digest,
            f"compiled source hash differs from capture: {relative}",
        )
        snapshots.append(
            {"path": relative, "sha256": digest, "size_bytes": len(payload)}
        )
        source_bytes[relative] = payload
    return snapshots, source_bytes


def _project_candidate_relation_sources(
    discovered: Mapping[str, Any],
    compiled_snapshots: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    """投影选定的非 NVIC 词法关系来源；该集合不构成正式机器清单。"""

    relation_arrays = (
        "observed_callback_registration_calls",
        "observed_dma_irq_dispatches",
        "observed_dma_peripheral_links",
        "observed_dma_streams",
        "observed_function_pointer_assignments",
        "observed_function_pointer_calls",
        "observed_pendsv_producers",
    )
    relation_paths: set[str] = set()
    for array_name in relation_arrays:
        records = discovered.get(array_name)
        _require(type(records) is list, f"{array_name} must be an array")
        for index, record in enumerate(records):
            _require(
                type(record) is dict,
                f"{array_name}[{index}] must be an object",
            )
            relation_paths.add(
                _validate_repo_path(
                    record.get("source_path"),
                    f"{array_name}[{index}].source_path",
                )
            )

    hooks = discovered.get("observed_hook_candidates")
    _require(type(hooks) is list, "observed_hook_candidates must be an array")
    for hook_index, hook in enumerate(hooks):
        _require(
            type(hook) is dict,
            f"observed_hook_candidates[{hook_index}] must be an object",
        )
        relation_paths.add(
            _validate_repo_path(
                hook.get("source_path"),
                f"observed_hook_candidates[{hook_index}].source_path",
            )
        )
        activations = hook.get("activations")
        _require(
            type(activations) is list,
            f"observed_hook_candidates[{hook_index}].activations must be an array",
        )
        for activation_index, activation in enumerate(activations):
            _require(
                type(activation) is dict,
                "observed_hook_candidates activation must be an object",
            )
            relation_paths.add(
                _validate_repo_path(
                    activation.get("activation_source_path"),
                    "observed_hook_candidates"
                    f"[{hook_index}].activations[{activation_index}]"
                    ".activation_source_path",
                )
            )

    unresolved = discovered.get("unresolved_classifications")
    _require(
        type(unresolved) is list,
        "unresolved_classifications must be an array",
    )
    unresolved_keys: list[tuple[str, str]] = []
    for index, item in enumerate(unresolved):
        _require(
            type(item) is dict and set(item) == {"code", "subject"},
            f"unresolved_classifications[{index}] fields differ",
        )
        code = item.get("code")
        subject = item.get("subject")
        _require(
            type(code) is str
            and re.fullmatch(r"[A-Z][A-Z0-9_]*", code) is not None,
            f"unresolved_classifications[{index}].code is invalid",
        )
        _require(
            type(subject) is str and subject != "" and "\x00" not in subject,
            f"unresolved_classifications[{index}].subject is invalid",
        )
        unresolved_keys.append((code, subject))
    _require(
        len(unresolved_keys) == len(set(unresolved_keys)),
        "unresolved_classifications contains duplicates",
    )
    _require(
        unresolved_keys == sorted(unresolved_keys),
        "unresolved_classifications is not canonically sorted",
    )
    _require(relation_paths, "candidate relation source projection is empty")
    snapshot_by_path: dict[str, dict[str, Any]] = {}
    for index, raw_snapshot in enumerate(compiled_snapshots):
        _require(
            type(raw_snapshot) is dict,
            f"compiled_snapshots[{index}] must be an object",
        )
        _require(
            set(raw_snapshot) == {"path", "sha256", "size_bytes"},
            f"compiled_snapshots[{index}] fields differ",
        )
        path = _validate_repo_path(
            raw_snapshot.get("path"),
            f"compiled_snapshots[{index}].path",
        )
        digest = raw_snapshot.get("sha256")
        size_bytes = raw_snapshot.get("size_bytes")
        _require(
            type(digest) is str
            and re.fullmatch(r"[0-9a-f]{64}", digest) is not None,
            f"compiled_snapshots[{index}].sha256 is invalid",
        )
        _require(
            type(size_bytes) is int and size_bytes >= 0,
            f"compiled_snapshots[{index}].size_bytes is invalid",
        )
        _require(
            path not in snapshot_by_path,
            f"compiled snapshots contain duplicate path: {path}",
        )
        snapshot_by_path[path] = {
            "path": path,
            "sha256": digest,
            "size_bytes": size_bytes,
        }

    missing_paths = sorted(
        relation_paths - set(snapshot_by_path), key=lambda item: item.encode("utf-8")
    )
    _require(
        not missing_paths,
        "candidate relation source is outside compiled snapshots: "
        + ", ".join(missing_paths),
    )
    ordered_paths = sorted(relation_paths, key=lambda item: item.encode("utf-8"))
    return {
        "blocking_unresolved_count": len(unresolved),
        "complete": False,
        "derivation": CANDIDATE_RELATION_SOURCE_DERIVATION,
        "snapshots": [snapshot_by_path[path] for path in ordered_paths],
    }


def _validate_capture(
    repo_root: Path,
    capture_path: Path,
) -> tuple[
    dict[str, Any],
    bytes,
    str,
    dict[str, Any],
    dict[Path, bytes],
]:
    """完整校验 CMake/CubeIDE capture 并返回构建系统。"""

    payload = _read_regular_file(capture_path, "capture report")
    report = _parse_strict_json(payload, "capture report")
    receipt = report.get("build_identity_receipt")
    _require(type(receipt) is dict, "capture report lacks build identity receipt")
    build_system = receipt.get("build_system")
    _require(build_system in CAPTURE_VALIDATORS, "unsupported capture build system")
    _validator_name, expected_schema = CAPTURE_VALIDATORS[str(build_system)]
    _require(
        report.get("schema_version") == expected_schema,
        "capture schema is incompatible with async discovery",
    )
    validator, validator_binding, validator_files = _load_capture_validator(
        Path(__file__).resolve().parent, str(build_system)
    )
    validator.validate_capture_report(report)
    _verify_bound_files_unchanged(
        validator_files, "capture validation dependency"
    )
    root = _require_no_reparse_chain(repo_root, "repository root")
    _require(root.is_dir(), "repository root is invalid")
    return (
        report,
        payload,
        str(build_system),
        validator_binding,
        validator_files,
    )


def build_observation(repo_root: Path, capture_path: Path) -> dict[str, Any]:
    """从一个已验证构建身份生成未批准、门禁中立的观察报告。"""

    tool_path = Path(__file__).resolve(strict=True)
    tool_bytes = _read_regular_file(tool_path, "async discovery tool")
    _require(
        _sha256(tool_bytes) == MODULE_IMPORT_SOURCE_SHA256,
        "async discovery tool differs from the imported module bytes",
    )
    (
        report,
        capture_bytes,
        build_system,
        validator_binding,
        validator_files,
    ) = _validate_capture(repo_root, capture_path)
    build_inputs, _source_hashes = _snapshot_repository_build_inputs(
        repo_root, report, build_system
    )
    snapshots, source_bytes = _snapshot_compiled_sources(repo_root, report, build_system)
    discovered = _discover_from_sources(source_bytes)
    candidate_relation_sources = _project_candidate_relation_sources(
        discovered, snapshots
    )
    _verify_bound_files_unchanged(
        validator_files, "capture validation dependency"
    )
    _require(
        _read_regular_file(tool_path, "async discovery tool") == tool_bytes,
        "async discovery tool changed during execution",
    )
    receipt = report["build_identity_receipt"]
    observation: dict[str, Any] = {
        "capture_binding": {
            "build_configuration": receipt["build_configuration"],
            "build_configuration_id": receipt["build_configuration_id"],
            "build_identity_receipt_hash": receipt["build_identity_receipt_hash"],
            "build_system": receipt["build_system"],
            "canonical_build_recipe_hash": receipt["canonical_build_recipe_hash"],
            "capture_report_file_sha256": _sha256(capture_bytes),
            "capture_report_hash": report["capture_report_hash"],
            "source_hash": receipt["source_hash"],
        },
        "capture_validator_binding": validator_binding,
        "candidate_relation_source_projection": candidate_relation_sources,
        "changes_gate_state": False,
        "compiled_source_count": len(snapshots),
        "generates_approved_inventory": False,
        "generates_formal_evidence": False,
        "limitations": list(LIMITATIONS),
        "mode": MODE,
        "observed_compiled_source_snapshots": snapshots,
        "observed_repository_build_inputs": build_inputs,
        "populates_approved_hook_inventory": False,
        "populates_machine_inventory_sources": False,
        "repository_build_input_count": len(build_inputs),
        "report_hash": "",
        "schema_version": REPORT_SCHEMA_VERSION,
        "status": STATUS,
        "tool": {
            "id": TOOL_ID,
            "path": "LTD_MAIN_CPU2/tests/safety/tools/discover_async_inventory.py",
            "sha256": _sha256(tool_bytes),
            "size_bytes": len(tool_bytes),
            "version": TOOL_VERSION,
        },
        "writes_authority": False,
        **discovered,
    }
    observation["report_hash"] = _calculate_report_hash(observation)
    _validate_report_hash(observation)
    return observation


def _observation_summary(observation: Mapping[str, Any]) -> dict[str, Any]:
    """生成不含输出路径的稳定观察摘要。"""

    hooks = observation["observed_hook_candidates"]
    callbacks = [item for item in hooks if item["candidate_class"] == "HAL_CALLBACK_OVERRIDE"]
    vectors = [item for item in hooks if item["candidate_class"] == "STRONG_VECTOR_HANDLER"]
    candidate_sources = observation["candidate_relation_source_projection"]
    return {
        "callbackRegistrationCallCount": len(
            observation["observed_callback_registration_calls"]
        ),
        "candidateRelationSourceCount": len(candidate_sources["snapshots"]),
        "candidateRelationSourceDerivation": candidate_sources["derivation"],
        "candidateRelationSourceProjectionComplete": candidate_sources["complete"],
        "captureReportHash": observation["capture_binding"]["capture_report_hash"],
        "changesGateState": False,
        "compiledSourceCount": observation["compiled_source_count"],
        "dmaStreamCount": len(observation["observed_dma_streams"]),
        "dmaIrqDispatchCount": len(observation["observed_dma_irq_dispatches"]),
        "dmaPeripheralLinkCount": len(
            observation["observed_dma_peripheral_links"]
        ),
        "functionPointerAssignmentCount": len(
            observation["observed_function_pointer_assignments"]
        ),
        "functionPointerCallCount": len(observation["observed_function_pointer_calls"]),
        "generatesApprovedInventory": False,
        "generatesFormalEvidence": False,
        "generatesObservedUnapprovedInventory": True,
        "halCallbackOverrideCount": len(callbacks),
        "mode": MODE,
        "pendSvProducerCount": len(observation["observed_pendsv_producers"]),
        "populatesApprovedHookInventory": False,
        "populatesMachineInventorySources": False,
        "projectsCandidateRelationSources": True,
        "reportHash": observation["report_hash"],
        "repositoryBuildInputCount": observation["repository_build_input_count"],
        "status": STATUS,
        "strongVectorHandlerCount": len(vectors),
        "summarySchemaVersion": SUMMARY_SCHEMA_VERSION,
        "supportedRelationshipKinds": list(SUPPORTED_RELATIONSHIP_KINDS),
        "toolId": TOOL_ID,
        "toolVersion": TOOL_VERSION,
        "unresolvedClassificationCount": len(
            observation["unresolved_classifications"]
        ),
        "unresolvedClassificationCodes": sorted(
            {item["code"] for item in observation["unresolved_classifications"]}
        ),
        "vectorSlotCount": observation["vector_slot_count"],
        "writesAuthority": False,
    }


def _atomic_write_new(path: Path, payload: bytes) -> None:
    """完整落盘临时文件后，以不可覆盖的硬链接原子发布。"""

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
            raise DiscoveryError(f"refusing to overwrite existing output: {path}") from exc
        except OSError as exc:
            raise DiscoveryError(f"atomic new-file publication failed: {path}: {exc}") from exc
    except FileExistsError as exc:
        raise DiscoveryError(f"temporary output already exists: {temporary}") from exc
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
                    raise DiscoveryError(
                        f"temporary output cleanup failed before publication: {temporary}"
                    ) from exc


def _synthetic_sources() -> dict[str, bytes]:
    """构造覆盖关键发现类别的最小纯内存夹具。"""

    vector_targets = [
        "_estack",
        "Reset_Handler",
        "NMI_Handler",
        "HardFault_Handler",
        "0",
        "0",
        "0",
        "0",
        "0",
        "0",
        "0",
        "SVC_Handler",
        "DebugMon_Handler",
        "0",
        "PendSV_Handler",
        "SysTick_Handler",
        "DMA2_Stream0_IRQHandler",
        *(["0"] * (EXPECTED_VECTOR_SLOT_COUNT - 17)),
    ]
    startup = (
        ".global g_pfnVectors\n"
        "g_pfnVectors:\n"
        + "".join(f"  .word {target}\n" for target in vector_targets)
        + ".size g_pfnVectors, .-g_pfnVectors\n"
    ).encode("ascii")
    return {
        "LTD_MAIN_CPU2/Core/Startup/startup_stm32f429zgtx.s": startup,
        "LTD_MAIN_CPU2/Core/Src/stm32f4xx_it.c": b"""
void NMI_Handler(void) __attribute__((weak));
void NMI_Handler(void) { }
#pragma weak Other_Handler
void HardFault_Handler(int weak) { (void)weak; }
void SVC_Handler(void) { }
__WEAK void DebugMon_Handler(void) { }
void
PendSV_Handler(void) { }
void SysTick_Handler(void) __attribute__((__weak__)) { }
static void DMA2_Stream0_IRQHandler(void) { }
""",
        "LTD_MAIN_CPU2/Drivers/driver.c": b"""
void HAL_UART_IRQHandler(void) {
  HAL_UART_ErrorCallback(0);
  HAL_UART_ErrorCallback(0);
}
void HAL_ADC_IRQHandler(void) {
  HAL_ADC_ErrorCallback(0);
  HAL_ADC_ErrorCallback(0);
}
static void UART_DMAError(void) { HAL_UART_ErrorCallback(0); }
static void Assign(DMA_HandleTypeDef *hdma) {
  hdma->XferCpltCallback = UART_Done;
  hdma->XferCpltCallback(hdma);
  hdma->Children[TIM_DMA_ID_CC1]->XferHalfCpltCallback = UART_HalfDone;
  hdma->Children[TIM_DMA_ID_CC1]->XferHalfCpltCallback(hdma);
  HAL_UART_RegisterCallback(huart, UART_CB_ID, UART_Done);
}
""",
        "LTD_MAIN_CPU2/Core/Src/usart.c": b"""
void
HAL_UART_ErrorCallback(void *huart) { (void)huart; }
void HAL_ADC_ErrorCallback(void *hadc) { (void)hadc; }
""",
        "LTD_MAIN_CPU2/Services/producer.c": b"""
static void Producer(void) { SCB->ICSR = SCB_ICSR_PENDSVSET_Msk; }
static void ProducerOr(void) { SCB->ICSR |= SCB_ICSR_PENDSVSET_Msk; }
static void ProducerNvic(void) { NVIC_SetPendingIRQ(PendSV_IRQn); }
static void ProducerParen(void) { SCB->ICSR = (SCB_ICSR_PENDSVSET_Msk); }
static void ProducerCast(void) { SCB->ICSR = (uint32_t)SCB_ICSR_PENDSVSET_Msk; }
static void ProducerMask(void) { SCB->ICSR = SCB_ICSR_PENDSVSET_Msk | 1U; }
static void ProducerNvicCast(void) { NVIC_SetPendingIRQ((IRQn_Type)PendSV_IRQn); }
static void ProducerPosition(void) { SCB->ICSR = (1UL << SCB_ICSR_PENDSVSET_Pos); }
static void ProducerLiteral(void) { SCB->ICSR = 0x10000000UL; }
""",
        "LTD_MAIN_CPU2/Core/Src/adc.c": b"""
static void Configure(void) {
  hdma_adc1.Instance = DMA2_Stream0;
  __HAL_LINKDMA(hadc1, DMA_Handle, hdma_adc1);
}
static void OrphanRelations(void) {
  __HAL_LINKDMA(hadc1, DMA_Handle, hdma_orphan);
  HAL_DMA_IRQHandler(&hdma_orphan);
}
""",
        "LTD_MAIN_CPU2/Core/Src/nvic_only.c": b"""
static void ConfigureNvic(void) {
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 6U, 0U);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
}
""",
    }


def _expect_failure(label: str, action: Callable[[], Any]) -> None:
    """要求一个 self-test 变异稳定失败。"""

    try:
        action()
    except (DiscoveryError, FileExistsError):
        return
    raise DiscoveryError(f"self-test mutation was accepted: {label}")


def run_self_test() -> dict[str, Any]:
    """运行确定性、纯主机且不改变门禁的合成自测。"""

    sources = _synthetic_sources()
    before = copy.deepcopy(sources)
    first = _discover_from_sources(sources)
    second = _discover_from_sources(sources)
    _require(first == second, "synthetic discovery is nondeterministic")
    _require(sources == before, "synthetic discovery mutated caller input")
    hooks = first["observed_hook_candidates"]
    _require(
        any(item["entry_symbol"] == "PendSV_Handler" for item in hooks),
        "synthetic vector handler was not found",
    )
    callback = next(
        item for item in hooks if item["entry_symbol"] == "HAL_UART_ErrorCallback"
    )
    _require(len(callback["activations"]) == 3, "synthetic callback owners differ")
    _require(
        {
            "code": "HAL_CALLBACK_MULTIPLE_LEXICAL_OWNERS",
            "subject": "HAL_UART_ErrorCallback",
        }
        in first["unresolved_classifications"]
        and {
            "code": "HAL_CALLBACK_MULTIPLE_LEXICAL_OWNERS",
            "subject": "HAL_ADC_ErrorCallback",
        }
        not in first["unresolved_classifications"],
        "callback owner cardinality differs from callsite cardinality",
    )
    _require(
        not any(
            item["entry_symbol"] == "DMA2_Stream0_IRQHandler" for item in hooks
        )
        and {
            "code": "VECTOR_HANDLER_STATIC_LEXICAL_DEFINITION",
            "subject": "DMA2_Stream0_IRQHandler",
        }
        in first["unresolved_classifications"],
        "static vector decoy was promoted",
    )
    _require(
        len(first["observed_pendsv_producers"]) == 7,
        "synthetic PendSV differs",
    )
    dma = first["observed_dma_streams"]
    nvic_only_path = "LTD_MAIN_CPU2/Core/Src/nvic_only.c"
    _require(
        len(dma) == 1
        and dma[0]["stream"] == "DMA2_Stream0"
        and dma[0]["irq_enable_call_observed"] == 1
        and len(dma[0]["observed_priorities"]) == 1
        and dma[0]["observed_priorities"][0]["source_path"]
        == nvic_only_path
        and dma[0]["observed_priorities"][0]["owner_symbol"]
        == "ConfigureNvic"
        and len(dma[0]["peripheral_links"]) == 1
        and dma[0]["peripheral_links"][0]["peripheral_handle_lexeme"] == "hadc1",
        "synthetic DMA gap differs",
    )
    _require(
        not any(
            item["entry_symbol"]
            in {"DebugMon_Handler", "NMI_Handler", "SysTick_Handler"}
            for item in hooks
        )
        and any(
            item["entry_symbol"] == "HardFault_Handler" for item in hooks
        )
        and {
            "code": "ASYNC_DEFINITION_HAS_WEAK_DECLARATION",
            "subject": (
                "NMI_Handler:LTD_MAIN_CPU2/Core/Src/"
                "stm32f4xx_it.c:3"
            ),
        }
        in first["unresolved_classifications"],
        "synthetic weak suffix handler was promoted",
    )
    _require(
        sum(
            item["code"] == "PENDSV_NVIC_SET_PENDING_API_INEFFECTIVE"
            for item in first["unresolved_classifications"]
        )
        == 2,
        "synthetic NVIC PendSV no-op classification differs",
    )
    _require(
        {
            "code": "DMA_LINK_HANDLE_INSTANCE_UNOBSERVED",
            "subject": "hdma_orphan:LTD_MAIN_CPU2/Core/Src/adc.c:7",
        }
        in first["unresolved_classifications"]
        and {
            "code": "DMA_DISPATCH_HANDLE_INSTANCE_UNOBSERVED",
            "subject": "hdma_orphan:LTD_MAIN_CPU2/Core/Src/adc.c:8",
        }
        in first["unresolved_classifications"],
        "synthetic DMA reverse closure differs",
    )
    _require(
        len(first["observed_function_pointer_assignments"]) == 2
        and len(first["observed_function_pointer_calls"]) == 2,
        "synthetic function-pointer observations differ",
    )
    registrations = first["observed_callback_registration_calls"]
    _require(
        len(registrations) == 1
        and registrations[0]["callback_target_symbol"] == "UART_Done"
        and registrations[0]["operation"] == "REGISTER"
        and registrations[0]["owner_symbol"] == "Assign"
        and registrations[0]["registration_symbol"]
        == "HAL_UART_RegisterCallback",
        "synthetic callback registration differs",
    )
    synthetic_snapshots = [
        {
            "path": path,
            "sha256": _sha256(payload),
            "size_bytes": len(payload),
        }
        for path, payload in sorted(
            sources.items(), key=lambda item: item[0].encode("utf-8")
        )
    ]
    candidate_projection = _project_candidate_relation_sources(
        first, synthetic_snapshots
    )
    expected_candidate_snapshots = [
        item for item in synthetic_snapshots if item["path"] != nvic_only_path
    ]
    _require(
        candidate_projection
        == {
            "blocking_unresolved_count": len(first["unresolved_classifications"]),
            "complete": False,
            "derivation": CANDIDATE_RELATION_SOURCE_DERIVATION,
            "snapshots": expected_candidate_snapshots,
        },
        "synthetic candidate relation source projection differs",
    )
    _require(
        any(
            item["source_path"] == nvic_only_path
            for item in dma[0]["observed_priorities"]
        )
        and all(
            item["path"] != nvic_only_path
            for item in candidate_projection["snapshots"]
        ),
        "synthetic NVIC configuration source entered candidate projection",
    )
    projection_relation_arrays = (
        "observed_callback_registration_calls",
        "observed_dma_irq_dispatches",
        "observed_dma_peripheral_links",
        "observed_dma_streams",
        "observed_function_pointer_assignments",
        "observed_function_pointer_calls",
        "observed_pendsv_producers",
    )
    projection_fixture: dict[str, Any] = {
        array_name: [
            {
                "source_path": (
                    "LTD_MAIN_CPU2/Synthetic/"
                    f"{index:02d}_{array_name}.c"
                )
            }
        ]
        for index, array_name in enumerate(projection_relation_arrays)
    }
    hook_source_path = "LTD_MAIN_CPU2/Synthetic/hook_entry.c"
    activation_paths = (
        "LTD_MAIN_CPU2/Synthetic/hook_activation_a.c",
        "LTD_MAIN_CPU2/Synthetic/hook_activation_b.c",
    )
    nvic_relation_only_path = "LTD_MAIN_CPU2/Synthetic/nvic_relation_only.c"
    projection_fixture["observed_hook_candidates"] = [
        {
            "activations": [
                {"activation_source_path": path} for path in activation_paths
            ],
            "observed_priorities": [
                {"source_path": nvic_relation_only_path}
            ],
            "source_path": hook_source_path,
        }
    ]
    projection_fixture["unresolved_classifications"] = []
    expected_projection_paths = {
        record["source_path"]
        for array_name in projection_relation_arrays
        for record in projection_fixture[array_name]
    }
    expected_projection_paths.add(hook_source_path)
    expected_projection_paths.update(activation_paths)
    projection_fixture_paths = expected_projection_paths | {
        nvic_relation_only_path
    }
    projection_fixture_snapshots = [
        {"path": path, "sha256": "0" * 64, "size_bytes": 0}
        for path in sorted(
            projection_fixture_paths, key=lambda item: item.encode("utf-8")
        )
    ]
    projection_fixture_result = _project_candidate_relation_sources(
        projection_fixture, projection_fixture_snapshots
    )
    _require(
        [item["path"] for item in projection_fixture_result["snapshots"]]
        == sorted(expected_projection_paths, key=lambda item: item.encode("utf-8")),
        "synthetic relation-class source union differs",
    )
    synthetic_report = {
        "schema_version": REPORT_SCHEMA_VERSION,
        "discovery": first,
        "report_hash": "",
    }
    synthetic_report["report_hash"] = _calculate_report_hash(synthetic_report)
    serialized_report = _canonical_json_bytes(synthetic_report)
    parsed_report = _parse_strict_json(serialized_report, "synthetic report")
    _validate_report_hash(parsed_report)

    duplicate_definition = copy.deepcopy(sources)
    duplicate_definition["LTD_MAIN_CPU2/Services/duplicate.c"] = (
        b"void PendSV_Handler(void) { }\n"
    )
    duplicate_result = _discover_from_sources(duplicate_definition)
    _require(
        {
            "code": "VECTOR_HANDLER_MULTIPLE_LEXICAL_DEFINITIONS",
            "subject": "PendSV_Handler",
        }
        in duplicate_result["unresolved_classifications"]
        and not any(
            item["entry_symbol"] == "PendSV_Handler"
            for item in duplicate_result["observed_hook_candidates"]
        ),
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[0]}",
    )
    no_vector = copy.deepcopy(sources)
    del no_vector["LTD_MAIN_CPU2/Core/Startup/startup_stm32f429zgtx.s"]
    _expect_failure(NEGATIVE_MUTATIONS[1], lambda: _discover_from_sources(no_vector))
    duplicate_dma = copy.deepcopy(sources)
    duplicate_dma["LTD_MAIN_CPU2/Core/Src/spi.c"] = (
        b"static void ConfigureSpi(void) { hdma_spi.Instance = DMA2_Stream0; }\n"
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[2], lambda: _discover_from_sources(duplicate_dma)
    )
    startup_path = "LTD_MAIN_CPU2/Core/Startup/startup_stm32f429zgtx.s"
    truncated_vector = copy.deepcopy(sources)
    truncated_vector[startup_path] = truncated_vector[startup_path].replace(
        b"  .word 0\n", b"", 1
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[11], lambda: _discover_from_sources(truncated_vector)
    )
    unsupported_vector = copy.deepcopy(sources)
    unsupported_vector[startup_path] = unsupported_vector[startup_path].replace(
        b"  .word PendSV_Handler\n", b"  .word PendSV_Handler + 1\n", 1
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[12], lambda: _discover_from_sources(unsupported_vector)
    )
    multiple_vectors = copy.deepcopy(sources)
    multiple_vectors[
        "LTD_MAIN_CPU2/Core/Startup/startup_duplicate.s"
    ] = multiple_vectors[startup_path]
    _expect_failure(
        NEGATIVE_MUTATIONS[13], lambda: _discover_from_sources(multiple_vectors)
    )
    unparsed_definition = copy.deepcopy(sources)
    unparsed_definition["LTD_MAIN_CPU2/Services/unparsed.c"] = (
        b"void Custom_Handler(void) CUSTOM_SECTION { }\n"
    )
    unparsed_definition["LTD_MAIN_CPU2/Services/parenthesized.c"] = (
        b"void (Parenthesized_Handler)(void) { }\n"
    )
    unparsed_definition["LTD_MAIN_CPU2/Services/legacy.c"] = (
        b"void Legacy_Handler(argument)\nint argument;\n{ (void)argument; }\n"
    )
    unparsed_result = _discover_from_sources(unparsed_definition)
    _require(
        {
            str(item["subject"]).split(":", 1)[0]
            for item in unparsed_result["unresolved_classifications"]
            if item["code"] == "ASYNC_FUNCTION_DEFINITION_UNPARSED"
        }
        >= {"Custom_Handler", "Legacy_Handler", "Parenthesized_Handler"},
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[14]}",
    )
    assembly_definition = copy.deepcopy(sources)
    assembly_definition["LTD_MAIN_CPU2/Services/handler.s"] = (
        b".global Custom_Handler\nCustom_Handler: bx lr\n"
        b".weak Weak_Handler @ default\nWeak_Handler: bx lr\n"
    )
    assembly_result = _discover_from_sources(assembly_definition)
    _require(
        any(
            item["code"]
            == "ASSEMBLY_ASYNC_DEFINITION_REQUIRES_BINARY_PROVENANCE"
            and str(item["subject"]).startswith("Custom_Handler:")
            for item in assembly_result["unresolved_classifications"]
        )
        and not any(
            item["code"]
            == "ASSEMBLY_ASYNC_DEFINITION_REQUIRES_BINARY_PROVENANCE"
            and str(item["subject"]).startswith("Weak_Handler:")
            for item in assembly_result["unresolved_classifications"]
        ),
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[15]}",
    )
    unsupported_pendsv_bodies = (
        b"SCB->ICSR &= ~SCB_ICSR_PENDSVSET_Msk;",
        b"SCB->ICSR = ~SCB_ICSR_PENDSVSET_Msk;",
        b"SCB->ICSR = SCB_ICSR_PENDSVSET_Msk & 0U;",
        b"SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;",
        b"SCB->ICSR ^= SCB_ICSR_PENDSVSET_Msk;",
        b"SCB->ICSR <<= 1U;",
        b"SCB->ICSR++;",
        b"++SCB->ICSR;",
        b"NVIC_SetPendingIRQ(PendSV_IRQn + 1);",
    )
    for body in unsupported_pendsv_bodies:
        unsupported_pendsv = copy.deepcopy(sources)
        unsupported_pendsv["LTD_MAIN_CPU2/Services/producer.c"] = (
            b"static void Producer(void) { " + body + b" }\n"
        )
        unsupported_pendsv_result = _discover_from_sources(unsupported_pendsv)
        _require(
            any(
                item["code"] == "PENDSV_EXPRESSION_UNSUPPORTED"
                for item in unsupported_pendsv_result["unresolved_classifications"]
            )
            and unsupported_pendsv_result["observed_pendsv_producers"] == [],
            f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[16]}",
        )
    multiple_streams_per_handle = copy.deepcopy(sources)
    multiple_streams_per_handle["LTD_MAIN_CPU2/Core/Src/spi.c"] = (
        b"static void ConfigureSpi(void) { "
        b"hdma_adc1.Instance = DMA2_Stream1; }\n"
    )
    multiple_stream_result = _discover_from_sources(multiple_streams_per_handle)
    _require(
        {
            "code": "DMA_HANDLE_MULTIPLE_STREAMS",
            "subject": "hdma_adc1:DMA2_Stream0,DMA2_Stream1",
        }
        in multiple_stream_result["unresolved_classifications"],
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[17]}",
    )
    orphan_link = copy.deepcopy(sources)
    orphan_link["LTD_MAIN_CPU2/Core/Src/spi.c"] = (
        b"static void ConfigureSpi(void) { "
        b"__HAL_LINKDMA(hspi1, hdmarx, hdma_missing_link); }\n"
    )
    orphan_link_result = _discover_from_sources(orphan_link)
    _require(
        any(
            item["code"] == "DMA_LINK_HANDLE_INSTANCE_UNOBSERVED"
            and str(item["subject"]).startswith("hdma_missing_link:")
            for item in orphan_link_result["unresolved_classifications"]
        ),
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[18]}",
    )
    orphan_dispatch = copy.deepcopy(sources)
    orphan_dispatch["LTD_MAIN_CPU2/Core/Src/spi.c"] = (
        b"void DMA2_Stream1_IRQHandler(void) { "
        b"HAL_DMA_IRQHandler(&hdma_missing_dispatch); }\n"
    )
    orphan_dispatch_result = _discover_from_sources(orphan_dispatch)
    _require(
        any(
            item["code"] == "DMA_DISPATCH_HANDLE_INSTANCE_UNOBSERVED"
            and str(item["subject"]).startswith("hdma_missing_dispatch:")
            for item in orphan_dispatch_result["unresolved_classifications"]
        ),
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[19]}",
    )
    outside_function = copy.deepcopy(sources)
    outside_function["LTD_MAIN_CPU2/Services/producer.c"] = (
        b"SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;\n"
    )
    outside_result = _discover_from_sources(outside_function)
    _require(
        {
            "code": "LEXICAL_OWNER_UNPARSED",
            "subject": "PENDSV_PRODUCER:LTD_MAIN_CPU2/Services/producer.c:1",
        }
        in outside_result["unresolved_classifications"]
        and outside_result["observed_pendsv_producers"] == [],
        f"self-test mutation was silently accepted: {NEGATIVE_MUTATIONS[3]}",
    )
    bad_comment = copy.deepcopy(sources)
    bad_comment["LTD_MAIN_CPU2/Services/producer.c"] = b"/* not closed"
    _expect_failure(NEGATIVE_MUTATIONS[4], lambda: _discover_from_sources(bad_comment))
    _expect_failure(
        NEGATIVE_MUTATIONS[5],
        lambda: _validate_repo_path("../escape.c", "synthetic source"),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[20],
        lambda: _validate_repo_path(
            "LTD_MAIN_CPU2//Core/./Src/a.c", "synthetic source"
        ),
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[20],
        lambda: _validate_repo_path(
            "LTD_MAIN_CPU2/Core/Src/main.c:shadow.c", "synthetic source"
        ),
    )
    mutated_report = copy.deepcopy(parsed_report)
    mutated_report["schema_version"] = REPORT_SCHEMA_VERSION + 1
    _expect_failure(
        NEGATIVE_MUTATIONS[21], lambda: _validate_report_hash(mutated_report)
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[22],
        lambda: _project_candidate_relation_sources(
            first, synthetic_snapshots[1:]
        ),
    )
    valid_unresolved_a = {"code": "A_CODE", "subject": "a"}
    valid_unresolved_b = {"code": "B_CODE", "subject": "b"}
    invalid_unresolved_lists = (
        [None],
        [{"code": "A_CODE"}],
        [{"code": "A_CODE", "subject": "a", "extra": 0}],
        [{"code": "bad_code", "subject": "a"}],
        [{"code": "A_CODE", "subject": ""}],
        [{"code": "A_CODE", "subject": "a\x00b"}],
        [valid_unresolved_a, valid_unresolved_a],
        [valid_unresolved_b, valid_unresolved_a],
    )
    for invalid_items in invalid_unresolved_lists:
        invalid_unresolved = copy.deepcopy(first)
        invalid_unresolved["unresolved_classifications"] = invalid_items
        _expect_failure(
            NEGATIVE_MUTATIONS[23],
            lambda candidate=invalid_unresolved: _project_candidate_relation_sources(
                candidate, synthetic_snapshots
            ),
        )

    duplicate_capture = {
        "compiled_object_manifest": [
            {"source_path": "LTD_MAIN_CPU2/Core/Src/a.c"},
            {"source_path": "LTD_MAIN_CPU2/Core/Src/a.c"},
        ],
        "source_manifest": [],
    }
    with tempfile.TemporaryDirectory(prefix="async-discovery-self-test-") as temporary:
        root = Path(temporary)
        _expect_failure(
            NEGATIVE_MUTATIONS[6],
            lambda: _snapshot_compiled_sources(root, duplicate_capture, "CMake-Ninja"),
        )
        source = root / "LTD_MAIN_CPU2/Core/Src/a.c"
        source.parent.mkdir(parents=True)
        source_payload = b"void A(void) {}\n"
        source.write_bytes(source_payload)
        bound_inputs, bound_hashes = _snapshot_repository_build_inputs(
            root,
            {
                "source_manifest": [
                    {
                        "path": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c",
                        "sha256": _sha256(source_payload),
                    }
                ]
            },
            "CMake-Ninja",
        )
        _require(
            len(bound_inputs) == 1
            and bound_inputs[0]["path"] == "LTD_MAIN_CPU2/Core/Src/a.c"
            and bound_hashes[bound_inputs[0]["path"]] == _sha256(source_payload),
            "synthetic repository build-input binding differs",
        )
        hash_mismatch = {
            "compiled_object_manifest": [
                {"source_path": "LTD_MAIN_CPU2/Core/Src/a.c"}
            ],
            "source_manifest": [
                {"path": "$REPO/LTD_MAIN_CPU2/Core/Src/a.c", "sha256": "0" * 64}
            ],
        }
        _expect_failure(
            NEGATIVE_MUTATIONS[7],
            lambda: _snapshot_compiled_sources(root, hash_mismatch, "CMake-Ninja"),
        )
        _expect_failure(
            NEGATIVE_MUTATIONS[8],
            lambda: _snapshot_repository_build_inputs(
                root, hash_mismatch, "CMake-Ninja"
            ),
        )
        _expect_failure(
            NEGATIVE_MUTATIONS[9],
            lambda: _parse_strict_json(b'{"a":1,"a":2}', "synthetic duplicate"),
        )
        output = root / "report.json"
        _atomic_write_new(output, b"{}")
        _require(
            output.read_bytes() == b"{}"
            and not output.with_name(f".{output.name}.new").exists(),
            "atomic new-file publication differs",
        )
        _expect_failure(
            NEGATIVE_MUTATIONS[10], lambda: _atomic_write_new(output, b"{}")
        )

    return {
        "changesGateState": False,
        "generatesApprovedInventory": False,
        "generatesFormalEvidence": False,
        "generatesObservedUnapprovedInventory": True,
        "mode": "host_only_synthetic_self_test",
        "negativeMutationCount": len(NEGATIVE_MUTATIONS),
        "negativeMutations": list(NEGATIVE_MUTATIONS),
        "observationSchemaVersion": REPORT_SCHEMA_VERSION,
        "path": "LTD_MAIN_CPU2/tests/safety/tools/discover_async_inventory.py",
        "positiveCheckCount": len(POSITIVE_CHECKS),
        "positiveChecks": list(POSITIVE_CHECKS),
        "populatesApprovedHookInventory": False,
        "populatesMachineInventorySources": False,
        "projectsCandidateRelationSources": True,
        "candidateRelationSourceDerivation": CANDIDATE_RELATION_SOURCE_DERIVATION,
        "status": "implemented_unapproved_discovery_self_test",
        "summarySchemaVersion": SUMMARY_SCHEMA_VERSION,
        "supportedRelationshipKinds": list(SUPPORTED_RELATIONSHIP_KINDS),
        "toolId": TOOL_ID,
        "toolVersion": TOOL_VERSION,
        "usesProductArtifacts": False,
        "writesAuthority": False,
    }


def _argument_parser() -> argparse.ArgumentParser:
    """创建互斥的自测和真实观察命令行。"""

    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    parser.add_argument("--repo-root", type=Path)
    parser.add_argument("--capture-report", type=Path)
    parser.add_argument("--output", type=Path)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    """执行自测或生成一个不可覆盖的门禁中立观察报告。"""

    args = _argument_parser().parse_args(argv)
    if args.self_test:
        _require(args.summary_json, "--self-test requires --summary-json")
        _require(
            args.repo_root is None and args.capture_report is None and args.output is None,
            "--self-test does not accept observation inputs",
        )
        print(_canonical_json_bytes(run_self_test()).decode("utf-8"))
        return 0
    _require(
        args.repo_root is not None
        and args.capture_report is not None
        and args.output is not None,
        "observation requires --repo-root, --capture-report and --output",
    )
    observation = build_observation(args.repo_root, args.capture_report)
    _atomic_write_new(args.output, _canonical_json_bytes(observation))
    summary = _observation_summary(observation)
    if args.summary_json:
        print(_canonical_json_bytes(summary).decode("utf-8"))
    else:
        print(f"wrote gate-neutral async observation {observation['report_hash']}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (DiscoveryError, FileExistsError, OSError) as exc:
        print(f"async inventory discovery failed: {exc}", file=sys.stderr)
        raise SystemExit(1)
