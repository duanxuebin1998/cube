#!/usr/bin/env python3
"""Self-test a fail-closed parser for selected GCC semantic dump fixtures.

This tool is deliberately not a product-evidence collector.  It proves only
that a small, fixed C-like dump profile can be normalized into ordinary-command
events.  Decision 20 approval, real compiler execution, complete compile-action
coverage, and target evidence remain outside this prototype.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Final, Iterable


TOOL_ID: Final = "a0_ordinary_command_semantic_dump_checker"
TOOL_VERSION: Final = "1"
TOOL_PATH: Final = (
    "LTD_MAIN_CPU2/tests/safety/tools/"
    "check_ordinary_command_semantics.py"
)
MODE: Final = "host_only_synthetic_fixture_self_test"
STATUS: Final = "implemented_unapproved_gate_neutral_prototype"
PROFILE: Final = "GCC_C_LIKE_ORIGINAL_GIMPLE_FIXTURE_V1"
SUPPORTED_STAGES: Final = ("original", "gimple")
MAX_DUMP_BYTES: Final = 1_048_576
MAX_POINTER_OFFSET: Final = 1_048_576

CONTROLLED_PATHS: Final = (
    "g_deviceParams",
    "g_deviceParams.command",
    "g_measurement",
    "g_measurement.device_status",
    "g_measurement.device_status.current_command",
    "g_measurement.device_status.work_mode",
)
WATCHED_CALLS: Final = (
    "DeviceCommandArguments_CapturePending",
    "DeviceCommandArguments_CapturePendingLocked",
    "DeviceCommand_Queue",
)
WATCHED_COMMAND_SCALAR_PATHS: Final = (
    "g_deviceParams.command",
    "g_measurement.device_status.current_command",
)
MEMORY_CALLS: Final = (
    "__builtin___memcpy_chk",
    "__builtin___memmove_chk",
    "__builtin___memset_chk",
    "__builtin_memcpy",
    "__builtin_memmove",
    "__builtin_memset",
    "memcpy",
    "memmove",
    "memset",
)

POSITIVE_CHECKS: Final = (
    "original_direct_events",
    "gimple_direct_events",
    "repeated_fixture_event_equivalence",
    "controlled_address_provenance",
    "pointer_alias_indirect_store",
    "pointer_copy_and_cast_chain",
    "constant_pointer_offset_provenance",
    "watched_direct_calls",
    "watched_controlled_scalar_read",
    "controlled_memory_destination",
    "uncontrolled_memory_call_ignored",
    "stage_pair_reconciliation",
    "crlf_normalization",
    "deterministic_summary",
)
NEGATIVE_MUTATIONS: Final = (
    "reject_non_utf8",
    "reject_utf8_bom",
    "reject_oversized_dump",
    "reject_lone_carriage_return",
    "reject_unknown_stage",
    "reject_raw_original_node_graph",
    "reject_truncated_function",
    "reject_duplicate_function",
    "reject_unknown_controlled_statement",
    "reject_multiline_controlled_statement",
    "reject_variable_pointer_offset",
    "reject_cumulative_pointer_offset_range",
    "reject_pointer_integer_round_trip",
    "reject_unknown_controlled_escape",
    "reject_indirect_call",
    "reject_unknown_call_under_narrow_profile",
    "reject_gimple_pointer_temporary_call",
    "reject_gcc_dollar_call_designator",
    "reject_call_in_assignment_expression",
    "reject_watched_call_arity",
    "reject_watched_call_controlled_argument",
    "reject_watched_call_expression_argument",
    "reject_memory_call_arity",
    "reject_memory_call_expression_argument",
    "reject_controlled_memory_non_destination_argument",
    "reject_inline_asm",
    "reject_gnu_alias_attribute",
    "reject_watched_symbol_as_value",
    "reject_unresolved_indirect_store",
    "reject_stage_pair_event_mismatch",
    "reject_noncanonical_function_header",
)
LIMITATIONS: Final = (
    "synthetic_fixtures_only_no_real_compiler_execution_or_product_artifacts",
    "no_decision20_selector_bir_argv_toolchain_or_complete_tu_binding",
    "no_general_interprocedural_points_to_or_existing_pointer_provenance",
    "no_integer_forged_pointer_dma_inline_asm_gnu_alias_or_linker_alias_proof",
    "no_original_raw_node_graph_or_arbitrary_gcc_dump_grammar",
    "file_scope_initializers_remain_covered_by_the_lexical_inventory",
    "no_branch_coverage_runtime_order_timing_race_or_external_behavior_proof",
    "no_misra_compliance_target_board_equivalence_or_production_admission_claim",
)

_IDENTIFIER = r"[A-Za-z_][A-Za-z0-9_]*"
_FUNCTION_HEADER = re.compile(
    rf"^(?:[A-Za-z_][A-Za-z0-9_ *]*\s+)?(?P<name>{_IDENTIFIER})\s*\([^;{{}}]*\)\s*$"
)
_ORIGINAL_HEADER = re.compile(rf"^;; Function (?P<name>{_IDENTIFIER})(?:\s|$)")
_DECLARATION = re.compile(
    rf"^(?:const\s+|volatile\s+|static\s+|register\s+)*"
    rf"(?:unsigned\s+|signed\s+)?(?:char|short|int|long|void|[A-Za-z_]\w*)"
    rf"(?:\s+(?:unsigned|signed|char|short|int|long|const|volatile|[A-Za-z_]\w*))*"
    rf"\s*\*?\s*(?P<name>{_IDENTIFIER})\s*$"
)
_GIMPLE_CALL_TARGET = r"[A-Za-z_$][A-Za-z0-9_.$]*"
_DIRECT_CALL = re.compile(
    rf"^(?P<name>{_GIMPLE_CALL_TARGET})\s*\((?P<args>.*)\)$"
)
_CALL_EXPRESSION = re.compile(rf"(?<![A-Za-z0-9_.$]){_GIMPLE_CALL_TARGET}\s*\(")
_CONTROLLED_TOKEN = re.compile(r"\b(?:g_deviceParams|g_measurement)\b")
_WATCHED_TOKEN = re.compile(
    r"\b(?:DeviceCommand_Queue|DeviceCommandArguments_CapturePending|"
    r"DeviceCommandArguments_CapturePendingLocked)\b"
)


class SemanticDumpError(ValueError):
    """One stable fail-closed diagnostic from the fixture parser."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(f"{code}: {message}")


@dataclass(frozen=True, order=True)
class Event:
    """One normalized event from a single function and dump stage."""

    stage: str
    function: str
    statement_ordinal: int
    kind: str
    controlled_path: str
    detail: str

    def reconciliation_key(self) -> tuple[str, str, str, str]:
        return (self.function, self.kind, self.controlled_path, self.detail)


@dataclass(frozen=True)
class PointerProvenance:
    """A narrowly supported exact controlled path and constant offset."""

    controlled_path: str
    constant_offset: int = 0

    def render(self) -> str:
        return f"{self.controlled_path}+{self.constant_offset}"


def _fail(code: str, message: str) -> None:
    raise SemanticDumpError(code, message)


def _decode_dump(payload: bytes) -> str:
    if len(payload) == 0:
        _fail("EMPTY_DUMP", "dump is empty")
    if len(payload) > MAX_DUMP_BYTES:
        _fail("DUMP_TOO_LARGE", "dump exceeds the fixed byte limit")
    if payload.startswith(b"\xef\xbb\xbf"):
        _fail("UTF8_BOM", "UTF-8 BOM is not accepted")
    try:
        text = payload.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise SemanticDumpError("INVALID_UTF8", "dump is not strict UTF-8") from exc
    if "\x00" in text:
        _fail("NUL_BYTE", "dump contains NUL")
    if "\r" in text.replace("\r\n", ""):
        _fail("LONE_CR", "dump contains a lone carriage return")
    return text.replace("\r\n", "\n")


def _controlled_path(expression: str) -> str | None:
    compact = re.sub(r"\s+", "", expression)
    compact = compact.strip("()")
    for path in sorted(CONTROLLED_PATHS, key=len, reverse=True):
        if compact == path:
            return path
    return None


def _contains_controlled_or_watched(text: str, aliases: Iterable[str]) -> bool:
    if _CONTROLLED_TOKEN.search(text) or _WATCHED_TOKEN.search(text):
        return True
    return any(
        re.search(
            rf"(?<![A-Za-z0-9_.$]){re.escape(alias)}(?![A-Za-z0-9_.$])",
            text,
        )
        is not None
        for alias in aliases
    )


def _strip_simple_casts(expression: str) -> str:
    value = expression.strip()
    cast_pattern = re.compile(
        r"^\(\s*(?:const\s+|volatile\s+)?(?:unsigned\s+|signed\s+)?"
        r"(?:char|short|int|long|void|[A-Za-z_]\w*)\s*\*+\s*\)\s*(?P<rest>.+)$"
    )
    while True:
        match = cast_pattern.fullmatch(value)
        if match is None:
            return value
        value = match.group("rest").strip()


def _split_arguments(arguments: str) -> list[str]:
    if arguments.strip() == "":
        return []
    result: list[str] = []
    start = 0
    depth = 0
    for index, character in enumerate(arguments):
        if character == "(":
            depth += 1
        elif character == ")":
            depth -= 1
            if depth < 0:
                _fail("UNBALANCED_ARGUMENTS", "call arguments are unbalanced")
        elif character == "," and depth == 0:
            result.append(arguments[start:index].strip())
            start = index + 1
    if depth != 0:
        _fail("UNBALANCED_ARGUMENTS", "call arguments are unbalanced")
    result.append(arguments[start:].strip())
    return result


def _resolve_provenance(
    expression: str,
    aliases: dict[str, PointerProvenance],
) -> PointerProvenance | None:
    value = _strip_simple_casts(expression)
    address_match = re.fullmatch(r"&\s*(.+)", value)
    if address_match is not None:
        path = _controlled_path(address_match.group(1))
        if path is not None:
            return PointerProvenance(path)
    if re.fullmatch(_GIMPLE_CALL_TARGET, value) and value in aliases:
        return aliases[value]
    offset_match = re.fullmatch(
        rf"(?P<base>{_GIMPLE_CALL_TARGET})\s*\+\s*(?P<offset>0|[1-9][0-9]*)",
        value,
    )
    if offset_match is not None and offset_match.group("base") in aliases:
        offset = int(offset_match.group("offset"), 10)
        base = aliases[offset_match.group("base")]
        cumulative_offset = base.constant_offset + offset
        if cumulative_offset > MAX_POINTER_OFFSET:
            _fail("POINTER_OFFSET_RANGE", "constant pointer offset is too large")
        return PointerProvenance(
            base.controlled_path,
            cumulative_offset,
        )
    return None


def _resolve_command_scalar_provenance(
    expression: str,
    scalar_aliases: dict[str, str],
) -> str | None:
    value = _strip_simple_casts(expression)
    path = _controlled_path(value)
    if path in WATCHED_COMMAND_SCALAR_PATHS:
        return path
    if re.fullmatch(_GIMPLE_CALL_TARGET, value) and value in scalar_aliases:
        return scalar_aliases[value]
    return None


def _assignment_parts(statement: str) -> tuple[str, str] | None:
    match = re.fullmatch(r"(?P<left>.+?)\s*=\s*(?P<right>.+)", statement)
    if match is None or any(operator in statement for operator in ("==", "!=", "<=", ">=")):
        return None
    return match.group("left").strip(), match.group("right").strip()


def _contains_call_expression(expression: str) -> bool:
    return (
        _CALL_EXPRESSION.search(expression) is not None
        or re.search(r"[)\]]\s*\(", expression) is not None
        or re.search(r"\(\s*\*", expression) is not None
    )


def _parse_statement(
    stage: str,
    function: str,
    ordinal: int,
    statement: str,
    aliases: dict[str, PointerProvenance],
    scalar_aliases: dict[str, str],
) -> Event | None:
    if statement in {"return", "return 0"}:
        return None
    if re.fullmatch(r"<bb\s+[0-9]+>\s*:", statement):
        return None
    if statement.startswith("asm") or "__asm__" in statement:
        _fail("UNSUPPORTED_ASM", "inline assembly is outside the fixture profile")
    if "__attribute__" in statement and re.search(r"\balias\s*\(", statement):
        _fail("UNSUPPORTED_ALIAS", "GNU alias attributes are outside the fixture profile")
    if re.search(r"\(\s*\*\s*" + _IDENTIFIER + r"\s*\)\s*\(", statement):
        _fail("INDIRECT_CALL", "indirect calls are outside the fixture profile")

    assignment = _assignment_parts(statement)
    if assignment is not None:
        left, right = assignment
        if _contains_call_expression(right):
            _fail("CALL_IN_ASSIGNMENT", "calls in assignment expressions are unsupported")
        path = _controlled_path(left)
        if path is not None:
            kind = "store_direct" if path.count(".") > 0 else "store_aggregate"
            return Event(stage, function, ordinal, kind, path, "assignment")
        declaration = _DECLARATION.fullmatch(left)
        alias_name = declaration.group("name") if declaration is not None else left
        if re.fullmatch(_GIMPLE_CALL_TARGET, alias_name):
            provenance = _resolve_provenance(right, aliases)
            if provenance is not None:
                aliases[alias_name] = provenance
                scalar_aliases.pop(alias_name, None)
                stripped_right = _strip_simple_casts(right)
                address_match = re.fullmatch(r"&\s*(.+)", stripped_right)
                if address_match is not None:
                    address_path = _controlled_path(address_match.group(1))
                    if address_path is not None:
                        return Event(
                            stage,
                            function,
                            ordinal,
                            "address_provenance",
                            address_path,
                            provenance.render(),
                        )
                return None
            scalar_path = _resolve_command_scalar_provenance(right, scalar_aliases)
            if scalar_path is not None:
                scalar_aliases[alias_name] = scalar_path
                aliases.pop(alias_name, None)
                return None
            known_aliases = (*aliases, *scalar_aliases)
            if _contains_controlled_or_watched(right, known_aliases):
                if re.search(r"\([^)]*\b(?:u?int(?:ptr)?_t|long|int)\b[^)]*\)", right):
                    _fail("POINTER_INTEGER_CAST", "pointer/integer conversion is unsupported")
                if re.search(rf"\b{_IDENTIFIER}\s*\+\s*{_IDENTIFIER}\b", right):
                    _fail("VARIABLE_POINTER_OFFSET", "variable pointer offset is unsupported")
                _fail("UNKNOWN_CONTROLLED_ASSIGNMENT", "controlled assignment provenance is unresolved")
            aliases.pop(alias_name, None)
            scalar_aliases.pop(alias_name, None)
            return None

        dereference = re.fullmatch(rf"\*\s*(?P<name>{_GIMPLE_CALL_TARGET})", left)
        if dereference is not None:
            name = dereference.group("name")
            if name not in aliases:
                _fail("UNRESOLVED_INDIRECT_STORE", "indirect store provenance is unknown")
            return Event(
                stage,
                function,
                ordinal,
                "store_indirect",
                aliases[name].controlled_path,
                aliases[name].render(),
            )

        known_aliases = (*aliases, *scalar_aliases)
        if _contains_controlled_or_watched(left, known_aliases):
            _fail("UNKNOWN_CONTROLLED_LVALUE", "controlled lvalue is unsupported")
        if _contains_controlled_or_watched(right, known_aliases):
            _fail("CONTROLLED_ESCAPE", "controlled pointer escapes through an assignment")
        return None

    call = _DIRECT_CALL.fullmatch(statement)
    if call is not None:
        callee = call.group("name")
        arguments = _split_arguments(call.group("args"))
        resolved_arguments = [
            _resolve_provenance(argument, aliases) for argument in arguments
        ]
        if callee in WATCHED_CALLS:
            if len(arguments) != 1:
                _fail("WATCHED_CALL_ARITY", "watched command calls require one argument")
            scalar_path = _resolve_command_scalar_provenance(
                arguments[0],
                scalar_aliases,
            )
            known_aliases = (*aliases, *scalar_aliases)
            if resolved_arguments[0] is not None or (
                scalar_path is None
                and _contains_controlled_or_watched(arguments[0], known_aliases)
            ):
                _fail(
                    "WATCHED_CALL_ARGUMENT",
                    "watched command calls cannot receive controlled provenance",
                )
            if _contains_call_expression(arguments[0]):
                _fail(
                    "WATCHED_CALL_ARGUMENT",
                    "watched command call arguments cannot contain calls",
                )
            detail = f"arg={scalar_path}" if scalar_path is not None else "argc=1"
            return Event(stage, function, ordinal, "watched_call", callee, detail)
        if callee in MEMORY_CALLS:
            expected_arity = 4 if callee.startswith("__builtin___") else 3
            if len(arguments) != expected_arity:
                _fail("MEMORY_CALL_ARITY", "memory call arity differs from its fixed signature")
            if any(
                _contains_call_expression(argument)
                for argument in arguments
            ):
                _fail("MEMORY_CALL_ARGUMENT", "memory call arguments cannot contain calls")
            destination = resolved_arguments[0]
            direct_destination = _controlled_path(arguments[0].lstrip("& "))
            if destination is not None:
                path = destination.controlled_path
                detail = destination.render()
            elif direct_destination is not None:
                path = direct_destination
                detail = f"{direct_destination}+0"
            else:
                path = ""
                detail = ""
            if any(item is not None for item in resolved_arguments[1:]) or any(
                _contains_controlled_or_watched(
                    argument,
                    (*aliases, *scalar_aliases),
                )
                for argument in arguments[1:]
            ):
                _fail(
                    "CONTROLLED_MEMORY_ARGUMENT",
                    "non-destination memory arguments cannot carry controlled provenance",
                )
            if path:
                return Event(stage, function, ordinal, "memory_transfer", path, f"{callee}:{detail}")
            if _contains_controlled_or_watched(
                arguments[0],
                (*aliases, *scalar_aliases),
            ):
                _fail("UNKNOWN_CONTROLLED_CALL", "controlled memory destination is unresolved")
            return None
        if any(item is not None for item in resolved_arguments) or _contains_controlled_or_watched(
            call.group("args"),
            (*aliases, *scalar_aliases),
        ):
            _fail("UNKNOWN_CONTROLLED_CALL", "controlled pointer is passed to an unknown callee")
        _fail("UNKNOWN_CALL", "call target is outside the fixed fixture allowlist")

    if _DECLARATION.fullmatch(statement) is not None:
        return None
    if _contains_controlled_or_watched(statement, (*aliases, *scalar_aliases)):
        _fail("UNKNOWN_CONTROLLED_STATEMENT", "controlled statement is outside the fixture profile")
    if "(" in statement or ")" in statement:
        _fail("UNKNOWN_CALL_SYNTAX", "unrecognized call syntax is outside the fixture profile")
    if "MEM_REF" in statement or "ADDR_EXPR" in statement or "POINTER_PLUS_EXPR" in statement:
        _fail("UNKNOWN_TREE_EXPRESSION", "unsupported tree expression is present")
    return None


def parse_dump(payload: bytes, stage: str) -> tuple[Event, ...]:
    """Parse one complete synthetic dump using the fixed fixture profile."""

    if stage not in SUPPORTED_STAGES:
        _fail("UNKNOWN_STAGE", f"unsupported dump stage: {stage}")
    text = _decode_dump(payload)
    if re.search(r"(?m)^@[0-9]+\s+", text):
        _fail("RAW_NODE_GRAPH", "original-raw node graphs are not supported")

    lines = text.split("\n")
    events: list[Event] = []
    functions: set[str] = set()
    index = 0
    pending_original_function: str | None = None
    while index < len(lines):
        line = lines[index].strip()
        index += 1
        if line == "":
            continue
        if stage == "original" and line.startswith(";;"):
            header = _ORIGINAL_HEADER.match(line)
            if header is not None:
                pending_original_function = header.group("name")
            continue
        if stage == "original":
            if line != "{" or pending_original_function is None:
                _fail("FUNCTION_HEADER", "original function header is not canonical")
            function = pending_original_function
            pending_original_function = None
        else:
            header = _FUNCTION_HEADER.fullmatch(line)
            if header is None:
                _fail("FUNCTION_HEADER", "gimple function header is not canonical")
            function = header.group("name")
            while index < len(lines) and lines[index].strip() == "":
                index += 1
            if index >= len(lines) or lines[index].strip() != "{":
                _fail("FUNCTION_OPEN", "function opening brace is missing")
            index += 1
        if function in functions:
            _fail("DUPLICATE_FUNCTION", f"function repeats: {function}")
        functions.add(function)

        aliases: dict[str, PointerProvenance] = {}
        scalar_aliases: dict[str, str] = {}
        ordinal = 0
        closed = False
        while index < len(lines):
            body_line = lines[index].strip()
            index += 1
            if body_line == "":
                continue
            if body_line == "}":
                closed = True
                break
            if body_line == "{":
                continue
            if body_line.startswith("<bb") and body_line.endswith(":"):
                continue
            if not body_line.endswith(";"):
                if _contains_controlled_or_watched(body_line, aliases):
                    _fail("MULTILINE_CONTROLLED", "controlled multiline statement is unsupported")
                _fail("STATEMENT_TERMINATOR", "statement lacks a semicolon")
            statement = body_line[:-1].strip()
            ordinal += 1
            event = _parse_statement(
                stage,
                function,
                ordinal,
                statement,
                aliases,
                scalar_aliases,
            )
            if event is not None:
                events.append(event)
        if not closed:
            _fail("TRUNCATED_FUNCTION", f"function is not closed: {function}")
    if pending_original_function is not None:
        _fail("TRUNCATED_FUNCTION", "original function body is missing")
    if not functions:
        _fail("NO_FUNCTIONS", "dump contains no functions")
    return tuple(events)


def reconcile_pair(original: bytes, gimple: bytes) -> tuple[Event, ...]:
    """Require both fixture stages to produce the same normalized event multiset."""

    original_events = parse_dump(original, "original")
    gimple_events = parse_dump(gimple, "gimple")
    original_keys = sorted(event.reconciliation_key() for event in original_events)
    gimple_keys = sorted(event.reconciliation_key() for event in gimple_events)
    if original_keys != gimple_keys:
        _fail("STAGE_EVENT_MISMATCH", "original and gimple events do not reconcile")
    return original_events + gimple_events


def _fixture(stage: str, statements: Iterable[str], function: str = "fixture") -> bytes:
    body = "\n".join(f"  {statement};" for statement in statements)
    if stage == "original":
        text = f";; Function {function} (null)\n;; enabled by -tree-original\n\n{{\n{body}\n}}\n"
    else:
        text = f"void {function} (void)\n{{\n{body}\n}}\n"
    return text.encode("utf-8")


def _expect_error(code: str, payload: bytes, stage: str = "gimple") -> None:
    try:
        parse_dump(payload, stage)
    except SemanticDumpError as exc:
        if exc.code != code:
            raise AssertionError(f"expected {code}, received {exc.code}") from exc
        return
    raise AssertionError(f"mutation was accepted: {code}")


def _run_positive_checks() -> None:
    statements = (
        "g_deviceParams.command = 1",
        "g_measurement.device_status.current_command = 2",
        "DeviceCommand_Queue (1)",
        "DeviceCommandArguments_CapturePending (2)",
        "DeviceCommandArguments_CapturePendingLocked (3)",
    )
    original = _fixture("original", statements)
    gimple = _fixture("gimple", statements)
    if len(parse_dump(original, "original")) != 5:
        raise AssertionError("original direct event count changed")
    if len(parse_dump(gimple, "gimple")) != 5:
        raise AssertionError("gimple direct event count changed")
    if parse_dump(gimple, "gimple") != parse_dump(
        _fixture("gimple", statements), "gimple"
    ):
        raise AssertionError("repeated equivalent fixture text changed events")

    scalar_original = _fixture(
        "original",
        ("DeviceCommandArguments_CapturePending (g_deviceParams.command)",),
    )
    scalar_gimple = _fixture(
        "gimple",
        (
            "_1 = g_deviceParams.command",
            "DeviceCommandArguments_CapturePending (_1)",
        ),
    )
    scalar_events = reconcile_pair(scalar_original, scalar_gimple)
    if len(scalar_events) != 2 or any(
        event.detail != "arg=g_deviceParams.command" for event in scalar_events
    ):
        raise AssertionError("watched command scalar provenance changed")

    pointer_fixture = _fixture(
        "gimple",
        (
            "unsigned int * p = &g_deviceParams.command",
            "unsigned int * q = (unsigned int *) p",
            "unsigned int * r = q + 4",
            "*r = 7",
        ),
    )
    pointer_events = parse_dump(pointer_fixture, "gimple")
    if (
        len(pointer_events) != 2
        or pointer_events[0].kind != "address_provenance"
        or pointer_events[0].detail != "g_deviceParams.command+0"
        or pointer_events[1].kind != "store_indirect"
        or pointer_events[1].detail != "g_deviceParams.command+4"
    ):
        raise AssertionError("pointer provenance event changed")

    memory_fixture = _fixture(
        "gimple",
        ("unsigned int * p = &g_measurement.device_status", "memset (p, 0, 4)"),
    )
    memory_events = parse_dump(memory_fixture, "gimple")
    if (
        len(memory_events) != 2
        or memory_events[0].kind != "address_provenance"
        or memory_events[1].kind != "memory_transfer"
    ):
        raise AssertionError("controlled memory event changed")
    if parse_dump(_fixture("gimple", ("memset (local, 0, 4)",)), "gimple"):
        raise AssertionError("uncontrolled memory call produced an event")
    reconcile_pair(original, gimple)
    crlf = gimple.replace(b"\n", b"\r\n")
    if parse_dump(crlf, "gimple") != parse_dump(gimple, "gimple"):
        raise AssertionError("CRLF normalization changed events")


def _run_negative_mutations() -> None:
    _expect_error("INVALID_UTF8", b"\xff")
    _expect_error("UTF8_BOM", b"\xef\xbb\xbf" + _fixture("gimple", ("return",)))
    _expect_error("DUMP_TOO_LARGE", b"x" * (MAX_DUMP_BYTES + 1))
    _expect_error("LONE_CR", _fixture("gimple", ("return",)).replace(b"\n", b"\r"))
    try:
        parse_dump(_fixture("gimple", ("return",)), "ssa")
    except SemanticDumpError as exc:
        if exc.code != "UNKNOWN_STAGE":
            raise
    else:
        raise AssertionError("unknown stage was accepted")
    _expect_error("RAW_NODE_GRAPH", b"@1 bind_expr type: @2\n", "original")
    _expect_error("TRUNCATED_FUNCTION", b"void fixture (void)\n{\n  return;\n")
    duplicate = _fixture("gimple", ("return",)) + _fixture("gimple", ("return",))
    _expect_error("DUPLICATE_FUNCTION", duplicate)
    _expect_error(
        "UNKNOWN_CONTROLLED_STATEMENT",
        _fixture("gimple", ("consume g_deviceParams.command",)),
    )
    _expect_error(
        "MULTILINE_CONTROLLED",
        b"void fixture (void)\n{\n  g_deviceParams.command =\n  1;\n}\n",
    )
    _expect_error(
        "VARIABLE_POINTER_OFFSET",
        _fixture(
            "gimple",
            ("unsigned int * p = &g_deviceParams.command", "unsigned int * q = p + offset"),
        ),
    )
    _expect_error(
        "POINTER_OFFSET_RANGE",
        _fixture(
            "gimple",
            (
                "unsigned int * p = &g_deviceParams.command",
                f"unsigned int * q = p + {MAX_POINTER_OFFSET}",
                "unsigned int * r = q + 1",
            ),
        ),
    )
    _expect_error(
        "POINTER_INTEGER_CAST",
        _fixture(
            "gimple",
            ("unsigned int * p = &g_deviceParams.command", "uintptr_t value = (uintptr_t) p"),
        ),
    )
    _expect_error(
        "UNKNOWN_CONTROLLED_CALL",
        _fixture("gimple", ("unsigned int * p = &g_deviceParams", "unknown (p)")),
    )
    _expect_error("INDIRECT_CALL", _fixture("gimple", ("(*fp) (1)",)))
    _expect_error("UNKNOWN_CALL", _fixture("gimple", ("fp (1)",)))
    _expect_error("UNKNOWN_CALL", _fixture("gimple", ("fp.0_1 (1)",)))
    _expect_error(
        "CALL_IN_ASSIGNMENT",
        _fixture("original", ("unsigned int value = fp$1 (1)",)),
        "original",
    )
    _expect_error(
        "CALL_IN_ASSIGNMENT",
        _fixture("gimple", ("unsigned int value = fp$1.0_1 (1)",)),
    )
    _expect_error(
        "WATCHED_CALL_ARGUMENT",
        _fixture("gimple", ("DeviceCommand_Queue (fp$1 (1))",)),
    )
    _expect_error(
        "MEMORY_CALL_ARGUMENT",
        _fixture("gimple", ("memset (local, fp$1 (1), 4)",)),
    )
    _expect_error(
        "CALL_IN_ASSIGNMENT",
        _fixture("gimple", ("unsigned int value = fp.0_1 (1)",)),
    )
    _expect_error(
        "CALL_IN_ASSIGNMENT",
        _fixture("gimple", ("unsigned int value = (fp) (1)",)),
    )
    _expect_error("WATCHED_CALL_ARITY", _fixture("gimple", ("DeviceCommand_Queue ()",)))
    _expect_error(
        "WATCHED_CALL_ARGUMENT",
        _fixture("gimple", ("DeviceCommand_Queue (&g_deviceParams)",)),
    )
    _expect_error(
        "WATCHED_CALL_ARGUMENT",
        _fixture("gimple", ("DeviceCommand_Queue (get_command ())",)),
    )
    _expect_error(
        "WATCHED_CALL_ARGUMENT",
        _fixture("gimple", ("DeviceCommand_Queue ((fp) (1))",)),
    )
    _expect_error("MEMORY_CALL_ARITY", _fixture("gimple", ("memset (local, 0)",)))
    _expect_error(
        "MEMORY_CALL_ARGUMENT",
        _fixture("gimple", ("memset (local, get_value (), 4)",)),
    )
    _expect_error(
        "MEMORY_CALL_ARGUMENT",
        _fixture("gimple", ("memset (local, (fp) (1), 4)",)),
    )
    _expect_error(
        "CONTROLLED_MEMORY_ARGUMENT",
        _fixture("gimple", ("memcpy (local, &g_measurement, 4)",)),
    )
    _expect_error("UNSUPPORTED_ASM", _fixture("gimple", ('asm ("nop")',)))
    _expect_error(
        "UNSUPPORTED_ALIAS",
        _fixture("gimple", ('__attribute__ ((alias ("target")))',)),
    )
    _expect_error(
        "UNKNOWN_CONTROLLED_ASSIGNMENT",
        _fixture("gimple", ("void * fp = DeviceCommand_Queue",)),
    )
    _expect_error("UNRESOLVED_INDIRECT_STORE", _fixture("gimple", ("*p = 1",)))
    mismatch = _fixture("gimple", ("return",))
    try:
        reconcile_pair(_fixture("original", ("g_deviceParams.command = 1",)), mismatch)
    except SemanticDumpError as exc:
        if exc.code != "STAGE_EVENT_MISMATCH":
            raise
    else:
        raise AssertionError("stage mismatch was accepted")
    _expect_error("FUNCTION_HEADER", b"fixture:\n{\n  return;\n}\n")


def build_summary() -> dict[str, object]:
    payload = Path(__file__).resolve(strict=True).read_bytes()
    return {
        "summarySchemaVersion": 1,
        "toolId": TOOL_ID,
        "toolVersion": TOOL_VERSION,
        "toolPath": TOOL_PATH,
        "toolBinarySha256": hashlib.sha256(payload).hexdigest(),
        "mode": MODE,
        "status": STATUS,
        "profile": PROFILE,
        "supportedStages": list(SUPPORTED_STAGES),
        "positiveChecks": list(POSITIVE_CHECKS),
        "positiveCheckCount": len(POSITIVE_CHECKS),
        "negativeMutations": list(NEGATIVE_MUTATIONS),
        "negativeMutationCount": len(NEGATIVE_MUTATIONS),
        "limitations": list(LIMITATIONS),
        "consumesProductArtifacts": False,
        "usesApprovedBuildIdentity": False,
        "generatesFormalEvidence": False,
        "writesAuthority": False,
        "changesGateState": False,
    }


def run_self_test() -> dict[str, object]:
    _run_positive_checks()
    _run_negative_mutations()
    first = build_summary()
    second = build_summary()
    if first != second:
        raise AssertionError("self-test summary is nondeterministic")
    return first


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--summary-json", action="store_true")
    args = parser.parse_args()
    if not args.self_test:
        parser.error("only --self-test is implemented before Decision 20 approval")
    summary = run_self_test()
    if args.summary_json:
        print(json.dumps(summary, sort_keys=True, separators=(",", ":")))
    else:
        print(
            "ordinary command semantic dump fixture parser self-test passed: "
            f"{len(POSITIVE_CHECKS)}/{len(NEGATIVE_MUTATIONS)}; gate-neutral"
        )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, SemanticDumpError, AssertionError) as exc:
        print(f"ordinary command semantic dump checker failed: {exc}")
        raise SystemExit(1)
