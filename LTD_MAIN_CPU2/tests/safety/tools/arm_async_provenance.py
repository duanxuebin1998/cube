#!/usr/bin/env python3
"""Verify ARM ELF and GNU ld MAP async-entry provenance without tool programs.

The verifier is intentionally narrow.  It accepts only ELF32 little-endian
EM_ARM relocatable objects and executable images, and it rejects structures
whose meaning cannot be proved from the supplied bytes.  Product policy is
provided by the descriptor; this module contains no product hook inventory.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import struct
import sys
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import PurePosixPath
from typing import Final


VERIFIER_ID: Final = "a0_arm_async_provenance"
VERIFIER_VERSION: Final = "1"

ELF_MAGIC: Final = b"\x7fELF"
ELFCLASS32: Final = 1
ELFDATA2LSB: Final = 1
EV_CURRENT: Final = 1
EM_ARM: Final = 40
ET_REL: Final = 1
ET_EXEC: Final = 2

SHT_NULL: Final = 0
SHT_PROGBITS: Final = 1
SHT_SYMTAB: Final = 2
SHT_STRTAB: Final = 3
SHT_RELA: Final = 4
SHT_NOBITS: Final = 8
SHT_REL: Final = 9
SHT_DYNSYM: Final = 11
SHT_GROUP: Final = 17
SHT_SYMTAB_SHNDX: Final = 18

GRP_COMDAT: Final = 0x1

SHF_WRITE: Final = 0x1
SHF_ALLOC: Final = 0x2
SHF_EXECINSTR: Final = 0x4
SHF_GROUP: Final = 0x200
SHF_COMPRESSED: Final = 0x800

PT_LOAD: Final = 1
PF_X: Final = 0x1
PF_W: Final = 0x2
PF_R: Final = 0x4

SHN_UNDEF: Final = 0
SHN_LORESERVE: Final = 0xFF00
SHN_ABS: Final = 0xFFF1
SHN_COMMON: Final = 0xFFF2
SHN_XINDEX: Final = 0xFFFF

STB_LOCAL: Final = 0
STB_GLOBAL: Final = 1
STB_WEAK: Final = 2
STT_NOTYPE: Final = 0
STT_OBJECT: Final = 1
STT_FUNC: Final = 2
STT_SECTION: Final = 3
STT_FILE: Final = 4
STT_COMMON: Final = 5
STT_TLS: Final = 6
STT_ARM_TFUNC: Final = 13
STV_DEFAULT: Final = 0

R_ARM_ABS32: Final = 2
R_ARM_THM_CALL: Final = 10
R_ARM_THM_JUMP24: Final = 30

ACTIVATION_KINDS: Final = (
    "VECTOR_SLOT",
    "HAL_WEAK_CALLBACK",
    "FUNCTION_POINTER",
)
RELOCATION_NAMES: Final = {
    R_ARM_ABS32: "R_ARM_ABS32",
    R_ARM_THM_CALL: "R_ARM_THM_CALL",
    R_ARM_THM_JUMP24: "R_ARM_THM_JUMP24",
}
BINDING_NAMES: Final = {
    STB_LOCAL: "LOCAL",
    STB_GLOBAL: "GLOBAL",
    STB_WEAK: "WEAK",
}
TYPE_NAMES: Final = {
    STT_NOTYPE: "NOTYPE",
    STT_OBJECT: "OBJECT",
    STT_FUNC: "FUNC",
    STT_SECTION: "SECTION",
    STT_FILE: "FILE",
    STT_COMMON: "COMMON",
    STT_TLS: "TLS",
    STT_ARM_TFUNC: "FUNC",
}
VISIBILITY_NAMES: Final = {
    0: "DEFAULT",
    1: "INTERNAL",
    2: "HIDDEN",
    3: "PROTECTED",
}

_ELF_HEADER = struct.Struct("<16sHHIIIIIHHHHHH")
_PROGRAM_HEADER = struct.Struct("<IIIIIIII")
_SECTION_HEADER = struct.Struct("<IIIIIIIIII")
_SYMBOL = struct.Struct("<IIIBBH")
_REL = struct.Struct("<II")
_RELA = struct.Struct("<IIi")

_DESCRIPTOR_COMMON_FIELDS: Final = frozenset(
    {
        "activation_kind",
        "entry_symbol",
        "entry_source_path",
        "entry_object_logical_path",
        "activation_source_path",
        "activation_object_logical_path",
        "activation_owner_symbol",
        "activation_ordinal",
    }
)
_VECTOR_OPTIONAL_FIELDS: Final = frozenset({"vector_section"})
_SYMBOL_NAME_PATTERN = re.compile(r"[A-Za-z_.$][A-Za-z0-9_.$@]*")
_MAX_SECTION_COUNT: Final = 4096
_MAX_MAP_SIZE: Final = 64 * 1024 * 1024
_MAX_MAP_LINE_LENGTH: Final = 16 * 1024
_UINT32_SPACE: Final = 1 << 32

_MAP_RETAINED_MARKER: Final = "Linker script and memory map"
_MAP_DISCARDED_MARKER: Final = "Discarded input sections"
_MAP_OUTPUT_PATTERN = re.compile(
    r"(?P<section>\.[^\s]+)\s+"
    r"0x(?P<address>[0-9A-Fa-f]+)\s+"
    r"0x(?P<size>[0-9A-Fa-f]+)(?:\s+load address\s+0x[0-9A-Fa-f]+)?\s*"
)
_MAP_INPUT_PATTERN = re.compile(
    r" (?P<section>\.[^\s]+)(?:\s+"
    r"0x(?P<address>[0-9A-Fa-f]+)\s+"
    r"0x(?P<size>[0-9A-Fa-f]+)\s+"
    r"(?P<provider>\S.*))?\s*"
)
_MAP_INPUT_CONTINUATION_PATTERN = re.compile(
    r"\s{2,}0x(?P<address>[0-9A-Fa-f]+)\s+"
    r"0x(?P<size>[0-9A-Fa-f]+)\s+"
    r"(?P<provider>\S.*)\s*"
)
_MAP_SYMBOL_PATTERN = re.compile(
    r"\s+0x(?P<address>[0-9A-Fa-f]+)\s+"
    r"(?P<name>[A-Za-z_.$][A-Za-z0-9_.$@]*)\s*"
)
_MAP_FINAL_OUTPUT_PATTERN = re.compile(
    r"OUTPUT\([^\r\n]*\s+elf32-littlearm\)\s*"
)

POSITIVE_CHECKS: Final = (
    "vector_slot_provenance",
    "hal_weak_callback_provenance",
    "function_pointer_rela_provenance",
    "debug_only_group_accepted",
    "cubeide_map_style_accepted",
)
NEGATIVE_MUTATIONS: Final = (
    "bad_elf_class",
    "bad_elf_endianness",
    "bad_elf_machine",
    "truncated_elf",
    "bad_symbol_section_index",
    "bad_relocation_symbol_index",
    "duplicate_strong_entry",
    "entry_alias",
    "vector_slot_relocation_mismatch",
    "vector_thumb_bit_missing",
    "callback_relocation_type",
    "function_pointer_relocation_type",
    "lto_section",
    "comdat_group_flag",
    "duplicate_final_resolution",
    "descriptor_unknown_field",
    "allocated_group_member",
    "non_debug_group_member",
    "bad_group_signature_index",
    "bad_group_member_index",
    "unknown_group_flags",
    "map_bad_encoding",
    "map_missing_retained_marker",
    "entry_provider_decoy",
    "activation_provider_decoy",
    "vector_provider_decoy",
    "discarded_provider_not_retained",
    "ambiguous_retained_provider",
    "map_elf_address_mismatch",
    "final_activation_owner_missing",
    "final_callback_target_mismatch",
    "final_function_pointer_target_mismatch",
)


class ProvenanceError(ValueError):
    """A fail-closed validation error with a stable machine-readable code."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        self.message = message
        super().__init__(f"{code}: {message}")


@dataclass(frozen=True)
class ElfProgramHeader:
    """One validated ELF32 program header."""

    index: int
    header_type: int
    offset: int
    virtual_address: int
    physical_address: int
    file_size: int
    memory_size: int
    flags: int
    alignment: int


@dataclass(frozen=True)
class ElfSection:
    """One validated ELF32 section header."""

    index: int
    name: str
    section_type: int
    flags: int
    address: int
    offset: int
    size: int
    link: int
    info: int
    alignment: int
    entry_size: int


@dataclass(frozen=True)
class ElfSymbol:
    """One validated symbol-table entry."""

    index: int
    name: str
    value: int
    size: int
    binding: int
    symbol_type: int
    visibility: int
    section_index: int

    @property
    def is_defined(self) -> bool:
        return self.section_index != SHN_UNDEF


@dataclass(frozen=True)
class ElfRelocation:
    """One validated REL or RELA record."""

    relocation_section_index: int
    target_section_index: int
    offset: int
    relocation_type: int
    symbol_index: int
    addend: int | None
    entry_file_offset: int


@dataclass(frozen=True)
class ParsedArmElf:
    """Immutable metadata parsed from one supported ARM ELF byte sequence."""

    role: str
    data: bytes
    file_type: int
    entry_point: int
    flags: int
    program_headers: tuple[ElfProgramHeader, ...]
    sections: tuple[ElfSection, ...]
    symbols: tuple[ElfSymbol, ...]
    relocations: tuple[ElfRelocation, ...]
    symbol_table_section_index: int
    sha256: str


@dataclass(frozen=True)
class MapContribution:
    """One retained GNU ld input-section contribution."""

    input_section: str
    output_section: str
    address: int
    size: int
    provider: str
    line_number: int


@dataclass(frozen=True)
class MapSymbol:
    """One simple symbol assignment in the retained GNU ld map region."""

    name: str
    address: int
    contribution_index: int
    line_number: int


@dataclass(frozen=True)
class ParsedGnuLdMap:
    """Validated evidence extracted from a GNU ld textual MAP."""

    data: bytes
    contributions: tuple[MapContribution, ...]
    symbols: tuple[MapSymbol, ...]
    sha256: str


@dataclass(frozen=True)
class ProviderBinding:
    """A retained MAP contribution proven against object and final bytes."""

    contribution: MapContribution
    matched_non_relocated_bytes: int


def _fail(code: str, message: str) -> None:
    raise ProvenanceError(code, message)


def _require(condition: bool, code: str, message: str) -> None:
    if not condition:
        _fail(code, message)


def _is_power_of_two(value: int) -> bool:
    return value > 0 and (value & (value - 1)) == 0


def _checked_span(
    offset: int,
    size: int,
    total_size: int,
    *,
    code: str,
    context: str,
) -> tuple[int, int]:
    _require(offset >= 0 and size >= 0, code, f"{context} has a negative span")
    end = offset + size
    _require(
        offset <= total_size and end <= total_size,
        code,
        f"{context} is outside the ELF byte sequence",
    )
    return offset, end


def _require_u32_extent(start: int, size: int, context: str) -> None:
    _require(
        0 <= start < _UINT32_SPACE
        and 0 <= size < _UINT32_SPACE
        and start + size <= _UINT32_SPACE,
        "ELF_ADDRESS_RANGE",
        f"{context} wraps the ELF32 address space",
    )


def _read_c_string(table: bytes, offset: int, context: str) -> str:
    _require(
        0 <= offset < len(table),
        "ELF_STRING_INDEX",
        f"{context} string offset is outside its table",
    )
    end = table.find(b"\x00", offset)
    _require(
        end >= 0,
        "ELF_STRING_TERMINATOR",
        f"{context} string lacks a NUL terminator",
    )
    raw = table[offset:end]
    try:
        return raw.decode("ascii")
    except UnicodeDecodeError as exc:
        raise ProvenanceError(
            "ELF_STRING_ENCODING",
            f"{context} is not ASCII",
        ) from exc


def _section_bytes(parsed: ParsedArmElf, section: ElfSection) -> bytes:
    _require(
        section.section_type != SHT_NOBITS,
        "ELF_SECTION_CONTENT",
        f"{parsed.role} section {section.name!r} has no file bytes",
    )
    return parsed.data[section.offset : section.offset + section.size]


def _binding_name(binding: int) -> str:
    return BINDING_NAMES.get(binding, f"UNKNOWN_{binding}")


def _type_name(symbol_type: int) -> str:
    return TYPE_NAMES.get(symbol_type, f"UNKNOWN_{symbol_type}")


def _hex32(value: int) -> str:
    _require(0 <= value <= 0xFFFFFFFF, "INTEGER_RANGE", "value is not uint32")
    return f"0x{value:08x}"


def _parse_map_u32(value: str, context: str) -> int:
    parsed = int(value, 16)
    _require(
        0 <= parsed <= 0xFFFFFFFF,
        "MAP_ADDRESS_RANGE",
        f"{context} is outside uint32",
    )
    return parsed


def _normalize_map_object_path(value: str, context: str) -> str:
    _require(
        value == value.strip()
        and value != ""
        and not any(character.isspace() for character in value)
        and "\\" not in value
        and ":" not in value
        and "(" not in value
        and ")" not in value
        and "\x00" not in value,
        "MAP_PROVIDER_PATH",
        f"{context} is not a direct build object path",
    )
    relative = value[2:] if value.startswith("./") else value
    path = PurePosixPath(relative)
    _require(
        relative != ""
        and not path.is_absolute()
        and path.as_posix() == relative
        and path.suffix.lower() in {".o", ".obj"}
        and all(part not in {"", ".", ".."} for part in path.parts),
        "MAP_PROVIDER_PATH",
        f"{context} is not a canonical direct object path",
    )
    return "$BUILD/" + relative


def parse_gnu_ld_map(data: bytes) -> ParsedGnuLdMap:
    """Parse retained input contributions from one GNU ld textual MAP."""

    _require(type(data) is bytes, "INVALID_INPUT_TYPE", "MAP input must be bytes")
    _require(
        0 < len(data) <= _MAX_MAP_SIZE,
        "MAP_SIZE",
        "MAP input is empty or unexpectedly large",
    )
    _require(b"\x00" not in data, "MAP_ENCODING", "MAP input contains NUL bytes")
    try:
        text = data.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise ProvenanceError("MAP_ENCODING", "MAP input is not strict UTF-8") from exc
    lines = text.splitlines()
    _require(bool(lines), "MAP_FORMAT", "MAP input contains no lines")
    _require(
        all(len(line) <= _MAX_MAP_LINE_LENGTH for line in lines),
        "MAP_FORMAT",
        "MAP input contains an excessive line",
    )

    retained_indexes = [
        index for index, line in enumerate(lines) if line == _MAP_RETAINED_MARKER
    ]
    discarded_indexes = [
        index for index, line in enumerate(lines) if line == _MAP_DISCARDED_MARKER
    ]
    output_indexes = [
        index
        for index, line in enumerate(lines)
        if _MAP_FINAL_OUTPUT_PATTERN.fullmatch(line) is not None
    ]
    _require(
        len(retained_indexes) == 1,
        "MAP_RETAINED_REGION",
        "MAP must contain exactly one retained linker-map marker",
    )
    _require(
        len(discarded_indexes) == 1
        and discarded_indexes[0] < retained_indexes[0],
        "MAP_DISCARDED_REGION",
        "MAP discarded-input region is missing or reordered",
    )
    _require(
        len(output_indexes) == 1
        and output_indexes[0] > retained_indexes[0],
        "MAP_OUTPUT_FORMAT",
        "MAP must contain exactly one later elf32-littlearm OUTPUT record",
    )

    contributions: list[MapContribution] = []
    symbols: list[MapSymbol] = []
    current_output = ""
    pending_input = ""
    pending_line_number = 0
    last_contribution_index = -1
    retained_start = retained_indexes[0] + 1
    retained_end = output_indexes[0]

    for line_index in range(retained_start, retained_end):
        line = lines[line_index]
        line_number = line_index + 1
        if pending_input != "":
            continuation = _MAP_INPUT_CONTINUATION_PATTERN.fullmatch(line)
            _require(
                continuation is not None,
                "MAP_INPUT_SECTION",
                (
                    f"MAP input section at line {pending_line_number} "
                    "lacks its contribution"
                ),
            )
            _require(
                current_output != "",
                "MAP_OUTPUT_SECTION",
                f"MAP contribution at line {line_number} has no output section",
            )
            assert continuation is not None
            contributions.append(
                MapContribution(
                    input_section=pending_input,
                    output_section=current_output,
                    address=_parse_map_u32(
                        continuation.group("address"),
                        f"MAP contribution line {line_number} address",
                    ),
                    size=_parse_map_u32(
                        continuation.group("size"),
                        f"MAP contribution line {line_number} size",
                    ),
                    provider=continuation.group("provider"),
                    line_number=line_number,
                )
            )
            last_contribution_index = len(contributions) - 1
            pending_input = ""
            pending_line_number = 0
            continue

        output_match = _MAP_OUTPUT_PATTERN.fullmatch(line)
        if output_match is not None:
            current_output = output_match.group("section")
            _parse_map_u32(
                output_match.group("address"),
                f"MAP output section line {line_number} address",
            )
            _parse_map_u32(
                output_match.group("size"),
                f"MAP output section line {line_number} size",
            )
            last_contribution_index = -1
            continue

        input_match = _MAP_INPUT_PATTERN.fullmatch(line)
        if input_match is not None:
            input_section = input_match.group("section")
            address_text = input_match.group("address")
            if address_text is None:
                pending_input = input_section
                pending_line_number = line_number
                last_contribution_index = -1
                continue
            _require(
                current_output != "",
                "MAP_OUTPUT_SECTION",
                f"MAP contribution at line {line_number} has no output section",
            )
            provider = input_match.group("provider")
            size_text = input_match.group("size")
            _require(
                provider is not None and size_text is not None,
                "MAP_INPUT_SECTION",
                f"MAP contribution at line {line_number} is incomplete",
            )
            contributions.append(
                MapContribution(
                    input_section=input_section,
                    output_section=current_output,
                    address=_parse_map_u32(
                        address_text,
                        f"MAP contribution line {line_number} address",
                    ),
                    size=_parse_map_u32(
                        size_text,
                        f"MAP contribution line {line_number} size",
                    ),
                    provider=provider,
                    line_number=line_number,
                )
            )
            last_contribution_index = len(contributions) - 1
            continue

        symbol_match = _MAP_SYMBOL_PATTERN.fullmatch(line)
        if symbol_match is not None:
            address = _parse_map_u32(
                symbol_match.group("address"),
                f"MAP symbol line {line_number} address",
            )
            contribution_index = -1
            if last_contribution_index >= 0:
                contribution = contributions[last_contribution_index]
                if (
                    contribution.size > 0
                    and contribution.address <= address
                    and address < contribution.address + contribution.size
                ):
                    contribution_index = last_contribution_index
            symbols.append(
                MapSymbol(
                    name=symbol_match.group("name"),
                    address=address,
                    contribution_index=contribution_index,
                    line_number=line_number,
                )
            )
            continue

        if line.strip() != "":
            last_contribution_index = -1

    _require(
        pending_input == "",
        "MAP_INPUT_SECTION",
        f"MAP input section at line {pending_line_number} lacks its contribution",
    )
    _require(
        bool(contributions),
        "MAP_INPUT_SECTION",
        "MAP retained region contains no input contributions",
    )
    return ParsedGnuLdMap(
        data=data,
        contributions=tuple(contributions),
        symbols=tuple(symbols),
        sha256=hashlib.sha256(data).hexdigest(),
    )


def _is_function(symbol: ElfSymbol) -> bool:
    return symbol.symbol_type in {STT_FUNC, STT_ARM_TFUNC}


def _normal_symbol_value(symbol: ElfSymbol) -> int:
    if _is_function(symbol):
        return symbol.value & ~1
    return symbol.value


def _is_normal_section_index(section_index: int, section_count: int) -> bool:
    return 0 < section_index < section_count


def _validate_nonoverlapping_regions(
    regions: Sequence[tuple[int, int, str]],
) -> None:
    occupied = sorted(
        (start, end, label)
        for start, end, label in regions
        if end > start
    )
    for previous, current in zip(occupied, occupied[1:]):
        _require(
            current[0] >= previous[1],
            "ELF_OVERLAP",
            f"{previous[2]} overlaps {current[2]}",
        )


def parse_arm_elf(data: bytes, role: str) -> ParsedArmElf:
    """Parse one supported ARM ELF object or executable, failing closed."""

    _require(type(data) is bytes, "INVALID_INPUT_TYPE", "ELF input must be bytes")
    _require(
        isinstance(role, str) and role != "" and "\x00" not in role,
        "INVALID_ROLE",
        "ELF role must be a non-empty string",
    )
    _require(
        len(data) >= _ELF_HEADER.size,
        "ELF_TRUNCATED",
        f"{role} is shorter than the ELF32 header",
    )

    ident = data[:16]
    _require(ident[:4] == ELF_MAGIC, "ELF_MAGIC", f"{role} has bad ELF magic")
    _require(
        ident[4] == ELFCLASS32,
        "ELF_CLASS",
        f"{role} is not ELF32",
    )
    _require(
        ident[5] == ELFDATA2LSB,
        "ELF_ENDIANNESS",
        f"{role} is not little-endian ELF",
    )
    _require(
        ident[6] == EV_CURRENT,
        "ELF_IDENT_VERSION",
        f"{role} has an unsupported ELF identification version",
    )
    _require(
        all(value == 0 for value in ident[9:]),
        "ELF_IDENT_PADDING",
        f"{role} has nonzero ELF identification padding",
    )

    (
        _ident,
        file_type,
        machine,
        version,
        entry_point,
        program_header_offset,
        section_header_offset,
        flags,
        header_size,
        program_header_entry_size,
        program_header_count,
        section_header_entry_size,
        section_count,
        section_name_index,
    ) = _ELF_HEADER.unpack_from(data, 0)

    _require(
        file_type in {ET_REL, ET_EXEC},
        "ELF_TYPE",
        f"{role} is neither ET_REL nor ET_EXEC",
    )
    _require(machine == EM_ARM, "ELF_MACHINE", f"{role} is not EM_ARM")
    _require(version == EV_CURRENT, "ELF_VERSION", f"{role} has bad ELF version")
    _require(
        header_size == _ELF_HEADER.size,
        "ELF_HEADER_SIZE",
        f"{role} has an unexpected ELF header size",
    )
    _require(
        section_header_entry_size == _SECTION_HEADER.size,
        "ELF_SECTION_HEADER_SIZE",
        f"{role} has an unexpected section-header size",
    )
    _require(
        0 < section_count <= _MAX_SECTION_COUNT,
        "ELF_SECTION_COUNT",
        f"{role} uses an empty, extended, or excessive section count",
    )
    _require(
        section_name_index not in {SHN_UNDEF, SHN_XINDEX}
        and section_name_index < section_count,
        "ELF_SECTION_INDEX",
        f"{role} has an invalid section-name table index",
    )
    section_table_span = _checked_span(
        section_header_offset,
        section_count * _SECTION_HEADER.size,
        len(data),
        code="ELF_BOUNDS",
        context=f"{role} section-header table",
    )

    if program_header_count == 0:
        _require(
            program_header_offset == 0,
            "ELF_PROGRAM_HEADER",
            f"{role} has a program-header offset without entries",
        )
        program_table_span = (0, 0)
    else:
        _require(
            program_header_entry_size == _PROGRAM_HEADER.size,
            "ELF_PROGRAM_HEADER_SIZE",
            f"{role} has an unexpected program-header size",
        )
        program_table_span = _checked_span(
            program_header_offset,
            program_header_count * _PROGRAM_HEADER.size,
            len(data),
            code="ELF_BOUNDS",
            context=f"{role} program-header table",
        )

    if file_type == ET_REL:
        _require(
            program_header_count == 0 and entry_point == 0,
            "ELF_RELOCATABLE_HEADER",
            f"{role} ET_REL unexpectedly has program headers or an entry point",
        )
    else:
        _require(
            program_header_count > 0,
            "ELF_EXECUTABLE_HEADER",
            f"{role} ET_EXEC has no program headers",
        )

    raw_section_headers = tuple(
        _SECTION_HEADER.unpack_from(
            data,
            section_header_offset + index * _SECTION_HEADER.size,
        )
        for index in range(section_count)
    )
    _require(
        all(value == 0 for value in raw_section_headers[0]),
        "ELF_NULL_SECTION",
        f"{role} section zero is not the null section",
    )

    raw_name_section = raw_section_headers[section_name_index]
    _require(
        raw_name_section[1] == SHT_STRTAB,
        "ELF_SECTION_NAME_TABLE",
        f"{role} section-name table is not SHT_STRTAB",
    )
    name_start, name_end = _checked_span(
        raw_name_section[4],
        raw_name_section[5],
        len(data),
        code="ELF_BOUNDS",
        context=f"{role} section-name table",
    )
    section_name_table = data[name_start:name_end]
    _require(
        section_name_table.startswith(b"\x00")
        and section_name_table.endswith(b"\x00"),
        "ELF_STRING_TABLE",
        f"{role} section-name table is not NUL bounded",
    )

    sections: list[ElfSection] = []
    regions: list[tuple[int, int, str]] = [
        (0, _ELF_HEADER.size, f"{role} ELF header"),
        (
            section_table_span[0],
            section_table_span[1],
            f"{role} section-header table",
        ),
    ]
    if program_header_count > 0:
        regions.append(
            (
                program_table_span[0],
                program_table_span[1],
                f"{role} program-header table",
            )
        )

    for index, raw in enumerate(raw_section_headers):
        (
            name_offset,
            section_type,
            section_flags,
            address,
            offset,
            size,
            link,
            info,
            alignment,
            entry_size,
        ) = raw
        name = _read_c_string(
            section_name_table,
            name_offset,
            f"{role} section[{index}] name",
        )
        _require(
            alignment in {0, 1} or _is_power_of_two(alignment),
            "ELF_SECTION_ALIGNMENT",
            f"{role} section {name!r} has invalid alignment",
        )
        _require_u32_extent(address, size, f"{role} section {name!r}")
        _require(
            alignment in {0, 1}
            or (section_flags & SHF_ALLOC) == 0
            or address % alignment == 0,
            "ELF_SECTION_ALIGNMENT",
            f"{role} allocated section {name!r} has a misaligned address",
        )
        _require(
            (section_flags & SHF_COMPRESSED) == 0,
            "ELF_COMPRESSED_SECTION",
            f"{role} section {name!r} is compressed",
        )
        _require(
            section_type != SHT_SYMTAB_SHNDX
            and not name.startswith(".gnu.linkonce."),
            "ELF_COMDAT",
            f"{role} section {name!r} uses unsupported COMDAT semantics",
        )
        _require(
            not name.startswith(".gnu.lto_")
            and not name.startswith(".gnu.debuglto_")
            and not name.startswith(".llvm.")
            and name not in {".llvmbc", ".llvmcmd"},
            "ELF_LTO",
            f"{role} section {name!r} contains LTO metadata",
        )
        if section_type == SHT_NOBITS:
            _require(
                offset <= len(data),
                "ELF_BOUNDS",
                f"{role} NOBITS section {name!r} has an invalid offset",
            )
        elif index != 0:
            start, end = _checked_span(
                offset,
                size,
                len(data),
                code="ELF_BOUNDS",
                context=f"{role} section {name!r}",
            )
            regions.append((start, end, f"{role} section {name!r}"))
        sections.append(
            ElfSection(
                index=index,
                name=name,
                section_type=section_type,
                flags=section_flags,
                address=address,
                offset=offset,
                size=size,
                link=link,
                info=info,
                alignment=alignment,
                entry_size=entry_size,
            )
        )

    _validate_nonoverlapping_regions(regions)
    section_tuple = tuple(sections)

    debug_group_signature_indexes: list[int] = []
    grouped_member_indexes: set[int] = set()
    group_sections = tuple(
        section
        for section in section_tuple
        if section.section_type == SHT_GROUP
    )
    for group in group_sections:
        _require(
            group.name == ".group"
            and group.flags == 0
            and group.alignment == 4
            and group.entry_size == 4
            and group.size >= 8
            and group.size % 4 == 0,
            "ELF_COMDAT",
            f"{role} contains a malformed section group",
        )
        words = struct.unpack_from(
            f"<{group.size // 4}I",
            data,
            group.offset,
        )
        _require(
            words[0] == GRP_COMDAT,
            "ELF_COMDAT",
            f"{role} section group has unsupported flags",
        )
        members = words[1:]
        _require(
            len(members) == len(set(members)),
            "ELF_COMDAT",
            f"{role} section group repeats a member",
        )
        current_members = set(members)
        _require(
            not (current_members & grouped_member_indexes),
            "ELF_COMDAT",
            f"{role} section belongs to multiple groups",
        )
        grouped_member_indexes.update(current_members)
        for member_index in members:
            _require(
                0 < member_index < len(section_tuple),
                "ELF_SECTION_INDEX",
                f"{role} section group has an invalid member index",
            )
            member = section_tuple[member_index]
            is_debug_data = (
                member.name.startswith(".debug_")
                and member.section_type == SHT_PROGBITS
            )
            is_debug_relocation = (
                (
                    member.name.startswith(".rel.debug_")
                    and member.section_type == SHT_REL
                )
                or (
                    member.name.startswith(".rela.debug_")
                    and member.section_type == SHT_RELA
                )
            )
            _require(
                member.section_type != SHT_GROUP
                and (member.flags & (SHF_ALLOC | SHF_EXECINSTR)) == 0
                and (member.flags & SHF_GROUP) != 0
                and (is_debug_data or is_debug_relocation),
                "ELF_COMDAT",
                f"{role} group member {member.name!r} is not a "
                "non-ALLOC debug section",
            )
            if is_debug_relocation:
                _require(
                    member.info in current_members
                    and 0 < member.info < len(section_tuple)
                    and section_tuple[member.info].name.startswith(".debug_")
                    and section_tuple[member.info].section_type
                    == SHT_PROGBITS,
                    "ELF_COMDAT",
                    f"{role} debug group relocation does not target a "
                    "member debug section",
                )
        debug_group_signature_indexes.append(group.info)

    for section in section_tuple[1:]:
        _require(
            (section.flags & SHF_GROUP) == 0
            or section.index in grouped_member_indexes,
            "ELF_COMDAT",
            f"{role} section {section.name!r} has unowned group semantics",
        )

    program_headers: list[ElfProgramHeader] = []
    for index in range(program_header_count):
        raw = _PROGRAM_HEADER.unpack_from(
            data,
            program_header_offset + index * _PROGRAM_HEADER.size,
        )
        (
            header_type,
            offset,
            virtual_address,
            physical_address,
            file_size,
            memory_size,
            header_flags,
            alignment,
        ) = raw
        _require(
            file_size <= memory_size,
            "ELF_PROGRAM_HEADER",
            f"{role} program header {index} has filesz greater than memsz",
        )
        _require_u32_extent(
            virtual_address,
            memory_size,
            f"{role} program header {index}",
        )
        _checked_span(
            offset,
            file_size,
            len(data),
            code="ELF_BOUNDS",
            context=f"{role} program header {index}",
        )
        _require(
            alignment in {0, 1} or _is_power_of_two(alignment),
            "ELF_PROGRAM_ALIGNMENT",
            f"{role} program header {index} has invalid alignment",
        )
        _require(
            alignment in {0, 1}
            or virtual_address % alignment == offset % alignment,
            "ELF_PROGRAM_ALIGNMENT",
            f"{role} program header {index} violates address alignment",
        )
        program_headers.append(
            ElfProgramHeader(
                index=index,
                header_type=header_type,
                offset=offset,
                virtual_address=virtual_address,
                physical_address=physical_address,
                file_size=file_size,
                memory_size=memory_size,
                flags=header_flags,
                alignment=alignment,
            )
        )

    program_header_tuple = tuple(program_headers)
    if file_type == ET_EXEC:
        load_headers = tuple(
            header
            for header in program_header_tuple
            if header.header_type == PT_LOAD
        )
        _require(
            bool(load_headers),
            "ELF_LOAD_SEGMENT",
            f"{role} ET_EXEC has no PT_LOAD segment",
        )
        allocated_regions = sorted(
            (
                section.address,
                section.address + section.size,
                section.name,
            )
            for section in section_tuple[1:]
            if (section.flags & SHF_ALLOC) != 0 and section.size > 0
        )
        for previous, current in zip(
            allocated_regions,
            allocated_regions[1:],
        ):
            _require(
                current[0] >= previous[1],
                "ELF_ADDRESS_OVERLAP",
                f"{role} allocated sections {previous[2]!r} and "
                f"{current[2]!r} overlap in memory",
            )
        for section in section_tuple[1:]:
            if (section.flags & SHF_ALLOC) == 0 or section.size == 0:
                continue
            section_memory_end = section.address + section.size
            compatible_loads: list[ElfProgramHeader] = []
            for header in load_headers:
                memory_covered = (
                    header.virtual_address <= section.address
                    and section_memory_end
                    <= header.virtual_address + header.memory_size
                )
                if section.section_type == SHT_NOBITS:
                    file_covered = True
                else:
                    file_covered = (
                        header.offset <= section.offset
                        and section.offset + section.size
                        <= header.offset + header.file_size
                        and section.address - header.virtual_address
                        == section.offset - header.offset
                    )
                execute_covered = (
                    (section.flags & SHF_EXECINSTR) == 0
                    or (header.flags & PF_X) != 0
                )
                if memory_covered and file_covered and execute_covered:
                    compatible_loads.append(header)
            _require(
                len(compatible_loads) == 1,
                "ELF_LOAD_SEGMENT",
                f"{role} allocated section {section.name!r} is not covered "
                "by exactly one compatible PT_LOAD segment",
            )

    symbol_table_indexes = [
        section.index
        for section in section_tuple
        if section.section_type == SHT_SYMTAB
    ]
    _require(
        len(symbol_table_indexes) == 1,
        "ELF_SYMBOL_TABLE",
        f"{role} must contain exactly one SHT_SYMTAB",
    )
    _require(
        not any(section.section_type == SHT_DYNSYM for section in section_tuple),
        "ELF_SYMBOL_TABLE",
        f"{role} contains an unsupported dynamic symbol table",
    )
    symbol_table_index = symbol_table_indexes[0]
    symbol_table_section = section_tuple[symbol_table_index]
    for group in group_sections:
        _require(
            group.link == symbol_table_index,
            "ELF_COMDAT",
            f"{role} section group does not reference the unique symbol table",
        )
    _require(
        symbol_table_section.entry_size == _SYMBOL.size
        and symbol_table_section.size % _SYMBOL.size == 0,
        "ELF_SYMBOL_TABLE",
        f"{role} symbol table has an invalid entry size",
    )
    _require(
        0 < symbol_table_section.link < len(section_tuple)
        and section_tuple[symbol_table_section.link].section_type == SHT_STRTAB,
        "ELF_SYMBOL_TABLE",
        f"{role} symbol table has an invalid string-table link",
    )
    symbol_count = symbol_table_section.size // _SYMBOL.size
    _require(
        symbol_count > 0
        and 0 < symbol_table_section.info <= symbol_count,
        "ELF_SYMBOL_TABLE",
        f"{role} symbol table has invalid local-symbol metadata",
    )
    symbol_name_section = section_tuple[symbol_table_section.link]
    symbol_names = data[
        symbol_name_section.offset : symbol_name_section.offset
        + symbol_name_section.size
    ]
    _require(
        symbol_names.startswith(b"\x00") and symbol_names.endswith(b"\x00"),
        "ELF_STRING_TABLE",
        f"{role} symbol-name table is not NUL bounded",
    )

    symbols: list[ElfSymbol] = []
    for index in range(symbol_count):
        raw = _SYMBOL.unpack_from(
            data,
            symbol_table_section.offset + index * _SYMBOL.size,
        )
        name_offset, value, size, info, other, section_index = raw
        name = _read_c_string(
            symbol_names,
            name_offset,
            f"{role} symbol[{index}] name",
        )
        binding = info >> 4
        symbol_type = info & 0xF
        visibility = other & 0x3
        _require(
            binding in BINDING_NAMES,
            "ELF_SYMBOL_BINDING",
            f"{role} symbol {name!r} has unsupported binding {binding}",
        )
        _require(
            symbol_type in TYPE_NAMES,
            "ELF_SYMBOL_TYPE",
            f"{role} symbol {name!r} has unsupported type {symbol_type}",
        )
        if index < symbol_table_section.info:
            _require(
                binding == STB_LOCAL,
                "ELF_SYMBOL_ORDER",
                f"{role} symbol {name!r} is nonlocal before sh_info",
            )
        else:
            _require(
                binding != STB_LOCAL,
                "ELF_SYMBOL_ORDER",
                f"{role} symbol {name!r} is local after sh_info",
            )
        _require(
            section_index != SHN_XINDEX,
            "ELF_SECTION_INDEX",
            f"{role} symbol {name!r} uses an extended section index",
        )
        _require(
            section_index < len(section_tuple)
            or section_index in {SHN_ABS, SHN_COMMON},
            "ELF_SECTION_INDEX",
            f"{role} symbol {name!r} has an invalid section index",
        )
        _require(
            section_index != SHN_COMMON and symbol_type != STT_COMMON,
            "ELF_COMMON_SYMBOL",
            f"{role} symbol {name!r} uses unresolved COMMON storage",
        )
        if section_index == SHN_UNDEF:
            _require(
                value == 0 and size == 0,
                "ELF_UNDEFINED_SYMBOL",
                f"{role} undefined symbol {name!r} carries value or size",
            )
        elif _is_normal_section_index(section_index, len(section_tuple)):
            target_section = section_tuple[section_index]
            normalized_value = value & ~1 if symbol_type in {
                STT_FUNC,
                STT_ARM_TFUNC,
            } else value
            if file_type == ET_REL:
                relative_value = normalized_value
            else:
                _require(
                    normalized_value >= target_section.address,
                    "ELF_SYMBOL_RANGE",
                    f"{role} symbol {name!r} precedes its section address",
                )
                relative_value = normalized_value - target_section.address
            if file_type == ET_REL or size > 0:
                _require(
                    relative_value <= target_section.size
                    and relative_value + size <= target_section.size,
                    "ELF_SYMBOL_RANGE",
                    f"{role} symbol {name!r} exceeds section "
                    f"{target_section.name!r}",
                )
        symbols.append(
            ElfSymbol(
                index=index,
                name=name,
                value=value,
                size=size,
                binding=binding,
                symbol_type=symbol_type,
                visibility=visibility,
                section_index=section_index,
            )
        )

    _require(
        all(
            value == 0
            for value in _SYMBOL.unpack_from(
                data,
                symbol_table_section.offset,
            )
        ),
        "ELF_NULL_SYMBOL",
        f"{role} symbol zero is not the null symbol",
    )
    symbol_tuple = tuple(symbols)

    _require(
        len(debug_group_signature_indexes)
        == len(set(debug_group_signature_indexes)),
        "ELF_COMDAT",
        f"{role} section groups repeat a signature symbol",
    )
    group_signature_names: set[str] = set()
    for group, signature_index in zip(
        group_sections,
        debug_group_signature_indexes,
    ):
        _require(
            0 < signature_index < len(symbol_tuple),
            "ELF_SYMBOL_INDEX",
            f"{role} section group has an invalid signature index",
        )
        signature = symbol_tuple[signature_index]
        _require(
            signature.name != ""
            and signature.binding == STB_LOCAL
            and signature.symbol_type == STT_NOTYPE
            and signature.visibility == STV_DEFAULT
            and signature.section_index == group.index
            and signature.value == 0
            and signature.size == 0,
            "ELF_COMDAT",
            f"{role} section group has an invalid signature symbol",
        )
        _require(
            signature.name not in group_signature_names
            and sum(
                candidate.name == signature.name
                for candidate in symbol_tuple
            )
            == 1,
            "ELF_COMDAT",
            f"{role} section group signature name is not unique",
        )
        group_signature_names.add(signature.name)

    relocation_target_sections: set[int] = set()
    relocations: list[ElfRelocation] = []
    for relocation_section in section_tuple:
        if relocation_section.section_type not in {SHT_REL, SHT_RELA}:
            continue
        expected_entry_size = (
            _REL.size
            if relocation_section.section_type == SHT_REL
            else _RELA.size
        )
        _require(
            relocation_section.entry_size == expected_entry_size
            and relocation_section.size % expected_entry_size == 0,
            "ELF_RELOCATION",
            f"{role} relocation section {relocation_section.name!r} "
            "has invalid entry metadata",
        )
        _require(
            relocation_section.link == symbol_table_index,
            "ELF_RELOCATION",
            f"{role} relocation section {relocation_section.name!r} "
            "does not reference the unique symbol table",
        )
        target_index = relocation_section.info
        _require(
            0 < target_index < len(section_tuple),
            "ELF_SECTION_INDEX",
            f"{role} relocation section {relocation_section.name!r} "
            "has an invalid target section",
        )
        _require(
            target_index not in relocation_target_sections,
            "ELF_RELOCATION_AMBIGUOUS",
            f"{role} has multiple relocation sections for "
            f"{section_tuple[target_index].name!r}",
        )
        relocation_target_sections.add(target_index)
        target_section = section_tuple[target_index]
        _require(
            target_section.section_type
            not in {SHT_NULL, SHT_SYMTAB, SHT_STRTAB, SHT_REL, SHT_RELA},
            "ELF_RELOCATION",
            f"{role} relocation section targets metadata",
        )
        count = relocation_section.size // expected_entry_size
        for entry_index in range(count):
            entry_offset = (
                relocation_section.offset + entry_index * expected_entry_size
            )
            if relocation_section.section_type == SHT_REL:
                offset, info = _REL.unpack_from(data, entry_offset)
                addend = None
            else:
                offset, info, addend = _RELA.unpack_from(data, entry_offset)
            symbol_index = info >> 8
            relocation_type = info & 0xFF
            _require(
                symbol_index < len(symbol_tuple),
                "ELF_SYMBOL_INDEX",
                f"{role} relocation references an invalid symbol index",
            )
            if file_type == ET_REL:
                relative_offset = offset
            else:
                _require(
                    offset >= target_section.address,
                    "ELF_RELOCATION_RANGE",
                    f"{role} relocation precedes its target section",
                )
                relative_offset = offset - target_section.address
            _require(
                relative_offset < target_section.size,
                "ELF_RELOCATION_RANGE",
                f"{role} relocation is outside its target section",
            )
            if relocation_type in RELOCATION_NAMES:
                _require(
                    relative_offset + 4 <= target_section.size,
                    "ELF_RELOCATION_RANGE",
                    f"{role} 32-bit relocation exceeds its target section",
                )
            relocations.append(
                ElfRelocation(
                    relocation_section_index=relocation_section.index,
                    target_section_index=target_index,
                    offset=offset,
                    relocation_type=relocation_type,
                    symbol_index=symbol_index,
                    addend=addend,
                    entry_file_offset=entry_offset,
                )
            )

    return ParsedArmElf(
        role=role,
        data=data,
        file_type=file_type,
        entry_point=entry_point,
        flags=flags,
        program_headers=program_header_tuple,
        sections=section_tuple,
        symbols=symbol_tuple,
        relocations=tuple(relocations),
        symbol_table_section_index=symbol_table_index,
        sha256=hashlib.sha256(data).hexdigest(),
    )


def _validate_symbol_name(value: object, field: str) -> str:
    _require(
        isinstance(value, str)
        and _SYMBOL_NAME_PATTERN.fullmatch(value) is not None,
        "DESCRIPTOR_SCHEMA",
        f"{field} is not a supported ELF symbol name",
    )
    return value


def _validate_logical_path(value: object, field: str) -> str:
    _require(
        isinstance(value, str)
        and value != ""
        and "\\" not in value
        and "\x00" not in value
        and ":" not in value
        and all(
            ord(character) >= 0x20 and ord(character) != 0x7F
            for character in value
        ),
        "DESCRIPTOR_SCHEMA",
        f"{field} is not a normalized relative POSIX path",
    )
    path = PurePosixPath(value)
    _require(
        not path.is_absolute()
        and bool(path.parts)
        and path.as_posix() == value
        and all(part not in {"", ".", ".."} for part in path.parts),
        "DESCRIPTOR_SCHEMA",
        f"{field} is not a normalized relative POSIX path",
    )
    return value


def _validate_object_logical_path(value: object, field: str) -> str:
    path = _validate_logical_path(value, field)
    relative = path.removeprefix("$BUILD/")
    _require(
        path.startswith("$BUILD/")
        and relative != ""
        and PurePosixPath(relative).suffix.lower() in {".o", ".obj"},
        "DESCRIPTOR_SCHEMA",
        f"{field} is not a canonical $BUILD object path",
    )
    return path


def _validate_descriptor(descriptor: Mapping[str, object]) -> dict[str, object]:
    _require(
        isinstance(descriptor, Mapping),
        "DESCRIPTOR_SCHEMA",
        "descriptor must be a mapping",
    )
    keys = frozenset(descriptor.keys())
    _require(
        all(isinstance(key, str) for key in keys),
        "DESCRIPTOR_SCHEMA",
        "descriptor keys must be strings",
    )
    kind = descriptor.get("activation_kind")
    _require(
        kind in ACTIVATION_KINDS,
        "DESCRIPTOR_SCHEMA",
        "activation_kind is unsupported",
    )
    allowed = _DESCRIPTOR_COMMON_FIELDS
    if kind == "VECTOR_SLOT":
        allowed = allowed | _VECTOR_OPTIONAL_FIELDS
    missing = _DESCRIPTOR_COMMON_FIELDS - keys
    extra = keys - allowed
    _require(
        not missing and not extra,
        "DESCRIPTOR_SCHEMA",
        f"descriptor fields differ from the exact schema: "
        f"missing={sorted(missing)!r}, extra={sorted(extra)!r}",
    )
    result: dict[str, object] = {
        "activation_kind": kind,
        "entry_symbol": _validate_symbol_name(
            descriptor["entry_symbol"],
            "entry_symbol",
        ),
        "entry_source_path": _validate_logical_path(
            descriptor["entry_source_path"],
            "entry_source_path",
        ),
        "entry_object_logical_path": _validate_object_logical_path(
            descriptor["entry_object_logical_path"],
            "entry_object_logical_path",
        ),
        "activation_source_path": _validate_logical_path(
            descriptor["activation_source_path"],
            "activation_source_path",
        ),
        "activation_object_logical_path": _validate_object_logical_path(
            descriptor["activation_object_logical_path"],
            "activation_object_logical_path",
        ),
        "activation_owner_symbol": _validate_symbol_name(
            descriptor["activation_owner_symbol"],
            "activation_owner_symbol",
        ),
    }
    _require(
        result["entry_symbol"] != result["activation_owner_symbol"],
        "DESCRIPTOR_SCHEMA",
        "entry_symbol and activation_owner_symbol must differ",
    )
    ordinal = descriptor["activation_ordinal"]
    _require(
        isinstance(ordinal, int)
        and not isinstance(ordinal, bool)
        and 0 <= ordinal <= 0x3FFFFFFF,
        "DESCRIPTOR_SCHEMA",
        "activation_ordinal must be a bounded nonnegative integer",
    )
    _require(
        kind == "VECTOR_SLOT" or ordinal == 0,
        "DESCRIPTOR_SCHEMA",
        "non-vector activation_ordinal must be zero",
    )
    result["activation_ordinal"] = ordinal
    if kind == "VECTOR_SLOT":
        vector_section = descriptor.get("vector_section", ".isr_vector")
        _require(
            isinstance(vector_section, str)
            and re.fullmatch(r"\.[A-Za-z0-9_.$-]+", vector_section)
            is not None,
            "DESCRIPTOR_SCHEMA",
            "vector_section is invalid",
        )
        result["vector_section"] = vector_section
    return result


def _named_symbols(parsed: ParsedArmElf, name: str) -> tuple[ElfSymbol, ...]:
    return tuple(symbol for symbol in parsed.symbols if symbol.name == name)


def _symbol_section(parsed: ParsedArmElf, symbol: ElfSymbol) -> ElfSection:
    _require(
        _is_normal_section_index(symbol.section_index, len(parsed.sections)),
        "SYMBOL_SECTION",
        f"{parsed.role} symbol {symbol.name!r} is not defined in a normal section",
    )
    return parsed.sections[symbol.section_index]


def _require_executable_function(
    parsed: ParsedArmElf,
    symbol: ElfSymbol,
    *,
    code: str,
) -> ElfSection:
    _require(
        _is_function(symbol) and symbol.size > 0,
        code,
        f"{parsed.role} symbol {symbol.name!r} is not a sized function",
    )
    section = _symbol_section(parsed, symbol)
    _require(
        section.section_type == SHT_PROGBITS
        and (section.flags & SHF_EXECINSTR) != 0,
        code,
        f"{parsed.role} symbol {symbol.name!r} is not in executable PROGBITS",
    )
    _require(
        section.name != ""
        and sum(
            candidate.name == section.name for candidate in parsed.sections
        )
        == 1,
        code,
        f"{parsed.role} function section {section.name!r} is not unique",
    )
    return section


def _require_no_function_alias(
    parsed: ParsedArmElf,
    symbol: ElfSymbol,
    *,
    code: str,
) -> None:
    aliases = tuple(
        candidate.name
        for candidate in parsed.symbols
        if candidate.index != symbol.index
        and candidate.name != ""
        and candidate.is_defined
        and _is_function(candidate)
        and candidate.section_index == symbol.section_index
        and _normal_symbol_value(candidate) == _normal_symbol_value(symbol)
    )
    _require(
        not aliases,
        code,
        f"{parsed.role} symbol {symbol.name!r} aliases {sorted(aliases)!r}",
    )


def _select_entry_symbol(parsed: ParsedArmElf, name: str) -> ElfSymbol:
    matches = _named_symbols(parsed, name)
    _require(
        len(matches) == 1,
        "ENTRY_SYMBOL_DUPLICATE",
        f"{parsed.role} must contain exactly one symbol named {name!r}",
    )
    symbol = matches[0]
    _require(
        symbol.binding == STB_GLOBAL
        and symbol.visibility == STV_DEFAULT
        and symbol.is_defined,
        "ENTRY_SYMBOL_DEFINITION",
        f"{parsed.role} entry {name!r} is not a default-visible strong definition",
    )
    _require_executable_function(parsed, symbol, code="ENTRY_SYMBOL_DEFINITION")
    _require_no_function_alias(parsed, symbol, code="ENTRY_SYMBOL_ALIAS")
    return symbol


def _select_linked_symbol(parsed: ParsedArmElf, name: str) -> ElfSymbol:
    matches = _named_symbols(parsed, name)
    _require(
        len(matches) == 1,
        "LINKED_SYMBOL_DUPLICATE",
        f"{parsed.role} must resolve exactly one symbol named {name!r}",
    )
    symbol = matches[0]
    _require(
        symbol.binding == STB_GLOBAL
        and symbol.visibility == STV_DEFAULT
        and symbol.is_defined,
        "LINKED_SYMBOL_DEFINITION",
        f"{parsed.role} does not resolve {name!r} to one strong definition",
    )
    _require_executable_function(parsed, symbol, code="LINKED_SYMBOL_DEFINITION")
    _require_no_function_alias(parsed, symbol, code="LINKED_SYMBOL_ALIAS")
    return symbol


def _select_owner_function(parsed: ParsedArmElf, name: str) -> ElfSymbol:
    matches = _named_symbols(parsed, name)
    _require(
        len(matches) == 1,
        "ACTIVATION_OWNER_DUPLICATE",
        f"{parsed.role} must contain exactly one owner symbol {name!r}",
    )
    symbol = matches[0]
    _require(
        symbol.is_defined
        and symbol.binding in {STB_LOCAL, STB_GLOBAL}
        and symbol.visibility == STV_DEFAULT,
        "ACTIVATION_OWNER",
        f"{parsed.role} owner {name!r} is not a concrete definition",
    )
    _require_executable_function(parsed, symbol, code="ACTIVATION_OWNER")
    _require_no_function_alias(parsed, symbol, code="ACTIVATION_OWNER_ALIAS")
    return symbol


def _select_vector_owner(
    parsed: ParsedArmElf,
    name: str,
    vector_section_name: str,
) -> tuple[ElfSymbol, ElfSection]:
    matches = _named_symbols(parsed, name)
    _require(
        len(matches) == 1,
        "ACTIVATION_OWNER_DUPLICATE",
        f"{parsed.role} must contain exactly one vector owner {name!r}",
    )
    symbol = matches[0]
    _require(
        symbol.is_defined
        and symbol.binding == STB_GLOBAL
        and symbol.visibility == STV_DEFAULT
        and symbol.symbol_type in {STT_OBJECT, STT_NOTYPE},
        "ACTIVATION_OWNER",
        f"{parsed.role} vector owner {name!r} is not a strong object",
    )
    section = _symbol_section(parsed, symbol)
    _require(
        section.name == vector_section_name
        and section.section_type == SHT_PROGBITS
        and (section.flags & SHF_ALLOC) != 0
        and _normal_symbol_value(symbol) == 0,
        "ACTIVATION_OWNER",
        f"{parsed.role} vector owner does not start the approved vector section",
    )
    _require(
        symbol.size > 0 and symbol.size == section.size,
        "ACTIVATION_OWNER",
        f"{parsed.role} vector owner does not cover the complete vector section",
    )
    aliases = tuple(
        candidate.name
        for candidate in parsed.symbols
        if candidate.index != symbol.index
        and candidate.name != ""
        and candidate.is_defined
        and candidate.binding != STB_LOCAL
        and candidate.section_index == symbol.section_index
        and _normal_symbol_value(candidate) == 0
        and candidate.symbol_type in {STT_OBJECT, STT_NOTYPE}
    )
    _require(
        not aliases,
        "ACTIVATION_OWNER_ALIAS",
        f"{parsed.role} vector owner aliases {sorted(aliases)!r}",
    )
    return symbol, section


def _select_activation_target(
    activation: ParsedArmElf,
    name: str,
    *,
    allow_same_strong: bool,
    allow_weak_alias: bool,
) -> ElfSymbol:
    matches = _named_symbols(activation, name)
    _require(
        len(matches) == 1,
        "ACTIVATION_TARGET_DUPLICATE",
        f"{activation.role} must contain exactly one target symbol {name!r}",
    )
    symbol = matches[0]
    _require(
        symbol.symbol_type in {STT_NOTYPE, STT_FUNC, STT_ARM_TFUNC},
        "ACTIVATION_TARGET",
        f"{activation.role} target {name!r} has an unsupported type",
    )
    if symbol.is_defined:
        _require(
            (allow_same_strong and symbol.binding == STB_GLOBAL)
            or symbol.binding == STB_WEAK,
            "ACTIVATION_TARGET",
            f"{activation.role} target {name!r} is an unexpected strong definition",
        )
        _require_executable_function(
            activation,
            symbol,
            code="ACTIVATION_TARGET",
        )
        if not allow_weak_alias:
            _require_no_function_alias(
                activation,
                symbol,
                code="ACTIVATION_TARGET_ALIAS",
            )
    else:
        _require(
            symbol.binding in {STB_GLOBAL, STB_WEAK},
            "ACTIVATION_TARGET",
            f"{activation.role} target {name!r} is not externally resolvable",
        )
    return symbol


def _symbol_relative_extent(
    parsed: ParsedArmElf,
    symbol: ElfSymbol,
) -> tuple[int, int]:
    section = _symbol_section(parsed, symbol)
    value = _normal_symbol_value(symbol)
    if parsed.file_type == ET_EXEC:
        value -= section.address
    return value, value + symbol.size


def _select_linked_owner(
    parsed: ParsedArmElf,
    object_owner: ElfSymbol,
) -> ElfSymbol:
    matches = _named_symbols(parsed, object_owner.name)
    _require(
        bool(matches),
        "FINAL_OWNER_MISSING",
        f"{parsed.role} does not define owner {object_owner.name!r}",
    )
    _require(
        len(matches) == 1,
        "FINAL_OWNER_DUPLICATE",
        f"{parsed.role} must contain exactly one owner {object_owner.name!r}",
    )
    owner = matches[0]
    _require(
        owner.is_defined
        and owner.binding == object_owner.binding
        and owner.symbol_type == object_owner.symbol_type
        and owner.visibility == object_owner.visibility
        and owner.size == object_owner.size,
        "FINAL_OWNER_DEFINITION",
        f"{parsed.role} owner {object_owner.name!r} differs from its object definition",
    )
    if _is_function(object_owner):
        _require_executable_function(parsed, owner, code="FINAL_OWNER_DEFINITION")
        _require_no_function_alias(parsed, owner, code="FINAL_OWNER_ALIAS")
    else:
        section = _symbol_section(parsed, owner)
        _require(
            object_owner.symbol_type == STT_OBJECT
            and owner.size > 0
            and section.section_type in {SHT_PROGBITS, SHT_NOBITS}
            and (section.flags & SHF_ALLOC) != 0,
            "FINAL_OWNER_DEFINITION",
            f"{parsed.role} owner {object_owner.name!r} is not allocated data",
        )
    return owner


def _final_section_bytes_at(
    parsed: ParsedArmElf,
    section: ElfSection,
    address: int,
    size: int,
    context: str,
) -> bytes:
    _require(
        section.section_type == SHT_PROGBITS
        and (section.flags & SHF_ALLOC) != 0
        and section.address <= address
        and address + size <= section.address + section.size,
        "MAP_ELF_RANGE",
        f"{context} is outside its final ELF output section",
    )
    relative = address - section.address
    return parsed.data[
        section.offset + relative : section.offset + relative + size
    ]


def _object_relocation_mask(
    parsed: ParsedArmElf,
    section: ElfSection,
) -> frozenset[int]:
    masked: set[int] = set()
    for relocation in parsed.relocations:
        if relocation.target_section_index != section.index:
            continue
        relative = relocation.offset
        if parsed.file_type == ET_EXEC:
            relative -= section.address
        _require(
            0 <= relative < section.size,
            "PROVIDER_RELOCATION_RANGE",
            f"{parsed.role} relocation is outside provider section {section.name!r}",
        )
        for byte_index in range(relative, min(relative + 4, section.size)):
            masked.add(byte_index)
    return frozenset(masked)


def _compare_provider_section_bytes(
    object_elf: ParsedArmElf,
    object_section: ElfSection,
    final_elf: ParsedArmElf,
    final_section: ElfSection,
    contribution: MapContribution,
    context: str,
) -> int:
    _require(
        object_section.section_type == SHT_PROGBITS
        and contribution.size == object_section.size,
        "MAP_PROVIDER_SIZE",
        f"{context} MAP contribution size differs from the object section",
    )
    object_bytes = _section_bytes(object_elf, object_section)
    final_bytes = _final_section_bytes_at(
        final_elf,
        final_section,
        contribution.address,
        contribution.size,
        context,
    )
    masked = _object_relocation_mask(object_elf, object_section)
    compared = 0
    for byte_index, (object_byte, final_byte) in enumerate(
        zip(object_bytes, final_bytes, strict=True)
    ):
        if byte_index in masked:
            continue
        _require(
            object_byte == final_byte,
            "PROVIDER_BYTES_MISMATCH",
            f"{context} differs at non-relocated byte {byte_index}",
        )
        compared += 1
    return compared


def _bind_map_provider(
    linker_map: ParsedGnuLdMap,
    object_elf: ParsedArmElf,
    object_symbol: ElfSymbol,
    final_elf: ParsedArmElf,
    final_symbol: ElfSymbol,
    expected_object_path: str,
    context: str,
) -> ProviderBinding:
    object_section = _symbol_section(object_elf, object_symbol)
    final_section = _symbol_section(final_elf, final_symbol)
    object_value = _normal_symbol_value(object_symbol)
    final_value = _normal_symbol_value(final_symbol)
    _require(
        final_value >= object_value,
        "MAP_ELF_ADDRESS",
        f"{context} final address precedes its object-section offset",
    )
    contribution_address = final_value - object_value
    candidates = tuple(
        contribution
        for contribution in linker_map.contributions
        if contribution.input_section == object_section.name
        and contribution.output_section == final_section.name
        and contribution.address == contribution_address
        and contribution.size == object_section.size
    )
    _require(
        bool(candidates),
        "MAP_PROVIDER_MISSING",
        f"{context} has no exact retained MAP provider",
    )
    _require(
        len(candidates) == 1,
        "MAP_PROVIDER_AMBIGUOUS",
        f"{context} has multiple exact retained MAP providers",
    )
    contribution = candidates[0]
    _require(
        contribution.address + contribution.size <= _UINT32_SPACE
        and contribution.address <= final_value
        and final_value + final_symbol.size
        <= contribution.address + contribution.size,
        "MAP_ELF_RANGE",
        f"{context} final symbol is outside its MAP contribution",
    )
    provider_path = _normalize_map_object_path(
        contribution.provider,
        f"{context} provider at MAP line {contribution.line_number}",
    )
    _require(
        provider_path == expected_object_path,
        "MAP_PROVIDER_OBJECT",
        f"{context} provider {provider_path!r} differs from {expected_object_path!r}",
    )
    if final_symbol.binding != STB_LOCAL:
        symbol_records = tuple(
            symbol
            for symbol in linker_map.symbols
            if symbol.name == final_symbol.name
            and symbol.address == final_value
            and symbol.contribution_index
            == linker_map.contributions.index(contribution)
        )
        _require(
            len(symbol_records) == 1,
            "MAP_SYMBOL_BINDING",
            f"{context} does not have one MAP symbol record in its provider",
        )
    matched_bytes = _compare_provider_section_bytes(
        object_elf,
        object_section,
        final_elf,
        final_section,
        contribution,
        context,
    )
    return ProviderBinding(
        contribution=contribution,
        matched_non_relocated_bytes=matched_bytes,
    )


def _provider_evidence(binding: ProviderBinding) -> dict[str, object]:
    contribution = binding.contribution
    return {
        "object_logical_path": _normalize_map_object_path(
            contribution.provider,
            f"MAP provider line {contribution.line_number}",
        ),
        "input_section": contribution.input_section,
        "output_section": contribution.output_section,
        "input_section_address_hex": _hex32(contribution.address),
        "input_section_size_bytes": contribution.size,
        "map_line": contribution.line_number,
        "matched_non_relocated_bytes": binding.matched_non_relocated_bytes,
    }


def _relocations_to_target_in_owner(
    activation: ParsedArmElf,
    owner: ElfSymbol,
    target: ElfSymbol,
) -> tuple[ElfRelocation, ...]:
    owner_start, owner_end = _symbol_relative_extent(activation, owner)
    return tuple(
        relocation
        for relocation in activation.relocations
        if relocation.target_section_index == owner.section_index
        and owner_start <= relocation.offset < owner_end
        and relocation.symbol_index == target.index
    )


def _require_zero_abs32_addend(
    parsed: ParsedArmElf,
    relocation: ElfRelocation,
) -> None:
    if relocation.addend is not None:
        _require(
            relocation.addend == 0,
            "ACTIVATION_RELOCATION_ADDEND",
            "R_ARM_ABS32 carries a nonzero explicit addend",
        )
        return
    target_section = parsed.sections[relocation.target_section_index]
    relative_offset = relocation.offset
    if parsed.file_type == ET_EXEC:
        relative_offset -= target_section.address
    word = struct.unpack_from(
        "<I",
        parsed.data,
        target_section.offset + relative_offset,
    )[0]
    _require(
        word == 0,
        "ACTIVATION_RELOCATION_ADDEND",
        "R_ARM_ABS32 carries a nonzero implicit addend",
    )


def _relocation_evidence(
    descriptor: Mapping[str, object],
    activation: ParsedArmElf,
    owner: ElfSymbol,
    target: ElfSymbol,
    relocation: ElfRelocation,
) -> dict[str, object]:
    owner_section = activation.sections[owner.section_index]
    relocation_section = activation.sections[
        relocation.relocation_section_index
    ]
    return {
        "kind": descriptor["activation_kind"],
        "owner_symbol": owner.name,
        "owner_source_path": descriptor["activation_source_path"],
        "owner_object_logical_path": descriptor[
            "activation_object_logical_path"
        ],
        "owner_section": owner_section.name,
        "relocation_section": relocation_section.name,
        "relocation_offset_hex": _hex32(relocation.offset),
        "relocation_type": RELOCATION_NAMES[relocation.relocation_type],
        "relocation_format": (
            "RELA" if relocation.addend is not None else "REL"
        ),
        "relocation_addend": (
            relocation.addend if relocation.addend is not None else 0
        ),
        "relocation_addend_source": (
            "EXPLICIT" if relocation.addend is not None else "IMPLICIT"
        ),
        "target_symbol": target.name,
        "target_binding": _binding_name(target.binding),
        "target_definition": (
            "DEFINED" if target.is_defined else "UNDEFINED"
        ),
    }


def _sign_extend(value: int, width: int) -> int:
    sign_bit = 1 << (width - 1)
    return (value ^ sign_bit) - sign_bit


def _decode_thumb_branch_target(
    instruction: bytes,
    site_address: int,
    relocation_type: int,
) -> int:
    _require(
        len(instruction) == 4,
        "FINAL_ACTIVATION_ENCODING",
        "Thumb branch instruction must contain four bytes",
    )
    first, second = struct.unpack("<HH", instruction)
    _require(
        (first & 0xF800) == 0xF000,
        "FINAL_ACTIVATION_ENCODING",
        "final Thumb branch has an invalid first halfword",
    )
    if relocation_type == R_ARM_THM_CALL:
        _require(
            (second & 0xD000) == 0xD000,
            "FINAL_ACTIVATION_ENCODING",
            "R_ARM_THM_CALL did not resolve to a Thumb BL",
        )
    else:
        _require(
            relocation_type == R_ARM_THM_JUMP24
            and (second & 0xD000) == 0x9000,
            "FINAL_ACTIVATION_ENCODING",
            "R_ARM_THM_JUMP24 did not resolve to a Thumb B.W",
        )
    sign = (first >> 10) & 1
    j1 = (second >> 13) & 1
    j2 = (second >> 11) & 1
    i1 = 1 ^ (j1 ^ sign)
    i2 = 1 ^ (j2 ^ sign)
    encoded = (
        (sign << 24)
        | (i1 << 23)
        | (i2 << 22)
        | ((first & 0x03FF) << 12)
        | ((second & 0x07FF) << 1)
    )
    displacement = _sign_extend(encoded, 25)
    target = site_address + 4 + displacement
    _require(
        0 <= target <= 0xFFFFFFFF,
        "FINAL_ACTIVATION_TARGET",
        "final Thumb branch target is outside uint32",
    )
    return target


def _verify_final_relocation(
    final_elf: ParsedArmElf,
    final_owner: ElfSymbol,
    owner_binding: ProviderBinding,
    linked_symbol: ElfSymbol,
    relocation: ElfRelocation,
) -> dict[str, object]:
    contribution = owner_binding.contribution
    site_address = contribution.address + relocation.offset
    _require(
        contribution.address <= site_address
        and site_address + 4 <= contribution.address + contribution.size,
        "FINAL_ACTIVATION_RANGE",
        "final activation site is outside its retained owner contribution",
    )
    final_owner_section = _symbol_section(final_elf, final_owner)
    encoded = _final_section_bytes_at(
        final_elf,
        final_owner_section,
        site_address,
        4,
        "final activation relocation",
    )
    expected_address = _normal_symbol_value(linked_symbol)
    if relocation.relocation_type == R_ARM_ABS32:
        actual_word = struct.unpack("<I", encoded)[0]
        expected_word = linked_symbol.value | 1
        _require(
            actual_word == expected_word,
            "FINAL_ACTIVATION_TARGET",
            "final absolute function pointer does not resolve to the entry",
        )
        return {
            "final_relocation_site_hex": _hex32(site_address),
            "final_encoded_value_hex": _hex32(actual_word),
            "final_target_address_hex": _hex32(expected_address),
        }
    actual_target = _decode_thumb_branch_target(
        encoded,
        site_address,
        relocation.relocation_type,
    )
    _require(
        actual_target == expected_address,
        "FINAL_ACTIVATION_TARGET",
        "final Thumb branch does not resolve directly to the entry",
    )
    return {
        "final_relocation_site_hex": _hex32(site_address),
        "final_encoded_instruction_hex": encoded.hex(),
        "final_target_address_hex": _hex32(actual_target),
    }


def _verify_vector_slot(
    descriptor: Mapping[str, object],
    activation: ParsedArmElf,
    final_elf: ParsedArmElf,
    linker_map: ParsedGnuLdMap,
    linked_symbol: ElfSymbol,
) -> list[dict[str, object]]:
    vector_section_name = descriptor["vector_section"]
    _require(
        isinstance(vector_section_name, str),
        "INTERNAL_SCHEMA",
        "validated vector_section changed type",
    )
    owner_name = descriptor["activation_owner_symbol"]
    entry_name = descriptor["entry_symbol"]
    ordinal = descriptor["activation_ordinal"]
    _require(
        isinstance(owner_name, str)
        and isinstance(entry_name, str)
        and isinstance(ordinal, int),
        "INTERNAL_SCHEMA",
        "validated descriptor changed type",
    )
    owner, vector_section = _select_vector_owner(
        activation,
        owner_name,
        vector_section_name,
    )
    final_owner = _select_linked_owner(final_elf, owner)
    owner_binding = _bind_map_provider(
        linker_map,
        activation,
        owner,
        final_elf,
        final_owner,
        str(descriptor["activation_object_logical_path"]),
        "activation vector owner",
    )
    target = _select_activation_target(
        activation,
        entry_name,
        allow_same_strong=False,
        allow_weak_alias=True,
    )
    slot_offset = ordinal * 4
    _require(
        slot_offset + 4 <= vector_section.size,
        "VECTOR_SLOT_RANGE",
        "activation_ordinal is outside the vector section",
    )
    at_slot = tuple(
        relocation
        for relocation in activation.relocations
        if relocation.target_section_index == vector_section.index
        and relocation.offset == slot_offset
    )
    _require(
        len(at_slot) == 1,
        "VECTOR_RELOCATION_MISSING",
        "vector slot does not contain exactly one relocation",
    )
    relocation = at_slot[0]
    _require(
        relocation.symbol_index == target.index
        and relocation.relocation_type == R_ARM_ABS32,
        "VECTOR_RELOCATION_TARGET",
        "vector slot relocation does not point to the approved entry symbol",
    )
    _require_zero_abs32_addend(activation, relocation)

    final_vector = _symbol_section(final_elf, final_owner)
    _require(
        final_vector.section_type == SHT_PROGBITS
        and (final_vector.flags & SHF_ALLOC) != 0
        and final_vector.name == vector_section_name
        and final_vector.size == vector_section.size
        and slot_offset + 4 <= final_vector.size,
        "VECTOR_FINAL_SECTION",
        "final vector section cannot supply the approved slot",
    )
    final_slot_address = owner_binding.contribution.address + slot_offset
    final_word = struct.unpack(
        "<I",
        _final_section_bytes_at(
            final_elf,
            final_vector,
            final_slot_address,
            4,
            "final vector slot",
        ),
    )[0]
    expected_word = linked_symbol.value | 1
    _require(
        final_word == expected_word,
        "VECTOR_FINAL_SLOT",
        "final vector slot is not linked_symbol|1",
    )
    evidence = _relocation_evidence(
        descriptor,
        activation,
        owner,
        target,
        relocation,
    )
    evidence.update(
        {
            "vector_index": ordinal,
            "final_vector_section": final_vector.name,
            "final_slot_address_hex": _hex32(final_slot_address),
            "final_slot_value_hex": _hex32(final_word),
            "expected_slot_value_hex": _hex32(expected_word),
            "owner_provider": _provider_evidence(owner_binding),
            "final_owner_address_hex": _hex32(
                _normal_symbol_value(final_owner)
            ),
            "final_owner_size_bytes": final_owner.size,
        }
    )
    return [evidence]


def _verify_function_activation(
    descriptor: Mapping[str, object],
    activation: ParsedArmElf,
    final_elf: ParsedArmElf,
    linker_map: ParsedGnuLdMap,
    linked_symbol: ElfSymbol,
    *,
    allowed_relocation_types: frozenset[int],
    allow_same_strong_target: bool,
) -> list[dict[str, object]]:
    owner_name = descriptor["activation_owner_symbol"]
    entry_name = descriptor["entry_symbol"]
    _require(
        isinstance(owner_name, str) and isinstance(entry_name, str),
        "INTERNAL_SCHEMA",
        "validated descriptor changed type",
    )
    owner = _select_owner_function(activation, owner_name)
    final_owner = _select_linked_owner(final_elf, owner)
    owner_binding = _bind_map_provider(
        linker_map,
        activation,
        owner,
        final_elf,
        final_owner,
        str(descriptor["activation_object_logical_path"]),
        "activation owner",
    )
    target = _select_activation_target(
        activation,
        entry_name,
        allow_same_strong=allow_same_strong_target,
        allow_weak_alias=False,
    )
    relocations = _relocations_to_target_in_owner(activation, owner, target)
    _require(
        bool(relocations),
        "ACTIVATION_RELOCATION_MISSING",
        "owner function has no relocation to the approved entry symbol",
    )
    _require(
        all(
            relocation.relocation_type in allowed_relocation_types
            for relocation in relocations
        ),
        "ACTIVATION_RELOCATION_TYPE",
        "owner-to-entry relocation uses an unapproved relocation type",
    )
    for relocation in relocations:
        if relocation.relocation_type == R_ARM_ABS32:
            _require_zero_abs32_addend(activation, relocation)
    evidence: list[dict[str, object]] = []
    for relocation in relocations:
        record = _relocation_evidence(
            descriptor,
            activation,
            owner,
            target,
            relocation,
        )
        record.update(
            _verify_final_relocation(
                final_elf,
                final_owner,
                owner_binding,
                linked_symbol,
                relocation,
            )
        )
        record.update(
            {
                "owner_provider": _provider_evidence(owner_binding),
                "final_owner_address_hex": _hex32(
                    _normal_symbol_value(final_owner)
                ),
                "final_owner_size_bytes": final_owner.size,
                "final_owner_binding": _binding_name(final_owner.binding),
            }
        )
        evidence.append(record)
    return sorted(
        evidence,
        key=lambda item: (
            str(item["owner_section"]),
            str(item["relocation_offset_hex"]),
            str(item["relocation_type"]),
        ),
    )


def _require_jcs_evidence_subset(value: object, context: str) -> None:
    if type(value) in {str, int}:
        return
    if type(value) is list:
        for index, item in enumerate(value):
            _require_jcs_evidence_subset(item, f"{context}[{index}]")
        return
    if type(value) is dict:
        mapping = value
        assert isinstance(mapping, dict)
        for key, item in mapping.items():
            _require(
                type(key) is str,
                "OUTPUT_SCHEMA",
                f"{context} contains a non-text object key",
            )
            _require_jcs_evidence_subset(item, f"{context}.{key}")
        return
    _fail(
        "OUTPUT_SCHEMA",
        f"{context} contains a forbidden null, boolean, float, or object type",
    )


def verify_async_provenance(
    entry_object: bytes,
    activation_object: bytes,
    final_elf: bytes,
    final_map: bytes,
    descriptor: Mapping[str, object],
) -> dict[str, object]:
    """Verify one descriptor against exact object, ELF, and GNU ld MAP bytes.

    The returned object contains only JCS-compatible JSON data.  Callers must
    bind the descriptor and returned hashes into their own signed or hashed
    evidence envelope.
    """

    validated = _validate_descriptor(descriptor)
    kind = validated["activation_kind"]
    entry_name = validated["entry_symbol"]
    _require(
        isinstance(kind, str) and isinstance(entry_name, str),
        "INTERNAL_SCHEMA",
        "validated descriptor changed type",
    )
    entry = parse_arm_elf(entry_object, "entry object")
    activation = parse_arm_elf(activation_object, "activation object")
    linked = parse_arm_elf(final_elf, "final ELF")
    linker_map = parse_gnu_ld_map(final_map)
    _require(
        entry.file_type == ET_REL and activation.file_type == ET_REL,
        "INPUT_ELF_ROLE",
        "entry and activation inputs must be ET_REL objects",
    )
    _require(
        linked.file_type == ET_EXEC,
        "INPUT_ELF_ROLE",
        "final ELF input must be ET_EXEC",
    )

    entry_path = validated["entry_object_logical_path"]
    activation_path = validated["activation_object_logical_path"]
    entry_source = validated["entry_source_path"]
    activation_source = validated["activation_source_path"]
    _require(
        isinstance(entry_path, str)
        and isinstance(activation_path, str)
        and isinstance(entry_source, str)
        and isinstance(activation_source, str),
        "INTERNAL_SCHEMA",
        "validated descriptor changed type",
    )
    same_bytes = entry.sha256 == activation.sha256
    same_identity = entry_path == activation_path
    _require(
        same_bytes == same_identity,
        "OBJECT_IDENTITY",
        "equal object bytes and equal logical object identity disagree",
    )
    _require(
        not same_identity or entry_source == activation_source,
        "OBJECT_IDENTITY",
        "one logical object identity names different source paths",
    )
    _require(
        kind != "HAL_WEAK_CALLBACK" or not same_identity,
        "OBJECT_IDENTITY",
        "HAL weak callback provider and activation owner must be separate objects",
    )

    entry_symbol = _select_entry_symbol(entry, entry_name)
    linked_symbol = _select_linked_symbol(linked, entry_name)
    _require(
        entry_symbol.size == linked_symbol.size,
        "LINKED_SYMBOL_SIZE",
        "entry object and final ELF disagree on entry symbol size",
    )
    entry_binding = _bind_map_provider(
        linker_map,
        entry,
        entry_symbol,
        linked,
        linked_symbol,
        entry_path,
        "entry symbol",
    )

    if kind == "VECTOR_SLOT":
        evidence = _verify_vector_slot(
            validated,
            activation,
            linked,
            linker_map,
            linked_symbol,
        )
    elif kind == "HAL_WEAK_CALLBACK":
        evidence = _verify_function_activation(
            validated,
            activation,
            linked,
            linker_map,
            linked_symbol,
            allowed_relocation_types=frozenset(
                {R_ARM_THM_CALL, R_ARM_THM_JUMP24}
            ),
            allow_same_strong_target=False,
        )
    else:
        evidence = _verify_function_activation(
            validated,
            activation,
            linked,
            linker_map,
            linked_symbol,
            allowed_relocation_types=frozenset({R_ARM_ABS32}),
            allow_same_strong_target=same_identity,
        )

    linked_section = linked.sections[linked_symbol.section_index]
    result: dict[str, object] = {
        "schema_version": 1,
        "activation_kind": kind,
        "entry_symbol": entry_name,
        "entry_object": {
            "source_path": entry_source,
            "logical_path": entry_path,
            "sha256": entry.sha256,
            "size_bytes": len(entry.data),
        },
        "activation_object": {
            "source_path": activation_source,
            "logical_path": activation_path,
            "sha256": activation.sha256,
            "size_bytes": len(activation.data),
        },
        "final_elf": {
            "sha256": linked.sha256,
            "size_bytes": len(linked.data),
        },
        "final_map": {
            "format": "GNU_LD_TEXT_MAP",
            "sha256": linker_map.sha256,
            "size_bytes": len(linker_map.data),
        },
        "linked_symbol": {
            "name": linked_symbol.name,
            "binding": _binding_name(linked_symbol.binding),
            "type": _type_name(linked_symbol.symbol_type),
            "visibility": VISIBILITY_NAMES[linked_symbol.visibility],
            "section": linked_section.name,
            "value_hex": _hex32(linked_symbol.value),
            "size_bytes": linked_symbol.size,
            "provider": _provider_evidence(entry_binding),
        },
        "activation_evidence": evidence,
    }
    _require_jcs_evidence_subset(result, "provenance result")
    try:
        json.dumps(
            result,
            ensure_ascii=False,
            allow_nan=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
    except (TypeError, ValueError, UnicodeError) as exc:
        raise ProvenanceError(
            "OUTPUT_SCHEMA",
            "provenance result is not canonical-JSON compatible",
        ) from exc
    return result


@dataclass(frozen=True)
class _TestSection:
    name: str
    data: bytes
    flags: int
    address: int = 0
    section_type: int = SHT_PROGBITS
    alignment: int = 4


@dataclass(frozen=True)
class _TestSymbol:
    name: str
    binding: int
    symbol_type: int
    section_name: str | None
    value: int
    size: int
    visibility: int = STV_DEFAULT
    group_index: int | None = None


@dataclass(frozen=True)
class _TestRelocation:
    target_section_name: str
    offset: int
    relocation_type: int
    symbol_name: str
    rela: bool = False
    addend: int = 0


@dataclass(frozen=True)
class _TestGroup:
    signature_symbol_name: str
    member_section_names: tuple[str, ...]


def _align(value: int, alignment: int) -> int:
    if alignment <= 1:
        return value
    return (value + alignment - 1) & ~(alignment - 1)


def _make_string_table(names: Sequence[str]) -> tuple[bytes, dict[str, int]]:
    data = bytearray(b"\x00")
    offsets = {"": 0}
    for name in names:
        if name in offsets:
            continue
        encoded = name.encode("ascii")
        offsets[name] = len(data)
        data.extend(encoded)
        data.append(0)
    return bytes(data), offsets


def _build_test_elf(
    file_type: int,
    content_sections: Sequence[_TestSection],
    symbols: Sequence[_TestSymbol],
    relocations: Sequence[_TestRelocation] = (),
    groups: Sequence[_TestGroup] = (),
) -> bytes:
    content_names = [section.name for section in content_sections]
    _require(
        len(content_names) == len(set(content_names)),
        "SELF_TEST_FIXTURE",
        "synthetic content section names repeat",
    )
    content_index = {
        name: index + 1 for index, name in enumerate(content_names)
    }

    ordered_symbols = tuple(
        symbol for symbol in symbols if symbol.binding == STB_LOCAL
    ) + tuple(symbol for symbol in symbols if symbol.binding != STB_LOCAL)
    first_nonlocal = 1 + sum(
        symbol.binding == STB_LOCAL for symbol in symbols
    )
    symbol_names_blob, symbol_name_offsets = _make_string_table(
        [symbol.name for symbol in ordered_symbols]
    )
    symbol_indexes_by_name: dict[str, list[int]] = {}
    for index, symbol in enumerate(ordered_symbols, start=1):
        symbol_indexes_by_name.setdefault(symbol.name, []).append(index)

    relocation_groups: list[tuple[str, bool, list[_TestRelocation]]] = []
    for relocation in relocations:
        key = (relocation.target_section_name, relocation.rela)
        for target_name, rela, records in relocation_groups:
            if (target_name, rela) == key:
                records.append(relocation)
                break
        else:
            relocation_groups.append(
                (relocation.target_section_name, relocation.rela, [relocation])
            )

    relocation_section_names = [
        (".rela" if rela else ".rel") + target_name
        for target_name, rela, _records in relocation_groups
    ]
    group_section_names = [".group"] * len(groups)
    group_base_index = 1 + len(content_sections)
    relocation_base_index = group_base_index + len(groups)
    symtab_index = relocation_base_index + len(relocation_groups)
    strtab_index = symtab_index + 1
    shstrtab_index = symtab_index + 2
    section_names = (
        content_names
        + group_section_names
        + relocation_section_names
        + [".symtab", ".strtab", ".shstrtab"]
    )
    section_name_blob, section_name_offsets = _make_string_table(section_names)

    named_section_indexes: dict[str, list[int]] = {}
    for index, name in enumerate(section_names, start=1):
        named_section_indexes.setdefault(name, []).append(index)

    symbol_blob = bytearray(_SYMBOL.size)
    for symbol in ordered_symbols:
        if symbol.group_index is not None:
            _require(
                symbol.section_name is None
                and 0 <= symbol.group_index < len(groups),
                "SELF_TEST_FIXTURE",
                "synthetic symbol has an invalid group section",
            )
            section_index = group_base_index + symbol.group_index
        elif symbol.section_name is None:
            section_index = SHN_UNDEF
        else:
            _require(
                symbol.section_name in content_index,
                "SELF_TEST_FIXTURE",
                "synthetic symbol names a missing section",
            )
            section_index = content_index[symbol.section_name]
        symbol_blob.extend(
            _SYMBOL.pack(
                symbol_name_offsets[symbol.name],
                symbol.value,
                symbol.size,
                (symbol.binding << 4) | symbol.symbol_type,
                symbol.visibility,
                section_index,
            )
        )

    relocation_payloads: list[bytes] = []
    for target_name, rela, records in relocation_groups:
        _require(
            target_name in content_index,
            "SELF_TEST_FIXTURE",
            "synthetic relocation names a missing target section",
        )
        payload = bytearray()
        for record in records:
            indexes = symbol_indexes_by_name.get(record.symbol_name, [])
            _require(
                len(indexes) == 1,
                "SELF_TEST_FIXTURE",
                "synthetic relocation target name is not unique",
            )
            info = (indexes[0] << 8) | record.relocation_type
            if rela:
                payload.extend(_RELA.pack(record.offset, info, record.addend))
            else:
                payload.extend(_REL.pack(record.offset, info))
        relocation_payloads.append(bytes(payload))

    group_payloads: list[bytes] = []
    grouped_names: set[str] = set()
    for group in groups:
        signature_indexes = symbol_indexes_by_name.get(
            group.signature_symbol_name,
            [],
        )
        _require(
            len(signature_indexes) == 1 and bool(group.member_section_names),
            "SELF_TEST_FIXTURE",
            "synthetic group signature or member inventory is invalid",
        )
        member_indexes: list[int] = []
        for member_name in group.member_section_names:
            indexes = named_section_indexes.get(member_name, [])
            _require(
                len(indexes) == 1 and member_name not in grouped_names,
                "SELF_TEST_FIXTURE",
                "synthetic group member name is not unique",
            )
            grouped_names.add(member_name)
            member_indexes.append(indexes[0])
        group_payloads.append(
            struct.pack(
                f"<{1 + len(member_indexes)}I",
                GRP_COMDAT,
                *member_indexes,
            )
        )

    payloads = (
        [section.data for section in content_sections]
        + group_payloads
        + relocation_payloads
        + [bytes(symbol_blob), symbol_names_blob, section_name_blob]
    )
    section_types = (
        [section.section_type for section in content_sections]
        + [SHT_GROUP] * len(groups)
        + [SHT_RELA if rela else SHT_REL for _target, rela, _ in relocation_groups]
        + [SHT_SYMTAB, SHT_STRTAB, SHT_STRTAB]
    )
    group_member_names = {
        name for group in groups for name in group.member_section_names
    }
    section_flags = (
        [section.flags for section in content_sections]
        + [0] * len(groups)
        + [
            SHF_GROUP if name in group_member_names else 0
            for name in relocation_section_names
        ]
        + [0, 0, 0]
    )
    section_addresses = (
        [section.address for section in content_sections]
        + [0] * (len(groups) + len(relocation_groups) + 3)
    )
    section_alignments = (
        [section.alignment for section in content_sections]
        + [4] * len(groups)
        + [4] * len(relocation_groups)
        + [4, 1, 1]
    )
    section_links = (
        [0] * len(content_sections)
        + [symtab_index] * len(groups)
        + [symtab_index] * len(relocation_groups)
        + [strtab_index, 0, 0]
    )
    section_infos = (
        [0] * len(content_sections)
        + [
            symbol_indexes_by_name[group.signature_symbol_name][0]
            for group in groups
        ]
        + [
            content_index[target_name]
            for target_name, _rela, _records in relocation_groups
        ]
        + [first_nonlocal, 0, 0]
    )
    section_entry_sizes = (
        [0] * len(content_sections)
        + [4] * len(groups)
        + [
            _RELA.size if rela else _REL.size
            for _target_name, rela, _records in relocation_groups
        ]
        + [_SYMBOL.size, 0, 0]
    )

    alloc_indexes = [
        index + 1
        for index, section in enumerate(content_sections)
        if (section.flags & SHF_ALLOC) != 0 and len(section.data) > 0
    ]
    program_header_count = len(alloc_indexes) if file_type == ET_EXEC else 0
    program_header_offset = _ELF_HEADER.size if program_header_count else 0
    cursor = _ELF_HEADER.size + program_header_count * _PROGRAM_HEADER.size
    section_offsets: list[int] = []
    for payload, alignment in zip(payloads, section_alignments):
        cursor = _align(cursor, alignment)
        section_offsets.append(cursor)
        cursor += len(payload)
    section_header_offset = _align(cursor, 4)
    section_count = 1 + len(payloads)
    total_size = section_header_offset + section_count * _SECTION_HEADER.size
    image = bytearray(total_size)
    for offset, payload in zip(section_offsets, payloads):
        image[offset : offset + len(payload)] = payload

    if file_type == ET_EXEC:
        for program_index, section_index in enumerate(alloc_indexes):
            list_index = section_index - 1
            flags = PF_R
            if (section_flags[list_index] & SHF_EXECINSTR) != 0:
                flags |= PF_X
            if (section_flags[list_index] & SHF_WRITE) != 0:
                flags |= PF_W
            _PROGRAM_HEADER.pack_into(
                image,
                program_header_offset + program_index * _PROGRAM_HEADER.size,
                PT_LOAD,
                section_offsets[list_index],
                section_addresses[list_index],
                section_addresses[list_index],
                len(payloads[list_index]),
                len(payloads[list_index]),
                flags,
                max(4, section_alignments[list_index]),
            )

    ident = bytearray(16)
    ident[:4] = ELF_MAGIC
    ident[4] = ELFCLASS32
    ident[5] = ELFDATA2LSB
    ident[6] = EV_CURRENT
    entry_point = 0
    if file_type == ET_EXEC:
        executable = next(
            (
                section
                for section in content_sections
                if (section.flags & SHF_EXECINSTR) != 0
            ),
            None,
        )
        _require(
            executable is not None,
            "SELF_TEST_FIXTURE",
            "synthetic ET_EXEC lacks executable content",
        )
        entry_point = executable.address | 1
    _ELF_HEADER.pack_into(
        image,
        0,
        bytes(ident),
        file_type,
        EM_ARM,
        EV_CURRENT,
        entry_point,
        program_header_offset,
        section_header_offset,
        0x05000000,
        _ELF_HEADER.size,
        _PROGRAM_HEADER.size if program_header_count else 0,
        program_header_count,
        _SECTION_HEADER.size,
        section_count,
        shstrtab_index,
    )

    for list_index, name in enumerate(section_names):
        section_index = list_index + 1
        _SECTION_HEADER.pack_into(
            image,
            section_header_offset + section_index * _SECTION_HEADER.size,
            section_name_offsets[name],
            section_types[list_index],
            section_flags[list_index],
            section_addresses[list_index],
            section_offsets[list_index],
            len(payloads[list_index]),
            section_links[list_index],
            section_infos[list_index],
            section_alignments[list_index],
            section_entry_sizes[list_index],
        )
    return bytes(image)


def _build_entry_object(
    entry_name: str,
    *,
    duplicate: bool = False,
    alias: bool = False,
    lto: bool = False,
    comdat: bool = False,
    debug_group: bool = False,
    allocated_group_member: bool = False,
    non_debug_group_member: bool = False,
) -> bytes:
    flags = SHF_ALLOC | SHF_EXECINSTR | (SHF_GROUP if comdat else 0)
    sections = [
        _TestSection(
            name=".text.Entry",
            data=b"\x00\xbf\x00\xbf\x00\xbf\x00\xbf",
            flags=flags,
        )
    ]
    if lto:
        sections.append(
            _TestSection(
                name=".gnu.lto_entry",
                data=b"LTO",
                flags=0,
                alignment=1,
            )
        )
    relocations: list[_TestRelocation] = []
    groups: list[_TestGroup] = []
    group_member_name = ".metadata" if non_debug_group_member else ".debug_macro"
    if debug_group or allocated_group_member or non_debug_group_member:
        group_flags = SHF_GROUP
        if allocated_group_member:
            group_flags |= SHF_ALLOC
        sections.append(
            _TestSection(
                name=group_member_name,
                data=bytes(4),
                flags=group_flags,
                alignment=1,
            )
        )
    symbols = [
        _TestSymbol(
            entry_name,
            STB_GLOBAL,
            STT_FUNC,
            ".text.Entry",
            1,
            8,
        )
    ]
    if duplicate:
        symbols.append(
            _TestSymbol(
                entry_name,
                STB_GLOBAL,
                STT_FUNC,
                ".text.Entry",
                1,
                8,
            )
        )
    if alias:
        symbols.append(
            _TestSymbol(
                "EntryAlias",
                STB_GLOBAL,
                STT_FUNC,
                ".text.Entry",
                1,
                8,
            )
        )
    if debug_group or allocated_group_member or non_debug_group_member:
        symbols.extend(
            [
                _TestSymbol(
                    "debug_group_signature",
                    STB_LOCAL,
                    STT_NOTYPE,
                    None,
                    0,
                    0,
                    group_index=0,
                ),
                _TestSymbol(
                    "debug_group_target",
                    STB_GLOBAL,
                    STT_NOTYPE,
                    None,
                    0,
                    0,
                ),
            ]
        )
        relocation_name = ".rel" + group_member_name
        relocations.append(
            _TestRelocation(
                group_member_name,
                0,
                R_ARM_ABS32,
                "debug_group_target",
            )
        )
        groups.append(
            _TestGroup(
                "debug_group_signature",
                (group_member_name, relocation_name),
            )
        )
    return _build_test_elf(
        ET_REL,
        sections,
        symbols,
        relocations,
        groups,
    )


def _encode_thumb_branch(
    site_address: int,
    target_address: int,
    relocation_type: int,
) -> bytes:
    displacement = target_address - (site_address + 4)
    _require(
        displacement % 2 == 0 and -(1 << 24) <= displacement < (1 << 24),
        "SELF_TEST_FIXTURE",
        "synthetic Thumb branch displacement is invalid",
    )
    encoded = displacement & ((1 << 25) - 1)
    sign = (encoded >> 24) & 1
    i1 = (encoded >> 23) & 1
    i2 = (encoded >> 22) & 1
    j1 = 1 ^ (i1 ^ sign)
    j2 = 1 ^ (i2 ^ sign)
    first = 0xF000 | (sign << 10) | ((encoded >> 12) & 0x03FF)
    if relocation_type == R_ARM_THM_CALL:
        second = 0xD000 | (j1 << 13) | (j2 << 11) | ((encoded >> 1) & 0x07FF)
    else:
        _require(
            relocation_type == R_ARM_THM_JUMP24,
            "SELF_TEST_FIXTURE",
            "synthetic branch relocation type is unsupported",
        )
        second = 0x9000 | (j1 << 13) | (j2 << 11) | ((encoded >> 1) & 0x07FF)
    return struct.pack("<HH", first, second)


def _build_final_elf(
    entry_name: str,
    *,
    vector_ordinal: int | None = None,
    activation_kind: str | None = None,
    owner_name: str | None = None,
    duplicate: bool = False,
) -> bytes:
    entry_address = 0x08000100
    owner_address = 0x08000200
    sections: list[_TestSection] = []
    symbols: list[_TestSymbol] = []
    if vector_ordinal is not None:
        vector = bytearray(32)
        struct.pack_into("<I", vector, vector_ordinal * 4, entry_address | 1)
        sections.append(
            _TestSection(
                name=".isr_vector",
                data=bytes(vector),
                flags=SHF_ALLOC,
                address=0x08000000,
            )
        )
        symbols.append(
            _TestSymbol(
                "g_vectors",
                STB_GLOBAL,
                STT_OBJECT,
                ".isr_vector",
                0x08000000,
                32,
            )
        )
    elif activation_kind == "HAL_WEAK_CALLBACK":
        _require(
            owner_name is not None,
            "SELF_TEST_FIXTURE",
            "synthetic callback final ELF lacks an owner name",
        )
        sections.append(
            _TestSection(
                name=".text.DispatchCallback",
                data=(
                    _encode_thumb_branch(
                        owner_address,
                        entry_address,
                        R_ARM_THM_CALL,
                    )
                    + b"\x00\xbf\x00\xbf"
                ),
                flags=SHF_ALLOC | SHF_EXECINSTR,
                address=owner_address,
            )
        )
        symbols.append(
            _TestSymbol(
                owner_name,
                STB_GLOBAL,
                STT_FUNC,
                ".text.DispatchCallback",
                owner_address | 1,
                8,
            )
        )
    elif activation_kind == "FUNCTION_POINTER":
        _require(
            owner_name is not None,
            "SELF_TEST_FIXTURE",
            "synthetic function-pointer final ELF lacks an owner name",
        )
        owner_data = bytearray(8)
        struct.pack_into("<I", owner_data, 4, entry_address | 1)
        sections.append(
            _TestSection(
                name=".text.RegisterCallback",
                data=bytes(owner_data),
                flags=SHF_ALLOC | SHF_EXECINSTR,
                address=owner_address,
            )
        )
        symbols.append(
            _TestSymbol(
                owner_name,
                STB_GLOBAL,
                STT_FUNC,
                ".text.RegisterCallback",
                owner_address | 1,
                8,
            )
        )
    sections.append(
        _TestSection(
            name=".text.Entry",
            data=b"\x00\xbf\x00\xbf\x00\xbf\x00\xbf",
            flags=SHF_ALLOC | SHF_EXECINSTR,
            address=entry_address,
        )
    )
    symbols.append(
        _TestSymbol(
            entry_name,
            STB_GLOBAL,
            STT_FUNC,
            ".text.Entry",
            entry_address | 1,
            8,
        )
    )
    if duplicate:
        symbols.append(
            _TestSymbol(
                entry_name,
                STB_GLOBAL,
                STT_FUNC,
                ".text.Entry",
                entry_address | 1,
                8,
            )
        )
    return _build_test_elf(ET_EXEC, sections, symbols)


def _synthetic_map_object_path(logical_path: str, cubeide_style: bool) -> str:
    _require(
        logical_path.startswith("$BUILD/"),
        "SELF_TEST_FIXTURE",
        "synthetic MAP logical object path lacks $BUILD",
    )
    relative = logical_path.removeprefix("$BUILD/")
    return ("./" if cubeide_style else "") + relative


def _build_synthetic_map(
    entry_object: bytes,
    activation_object: bytes,
    final_elf: bytes,
    descriptor: Mapping[str, object],
    *,
    cubeide_style: bool = False,
) -> bytes:
    entry = parse_arm_elf(entry_object, "synthetic MAP entry")
    activation = parse_arm_elf(activation_object, "synthetic MAP activation")
    final = parse_arm_elf(final_elf, "synthetic MAP final")
    entry_name = str(descriptor["entry_symbol"])
    owner_name = str(descriptor["activation_owner_symbol"])
    entry_symbol = _select_entry_symbol(entry, entry_name)
    linked_symbol = _select_linked_symbol(final, entry_name)
    if descriptor["activation_kind"] == "VECTOR_SLOT":
        owner, _vector = _select_vector_owner(
            activation,
            owner_name,
            str(descriptor["vector_section"]),
        )
    else:
        owner = _select_owner_function(activation, owner_name)
    final_owner = _select_linked_owner(final, owner)

    records: list[tuple[ParsedArmElf, ElfSymbol, ElfSymbol, str]] = [
        (
            activation,
            owner,
            final_owner,
            str(descriptor["activation_object_logical_path"]),
        ),
        (
            entry,
            entry_symbol,
            linked_symbol,
            str(descriptor["entry_object_logical_path"]),
        ),
    ]
    lines = [
        "Discarded input sections",
        "",
        " .text.DiscardedSynthetic",
        "                0x00000000        0x4 synthetic/discarded.o",
        "",
        "Memory Configuration",
        "",
        "Name             Origin             Length             Attributes",
        "FLASH            0x08000000         0x00100000         xr",
        "",
        "Linker script and memory map",
        "",
    ]
    for object_elf, object_symbol, final_symbol, logical_path in records:
        object_section = _symbol_section(object_elf, object_symbol)
        final_section = _symbol_section(final, final_symbol)
        base = _normal_symbol_value(final_symbol) - _normal_symbol_value(
            object_symbol
        )
        lines.extend(
            [
                (
                    f"{final_section.name:<16} 0x{final_section.address:08x}"
                    f"        0x{final_section.size:x}"
                ),
                f" *({object_section.name})",
                f" {object_section.name}",
                (
                    f"                0x{base:08x}        0x{object_section.size:x} "
                    f"{_synthetic_map_object_path(logical_path, cubeide_style)}"
                ),
            ]
        )
        if final_symbol.binding != STB_LOCAL:
            lines.append(
                f"                0x{_normal_symbol_value(final_symbol):08x}"
                f"                {final_symbol.name}"
            )
        lines.append("")
    lines.append("OUTPUT(synthetic.elf elf32-littlearm)")
    lines.append("")
    return "\n".join(lines).encode("utf-8")


def build_synthetic_fixture(
    kind: str,
) -> tuple[bytes, bytes, bytes, bytes, dict[str, object]]:
    """Return a deterministic test-only positive fixture for one kind."""

    _require(
        kind in ACTIVATION_KINDS,
        "SELF_TEST_FIXTURE",
        "synthetic fixture activation kind is unsupported",
    )
    entry_name = "SafetyEntry"
    entry_object = _build_entry_object(entry_name)
    descriptor: dict[str, object] = {
        "activation_kind": kind,
        "entry_symbol": entry_name,
        "entry_source_path": "synthetic/entry.c",
        "entry_object_logical_path": "$BUILD/synthetic/entry.o",
        "activation_source_path": "synthetic/activation.c",
        "activation_object_logical_path": "$BUILD/synthetic/activation.o",
        "activation_owner_symbol": "",
        "activation_ordinal": 0,
    }

    if kind == "VECTOR_SLOT":
        ordinal = 3
        descriptor.update(
            {
                "activation_owner_symbol": "g_vectors",
                "activation_ordinal": ordinal,
                "vector_section": ".isr_vector",
            }
        )
        activation_object = _build_test_elf(
            ET_REL,
            [
                _TestSection(
                    name=".isr_vector",
                    data=bytes(32),
                    flags=SHF_ALLOC,
                )
            ],
            [
                _TestSymbol(
                    "g_vectors",
                    STB_GLOBAL,
                    STT_OBJECT,
                    ".isr_vector",
                    0,
                    32,
                ),
                _TestSymbol(
                    entry_name,
                    STB_GLOBAL,
                    STT_FUNC,
                    None,
                    0,
                    0,
                ),
            ],
            [
                _TestRelocation(
                    ".isr_vector",
                    ordinal * 4,
                    R_ARM_ABS32,
                    entry_name,
                )
            ],
        )
        final_elf = _build_final_elf(
            entry_name,
            vector_ordinal=ordinal,
        )
    elif kind == "HAL_WEAK_CALLBACK":
        descriptor["activation_owner_symbol"] = "DispatchCallback"
        activation_object = _build_test_elf(
            ET_REL,
            [
                _TestSection(
                    name=".text.DispatchCallback",
                    data=b"\x00\xbf\x00\xbf\x00\xbf\x00\xbf",
                    flags=SHF_ALLOC | SHF_EXECINSTR,
                ),
                _TestSection(
                    name=".text.WeakCallback",
                    data=b"\x00\xbf\x70\x47",
                    flags=SHF_ALLOC | SHF_EXECINSTR,
                ),
            ],
            [
                _TestSymbol(
                    "DispatchCallback",
                    STB_GLOBAL,
                    STT_FUNC,
                    ".text.DispatchCallback",
                    1,
                    8,
                ),
                _TestSymbol(
                    entry_name,
                    STB_WEAK,
                    STT_FUNC,
                    ".text.WeakCallback",
                    1,
                    4,
                ),
            ],
            [
                _TestRelocation(
                    ".text.DispatchCallback",
                    0,
                    R_ARM_THM_CALL,
                    entry_name,
                )
            ],
        )
        final_elf = _build_final_elf(
            entry_name,
            activation_kind=kind,
            owner_name="DispatchCallback",
        )
    else:
        descriptor["activation_owner_symbol"] = "RegisterCallback"
        activation_object = _build_test_elf(
            ET_REL,
            [
                _TestSection(
                    name=".text.RegisterCallback",
                    data=bytes(8),
                    flags=SHF_ALLOC | SHF_EXECINSTR,
                )
            ],
            [
                _TestSymbol(
                    "RegisterCallback",
                    STB_GLOBAL,
                    STT_FUNC,
                    ".text.RegisterCallback",
                    1,
                    8,
                ),
                _TestSymbol(
                    entry_name,
                    STB_GLOBAL,
                    STT_FUNC,
                    None,
                    0,
                    0,
                ),
            ],
            [
                _TestRelocation(
                    ".text.RegisterCallback",
                    4,
                    R_ARM_ABS32,
                    entry_name,
                    rela=True,
                    addend=0,
                )
            ],
        )
        final_elf = _build_final_elf(
            entry_name,
            activation_kind=kind,
            owner_name="RegisterCallback",
        )
    final_map = _build_synthetic_map(
        entry_object,
        activation_object,
        final_elf,
        descriptor,
    )
    return entry_object, activation_object, final_elf, final_map, descriptor


def _mutate_u16(data: bytes, offset: int, value: int) -> bytes:
    changed = bytearray(data)
    struct.pack_into("<H", changed, offset, value)
    return bytes(changed)


def _mutate_u32(data: bytes, offset: int, value: int) -> bytes:
    changed = bytearray(data)
    struct.pack_into("<I", changed, offset, value)
    return bytes(changed)


def _mutate_symbol_section_index(data: bytes, symbol_name: str) -> bytes:
    parsed = parse_arm_elf(data, "mutation source")
    symbols = _named_symbols(parsed, symbol_name)
    _require(
        len(symbols) == 1,
        "SELF_TEST_FIXTURE",
        "mutation source symbol is not unique",
    )
    symtab = parsed.sections[parsed.symbol_table_section_index]
    offset = symtab.offset + symbols[0].index * _SYMBOL.size + 14
    return _mutate_u16(data, offset, len(parsed.sections) + 7)


def _mutate_first_relocation_symbol_index(data: bytes, value: int) -> bytes:
    parsed = parse_arm_elf(data, "mutation source")
    _require(
        bool(parsed.relocations),
        "SELF_TEST_FIXTURE",
        "mutation source lacks relocations",
    )
    relocation = parsed.relocations[0]
    old_info = struct.unpack_from("<I", data, relocation.entry_file_offset + 4)[0]
    return _mutate_u32(
        data,
        relocation.entry_file_offset + 4,
        (value << 8) | (old_info & 0xFF),
    )


def _mutate_first_relocation_type(data: bytes, value: int) -> bytes:
    parsed = parse_arm_elf(data, "mutation source")
    _require(
        bool(parsed.relocations),
        "SELF_TEST_FIXTURE",
        "mutation source lacks relocations",
    )
    relocation = parsed.relocations[0]
    old_info = struct.unpack_from("<I", data, relocation.entry_file_offset + 4)[0]
    return _mutate_u32(
        data,
        relocation.entry_file_offset + 4,
        (old_info & ~0xFF) | value,
    )


def _mutate_vector_word(
    data: bytes,
    section_name: str,
    ordinal: int,
    value: int,
) -> bytes:
    parsed = parse_arm_elf(data, "mutation source")
    sections = tuple(
        section for section in parsed.sections if section.name == section_name
    )
    _require(
        len(sections) == 1,
        "SELF_TEST_FIXTURE",
        "mutation vector section is not unique",
    )
    return _mutate_u32(data, sections[0].offset + ordinal * 4, value)


def _mutate_final_symbol_bytes(
    data: bytes,
    symbol_name: str,
    relative_offset: int,
    replacement: bytes,
) -> bytes:
    parsed = parse_arm_elf(data, "final-symbol mutation source")
    symbols = _named_symbols(parsed, symbol_name)
    _require(
        len(symbols) == 1,
        "SELF_TEST_FIXTURE",
        "final-symbol mutation source symbol is not unique",
    )
    symbol = symbols[0]
    section = _symbol_section(parsed, symbol)
    symbol_offset = _normal_symbol_value(symbol) - section.address
    _require(
        relative_offset >= 0
        and relative_offset + len(replacement) <= symbol.size
        and symbol_offset >= 0
        and symbol_offset + relative_offset + len(replacement) <= section.size,
        "SELF_TEST_FIXTURE",
        "final-symbol mutation is outside its symbol or section",
    )
    changed = bytearray(data)
    start = section.offset + symbol_offset + relative_offset
    changed[start : start + len(replacement)] = replacement
    return bytes(changed)


def _replace_map_once(data: bytes, old: bytes, new: bytes) -> bytes:
    _require(
        old != b"" and data.count(old) == 1,
        "SELF_TEST_FIXTURE",
        "synthetic MAP mutation source is not unique",
    )
    return data.replace(old, new, 1)


def _duplicate_map_contribution(
    data: bytes,
    expected_logical_path: str,
    decoy_provider: str,
) -> bytes:
    parsed = parse_gnu_ld_map(data)
    matches = tuple(
        contribution
        for contribution in parsed.contributions
        if _normalize_map_object_path(
            contribution.provider,
            "synthetic duplicate provider",
        )
        == expected_logical_path
    )
    _require(
        len(matches) == 1,
        "SELF_TEST_FIXTURE",
        "synthetic MAP provider for duplication is not unique",
    )
    contribution = matches[0]
    lines = data.decode("utf-8", errors="strict").splitlines()
    insertion = contribution.line_number
    lines[insertion:insertion] = [
        f" {contribution.input_section}",
        (
            f"                0x{contribution.address:08x}"
            f"        0x{contribution.size:x} {decoy_provider}"
        ),
    ]
    return ("\n".join(lines) + "\n").encode("utf-8")


def _first_group_section(data: bytes) -> tuple[ParsedArmElf, ElfSection]:
    parsed = parse_arm_elf(data, "group mutation source")
    groups = tuple(
        section
        for section in parsed.sections
        if section.section_type == SHT_GROUP
    )
    _require(
        len(groups) == 1,
        "SELF_TEST_FIXTURE",
        "group mutation source does not contain exactly one group",
    )
    return parsed, groups[0]


def _mutate_group_signature_index(data: bytes, value: int) -> bytes:
    parsed, group = _first_group_section(data)
    section_header_offset = struct.unpack_from("<I", data, 32)[0]
    info_offset = section_header_offset + group.index * _SECTION_HEADER.size + 28
    _require(
        value >= len(parsed.symbols),
        "SELF_TEST_FIXTURE",
        "group signature mutation is not out of range",
    )
    return _mutate_u32(data, info_offset, value)


def _mutate_group_member_index(data: bytes, value: int) -> bytes:
    parsed, group = _first_group_section(data)
    _require(
        value >= len(parsed.sections),
        "SELF_TEST_FIXTURE",
        "group member mutation is not out of range",
    )
    return _mutate_u32(data, group.offset + 4, value)


def _mutate_group_flags(data: bytes, value: int) -> bytes:
    _parsed, group = _first_group_section(data)
    return _mutate_u32(data, group.offset, value)


def _expect_failure(
    label: str,
    expected_code: str,
    operation: Callable[[], object],
    labels: list[str],
) -> None:
    try:
        operation()
    except ProvenanceError as exc:
        _require(
            exc.code == expected_code,
            "SELF_TEST",
            f"{label} failed with {exc.code}, expected {expected_code}",
        )
    else:
        _fail("SELF_TEST", f"{label} was accepted")
    labels.append(label)


def run_self_tests() -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Run deterministic positive fixtures and named fail-closed mutations."""

    positive: list[str] = []
    for kind, label in zip(ACTIVATION_KINDS, POSITIVE_CHECKS[:3]):
        fixture = build_synthetic_fixture(kind)
        first = verify_async_provenance(*fixture)
        second = verify_async_provenance(*fixture)
        _require(first == second, "SELF_TEST", f"{label} is nondeterministic")
        json.dumps(
            first,
            ensure_ascii=False,
            allow_nan=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
        positive.append(label)

    group_fixture = build_synthetic_fixture("VECTOR_SLOT")
    verify_async_provenance(
        _build_entry_object("SafetyEntry", debug_group=True),
        group_fixture[1],
        group_fixture[2],
        group_fixture[3],
        group_fixture[4],
    )
    positive.append(POSITIVE_CHECKS[3])

    vector = build_synthetic_fixture("VECTOR_SLOT")
    callback = build_synthetic_fixture("HAL_WEAK_CALLBACK")
    function_pointer = build_synthetic_fixture("FUNCTION_POINTER")
    cubeide_map = _build_synthetic_map(
        vector[0],
        vector[1],
        vector[2],
        vector[4],
        cubeide_style=True,
    )
    verify_async_provenance(
        vector[0],
        vector[1],
        vector[2],
        cubeide_map,
        vector[4],
    )
    positive.append(POSITIVE_CHECKS[4])

    negative: list[str] = []

    bad_class = bytearray(vector[0])
    bad_class[4] = 2
    _expect_failure(
        NEGATIVE_MUTATIONS[0],
        "ELF_CLASS",
        lambda: parse_arm_elf(bytes(bad_class), "bad class"),
        negative,
    )
    bad_endian = bytearray(vector[0])
    bad_endian[5] = 2
    _expect_failure(
        NEGATIVE_MUTATIONS[1],
        "ELF_ENDIANNESS",
        lambda: parse_arm_elf(bytes(bad_endian), "bad endian"),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[2],
        "ELF_MACHINE",
        lambda: parse_arm_elf(_mutate_u16(vector[0], 18, 3), "bad machine"),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[3],
        "ELF_BOUNDS",
        lambda: parse_arm_elf(vector[0][:-1], "truncated"),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[4],
        "ELF_SECTION_INDEX",
        lambda: parse_arm_elf(
            _mutate_symbol_section_index(vector[0], "SafetyEntry"),
            "bad symbol index",
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[5],
        "ELF_SYMBOL_INDEX",
        lambda: parse_arm_elf(
            _mutate_first_relocation_symbol_index(vector[1], 0xFFFF),
            "bad relocation symbol index",
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[6],
        "ENTRY_SYMBOL_DUPLICATE",
        lambda: verify_async_provenance(
            _build_entry_object("SafetyEntry", duplicate=True),
            vector[1],
            vector[2],
            vector[3],
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[7],
        "ENTRY_SYMBOL_ALIAS",
        lambda: verify_async_provenance(
            _build_entry_object("SafetyEntry", alias=True),
            vector[1],
            vector[2],
            vector[3],
            vector[4],
        ),
        negative,
    )
    wrong_slot_descriptor = dict(vector[4])
    wrong_slot_descriptor["activation_ordinal"] = 4
    _expect_failure(
        NEGATIVE_MUTATIONS[8],
        "VECTOR_RELOCATION_MISSING",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            vector[3],
            wrong_slot_descriptor,
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[9],
        "VECTOR_FINAL_SLOT",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            _mutate_vector_word(vector[2], ".isr_vector", 3, 0x08000100),
            vector[3],
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[10],
        "ACTIVATION_RELOCATION_TYPE",
        lambda: verify_async_provenance(
            callback[0],
            _mutate_first_relocation_type(callback[1], R_ARM_ABS32),
            callback[2],
            callback[3],
            callback[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[11],
        "ACTIVATION_RELOCATION_TYPE",
        lambda: verify_async_provenance(
            function_pointer[0],
            _mutate_first_relocation_type(
                function_pointer[1],
                R_ARM_THM_CALL,
            ),
            function_pointer[2],
            function_pointer[3],
            function_pointer[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[12],
        "ELF_LTO",
        lambda: verify_async_provenance(
            _build_entry_object("SafetyEntry", lto=True),
            vector[1],
            vector[2],
            vector[3],
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[13],
        "ELF_COMDAT",
        lambda: verify_async_provenance(
            _build_entry_object("SafetyEntry", comdat=True),
            vector[1],
            vector[2],
            vector[3],
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[14],
        "LINKED_SYMBOL_DUPLICATE",
        lambda: verify_async_provenance(
            callback[0],
            callback[1],
            _build_final_elf(
                "SafetyEntry",
                activation_kind="HAL_WEAK_CALLBACK",
                owner_name="DispatchCallback",
                duplicate=True,
            ),
            callback[3],
            callback[4],
        ),
        negative,
    )
    unknown_descriptor = dict(callback[4])
    unknown_descriptor["unexpected"] = True
    _expect_failure(
        NEGATIVE_MUTATIONS[15],
        "DESCRIPTOR_SCHEMA",
        lambda: verify_async_provenance(
            callback[0],
            callback[1],
            callback[2],
            callback[3],
            unknown_descriptor,
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[16],
        "ELF_COMDAT",
        lambda: verify_async_provenance(
            _build_entry_object(
                "SafetyEntry",
                allocated_group_member=True,
            ),
            vector[1],
            vector[2],
            vector[3],
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[17],
        "ELF_COMDAT",
        lambda: verify_async_provenance(
            _build_entry_object(
                "SafetyEntry",
                non_debug_group_member=True,
            ),
            vector[1],
            vector[2],
            vector[3],
            vector[4],
        ),
        negative,
    )
    grouped_entry = _build_entry_object("SafetyEntry", debug_group=True)
    grouped_parsed = parse_arm_elf(grouped_entry, "grouped entry")
    _expect_failure(
        NEGATIVE_MUTATIONS[18],
        "ELF_SYMBOL_INDEX",
        lambda: parse_arm_elf(
            _mutate_group_signature_index(
                grouped_entry,
                len(grouped_parsed.symbols) + 1,
            ),
            "bad group signature",
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[19],
        "ELF_SECTION_INDEX",
        lambda: parse_arm_elf(
            _mutate_group_member_index(
                grouped_entry,
                len(grouped_parsed.sections) + 1,
            ),
            "bad group member",
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[20],
        "ELF_COMDAT",
        lambda: parse_arm_elf(
            _mutate_group_flags(grouped_entry, 2),
            "unknown group flags",
        ),
        negative,
    )

    _expect_failure(
        NEGATIVE_MUTATIONS[21],
        "MAP_ENCODING",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            vector[3] + b"\xff",
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[22],
        "MAP_RETAINED_REGION",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            _replace_map_once(
                vector[3],
                b"Linker script and memory map",
                b"Retained input sections",
            ),
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[23],
        "MAP_PROVIDER_OBJECT",
        lambda: verify_async_provenance(
            callback[0],
            callback[1],
            callback[2],
            _replace_map_once(
                callback[3],
                b"synthetic/entry.o",
                b"synthetic/entry-decoy.o",
            ),
            callback[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[24],
        "MAP_PROVIDER_OBJECT",
        lambda: verify_async_provenance(
            callback[0],
            callback[1],
            callback[2],
            _replace_map_once(
                callback[3],
                b"synthetic/activation.o",
                b"synthetic/activation-decoy.o",
            ),
            callback[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[25],
        "MAP_PROVIDER_OBJECT",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            _replace_map_once(
                vector[3],
                b"synthetic/activation.o",
                b"synthetic/vector-decoy.o",
            ),
            vector[4],
        ),
        negative,
    )
    discarded_provider_map = _replace_map_once(
        vector[3],
        b"synthetic/entry.o",
        b"synthetic/entry-decoy.o",
    )
    discarded_provider_map = _replace_map_once(
        discarded_provider_map,
        b"synthetic/discarded.o",
        b"synthetic/entry.o",
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[26],
        "MAP_PROVIDER_OBJECT",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            discarded_provider_map,
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[27],
        "MAP_PROVIDER_AMBIGUOUS",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            _duplicate_map_contribution(
                vector[3],
                str(vector[4]["entry_object_logical_path"]),
                "synthetic/entry-decoy.o",
            ),
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[28],
        "MAP_SYMBOL_BINDING",
        lambda: verify_async_provenance(
            vector[0],
            vector[1],
            vector[2],
            _replace_map_once(
                vector[3],
                b"0x08000100                SafetyEntry",
                b"0x08000104                SafetyEntry",
            ),
            vector[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[29],
        "FINAL_OWNER_MISSING",
        lambda: verify_async_provenance(
            callback[0],
            callback[1],
            _build_final_elf("SafetyEntry"),
            callback[3],
            callback[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[30],
        "FINAL_ACTIVATION_TARGET",
        lambda: verify_async_provenance(
            callback[0],
            callback[1],
            _mutate_final_symbol_bytes(
                callback[2],
                "DispatchCallback",
                0,
                _encode_thumb_branch(
                    0x08000200,
                    0x08000110,
                    R_ARM_THM_CALL,
                ),
            ),
            callback[3],
            callback[4],
        ),
        negative,
    )
    _expect_failure(
        NEGATIVE_MUTATIONS[31],
        "FINAL_ACTIVATION_TARGET",
        lambda: verify_async_provenance(
            function_pointer[0],
            function_pointer[1],
            _mutate_final_symbol_bytes(
                function_pointer[2],
                "RegisterCallback",
                4,
                struct.pack("<I", 0x08000111),
            ),
            function_pointer[3],
            function_pointer[4],
        ),
        negative,
    )

    _require(
        tuple(positive) == POSITIVE_CHECKS,
        "SELF_TEST",
        "positive check inventory drifted",
    )
    _require(
        tuple(negative) == NEGATIVE_MUTATIONS,
        "SELF_TEST",
        "negative mutation inventory drifted",
    )
    return tuple(positive), tuple(negative)


def build_self_test_summary() -> dict[str, object]:
    """Return a gate-neutral machine-readable self-test summary."""

    positive, negative = run_self_tests()
    return {
        "summarySchemaVersion": 2,
        "toolId": "a0_arm_async_provenance_self_test",
        "verifierId": VERIFIER_ID,
        "verifierVersion": VERIFIER_VERSION,
        "mode": "host_only_synthetic_self_test",
        "status": "implemented_unapproved_provenance_self_test",
        "path": (
            "LTD_MAIN_CPU2/tests/safety/tools/"
            "arm_async_provenance.py"
        ),
        "supportedActivationKinds": list(ACTIVATION_KINDS),
        "positiveChecks": list(positive),
        "negativeMutationCount": len(negative),
        "negativeMutations": list(negative),
        "usesProductArtifacts": False,
        "generatesFormalEvidence": False,
        "changesGateState": False,
    }


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="run deterministic in-memory positive and negative fixtures",
    )
    parser.add_argument(
        "--summary-json",
        action="store_true",
        help="print only the machine-readable self-test summary",
    )
    args = parser.parse_args()
    if not args.self_test:
        parser.error("--self-test is required; formal callers import the API")
    return args


def main() -> int:
    try:
        args = _parse_args()
        summary = build_self_test_summary()
        if args.summary_json:
            print(
                json.dumps(
                    summary,
                    ensure_ascii=False,
                    allow_nan=False,
                    sort_keys=True,
                    separators=(",", ":"),
                )
            )
        else:
            print(
                "ARM async provenance self-test passed: "
                f"{len(POSITIVE_CHECKS)} positive checks and "
                f"{len(NEGATIVE_MUTATIONS)} negative mutations; "
                "synthetic only; gate state unchanged"
            )
        return 0
    except ProvenanceError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1


__all__ = (
    "ACTIVATION_KINDS",
    "ElfProgramHeader",
    "ElfRelocation",
    "ElfSection",
    "ElfSymbol",
    "ParsedArmElf",
    "ParsedGnuLdMap",
    "ProvenanceError",
    "VERIFIER_ID",
    "VERIFIER_VERSION",
    "build_self_test_summary",
    "build_synthetic_fixture",
    "parse_arm_elf",
    "parse_gnu_ld_map",
    "run_self_tests",
    "verify_async_provenance",
)


if __name__ == "__main__":
    raise SystemExit(main())
