"""Extract controlled requirement identifiers for case-level trace review."""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
import zipfile


NAMESPACES = {"w": "http://schemas.openxmlformats.org/wordprocessingml/2006/main"}


def paragraph_text(node: ET.Element) -> str:
    return "".join(part.text or "" for part in node.findall(".//w:t", NAMESPACES))


def main() -> None:
    repo = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=(
        repo / "docs/06_SIL功能安全认证/07_北德SIL认证文件/2-13 软件安全需求规范 SWSR_DSM_V1.0.docx"))
    args = parser.parse_args()
    source = args.source.resolve()
    source.relative_to(repo / "docs")
    with zipfile.ZipFile(source) as package:
        document = ET.fromstring(package.read("word/document.xml"))

    requirements = {}
    for index, paragraph in enumerate(document.findall(".//w:p", NAMESPACES)):
        text = paragraph_text(paragraph)
        match = re.fullmatch(r"\[R\]\s*(SWSR-DSM-\d+)[：:]\s*(.+)", text)
        if match:
            requirements.setdefault(match[1], []).append({
                "statement": match[2],
                "origin": {"kind": "normative_paragraph", "zeroBasedParagraphIndex": index},
            })

    for index, row in enumerate(document.findall(".//w:tr", NAMESPACES)):
        cells = [paragraph_text(cell) for cell in row.findall("w:tc", NAMESPACES)]
        if len(cells) >= 2 and re.fullmatch(r"SWSR-DSM-\d+", cells[0]):
            requirements.setdefault(cells[0], []).append({
                "statement": cells[1],
                "origin": {"kind": "diagnostic_table_row", "zeroBasedTableRowIndex": index,
                           "otherCells": cells[2:]},
            })

    if not requirements:
        raise ValueError("No normative requirement identifiers were extracted")
    records = []
    for identifier, statements in sorted(requirements.items()):
        records.append({
            "id": identifier,
            "statementsAndOrigins": statements,
            "multipleDifferentStatements": len({item["statement"] for item in statements}) > 1,
            "cpu2Applicability": "REVIEW_PENDING",
            "caseLevelTrace": "REVIEW_PENDING",
            "approvalEvidence": "Not established by text extraction",
            "verificationStatus": "NOT_DETERMINED_BY_THIS_INDEX",
        })

    output = {
        "subject": "CPU2 safety requirement traceability input index",
        "recordedAtUtc": datetime.now(timezone.utc).isoformat(),
        "source": source.relative_to(repo).as_posix(),
        "sourceSha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "method": "Explicit [R] paragraphs and exact diagnostic-table identifiers",
        "requirementCount": len(records),
        "interpretation": "Identifiers and text are indexed. Applicability, test sufficiency and approval remain separate review activities.",
        "requirements": records,
        "componentMappingCandidates": [
            {"requirement": "SWSR-DSM-010", "components": ["Profile registry and admission"],
             "aspect": "Consumer rejection of unadmitted or inconsistent contracts",
             "remaining": "Approved endpoint/Profile/function baseline and complete start path"},
            {"requirement": "SWSR-DSM-012", "components": ["Frame", "DM4 Profile", "Monitor"],
             "aspect": "Component checks of complete-frame metadata, payload and snapshot invalidation",
             "remaining": "Combined production receive path and all acceptance conditions"},
            {"requirement": "SWSR-DSM-022", "components": ["Monitor", "Input snapshot"],
             "aspect": "Snapshot freshness, session identity and coherent input",
             "remaining": "Motion, position, limits, SPI deadlines and stop confirmation"},
            {"requirement": "SWSR-DSM-023", "components": ["Monitor", "Result content"],
             "aspect": "Snapshot fields, generation and integrity checks",
             "remaining": "Publication ownership, concurrency/interleaving and consistent external readers"},
            {"requirement": "SWSR-DSM-024", "components": ["Monitor invalidation"],
             "aspect": "Local invalidation and retained failure reason",
             "remaining": "Motion inhibition, physical outputs, STOP_STREAM, silence and complete2second response"},
            {"requirement": "SWSR-DSM-040", "components": ["Frame", "Monitor"],
             "aspect": "Receive checks and independent numeric timeout boundaries",
             "remaining": "Control transactions, unique endpoint and integrated timeout supervision"},
            {"requirement": "SWSR-DSM-041", "components": ["DM4 Profile", "Input snapshot", "Monitor"],
             "aspect": "Data shape, status, counters and age",
             "remaining": "Complete live acquisition and use path"},
            {"requirement": "SWSR-DSM-044", "components": ["Configuration snapshot and source"],
             "aspect": "In-memory configuration identity and semantic validation",
             "remaining": "FRAM copies/readback, SIL parameter write exclusion and restart checks"},
        ],
    }
    (repo / "VectorCAST/inventory/cpu2-safety-requirements-index.json").write_text(
        json.dumps(output, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"requirements": len(records), "conflictingIdentifiers": [
        record["id"] for record in records if record["multipleDifferentStatements"]]}))


if __name__ == "__main__":
    main()
