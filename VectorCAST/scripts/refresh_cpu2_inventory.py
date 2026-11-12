"""Record CPU2 source identities and lexical function candidates for review."""

from __future__ import annotations

from collections import Counter
import hashlib
import json
from pathlib import Path
import re


def source_text(data: bytes) -> tuple[str, str]:
    for encoding in ("utf-8-sig", "cp936", "gb18030"):
        try:
            return data.decode(encoding), encoding
        except UnicodeDecodeError:
            continue
    raise ValueError("Source encoding could not be decoded")


def function_candidates(text: str) -> list[dict]:
    mask = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'', re.S)
    masked = mask.sub(lambda match: "".join("\n" if char == "\n" else " "
                                            for char in match.group()), text)
    masked = re.sub(r"^[ \t]*#(?:[^\n]*\\\n)*[^\n]*",
                    lambda match: "".join("\n" if char == "\n" else " "
                                          for char in match.group()), masked, flags=re.M)
    depth = 0
    depths = []
    for char in masked:
        depths.append(depth)
        depth += (char == "{") - (char == "}")
    pattern = re.compile(r"\b([A-Za-z_]\w*)\s*\([^;{}]*\)\s*\{")
    functions = []
    for match in pattern.finditer(masked):
        if depths[match.start()] == 0 and match.group(1) not in {"if", "for", "while", "switch"}:
            functions.append({"name": match.group(1), "line": masked.count("\n", 0, match.start()) + 1,
                              "reviewStatus": "lexical_candidate_pending_parser_review"})
    return functions


def main() -> None:
    repo = Path(__file__).resolve().parents[2]
    source_root = repo / "LTD_MAIN_CPU2"
    files = []
    for path in sorted(source_root.rglob("*")):
        if not path.is_file() or path.suffix.lower() not in {".c", ".h", ".s"}:
            continue
        rel = path.relative_to(source_root)
        data = path.read_bytes()
        text, encoding = source_text(data)
        category = "authored"
        if rel.parts[0] == "Drivers":
            category = "vendor_dependency"
        elif rel.parts[0] == "Core":
            category = "generated_mixed_review_required"
        elif rel.parts[0] == "tests":
            category = "test_or_candidate"
        files.append({"path": str(path.relative_to(repo)).replace("\\", "/"),
                      "sha256": hashlib.sha256(data).hexdigest(), "encoding": encoding,
                      "category": category,
                      "functions": function_candidates(text) if category != "vendor_dependency" else [],
                      "testStatus": "pending_execution_mapping"})
    document = {"subject": "CPU2", "scope": "C, header and assembly files under LTD_MAIN_CPU2",
                "functionExtraction": "Lexical candidates require parser/manual review, includes inactive variants",
                "files": files, "counts": dict(Counter(row["category"] for row in files))}
    output = repo / "VectorCAST/inventory"
    output.mkdir(exist_ok=True)
    (output / "cpu2-source-inventory.json").write_text(
        json.dumps(document, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"files": len(files), "counts": document["counts"],
                      "functionCandidates": sum(len(row["functions"]) for row in files)}))


if __name__ == "__main__":
    main()
