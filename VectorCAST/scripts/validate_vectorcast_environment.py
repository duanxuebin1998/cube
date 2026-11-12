"""Import, execute and verify a complete named VectorCAST test specification."""

from __future__ import annotations

import argparse
import csv
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from validate_deadline_migration import run_vectorcast


SERIALIZED_FEATURES = {
    'C_DIRECT_ARRAY_INDEXING', 'CPP_CLASS_OBJECT_REVISION', 'MULTIPLE_UUT_SUPPORT',
    'REMOVED_CL_PREFIX', 'MIXED_CASE_NAMES', 'STATIC_HEADER_FUNCS_IN_UUTS',
    'VCAST_MAIN_NOT_RENAMED',
}


class NativeScriptTypes:
    def __init__(self, parameter_file, type_file):
        parameters = ET.parse(parameter_file).getroot()
        self.types = {item.attrib['typeid']: item for item in ET.parse(type_file).getroot().findall('type')}
        self.parameters = {}
        for unit in parameters.findall('unit'):
            for function in unit.findall('subprog'):
                for parameter in function.findall('param'):
                    key = (unit.attrib['name'], function.attrib['name'], parameter.attrib['name'])
                    if key in self.parameters and self.parameters[key] != parameter.attrib['typeid']:
                        raise ValueError('Ambiguous native parameter ' + str(key))
                    self.parameters[key] = parameter.attrib['typeid']

    def canonical_assignment(self, path, value):
        parts = path.split('.', 2)
        if len(parts) != 3:
            raise ValueError('Unsupported assignment path ' + path)
        unit, function, members = parts
        segments = members.split('.')
        first = re.fullmatch(r'(\*?)(\w+)((?:\[\d+\])*)', segments[0])
        if first is None:
            raise ValueError('Unsupported parameter path ' + path)
        type_id = self.parameters.get((unit, function, first[2]))
        if type_id is None:
            raise ValueError('Unknown native parameter ' + path)
        parameter_type = self.types[type_id]
        if first[1] and first[3] and parameter_type.attrib['typetype'] == 'STR_ING' and parameter_type.attrib.get('string_type_type') == 'ACCE_SS':
            element = self.types[parameter_type.attrib['pointer_type']]
            if element.attrib['typetype'] == 'UNSIGNED_CHAR':
                segments[0] = first[2] + first[3]
                path = unit + '.' + function + '.' + '.'.join(segments)
        elif first[1] and first[3] and parameter_type.attrib['typetype'] == 'ACCE_SS':
            element = self.types[parameter_type.attrib['pointer_type']]
            limits = element.find('range_data')
            indexed_record_member = element.attrib['typetype'] == 'REC_ORD' and len(segments) > 1
            indexed_uint32 = (element.attrib['typetype'] == 'UN_SIGNED' and len(segments) == 1 and
                              limits is not None and limits.attrib.get('min') == '0' and
                              limits.attrib.get('max') == '4294967295')
            indexed_uint16 = (element.attrib['typetype'] == 'UNSIGNED_SHORT' and len(segments) == 1 and
                              limits is not None and limits.attrib.get('min') == '0' and
                              limits.attrib.get('max') == '65535')
            if indexed_record_member or indexed_uint32 or indexed_uint16:
                segments[0] = first[2] + first[3]
                path = unit + '.' + function + '.' + '.'.join(segments)
        for index, segment in enumerate(segments):
            match = re.fullmatch(r'\*?(\w+)((?:\[\d+\])*)', segment)
            if match is None:
                raise ValueError('Unsupported member path ' + path)
            if index:
                record = self.types[type_id]
                member = record.find("field[@name='%s']" % match[1])
                if member is None:
                    raise ValueError('Unknown native record member ' + path)
                type_id = member.attrib['typeid']
            for _ in re.findall(r'\[\d+\]', match[2]):
                array = self.types[type_id]
                element_id = array.attrib.get('array_type', array.attrib.get('pointer_type'))
                if element_id is None:
                    raise ValueError('Indexing non-array native type ' + path)
                type_id = element_id
        native_type = self.types[type_id]
        if value == '<<null>>' and (native_type.attrib['typetype'] == 'AR_RAY' or
                                  native_type.attrib.get('string_type_type') == 'AR_RAY'):
            raise ValueError('Native fixed-array parameter cannot represent NULL at ' + path)
        if native_type.attrib['typetype'] == 'ENUMERATION':
            choices = {item.attrib['value']: item.attrib['constant'] for item in native_type.findall('enum')}
            if value in choices:
                value = str(int(choices[value], 0))
            elif re.fullmatch(r'[+-]?\d+', value):
                value = str(int(value, 10))
            else:
                raise ValueError('Unknown enum expression at ' + path)
        return path, value


def expand_native_range(path):
    match = re.search(r'\[(\d+)\.\.(\d+)\]', path)
    if match is None:
        return [path]
    first, last = map(int, match.groups())
    if last < first or last - first > 100000:
        raise ValueError('Unsupported native array range ' + path)
    expanded = []
    for index in range(first, last + 1):
        expanded.extend(expand_native_range(path[:match.start()] + '[' + str(index) + ']' + path[match.end():]))
    return expanded


def canonical_script(script, native_types):
    features = set()
    cases = {}
    current = None
    unit = None
    function = None
    lines = iter(script.splitlines())
    for original_line in lines:
        line = original_line.strip()
        if not line or line.startswith('--'):
            continue
        directive, separator, payload = line.partition(':')
        if directive == 'TEST.SCRIPT_FEATURE':
            if current is not None or not separator or payload not in SERIALIZED_FEATURES:
                raise ValueError('Unsupported script feature ' + line)
            if payload in features:
                raise ValueError('Duplicate script feature ' + payload)
            features.add(payload)
        elif directive in ('TEST.UNIT', 'TEST.SUBPROGRAM'):
            if current is not None or not separator or not payload:
                raise ValueError('Invalid unit/subprogram context ' + line)
            if directive == 'TEST.UNIT':
                unit = payload
            else:
                function = payload
        elif line in ('TEST.NEW', 'TEST.REPLACE'):
            if current is not None or function is None or (unit is None and function != '<<COMPOUND>>'):
                raise ValueError('Invalid definition boundary ' + line)
            current = {'unit': '' if function == '<<COMPOUND>>' else unit,
                       'function': function, 'name': None, 'items': {}, 'slots': []}
        elif line == 'TEST.END':
            if current is None or not current['name'] or current['name'] in cases:
                raise ValueError('Empty or duplicate case name')
            cases[current['name']] = current
            current = None
        elif current is None:
            raise ValueError('Unsupported script item outside definition ' + line)
        elif directive == 'TEST.NAME':
            if current['name'] is not None or not separator or not payload.strip():
                raise ValueError('Empty or repeated case name')
            current['name'] = payload.strip()
        elif directive == 'TEST.COMPOUND_ONLY' and not separator:
            key = ('COMPOUND_ONLY', '')
            if key in current['items']:
                raise ValueError('Duplicate compound-only flag')
            current['items'][key] = True
        elif directive == 'TEST.SLOT' and separator:
            slot = next(csv.reader([payload], skipinitialspace=True, strict=True))
            if len(slot) != 5 or slot[0] != str(len(current['slots']) + 1):
                raise ValueError('Unsupported compound slot ' + line)
            current['slots'].append(tuple(slot))
        elif directive in ('TEST.VALUE', 'TEST.EXPECTED') and separator:
            path, delimiter, value = payload.partition(':')
            if not delimiter:
                raise ValueError('Missing assignment value ' + line)
            for expanded in expand_native_range(path):
                normalized_path, normalized_value = native_types.canonical_assignment(expanded, value)
                category = directive + '.ALLOCATION' if re.fullmatch(r'<<malloc \d+>>', normalized_value) else directive
                key = (category, normalized_path)
                if key in current['items']:
                    raise ValueError('Duplicate or overlapping assignment ' + str(key))
                current['items'][key] = normalized_value
        elif directive in ('TEST.VALUE_USER_CODE', 'TEST.EXPECTED_USER_CODE') and separator:
            ending = 'TEST.END_' + directive.removeprefix('TEST.') + ':'
            body = []
            for code_line in lines:
                if code_line == ending:
                    break
                body.append(code_line)
            else:
                raise ValueError('Unclosed user code ' + line)
            key = (directive, payload)
            if key in current['items']:
                raise ValueError('Duplicate user code ' + line)
            current['items'][key] = '\n'.join(body)
        else:
            raise ValueError('Unsupported script configuration item ' + line)
    if current is not None or not cases:
        raise ValueError('Incomplete or empty test specification')
    return features, cases


def verify_loaded_script(requested, loaded, parameter_file, type_file):
    native_types = NativeScriptTypes(parameter_file, type_file)
    original_features, original_cases = canonical_script(requested, native_types)
    loaded_features, loaded_cases = canonical_script(loaded, native_types)
    if not original_features <= loaded_features:
        raise ValueError('Loaded script lost requested feature declarations')
    if original_cases.keys() != loaded_cases.keys():
        raise ValueError('Loaded definition names differ, including compound-only definitions')
    for name, original in original_cases.items():
        actual = loaded_cases[name]
        if original != actual:
            if original['items'] != actual['items']:
                changed = sorted(set(original['items']) | set(actual['items']))
                detail = next(key for key in changed if original['items'].get(key) != actual['items'].get(key))
                raise ValueError('Loaded configuration differs in ' + name + ' ' + str(detail))
            raise ValueError('Loaded context or compound slots differ in ' + name)
    return {'definitionCount': len(original_cases),
            'serializedFeatureAdditions': sorted(loaded_features - original_features),
            'allConfigurationItemsEquivalent': True}


def case_names(script: str) -> set[str]:
    names = []
    for block in re.findall(r"^TEST.NEW\s*$([\s\S]*?)^TEST.END\s*$", script, re.M):
        if "TEST.COMPOUND_ONLY" in block:
            continue
        match = re.search(r"^TEST.NAME:(.+)$", block, re.M)
        if match is None:
            raise ValueError("Test definition has no name")
        names.append(match[1].strip())
    if not names or any(not name for name in names) or len(names) != len(set(names)):
        raise ValueError("Executable case names must be nonempty and unique")
    return set(names)


def verify_execution(output: str, names: set[str]) -> None:
    results = re.findall(r"^\s*\[\s*(PASS|FAIL)\s*\].* - (\S+)\s*$", output, re.M)
    scenarios = [(status, name) for status, name in results if name in names]
    if len(scenarios) != len(names) or {name for _, name in scenarios} != names:
        raise ValueError("Executed names differ from the complete test specification")
    if any(status != "PASS" for status, _ in results):
        raise ValueError("One or more VectorCAST scenarios failed")


def import_script_text(script: str, existing: set[str]) -> str:
    def replace_definition(match: re.Match[str]) -> str:
        block = match[0]
        name = re.search(r"^TEST.NAME:(.+)$", block, re.M)
        if name is not None and name[1].strip() in existing:
            return block.replace("TEST.NEW", "TEST.REPLACE", 1)
        return block

    return re.sub(r"^TEST.NEW\s*$[\s\S]*?^TEST.END\s*$", replace_definition, script, flags=re.M)


def report_metrics(path: Path, cases: int, comparisons: int) -> dict[str, str]:
    text = path.read_text(encoding="utf-8")
    metrics = {}
    for name in ("testcases", "expecteds", "statements", "branches"):
        cell = re.search(r'id="overall-results-' + name + r'">([^<]+)</td>', text)
        if cell is None:
            raise ValueError("Native full report is missing metric " + name)
        metrics[name] = cell[1].strip()
    if metrics["testcases"] != f"{cases} / {cases} PASS":
        raise ValueError("Native report scenario count or result differs")
    if metrics["expecteds"] != f"{comparisons} / {comparisons} PASS":
        raise ValueError("Native report comparison count or result differs")
    return metrics


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment", required=True)
    parser.add_argument("--build-directory", required=True, type=Path)
    parser.add_argument("--test-script", required=True, type=Path)
    parser.add_argument("--expected-cases", required=True, type=int)
    parser.add_argument("--expected-comparisons", required=True, type=int)
    parser.add_argument("--report-directory", required=True, type=Path)
    parser.add_argument("--input", action="append", default=[], type=Path)
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    work = args.build_directory.resolve()
    reports = args.report_directory.resolve()
    script = args.test_script.resolve()
    work.relative_to(repo / "VectorCAST/CUBE_UnitTests/build")
    reports.relative_to(repo / "VectorCAST/reports")
    script.relative_to(repo / "VectorCAST")
    if args.expected_cases <= 0 or args.expected_comparisons <= 0:
        raise ValueError("Acceptance counts must be positive")
    names = case_names(script.read_text(encoding="utf-8"))
    if len(names) != args.expected_cases:
        raise ValueError("Predeclared scenario count differs from the test specification")
    parameter_file = (work / args.environment / "param.xml").resolve()
    type_file = (work / args.environment / "types.xml").resolve()
    parameter_file.relative_to(work)
    type_file.relative_to(work)
    paths = [script, work / "CCAST_.CFG", parameter_file, type_file, Path(__file__).resolve(),
             repo / "VectorCAST/scripts/validate_deadline_migration.py",
             *[path.resolve() for path in args.input]]
    inputs = {path.relative_to(repo).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
              for path in paths}
    reports.mkdir(parents=True, exist_ok=False)
    os.environ["VECTORCAST_DIR"] = "C:/VCAST"
    os.environ["PATH"] = "C:/VCAST;C:/VCAST/MinGW/bin;" + os.environ["PATH"]
    record = {"environment": args.environment, "state": "running", "inputs": inputs,
              "expectedCases": args.expected_cases, "expectedComparisons": args.expected_comparisons,
              "expectedNames": sorted(names), "startedAt": datetime.now(timezone.utc).isoformat(),
              "python": {"path": sys.executable, "version": sys.version},
              "tools": {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                        for path in (Path("C:/VCAST/clicast.exe"), Path("C:/VCAST/MinGW/bin/gcc.exe"))},
              "compilerVersion": subprocess.check_output(["C:/VCAST/MinGW/bin/gcc.exe", "--version"],
                                                          encoding="utf-8"),
              "environmentVariables": {key: os.environ[key] for key in ("VECTORCAST_DIR", "PATH")}}
    try:
        run_vectorcast(["-e", args.environment, "TESt", "Script", "Create",
                       str(reports / "before-import.tst")], work, reports / "before-import.log", 0)
        existing = set(re.findall(r"^TEST.NAME:(.+)$",
                                  (reports / "before-import.tst").read_text(encoding="utf-8"), re.M))
        import_script = reports / "import-script.tst"
        import_script.write_text(import_script_text(script.read_text(encoding="utf-8"), existing),
                                 encoding="utf-8")
        output = run_vectorcast(["-e", args.environment, "TESt", "Script", "Run", str(import_script)],
                                work, reports / "import.log", 0)
        if re.search(r"^\(E\)", output, re.M) or "value ignored" in output.lower():
            raise ValueError("VectorCAST ignored or rejected test data during import")
        run_vectorcast(["-e", args.environment, "TESt", "Script", "Create",
                       str(reports / "loaded.tst")], work, reports / "loaded-export.log", 0)
        record["loadedIdentityBeforeExecution"] = verify_loaded_script(
            script.read_text(encoding="utf-8"),
            (reports / "loaded.tst").read_text(encoding="utf-8"), parameter_file, type_file)
        output = run_vectorcast(["-e", args.environment, "EXecute", "All",
                                 str(reports / "execution.html")], work, reports / "execution.log", 0)
        verify_execution(output, names)
        run_vectorcast(["-e", args.environment, "Reports", "Custom", "Full",
                       str(reports / "full-report.html")], work, reports / "report.log", 0)
        record["metrics"] = report_metrics(reports / "full-report.html", args.expected_cases,
                                            args.expected_comparisons)
        run_vectorcast(["-e", args.environment, "TESt", "Script", "Create",
                       str(reports / "exported.tst")], work, reports / "export.log", 0)
        if case_names((reports / "exported.tst").read_text(encoding="utf-8")) != names:
            raise ValueError("Exported executable case names differ")
        record["loadedIdentityAfterExecution"] = verify_loaded_script(
            script.read_text(encoding="utf-8"),
            (reports / "exported.tst").read_text(encoding="utf-8"), parameter_file, type_file)
        for name, digest in inputs.items():
            if hashlib.sha256((repo / name).read_bytes()).hexdigest() != digest:
                raise ValueError("Input changed during validation " + name)
        record["state"] = "PASS"
    except Exception as error:
        record["state"] = "INCOMPLETE_OR_FAILED"
        record["error"] = str(error)
        raise
    finally:
        record["finishedAt"] = datetime.now(timezone.utc).isoformat()
        record["artifacts"] = {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                               for path in reports.iterdir() if path.is_file()}
        (reports / "results.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    print(f"{args.environment}: {args.expected_cases} scenarios / {args.expected_comparisons} comparisons PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
