"""Normally imported R2 guard. No compiler, CLI, runtime extraction or SUT calls."""
import hashlib
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from vectorcast_script import NativeScriptTypes, canonical_script, expand_native_range

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PARAMETER_FILE = ROOT / 'VectorCAST/CUBE_UnitTests/build/25776612/CPU2_SAFETY_SNAPSHOTS/param.xml'
DEFAULT_TYPE_FILE = DEFAULT_PARAMETER_FILE.with_name('types.xml')

WRITABLE_GLOBALS = {'safety_config_source': {
    'g_safety_config_source_revision','g_safety_config_source_revision_exhausted',
    'g_safety_config_source_staged','g_safety_config_source_active','g_safety_config_source'}}
READ_BYTE_LIMITS = {
    'safety_config_source.SafetyConfigSource_CaptureWithMeasurement.out_source':304,
    'safety_config_source.SafetyConfigSource_CaptureWithMeasurement.out_snapshot':60,
    'safety_input_snapshot.SafetyInputSnapshot_Build.out_snapshot':240}


class StrictGlobalTypes(NativeScriptTypes):
    def __init__(self, parameter_file=DEFAULT_PARAMETER_FILE, type_file=DEFAULT_TYPE_FILE):
        super().__init__(parameter_file,type_file)
        self.globals = {}
        self.unit_functions = {}
        for unit in ET.parse(parameter_file).getroot().findall('unit'):
            unit_name = unit.attrib['name']
            if unit_name in self.unit_functions:
                raise ValueError('Duplicate Native unit declaration')
            self.unit_functions[unit_name] = {item.attrib['name'] for item in unit.findall('subprog')}
            indexes = set()
            for declaration in unit.findall('global'):
                key = (unit_name,declaration.attrib['name'])
                index = declaration.attrib['index']
                if key in self.globals or index in indexes or not index.isdecimal() or int(index)<1:
                    raise ValueError('Duplicate Native global declaration')
                if declaration.attrib['typeid'] not in self.types:
                    raise ValueError('Unknown Native global type identity')
                indexes.add(index)
                self.globals[key] = declaration.attrib

    def writable_type(self,type_id,attributes=None):
        record = self.types[type_id]
        attributes = attributes or {}
        text = record.attrib.get('typemark','')+' '+record.attrib.get('unsupported_type_qualifier','')
        if (re.search(r'\bconst\b',text) or attributes.get('const_qualified')=='1' or
            any(attributes.get(key) in {'1','true','TRUE'} for key in ['readonly','read_only','c_const'])):
            raise ValueError('Readonly Native global/member')
        if record.attrib['typetype']=='NOT_SUPPORTED':
            raise ValueError('Unsupported Native global type')
        return record

    def global_assignment(self,path,value):
        parts = path.split('.',2)
        if len(parts)!=3 or parts[1]!='<<GLOBAL>>':
            raise ValueError('Malformed Native global path')
        unit,_,member_path = parts
        members = member_path.split('.')
        root = re.fullmatch(r'(\w+)((?:\[\d+\])*)',members[0])
        if root is None or (unit,root[1]) not in self.globals:
            raise ValueError('Unknown Native global')
        declaration = self.globals[(unit,root[1])]
        type_id = declaration['typeid']
        self.writable_type(type_id,declaration)
        if root[1] not in WRITABLE_GLOBALS.get(unit,set()):
            raise ValueError('Global outside reviewed mutable scope')
        for member_index,segment in enumerate(members):
            match = re.fullmatch(r'(\w+)((?:\[\d+\])*)',segment)
            if match is None:
                raise ValueError('Unsupported Native global member syntax')
            if member_index:
                parent = self.writable_type(type_id)
                if parent.attrib['typetype']!='REC_ORD':
                    raise ValueError('Global member access on non-record')
                fields = [field for field in parent.findall('field') if field.attrib['name']==match[1]]
                if len(fields)!=1:
                    raise ValueError('Unknown/ambiguous Native global member')
                type_id = fields[0].attrib['typeid']
                self.writable_type(type_id,fields[0].attrib)
            for index_text in re.findall(r'\[(\d+)\]',match[2]):
                parent = self.writable_type(type_id)
                if parent.attrib['typetype']!='AR_RAY':
                    raise ValueError('Global indexing requires actual fixed array')
                sizes = parent.find('range_data')
                size_match = re.fullmatch(r'(\d+)%%',sizes.attrib.get('size','')) if sizes is not None else None
                if size_match is None or int(index_text)>=int(size_match[1]):
                    raise ValueError('Global array index out of bounds')
                type_id = parent.attrib['array_type']
                self.writable_type(type_id)
        scalar = self.writable_type(type_id)
        if scalar.attrib['typetype'] not in {'UN_SIGNED','UNSIGNED_CHAR','INT_EGER','ENUMERATION'}:
            raise ValueError('Global assignment requires supported scalar leaf '+path+' '+scalar.attrib['typetype'])
        if scalar.attrib['typetype']=='ENUMERATION':
            enums = {item.attrib['value']:item.attrib['constant'] for item in scalar.findall('enum')}
            value = enums.get(value,value)
        if not re.fullmatch(r'[+-]?(?:0[xX][0-9a-fA-F]+|\d+)',value):
            raise ValueError('Global initial/expected value must be exact integer')
        number = int(value,16 if value.lstrip('+-').lower().startswith('0x') else 10)
        limits = scalar.find('range_data')
        if limits is None or not int(limits.attrib['min'])<=number<=int(limits.attrib['max']):
            raise ValueError('Global integer outside actual Native type range')
        return path,str(number)

    def canonical_assignment(self,path,value):
        if '.<<GLOBAL>>.' in path:
            return self.global_assignment(path,value)
        return super().canonical_assignment(path,value)


def read_only_expected_code(path,body,unit,function):
    if not path.startswith(unit+'.'+function+'.'):
        raise ValueError('Cross-unit/function expected user-code target')
    expression = body.strip()
    if not expression.startswith('{{') or not expression.endswith('}}'):
        raise ValueError('New global-bearing script requires read-only expected expression')
    expression = expression[2:-2].strip()
    simple = re.fullmatch(r'<<([^<>]+)>>\s*==\s*([01])',expression)
    if simple and path==unit+'.'+function+'.return' and simple[1]==path:
        return
    limit = READ_BYTE_LIMITS.get(path)
    if limit is None:
        raise ValueError('Unsupported expected user-code shape in global-bearing script')
    terms = re.split(r'\s*&&\s*',expression)
    indexes = []
    pattern = r'\(\(\(const unsigned char \*\)<<'+re.escape(path)+r'>>\)\[(\d+)\] == 0U\)'
    for term in terms:
        match = re.fullmatch(pattern,term.strip())
        if match is None:
            raise ValueError('Expected user code must contain bounded byte reads only')
        indexes.append(int(match[1]))
    if indexes!=list(range(limit)):
        raise ValueError('Incomplete/duplicate/out-of-bounds zero-byte predicate')


def strict_script(script,types=None):
    types = types or StrictGlobalTypes()
    has_globals = '.<<GLOBAL>>.' in script
    unit = None
    function = None
    active = False
    lines = iter(script.splitlines())
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith('--'):
            continue
        key,_,payload = line.partition(':')
        if key=='TEST.UNIT':
            unit = payload
        elif key=='TEST.SUBPROGRAM':
            function = payload
        elif line in {'TEST.NEW','TEST.REPLACE'}:
            active = True
        elif line=='TEST.END':
            active = False
        elif key in {'TEST.VALUE','TEST.EXPECTED'} and '.<<GLOBAL>>.' in payload:
            global_path,separator,value = payload.partition(':')
            if not active or not separator or global_path.split('.',1)[0]!=unit:
                raise ValueError('Cross-unit or out-of-case Native global')
            if function not in types.unit_functions.get(unit,set()):
                raise ValueError('Unknown case context for Native global')
            for expanded in expand_native_range(global_path):
                types.global_assignment(expanded,value)
        elif key in {'TEST.VALUE_USER_CODE','TEST.EXPECTED_USER_CODE'}:
            ending = 'TEST.END_'+key.removeprefix('TEST.')+':'
            code = []
            for code_line in lines:
                if code_line==ending:
                    break
                code.append(code_line)
            else:
                raise ValueError('Unclosed Native user code')
            if has_globals:
                if key=='TEST.VALUE_USER_CODE' or '.<<GLOBAL>>.' in payload:
                    raise ValueError('Global-bearing scripts do not permit imperative/global user code')
                types.canonical_assignment(payload,'0')
                read_only_expected_code(payload,'\n'.join(code),unit,function)
    return canonical_script(script,types)



INTEGER_TYPES = {
    "INT_EGER", "UN_SIGNED", "UNSIGNED_CHAR", "SIGNED_CHAR", "CHAR_ACTER",
    "SHORT_INT", "UNSIGNED_SHORT", "LONG_INT", "UNSIGNED_LONG",
    "LONG_LONG", "UNSIGNED_LONG_LONG",
}
INTEGER_TEXT = re.compile(r"[+-]?(?:0[xX][0-9a-fA-F]+|\d+)")
ALLOCATION_TEXT = re.compile(r"<<malloc (\d+)>>")
ENUM_PROOF_PATH = ROOT / "VectorCAST/reports/cpu2-batch4-20261106/prepared-next-batch/typed-global-binding-r2/relocated-enum-representation-proof.json"
ENUM_PROOF_SHA256 = "abf9307a95a0134c740f89eb1a58f91cb65021b7e6a2719e69400e0c1e6d98cc"


def exact_integer(text):
    if not INTEGER_TEXT.fullmatch(text):
        raise ValueError("Scalar requires an exact integer literal")
    return int(text, 16 if text.lstrip("+-").lower().startswith("0x") else 10)


def pointer_type(node):
    return node.attrib.get("typetype") == "ACCE_SS" or (
        node.attrib.get("typetype") == "STR_ING" and node.attrib.get("string_type_type") == "ACCE_SS")


def array_type(node):
    return node.attrib.get("typetype") == "AR_RAY" or (
        node.attrib.get("typetype") == "STR_ING" and node.attrib.get("string_type_type") == "AR_RAY")


class HardenedGlobalTypes(StrictGlobalTypes):
    def __init__(self, parameter_file=DEFAULT_PARAMETER_FILE, type_file=DEFAULT_TYPE_FILE,
                 enum_policy_file=ENUM_PROOF_PATH, enum_policy_sha256=ENUM_PROOF_SHA256):
        super().__init__(parameter_file, type_file)
        self.parameter_file = Path(parameter_file)
        self.type_file = Path(type_file)
        self.enum_policy_file = Path(enum_policy_file) if enum_policy_file is not None else None
        self.enum_policy_sha256 = enum_policy_sha256

    def writable_type(self, type_id, attributes=None):
        node = super().writable_type(type_id, attributes)
        flags = node.attrib
        if (flags.get("const_qualified") == "1" or
                any(flags.get(key) in {"1", "true", "TRUE"} for key in ("readonly", "read_only", "c_const"))):
            raise ValueError("Readonly Native global type is unsupported for VALUE and EXPECTED")
        return node

    def native_int_limits(self):
        limits = set()
        for node in self.types.values():
            if node.attrib.get("typetype") == "INT_EGER" and node.attrib.get("typemark") == "int":
                data = node.find("range_data")
                if data is not None:
                    limits.add((int(data.attrib["min"]), int(data.attrib["max"])))
        if limits != {(-2147483648, 2147483647)}:
            raise ValueError("Allocation count requires actual Native signed32 int metadata")
        return next(iter(limits))

    def proved_enum_limits(self, node):
        if self.enum_policy_file is None:
            raise ValueError("Non-enumerator numeric input requires reviewed per-type representation proof")
        try:
            raw = self.enum_policy_file.read_bytes()
            if hashlib.sha256(raw).hexdigest() != self.enum_policy_sha256:
                raise ValueError("Enum representation sidecar identity differs")
            proof = json.loads(raw)
            policy = proof["enumPolicies"].get(node.attrib["typeid"])
            if policy is None:
                raise ValueError("This enum type has no numeric representation proof")
            if hashlib.sha256(ET.tostring(node)).hexdigest() != policy["nodeSha256"]:
                raise ValueError("Enum node differs from its per-type proof")
            inputs = proof["inputFingerprints"]
            for path, expected in inputs.items():
                if hashlib.sha256(Path(path).read_bytes()).hexdigest() != expected:
                    raise ValueError("Enum proof compiler/header/source/configuration identity differs")
            for actual, bound in ((self.parameter_file, proof["parameterXml"]), (self.type_file, proof["typeXml"])):
                if hashlib.sha256(actual.read_bytes()).hexdigest() != inputs[bound]:
                    raise ValueError("Actual Native XML differs from enum proof metadata")
            for run in proof["objectOnlyRuns"]:
                argv_sha = hashlib.sha256(json.dumps(run["argv"], ensure_ascii=False, separators=(",", ":")).encode()).hexdigest()
                if argv_sha != run["argvSha256"]:
                    raise ValueError("Enum proof compiler argv identity differs")
                for key in ("source", "log", "object", "dependencyFile"):
                    if run[key] and hashlib.sha256(Path(run[key]).read_bytes()).hexdigest() != run[key + "Sha256"]:
                        raise ValueError("Enum object-only evidence identity differs")
            if (policy["representation"], policy["min"], policy["max"], policy["widthBytes"],
                    policy["nativeInputAndPrintSignedWidthBytes"]) != ("UNSIGNED_INT32", 0, 4294967295, 4, 8):
                raise ValueError("Unsupported per-type enum representation evidence")
        except (OSError, KeyError, json.JSONDecodeError) as error:
            raise ValueError("Enum representation proof is missing or malformed") from error
        return policy["min"], policy["max"]

    def parameter_leaf(self, path, unit, function, allocations):
        parts = path.split(".", 2)
        if len(parts) != 3 or parts[:2] != [unit, function]:
            raise ValueError("Ordinary assignment owner/function differs from current case")
        segments = parts[2].split(".")
        first = re.fullmatch(r"(\w+)((?:\[\d+\])*)", segments[0])
        if first is None:
            raise ValueError("Unsupported ordinary parameter syntax")
        type_id = self.parameters.get((unit, function, first[1]))
        if type_id is None or function not in self.unit_functions.get(unit, set()):
            raise ValueError("Unknown ordinary parameter context")
        cursor = unit + "." + function + "." + first[1]
        for order, segment in enumerate(segments):
            match = re.fullmatch(r"(\w+)((?:\[\d+\])*)", segment)
            if match is None:
                raise ValueError("Unsupported ordinary member syntax")
            if order:
                parent = self.types[type_id]
                if parent.attrib["typetype"] != "REC_ORD":
                    raise ValueError("Ordinary member access requires an actual record")
                fields = [field for field in parent.findall("field") if field.attrib["name"] == match[1]]
                if len(fields) != 1 or fields[0].attrib["typeid"] not in self.types:
                    raise ValueError("Unknown or ambiguous ordinary member")
                type_id = fields[0].attrib["typeid"]
                cursor += "." + match[1]
            for index_text in re.findall(r"\[(\d+)\]", match[2]):
                node = self.types[type_id]
                index = int(index_text)
                if array_type(node):
                    data = node.find("range_data")
                    size = re.fullmatch(r"(\d+)%%", data.attrib.get("size", "")) if data is not None else None
                    if size is None or index >= int(size[1]):
                        raise ValueError("Ordinary fixed-array index outside actual Native size")
                    type_id = node.attrib["array_type"]
                elif pointer_type(node):
                    extent = allocations.get(cursor)
                    if extent is None or index >= extent:
                        raise ValueError("Ordinary pointer index lacks a sufficient declared allocation")
                    type_id = node.attrib["pointer_type"]
                else:
                    raise ValueError("Ordinary indexing requires a fixed array or allocated pointer")
                if type_id not in self.types:
                    raise ValueError("Unknown ordinary indexed type identity")
                cursor += "[" + str(index) + "]"
        return self.types[type_id]

    def scalar_value(self, node, value):
        kind = node.attrib["typetype"]
        if kind == "ENUMERATION":
            choices = {item.attrib["value"]: item.attrib["constant"] for item in node.findall("enum")}
            value = choices.get(value, value)
            number = exact_integer(value)
            if number in {int(item, 0) for item in choices.values()}:
                return str(number)
            low, high = self.proved_enum_limits(node)
        elif kind == "BOOL_EAN":
            value = {"false": "0", "true": "1"}.get(value, value)
            low, high = 0, 1
        elif kind in INTEGER_TYPES:
            data = node.find("range_data")
            if data is None:
                raise ValueError("Ordinary scalar lacks actual Native range metadata")
            low, high = int(data.attrib["min"]), int(data.attrib["max"])
        else:
            raise ValueError("Unsupported ordinary scalar or aggregate type in global-bearing script")
        number = exact_integer(value)
        if not low <= number <= high:
            raise ValueError("Ordinary scalar outside actual Native representation range")
        return str(number)


def has_global_items(script):
    found = False
    lines = iter(script.splitlines())
    for raw in lines:
        line = raw.strip()
        if not line or line.startswith("--"):
            continue
        directive, separator, payload = line.partition(":")
        if directive in ("TEST.VALUE", "TEST.EXPECTED") and separator:
            found |= ".<<GLOBAL>>." in payload.partition(":")[0]
        elif directive in ("TEST.VALUE_USER_CODE", "TEST.EXPECTED_USER_CODE") and separator:
            found |= ".<<GLOBAL>>." in payload
            ending = "TEST.END_" + directive.removeprefix("TEST.") + ":"
            for code_line in lines:
                if code_line == ending:
                    break
            else:
                raise ValueError("Unclosed Native user-code body")
    return found


def validate_case(case, types):
    items = case["items"]
    unit, function = case["unit"], case["function"]
    if function not in types.unit_functions.get(unit, set()):
        raise ValueError("Global-bearing script requires an actual Native unit/function context")
    allocations = {}
    descriptor_paths = set()
    for (directive, path), value in items.items():
        if ".<<GLOBAL>>." in path or directive not in ("TEST.VALUE", "TEST.VALUE.ALLOCATION"):
            continue
        allocation = ALLOCATION_TEXT.fullmatch(value)
        if allocation or value == "<<null>>":
            if path in descriptor_paths:
                raise ValueError("Conflicting ordinary pointer initialization descriptors")
            descriptor_paths.add(path)
            count = int(allocation[1]) if allocation else None
            if count is not None and count > types.native_int_limits()[1]:
                raise ValueError("Ordinary allocation count exceeds actual Native int conversion")
            allocations[path] = count
    normalized = dict(items)
    for (directive, path), value in items.items():
        if ".<<GLOBAL>>." in path:
            continue
        if directive in ("TEST.VALUE", "TEST.EXPECTED", "TEST.VALUE.ALLOCATION", "TEST.EXPECTED.ALLOCATION"):
            node = types.parameter_leaf(path, unit, function, allocations)
            if pointer_type(node):
                if directive == "TEST.VALUE.ALLOCATION":
                    if ALLOCATION_TEXT.fullmatch(value) is None:
                        raise ValueError("Malformed ordinary pointer allocation")
                elif value != "<<null>>" or directive == "TEST.EXPECTED.ALLOCATION":
                    raise ValueError("Ordinary pointers support explicit input allocation or NULL descriptors only")
            else:
                normalized[(directive, path)] = types.scalar_value(node, value)
        elif directive == "TEST.EXPECTED_USER_CODE":
            node = types.parameter_leaf(path, unit, function, allocations)
            if path in READ_BYTE_LIMITS:
                if not pointer_type(node) or not allocations.get(path):
                    raise ValueError("Zero-byte expected expression lacks an allocated output object")
            elif path == unit + "." + function + ".return":
                types.scalar_value(node, "0")
        elif directive == "TEST.VALUE_USER_CODE":
            raise ValueError("Global-bearing scripts do not permit imperative input user code")
    case["items"] = normalized


def hardened_script(script, types=None):
    types = types or HardenedGlobalTypes()
    if not has_global_items(script):
        return canonical_script(script, types)
    features, cases = strict_script(script, types)
    for case in cases.values():
        validate_case(case, types)
    return features, cases


def verify_equal(requested, loaded, types=None):
    types = types or HardenedGlobalTypes()
    request_features, request_cases = hardened_script(requested, types)
    loaded_features, loaded_cases = hardened_script(loaded, types)
    if not request_features <= loaded_features or request_cases != loaded_cases:
        raise ValueError("Complete requested/loaded Native configuration differs, including all global initial and expected items")
    return len(request_cases)
