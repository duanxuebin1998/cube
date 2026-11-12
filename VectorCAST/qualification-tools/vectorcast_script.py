"""Pure Native script grammar with metadata-bound enum fixed-array indices."""
import csv
import re
import xml.etree.ElementTree as ET

SERIALIZED_FEATURES = {
    'C_DIRECT_ARRAY_INDEXING', 'CPP_CLASS_OBJECT_REVISION', 'MULTIPLE_UUT_SUPPORT',
    'REMOVED_CL_PREFIX', 'MIXED_CASE_NAMES', 'STATIC_HEADER_FUNCS_IN_UUTS',
    'VCAST_MAIN_NOT_RENAMED',
}


class NativeScriptTypes:
    def __init__(self, parameter_file, type_file):
        parameters = ET.parse(parameter_file).getroot()
        self.types = {}
        self.ambiguous_type_ids = set()
        for item in ET.parse(type_file).getroot().findall('type'):
            type_id = item.attrib['typeid']
            if type_id in self.types:
                self.ambiguous_type_ids.add(type_id)
            self.types[type_id] = item
        self.parameters = {}
        for unit in parameters.findall('unit'):
            for function in unit.findall('subprog'):
                for parameter in function.findall('param'):
                    key = (unit.attrib['name'], function.attrib['name'], parameter.attrib['name'])
                    if key in self.parameters and self.parameters[key] != parameter.attrib['typeid']:
                        raise ValueError('Ambiguous native parameter ' + str(key))
                    self.parameters[key] = parameter.attrib['typeid']

    def _normalization_type(self, type_id, path):
        if type_id not in self.types or type_id in self.ambiguous_type_ids:
            raise ValueError('Unknown or ambiguous Native index-path type at ' + path)
        return self.types[type_id]

    def _normalize_fixed_array_index(self, expression, array, path):
        limits = array.find('range_data')
        size = re.fullmatch(r'(\d+)%%', limits.attrib.get('size', '')) if limits is not None else None
        if size is None or int(size[1]) <= 0:
            raise ValueError('Native symbolic array path requires a determinate fixed size at ' + path)
        endpoints = expression.split('..')
        if len(endpoints) not in (1, 2) or any(not re.fullmatch(r'\d+|[A-Za-z_]\w*', item) for item in endpoints):
            raise ValueError('Unsupported Native array index expression at ' + path)
        symbolic = any(not item.isdecimal() for item in endpoints)
        choices = {}
        if symbolic:
            index_type = self._normalization_type(array.attrib.get('array_index_expr_type'), path)
            if index_type.attrib.get('typetype') != 'ENUMERATION':
                raise ValueError('Native symbolic array index requires its own declared enum at ' + path)
            values = set()
            for item in index_type.findall('enum'):
                name, constant = item.attrib.get('value', ''), item.attrib.get('constant', '')
                if (not re.fullmatch(r'[A-Za-z_]\w*', name) or
                        not re.fullmatch(r'[+-]?(?:0[xX][0-9a-fA-F]+|\d+)', constant)):
                    raise ValueError('Incomplete Native array-index enum metadata at ' + path)
                number = int(constant, 16 if constant.lstrip('+-').lower().startswith('0x') else 10)
                if name in choices or number in values:
                    raise ValueError('Ambiguous Native array-index enum metadata at ' + path)
                choices[name] = number
                values.add(number)
            if not choices:
                raise ValueError('Empty Native array-index enum metadata at ' + path)
        numbers = []
        for endpoint in endpoints:
            if endpoint.isdecimal():
                number = int(endpoint, 10)
            elif endpoint in choices:
                number = choices[endpoint]
            else:
                raise ValueError('Unknown enum in reached Native fixed-array index type at ' + path)
            if not 0 <= number < int(size[1]):
                raise ValueError('Native fixed-array symbolic index outside actual size at ' + path)
            numbers.append(number)
        if len(numbers) == 2:
            first, last = numbers
            if last < first or last - first > 100000:
                raise ValueError('Reversed or oversized Native enum array range at ' + path)
            if symbolic and any(number not in values for number in range(first, last + 1)):
                raise ValueError('Native enum array range contains an undeclared index gap at ' + path)
        if not symbolic:
            return expression
        return '..'.join(str(number) for number in numbers)

    def normalize_assignment_path(self, path):
        expressions = re.findall(r'\[([^\[\]]+)\]', path)
        if not any(re.search(r'[A-Za-z_]', expression) for expression in expressions):
            return path
        parts = path.split('.', 2)
        if len(parts) != 3 or parts[1] == '<<GLOBAL>>':
            raise ValueError('Unsupported Native symbolic index owner at ' + path)
        unit, function, members = parts
        segments = re.findall(r'\*?[A-Za-z_]\w*(?:\[[^\[\]]+\])*', members)
        if not segments or '.'.join(segments) != members:
            raise ValueError('Unsupported Native symbolic index member syntax at ' + path)
        first_name = re.match(r'\*?([A-Za-z_]\w*)', segments[0])[1]
        type_id = self.parameters.get((unit, function, first_name))
        normalized = []
        for order, segment in enumerate(segments):
            name = re.match(r'(\*?)([A-Za-z_]\w*)', segment)
            if name[1] and order:
                raise ValueError('Unsupported Native symbolic pointer member syntax at ' + path)
            if name[1]:
                root = self._normalization_type(type_id, path)
                if not (root.attrib.get('typetype') == 'ACCE_SS' or
                        (root.attrib.get('typetype') == 'STR_ING' and root.attrib.get('string_type_type') == 'ACCE_SS')):
                    raise ValueError('Native symbolic pointer prefix requires an actual pointer at ' + path)
            if order:
                record = self._normalization_type(type_id, path)
                if record.attrib.get('typetype') != 'REC_ORD':
                    raise ValueError('Native symbolic array member requires an actual record at ' + path)
                fields = [item for item in record.findall('field') if item.attrib.get('name') == name[2]]
                if len(fields) != 1:
                    raise ValueError('Unknown or ambiguous Native symbolic index member at ' + path)
                type_id = fields[0].attrib.get('typeid')
            result = name[0]
            for expression in re.findall(r'\[([^\[\]]+)\]', segment):
                node = self._normalization_type(type_id, path)
                kind = node.attrib.get('typetype')
                representation = node.attrib.get('string_type_type')
                if kind == 'AR_RAY' or (kind == 'STR_ING' and representation == 'AR_RAY'):
                    result += '[' + self._normalize_fixed_array_index(expression, node, path) + ']'
                    type_id = node.attrib.get('array_type')
                elif kind == 'ACCE_SS' or (kind == 'STR_ING' and representation == 'ACCE_SS'):
                    if not expression.isdecimal() or int(expression, 10) != 0:
                        raise ValueError('Native symbolic array path supports pointer[0] record traversal only at ' + path)
                    result += '[' + expression + ']'
                    type_id = node.attrib.get('pointer_type')
                    if self._normalization_type(type_id, path).attrib.get('typetype') != 'REC_ORD':
                        raise ValueError('Native symbolic pointer[0] requires an actual record pointee at ' + path)
                else:
                    raise ValueError('Native symbolic path indexes a non-array type at ' + path)
                self._normalization_type(type_id, path)
            normalized.append(result)
        return unit + '.' + function + '.' + '.'.join(normalized)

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
            for expanded in expand_native_range(native_types.normalize_assignment_path(path)):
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


