"""Explicit reviewed-input profiles for a candidate snapshot boundary revision."""
import hashlib
import json
from pathlib import Path
import re

from vectorcast_script import canonical_script
from vectorcast_global_guard import (
    ENUM_PROOF_PATH, ENUM_PROOF_SHA256, HardenedGlobalTypes,
    read_only_expected_code, validate_case,
)

PROFILE_NAME = 'snapshot-global-boundaries'
PROFILE_FILE = Path(__file__).with_name('snapshot-boundary-case-profiles.json')
PROFILE_SHA256 = 'e9b48be7947e3c09998721803a4827b8b4af016a0f5d1e9fdf85c027b5e1b30d'


def full_case_data(case):
    return {
        'name': case['name'], 'unit': case['unit'], 'function': case['function'],
        'items': [[directive, path, value] for (directive, path), value
                  in sorted(case['items'].items())],
        'slots': [list(slot) for slot in case['slots']],
    }


def full_case_sha256(case):
    raw = json.dumps(full_case_data(case), ensure_ascii=False, sort_keys=True,
                     separators=(',', ':')).encode('utf-8')
    return hashlib.sha256(raw).hexdigest()


def strict_case(case, native_types):
    """Apply all original R2 context and read-only rules to each strict case."""
    unit, function = case['unit'], case['function']
    for (directive, path), value in case['items'].items():
        if '.<<GLOBAL>>.' in path:
            if path.split('.', 1)[0] != unit:
                raise ValueError('Cross-unit Native global in strict profile')
            if directive not in ('TEST.VALUE', 'TEST.EXPECTED'):
                raise ValueError('Strict profile forbids global user code and allocations')
        if directive in ('TEST.VALUE_USER_CODE', 'TEST.EXPECTED_USER_CODE'):
            if directive == 'TEST.VALUE_USER_CODE' or '.<<GLOBAL>>.' in path:
                raise ValueError('Strict profile forbids imperative/global user code')
            native_types.canonical_assignment(path, '0')
            read_only_expected_code(path, value, unit, function)
    validate_case(case, native_types)


def input_key(path, repo):
    path = Path(path).resolve()
    try:
        return path.relative_to(repo).as_posix()
    except ValueError:
        return str(path)


def verify_input_identities(inputs, repo):
    for name, digest in inputs.items():
        path = Path(name)
        if not path.is_absolute():
            path = repo / path
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('Input changed during validation ' + name)


class FrozenInputs:
    def __init__(self, repo, inputs):
        self.repo = repo
        self.inputs = inputs

    def read(self, path, expected=None):
        path = Path(path).resolve()
        raw = path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        key = input_key(path, self.repo)
        if key in self.inputs and self.inputs[key] != digest:
            raise ValueError('Input changed after its first frozen read ' + key)
        self.inputs[key] = digest
        if expected is not None and digest != expected:
            raise ValueError('Reviewed input identity differs ' + key)
        return raw

    def verify(self):
        verify_input_identities(self.inputs, self.repo)


def reviewed_dependency_digests():
    raw = PROFILE_FILE.read_bytes()
    if hashlib.sha256(raw).hexdigest() != PROFILE_SHA256:
        raise ValueError('Case profile manifest identity differs')
    manifest = json.loads(raw)
    raw = ENUM_PROOF_PATH.read_bytes()
    if hashlib.sha256(raw).hexdigest() != ENUM_PROOF_SHA256:
        raise ValueError('Relocated enum proof identity differs')
    proof = json.loads(raw)
    inputs = {Path(path): digest for path, digest in proof['inputFingerprints'].items()}
    for run in proof['objectOnlyRuns']:
        for key in ('source', 'log', 'object', 'dependencyFile'):
            if run[key]:
                path, digest = Path(run[key]), run[key + 'Sha256']
                if path in inputs and inputs[path] != digest:
                    raise ValueError('Conflicting enum evidence input identity')
                inputs[path] = digest
    inputs[ENUM_PROOF_PATH.parent / 'producer-original/build/compiler-version.log'] = proof['compiler']['versionLogSha256']
    inputs[ENUM_PROOF_PATH.parent / 'producer-original/build/compiler-macros.log'] = proof['nativeConfiguration']['macroLogSha256']
    inputs[ENUM_PROOF_PATH] = ENUM_PROOF_SHA256
    inputs[PROFILE_FILE] = PROFILE_SHA256
    for source in manifest['approvedSources']:
        inputs[Path(source['path'])] = source['sha256']
    return inputs


class SnapshotBoundaryProfile:
    def __init__(self, parameter_file, type_file):
        raw = PROFILE_FILE.read_bytes()
        if hashlib.sha256(raw).hexdigest() != PROFILE_SHA256:
            raise ValueError('Case profile manifest identity differs')
        self.manifest = json.loads(raw)
        self.profiles = {item['name']: item for item in self.manifest['caseProfiles']}
        if len(self.profiles) != 229 or len(self.profiles) != len(self.manifest['caseProfiles']):
            raise ValueError('Invalid or duplicate approved case profiles')
        self.legacy_names = {name for name, item in self.profiles.items() if item['domain'] == 'legacy209'}
        self.strict_names = {name for name, item in self.profiles.items() if item['domain'] == 'strict20'}
        if len(self.legacy_names) != 209 or len(self.strict_names) != 20:
            raise ValueError('Case profile domains differ from the reviewed design')
        self.types = HardenedGlobalTypes(
            parameter_file, type_file, enum_policy_file=ENUM_PROOF_PATH,
            enum_policy_sha256=ENUM_PROOF_SHA256)
        self.requested_sha256 = None
        self._proof_inputs = self._verify_enum_proof()

    def _verify_enum_proof(self):
        inputs = reviewed_dependency_digests()
        for path, digest in inputs.items():
            if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                raise ValueError('Enum evidence dependency identity differs ' + str(path))
        return inputs

    def canonical_for_validation(self, text, allowed_names):
        features, cases = canonical_script(text, self.types)
        if set(cases) != allowed_names:
            raise ValueError('Case names differ from the explicit approved profile set')
        if not set(self.manifest['features']) <= features:
            raise ValueError('Loaded script lost approved features')
        for name, case in cases.items():
            profile = self.profiles[name]
            if (case['unit'], case['function']) != (profile['unit'], profile['function']):
                raise ValueError('Case owner/function differs from its explicit profile ' + name)
            if profile['domain'] == 'strict20':
                strict_case(case, self.types)
            elif any('.<<GLOBAL>>.' in path for _, path in case['items']):
                raise ValueError('Legacy profile cannot acquire global assignments ' + name)
            if full_case_sha256(case) != profile['fullItemsSha256']:
                raise ValueError('Complete case configuration differs from approved profile ' + name)
        return features, cases

    def preflight(self, text, configuration, environment, cases, comparisons):
        if (environment, cases, comparisons) != ('CPU2_SAFETY_SNAPSHOTS', 229, 2616):
            raise ValueError('Case profile environment or acceptance counts differ')
        configuration_raw = Path(configuration).read_bytes()
        self.configuration_sha256 = hashlib.sha256(configuration_raw).hexdigest()
        settings = re.findall(r'^VCAST_USE_COMPOUND_FOR_BATCH:\s*(\S+)\s*$',
                              configuration_raw.decode('utf-8'), re.M)
        if settings != ['FALSE']:
            raise ValueError('Snapshot strict profile requires simple-case batching FALSE')
        features, parsed = self.canonical_for_validation(text, set(self.profiles))
        if features != set(self.manifest['features']):
            raise ValueError('Requested script feature set differs from the approved two features')
        self.requested_sha256 = hashlib.sha256(text.encode('utf-8')).hexdigest()
        return {'definitions': len(parsed), 'legacy209': 209, 'strict20': 20,
                'allProfilesMatchedBeforeNative': True, 'requestedTextSha256': self.requested_sha256}

    def verify_before(self, text):
        _, cases = canonical_script(text, self.types)
        names = set(cases)
        if names not in (self.legacy_names, set(self.profiles)):
            raise ValueError('Before export must be complete approved209 or idempotent229')
        self.canonical_for_validation(text, names)
        return {'definitionCount': len(names), 'allConfigurationItemsEquivalent': True}

    def verify_complete(self, text):
        self.canonical_for_validation(text, set(self.profiles))
        return {'definitionCount': 229, 'allConfigurationItemsEquivalent': True,
                'legacyDefinitionsRetained': 209, 'strictDefinitions': 20}

    def input_paths(self):
        return [PROFILE_FILE, *self._proof_inputs]

    def record(self):
        return {'name': PROFILE_NAME, 'manifestSha256': PROFILE_SHA256,
                'legacyCases': 209, 'strictCases': 20,
                'enumProofPath': str(ENUM_PROOF_PATH), 'enumProofSha256': ENUM_PROOF_SHA256,
                'requestedTextSha256': self.requested_sha256,
                'formalAdmission': 'PENDING_INDEPENDENT_REVIEW_REAL_DUAL_PROOF_AND_PROCESS_ISOLATION'}
