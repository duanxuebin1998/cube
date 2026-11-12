"""Regression checks for stale environment reuse and preservation of old cases."""

import importlib.util
import json
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import uuid
import zipfile


MODULE_PATH = Path(__file__).resolve().parents[1] / "reuse_native_environment_v2.py"
SPECIFICATION = importlib.util.spec_from_file_location("reuse_native_environment", MODULE_PATH)
reuse = importlib.util.module_from_spec(SPECIFICATION)
SPECIFICATION.loader.exec_module(reuse)


class ReuseEnvironmentTests(unittest.TestCase):
    def setUp(self):
        root = Path(os.environ["CUBE_WORKFLOW_SELFTEST_ROOT"]).resolve()
        self.root = root / (self._testMethodName + "-" + uuid.uuid4().hex)
        self.work = self.root / "VectorCAST/CUBE_UnitTests/build/example/registry-r1"
        self.environment = self.work / "EXAMPLE"
        self.environment.mkdir(parents=True)
        (self.environment / "model.bin").write_bytes(b"unchanged compiled model")
        self.source = self.root / "product.c"
        self.source.write_text("int product(void) { return 1; }\n", encoding="utf-8")
        self.preparer = self.root / "prepare.py"
        self.preparer.write_text("# preserved preparer\n", encoding="utf-8")
        self.tool = self.root / "execute.py"
        self.tool.write_text("# preserved executor\n", encoding="utf-8")
        self.definition = {"expected": 1, "userCode": "vCAST_UC_WRITE_EXPECTED("}
        self.script = self.write("cases.tst", {"CASE_A": self.definition})
        self.mapping = self.write("mapping.json", {"caseCount": 1, "comparisonCount": 1,
                                                    "caseMappings": [{"caseId": "CASE_A"}]})
        self.manifest = self.write("manifest.json", {"source": reuse.reference(self.source)})
        preparation_config = {"environment": "EXAMPLE", "work": str(self.work),
                              "environmentDirectory": str(self.environment),
                              "initialFunctionalInputs": {str(self.source): reuse.digest(self.source)},
                              "additionalImmutableInputs": {}, "script": reuse.reference(self.script),
                              "mapping": reuse.reference(self.mapping), "candidateManifest": reuse.reference(self.manifest)}
        config = self.write("preparation.config.json", preparation_config)
        prepared = self.write("preparation.json", {"state": reuse.PREPARED, "tool": reuse.reference(self.preparer),
                                                   "config": reuse.reference(config)})
        runtime_config = self.write("runtime.config.json", preparation_config)
        core = self.write("core.json", {"state": "PASS", "environment": "EXAMPLE", "expectedNames": ["CASE_A"]})
        archive = self.root / "terminal.zip"
        with zipfile.ZipFile(archive, "w") as stream:
            stream.write(self.environment / "model.bin", "EXAMPLE/model.bin")
        runtime = self.write("runtime.json", {"state": reuse.SUCCESS, "actualExitCode": 0,
                                              "coreBusinessResult": reuse.reference(core),
                                              "preparationRecord": reuse.reference(prepared),
                                              "config": reuse.reference(runtime_config), "tool": reuse.reference(self.tool),
                                              "wholeWorkAfter": {"stableDuringCapture": True, "archive": reuse.reference(archive)}})
        self.prior = reuse.reference(runtime)
        fake_core = SimpleNamespace(NativeScriptTypes=lambda *args: None,
                                    canonical_script=lambda text, native: (set(), json.loads(text)))
        for attribute, value in (("REPOSITORY", self.root), ("PREPARER", self.preparer)):
            changer = patch.object(reuse, attribute, value)
            changer.start()
            self.addCleanup(changer.stop)
        changer = patch.object(reuse, "load_core", return_value=fake_core)
        changer.start()
        self.addCleanup(changer.stop)

    def write(self, name, value):
        path = self.root / name
        reuse.write_json(path, value)
        return path

    def candidate(self, cases):
        script = self.write("candidate.tst", cases)
        mapping = self.write("candidate-map.json", {"caseCount": len(cases), "comparisonCount": len(cases),
                                                     "caseMappings": [{"caseId": name} for name in cases]})
        manifest = self.write("candidate-manifest.json", {"script": reuse.reference(script)})
        return script, mapping, manifest

    def test_completed_environment_and_existing_cases_are_reusable(self):
        details = reuse.inspect_environment(self.prior)
        self.assertEqual(details["existingNames"], ["CASE_A"])
        self.assertEqual(details["candidateCases"], 1)

    def test_additional_case_preserves_old_case(self):
        inputs = self.candidate({"CASE_A": self.definition, "CASE_B": self.definition})
        details = reuse.inspect_environment(self.prior, *inputs)
        self.assertEqual(details["candidateCases"], 2)
        self.assertEqual(details["candidateComparisons"], 2)

    def test_changed_product_source_requires_revalidation(self):
        self.source.write_text("int product(void) { return 2; }\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Recorded input changed"):
            reuse.inspect_environment(self.prior)

    def test_changed_compiled_workspace_is_detected(self):
        (self.environment / "model.bin").write_bytes(b"changed compiled model")
        with self.assertRaisesRegex(ValueError, "Workspace differs"):
            reuse.inspect_environment(self.prior)

    def test_new_unrecorded_workspace_file_is_detected(self):
        (self.environment / "unexpected.bin").write_bytes(b"unrecorded")
        with self.assertRaisesRegex(ValueError, "Workspace differs"):
            reuse.inspect_environment(self.prior)

    def test_changed_old_expected_value_is_rejected(self):
        inputs = self.candidate({"CASE_A": {"expected": 2, "userCode": "vCAST_UC_WRITE_EXPECTED("}})
        with self.assertRaisesRegex(ValueError, "Existing case configuration changed"):
            reuse.inspect_environment(self.prior, *inputs)

    def test_missing_old_case_is_rejected(self):
        inputs = self.candidate({"CASE_B": self.definition})
        with self.assertRaisesRegex(ValueError, "Existing case configuration changed"):
            reuse.inspect_environment(self.prior, *inputs)

    def test_partial_candidate_input_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "Supply script, mapping, and candidate manifest together"):
            reuse.inspect_environment(self.prior, script=self.script)

    def test_changed_parent_runtime_record_is_rejected(self):
        Path(self.prior["path"]).write_text("{}", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "Recorded input changed"):
            reuse.inspect_environment(self.prior)


    def test_old_script_feature_removed_is_rejected(self):
        inputs = self.candidate({"CASE_A": self.definition, "CASE_B": self.definition})
        fake = SimpleNamespace(NativeScriptTypes=lambda *args: None,
             canonical_script=lambda text, native: ({"C_DIRECT_ARRAY_INDEXING"} if len(json.loads(text)) == 1 else set(), json.loads(text)))
        with patch.object(reuse, "load_core", return_value=fake):
            with self.assertRaisesRegex(ValueError, "Prior script features removed"):
                reuse.inspect_environment(self.prior, *inputs)

    def test_prior_script_feature_preserved_is_accepted(self):
        inputs = self.candidate({"CASE_A": self.definition, "CASE_B": self.definition})
        fake = SimpleNamespace(NativeScriptTypes=lambda *args: None,
             canonical_script=lambda text, native: ({"C_DIRECT_ARRAY_INDEXING"}, json.loads(text)))
        with patch.object(reuse, "load_core", return_value=fake):
            self.assertEqual(reuse.inspect_environment(self.prior, *inputs)["candidateCases"], 2)

    def test_new_script_feature_is_permitted(self):
        inputs = self.candidate({"CASE_A": self.definition, "CASE_B": self.definition})
        fake = SimpleNamespace(NativeScriptTypes=lambda *args: None,
             canonical_script=lambda text, native: (set() if len(json.loads(text)) == 1 else {"C_DIRECT_ARRAY_INDEXING"}, json.loads(text)))
        with patch.object(reuse, "load_core", return_value=fake):
            self.assertEqual(reuse.inspect_environment(self.prior, *inputs)["candidateCases"], 2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
