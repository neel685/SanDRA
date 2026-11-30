"""
Regression test: with every lane-less extension flag at its default, the
original SanDRA pipeline must reproduce the golden output recorded in
Phase 0 (prompts and verification results on the paper's case study).

Regenerate the golden file only when an intended upstream change requires it:
    python tools/golden_output.py --out test/india/golden/DEU_Goeppingen-37_1_T-4.json
"""

import json
import os
import sys
import unittest

import matplotlib

matplotlib.use("Agg")

from sandra.config import PROJECT_ROOT, SanDRAConfiguration

sys.path.insert(0, os.path.join(PROJECT_ROOT, "tools"))
from golden_output import build_pipeline, verify_all_pairs  # noqa: E402

SCENARIO = "DEU_Goeppingen-37_1_T-4"
GOLDEN = os.path.join(os.path.dirname(__file__), "golden", SCENARIO + ".json")
MODES = {"most_likely": (False, 15), "set_based": (True, 8)}


class TestOriginalPathUnchanged(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(GOLDEN) as handle:
            cls.golden = json.load(handle)
        cls.scenario_path = os.path.join(PROJECT_ROOT, "scenarios", SCENARIO + ".xml")

    def _run(self, mode):
        use_sonia, horizon = MODES[mode]
        config = SanDRAConfiguration()
        config.use_sonia = use_sonia
        config.h = horizon
        return build_pipeline(self.scenario_path, config)

    def _check_mode(self, mode):
        describer, verifier = self._run(mode)
        expected = self.golden["modes"][mode]
        self.assertEqual(describer.system_prompt(), expected["prompts"]["system"])
        self.assertEqual(describer.user_prompt(), expected["prompts"]["user"])
        self.assertEqual(describer.schema(), expected["prompts"]["schema"])
        actual = {k: v["status"] for k, v in verify_all_pairs(verifier).items()}
        wanted = {k: v["status"] for k, v in expected["verification"].items()}
        self.assertEqual(actual, wanted)

    def test_most_likely_prediction(self):
        self._check_mode("most_likely")

    def test_set_based_prediction(self):
        self._check_mode("set_based")


if __name__ == "__main__":
    unittest.main()
