import json
import unittest
from can02_closure import (REQUIRED_HOST, MIN_HOST, host_inventory,
                           host_passed, python_passed, restricted_verdict)

class ClosureTests(unittest.TestCase):
    def fixture(self):
        names = list(sorted(REQUIRED_HOST))
        names += ["fixture_" + str(i) for i in range(MIN_HOST-len(names))]
        return {"tests": [{"name": n} for n in names]}

    def test_inventory(self):
        f = self.fixture()
        self.assertEqual(host_inventory(json.dumps(f)), MIN_HOST)
        f["tests"][0]["properties"] = [{"name": "DISABLED", "value": True}]
        self.assertEqual(host_inventory(json.dumps(f)), 0)
        f = self.fixture()
        f["tests"][0]["name"] = "wrong"
        self.assertEqual(host_inventory(json.dumps(f)), 0)

    def test_results(self):
        text = "100% tests passed, 0 tests failed out of 67"
        self.assertTrue(host_passed(text, 67))
        self.assertFalse(host_passed(text + "\n***Skipped", 67))
        self.assertFalse(host_passed(text, 68))
        self.assertTrue(python_passed("Ran 64 tests in 0.1s\nOK\n"))
        self.assertFalse(python_passed("Ran 0 tests in 0.1s\nOK\n"))

    def test_closure(self):
        self.assertEqual(restricted_verdict(True, True, True), ("RESTRICTED_SOFTWARE_PASS", 0))
        self.assertEqual(restricted_verdict(True, False, True), ("FAIL", 1))
        self.assertEqual(restricted_verdict(True, True, False), ("FAIL", 1))
        self.assertEqual(restricted_verdict(True, None, True), ("BLOCKED", 2))
        self.assertEqual(restricted_verdict(False, True, True), ("BLOCKED", 2))
