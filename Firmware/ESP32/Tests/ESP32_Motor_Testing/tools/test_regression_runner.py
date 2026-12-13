"""No-hardware checks for the regression runner. No serial or build invoked."""
import unittest
from types import SimpleNamespace
from run_regression import assess, Bench, CASES

CLEAN = [
    "TEC: 0", "REC: 0", "Bus errors: 0", "RX drops: 0",
    "TX blocked: NO",
    "TWAI_DIAG,attempts=222,successes=222,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=1",
]

def case(id):
    return next(c for c in CASES if c["id"]==id)

class RegressionTests(unittest.TestCase):
    def test_inventory(self):
        ids={c["id"] for c in CASES}
        self.assertEqual(len(ids),len(CASES))
        self.assertEqual({c["batch"] for c in CASES},{1,2,3,4})
        for i in range(1,13):
            self.assertTrue(any(c["image"]==f"D{i:02}" or c["id"].startswith(f"D{i:02}") for c in CASES))
        for s in "BCDEFGHIJKLMN":
            self.assertIn("D04"+s,ids)
        for s in ("D08-AT","D08-AF","D08-AR","D08-KA","D08-WA","D06-m","D08-RH"):
            self.assertIn(s,ids)
        self.assertTrue(all(c["batch"]==1 for c in CASES if c["mode"]=="AUTO"))
        self.assertTrue(all(c["mode"]!="AUTO" for c in CASES if c["batch"]==4))
    def test_d01(self):
        self.assertEqual(assess(case("D01"),CLEAN+["D01 BACKEND INIT: PASS"])[0],"PASS")
    def test_d02(self):
        self.assertEqual(assess(case("D02"),CLEAN+["D02 COMMUNICATION: PASS"])[0],"PASS")
        self.assertEqual(assess(case("D02"),CLEAN+["D02 COMMUNICATION: FAIL/STOPPED"])[0],"FAIL")
    def test_return_not_pass(self):
        self.assertEqual(assess(case("D02"),CLEAN+["REG_RETURNED,D02"])[0],"FAIL")
    def test_missing_and_nonzero_counters(self):
        self.assertEqual(assess(case("D02"),CLEAN[1:]+["D02 COMMUNICATION: PASS"])[0],"FAIL")
        self.assertEqual(assess(case("D02"),CLEAN+["TEC: 1","D02 COMMUNICATION: PASS"])[0],"FAIL")
    def test_controller_reset(self):
        self.assertEqual(assess(case("D02"),CLEAN+["rst:0xc","D02 COMMUNICATION: PASS"])[0],"FAIL")
    def test_map_mismatch(self):
        self.assertEqual(assess(case("D03-a"),CLEAN+["D03 ACQUISITION: PASS","D03 DEFAULT MAP CHECK: MISMATCH - RECONCILE"])[0],"REVIEW")
    def test_optional_timeout_not_pass(self):
        self.assertEqual(assess(case("D03-mode"),CLEAN+["D03 ACQUISITION: FAIL/STOPPED"])[0],"FAIL")
    def test_reference_not_calibration(self):
        self.assertEqual(assess(case("D06-c"),CLEAN+["D06_REFERENCE,CAPTURE_COMPLETE_REVIEW_REQUIRED,samples=16,mean_raw=1.000,span_counts=1,trace_overflow=0"])[0],"REVIEW")
        self.assertEqual(assess(case("D06-c"),CLEAN+["D06_REFERENCE,CAPTURE_COMPLETE_REVIEW_REQUIRED,samples=15,mean_raw=1.000,span_counts=1,trace_overflow=0"])[0],"FAIL")
    def test_d04_review_only(self):
        self.assertEqual(assess(case("D04"),CLEAN+["D04: REVIEW REQUIRED","SUMMARY,hb=12,intervals=11,fb=0,malformed=0,hb_loss=0,hb_return=0,fb_loss=1,fb_return=0,latch=0x02"])[0],"REVIEW")
    def mock(self, lines):
        b=Bench.__new__(Bench)
        b.ready="REG_READY,version=1,joint=3,node=9"
        b.sent=[]
        it=iter(lines)
        b.line=lambda deadline: next(it)
        b.send=lambda s: b.sent.append(s)
        return b
    def test_serial_node_correlation(self):
        b=self.mock(["REG_BEGIN,D03","Enter confirmed node ID (decimal 1..127), then Enter:","Node 9. Enter r for production PDO4","REG_RETURNED,D03"])
        args=SimpleNamespace(node=9,observe_seconds=None)
        b.run(case("D03-a"),args)
        self.assertEqual(b.sent,["D03","9","a"])
    def test_no_restart_on_fault(self):
        b=self.mock(["REG_BEGIN,D03","rst:0xc"])
        with self.assertRaises(RuntimeError):
            b.run(case("D03-a"),SimpleNamespace(node=9,observe_seconds=None))
        self.assertEqual(b.sent,["D03"])
    def test_uncommanded_reset_not_accepted(self):
        b=self.mock(["rst:0xc","REG_READY,version=1,joint=3,node=9"])
        with self.assertRaises(RuntimeError):
            b.restart()
    def test_acknowledged_restart(self):
        b=self.mock(["REG_RESTART","rst:0xc","REG_READY,version=1,joint=3,node=9"])
        b.restart()
        self.assertEqual(b.sent,["NEXT"])

if __name__=="__main__":
    unittest.main()
