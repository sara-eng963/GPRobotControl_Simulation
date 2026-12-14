"""No-hardware checks for the regression runner. No serial or build invoked."""
import unittest
from types import SimpleNamespace
from run_regression import assess, Bench, CASES, known_od_timeout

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
    def timeout_fixture(self, id="D03-mode"):
        idx,seq,good={"D03-mode":("6061",3,2),"D03-limit":("2620",3,2),"D03-s":("2620",30,29)}[id]
        counters=CLEAN[:-1]+[CLEAN[-1].replace("222",str(seq))]
        rows=[f"OBJECT,{i},2,0x6041,0,baseline,OK,2" for i in range(1,seq)]
        return counters+rows+[f"OBJECT,{seq},2,0x{idx},0,optional,TIMEOUT,0",
            f"REG_OD_TIMEOUT_QUARANTINE,index={idx},seq={seq},good={good},result=PASS_RECEIVE_ONLY",
            f"SUMMARY,valid={good},optional_unsupported=0,errors=1,tpdo_seen=0",
            "D03 ACQUISITION: FAIL/STOPPED"]
    def test_known_timeout_stays_fail(self):
        for id in ("D03-s","D03-mode","D03-limit"):
            with self.subTest(id=id):
                lines=self.timeout_fixture(id)
                self.assertEqual(assess(case(id),lines)[0],"FAIL")
                self.assertTrue(known_od_timeout(case(id),lines,2,2))
    def test_no_inherited_exception_on_other_joint(self):
        self.assertFalse(known_od_timeout(case("D03-mode"),self.timeout_fixture(),3,2))
        self.assertFalse(known_od_timeout(case("D03-mode"),self.timeout_fixture(),2,3))
    def test_quarantine_required_and_clean(self):
        lines=self.timeout_fixture()
        for extra in (["TEC: 1"],["FRAME,4,1,REG_ORPHAN_SDO,0x582,8"],["REG_UNEXPECTED_HEARTBEAT"],["rst:0xc"]):
            self.assertFalse(known_od_timeout(case("D03-mode"),lines+extra,2,2))
        self.assertFalse(known_od_timeout(case("D03-mode"),[l for l in lines if not l.startswith("REG_OD_TIMEOUT_QUARANTINE")],2,2))
        self.assertFalse(known_od_timeout(case("D03-mode"),[l.replace("PASS_RECEIVE_ONLY","BLOCKED") for l in lines],2,2))
    def test_wrong_object_or_extra_failure_not_eligible(self):
        lines=self.timeout_fixture()
        self.assertFalse(known_od_timeout(case("D03-mode"),[l.replace("0x6061","0x2620") for l in lines],2,2))
        self.assertFalse(known_od_timeout(case("D03-mode"),[l.replace("baseline,OK","baseline,TIMEOUT",1) for l in lines],2,2))
        self.assertFalse(known_od_timeout(case("D03-mode"),[l.replace("errors=1,","errors=2,") for l in lines],2,2))
    def test_cold_and_fast_heartbeat_sequence(self):
        ids=[c["id"] for c in CASES]
        self.assertLess(ids.index("D03-cold"),ids.index("D02"))
        self.assertLess(ids.index("D03-limit"),ids.index("D04"))
        self.assertLess(ids.index("D04C"),ids.index("D04-fast"))
        self.assertLess(ids.index("D04-fast"),ids.index("D04D"))
        self.assertEqual(case("D04I")["stage"],"2B_COLD")
        self.assertEqual(case("D08-AR")["stage"],"3_RESET_TERMINAL")
    def test_d05_discovery_counts(self):
        rows=[f"DISCOVERY,2,0x6041,0,2,0x00000414" for _ in range(23)]
        summary="D05_DISCOVERY,COMPLETE_READ_ONLY,node=2,state=05,valid=23,total=23,reason=NONE"
        self.assertEqual(assess(case("D05-d"),CLEAN+rows+[summary])[0],"PASS")
        self.assertEqual(assess(case("D05-d"),CLEAN+rows[:-1]+[summary])[0],"FAIL")
        self.assertEqual(assess(case("D05-d"),CLEAN+rows+[summary.replace("valid=23","valid=22")])[0],"FAIL")
        self.assertEqual(assess(case("D05-d"),CLEAN+rows+[summary,"TEC: 1"])[0],"FAIL")
        self.assertLess([c["id"] for c in CASES].index("D05-d"),[c["id"] for c in CASES].index("D04"))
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
