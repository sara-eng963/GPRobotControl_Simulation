"""No-hardware checks for the regression runner. No serial or build invoked."""
import unittest
from types import SimpleNamespace
from run_regression import assess, Bench, CASES, known_od_timeout, CHAIN_2A, CHAIN_2B, CHAIN_2B_FULL, CHAIN_2C, CHAIN_2T, TAIL_2B, entry_2b_expected, OBSERVE_2A, RECOVER_2A, stop_silence_candidate, entry_2a_expected, fast_heartbeat_expected

from batch_orchestrator import eligible_for_next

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
    def test_2a_entry_guard(self):
        od=[(0x2615,0,2,2),(0x6040,0,2,2),(0x6041,0,2,0x0414),(0x260E,0,2,0),
            (0x6060,0,1,1),(0x1017,0,2,1000),(0x1016,0,1,1),(0x1016,1,4,0x007F07D0),
            (0x6064,0,4,181947482),(0x607A,0,4,0),(0x606C,0,2,0),(0x6078,0,2,8),
            (0x6079,0,2,11233),(0x6081,0,4,1500),(0x6083,0,4,100),(0x60FF,0,4,0),
            (0x260A,0,2,32768),(0x260B,0,2,8192),(0x261C,0,2,0),
            (0x1403,1,4,0x502),(0x1403,2,1,255),(0x1803,1,4,0x482),(0x1803,2,1,255)]
        rows=[f"DISCOVERY,2,0x{i:04X},{s},{w},0x{v:08X}" for i,s,w,v in od]
        summary="D05_DISCOVERY,COMPLETE_READ_ONLY,node=2,state=05,valid=23,total=23,reason=NONE"
        self.assertTrue(entry_2a_expected(rows+[summary]))
        self.assertTrue(entry_2b_expected(rows+[summary]))
        for i in (9,18,20):
            modified=rows.copy()
            modified[i]=modified[i].rsplit(',',1)[0]+',0x00000001'
            self.assertFalse(entry_2b_expected(modified+[summary]))
        self.assertEqual(assess(case("2A-entry"),CLEAN+rows+[summary])[0],"PASS")
        for index,new in ((1,15),(2,0x0437),(3,32),(4,7),(5,100),(10,2),(12,9000)):
            altered=rows.copy()
            altered[index]=altered[index].rsplit(",",1)[0]+f",0x{new:08X}"
            self.assertFalse(entry_2a_expected(altered+[summary]))
        self.assertFalse(entry_2a_expected(rows+[summary.replace("state=05","state=7F")]))
        self.assertFalse(entry_2a_expected(rows[:-1]+[summary]))
        self.assertFalse(entry_2a_expected(rows[:1]*23+[summary]))
        retained=rows.copy()
        retained[5]="DISCOVERY,2,0x1017,0,2,0x00000064"
        retained[20]="DISCOVERY,2,0x1403,2,1,0x00000001"
        retained+= [summary.replace("state=05","state=7F")]
        self.assertEqual(assess(case("2B-entry"),CLEAN+retained)[0],"BLOCKED")
        self.assertEqual(assess({**case("2C-entry"),"live_power":"cold"},CLEAN+retained)[0],"BLOCKED")
        self.assertEqual(assess({**case("2C-entry"),"live_power":"warm"},CLEAN+retained)[0],"PASS")
        retained[1]="DISCOVERY,2,0x6040,0,2,0x0000000F"
        self.assertEqual(assess({**case("2C-entry"),"live_power":"warm"},CLEAN+retained)[0],"BLOCKED")
    def test_stop_vendor_candidate_strict(self):
        lines=[
            "FRAME,1,NMT_TX_REQUEST,0x000,2,8002",
            "FRAME,2,NMT_TX_DONE_OBSERVED,0x000,2,8002",
            "PREOP_HEARTBEAT,PASS","PREOP_SDO_READ,PASS",
            "FRAME,3,NMT_TX_REQUEST,0x000,2,0202",
            "FRAME,4,NMT_TX_DONE_OBSERVED,0x000,2,0202",
            "STATE_EXPECTED,0x04,consecutive=0,tpdo_seen=0",
            "STOP_OBSERVATION_COMPLETE,total=0",
            "D04D STOPPED: state/configuration requires independent verification.",
        ]+CLEAN[:-1]+[CLEAN[-1].replace("222","16")]
        self.assertEqual(assess(case("D04D"),lines)[0],"FAIL")
        self.assertTrue(stop_silence_candidate(lines))
        historical=[l for l in lines if not l.startswith("STOP_OBSERVATION_COMPLETE,")]
        self.assertFalse(stop_silence_candidate(historical))
        self.assertTrue(stop_silence_candidate(historical,historical=True))
        for old,new in (("total=0","total=1"),("tpdo_seen=0","tpdo_seen=1"),("TEC: 0","TEC: 1"),("0202","0203"),("PREOP_SDO_READ,PASS","PREOP_SDO_READ,FAIL")):
            self.assertFalse(stop_silence_candidate([l.replace(old,new) for l in lines]))
        self.assertFalse(stop_silence_candidate(lines+["FRAME,5,HEARTBEAT,0x702,1,05"]))
    def test_post_stop_recovery_scope(self):
        self.assertEqual(RECOVER_2A,("D04G","D04H"))
        self.assertEqual([case(i)["selector"] for i in RECOVER_2A],["r","r"])
    def test_post_stop_phase_scope(self):
        self.assertEqual(OBSERVE_2A,("D04E","D04F"))
        self.assertEqual([case(i)["selector"] for i in OBSERVE_2A],["",""])
    def test_2b_order_and_outcomes(self):
        self.assertEqual(CHAIN_2B,("2B-entry","D04I","D04J","D04K"))
        i=["PREOP_BASELINE,PASS","PROBE,0x6061,TIMEOUT_250MS","PROBE,0x2620,TIMEOUT_250MS","D04I CHARACTERIZATION COMPLETE:"]
        self.assertEqual(assess(case("D04I"),CLEAN+i)[0],"VENDOR_SPECIFIC")
        self.assertEqual(assess(case("D04I"),CLEAN+i[:-1])[0],"FAIL")
        self.assertEqual(assess(case("D04I"),CLEAN+i+["TEC: 1"])[0],"FAIL")
        j=["MODE_WRITE_ACK,PASS","PROBE,0x6061,TIMEOUT_250MS","D04J REQUESTED_MODE_READBACK,PASS","D04J ACTUAL_MODE_READBACK,UNVERIFIED"]
        self.assertEqual(assess(case("D04J"),CLEAN+j)[0],"VENDOR_SPECIFIC")
        self.assertEqual(assess(case("D04J"),CLEAN+j[1:])[0],"FAIL")
        self.assertEqual(assess(case("D04J"),CLEAN+j[:-1])[0],"REVIEW")
        k=["HEARTBEAT_CONFIG_ACK_READBACK,PASS","RPDO4_CONFIG_ACK_READBACK,PASS","D04K CONFIGURATION_READBACK,PASS (11 fields)"]
        self.assertEqual(assess(case("D04K"),CLEAN+k)[0],"PASS")
        self.assertEqual(assess(case("D04K"),CLEAN+k[:-1])[0],"FAIL")
    def test_mode1_profile_and_readiness(self):
        self.assertEqual(CHAIN_2C,("2C-entry","D05-p","D05-r"))
        phases=["COLD_HEALTHY_BASELINE"]+["COLD_HEALTHY_PROFILE"]*5+["ALARM_RETURN","ALARM_BASELINE"]+["ALARM_PROFILE"]*5+["RECOVERED_BEFORE_WRITE"]+["HEALTHY_PROFILE"]*5+["ALARM_RETURN"]
        rows=[f"PROFILE,{p},{i},"
              + ("1500" if p=="COLD_HEALTHY_BASELINE" else "10" if p in ("COLD_HEALTHY_PROFILE","ALARM_PROFILE","HEALTHY_PROFILE") else "0")
              + ",100,0,0002,0414,"+("0020" if p.startswith("ALARM") else "0000")+",087A1E40" for i,p in enumerate(phases)]
        prefix=["CAN_STATUS_BEFORE_TRACE_DUMP"]+CLEAN+["BUFFERED_TRACE,count=837,overflow=0",
            "FRAME,999,TERMINAL_HEARTBEAT,0x702,1,04"]
        suffix=["D05_TERMINAL_RX,result=PASS,heartbeats=1","CAN_STATUS_AFTER_TRACE_DUMP"]+CLEAN
        p=prefix+["D05_STARTUP,PASS","D05_PROFILE_END,alarm_write=1,recovery=1,healthy_write=1,alarm_return=1,samples=20,reason=COMPLETE"]+rows+suffix
        self.assertEqual(assess(case("D05-p"),p)[0],"PASS")
        self.assertEqual(assess(case("D05-p"),p[:-1])[0],"FAIL")
        self.assertEqual(assess(case("D05-p"),[l for l in p if not l.startswith("D05_TERMINAL_RX,")])[0],"FAIL")
        self.assertEqual(assess(case("D05-p"),[l.replace("result=PASS,heartbeats=1","result=FAIL,heartbeats=1") for l in p])[0],"FAIL")
        self.assertEqual(assess(case("D05-p"),[l.replace("TERMINAL_HEARTBEAT,0x702,1,04","TERMINAL_HEARTBEAT,0x702,1,05") for l in p])[0],"FAIL")
        self.assertEqual(assess(case("D05-p"),p[:-1]+[p[-1].replace("222","223")])[0],"FAIL")
        self.assertEqual(assess(case("D05-p"),p+["RX drops: 6"])[0],"FAIL")
        self.assertEqual(assess(case("D05-p"),[l.replace(",0,100,0,0002,",",10,100,0,0002,") for l in p])[0],"FAIL")
        r=prefix+["D05_STARTUP,PASS",
            "D05_RECOVERY_READINESS,PASS_REGISTER_ONLY,alarm_return=1,target_raw=00000000,actual_raw=087A1E40,velocity_raw=0001,reason=NONE",
            "D05_PROFILE_END,alarm_write=0,recovery=0,healthy_write=0,alarm_return=1,samples=1,reason=COMPLETE",rows[-1]]+suffix
        self.assertEqual(assess(case("D05-r"),r)[0],"PASS")
        self.assertEqual(assess(case("D05-r"),r[:-1])[0],"FAIL")
    def test_d05_control_original_sequence(self):
        self.assertEqual(CHAIN_2T,("D05-t",))
        rows=[f"CONTROL,{word:04X},{word:04X},{sw:04X},0000,087A1E40,087A1E40,0000,0000,1"
              for word,sw in ((0,0x0414),(6,0x0434),(7,0x0437),(15,0x0437),(2,0x0434),(0,0x0434))]
        lines=["CAN_STATUS_BEFORE_TRACE_DUMP"]+CLEAN+["BUFFERED_TRACE,count=837,overflow=0",
            "FRAME,999,TERMINAL_HEARTBEAT,0x702,1,04","D05_STARTUP,PASS"]+rows+[
            "D05_CONTROL_END,COMPLETE_REGISTER_ONLY,steps=6,cache_ack=1,cache_raw=087A1E40,alarm_return=1,reason=NONE",
            "PROFILE,ALARM_RETURN,123,0,100,0,0000,0434,0020,087A1E40",
            "D05_PROFILE_END,alarm_write=0,recovery=0,healthy_write=0,alarm_return=1,samples=1,reason=COMPLETE",
            "D05_TERMINAL_RX,result=PASS,heartbeats=1","CAN_STATUS_AFTER_TRACE_DUMP"]+CLEAN
        self.assertEqual(assess(case("D05-t"),lines)[0],"PASS")
        self.assertEqual(assess(case("D05-t"),[l for l in lines if l!=rows[3]])[0],"FAIL")
        self.assertEqual(assess(case("D05-t"),[l.replace("0007,0007,0437","0007,0007,0414") for l in lines])[0],"FAIL")
        self.assertEqual(assess(case("D05-t"),lines+["RX drops: 1"])[0],"FAIL")
    def test_batch_phase_contract(self):
        self.assertEqual(TAIL_2B,("D03-abort","D03-modes","D03-recover","D04L","D04M","D04N"))
        rows={cid:{"status":"PASS"} for cid in CHAIN_2A}
        rows["D04D"]["status"]="VENDOR_SPECIFIC"
        rows["D04-fast"]["status"]="REVIEW"
        self.assertTrue(eligible_for_next("2A",CHAIN_2A,rows,True,1))
        self.assertFalse(eligible_for_next("2A",CHAIN_2A,rows,False,1))
        self.assertFalse(eligible_for_next("2A",CHAIN_2A,rows,True,2))
        rows["D04H"]["status"]="NOT RUN"
        self.assertFalse(eligible_for_next("2A",CHAIN_2A,rows,True,1))
        rows["D04H"]["status"]="VENDOR_SPECIFIC"
        self.assertFalse(eligible_for_next("2A",CHAIN_2A,rows,True,1))
    def test_watchdog_outcomes(self):
        l=["HEARTBEAT_TRAIN,tx=30,drive_rx=29",
           "OBSERVED_04,elapsed_since_last_tx_us=2010000",
           "SILENCE_OBSERVATION,drive_rx=20,observed_04=1",
           "D04L WATCHDOG_CANDIDATE: observed 04",
           "D04L CHARACTERIZATION COMPLETE;"]
        self.assertEqual(assess(case("D04L"),CLEAN+l)[0],"PASS")
        self.assertEqual(assess(case("D04L"),CLEAN+l[:-1])[0],"FAIL")
        m=["ALARM_SNAPSHOT,alarm=0x0020,status=0x0414,control=0x0002,requested_mode=7",
           "D04M POST_READ_STATE,04_OBSERVED","D04M CHARACTERIZATION COMPLETE."]
        self.assertEqual(assess(case("D04M"),CLEAN+m)[0],"PASS")
        self.assertEqual(assess(case("D04M"),CLEAN+m[:-1])[0],"FAIL")
        n=["HEARTBEAT_TRAIN,tx=30,drive_rx=30,mean_us=100100,min_us=99000,max_us=102000",
           "RECOVERY_SNAPSHOT,preop_seen=1,alarm=0x0000","D05_PLANNING_SNAPSHOT,actual_raw=0x00000001",
           "AFTER_SILENCE,drive_rx=20,relatched=1,alarm=0x0020",
           "D04N RECOVERY_OBSERVATION,ALARM_CLEARED_AND_PREOP_OBSERVED","D04N WATCHDOG_RETURN,OBSERVED"]
        self.assertEqual(assess(case("D04N"),CLEAN+n)[0],"PASS")
        self.assertEqual(assess(case("D04N"),CLEAN+n[:-1])[0],"FAIL")
        self.assertEqual(assess(case("D04N"),CLEAN+n+["TEC: 1"])[0],"FAIL")
    def test_2a_chain_exact_order(self):
        self.assertEqual(CHAIN_2A,("2A-entry","D04B","D04C","D04-fast","D04D","D04E","D04F","D04G","D04H"))
        self.assertEqual(tuple(c["id"] for c in CASES if c["mode"]=="CHAIN"),CHAIN_2A+CHAIN_2B_FULL+CHAIN_2C+CHAIN_2T)
    def test_2a_fast_review(self):
        lines=["PRODUCER_MS,100","MONITOR_START,heartbeat_ms=300,feedback_ms=3000,duration_s=10",
            "SUMMARY,hb=100,intervals=99,fb=0,malformed=0,hb_loss=0,hb_return=0,fb_loss=1,fb_return=0,latch=0x02",
            "HB_INTERVAL_US,min=100000,mean=100000,max=100000"]+[f"HEARTBEAT,{i},{i*100000},0x05" for i in range(1,101)]
        self.assertTrue(fast_heartbeat_expected(lines))
        for old,new in (("latch=0x02","latch=0x03"),("hb_loss=0","hb_loss=1"),("max=100000","max=300000"),("0x05","0x04"),("PRODUCER_MS,100","PRODUCER_MS,1000")):
            self.assertFalse(fast_heartbeat_expected([l.replace(old,new) for l in lines]))
        self.assertFalse(fast_heartbeat_expected(lines[:-1]))
    def test_2a_original_completion_markers(self):
        b=["WRITE_ACK,PASS","AFTER,1","D04B CONFIGURATION ACK/READBACK: PASS;"]
        self.assertEqual(assess(case("D04B"),CLEAN+b)[0],"PASS")
        self.assertEqual(assess(case("D04B"),CLEAN+b[:-1])[0],"FAIL")
        h=["CYCLE,1,PASS","CYCLE,2,PASS","CYCLE,3,PASS","D04H REPEATABILITY: PASS"]+["STOP_SILENCE,PASS","STOP_SDO_NO_RESPONSE,PASS"]*3
        self.assertEqual(assess(case("D04H"),CLEAN+h)[0],"PASS")
        self.assertEqual(assess(case("D04H"),CLEAN+h[:-1])[0],"FAIL")
        self.assertEqual(assess(case("D04H"),CLEAN+h+["TEC: 1"])[0],"FAIL")
    def test_2a_post_stop_evidence(self):
        e=["SUMMARY,total=0,hb=0,pdo=0,other=0,invalid=0,errors=0","D04E: NO FRAMES OBSERVED."]
        self.assertEqual(assess(case("D04E"),CLEAN[:-1]+[CLEAN[-1].replace("222","0")]+e)[0],"PASS")
        self.assertEqual(assess(case("D04E"),CLEAN+e)[0],"FAIL")
        f=["D04F RESULT: NO_SDO_RESPONSE;"]
        counters=CLEAN[:-1]+[CLEAN[-1].replace("222","1")]
        self.assertEqual(assess(case("D04F"),counters+f)[0],"PASS")
        self.assertEqual(assess(case("D04F"),counters)[0],"FAIL")
        self.assertEqual(assess(case("D04F"),counters+["D04F RESULT: VALID_SDO_RESPONSE;"])[0],"FAIL")
        self.assertEqual(assess(case("D04F"),counters+["D04F RESULT: EXPLICIT_ABORT;"])[0],"FAIL")
        self.assertEqual(assess(case("D04F"),counters+f+["FRAME,123,RX_OBSERVED,0x582,8,0000000000000000"])[0],"FAIL")
    def test_2a_restart_reason(self):
        ready="REG_READY,version=2a,joint=2,node=2"
        for bad in ("rst:0x1 (POWERON_RESET)",ready):
            b=self.mock(["REG_RESTART",bad,ready])
            b.ready=ready
            with self.assertRaises(RuntimeError):
                b.restart()
        b=self.mock(["REG_RESTART","rst:0xc (SW_CPU_RESET)",ready])
        b.ready=ready
        b.restart()
        self.assertEqual(b.sent,["NEXT"])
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

class Batch3EvidenceTests(unittest.TestCase):
    def fixture(self):
        return [
            "TWAI_DIAG_CONFIG,sample_requested_permill=0,tx_fence=0,retry=0",
            "REG3_RESULT,ENTRY,PASS,mode=1,rpdo4_type=255,sync_control=0,cache=0AD84C51",
            "REG3_RESULT,PAIRED,PASS,cycles=5000,reads=10000,max_release_to_pair_us=692,reason=NONE",
            "REG3_RESULT,STRESS,PASS,reads=4000,max_request_to_rx_us=346,reason=NONE",
            "State: 0","TEC: 0","REC: 0","Bus errors: 0","RX drops: 0","TX blocked: NO",
            "TWAI_DIAG,attempts=15859,successes=15859,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=4",
            "REG3_END,COMPLETE_READ_ONLY,hb=166,cache=0AD84C51,actual=0AD84C52",
        ]
    def test_reviewed_campaign_inventory(self):
        from batch3_campaign import READ_IDS,HOST_CASES
        self.assertTrue(set(READ_IDS+tuple(HOST_CASES)) <= {c["id"] for c in CASES if c["batch"]==3})
    def test_valid_evidence(self):
        from batch3_campaign import assess_readonly
        self.assertTrue(all(v[0]=="PASS" for v in assess_readonly(self.fixture()).values()))
    def test_missing_terminal(self):
        from batch3_campaign import assess_readonly
        self.assertFalse(any(v[0]=="PASS" for v in assess_readonly(self.fixture()[:-1]).values()))
    def test_errors_or_reset_reject_pass(self):
        from batch3_campaign import assess_readonly
        for extra in ("TEC: 8","Bus errors: 1","rst:0xc","REG3_END,STOPPED"):
            with self.subTest(extra=extra):
                self.assertFalse(any(v[0]=="PASS" for v in assess_readonly(self.fixture()+[extra]).values()))
    def test_pair_deadline(self):
        from batch3_campaign import assess_readonly
        rows=assess_readonly([l.replace("pair_us=692","pair_us=2000") for l in self.fixture()])
        self.assertEqual(rows["DREG3R-paired"][0],"FAIL")
        self.assertNotEqual(rows["DREG3R-stress"][0],"PASS")
    def test_wrong_cache_or_tx_count(self):
        from batch3_campaign import assess_readonly
        for old,new in (("successes=15859","successes=15858"),("hb=166,cache=0AD84C51","hb=166,cache=0AD84C52")):
            self.assertFalse(any(v[0]=="PASS" for v in assess_readonly([l.replace(old,new) for l in self.fixture()]).values()))
    def test_blocked_entry_not_pass(self):
        from batch3_campaign import assess_readonly
        rows=assess_readonly(["REG3_RESULT,ENTRY,BLOCKED,reason=REGISTER_CHANGED","REG3_END,STOPPED"])
        self.assertEqual(rows["DREG3R-entry"][0],"BLOCKED")
        self.assertEqual(rows["DREG3R-paired"][0],"NOT RUN")

class Batch4EvidenceTests(unittest.TestCase):
    def fixture(self):
        return [
            "D08_W_END,STOPPED,stage=2,commands=2,samples=357,reason=U_CONTROLLER_HB",
            "D08_W_DETAIL,tec=8,rec=0,errors=1,drops=0,quiet=1",
            "D08_W_MANUAL_PROFILE,requested_rpm=100,reached=0,stop_budget_ms=1800",
            "D08_W_LAST_TX_BEFORE_CLEANUP,id=77F,callback_seen=1,callback_ok=0",
            "D2D_TX_FENCE,enabled=1,before=3116,after=3116,fail=0",
            "D2D_BUS_ERROR,flags=00000010,ack_err=1",
            "D08_W_ABORT,attempt=0,tx_done=0,stop_unverified=1",
            "W_SAMPLE,5793982,2,100,0,181947480,000F,0037,8,11233,5762030,181947479,00000000,00000064,0000",
            "W_SAMPLE,11021971,2,100,1000,182204641,000F,0437,8,11233,10956093,182200974,00000062,00000064,0000",
        ]
    def test_actual_ack_fault(self):
        from batch4_evidence import assess_motion_log
        result=assess_motion_log(self.fixture())
        self.assertEqual(result["DREG4W"],"FAIL")
        self.assertTrue(result["ack_error_observed"])
        self.assertEqual(result["last_tx_id"],"77F")
        self.assertTrue(result["position_change_observed"])
        self.assertEqual(result["peak_abs_motor_rpm"],100)
        self.assertEqual(result["dependent_motion"],"BLOCKED")
    def test_missing_or_duplicate_terminal(self):
        from batch4_evidence import assess_motion_log
        for lines in ([],self.fixture()[1:],self.fixture()+self.fixture()[:1]):
            self.assertEqual(assess_motion_log(lines)["DREG4W"],"FAIL")
    def test_complete_is_review_only(self):
        from batch4_evidence import assess_motion_log
        lines=["D08_W_END,COMPLETE,stage=7,reason=NONE",
            "D08_W_DETAIL,tec=0,rec=0,errors=0,drops=0,quiet=1",
            "D08_W_MANUAL_PROFILE,reached=1",
            "D2D_TX_FENCE,enabled=1,before=3116,after=3116,fail=0"]
        result=assess_motion_log(lines)
        self.assertEqual(result["DREG4W"],"REVIEW")
        self.assertEqual(result["physical_normal_stop"],"UNVERIFIED")
        self.assertEqual(result["full_batch4"],"NOT QUALIFIED")
        self.assertEqual(assess_motion_log(lines+["rst:0xc"])["DREG4W"],"FAIL")

class ModularCampaignTests(unittest.TestCase):
    def test_fresh_reference_signed_and_identity(self):
        from run_regression import discovery_reference,reference_matches
        ref=discovery_reference([
            "DISCOVERY,2,0x6064,0,4,0xFFFFFFFF",
            "DISCOVERY,2,0x6041,0,2,0x00000414",
            "DISCOVERY,2,0x1017,0,2,0x000003E8"],2)
        reads=["READ,1,INITIAL,0x6064,OK,-2,0x00000000,300",
               "READ,2,INITIAL,0x6041,OK,0x0414,0x00000000,300"]
        self.assertTrue(reference_matches(reads,ref))
        self.assertFalse(reference_matches(reads+reads[:1],ref))
        self.assertFalse(reference_matches([reads[0].replace("-2","100"),reads[1]],ref))
        self.assertFalse(reference_matches(reads,{}))
    def test_observation_timing(self):
        from run_regression import observation_timing
        self.assertEqual(observation_timing(100),(300,3000,10))
        self.assertEqual(observation_timing(1000),(3000,3000,12))
        self.assertIsNone(observation_timing(0))
        self.assertIsNone(observation_timing(65536))
    def test_offline_firmware_evidence(self):
        from batch3_campaign import OFFLINE_CASES,assess_offline
        lines=["REG3O_BEGIN"]+[m+","+v+",physical_can_tx=0" for m,v in OFFLINE_CASES.values()]+["REG3O_END,COMPLETE_OFFLINE,physical_can_tx=0"]
        self.assertEqual(len(OFFLINE_CASES),8)
        self.assertTrue(all(v[0]=="PASS" for v in assess_offline(lines).values()))
        self.assertFalse(any(v[0]=="PASS" for v in assess_offline(lines[:-1]).values()))
        self.assertFalse(any(v[0]=="PASS" for v in assess_offline(lines+["rst:0xc"]).values()))
        self.assertEqual(assess_offline(lines+lines[1:2])["D05-offline-x"][0],"FAIL")
    def test_selected_node_timing_profile(self):
        from batch3_campaign import assess_readonly
        lines=Batch3EvidenceTests().fixture()
        lines.insert(1,"REG3_PROFILE,joint=4,node=9,nmt=05,cw=0002,sw=0414,alarm=0000,producer_ms=1000")
        self.assertTrue(all(v[0]=="PASS" for v in assess_readonly(lines,4,9).values()))
        self.assertFalse(any(v[0]=="PASS" for v in assess_readonly(lines,4,4).values()))
        self.assertFalse(any(v[0]=="PASS" for v in assess_readonly([l.replace("producer_ms=1000","producer_ms=0") for l in lines],4,9).values()))
    def test_preflight_evidence(self):
        from batch4_campaign import assess_preflight
        lines=["REG4P_RESULT,ENTRY,PASS,reason=NONE",
            "D2D_TX_FENCE,enabled=1,before=16546,after=16546,fail=0",
            "D2D_ERROR_SUMMARY,events=0,trace_drops=0","D2D_ARB,recovered=0,last_us=0",
            "REG4P_RESULT,W_FEEDBACK_ORDER,PASS,groups=2000,reads=16000,max_read_us=422,max_group_us=2934",
            "REG4P_END,COMPLETE_READ_ONLY,tec=0,rec=0,errors=0,drops=0,arb=0,quiet=1,reason=NONE"]
        self.assertEqual(assess_preflight(lines)[0],"PASS")
        self.assertEqual(assess_preflight(lines[:-1])[0],"FAIL")
        self.assertEqual(assess_preflight(lines+["rst:0xc"])[0],"FAIL")
        self.assertEqual(assess_preflight([lines[0].replace("PASS","BLOCKED")])[0],"BLOCKED")
    def test_active_stationary_requires_clean_exit(self):
        from batch4_campaign import assess_stationary
        lines=["D08_K_END,COMPLETE,groups=500,reads=4000,max_sdo_us=390,max_group_us=3100,hb=160,hb_max_gap_us=100500,rpdo=0,sync=0,reason=NONE",
            "D08_K_BUS,tec=0,rec=0,errors=0,drops=0,quiet=1,phase=6,config=5,index=6064",
            "D2D_TX_FENCE,enabled=1,before=5000,after=5000,fail=0",
            "D2D_ERROR_SUMMARY,events=0,trace_drops=0","D2D_ARB,recovered=0,last_us=0","REG4K_END,RETURNED"]
        self.assertEqual(assess_stationary(lines)[0],"PASS")
        self.assertEqual(assess_stationary(lines[:-1])[0],"FAIL")
        self.assertEqual(assess_stationary([l.replace("phase=6","phase=4") for l in lines])[0],"FAIL")
        self.assertEqual(assess_stationary([l.replace("tec=0","tec=8") for l in lines])[0],"FAIL")
    def test_inventory_contains_campaign_cases(self):
        from batch3_campaign import OFFLINE_CASES,READ_IDS
        inventory={c["id"]:c for c in CASES}
        for cid in tuple(OFFLINE_CASES)+READ_IDS+("DREG4P","DREG4K","DREG4W"):
            self.assertEqual(inventory[cid]["mode"],"CAMPAIGN")

class WarmBatch1Tests(unittest.TestCase):
    def test_only_warm_batch1_uses_watchdog_policy(self):
        from run_regression import d03_selector
        self.assertEqual(d03_selector(case("D03-r"),SimpleNamespace(power_state="warm")),"warm-r")
        self.assertEqual(d03_selector(case("D03-r"),SimpleNamespace(power_state="cold")),"r")
        self.assertEqual(d03_selector(case("D03-cold"),SimpleNamespace(power_state="warm")),"cold")
        self.assertEqual(d03_selector(case("D03-abort"),SimpleNamespace(power_state="warm")),"abort")
    def test_warm_alarm_is_not_readiness_or_failure_of_can(self):
        marker="REG_D03_WATCHDOG,READ_ONLY,sw=0434,alarm=0020"
        good=CLEAN+[marker,"D03 ACQUISITION: PASS"]
        self.assertEqual(assess(case("D03-r"),good)[0],"PASS")
        self.assertIn("no drive readiness",assess(case("D03-r"),good)[1])
        self.assertEqual(assess(case("D03-p"),good)[0],"REVIEW")
        self.assertEqual(assess(case("D03-abort"),good)[0],"FAIL")
        self.assertEqual(assess(case("D03-r"),CLEAN+[marker.replace("0020","0040"),"D03 ACQUISITION: PASS"])[0],"FAIL")
        self.assertEqual(assess(case("D03-r"),CLEAN+[marker,"D03 ACQUISITION: FAIL/STOPPED"])[0],"FAIL")

class Batch1EntryTests(unittest.TestCase):
    def test_retained_enable_with_watchdog_blocks_campaign(self):
        from run_regression import batch1_entry_state
        rows=["DISCOVERY,2,0x6040,0,2,0x0000000F",
              "DISCOVERY,2,0x6041,0,2,0x00000437",
              "DISCOVERY,2,0x260E,0,2,0x00000020",
              "DISCOVERY,2,0x60FF,0,4,0x00000000"]
        self.assertFalse(batch1_entry_state(rows,2)[0])
        self.assertIn("CW=000F,SW=0437",batch1_entry_state(rows,2)[1])
        self.assertTrue(batch1_entry_state([r.replace("0000000F","00000000").replace("00000437","00000434") for r in rows],2)[0])
        self.assertFalse(batch1_entry_state(rows[:-1],2)[0])
        self.assertFalse(batch1_entry_state(rows,4)[0])

class QualificationEvidenceTests(unittest.TestCase):
    def test_evidence_for_application_relative_moves_requires_all_eight(self):
        from batch4_evidence import assess_reviewed_motion
        lines=CLEAN+["ENABLE,PASS","HOLD,PASS","STOP,PASS","DISABLE,PASS",
                     "TRACE_OVERFLOW,0","DREG4J_END,COMPLETE,absolute=4,relative=4"]
        lines += [f"MOVE,{i},100,100,0,100,1.0,0,4,PASS" for i in range(1,9)]
        self.assertEqual(assess_reviewed_motion("position",lines)["D06-m"][0],"REVIEW")
        self.assertEqual(assess_reviewed_motion("position",lines[:-1])["D06-m"][0],"FAIL")
        self.assertEqual(assess_reviewed_motion("position",lines+["rst:0xc"])["D06-m"][0],"FAIL")

    def test_remaining_batch2_audits_before_commissioning_and_skips_2a(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import Mock, patch
        from batch_orchestrator import run_batch2

        args=SimpleNamespace(joint=2,node=2,model="M8025B",supply_v=34.0,port="COM3",
                             remaining_j2=True,resume_from=None,power_state="cold",build_dir=None)
        phases={"2A":CHAIN_2A,"2B-full":CHAIN_2B_FULL,"2C-profile":CHAIN_2C,"2C-control":CHAIN_2T}
        cases=[entry for entry in CASES if entry["batch"]==2]
        for status in ("FAIL","PASS"):
            with self.subTest(status=status), TemporaryDirectory() as tmp:
                calls=[]
                audit=Mock(side_effect=lambda *_: (calls.append("audit") or status,"fixture"))
                phase=Mock(side_effect=lambda cmd,**_: (calls.append(cmd[cmd.index("--phase")+1]) or 2))
                with patch("batch_orchestrator.capture_position_audit",audit), \
                     patch("batch_orchestrator.git_provenance",return_value={"revision":"test"}), \
                     patch("batch_orchestrator.write_reports"), patch("builtins.print"), \
                     patch("builtins.input",return_value="cold"):
                    run_batch2(args,Path(tmp),cases,phases,phase)
                self.assertEqual(calls,["audit"] if status=="FAIL" else ["audit","2B-full"])

    def test_reset_containment_needs_one_ordered_expected_restart(self):
        from batch3_campaign import assess_reset_containment
        lines=[
            "D08_AR_PRE,RESETTING,neutral=0AD84C56,staged=0AD84C66,held=0AD84C56,rpdo=1,tpdo=1,sync=0",
            "rst:0xc (SW_CPU_RESET)",
            "D08_AR_BOOT,reset_reason=3,neutral=0AD84C56,staged=0AD84C66,application_tx=0",
            "D08_AR_POST,PASS_RESET_CACHE_ONLY,reset_reason=3,passive_state=04,passive_hb=32,"
            "passive_tx=0,cw=0002,sw=0414,alarm=0020,mode=7,neutral=0AD84C56,staged=0AD84C66,"
            "cache=0AD84C56,actual=0AD84C53,velocity=0000,profile=0,velocity_target=0,"
            "sync_control=0,hb_tx=0,rpdo=0,sync=0,config=0,tec=0,rec=0,errors=0,drops=0,quiet=1,reason=NONE",
            "DREG3A_END,RETURNED",
        ]
        self.assertEqual(assess_reset_containment(lines)[0],"PASS")
        self.assertEqual(assess_reset_containment(lines[:1]+lines[2:])[0],"FAIL")
        self.assertEqual(assess_reset_containment(lines+[lines[1]])[0],"FAIL")
        self.assertEqual(assess_reset_containment(lines[:3]+[lines[3].replace("hb_tx=0","hb_tx=1")]+lines[4:])[0],"FAIL")
    def test_unit_bound_j2_profile(self):
        from motor_profiles import PROFILES
        self.assertTrue(PROFILES[2].is_j2_reference(2,"M8025BE25B100L"))
        self.assertFalse(PROFILES[2].is_j2_reference(9,"M8025B"))
        self.assertFalse(PROFILES[3].is_j2_reference(2,"M8025B"))
        with self.assertRaises(ValueError):
            PROFILES[2].record("M8025B",24.0)
        self.assertIsNone(PROFILES[2].calibrated_travel_raw)

    def test_confirmed_j1_j3_variant_ratings(self):
        from motor_profiles import PROFILES
        for joint in (1, 3):
            with self.subTest(joint=joint):
                p = PROFILES[joint]
                self.assertEqual(p.variant, "M8010BE17B100L")
                self.assertEqual((p.reduction, p.rated_current_a, p.max_motor_rpm), (101, 3.5, 2000))
                self.assertTrue(p.matches_nameplate("m8010BE17B100L"))
                self.assertTrue(p.matches_nameplate("M8010B"))
                self.assertFalse(p.matches_nameplate("M8010BE17B80L"))
                for voltage in (32.4, 39.6):
                    self.assertTrue(p.record(p.variant, voltage)["nameplate_matches_profile"])
                for voltage in (30.0, 40.0):
                    with self.assertRaises(ValueError):
                        p.record(p.variant, voltage)
                self.assertIsNone(p.identity)
                self.assertIsNone(p.calibrated_travel_raw)
                self.assertFalse(p.is_j2_reference(joint, p.variant))

    def test_report_evidence_hash_and_missing_log(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from regression_report import verify_manifest, write_reports
        with TemporaryDirectory() as temp:
            folder=Path(temp)
            meta={"joint":2,"node":2,"batch":1,"revision":"revision","source_sha256":"source"}
            cases=[{"id":"example","scope":"Discovery","reason":""}]
            rows={"example":("PASS","Read")}
            write_reports(folder,cases,rows,meta)
            report=json.loads((folder/"report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["tests"][0]["verdict"],"FAIL")
            log=folder/"example.log"
            log.write_text("PROD_END,COMPLETE\n",encoding="utf-8")
            write_reports(folder,cases,{"example":("PASS","Read")},meta)
            verify_manifest(folder,meta,("example",),{"example":"PASS"})
            log.write_text("changed\n",encoding="utf-8")
            with self.assertRaises(ValueError):
                verify_manifest(folder,meta,("example",),{"example":"PASS"})

    def test_production_upload_fixture_and_corruption(self):
        from motor_profiles import PROFILES
        from production_probe import FEEDBACK_KEYS, IDENTITY_KEYS, STARTUP_KEYS, assess_production, startup_contract
        rows=["State: 0"]+[line.replace("222",str(len(IDENTITY_KEYS)+len(STARTUP_KEYS)+len(FEEDBACK_KEYS))) for line in CLEAN]+["PROD_BEGIN,joint=2,node=2"]
        for (index,sub),value in zip(IDENTITY_KEYS,PROFILES[2].identity):
            rows.append(f"PROD_SDO,{index:04X},{sub},4,{value:08X},2,12,1")
        for index,sub in STARTUP_KEYS:
            width,value=startup_contract(2)[index,sub]
            rows += [f"PROD_EXPECT,{index:04X},{sub},{width},{value:08X}",
                     f"PROD_SDO,{index:04X},{sub},{width},{value:08X},2,12,1"]
        for (index,sub),width in zip(FEEDBACK_KEYS,(2,4)):
            rows.append(f"PROD_SDO,{index:04X},{sub},{width},00000000,2,12,1")
        rows += ["PROD_HEARTBEAT,seen=1,state=5,controller_tx=0","PROD_END,COMPLETE"]
        self.assertTrue(all(v[0]=="PASS" for v in assess_production(rows,2,2,"M8025B").values()))
        self.assertTrue(all(v[0]=="FAIL" for v in assess_production(rows+[rows[-1]],2,2,"M8025B").values()))
        self.assertTrue(all(v[0]=="FAIL" for v in assess_production(rows,2,3,"M8025B").values()))
        for index,bad in ((0x260E,0x20),(0x261C,1),(0x261C,255)):
            with self.subTest(index=index,bad=bad):
                altered=[line.replace(f"PROD_SDO,{index:04X},0,2,00000000",
                                      f"PROD_SDO,{index:04X},0,2,{bad:08X}") for line in rows]
                self.assertEqual(assess_production(altered,2,2,"M8025B")["PROD-startup"][0],"REVIEW")
                wrong_expect=[line.replace(f"PROD_EXPECT,{index:04X},0,2,00000000",
                                            f"PROD_EXPECT,{index:04X},0,2,{bad:08X}") for line in altered]
                self.assertTrue(all(v[0]=="FAIL" for v in assess_production(wrong_expect,2,2,"M8025B").values()))
        wrong_width=[line.replace("PROD_SDO,261C,0,2,","PROD_SDO,261C,0,4,") for line in rows]
        self.assertEqual(assess_production(wrong_width,2,2,"M8025B")["PROD-startup"][0],"FAIL")

if __name__=="__main__":
    unittest.main()
