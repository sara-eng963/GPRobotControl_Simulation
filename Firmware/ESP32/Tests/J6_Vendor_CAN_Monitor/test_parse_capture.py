import unittest
from parse_capture import parse
REQ="MON_RX,100,00000606,8,0,4041600000000000,SDO_UPLOAD"
REP="MON_RX,200,00000586,8,0,4B41600014040000,SDO_UPLOAD_REPLY"
def capture(*rows,overflow=0,errors=0,end=400000):
    return "\n".join([f"CAPTURE_BEGIN,BENCH_ACK,0,{end}",*rows,f"CAPTURE_END,{len(rows)},{overflow},0,{errors},0,{errors},0,0"])
class Tests(unittest.TestCase):
    def test_match(self):
        r=parse(capture(REQ,REP));self.assertEqual(r["latency_us"]["mean"],100);self.assertEqual(r["live_authorization"],"BLOCKED")
    def test_duplicate(self):
        r=parse(capture(REQ,REQ.replace(",100,",",150,"),REP));self.assertEqual(r["transactions"],{"AMBIGUOUS_DUPLICATE":2})
    def test_duplicate_timeout(self):
        r=parse(capture(REQ,REQ.replace(",100,",",150,"),"MON_RX,300000,00000706,1,0,05,NODE_HEARTBEAT"));self.assertEqual(r["transactions"],{"AMBIGUOUS_DUPLICATE":2})
    def test_wrong_response_cs(self):
        with self.assertRaises(ValueError):parse(capture(REQ,REP.replace("4B4160","604160")))
    def test_timeout(self):
        self.assertEqual(parse(capture(REQ))["transactions"],{"NO_MATCH_IN_WINDOW":1})
    def test_boundary(self):
        self.assertEqual(parse(capture(REQ,end=200))["transactions"],{"CAPTURE_ENDED":1})
    def test_orphan(self):
        self.assertEqual(parse(capture(REP))["categories"],{"ORPHAN_SDO_UPLOAD_REPLY":1})
    def test_abort(self):
        r=parse(capture(REQ,REP.replace("4B41600014040000,SDO_UPLOAD_REPLY","8041600000000206,SDO_ABORT")));self.assertEqual(r["transactions"],{"MATCHED_ABORT":1})
    def test_errors(self):
        self.assertEqual(parse(capture("MON_ERROR,100,0x00000010",errors=1))["capture_quality"],"REVIEW_REQUIRED")
    def test_overflow(self):
        self.assertEqual(parse(capture(REQ,overflow=1))["capture_quality"],"REVIEW_REQUIRED")
    def test_truncation(self):
        with self.assertRaises(ValueError):parse(capture(REQ).split("CAPTURE_END")[0])
    def test_bad_dlc(self):
        with self.assertRaises(ValueError):parse(capture(REQ.replace(",8,0,",",7,0,")))
    def test_unknown(self):
        r=parse(capture("MON_RX,100,00000000,2,0,8006,NMT"));self.assertEqual(r["categories"],{"NMT":1});self.assertEqual(r["live_authorization"],"BLOCKED")
if __name__=="__main__":unittest.main()
