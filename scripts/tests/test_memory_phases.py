"""Manual-run regression tests for checkpoint evidence and no-double-counting."""
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1] / 'benchmarks'))
from membench.phases import summarize, attribution
from membench.common import BenchmarkError

class PhaseEvidence(unittest.TestCase):
    def words(self):
        w=[0x50484D42,1,10,32]+[0]*400
        for i in range(10):
            r=[1,100+i,800,700,750,1,0,0]+[0xFFFFFFFF]*32
            r[8]=100-i
            w[4+40*i:44+40*i]=r
        return w
    def test_cumulative_not_independent(self):
        d=summarize(self.words(),[dict(name="task",allocated_stack_bytes=512)],1000)
        self.assertIsNone(d["rows"][0]["tasks"][0]["independent_phase_peak_bytes"])
        self.assertEqual(d["rows"][0]["sampled_heap_peak_bytes"],250)
        self.assertEqual(d["rows"][0]["lifetime_heap_peak_bytes"],300)
        self.assertEqual(d["checkpoint_phases_with_largest_envelope"],["Fault/E-stop"])
    def test_dynamic_stack_not_added_twice(self):
        static=summarize(self.words(),[dict(name="task",allocated_stack_bytes=512,allocation="static")],1000)
        dynamic=summarize(self.words(),[dict(name="task",allocated_stack_bytes=512,allocation="dynamic")],1000)
        self.assertEqual(dynamic["largest_observed_cumulative_envelope_bytes"],250)
        self.assertGreater(static["largest_observed_cumulative_envelope_bytes"],250)
    def test_missing_phase_explicit(self):
        w=self.words(); w[4]=0
        self.assertEqual(summarize(w,[dict(name="task",allocated_stack_bytes=512)],1000)["rows"][0]["status"],"UNMEASURED")
    def test_corrupt_counters_rejected(self):
        for index,value in [(0,0),(7,900),(12,1000)]:
            w=self.words(); w[index]=value
            with self.assertRaises(BenchmarkError): summarize(w,[dict(name="task",allocated_stack_bytes=512)],1000)
    def test_attribution_reconciles_and_dynamic_stack_subset(self):
        image=dict(sram_section_bytes=3000,allocations=[dict(bank="SRAM4",start=0,end=100)])
        final=dict(heap_arena_bytes=1000,tasks=[dict(name="A",allocation="static",allocated_stack_bytes=500),dict(name="D",allocation="dynamic",allocated_stack_bytes=300)])
        a=attribution(image,final)
        self.assertEqual(a["other_sections_including_providers_bytes"],1400)
        self.assertEqual(a["dynamic_stack_reservations_inside_heap_bytes"],300)
if __name__=="__main__": unittest.main()
