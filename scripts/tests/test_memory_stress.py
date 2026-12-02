"""Manual-run host regressions. Synthetic evidence never establishes ARM coverage."""
import copy
import json
import tempfile
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1] / 'benchmarks'))
from membench.common import BenchmarkError
from membench.application import FIELDS, EXPECTED_TASKS, validate as validate_application
from membench.stress import (HEADER,CYCLES,WORDS,GUARD,DRIVER_CAPACITY,PROFILES,FAULTS,
    configuration,decode,validate_agreement,validate_fault,summarize_runs,markdown)
import test_memory_benchmark as legacy
import test_memory_qualification as qualification_tests
from memory_benchmark import write_reports
from membench.qualification import build as qualification_build


def fixture(repetitions=2,profile="baseline",samples=512,mode=0):
    expected=configuration(profile,repetitions)
    r=legacy.ApplicationEvidence.evidence(); r["repetitions"]=repetitions; r["stress_profile"]=profile
    final=r["samples"][-1]; final.update(heap_arena_bytes=15360,minimum_ever_free_heap_bytes=13120,observed_peak_heap_bytes=2240)
    for t in final["tasks"]:
        t.update(observed_used_stack_bytes=t["allocated_stack_bytes"]-400,minimum_remaining_stack_bytes=400)
    data=dict(zip(FIELDS,final["application_words"]))
    data.update(validations=repetitions,storage_commits=repetitions,playbacks=repetitions+1,
        validated_samples=repetitions*samples,storage_writes=repetitions*samples,
        playback_samples=(repetitions+1)*samples,expected_playback_samples=(repetitions+1)*samples)
    if mode:
        phase,mask={1:(2,6),2:(5,30),3:(3,14),4:(4,14),5:(2,6)}[mode]
        state=3 if mode==3 else 2 if mode==4 else 11
        code={1:0x2E111,2:0x60012,3:0,4:28,5:0x2E018}[mode]
        data.update(phase=phase,completed_mask=mask,last_state=state,last_fault=0 if mode in (3,4) else code,
            validations=1 if mode==2 else 0,storage_commits=1 if mode==2 else 0,playbacks=0,
            validated_samples=samples if mode==2 else 0,storage_writes=64 if mode==4 else samples if mode==2 else 0,
            last_execution_error=18 if mode==2 else 0,last_validation_result=3 if mode==4 else 0,
            last_validation_error=28 if mode==4 else 0)
    final["application_words"]=[data[k] for k in FIELDS]
    w=[0]*WORDS; cap=expected["storage_samples"]; slot=((4096+cap*24+4095)//4096)*4096
    count=0 if mode else repetitions
    w[:20]=[0x5354524D,1,repetitions,count,cap,DRIVER_CAPACITY,24,slot,mode,
            100 if mode else 0,300 if mode else 0,data.get("last_state",0) if mode else 0,
            code if mode else 0,1 if mode else 0,1,GUARD,count*samples,0,0,0]
    if mode==1: w[18]=1
    if mode==2: w[19]=1
    if mode==3: w[17]=1
    if mode==2: w[16]=samples
    if mode==4: w[16]=128
    w[-1]=GUARD
    for i in range(count):
        plays=2 if i==0 else 1
        record=[10+i*20,20+i*20,13120,13120,13120,1,samples,1,plays,samples*plays,0,samples,0,0,0,0]
        record += [100]*len(EXPECTED_TASKS)+[0xFFFFFFFF]*(32-len(EXPECTED_TASKS))
        w[HEADER+i*48:HEADER+(i+1)*48]=record
    phase=9 if mode else 4
    score=64*1024//64+102*1024//512+3*1024//32+240*1024//256
    o=[1,150,phase,64,0,102,3,240,0,10,13120,13120,0,0,0,score]
    start=HEADER+CYCLES*48+phase*16; w[start:start+16]=o
    w[-7:-1]=[64,0,102,3,240,0]
    r["stress_words"]=w
    return r,expected


class StressConfiguration(unittest.TestCase):
    def test_all_profiles_and_defaults(self):
        self.assertEqual(configuration("capacity")["storage_samples"],20000)
        self.assertEqual(configuration()["storage_samples"],10000)
        for p in PROFILES: self.assertEqual(configuration(p)["profile"],p)
        self.assertEqual(len(FAULTS),5)

    def test_capacity_and_repetition_boundaries(self):
        for n in (2048,DRIVER_CAPACITY): self.assertEqual(configuration(storage_samples=n)["storage_samples"],n)
        for k,v in (("storage_samples",2047),("storage_samples",DRIVER_CAPACITY+1),
                    ("repetitions",1),("repetitions",33),("repetitions",True),("profile","unknown")):
            with self.subTest(k=k,v=v),self.assertRaises(BenchmarkError): configuration(**{k:v})
        with self.assertRaises(BenchmarkError): configuration("long-line",storage_samples=9999)

    def test_real_build_and_cli_wiring(self):
        root=Path(__file__).resolve().parents[2]
        variants=(root/"scripts/benchmarks/membench/variants.py").read_text()
        for token in ('support/"stress_memory.c"','MEMBENCH_REPETITIONS','MEMBENCH_STORAGE_SAMPLES','MEMBENCH_FAULT_MODE',
                      '"single_line_stream_next"','"single_circular_stream_next"'):
            self.assertIn(token,variants)
        cli=(root/"scripts/benchmarks/memory_benchmark.py").read_text()
        for token in ('choices=PROFILES','"--repetitions"','"--storage-samples"'): self.assertIn(token,cli)


class CycleAndOverlapEvidence(unittest.TestCase):
    def decode(self,r,e):
        f=r["samples"][-1]
        return decode(r["stress_words"],f["tasks"],f["heap_arena_bytes"],e)

    def test_three_cycles_integrate_with_existing_acceptance(self):
        r,e=fixture(3); validate_application(r)
        s=self.decode(r,e); validate_agreement(s,r["application"],r["samples"][-1])
        self.assertEqual(s["cycles_completed"],3)
        self.assertEqual(s["generated_samples"],1536)
        self.assertEqual(s["cycles"][0]["playbacks"],2)
        self.assertEqual(s["cycles"][-1]["tasks"][0]["remaining_bytes"],400)

    def test_missing_truncated_guards_and_image_identity(self):
        r,e=fixture()
        for w in ([],r["stress_words"][:-1]):
            with self.assertRaises(BenchmarkError): decode(w,r["samples"][-1]["tasks"],15360,e)
        for at,value in ((0,0),(1,2),(2,3),(3,1),(4,2048),(5,10000),(6,32),(7,1),(8,1),(15,0),(WORDS-1,0),(18,1)):
            bad=copy.deepcopy(r); bad["stress_words"][at]=value
            with self.subTest(at=at),self.assertRaises(BenchmarkError): self.decode(bad,e)

    def test_leak_allocation_corruption_and_incomplete_cycle(self):
        for offset,value in ((3,13000),(5,0),(6,511),(8,1),(9,1),(11,513),(13,8),(14,1),(15,1),(16,0),(47,1)):
            r,e=fixture(); r["stress_words"][HEADER+offset]=value
            with self.subTest(offset=offset),self.assertRaises(BenchmarkError): self.decode(r,e)
        r,e=fixture(); r["stress_words"][HEADER+48+16]=101
        with self.assertRaises(BenchmarkError): self.decode(r,e)

    def test_capacity_means_actual_near_limit_not_metadata(self):
        r,e=fixture(profile="capacity",samples=20000-512)
        self.assertEqual(self.decode(r,e)["tested_samples_per_cycle"],[19488,19488])
        for samples in (19487,20001):
            r,e=fixture(profile="capacity",samples=samples)
            with self.assertRaises(BenchmarkError): self.decode(r,e)

    def test_co_observed_tuple_not_independent_maxima(self):
        r,e=fixture(); s=self.decode(r,e); o=s["heaviest_observed_overlap"]
        self.assertEqual(o["occupancy"]["validation_queue"],64)
        self.assertEqual(o["occupancy"]["trajectory_ring"],0)
        self.assertEqual(o["tick"],150)
        self.assertIsNone(s["production_capacity_samples"])
        self.assertIn("not sums",s["interpretation"])

    def test_occupancy_overrun_score_and_missing_observations(self):
        start=HEADER+CYCLES*48+4*16
        for at,value in ((start+3,65),(start+4,513),(start+5,513),(start+6,33),
                         (start+7,257),(start+8,257),(start+15,1),(14,0),(WORDS-7,63)):
            r,e=fixture(); r["stress_words"][at]=value
            with self.subTest(at=at),self.assertRaises(BenchmarkError): self.decode(r,e)
        r,e=fixture(); r["stress_words"][start:start+16]=[0]*16
        with self.assertRaises(BenchmarkError): self.decode(r,e)

    def test_successful_storage_batch_boundary(self):
        r,e=fixture(); start=HEADER+CYCLES*48+4*16
        r["stress_words"][start+8]=256
        r["stress_words"][-2]=256
        s=self.decode(r,e)
        self.assertEqual(s["independent_occupancy_maxima"]["storage_read_batch_samples"],256)

    def test_overlap_profile_requires_actual_concurrent_observations(self):
        r,e=fixture(profile="overlap"); self.decode(r,e)
        start=HEADER+CYCLES*48+4*16
        r["stress_words"][start+5]=0
        r["stress_words"][start+15]-=102*1024//512
        with self.assertRaises(BenchmarkError): self.decode(r,e)

    def test_global_counters_must_agree_with_cycles(self):
        r,e=fixture(); validate_application(r); s=self.decode(r,e)
        r["application"]["storage_writes"]+=1
        with self.assertRaises(BenchmarkError): validate_agreement(s,r["application"],r["samples"][-1])


class FaultAndReportEvidence(unittest.TestCase):
    def test_all_supported_production_policies(self):
        for profile,mode in FAULTS.items():
            r,e=fixture(profile=profile,mode=mode); validate_fault(r,e,mode)
            self.assertEqual(r["validation"],"PASS")
            self.assertEqual(r["stress"]["cycles_completed"],0)

    def test_wrong_fault_unobserved_injection_and_unrelated_failure(self):
        for at,value in ((9,0),(10,99),(11,2),(12,0xDEAD),(13,0)):
            r,e=fixture(profile="can-heartbeat-loss",mode=1); r["stress_words"][at]=value
            with self.subTest(at=at),self.assertRaises(BenchmarkError): validate_fault(r,e,1)
        r,e=fixture(profile="ft-timeout",mode=3); r["samples"][-1]["dynamic_allocation_failures"]=1
        with self.assertRaises(BenchmarkError): validate_fault(r,e,3)
        r,e=fixture(profile="storage-write-failure",mode=4)
        r["samples"][-1]["application_words"][FIELDS.index("storage_commits")]=1
        with self.assertRaises(BenchmarkError): validate_fault(r,e,4)

    def test_real_loss_counters_are_required(self):
        for profile,index in (("can-heartbeat-loss",18),("can-feedback-loss",19),("ft-timeout",17)):
            mode=FAULTS[profile]; r,e=fixture(profile=profile,mode=mode)
            r["stress_words"][index]=0
            with self.subTest(profile=profile),self.assertRaises(BenchmarkError): validate_fault(r,e,mode)

    def test_fault_stage_and_stack_evidence_required(self):
        r,e=fixture(profile="can-feedback-loss",mode=2)
        r["samples"][-1]["application_words"][FIELDS.index("completed_mask")]=6
        with self.assertRaises(BenchmarkError): validate_fault(r,e,2)
        r,e=fixture(profile="ipc-interruption",mode=5); r["samples"][-1]["tasks"][0]["switches"]=0
        with self.assertRaises(BenchmarkError): validate_fault(r,e,5)

    def test_reporting_pipeline_writes_matching_evidence(self):
        r,e=fixture(); validate_application(r)
        r["stress"]=decode(r["stress_words"],r["samples"][-1]["tasks"],15360,e)
        r["runtime_stress_summary"]=summarize_runs(r)
        data=qualification_tests.fixture()
        for c in data["production"]:
            c["sram_section_bytes"]=sum(a["end"]-a["start"] for a in c["allocations"])
            c["freertos_heap_arena_bytes"]=0
        r["image"]=data["production"][0]; r["static"]=data["static"]
        data.update(application_runtime=r,outcome="SYNTHETIC_TEST",full_runtime_status="UNVERIFIED",date_utc="fixture",errors=[])
        data["qualification"]=qualification_build(data)
        class Writer:
            def __init__(self,out): self.out=out
            def save_commands(self): (self.out/"commands.json").write_text("[]")
        with tempfile.TemporaryDirectory() as directory:
            out=Path(directory); write_reports(out,data,Writer(out))
            saved=json.loads((out/"results.json").read_text())
            self.assertEqual(saved["application_runtime"]["runtime_stress_summary"]["maximum_observed_heap_bytes"],2240)
            for filename in ("report.md","engineering.md"):
                text=(out/filename).read_text()
                self.assertEqual(text.count("## Runtime stress evidence"),1)
                self.assertIn("2240",text)
                self.assertIn("UNVERIFIED",text)
                self.assertIn("not a simultaneous",text)

    def test_per_execution_maxima_and_report_consistency(self):
        r,e=fixture(); validate_application(r)
        r["stress"]=decode(r["stress_words"],r["samples"][-1]["tasks"],15360,e)
        fault,fe=fixture(profile="ft-timeout",mode=3); validate_fault(fault,fe,3)
        fault["samples"][-1]["observed_peak_heap_bytes"]=2500
        r["fault_test"]=fault
        summary=summarize_runs(r)
        self.assertEqual(summary["maximum_observed_heap_bytes"],2500)
        self.assertEqual(summary["heap_peak_execution"],"fault")
        self.assertEqual(len(summary["executions"]),2)
        self.assertIn("not a simultaneous",markdown(summary))
        self.assertIn("validation_queue",markdown(summary))
        r["fault_test"]["validation"]="FAIL"
        rejected=summarize_runs(r)
        self.assertEqual(rejected["maximum_observed_heap_bytes"],2240)
        self.assertEqual(rejected["rejected_executions"][0]["execution"],"fault")

if __name__=="__main__": unittest.main()
