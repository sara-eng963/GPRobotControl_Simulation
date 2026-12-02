"""Source-only addition: run manually; synthetic ELF evidence never ARM results."""
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1] / 'benchmarks'))
from membench.common import BenchmarkError
from membench.static import aggregate
from membench.qualification import build, check_candidate, markdown, policy, workloads


def fixture():
    cores=[]
    for core,flash in (("CM7",0x08000000),("CM4",0x08100000)):
        cores.append(dict(core=core,elf=core+".elf",elf_sha256=core,
            flash_payload_bytes=32,flash_span_bytes=32,flash_ranges=[(flash,flash+32)],
            allocations=[],reservations=[],symbols={},msp_minimum_bytes=16))
    cores[0]["allocations"]=[dict(core="CM7",section=".bss",bank="AXI",region="RAM",start=0x24000000,end=0x24000010)]
    cores[0]["reservations"]=[dict(owner="CM7",kind="minimum MSP",start=0x240000F0,end=0x24000100)]
    shared=dict(owner="CM7",kind="shared partition",region="SRAM4_IPC",start=0x38000000,end=0x38000080)
    for c in cores: c["reservations"].append(shared.copy())
    return dict(production=cores,static=aggregate(cores),diagnostics=[])


def candidate(q):
    return dict(name="synthetic",banks=[dict(name=r["bank"],base=r["base"],size_bytes=r["candidate_span_bytes"],
        cores=r["owners"],dma=True,shared=True) for r in q["banks"] if r["candidate_span_bytes"]],
        flash=[dict(base=q["flash"]["fixed_base"],size_bytes=q["flash"]["candidate_end_exclusive"]-q["flash"]["fixed_base"])])


class Qualification(unittest.TestCase):
    def test_span_is_not_committed_or_sections(self):
        q=build(fixture()); b=next(r for r in q["banks"] if r["bank"]=="AXI")
        self.assertEqual((b["section_bytes"],b["committed_bytes"],b["address_span_bytes"]),(16,32,256))
        self.assertEqual(b["candidate_span_bytes"],256)
        self.assertIsNone(q["definitive_minimum_ram_bytes"])
        self.assertIsNone(q["msp"]["observed_peak_bytes"])

    def test_shared_ownership_and_no_duplicate_reservations(self):
        q=build(fixture()); b=next(r for r in q["banks"] if r["bank"]=="SRAM4")
        self.assertEqual(b["committed_bytes"],128)
        self.assertEqual(b["owners"],["CM4","CM7"])
        self.assertTrue(b["shared_required"])

    def test_flash_gap_and_unspecified_allowances(self):
        f=build(fixture())["flash"]
        self.assertEqual(f["combined_payload_bytes"],64)
        self.assertEqual(f["combined_image_spans_bytes"],64)
        self.assertEqual(f["fixed_layout_bytes"],0x100020)
        self.assertEqual(len(f["unspecified_allowances"]),3)

    def test_explicit_margins_and_zero_allowance(self):
        q=build(fixture(),dict(ram_margin_bytes=dict(AXI=8),flash_margin_bytes=16,bootloader_bytes=0))
        self.assertEqual(q["banks"][2]["candidate_span_bytes"],264)
        self.assertNotIn("bootloader_bytes",q["flash"]["unspecified_allowances"])
        self.assertEqual(q["flash"]["candidate_end_exclusive"]-q["flash"]["fixed_end_exclusive"],16)

    def test_invalid_policy_sizes_and_keys(self):
        for config in ([],dict(flash_margin_bytes=True),dict(flash_margin_bytes=-1),dict(flash_margin_bytes=1.5),
                       dict(ram_margin_bytes=dict(UNKNOWN=1)),dict(unknown=1)):
            with self.subTest(config=config),self.assertRaises(BenchmarkError): policy(config)

    def test_fit_is_never_qualification(self):
        q=build(fixture()); result=check_candidate(q,candidate(q))
        self.assertEqual(result["status"],"CURRENT_LAYOUT_FITS_NOT_QUALIFIED")
        self.assertTrue(result["unknown_allowances"])

    def test_large_wrong_bank_does_not_substitute(self):
        q=build(fixture()); c=candidate(q); c["banks"][0]["name"]="DTCM"
        self.assertEqual(check_candidate(q,c)["status"],"INCOMPATIBLE_CURRENT_LAYOUT")

    def test_bank_base_capacity_access_and_shared_contract(self):
        q=build(fixture())
        for field,value in (("base",0x24001000),("size_bytes",32),("cores",[])):
            c=candidate(q); c["banks"][0][field]=value
            self.assertTrue(check_candidate(q,c)["failures"])
        c=candidate(q); c["banks"][-1]["shared"]=False
        self.assertTrue(check_candidate(q,c)["failures"])

    def test_payload_only_flash_rejected(self):
        q=build(fixture()); c=candidate(q); c["flash"][0]["size_bytes"]=64
        self.assertTrue(check_candidate(q,c)["failures"])

    def test_malformed_duplicate_and_overlapping_maps_rejected(self):
        q=build(fixture())
        for mutate in (lambda c:c["banks"].append(c["banks"][0].copy()),
                       lambda c:c["flash"].append(c["flash"][0].copy()),
                       lambda c:c["flash"][0].pop("base")):
            c=candidate(q); mutate(c)
            with self.assertRaises(BenchmarkError): check_candidate(q,c)

    def test_missing_providers_remain_unknown_not_zero(self):
        q=build(fixture())
        self.assertTrue(all(not r["production_linked"] and r["missing_memory_bytes"] is None for r in q["completeness"]))
        d=fixture(); d["production"][0]["symbols"]["board_supply_commissioned_config"]=dict(kind="T",size=4,address=0x08000004)
        self.assertTrue(build(d)["completeness"][0]["production_linked"])
        self.assertFalse(build(d)["completeness"][0]["physical_behavior_verified"])

    def test_no_source_only_workload_pass(self):
        self.assertTrue(all(r["status"]=="UNVERIFIED" for r in workloads({})))
        rows=workloads(dict(validation="PASS",stress_profile="arc"))
        self.assertEqual(next(r for r in rows if r["scenario"]=="Arc geometry")["status"],"MEASURED")
        self.assertEqual(next(r for r in rows if r["scenario"]=="IPC peer loss/restart")["status"],"UNVERIFIED")

    def test_dma_requirement_and_adjacent_flash_regions(self):
        d=fixture(); d["production"][0]["allocations"][0]["section"]=".dma_rx_d2"
        d["static"]=aggregate(d["production"]); q=build(d); c=candidate(q)
        c["banks"][0]["dma"]=False
        self.assertTrue(check_candidate(q,c)["failures"])
        c=candidate(q); f=c["flash"][0]; end=f["base"]+f["size_bytes"]
        c["flash"]=[dict(base=f["base"],size_bytes=0x100000),dict(base=f["base"]+0x100000,size_bytes=end-f["base"]-0x100000)]
        self.assertFalse(check_candidate(q,c)["failures"])

    def test_runtime_usage_does_not_enlarge_static_budget(self):
        d=fixture(); before=build(d)
        d["application_runtime"]=dict(validation="PASS",samples=[dict(observed_peak_heap_bytes=999999)])
        after=build(d)
        self.assertEqual(before["banks"],after["banks"])
        self.assertEqual(after["runtime"]["status"],"MEASURED")
        self.assertIsNone(after["definitive_minimum_ram_bytes"])

    def test_cm4_failed_diagnostic_is_not_measured(self):
        d=fixture(); d["diagnostics"]=[dict(core="CM4",validation="FAIL",samples=[])]
        self.assertEqual(build(d)["cm4_native"]["status"],"UNVERIFIED")

    def test_reports_and_partial_audit(self):
        q=build(fixture()); text=markdown(q)
        for word in ("LINKER-DERIVED","ASSUMED","UNVERIFIED","fixed layout","Production completeness"):
            self.assertIn(word,text)
        self.assertEqual(build({})["status"],"UNVERIFIED")
        self.assertIn("UNVERIFIED",markdown(build({})))

if __name__=="__main__": unittest.main()
