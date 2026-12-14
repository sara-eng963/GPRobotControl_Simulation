"""Interpret J2 cold diagnostics against the recorded hardware baseline."""
import re


def cold_diagnostics(results, logs):
    """Refine existing assessments. Identity and all supporting captures must agree."""
    if results.get("PROD-identity", ("",))[0] != "PASS":
        return
    prod = logs.get("PROD-identity", ())
    cold_objects = (
        ("PROD_SDO,1017,0,2,000003E8,", "PROD_EXPECT,1017,0,2,00000064"),
        ("PROD_SDO,1403,2,1,000000FF,", "PROD_EXPECT,1403,2,1,00000001"),
    )
    difference = results.get("PROD-startup", ("", ""))
    if (difference == ("REVIEW", "1017:00 expected (2, 100), observed (2, 1000); "
                       "1403:02 expected (1, 1), observed (1, 255)") and
            all(sum(line.startswith(prefix) for line in prod) == 1 and prod.count(expected) == 1
                for prefix, expected in cold_objects)):
        results["PROD-startup"] = (
            "VENDOR_SPECIFIC", "Verified J2 cold defaults 1000 ms and type 255. Commissioned targets are 100 ms and type 1.")
    if results.get("PROD-startup", ("",))[0] != "VENDOR_SPECIFIC":
        return

    maps = ("PDO,RPDO4,0x00000502,255,32", "PDO,TPDO4,0x00000482,255,48",
            "MAP,RPDO4,1,0x607A,0,32", "MAP,TPDO4,1,0x6064,0,32",
            "MAP,TPDO4,2,0x6041,0,16", "DEFAULT_CHECK,TPDO4,MATCH")
    for cid in ("D03-cold", "D03-r", "D03-a"):
        lines = logs.get(cid, ())
        if (results.get(cid, ("",))[0] == "REVIEW" and
                [line for line in lines if line.startswith("DEFAULT_CHECK,") and not line.endswith(",MATCH")]
                == ["DEFAULT_CHECK,RPDO4,RECONCILE_WITH_2A"] and
                all(lines.count(record) == 1 for record in maps)):
            results[cid] = ("VENDOR_SPECIFIC", "Verified PDO4 COB-IDs and mappings. RPDO4 type 255 is the J2 cold default; the commissioned type is 1.")

    timer = [line for line in logs.get("D03-9", ()) if re.fullmatch(
        r"OBJECT,\d+,2,0x1803,5,tpdo4_event_timer,OK,2,[0-9A-F]+,0x00000000,0,0,raw_unverified,0x00000000", line)]
    lines = logs.get("D04", ())
    if (results.get("D04", ("",))[0] == "REVIEW" and results.get("D03-9", ("",))[0] == "PASS"
            and len(timer) == 1 and results.get("D03-r", ("",))[0] == "VENDOR_SPECIFIC"):
        summary = [line for line in lines if line.startswith("SUMMARY,")]
        intervals = [line for line in lines if line.startswith("HB_INTERVAL_US,")]
        healthy = re.fullmatch(r"SUMMARY,hb=(\d+),intervals=(\d+),fb=0,malformed=0,hb_loss=0,hb_return=0,fb_loss=1,fb_return=0,latch=0x02",
                               summary[0]) if len(summary) == 1 else None
        timing = re.fullmatch(r"HB_INTERVAL_US,min=(\d+),mean=(\d+),max=(\d+)",
                              intervals[0]) if len(intervals) == 1 else None
        if (healthy and int(healthy[1]) >= 10 and int(healthy[2]) == int(healthy[1])-1 and timing and
                900000 <= int(timing[1]) <= int(timing[2]) <= int(timing[3]) <= 1100000):
            results["D04"] = ("VENDOR_SPECIFIC", "Cold heartbeat timing verified. The idle TPDO4 latch agrees with type 255 and event timer zero; triggered feedback and fault return require separate evidence.")
