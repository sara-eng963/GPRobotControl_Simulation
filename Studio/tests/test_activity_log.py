from types import SimpleNamespace
from robot_studio.modules.activity_log.model import ActivityHistory


def status(state, mode=7, step=0, reason="NONE"):
    return SimpleNamespace(state=state, mode=mode, step=step,
        total=4500 if mode==7 else 10, position=0xffffffff, velocity=65533,
        statusword=0x0434, reason=reason)


def test_poll_traffic_retained_but_not_events():
    h = ActivityHistory()
    for i in range(100):
        h.capture(f"> MODE_STATUS,{i+1}")
        h.capture(f"STUDIO,3,{i+1},MODE_STATE,1,0,0,0,12,0,1076,NONE")
    assert len(h.raw)==200 and not h.events
    assert "MODE_STATUS,100" in h.raw_text()


def test_validated_milestones_and_fault():
    h=ActivityHistory()
    h.observe_mode(status(2),3)
    h.observe_mode(status(3),3)
    for step in range(4500):
        h.observe_mode(status(3,step=step),3)
    h.observe_mode(status(5,step=4500),3)
    assert len(h.events)==12
    assert h.events[-1].level=="PASS"
    assert "position -1" in h.events[-1].detail and "velocity -3" in h.events[-1].detail
    h.observe_mode(status(6,step=4500,reason="TEST_FAULT"),3)
    assert h.events[-1].level=="ERROR"
    assert h.events[-1].matches("test_fault")


def test_diagnostics_and_bounded_retention():
    h=ActivityHistory(event_limit=2,raw_limit=3)
    h.capture("MOTION_PREFLIGHT,PASS,cycles=4500")
    h.capture("CAN_STATUS,state=ERROR_ACTIVE,tec=8,rec=0")
    h.capture("MODE7_STREAM,MOTION_RELEASE_DEADLINE,cycles=14")
    raw, event=h.capture("STUDIO,3,1,ERR,LOCKED_CONTROLLER_HEARTBEAT_TX")
    assert raw[1] is not None and event is None
    assert h.events_dropped==1 and h.raw_dropped==1
    assert [e.level for e in h.events]==["WARN","ERROR"]
    assert "older lines evicted: 1" in h.raw_text()
    assert "LOCKED_CONTROLLER_HEARTBEAT_TX" in h.raw_text()


def test_sdo_progress_and_reset():
    h=ActivityHistory()
    for step in (0,0,1,1,2):
        h.observe_mode(status(3,mode=1,step=step),2)
    assert len(h.events)==3
    h.reset_mode()
    assert h.observe_mode(status(3,mode=1,step=2),2) is not None
