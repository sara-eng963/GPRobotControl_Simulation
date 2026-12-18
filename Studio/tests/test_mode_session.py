from types import SimpleNamespace
from robot_studio.modules.mode_testing.session import ModeSession
from robot_studio.communication.protocol import MotorSettings, SettlingSettings

def status(state, mode=0):
    return SimpleNamespace(state=state, mode=mode)

def test_all_modes_prepare_after_verified_initialization():
    s=ModeSession()
    settings=MotorSettings()
    for mode in (1,3,7):
        args=(mode,SettlingSettings()) if mode!=7 else (mode,)
        s.initialized(settings)
        s.observe(status(1))
        assert s.prepare_blocker(2,True,settings,args) is None
        assert not s.can_start(2,True,settings,args)
        s.prepared(status(2,mode),args)
        s.observe(status(2,mode))
        assert s.can_start(2,True,settings,args)
        s.observe(status(5,mode))
        assert not s.can_start(2,True,settings,args)
        assert s.prepare_blocker(2,True,settings,args) is None

def test_settling_edit_requires_prepare_not_initialize():
    s=ModeSession()
    settings=MotorSettings()
    s.initialized(settings)
    args=(1,SettlingSettings())
    s.prepared(status(2,1),args)
    s.observe(status(2,1))
    changed=(1,SettlingSettings(2400,7,20))
    assert not s.can_start(2,True,settings,changed)
    assert s.prepare_blocker(2,True,settings,changed) is None
    s.prepared(status(2,1),changed)
    assert s.can_start(2,True,settings,changed)

def test_common_setting_change_and_revert():
    s=ModeSession()
    settings=MotorSettings()
    args=(7,)
    s.initialized(settings)
    assert s.prepare_blocker(2,True,MotorSettings(consumer_timeout=1000),args)
    assert s.prepare_blocker(2,True,settings,args) is None

def test_poll_cannot_authorize_start_or_revalidate_fault():
    s=ModeSession()
    settings=MotorSettings()
    args=(7,)
    s.initialized(settings)
    s.observe(status(2,7))
    assert not s.can_start(3,True,settings,args)
    s.prepared(status(2,7),args)
    assert s.can_start(3,True,settings,args)
    s.observe(status(6,7))
    s.observe(status(1))
    assert s.prepare_blocker(3,True,settings,args)
    s.initialized(settings)
    assert s.prepare_blocker(3,True,settings,args) is None
    assert not s.can_start(3,True,settings,args)

def test_switch_mode_busy_and_rejected_prepare():
    s=ModeSession()
    settings=MotorSettings()
    args=(1,SettlingSettings())
    s.initialized(settings)
    s.prepared(status(2,1),args)
    s.observe(status(2,1))
    assert not s.can_start(2,False,settings,args)
    assert not s.can_start(2,True,settings,(7,))
    s.invalidate_preparation()
    assert not s.can_start(2,True,settings,args)
    s.observe(status(3,1))
    assert s.prepare_blocker(2,True,settings,args)
    s.reset()
    assert s.prepare_blocker(None,True,settings,args)

def test_24v_initialization_authorizes_regression():
    s=ModeSession()
    settings=MotorSettings(nominal_voltage=24)
    s.initialized(settings)
    for args in ((1,SettlingSettings()),(3,SettlingSettings()),(7,)):
        assert s.prepare_blocker(4,True,settings,args) is None
        assert not s.can_start(4,True,settings,args)
