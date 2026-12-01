import sys
from pathlib import Path
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).parents[1]/'laptop'))
from hope_keyboard_walk import KeyboardWalk, NEUTRAL

def state(mode="WALK_STAND", request=4, boot=12):
    return SimpleNamespace(boot_id=boot, session_fingerprint=15, run_mode=mode, last_action_id=request)

def frame(seq=1, stamp=100000, gesture=37, held=1):
    return [1,12,15,gesture,seq,stamp,held,held,0,0]

def step(k, t, s=None, armed=False, allowed=True):
    s = s or state()
    return k.tick(t, 100+t, s, [1,s.boot_id,1,2,0,1,0,0,0,int(armed)], allowed)

def start(k):
    k.receive(frame(), 100, 0, state(), 2, True)
    k.receive(frame(2,100100),100.1,.1,state(),2,True)
    assert step(k,.19)[1] == 'enter_teleop'

def test_start_needs_new_press_matching_stand_identity_and_liveness():
    for s, phase, allowed, data in (
        (state('PD_STAND'),2,True,frame()),(state('TELEOP'),2,True,frame()),(state(),1,True,frame()),
        (state(),2,False,frame()),(state(boot=33),2,True,frame()),(state(),2,True,frame(seq=2)),
        (state(),2,True,frame(stamp=99500)),(state(),2,True,frame(held=0)),
        (state(),2,True,[1,12,15,37,1,100000,1,float('nan'),0,0])):
        k=KeyboardWalk();k.receive(data,100,0,s,phase,allowed);assert step(k,.01)==(None,None)

def test_neutral_release_cancels_before_entry_and_late_heartbeat_cannot_revive():
    k=KeyboardWalk();k.receive(frame(),100,0,state(),2,True)
    k.receive(frame(2,100030,held=0),100.03,.03,state(),2,True);assert step(k,.05)[1] is None
    k.receive(frame(3,100060),100.06,.06,state(),2,True);assert step(k,.08)==(None,None)

def test_foreign_teleop_or_new_mode_never_grants_velocity():
    k=KeyboardWalk();start(k)
    k.acknowledge(True,'request=95 action=ENTER_TELEOP result=ALREADY_SET boot=12')
    assert step(k,.20,state('TELEOP',95))==(None,None)
    k=KeyboardWalk();start(k)
    k.acknowledge(True,'request=95 action=ENTER_TELEOP result=APPLIED boot=12')
    assert step(k,.21,state('TELEOP',55))[0][1]==NEUTRAL
    assert step(k,.22,state('DOCK',56))[0][1]==NEUTRAL
    assert step(k,.23)==(None,None)

def test_release_while_rpc_inflight_returns_owned_mode_to_stand_without_moving():
    k=KeyboardWalk();start(k)
    k.receive(frame(3,100200,held=0),100.2,.20,state(),2,True)
    k.acknowledge(True,'request=95 action=ENTER_TELEOP result=APPLIED boot=12')
    assert step(k,.21,state('TELEOP',95))[0][1]==NEUTRAL
    assert step(k,.23,state('TELEOP',95))[1]=='enter_pd_stand'
    assert step(k,.24)==(None,None)
