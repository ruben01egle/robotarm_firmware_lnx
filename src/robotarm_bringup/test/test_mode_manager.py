"""Stop priority of the mode manager against a fake controller manager."""

import asyncio

from controller_manager_msgs.srv import SwitchController
import pytest
import rclpy
from robotarm_bringup.mode_manager import ModeError
from robotarm_bringup.mode_manager import ModeManager
from robotarm_bringup.modes import MANAGED_CONTROLLERS
from robotarm_bringup.modes import MODES
from robotarm_interface.msg import RobotarmMode as M
from robotarm_interface.srv import SetMode

BEST_EFFORT = SwitchController.Request.BEST_EFFORT
STRICT = SwitchController.Request.STRICT
JSB = 'joint_state_broadcaster'


class FakeControllerManager:
    """Controller manager state with calls that can be held in flight."""

    def __init__(self, mode):
        spec = MODES[mode]
        self.hardware = 'active' if spec.hardware_active else 'inactive'
        self.active = set(spec.controllers) | {JSB}
        self.loaded = set(MANAGED_CONTROLLERS) | {JSB}
        self.calls = []
        self.switches = []
        self.hardware_changes = []
        self.fail_switches = 0
        self._gates = {}

    def hold(self, call):
        """Hold the next call of this kind, returns (entered, release) events."""
        gate = (asyncio.Event(), asyncio.Event())
        self._gates[call] = gate
        return gate

    async def _step(self, call):
        self.calls.append(call)
        gate = self._gates.pop(call, None)
        if gate is not None:
            gate[0].set()
            await gate[1].wait()

    async def read_state(self):
        await self._step('read')
        return self.hardware, set(self.active), set(self.loaded)

    async def switch(self, activate, deactivate, strictness=STRICT):
        await self._step('switch')
        self.switches.append((list(activate), list(deactivate), strictness))
        if self.fail_switches:
            self.fail_switches -= 1
            raise ModeError('controller switch rejected: fake')
        if strictness == STRICT and (set(deactivate) - self.active or set(activate) & self.active):
            raise ModeError('controller switch rejected: strict')
        self.active = (self.active - set(deactivate)) | set(activate)

    async def set_hardware(self, _state_id, label):
        await self._step('hardware')
        self.hardware_changes.append(label)
        self.hardware = label

    async def set_ff(self, _ramp_start):
        await self._step('ff')


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def make():
    nodes = []

    def make_node(mode):
        node = ModeManager()
        cm = FakeControllerManager(mode)
        node._read_state = cm.read_state
        node._switch_controllers = cm.switch
        node._set_hardware_state = cm.set_hardware
        node._set_ff_ramp_start = cm.set_ff

        async def sleep(_seconds):
            await asyncio.sleep(0)
        node._sleep = sleep
        nodes.append(node)
        return node, cm

    yield make_node
    for node in nodes:
        node.destroy_node()


def request(node, mode):
    req = SetMode.Request()
    req.target.mode = mode
    return node._on_set_mode(req, SetMode.Response())


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, 5.0))


def managed(cm):
    return cm.active & MANAGED_CONTROLLERS


# ---------------------------------------------------------------------------------------------
# stop without a running switch


@pytest.mark.parametrize('mode', [m for m in MODES if MODES[m].controllers])
def test_stop_deactivates_every_managed_controller_best_effort(make, mode):
    node, cm = make(mode)
    res = run(request(node, M.STOPPED))
    assert res.success, res.message
    assert res.mode.mode == M.STOPPED
    assert managed(cm) == set()
    assert JSB in cm.active
    assert cm.switches == [([], sorted(MODES[mode].controllers), BEST_EFFORT)]
    assert cm.hardware_changes == []


def test_stop_from_limp_stays_limp(make):
    node, cm = make(M.LIMP)
    res = run(request(node, M.STOPPED))
    assert res.success, res.message
    assert res.mode.mode == M.LIMP
    assert cm.hardware == 'inactive'
    assert cm.switches == [] and cm.hardware_changes == []


def test_stop_when_stopped_changes_nothing(make):
    node, cm = make(M.STOPPED)
    res = run(request(node, M.STOPPED))
    assert res.success and res.mode.mode == M.STOPPED
    assert cm.switches == [] and cm.hardware_changes == []


def test_stop_retries_a_failed_switch_once(make):
    node, cm = make(M.TRAJECTORY)
    cm.fail_switches = 1
    res = run(request(node, M.STOPPED))
    assert res.success, res.message
    assert res.mode.mode == M.STOPPED
    assert len(cm.switches) == 2


def test_stop_reports_failure_if_the_retry_fails_too(make):
    node, cm = make(M.TRAJECTORY)
    cm.fail_switches = 2
    res = run(request(node, M.STOPPED))
    assert not res.success
    assert res.mode.mode == M.TRAJECTORY
    assert len(cm.switches) == 2


def test_stop_reports_failure_if_the_arm_is_not_stopped_afterwards(make):
    node, cm = make(M.ARMED)
    original = cm.switch

    async def switch_that_restarts(activate, deactivate, strictness=STRICT):
        await original(activate, deactivate, strictness)
        cm.active.add('hold_controller')
    cm.switch = switch_that_restarts
    node._switch_controllers = switch_that_restarts
    res = run(request(node, M.STOPPED))
    assert not res.success
    assert res.mode.mode not in (M.STOPPED, M.LIMP)


# ---------------------------------------------------------------------------------------------
# stop against a running switch


def test_stop_aborts_a_running_switch_after_its_call_in_flight(make):
    node, cm = make(M.ARMED)
    entered, release = cm.hold('switch')

    async def scenario():
        switch = asyncio.create_task(request(node, M.TRAJECTORY))
        await entered.wait()
        stop = asyncio.create_task(request(node, M.STOPPED))
        for _ in range(10):
            await asyncio.sleep(0)
        assert not stop.done(), 'stop must wait, not be rejected'
        release.set()
        return await switch, await stop

    switch, stop = run(scenario())
    assert not switch.success
    assert switch.message == 'aborted by stop'
    assert stop.success, stop.message
    assert stop.mode.mode == M.STOPPED
    assert managed(cm) == set()
    assert cm.hardware == 'active'


def test_stop_aborts_a_switch_from_limp_before_the_hardware_is_activated(make):
    node, cm = make(M.LIMP)
    entered, release = cm.hold('ff')

    async def scenario():
        switch = asyncio.create_task(request(node, M.ARMED))
        await entered.wait()
        stop = asyncio.create_task(request(node, M.STOPPED))
        await asyncio.sleep(0)
        release.set()
        return await switch, await stop

    switch, stop = run(scenario())
    assert switch.message == 'aborted by stop'
    assert stop.success and stop.mode.mode == M.LIMP
    assert cm.hardware_changes == []
    assert cm.switches == []


def test_stop_after_activated_hardware_holds_instead_of_reverting(make):
    node, cm = make(M.LIMP)
    entered, release = cm.hold('hardware')

    async def scenario():
        switch = asyncio.create_task(request(node, M.ARMED))
        await entered.wait()
        stop = asyncio.create_task(request(node, M.STOPPED))
        await asyncio.sleep(0)
        release.set()
        return await switch, await stop

    switch, stop = run(scenario())
    assert switch.message == 'aborted by stop'
    assert stop.success and stop.mode.mode == M.STOPPED
    assert cm.hardware_changes == ['active']
    assert cm.switches == []


def test_requests_are_rejected_while_a_stop_is_pending(make):
    node, cm = make(M.ARMED)
    entered, release = cm.hold('switch')

    async def scenario():
        switch = asyncio.create_task(request(node, M.TRAJECTORY))
        await entered.wait()
        stop = asyncio.create_task(request(node, M.STOPPED))
        await asyncio.sleep(0)
        other = await request(node, M.JOINT_STREAM)
        release.set()
        await switch
        return other, await stop

    other, stop = run(scenario())
    assert not other.success
    assert other.message == 'stop in progress'
    assert stop.success and stop.mode.mode == M.STOPPED


def test_concurrent_stops_both_succeed(make):
    node, cm = make(M.ARMED)
    entered, release = cm.hold('switch')

    async def scenario():
        switch = asyncio.create_task(request(node, M.TRAJECTORY))
        await entered.wait()
        stops = [asyncio.create_task(request(node, M.STOPPED)) for _ in range(2)]
        await asyncio.sleep(0)
        release.set()
        await switch
        return await asyncio.gather(*stops)

    for stop in run(scenario()):
        assert stop.success and stop.mode.mode == M.STOPPED
    assert node._stops == 0


def test_requests_are_accepted_again_after_the_stop(make):
    node, cm = make(M.TRAJECTORY)
    run(request(node, M.STOPPED))
    res = run(request(node, M.ARMED))
    assert res.success, res.message
    assert res.mode.mode == M.ARMED


def test_stop_fails_if_the_running_switch_does_not_end(make):
    node, cm = make(M.ARMED)
    node._stop_wait = 0.05
    node._switch_lock.acquire()
    res = run(request(node, M.STOPPED))
    node._switch_lock.release()
    assert not res.success
    assert res.message == 'running switch did not end'
    assert node._stops == 0
    assert cm.switches == []


# ---------------------------------------------------------------------------------------------
# emergency off still ranks first


def test_emergency_off_ends_a_waiting_stop(make):
    node, cm = make(M.ARMED)
    entered, release = cm.hold('switch')

    async def scenario():
        switch = asyncio.create_task(request(node, M.TRAJECTORY))
        await entered.wait()
        stop = asyncio.create_task(request(node, M.STOPPED))
        await asyncio.sleep(0)
        emergency = await request(node, M.EMERGENCY_OFF)
        release.set()
        return await switch, await stop, emergency

    switch, stop, emergency = run(scenario())
    assert emergency.success
    assert cm.hardware == 'finalized'
    assert not stop.success
    assert stop.message == 'aborted by emergency off'
    assert not switch.success


def test_stop_is_rejected_after_emergency_off(make):
    node, cm = make(M.ARMED)
    run(request(node, M.EMERGENCY_OFF))
    res = run(request(node, M.STOPPED))
    assert not res.success
    assert cm.switches == []
