"""再計画失敗・無応答・例外でも次の滞留通知を受け付ける。"""

import asyncio
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / 'route_manager'))
from manager_fsm import RouteManagerFSM, SimpleServiceResult


@pytest.mark.parametrize('failure', ['failed', 'timeout', 'exception', 'missing_callback'])
def test_failed_replans_can_be_repeated_and_later_succeed(failure):
    async def scenario():
        fsm = RouteManagerFSM(lambda *_: None, replan_timeout_sec=.001)
        fsm._state = fsm.S_ACTIVE

        async def replan(_):
            if failure == 'timeout':
                await asyncio.sleep(1.)
            if failure == 'exception':
                raise RuntimeError('planner disconnected')
            return SimpleServiceResult(False, 'no route')

        if failure != 'missing_callback':
            fsm.set_replan_callback(replan)
        for _ in range(8):
            result = await fsm.handle_event(fsm.E_REPORT_STUCK)
            assert not result.success
            assert fsm.state == fsm.S_ACTIVE

        async def recovered(_):
            return SimpleServiceResult(True, 'replan')

        fsm.set_replan_callback(recovered)
        result = await fsm.handle_event(fsm.E_REPORT_STUCK)
        assert result.success and fsm.state == fsm.S_ACTIVE

    asyncio.run(scenario())
