"""最終回復の出力契約とFast指定。外部通信は行わない。"""
import json
import pytest
from avoidance_advisor.cli_core import CliConfig
from avoidance_advisor.recovery_core import parse_recovery, recovery_cli_config, build_recovery_prompt


@pytest.mark.parametrize('payload',[
    {},{'waypoints':[{}]*4,'rejoin_index':0,'rationale':''},
    {'waypoints':[],'rejoin_index':True,'rationale':''},
    {'waypoints':[{'x':float('nan'),'y':0}],'rejoin_index':0,'rationale':''}])
def test_bad_output_is_not_forwarded(payload):
    assert parse_recovery(json.dumps(payload))[0] is None


def test_zero_to_three_free_points_plus_existing_rejoin_only():
    text=json.dumps({'waypoints':[{'x':1,'y':1}],'rejoin_index':2,'rationale':'observed'})
    advice,reason=parse_recovery(text)
    assert advice and not reason and json.loads(advice.recovery_plan_json)['rejoin_index']==2


def test_recovery_uses_sol_medium_and_explicit_fast_mode():
    cfg=recovery_cli_config(CliConfig())
    command=cfg.command
    assert command[command.index('--model')+1]=='gpt-6.1-sol'
    assert 'service_tier="fast"' in command and 'fast_mode' in command
    assert 'model_reasoning_effort="medium"' in command and cfg.timeout_sec==28.


def test_prompt_uses_observations_as_context_and_returns_on_obstacle_stop():
    prompt=build_recovery_prompt('{}',[])
    for term in ('自由点は0〜3個','幅内','幅外','terrain_precheck=false','同じ進行区間','途中で止まったら','重複させない','failed_attempts','左右0.5m以内','経路全体で一度だけ','先5個以内'):
        assert term in prompt
