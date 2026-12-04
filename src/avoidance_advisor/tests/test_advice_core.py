"""助言の検証とクランプを固定する。CLI も ROS グラフも使わない。

助言は提案値であり、検査に通った場合だけ採用する。ここでは不採用の条件と、
採用時に値がどこまで丸められるかを固定する。
"""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from avoidance_advisor.advice_core import (ACTION_AVOID, ACTION_WAIT, REASON_CONFIDENCE,
                                           REASON_EMPTY, REASON_NO_SPACE, REASON_PARSE,
                                           REASON_SCHEMA, SIDE_LEFT, SIDE_NONE,
                                           SIDE_RIGHT, AdvicePolicy, AdviceRequest,
                                           build_prompt, clamp_offset,
                                           extract_json_object, parse_advice)

POLICY = AdvicePolicy(min_confidence=0.5, default_wait_sec=20.0, max_wait_sec=20.0)
REQUEST = AdviceRequest(waypoint_label='wp1', front_clearance_m=0.7,
                        min_offset_m=0.35, max_left_offset_m=1.0,
                        max_right_offset_m=0.5,
                        context_lines=('layer=urg nearest_x_m=0.70',))


def advice_json(**overrides) -> str:
    payload = {'action': 'avoid', 'side': 'left', 'offset_m': 0.8, 'wait_sec': 0.0,
               'obstacle_class': 'cone', 'is_moving': False, 'confidence': 0.9,
               'rationale': '正面にコーン'}
    payload.update(overrides)
    import json
    return json.dumps(payload, ensure_ascii=False)


def test_valid_avoid_advice_is_accepted() -> None:
    """スキーマどおりの回避助言は、方向とオフセットを保って採用される."""
    advice, reason = parse_advice(advice_json(), REQUEST, POLICY)

    assert reason == ''
    assert advice.action == ACTION_AVOID
    assert advice.side == SIDE_LEFT
    assert advice.offset_m == pytest.approx(0.8)
    assert advice.obstacle_class == 'cone'


def test_wait_advice_uses_clamped_wait_time() -> None:
    """待機助言の待機時間は上限で打ち切る."""
    advice, reason = parse_advice(advice_json(action='wait', obstacle_class='person', wait_sec=120.0),
                                  REQUEST, POLICY)

    assert reason == ''
    assert advice.action == ACTION_WAIT
    assert advice.wait_sec == POLICY.max_wait_sec


def test_wait_advice_without_wait_time_uses_default() -> None:
    """待機時間が得られない場合は既定値を使う."""
    advice, _ = parse_advice('{"action": "wait", "confidence": 0.8}', REQUEST, POLICY)

    assert advice.wait_sec == POLICY.max_wait_sec


@pytest.mark.parametrize('kind,queue_distance,expected', [
    ('person',5.,True),('robot',5.,True),('unknown',5.,False),
    ('cone',5.,False),('person',float('inf'),False)])
def test_signal_queue_extension_requires_actor_class_and_route_section(kind,queue_distance,expected):
    from dataclasses import replace
    request=replace(REQUEST,signal_queue_stop_ahead_m=queue_distance)
    advice,reason=parse_advice(advice_json(obstacle_class=kind,signal_wait_queue=True),request,POLICY)
    assert reason == ''
    assert advice.signal_wait_queue is expected
    if queue_distance==5.:
        assert advice.action == ACTION_WAIT and advice.wait_sec == 60.


def test_offset_is_clamped_to_the_side_limit() -> None:
    """助言が上限を超える場合、その側の上限で打ち切る."""
    advice, _ = parse_advice(advice_json(side='right', offset_m=2.0), REQUEST, POLICY)

    assert advice.side == SIDE_RIGHT
    assert advice.offset_m == pytest.approx(REQUEST.max_right_offset_m)


def test_offset_is_raised_to_the_minimum() -> None:
    """最小オフセットより小さい助言は最小値まで引き上げる."""
    advice, _ = parse_advice(advice_json(offset_m=0.05), REQUEST, POLICY)

    assert advice.offset_m == pytest.approx(REQUEST.min_offset_m)


def test_fixed_class_without_room_keeps_classification_but_no_direction() -> None:
    """分類と方向の成立を分け、幅不足なら方向を未指定にして分類を返す。

    followerが最新の左右幅と停止境界を検査して回避候補を決める。
    """
    request = AdviceRequest(min_offset_m=0.35, max_left_offset_m=0.2,
                            max_right_offset_m=0.0)

    advice, reason = parse_advice(advice_json(side='left'), request, POLICY)

    assert reason == ""
    assert advice.obstacle_class == "cone"
    assert advice.side == SIDE_NONE
    assert advice.offset_m == 0.0


def test_low_confidence_advice_is_rejected() -> None:
    """確信度が下限に満たない助言は採用しない."""
    advice, reason = parse_advice(advice_json(confidence=0.2), REQUEST, POLICY)

    assert advice is None
    assert reason == REASON_CONFIDENCE


def test_missing_confidence_is_treated_as_schema_error() -> None:
    """確信度が無い応答はスキーマ違反とする（既定値で採用しない）."""
    advice, reason = parse_advice('{"action": "wait"}', REQUEST, POLICY)

    assert advice is None
    assert reason == REASON_SCHEMA


def test_unknown_action_is_rejected() -> None:
    """定義されていない行動種別は採用しない."""
    advice, reason = parse_advice(advice_json(action='follow'), REQUEST, POLICY)

    assert advice is None
    assert reason == REASON_SCHEMA


def test_empty_output_is_rejected() -> None:
    """出力が空なら不採用とする（CLI の失敗と区別しない）."""
    assert parse_advice('   ', REQUEST, POLICY) == (None, REASON_EMPTY)


def test_non_json_output_is_rejected() -> None:
    """JSON を含まない出力は不採用とする."""
    advice, reason = parse_advice('左へ 0.8 m 避けてください', REQUEST, POLICY)

    assert advice is None
    assert reason == REASON_PARSE


def test_json_in_code_fence_with_surrounding_text_is_extracted() -> None:
    """囲み文や前後の説明が付いた出力からも JSON を取り出す.

    CLI は説明を添えることがある。出力形式の指示に従わなかった場合でも、
    値が取り出せるなら採用する。
    """
    text = f'判断しました。\n```json\n{advice_json()}\n```\n以上です。'

    advice, reason = parse_advice(text, REQUEST, POLICY)

    assert reason == ''
    assert advice.side == SIDE_LEFT


def test_extract_json_skips_invalid_leading_braces() -> None:
    """壊れた JSON の後に正しい JSON がある場合は後者を採る."""
    payload = extract_json_object('{壊れている} ' + advice_json())

    assert payload['action'] == 'avoid'


def test_clamp_rejects_non_finite_offset() -> None:
    """有限でないオフセットは採用しない."""
    assert clamp_offset(SIDE_LEFT, float('inf'), REQUEST) == (SIDE_NONE, 0.0)


def test_clamp_uses_absolute_value_with_the_given_side() -> None:
    """符号付きで渡された値は絶対値を採り、方向は side を正とする."""
    side, offset = clamp_offset(SIDE_RIGHT, -0.4, REQUEST)

    assert side == SIDE_RIGHT
    assert offset == pytest.approx(0.4)


def test_prompt_contains_limits_and_output_format() -> None:
    """要求文に採用可能な範囲、観測値、出力形式の指示が含まれる."""
    prompt = build_prompt(REQUEST, 'layers.png', 'camera.png')

    assert 'layers.png' in prompt
    assert 'camera.png' in prompt
    assert 'layer=urg nearest_x_m=0.70' in prompt
    assert '0.35' in prompt and '1.00' in prompt
    assert 'JSON オブジェクトを 1 つだけ出力する' in prompt


def test_prompt_omits_missing_images() -> None:
    """画像が無い場合でも要求文を作れる（観測値だけで判断させる）."""
    prompt = build_prompt(REQUEST, None, None)

    assert 'LiDAR 水平スライス画像' not in prompt
    assert '画像は取得できていない' in prompt
    assert 'front_clearance_m=0.70' in prompt


@pytest.mark.parametrize('kind', ['person', 'robot', 'unknown', 'unrecognized'])
def test_actor_or_unrecognized_class_cannot_request_immediate_avoidance(kind):
    advice, reason = parse_advice(advice_json(action='avoid', obstacle_class=kind,
                                            is_moving=False, wait_sec=0.), REQUEST, POLICY)
    assert reason == ''
    assert advice.action == ACTION_WAIT
    assert advice.wait_sec == 20.


def test_fixed_class_overrides_a_wait_recommendation():
    advice, reason = parse_advice(advice_json(action='wait', obstacle_class='pole'), REQUEST, POLICY)
    assert reason == ''
    assert advice.action == ACTION_AVOID


def test_nearby_actor_uncertainty_overrides_a_fixed_object_classification():
    advice, reason = parse_advice(advice_json(obstacle_class='cone',nearby_actor_possible=True),REQUEST,POLICY)
    assert reason == ''
    assert advice.obstacle_class == 'cone'
    assert advice.action == ACTION_WAIT
    assert advice.wait_sec == 20.


@pytest.mark.parametrize('confidence', [float('nan'), float('inf'), -float('inf')])
def test_non_finite_confidence_is_rejected(confidence):
    advice, reason = parse_advice(advice_json(confidence=confidence), REQUEST, POLICY)
    assert advice is None
    assert reason == REASON_SCHEMA
