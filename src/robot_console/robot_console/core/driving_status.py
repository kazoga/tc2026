"""走行側が採用中の判断を、Qtと遠隔観測UIで共通の短い日本語へ変換する。"""

from dataclasses import dataclass
import math

from .freshness import FreshnessLevel


@dataclass(frozen=True)
class DrivingStatus:
    headline: str = '走行状況を受信待ち'
    recognition: str = '障害物の認識：未受信'
    timing: str = ''
    detail: str = ''
    tone: str = 'neutral'


CLASSES = {'person': '人', 'robot': 'ロボット', 'cone': 'カラーコーン（固定）',
           'pole': 'ポール（固定）', 'grass': '草木（固定）',
           'fixed': '固定障害物', 'unknown': '不明'}
PHASES = {'queue_rechecking': '待機列の状況を再確認中',
          'recovery_planning': 'とっておきの回避経路をGPTが検討中',
          'recovery_plan_ready': 'GPTの経路を保持・実行時刻を待機中',
          'recovery_wait': 'とっておきの再試行を待機中',
          'recovery_returning': '同じ進行区間のウェイポイントへ復帰中',
          'recovery_executing': 'とっておきの経路で回復中',
          'recovery_local_wait': 'とっておきの途中で通常回避を待機中',
          'recovery_local_avoiding': 'とっておきの途中で通常回避中',
          'classifying': '障害物を判定中', 'waiting': '障害物の通過待ち',
          'avoiding': '障害物を回避中', 'retry_wait': '回避を再試行します',
          'sensor_wait': 'LiDAR情報を待っています', 'no_space': '回避できる空間を確認中',
          'queue_hold': '信号待機列で前が空くのを待っています', 'replanning': '経路を再計画中'}
REASONS = {'timeout': 'GPTの応答期限切れ。不明として扱います。',
           'cli_failed': 'GPTと通信できないため、不明として扱います。',
           'network_failure': 'GPTと通信できないため、不明として扱います。',
           'server_unavailable': 'GPTを利用できないため、不明として扱います。',
           'low_confidence': '分類の確信度が低いため、不明として扱います。',
           'no_hint': '新鮮なLiDARヒントが不足しています。復旧まで停止して監視します。',
           'avoidance_failed': '前の回避で進めなかったため、不明として再試行します。',
           'reroute_timeout': '再計画の応答期限切れ。不明として回避を再試行します。',
           'report_stuck_no_response': '再計画の応答を取得できないため、不明として再試行します。'}


def driving_status(snapshot) -> DrivingStatus:
    """受信鮮度・経路世代を優先し、古い判定で走行が順調に見えることを防ぐ。"""
    follower, operation = snapshot.follower_state, snapshot.operation_state
    if follower.freshness != FreshnessLevel.OK:
        received = follower.updated_at is not None
        return DrivingStatus('走行情報が途絶えています' if received else '走行状況を受信待ち',
                             '障害物の認識：現在の状態は未確認',
                             detail='新しい走行状態を受信するまで、古い判定は表示しません。',
                             tone=('danger' if follower.freshness == FreshnessLevel.LOST else 'warning')
                             if received else 'neutral')
    if snapshot.route_state.route_version > 0 and follower.route_version != snapshot.route_state.route_version:
        return DrivingStatus('経路更新を確認中', '障害物の認識：現在の経路では未確認')
    phase = follower.obstacle_phase
    name = CLASSES.get(follower.obstacle_class)
    recognition = '障害物の認識：判定中' if phase == 'classifying' else '障害物の認識：対象なし'
    if name:
        recognition = ('認識：不明として扱っています' if follower.obstacle_class == 'unknown'
                       else f'認識：{name}と判定')
        confidence = follower.obstacle_confidence
        if math.isfinite(confidence) and 0. <= confidence <= 1.:
            recognition += f'\n確信度 {confidence:.0%}'
    if phase == 'none':
        recognition = '障害物による待機・回避はありません'
    headline = PHASES.get(phase, '')
    tone = 'warning' if headline else 'neutral'
    if phase == 'avoiding':
        target = '固定障害物' if follower.obstacle_class in ('cone', 'pole', 'grass', 'fixed') else name or '障害物'
        headline = f'{target}を回避中'
        tone = 'active'
    elif phase in ('recovery_executing','recovery_local_avoiding','recovery_returning'):
        tone = 'active'
    elif phase == 'waiting' and name:
        headline = f'{name}と判定して待機中'
    remaining = follower.obstacle_wait_remaining_sec
    timing = ''
    if headline and phase not in ('avoiding', 'recovery_executing','recovery_local_avoiding','recovery_returning'):
        if phase == 'queue_hold':
            timing = '前が空けば進みます。列内の人・ロボットは追い越しません。'
            if math.isfinite(remaining) and remaining >= 0.:
                timing += f' 状況の再確認まで {math.ceil(remaining)} 秒'
        elif math.isfinite(remaining) and remaining >= 0.:
            label = ('実行可能時刻' if phase == 'recovery_plan_ready' else
                     '回答期限' if phase == 'recovery_planning' else
                     '判定期限' if phase == 'classifying' else '次の判断')
            timing = (f'{label}まで {math.ceil(remaining)} 秒'
                      if remaining > 0. else
                      '実行可能時刻を経過。最新の計測と停止状態を確認しています。'
                      if phase == 'recovery_plan_ready' else
                      '待機時間は経過済み。計測と通行幅を確認しています。')
    if follower.obstacle_signal_queue and headline:
        timing = '信号待機列　' + timing
    if follower.avoidance_attempt_count > 0 and headline:
        timing += f'　回避試行 {follower.avoidance_attempt_count} 回'
    detail = REASONS.get(follower.obstacle_rationale, follower.obstacle_rationale)
    if phase == 'none':
        detail = ''
    if operation.phase == '異常' or follower.state == 'ERROR':
        headline, tone = '異常を検知・停止中', 'danger'
        detail = operation.pause_reason or follower.stagnation_reason
    elif snapshot.drive_mode_state.auto_resume_pending:
        headline, tone = '走行再開の操作待ち', 'warning'
    elif snapshot.drive_mode_state.mode == 'manual':
        headline, tone = '手動モード', 'neutral'
    elif phase == 'none' and follower.state == 'RUNNING' and follower.front_blocked:
        headline, tone = '前方の障害物で減速・停止中', 'warning'
        recognition = '停止を確認してから障害物の種類を判定します'
    elif not headline:
        if follower.state == 'RUNNING' and operation.phase == '走行中':
            headline, tone = '順調に走行中', 'good'
            detail = '経路を追従しています。'
        elif follower.state == 'ALIGNING_STOP':
            headline = '停止点で向きを合わせています'
        elif follower.state == 'WAITING_STOP':
            headline = '停止点で再開条件を待っています'
            detail = operation.pause_reason
        elif follower.state == 'FINISHED':
            headline = 'ルートを完走しました'
        elif follower.state == 'IDLE':
            headline = '走行開始待ち'
        else:
            headline = operation.phase or '走行状況を確認中'
            detail = operation.pause_reason
    return DrivingStatus(headline, recognition, timing.strip(), detail, tone)
