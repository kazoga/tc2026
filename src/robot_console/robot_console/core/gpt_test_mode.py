"""要求値ではなくfollowerの確認済み設定を示す、GUIと遠隔閲覧の共通表示。"""
from .freshness import FreshnessLevel


def gpt_test_view(snapshot):
    follower = snapshot.follower_state
    active = follower.gpt_test_mode is True
    known = type(follower.gpt_test_mode) is bool and follower.freshness == FreshnessLevel.OK
    request = snapshot.gpt_test_request
    pending = bool(request.get('pending'))
    title = 'GPTテストモード有効 — 本番用ではありません' if active else '通常モード'
    detail = ('通常回避1回失敗でGPT経路へ移ります。ノード再起動で解除。'
              if active else '通常の回避条件で走行します。')
    if not known:
        title = 'GPTテストモード：最終確認は有効／現在は未確認' if active else '走行モード未確認'
        detail = '走行側から新しい状態を受信するまで、通常モードとは判断できません。'
    if request.get('message'):
        detail += ' ' + request['message']
    return dict(active=active, known=known, pending=pending, title=title, detail=detail,
                tone='danger' if active else 'warning' if not known or pending else 'normal',
                can_change=known and not pending and follower.state in ('IDLE','WAITING_STOP','FINISHED'))
