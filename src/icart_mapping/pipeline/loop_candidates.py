"""間引き探索でも各記録区間の開始・終了キーフレームを保持する。"""


def candidate_keyframes(segments, stride):
    if stride <= 0:
        raise ValueError('stride must be positive')
    selected = set(range(0, len(segments), stride))
    for i, segment in enumerate(segments):
        if i == 0 or segment != segments[i-1]:
            selected.add(i)
        if i == len(segments)-1 or segment != segments[i+1]:
            selected.add(i)
    return sorted(selected)
