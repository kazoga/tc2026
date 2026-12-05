"""障害物回避のA4印刷版とPNGを生成する。

依存: reportlab, pypdf, fonttools, Poppler(pdftoppm)、
Droid Sans Fallback / DejaVu Sans (本文で指定したLinuxフォント)。
制御仕様を変更したときは図の文言と実装基準も更新する。
"""
from pathlib import Path
import math
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.colors import HexColor
from pypdf import PdfReader

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'docs/assets/obstacle_avoidance';OUT.mkdir(parents=True,exist_ok=True)
pdfmetrics.registerFont(TTFont('JP','/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf'))
pdfmetrics.registerFont(TTFont('EN','/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'))
from fontTools.ttLib import TTFont as FontFile
jp_chars=FontFile('/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf').getBestCmap()
en_chars=FontFile('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf').getBestCmap()
def runs(value):
    result=[]
    for ch in value:
        font='JP' if ord(ch) in jp_chars else 'EN'
        assert ord(ch) in jp_chars or ord(ch) in en_chars,ch
        if result and result[-1][0]==font:result[-1]=(font,result[-1][1]+ch)
        else:result.append((font,ch))
    return result
def width(value,size):
    return sum(pdfmetrics.stringWidth(chunk,font,size) for font,chunk in runs(value))
W,H=A4
c=canvas.Canvas(str(OUT/'obstacle_avoidance_flow_A4.pdf'),pagesize=A4)
c.setTitle('障害物回避の全体フロー | A4 1枚')
c.setAuthor('TC2026 navigation')
INK='#162B3A';BLUE='#245C7D';TEAL='#136A5F';ORANGE='#895819';LINE='#68808D'

def text(x,y,value,size=10,color=INK,align='left'):
    c.setFillColor(HexColor(color))
    if align=='center':x-=width(value,size)/2
    elif align=='right':x-=width(value,size)
    for font,chunk in runs(value):
        c.setFont(font,size);c.drawString(x,H-y,chunk)
        x+=pdfmetrics.stringWidth(chunk,font,size)

def box(x,y,w,h,lines,fill='#F2F6F8',stroke=LINE,size=10.2,leading=15,align='center'):
    c.setStrokeColor(HexColor(stroke));c.setFillColor(HexColor(fill));c.setLineWidth(.8)
    c.roundRect(x,H-y-h,w,h,5,stroke=1,fill=1)
    base=y+(h-(len(lines)-1)*leading)/2+size*.34
    for i,line in enumerate(lines):
        assert width(line,size) <= w-14,(line,w)
        text(x+w/2 if align=='center' else x+10,base+i*leading,line,size,align=align)

def arrow(points,color=LINE):
    c.setStrokeColor(HexColor(color));c.setFillColor(HexColor(color));c.setLineWidth(1)
    p=c.beginPath();p.moveTo(points[0][0],H-points[0][1])
    for x,y in points[1:]:p.lineTo(x,H-y)
    c.drawPath(p)
    a,b=points[-2:];angle=math.atan2(b[1]-a[1],b[0]-a[0])
    p=c.beginPath();p.moveTo(b[0],H-b[1])
    for sign in [-1,1]:
        theta=angle+math.pi+sign*.45
        p.lineTo(b[0]+5*math.cos(theta),H-(b[1]+5*math.sin(theta)))
    p.close();c.drawPath(p,stroke=0,fill=1)

def tag(x,y,value,color=BLUE):
    text(x,y,value,12,color)

text(30,40,'障害物回避の全体フロー',22)
text(30,61,'初回判断 → 通常回避 → 10秒リトライ → 最終回復 → 元ルートへ',10.5)
text(W-30,78,'既定条件 / 路面事前検査なし・同一進行区間へ復帰',8.2,'#526875',align='right')
box(30,88,W-60,38,[
 '待機中に前方が開けば、GPTの回答・待機期限を待たず追従を再開。',
 '停止線・信号停止点では、それぞれの解除条件を適用。'],
 fill='#EDF5F2',stroke=TEAL,size=9.5,leading=14)
box(168,139,259,29,['① LiDARで前方閉塞 → 減速・停止'],size=11)
arrow([(427,153.5),(479.5,153.5),(479.5,250)],TEAL)
text(485,206,'待機列',9.0,TEAL)
arrow([(W/2,168),(W/2,181)])
box(126,181,343,46,['② 車輪の低速を2秒確認 → 初回GPT分類',
 'Terra Fast / 回答期限：停止確認から10秒'],size=10.4)
# 通常区間の初回分類は停止確認から時間を数える。
centers=[115.5,297.5,479.5]
arrow([(W/2,227),(W/2,238),(centers[0],238),(centers[0],250)])
arrow([(W/2,227),(W/2,250)])
box(30,250,171,59,['通常区間：有効な固定物分類','近傍の人・ロボットなし','回答後すぐ③へ'],size=9.6)
box(212,250,171,59,['通常：人・ロボット・不明','低確信度・通信失敗等も含む','停止確認から合計20秒で③'],size=9.2)
box(394,250,171,59,['信号待機列','停止線の手前15m','前が空くまで停止'],fill='#EDF5F2',stroke=TEAL,size=9.6)
box(30,319,W-60,40,[
 '待機列は新鮮なLiDARで前が空いた時だけ、元の経路を追従する。',
 '待機列では横回避・再計画・AI分類・最終回復を行わない。'],
 fill='#FBF6EB',stroke=ORANGE,size=9.0,leading=14)

# 下半分は、独立した通常回避と最終回復のループを並べる。
L=30;R=315;BW=250
c.setStrokeColor(HexColor('#CAD4DA'));c.setDash(2,3);c.line(297.5,H-382,297.5,H-696);c.setDash()
tag(L,386,'③ 通常回避と10秒リトライ')
tag(R,386,'④ 最終回復「とっておき」',ORANGE)
box(L,399,BW,65,['最新のLiDAR・回避幅・STOPを検査',
 '候補なし：停止して再評価',
 '候補なしが60秒続いたら④へ'],size=10.2)
arrow([(155,464),(155,487)])
text(165,479,'候補あり',9.0)
box(L,487,BW,47,['2点の局所目標で回避', '成功 → ⑤ 元ルートへ復帰'],fill='#EDF5F2',stroke=TEAL,size=11)
arrow([(155,534),(155,558)])
text(165,550,'回避失敗',9.0)
box(L,558,BW,47,['通常回避が3回失敗したか？',
 'はい → ④へ／いいえ → 下へ'],fill='#FBF6EB',stroke=ORANGE,size=10.4)
arrow([(155,605),(155,623)],BLUE)
box(L,623,BW,67,['失敗後の停止確認から10秒待機',
 'GPTの再分類なしで③を再実行',
 '計測不足・候補なしなら停止を継続'],fill='#EFF5FC',stroke=BLUE,size=10.3)
arrow([(L,656),(20,656),(20,431),(L,431)],BLUE)
arrow([(280,582),(304,582),(304,432),(315,432)],ORANGE)
text(L,707,'10秒は、失敗後の停止確認から数え直す。',8.6)

box(R,399,BW,65,['3回失敗、または候補なし60秒で発動',
 '観測を参考に実行／列の追い越し禁止',
 '依頼間隔は最短60秒（失敗・無応答も含む）'],fill='#FBF6EB',stroke=ORANGE,size=9.5)
arrow([(440,464),(440,487)],ORANGE)
box(R,487,BW,47,['Sol Fast：最新状況＋失敗履歴を渡す',
 '自由WP最大3個＋既存復帰WP1個／期限30秒'],fill='#FBF6EB',stroke=ORANGE,size=9.5)
arrow([(440,534),(440,548)],ORANGE)
box(R,548,BW,79,['路面・未観測の事前検査なしで実行',
 '通常幅を優先／難しければ幅外も候補',
 '最大0.2m/s／走行中の障害物停止は維持',
 '成功 → ⑤／障害物で停止 → 下の復帰処理'],size=9.6,leading=16)
arrow([(440,627),(440,641)],ORANGE)
box(R,641,BW,49,['同じ進行区間の近い既存WPへ復帰',
 '往復路・STOPを保護／復帰も失敗 → ④'],fill='#EDF5F2',stroke=TEAL,size=9.9)
arrow([(565,665),(576,665),(576,431),(565,431)],ORANGE)
text(R,707,'案なし・復帰失敗・30秒進捗なしは60秒間隔で再提案。',8.6)

box(30,723,W-60,39,['⑤ 既存ルートへ復帰',
 '復帰先のSTOP・信号条件を適用し、通常追従へ戻る。'],fill='#EDF5F2',stroke=TEAL,size=11,leading=15)
text(30,783,'読み方：矢印は処理の流れ、③④⑤は移動先。初回の待機時間にGPT応答時間を加算しない。',8.2)
text(30,799,'路面・轍の検出精度と脱出成功は実機未確認。未観測の細い溝等まで安全を保証する図ではない。',8.2)
text(30,820,'実装：route_follower / recovery_core ｜説明：AI助言による障害物回避.md',7.8,'#526875')
text(W-30,820,'A4・縦・1/1',8,'#526875',align='right')
c.showPage();c.save()
reader=PdfReader(OUT/'obstacle_avoidance_flow_A4.pdf')
assert len(reader.pages)==1
assert abs(float(reader.pages[0].mediabox.width)-W)<1
extracted=''.join(reader.pages[0].extract_text().split())
for term in ['10秒','60秒','Sol Fast','同じ進行区間','最大3個','停止線の手前15m']:
 assert ''.join(term.split()) in extracted,term
print(OUT/'obstacle_avoidance_flow_A4.pdf')

import subprocess
subprocess.run(['pdftoppm', '-scale-to', '1900', '-singlefile', '-png',
                str(OUT/'obstacle_avoidance_flow_A4.pdf'),
                str(OUT/'obstacle_avoidance_flow_A4')], check=True)
