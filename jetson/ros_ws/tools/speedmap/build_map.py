import json,sys
SP=sys.argv[1]; d=json.load(open(f'{SP}/traj.json')); bg=open(f'{SP}/course_bg.svgfrag').read()
STOPS=[(0,'#2f6fe0'),(.167,'#2a9fd6'),(.333,'#4fb07a'),(.5,'#e3b81c'),(.667,'#f08a24'),(.833,'#e04a26'),(1,'#c2161b')]
def col(v):
    f=max(0,min(1,v/4.0))
    for (a,ca),(b,cb) in zip(STOPS,STOPS[1:]):
        if f<=b:
            u=(f-a)/(b-a); h=lambda c:[int(c[i:i+2],16) for i in (1,3,5)]
            A,B=h(ca),h(cb); return '#%02x%02x%02x'%tuple(round(A[i]+(B[i]-A[i])*u) for i in range(3))
X=lambda x:100*x; Y=lambda y:610-100*y
def svg(key,label,bad=None):
    p=d[key]['pts']; ref=' '.join(f'{X(x):.1f},{Y(y):.1f}' for x,y in d['ref'])
    segs=[]
    for (x0,y0,v0),(x1,y1,v1) in zip(p,p[1:]):
        v=(v0+v1)/2
        if bad is not None and v>bad:
            segs.append(f'<line x1="{X(x0):.1f}" y1="{Y(y0):.1f}" x2="{X(x1):.1f}" y2="{Y(y1):.1f}" class="unk"/>')
        else:
            segs.append(f'<line x1="{X(x0):.1f}" y1="{Y(y0):.1f}" x2="{X(x1):.1f}" y2="{Y(y1):.1f}" stroke="{col(v)}"/>')
    return (f'<svg class="dg" viewBox="-20 -20 1070 650" role="img" aria-label="{label}">{bg}'
            f'<polyline class="ref" points="{ref}"/><g fill="none" stroke-width="6" stroke-linecap="round">{"".join(segs)}</g>'
            f'<circle cx="{X(2.0)}" cy="{Y(1.2)}" r="9" class="start"/><text x="{X(2.0)+16}" y="{Y(1.2)+5}" class="dsm" style="font-size:15px">スタート</text></svg>')
b3,b2,rl=d['simB3'],d['simB2'],d['real']
html=f'''<title>走行軌跡の速度マップ</title>
<meta name="claude:viewport-fit-sides" content="cover">
<link rel="preconnect" href="https://fonts.googleapis.com"><link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Zen+Kaku+Gothic+New:wght@400;500;700;900&family=Barlow+Semi+Condensed:wght@500;600;700&display=swap" rel="stylesheet">
<style>
/* 台帳 (ミニカーバトル設計記録) と同じ配色・書体。地図 3 枚を縦に、各地図に数字の帯 */
:root{{--paper:#E6EAEC;--card:#F6F8F9;--ink:#14202A;--soft:#51636F;--line:#C2CBD1;--row-hi:#DCE3E7;--wall:#14202A;--accent:#17439B;--unk:#8D9BA5;
  --f-body:"Zen Kaku Gothic New","Hiragino Kaku Gothic ProN","Noto Sans JP",sans-serif;--f-num:"Barlow Semi Condensed",ui-monospace,monospace}}
@media (prefers-color-scheme:dark){{:root:not([data-theme="light"]){{--paper:#101A21;--card:#182530;--ink:#DDE6EB;--soft:#93A7B4;--line:#2B3A46;--row-hi:#22303A;--wall:#C9D6DE;--accent:#7FA8E8;--unk:#6B7D8A;color-scheme:dark}}}}
:root[data-theme="dark"]{{--paper:#101A21;--card:#182530;--ink:#DDE6EB;--soft:#93A7B4;--line:#2B3A46;--row-hi:#22303A;--wall:#C9D6DE;--accent:#7FA8E8;--unk:#6B7D8A;color-scheme:dark}}
*{{box-sizing:border-box}}
body{{background:var(--paper);color:var(--ink);font-family:var(--f-body);font-size:16px;line-height:1.8;font-feature-settings:"palt" 1;
  padding-left:max(16px,env(safe-area-inset-left,0px));padding-right:max(16px,env(safe-area-inset-right,0px));padding-block:2rem 3rem}}
.wrap{{max-width:60rem;margin:0 auto;display:grid;gap:2.2rem}}
h1{{font-weight:900;font-size:clamp(1.4rem,4vw,2rem);line-height:1.3;margin:0;text-wrap:balance}}
.kicker{{color:var(--soft);font-size:.82rem;letter-spacing:.06em;margin:0 0 .3rem}}
.lede{{color:var(--soft);max-width:44rem;margin:.6rem 0 0}}
h2{{font-size:1.08rem;font-weight:700;margin:0;text-wrap:balance}}
.map{{display:grid;gap:.6rem;min-width:0}}
.stats{{display:flex;flex-wrap:wrap;gap:1px;background:var(--line);border:1px solid var(--line)}}
.stats div{{flex:1 1 8rem;background:var(--card);padding:.5rem .8rem}}
.stats dt{{font-size:.74rem;color:var(--soft)}}
.stats dd{{margin:0;font-family:var(--f-num);font-weight:700;font-size:1.25rem;font-variant-numeric:tabular-nums}}
.stats dd small{{font-family:var(--f-body);font-weight:500;font-size:.78rem;color:var(--soft);margin-left:.2rem}}
.note{{font-size:.86rem;color:var(--soft);margin:0;max-width:46rem}}
.dg{{display:block;width:100%;height:auto;color:var(--wall);background:var(--card);border:1px solid var(--line)}}
.dg text{{font-family:var(--f-body);fill:var(--soft)}}
.dg .dln{{stroke:var(--wall);fill:none}}
.dg .ref{{fill:none;stroke:var(--soft);stroke-width:1.6;stroke-dasharray:5 5}}
.dg .unk{{stroke:var(--unk);stroke-dasharray:4 7}}
.dg .start{{fill:var(--card);stroke:var(--accent);stroke-width:3}}
.legend{{max-width:26rem}}
.legend text{{font-family:var(--f-num);fill:var(--ink)}}
.legend .lt{{font-family:var(--f-body);fill:var(--soft)}}
footer{{font-size:.8rem;color:var(--soft);border-top:1px solid var(--line);padding-top:1rem}}
code{{font-family:var(--f-num);background:var(--row-hi);padding:0 .3em;border-radius:2px}}
</style>
<div class="wrap">
<header>
  <p class="kicker">ミニカーバトル 2026 ／ 無制限部門 ・ 2026-10-30 時点</p>
  <h1>走行軌跡の速度マップ</h1>
  <p class="lede">いまの車（10/28 に舵の機械を変えた M-05、LiDAR＋IMU）の 1 周を、速さの色でコース図に重ねた。上 2 枚は sim の現行構成（前方制限は舵の弧、速度の式は実機 10/29 の 9.0×(thr−0.045)）、下は実機 10/29 で救済 0 だった中でいちばん速い 1 周。破線は狙いの線 <code>outer_u</code>。</p>
</header>
<svg class="legend" viewBox="0 0 460 62" role="img" aria-label="速さの色の目盛り 0〜4 m/s"><defs><linearGradient id="spd" x1="0" x2="1" y1="0" y2="0">{''.join(f'<stop offset="{a}" stop-color="{c}"/>' for a,c in STOPS)}</linearGradient></defs>
<text x="30" y="13" class="lt" style="font-size:12px">遅い</text><text x="430" y="13" text-anchor="end" class="lt" style="font-size:12px">速い</text>
<rect x="30" y="20" width="400" height="16" rx="3" fill="url(#spd)"/>{''.join(f'<text x="{30+100*i}" y="54" text-anchor="middle" style="font-size:12px">{i}</text>' for i in range(5))}<text x="448" y="54" class="lt" style="font-size:11px">m/s</text></svg>

<section class="map">
  <h2>sim ・ 現行構成 v_max 3.0（予選の 3 周の 2 周目）</h2>
  <dl class="stats"><div><dt>この周</dt><dd>{b3["laps"][1]:.2f}<small>s</small></dd></div><div><dt>3 周</dt><dd>{sum(b3["laps"]):.2f}<small>s</small></dd></div><div><dt>最高</dt><dd>{b3["vmax"]:.2f}<small>m/s</small></dd></div><div><dt>平均</dt><dd>{b3["vmean"]:.2f}<small>m/s</small></dd></div><div><dt>壁・救済</dt><dd>0・0</dd></div></dl>
  {svg('simB3','sim v_max 3.0 の 2 周目の走行軌跡')}
  <p class="note">sim の本 <code>{b3["tag"]}</code>。sim m05real（舵いっぱいの半径 0.72 m、途中の舵は仮置き）。直線は 2.7〜2.85 m/s で頭打ち（スロットル上限 0.38 → 9.0×(0.38−0.045)＝3.0 に届く前に角）。</p>
</section>

<section class="map">
  <h2>sim ・ 現行構成 v_max 2.0</h2>
  <dl class="stats"><div><dt>この周</dt><dd>{b2["laps"][1]:.2f}<small>s</small></dd></div><div><dt>3 周</dt><dd>{sum(b2["laps"]):.2f}<small>s</small></dd></div><div><dt>最高</dt><dd>{b2["vmax"]:.2f}<small>m/s</small></dd></div><div><dt>平均</dt><dd>{b2["vmean"]:.2f}<small>m/s</small></dd></div><div><dt>壁・救済</dt><dd>0・0</dd></div></dl>
  {svg('simB2','sim v_max 2.0 の 2 周目の走行軌跡')}
  <p class="note">sim の本 <code>{b2["tag"]}</code>。スロットル上限は race.launch の式で 0.334。</p>
</section>

<section class="map">
  <h2>実機 10/29 15:40 ・ v_max 2.0（1 周）</h2>
  <dl class="stats"><div><dt>発進〜停止</dt><dd>{rl["dur"]:.1f}<small>s</small></dd></div><div><dt>平均</dt><dd>{rl["vmean"]:.2f}<small>m/s</small></dd></div><div><dt>救済</dt><dd>0</dd></div><div><dt>舵の中立</dt><dd>1772<small>us</small></dd></div></dl>
  {svg('real','実機 10/29 15:40 の走行軌跡',bad=3.0)}
  <p class="note">録画 <code>{rl["tag"]}_qualify</code> の LiDAR を地図に当て直した位置（車輪速センサなし）。位置を 0.2 s の中央値で均し、速さは 0.5 s 窓の微分から出した。<b>灰色の破線は 3.0 m/s を超えて見える区間</b>で、当て直しの位置が滑っている（トンネル出口〜L2・L3 の東行き）。実機の上限 0.33 では出ない速さなので、速さとしては読まない。構成は outer・ay 5.5・delay_comp 0・スロットル上限 0.33。この 1 時間後、同じ構成の最後の予選で北東の壁に当たった。</p>
</section>
<footer>sim の 2 本は 10/30 0 時台の検証（5 条件×10 本）の途中の本。道具：<code>trajdata.py</code>・<code>build_map.py</code>（セッションの scratchpad）、コース図は設計記録の 10/12 の速度マップと同じ。</footer>
</div>'''
open(f'{SP}/speedmap.html','w').write(html); print(len(html))
