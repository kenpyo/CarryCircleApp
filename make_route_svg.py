#!/usr/bin/env python3
"""tools_dump_route の出力から経路図を描く（SVG版・標準ライブラリだけ）。

  使い方: python3 make_route_svg.py <dump出力.csv> <出力.svg> "見出し" "注記1" ...

背景はコース画像を使わず、プログラムが持っている座標だけで描く模式図。
  ・格子の目印 G1-1〜G5-5（250mm 間隔。G1-1 が原点、+x 右・+y 下）
  ・位置補正に使う縦の黒線 2 本と、その上の目印（carry_plan.h の line_fix_*）
  ・LAP の線（原点を取る線。右の縁が entry_sensor の x）
  ・通れない区域（course_config.h の CFG_CARRY_KEEPOUT）
線の長さと太さは模式で、実物の寸法ではない。
絵の中身は scene() が「線・円・四角」の並びとして作り、SVG と PNG（make_route_png.py）
の両方がそれを描く。
"""
import sys, re

PITCH = 250.0
VIEW = (-980.0, -260.0, 1320.0, 1290.0)   # 描く範囲 [mm]（x0, y0, x1, y1）
LINE_W = 20.0                              # 黒線の模式の太さ [mm]
LAP_W = 22.4                               # LAP の線の太さ [mm]（右の縁 -725 / 左の縁 -747.4）
FONTS = "'DejaVu Sans','Noto Sans CJK JP','Yu Gothic',Meiryo,sans-serif"
C = {'red': (205, 40, 40), 'blue': (22, 99, 181), 'yellow': (196, 148, 0),
     'move': (55, 68, 62), 'circle': (11, 120, 108), 'fix': (170, 30, 150),
     'ink': (25, 32, 29), 'paper': (255, 255, 255), 'black': (30, 30, 30),
     'grid': (205, 208, 206), 'mark': (150, 150, 150), 'keepout': (225, 190, 60)}
GC = ['red', 'blue', 'yellow']


# ---- dump の読み込み ------------------------------------------------------------
def load(path):
    m = {'initial': {}, 'desired': {}, 'steps': [], 'entry': (0, 0), 'circle': None,
         'vline': [], 'mark': [], 'lapline': None, 'keepout': []}
    for ln in open(path, encoding='utf-8'):
        f = ln.strip().split(',')
        if ln.startswith('#entry'):
            m['entry'] = (float(f[1]), float(f[2]))
        elif ln.startswith('#initial'):
            m['initial'][int(f[1])] = ((float(f[2]), float(f[3])), (float(f[4]), float(f[5])))
        elif ln.startswith('#desired'):
            m['desired'][int(f[1])] = ((float(f[2]), float(f[3])), (float(f[4]), float(f[5])))
        elif ln.startswith('#circle'):
            m['circle'] = (float(f[1]), float(f[2]), float(f[3]))
        elif ln.startswith('#vline'):
            m['vline'].append(float(f[1]))
        elif ln.startswith('#mark'):
            m['mark'].append((float(f[1]), float(f[2])))
        elif ln.startswith('#lapline'):
            m['lapline'] = float(f[1])
        elif ln.startswith('#keepout'):
            m['keepout'].append(tuple(float(v) for v in f[1:5]))
        else:
            g = re.match(r'\s*(\d+)\s+(\S+)\s+g(-?\d+)\s+(\S+)\s+(\S+)\s+(\S+)度\s+(\S+)mm(.*)', ln)
            if g:
                m['steps'].append(dict(kind=g.group(2), gate=int(g.group(3)),
                                       p=(float(g.group(4)), float(g.group(5))),
                                       rev='後退' in g.group(8)))
    return m


# 段の種類の名前（tools_dump_route.cpp の kn[]）から、線の色を決める
def kindcol(k, gate):
    if k in ('押す', '掴む', '離す', '旋回離脱'):
        return C[GC[gate]] if 0 <= gate < 3 else C['move']
    if k in ('周回', '周回接近'):
        return C['circle']
    if k.startswith('縦線'):
        return C['fix']
    return C['move']


# ---- 絵の中身 -------------------------------------------------------------------
# 要素は次の 3 種類（座標と太さは mm）:
#   ('rect', x0, y0, x1, y1, 色, 不透明度)
#   ('line', [点...], 色, 太さ, 不透明度, 破線(実,空)|None)
#   ('disc', 中心, 半径, 塗り色|None, 縁の色|None, 縁の太さ, 不透明度)
def scene(m):
    s = []
    x0, y0, x1, y1 = VIEW

    def line(pts, col, w, op=1.0, dash=None, halo=0):
        if halo:
            s.append(('line', pts, C['paper'], w + halo, 0.88, None))
        s.append(('line', pts, col, w, op, dash))

    def disc(p, r, fill=None, outline=None, w=6, op=1.0):
        s.append(('disc', p, r, fill, outline, w, op))

    # 背景（模式図）
    for z in m['keepout']:
        s.append(('rect', z[0], z[1], z[2], z[3], C['keepout'], 0.55))
    if m['lapline'] is not None:
        s.append(('rect', m['lapline'] - LAP_W, y0, m['lapline'], y1, C['black'], 1.0))
    for x in m['vline']:
        s.append(('rect', x - LINE_W / 2, y0, x + LINE_W / 2, y1, C['black'], 1.0))
    for p in m['mark']:
        disc(p, 18, fill=C['mark'])
    for r in range(5):
        for c in range(5):
            disc((c * PITCH, r * PITCH), 15, fill=C['grid'])

    # ゲート: 初期（実線・塗った支柱）/ 集めた後（破線・白抜き支柱）
    for gi, (a, b) in sorted(m['initial'].items()):
        line([a, b], C[GC[gi]], 15, 0.92)
        for q in (a, b):
            disc(q, 14, fill=C[GC[gi]])
    for gi, (a, b) in sorted(m['desired'].items()):
        line([a, b], C['paper'], 23, 0.92)
        line([a, b], C[GC[gi]], 15, 0.94, dash=(80, 42))
        for q in (a, b):
            disc(q, 14, fill=C['paper'], op=0.94)
            disc(q, 14, outline=C[GC[gi]], w=5)
    if m['circle']:
        cx, cy, r = m['circle']
        disc((cx, cy), r, outline=C['circle'], w=9)
        disc((cx, cy), 9, fill=C['circle'])

    # 経路。色と太さが同じ連続する段は 1 本の折れ線にまとめる
    # （段ごとに白い縁取りを引くと、短い段が点線のように見えるため）。
    at, runs, brk = m['entry'], [], True
    for st in m['steps']:
        if st['kind'] in ('周回', '周回接近'):
            at, brk = st['p'], True
            continue
        key = (kindcol(st['kind'], st['gate']),
               15 if st['kind'] == '押す' else (12 if st['kind'] in ('掴む', '離す') else 9),
               st['rev'])
        if runs and not brk and runs[-1][0] == key:
            runs[-1][1].append(st['p'])
        else:
            runs.append((key, [at, st['p']]))
        at, brk = st['p'], False
    for (col, w, rev), pts in runs:
        line(pts, col, w, 0.96, dash=(26, 22) if rev else None, halo=5)
    disc(m['entry'], 20, fill=C['black'])
    return s


# ---- SVG に描く -----------------------------------------------------------------
def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    src, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
    notes = sys.argv[4:]
    m = load(src)
    K, BAND = 0.8, 300                       # 1mm あたりの px、下の帯の高さ
    x0, y0, x1, y1 = VIEW
    W, HM = int((x1 - x0) * K), int((y1 - y0) * K)
    H = HM + BAND
    P = lambda x, y: ((x - x0) * K, (y - y0) * K)
    rgb = lambda c: 'rgb(%d,%d,%d)' % c
    o = ['<rect width="%d" height="%d" fill="%s"/>' % (W, H, rgb(C['paper']))]
    for e in scene(m):
        if e[0] == 'rect':
            _, ax, ay, bx, by, col, op = e
            (px, py), (qx, qy) = P(ax, ay), P(bx, by)
            o.append('<rect x="%.2f" y="%.2f" width="%.2f" height="%.2f" fill="%s" fill-opacity="%.2f"/>'
                     % (px, py, qx - px, qy - py, rgb(col), op))
        elif e[0] == 'line':
            _, pts, col, w, op, dash = e
            q = ' '.join('%.2f,%.2f' % P(*p) for p in pts)
            o.append('<polyline points="%s" fill="none" stroke="%s" stroke-opacity="%.2f" '
                     'stroke-width="%.2f" stroke-linecap="round" stroke-linejoin="round"%s/>'
                     % (q, rgb(col), op, max(1.0, w * K),
                        ' stroke-dasharray="%.2f %.2f"' % (dash[0] * K, dash[1] * K) if dash else ''))
        else:
            _, p, r, fill, outline, w, op = e
            cx, cy = P(*p)
            o.append('<circle cx="%.2f" cy="%.2f" r="%.2f" fill="%s" fill-opacity="%.2f"%s/>'
                     % (cx, cy, r * K, rgb(fill) if fill else 'none', op if fill else 0,
                        ' stroke="%s" stroke-width="%.2f"' % (rgb(outline), max(1.0, w * K))
                        if outline else ''))

    esc = lambda t: t.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')

    def txt(x, y, t, sz, bold=0, op=1.0, anchor='start'):
        o.append('<text x="%.1f" y="%.1f" font-family="%s" font-size="%d"%s fill="%s" '
                 'fill-opacity="%.2f" text-anchor="%s">%s</text>'
                 % (x, y, FONTS, sz, ' font-weight="bold"' if bold else '', rgb(C['ink']),
                    op, anchor, esc(t)))

    # 格子の番号（G列-行）
    for r in range(5):
        for c in range(5):
            px, py = P(c * PITCH, r * PITCH)
            txt(px, py - 18, 'G%d-%d' % (c + 1, r + 1), 12, op=0.45, anchor='middle')

    # 下の帯（見出し・凡例・注記）
    o.append('<rect x="0" y="%d" width="%d" height="%d" fill="%s"/>' % (HM, W, BAND, rgb(C['paper'])))
    o.append('<line x1="0" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-opacity="0.35" stroke-width="2"/>'
             % (HM, W, HM, rgb(C['ink'])))
    txt(18, HM + 30, title, 20, 1)
    x = 18
    for k, t in (('move', '空荷の移動'), ('red', '赤を運ぶ'), ('blue', '青を運ぶ'),
                 ('yellow', '黄を運ぶ'), ('fix', '線で位置補正'), ('circle', '周回')):
        o.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="%s" stroke-width="4"/>'
                 % (x, HM + 58, x + 30, HM + 58, rgb(C[k])))
        txt(x + 38, HM + 63, t, 15)
        x += 38 + 16 * len(t) + 24
    extra = ['', '実線のゲート（塗った支柱）＝最初の位置。破線のゲート（白抜きの支柱）＝集めた後。破線の経路＝後退。',
             '背景は座標から描いた模式図（格子 250mm 間隔、黒線の長さ・太さは模式）。黒丸＝運搬の原点。']
    for n, t in enumerate(notes + extra):
        if t:
            txt(18, HM + 104 + 26 * n, t, 15, op=0.85)

    svg = ('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">\n%s\n</svg>\n'
           % (W, H, W, H, '\n'.join(o)))
    open(out, 'w', encoding='utf-8').write(svg)
    print('書き出した:', out, '%dx%d' % (W, H))


if __name__ == '__main__':
    main()
