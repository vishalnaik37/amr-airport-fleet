#!/usr/bin/env python3
"""Draw the airside plan pictures of docs/airside_fleet_plan.pptx: a schematic, north-up view of the v5 airport scene
with the Open-RMF lanes and one sample moment of the 40-robot fleet (not to scale).

  python3 tools/draw_airside_plan.py --out /tmp/plan        # writes plan_departure.png, plan_arrival.png, closeup_b2.png

Needs cairosvg (pip install cairosvg) for the PNGs; the SVGs are written either way. The layout follows
src/amr_rmf_maps/config/airside_layout.yaml:
  * stands A1, B2 (departures) and C3 (arrival) north of the lanes; each has an in lane (from Lane 1, across Lane 2)
    and an out lane (onto Lane 2)
  * Lane 2 (next to the stands) runs east, Lane 1 (next to the terminal) runs west; Connect_West (north) and
    Connect_East (two-way) join them to the forecourt lanes south of the terminal (L1 east, L2 west)
  * point 1, makeup_1: the baggage hatch at the north end of the hall's east wall, on the two-way loading lane from
    Lane 1: departure bags are loaded here
  * point 2, reclaim_1: the hall's south-east corner, on a spur from the forecourt lanes: arrival bags are unloaded here
"""
import argparse
import math
import os

W, H = 2400, 1440
BG, LANE, BUILDING, TEXT, MUTED = '#23272B', '#30353A', '#CFD3CD', '#F4F5F6', '#9AA1A8'
DARK, CHEV, STANDBOX, PLANE, CYAN = '#15181B', '#A88F2A', '#DEB920', '#DFE3E7', '#22C7FF'
STATE = {'dep': '#FF7A1A', 'arr': '#B57BFF', 'empty': '#F4F5F6', 'wait': '#FF4A3D', 'charge': '#35D07F',
         'hold': '#8A9299'}
BADGE = '#3E5FC8'
FONT = "font-family=\"Liberation Sans, Arial, Helvetica, sans-serif\""

LW = 50                                   # lane width (px)
LANE2_Y, LANE1_Y = 630, 712               # lane centre lines
STAND_TOP, STAND_BOT = 40, 430
STANDS = [('A1', 560, 'departure'), ('B2', 1160, 'departure'), ('C3', 1760, 'arrival')]
SOFF = 200                                # stand in/out lane offset from the stand centre
WEST_X, EAST_X = 90, 2310                 # Connect_West, Connect_East centre lines
BLD = (250, 790, 1890, 1170)              # building: concourse + hall (x0, y0, x1, y1)
CONC_BOT = 900                            # concourse / hall divide
LOAD_X = 1945                             # loading lane and point 2 spur centre line
P1_Y, P2_Y = 955, 1125                    # point 1 / point 2 dock centres
FL1_Y, FL2_Y = 1240, 1312                 # forecourt lanes


class Svg:
    def __init__(self):
        self.parts = []

    def add(self, s):
        self.parts.append(s)

    def rect(self, x, y, w, h, fill, rx=0, stroke=None, sw=0, dash=None, extra=''):
        st = f' stroke="{stroke}" stroke-width="{sw}"' if stroke else ''
        da = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}"{st}{da} {extra}/>')

    def line(self, pts, stroke, sw, dash=None, cap='round'):
        d = ' '.join(f'{x},{y}' for x, y in pts)
        da = f' stroke-dasharray="{dash}"' if dash else ''
        self.add(f'<polyline points="{d}" fill="none" stroke="{stroke}" stroke-width="{sw}" '
                 f'stroke-linecap="{cap}" stroke-linejoin="round"{da}/>')

    def text(self, x, y, s, size=30, fill=TEXT, anchor='start', weight='normal', rotate=None):
        rot = f' transform="rotate({rotate} {x} {y})"' if rotate is not None else ''
        s = s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        self.add(f'<text x="{x}" y="{y}" {FONT} font-size="{size}" fill="{fill}" text-anchor="{anchor}" '
                 f'font-weight="{weight}"{rot}>{s}</text>')

    def svg(self):
        return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">'
                + ''.join(self.parts) + '</svg>')


def chevron(svg, x, y, heading, size=13, colour=CHEV):
    """'>' pointing along heading (degrees, 0 = east, 90 = south in screen coordinates)."""
    a = math.radians(heading)
    c, s = math.cos(a), math.sin(a)
    pts = [(-size * 0.6, -size), (size * 0.6, 0), (-size * 0.6, size)]
    svg.line([(x + c * px - s * py, y + s * px + c * py) for px, py in pts], colour, 5)


def hlane(svg, x0, x1, y, heading=None, step=150, two_way=False):
    svg.rect(min(x0, x1), y - LW / 2, abs(x1 - x0), LW, LANE)
    if heading is None:
        return
    k = 0
    for x in range(int(min(x0, x1)) + step // 2, int(max(x0, x1)), step):
        chevron(svg, x, y, heading if not two_way or k % 2 == 0 else heading + 180)
        k += 1


def vlane(svg, x, y0, y1, heading=None, step=150, two_way=False, start=None, end=None):
    svg.rect(x - LW / 2, min(y0, y1), LW, abs(y1 - y0), LANE)
    if heading is None:
        return
    k = 0
    for y in range(int(start if start is not None else min(y0, y1) + step // 2),
                   int(end if end is not None else max(y0, y1)), step):
        chevron(svg, x, y, heading if not two_way or k % 2 == 0 else heading + 180)
        k += 1


def hatch(svg, x, y, w, h, colour, pid):
    svg.add(f'<pattern id="{pid}" width="16" height="16" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">'
            f'<rect width="16" height="16" fill="none"/><line x1="0" y1="0" x2="0" y2="16" stroke="{colour}" '
            f'stroke-width="5"/></pattern>')
    svg.rect(x, y, w, h, f'url(#{pid})', stroke=colour, sw=4)


def robot(svg, x, y, heading, state, ring=None):
    """A robot pill at (x, y) facing heading (0 east, 90 south, 180 west, 270 north); ring: cyan / purple (solid,
    a traced run) or dash-orange / dash-purple (unloading / loading)."""
    vertical = heading in (90, 270)
    w, h = (30, 58) if vertical else (58, 30)
    svg.rect(x - w / 2, y - h / 2, w, h, STATE[state], rx=7, stroke=DARK, sw=3)
    a = math.radians(heading)
    c, s = math.cos(a), math.sin(a)
    tip, back, half = 22, 9, 8                          # small triangle near the front
    pts = [(tip, 0), (back, -half), (back, half)]
    tri = ' '.join(f'{x + c * px - s * py},{y + s * px + c * py}' for px, py in pts)
    svg.add(f'<polygon points="{tri}" fill="{DARK}" opacity="0.75"/>')
    if ring:
        colour = {'cyan': CYAN, 'purple': STATE['arr'], 'dash-orange': STATE['dep'],
                  'dash-purple': STATE['arr']}[ring]
        svg.add(f'<circle cx="{x}" cy="{y}" r="44" fill="none" stroke="{colour}" stroke-width="{6 if "dash" not in ring else 5}"'
                + (' stroke-dasharray="9 8"' if 'dash' in ring else '') + '/>')


def plane(svg, cx, top, bot):
    """Airliner silhouette, nose down (towards the lanes), from top (tail) to bot (nose)."""
    L = bot - top
    f = L / 300.0
    def p(x, y):
        return f'{cx + x * f:.1f},{top + y * f:.1f}'
    # wings swept back (towards the tail = up)
    body =[p(0, 0), p(10, 6), p(14, 30), p(14, 120), p(150, 70), p(150, 92), p(14, 168), p(14, 262), p(9, 286),
            p(0, 300), p(-9, 286), p(-14, 262), p(-14, 168), p(-150, 92), p(-150, 70), p(-14, 120), p(-14, 30),
            p(-10, 6)]
    tail = [p(0, 10), p(52, -4), p(52, 12), p(10, 34), p(-10, 34), p(-52, 12), p(-52, -4)]
    for poly in (tail, body):
        svg.add(f'<polygon points="{" ".join(poly)}" fill="{PLANE}" stroke="#9AA3AC" stroke-width="3"/>')


def badge(svg, x, y, n):
    svg.add(f'<circle cx="{x}" cy="{y}" r="24" fill="{BADGE}" stroke="{TEXT}" stroke-width="3"/>')
    svg.text(x, y + 10, str(n), 28, TEXT, 'middle', 'bold')


def base(trace, label=True):
    svg = Svg()
    svg.rect(0, 0, W, H, BG)

    # --- stands
    for name, cx, kind in STANDS:
        colour = STANDBOX if kind == 'departure' else STATE['arr']
        svg.rect(cx - 240, STAND_TOP, 480, STAND_BOT - STAND_TOP, 'none', rx=8, stroke=colour, sw=5, dash='26 16')
        plane(svg, cx, 115, 405)
        svg.text(cx, 88, f'Stand {name} · {kind}', 32, colour if kind == 'arrival' else TEXT, 'middle', 'bold')
        vlane(svg, cx - SOFF, STAND_BOT - 40, LANE1_Y, 270, step=200, start=STAND_BOT + 60)   # in lane (north)
        vlane(svg, cx + SOFF, STAND_BOT - 40, LANE2_Y, 90, step=200, start=STAND_BOT + 60)    # out lane (south)

    # --- lots (north of the lanes)
    svg.rect(2050, 290, 200, 260, '#1C3A2B', rx=10, stroke=STATE['charge'], sw=4)
    svg.text(2150, 280, 'Charging', 30, TEXT, 'middle')
    for i in range(6):
        robot(svg, 2105 + (i % 2) * 90, 340 + (i // 2) * 80, 270, 'charge')
    svg.rect(70, 290, 200, 260, 'none', rx=10, stroke='#5B636B', sw=4)
    svg.text(170, 280, 'West bays', 30, MUTED, 'middle')
    for i in range(4):
        svg.rect(120 + (i % 2) * 70, 330 + (i // 2) * 100, 34, 62, 'none', rx=6, stroke='#5B636B', sw=3)

    # --- main lanes and the connectors
    hlane(svg, WEST_X - LW / 2, EAST_X + LW / 2, LANE2_Y, 0)          # Lane 2 east
    hlane(svg, WEST_X - LW / 2, EAST_X + LW / 2, LANE1_Y, 180)        # Lane 1 west
    vlane(svg, WEST_X, LANE2_Y - LW / 2, FL2_Y + LW / 2, 270, step=170, start=820, end=FL1_Y - LW)          # Connect_West north
    vlane(svg, EAST_X, LANE2_Y - LW / 2, FL2_Y + LW / 2, 90, step=150, two_way=True, start=810, end=FL1_Y - LW)  # Connect_East
    hlane(svg, WEST_X, EAST_X, FL1_Y, 0, step=170)                     # Forecourt L1 east
    hlane(svg, WEST_X, EAST_X, FL2_Y, 180, step=170)                   # Forecourt L2 west
    # crossings where a stand's in lane crosses Lane 2
    for _, cx, _ in STANDS:
        hatch(svg, cx - SOFF - LW / 2, LANE2_Y - LW / 2, LW, LW, STANDBOX, f'x{cx}')

    # --- building
    x0, y0, x1, y1 = BLD
    svg.rect(x0, y0, x1 - x0, y1 - y0, BUILDING, rx=10)
    svg.line([(x0 + 20, CONC_BOT), (x1 - 20, CONC_BOT)], '#A9AEA8', 4)
    svg.text((x0 + x1) / 2, 845, 'Departures concourse', 38, '#22262A', 'middle', 'bold')
    svg.text((x0 + x1) / 2, 882, 'gates and boarding bridges', 28, '#4A5056', 'middle')
    svg.text(1000, 1030, 'Terminal hall', 38, '#22262A', 'middle', 'bold')
    svg.text(1000, 1068, 'check-in, baggage make-up and reclaim', 28, '#4A5056', 'middle')

    # --- point 1: loading lane (two-way) from Lane 1 to the baggage hatch
    vlane(svg, LOAD_X, LANE1_Y + LW / 2, P1_Y, 90, step=95, two_way=True, start=790)
    hatch(svg, LOAD_X - 40, P1_Y - 34, 80, 68, STANDBOX, 'p1')
    badge(svg, x1 - 40, P1_Y - 22, 1)
    svg.text(x1 - 76, P1_Y - 12, 'Point 1 · baggage hatch (makeup_1)', 28, '#22262A', 'end', 'bold')
    svg.text(x1 - 76, P1_Y + 24, 'departure bags loaded onto the AMRs', 26, '#4A5056', 'end')
    # --- point 2: spur from the forecourt lanes to the hall's south-east corner
    vlane(svg, LOAD_X, P2_Y, FL2_Y, 90, step=60, two_way=True, start=1175)
    hatch(svg, LOAD_X - 40, P2_Y - 34, 80, 68, STATE['arr'], 'p2')
    badge(svg, x1 - 40, P2_Y - 22, 2)
    svg.text(x1 - 76, P2_Y - 12, 'Point 2 · reclaim drop (reclaim_1)', 28, '#22262A', 'end', 'bold')
    svg.text(x1 - 76, P2_Y + 24, 'arrival bags unloaded from the AMRs', 26, '#4A5056', 'end')

    # --- depot (holding) east of the concourse
    svg.rect(2010, 772, 236, 128, 'none', rx=10, stroke='#5B636B', sw=4)
    svg.text(2128, 930, 'Holding', 30, TEXT, 'middle')
    for i in range(6):
        bx, by = 2030 + (i % 3) * 72, 790 + (i // 3) * 56
        svg.rect(bx, by, 62, 34, 'none', rx=6, stroke='#5B636B', sw=3)
        if i in (0, 1, 3):
            robot(svg, bx + 31, by + 17, 0, 'hold')

    # --- labels
    svg.text(WEST_X + 50, LANE2_Y - 40, 'Lane 2 → east', 30, TEXT)
    svg.text(WEST_X + 50, LANE1_Y + 64, 'Lane 1 ← west', 30, TEXT)
    svg.text(WEST_X + 50, FL1_Y - 34, 'Forecourt L1 → east', 26, MUTED)
    svg.text(WEST_X + 50, FL2_Y + 66, 'Forecourt L2 ← west', 26, MUTED)
    svg.text(WEST_X - 40, 1000, 'Connect_West ↑', 26, MUTED, 'middle', rotate=-90)
    svg.text(EAST_X + 50, 1080, 'Connect_East ↕ two-way', 26, MUTED, 'middle', rotate=-90)
    svg.text(2330, 60, 'N', 30, TEXT, 'middle', 'bold')
    svg.line([(2330, 130), (2330, 72)], TEXT, 5)
    svg.line([(2316, 88), (2330, 72), (2344, 88)], TEXT, 5)

    # --- routes (drawn under the robots)
    if trace == 'departure':
        svg.line([(LOAD_X, P1_Y), (LOAD_X, LANE1_Y), (1160 - SOFF, LANE1_Y), (1160 - SOFF, 360)], CYAN, 12,
                 dash='1 22')
        if label:
            svg.text(1170, 776, 'iw_hub_17 · bags from point 1 → Stand B2', 30, CYAN, 'start', 'bold')
    else:
        svg.line([(1760 + SOFF, 360), (1760 + SOFF, LANE2_Y), (EAST_X, LANE2_Y), (EAST_X, FL2_Y), (LOAD_X, FL2_Y),
                  (LOAD_X, P2_Y)], STATE['arr'], 12, dash='1 22')
        svg.line([(LOAD_X + 12, P2_Y + 40), (LOAD_X + 12, FL1_Y), (EAST_X - 12, FL1_Y), (EAST_X - 12, LANE1_Y)],
                 TEXT, 5, dash='14 12')
        svg.text(2000, 990, 'iw_hub_29', 30, STATE['arr'], 'start', 'bold')
        svg.text(2000, 1028, 'C3 arrival bags', 30, STATE['arr'], 'start', 'bold')
        svg.text(2000, 1066, '→ point 2', 30, STATE['arr'], 'start', 'bold')
        svg.text(2000, 1395, 'empty: back up Connect_East', 26, TEXT, 'start')

    # --- robots: one sample moment (counts in the deck: 9 departure, 7 arrival, 10 empty, 5 waiting, 6 charging,
    #     3 holding = 40)
    A, B, C = (c for _, c, _ in STANDS)
    dep = [(A - SOFF, 330, 90, 'dash-orange'), (B - SOFF, 330, 90, 'dash-orange'),
           (1500, LANE1_Y, 180, 'cyan' if trace == 'departure' else None), (LOAD_X, 820, 270, None),
           (LOAD_X, P1_Y, 270, None), (700, LANE1_Y, 180, None), (A - SOFF, 520, 270, None),
           (1250, LANE1_Y, 180, None), (1780, LANE1_Y, 180, None)]
    arr = [(C + SOFF, 330, 90, 'purple' if trace == 'arrival' else 'dash-purple'), (LOAD_X, P2_Y, 270, 'dash-purple'),
           (C + SOFF, 530, 90, None), (2150, LANE2_Y, 0, None), (EAST_X, 880, 90, None), (EAST_X, 1090, 90, None),
           (2120, FL2_Y, 180, None)]
    empty = [(B + SOFF, 530, 90, None), (A + SOFF, 530, 90, None), (500, LANE2_Y, 0, None),
             (1290, LANE2_Y, 0, None), (1650, LANE2_Y, 0, None), (C - SOFF, 520, 270, None),
             (2110, FL1_Y, 0, None), (2110, LANE1_Y, 180, None), (300, LANE2_Y, 0, None), (250, LANE1_Y, 180, None)]
    wait = [(B - SOFF - 80, LANE2_Y, 0, None), (C + SOFF - 85, LANE2_Y, 0, None), (C - SOFF - 80, LANE2_Y, 0, None),
            (LOAD_X + 75, LANE1_Y, 180, None), (2230, FL1_Y, 0, None)]
    for state, group in (('dep', dep), ('arr', arr), ('empty', empty), ('wait', wait)):
        for x, y, hd, ring in group:
            robot(svg, x, y, hd, state, ring)
    return svg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True, help='output directory')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    try:
        import cairosvg
    except ImportError:
        cairosvg = None
    for trace in ('departure', 'arrival'):
        svg = base(trace).svg()
        path = os.path.join(a.out, f'plan_{trace}')
        with open(path + '.svg', 'w', encoding='utf-8') as f:
            f.write(svg)
        if cairosvg:
            cairosvg.svg2png(bytestring=svg.encode(), write_to=path + '.png', output_width=W, output_height=H)
            if trace == 'departure':        # close-up of Stand B2's crossing, 1253 x 910 like the deck's frame
                big = path + '_2x.png'
                cairosvg.svg2png(bytestring=base(trace, label=False).svg().encode(), write_to=big,
                                 output_width=2 * W, output_height=2 * H)
                from PIL import Image
                x0, y0, w = 640, 158, 1020
                h = round(w * 910 / 1253)
                Image.open(big).crop((2 * x0, 2 * y0, 2 * (x0 + w), 2 * (y0 + h))).resize(
                    (1253, 910), Image.LANCZOS).save(os.path.join(a.out, 'closeup_b2.png'))
                os.remove(big)
    print(f'wrote {a.out}/plan_departure.*, plan_arrival.*' + (', closeup_b2.png' if cairosvg else
                                                                  ' (SVG only: pip install cairosvg for PNGs)'))


if __name__ == '__main__':
    main()
