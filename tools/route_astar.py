#!/usr/bin/env python3
"""Grid A* router for hexavision_rev3.kicad_pcb (replaces the greedy pass).
0.25 mm grid, two copper layers, via transitions. Power nets route first,
then signals. GND is left to the pours. Re-run after make_rev3_pcb.py."""
import sys, math, heapq
import numpy as np
sys.path.insert(0, '/workspace/hexavision/tools')
from rev3_checker import parse

import json, os
LAYER_BIAS = {}
if os.path.exists('tools/layer_bias.json'):
    LAYER_BIAS = {k: tuple(v) for k, v in json.load(open('tools/layer_bias.json')).items()}
    print('layer bias:', LAYER_BIAS)
STAR_SPLIT = {'PWR_5V': (2.0, 0.5)}  # wide trunk + thin per-servo stubs
PITCH = 0.125
NX, NY = 801, 641

def T(e):
    return e[1] if isinstance(e, tuple) and len(e) == 2 and e[0] == 'a' else None
def tg(e):
    return T(e[0]) if isinstance(e, list) and e else None
def ser(o):
    if isinstance(o, tuple):
        v = o[1]
        if o[0] == 's':
            return '"%s"' % v.replace('\\', '\\\\').replace('"', '\\"')
        return v if isinstance(v, str) else str(v)
    if isinstance(o, str):
        return o
    return '(' + ' '.join(ser(x) for x in o) + ')'

text = open('rev3_kicad/hexavision_rev3.kicad_pcb').read()
tree = parse(text)
if len(tree) == 1 and isinstance(tree[0], list):
    tree = tree[0]
def get1(e, name):
    for x in e[1:]:
        if isinstance(x, list) and x and tg(x) == name:
            return x
    return None

# strip traces left by previous route runs: the tree accumulates whatever is
# already in the file, and routing twice must never stack two copies of the
# copper. Only the router writes F.Cu/B.Cu gr_line with a net name, plus the
# vias; the board script itself draws only Edge.Cuts lines and GND pours.
def _seg_layer(e):
    l = get1(e, 'layer')
    return l[1][1] if l is not None else None
def _seg_netname(e):
    n = get1(e, 'net_name')
    return n[1][1] if n is not None and len(n) > 1 else ''
tree[1:] = [e for e in tree[1:] if not (isinstance(e, list) and (
    (tg(e) == 'gr_line' and _seg_layer(e) in ('F.Cu', 'B.Cu') and _seg_netname(e) != '') or
    tg(e) == 'via'))]

fps = [e for e in tree[1:] if tg(e) == 'footprint']
pads = []
for fp in fps:
    ref = None
    for x in fp[1:]:
        if isinstance(x, list) and x and tg(x) == 'property' and x[1][1] == 'Reference':
            ref = x[2][1]; break
    fat = get1(fp, 'at'); fx, fy = float(fat[1][1]), float(fat[2][1])
    for p in fp[1:]:
        if not (isinstance(p, list) and p and tg(p) == 'pad'):
            continue
        pat = get1(p, 'at'); psz = get1(p, 'size')
        nn = get1(p, 'net'); net = nn[2][1] if nn is not None and len(nn) > 2 else None
        lays = get1(p, 'layers')
        tht = any(x[1] == '*.Cu' for x in lays[1:]) if lays else False
        pads.append(dict(ref=ref, num=p[1][1], net=net, tht=tht,
            x=fx + float(pat[1][1]), y=fy + float(pat[2][1]),
            w=float(psz[1][1]), h=float(psz[2][1]),
            netnum=(nn[1][1] if nn is not None and len(nn) > 1 else None)))

by_net, netnum_of = {}, {}
for p in pads:
    if p['net']:
        by_net.setdefault(p['net'], []).append(p)
        netnum_of.setdefault(p['net'], p['netnum'])

WIDTH = {}
for n in by_net:
    if n in ('BAT_IN', 'BAT_FUSED'): WIDTH[n] = 3.0
    elif n == 'PWR_5V': WIDTH[n] = 2.0
    elif n == 'PWR_3V3': WIDTH[n] = 0.5
    elif n.startswith('SERVO_SIG'): WIDTH[n] = 0.35
    elif n.startswith('CAM_'): WIDTH[n] = 0.20
    else: WIDTH[n] = 0.35
# wave 3 (Nov 21 03:14): thin the three locally sealed small nets to shrink
# their clearance halos; all signal-level, fab-safe at 0.20 min clearance
WIDTH['EN_RC'] = 0.25
WIDTH['I2C_SCL'] = 0.25
WIDTH['PWR_3V3'] = 0.35
CLASSES = sorted(set(WIDTH.values()) | {0.7})  # 0.7 = pseudo-class for via discs (0.7mm via copper)
for _tw, _sw in STAR_SPLIT.values():
    if _sw not in CLASSES: CLASSES.append(_sw)
CLASSES.sort()
CLR = 0.25
LAYERS = ('F.Cu', 'B.Cu')

def fill(arr, r):
    i0, i1 = max(0, int(math.floor(r[0] / PITCH))), min(NX - 1, int(math.ceil(r[2] / PITCH)))
    j0, j1 = max(0, int(math.floor(r[1] / PITCH))), min(NY - 1, int(math.ceil(r[3] / PITCH)))
    if i1 >= i0 and j1 >= j0:
        arr[j0:j1 + 1, i0:i1 + 1] = True

def fill_owned(L, c, r, ni):
    # trace halos are centerline-exclusion zones: only cells whose CENTER lies
    # inside the zone are excluded, so adjacent minimum-clearance lanes (0.5 mm
    # FPC pitch with 0.2 mm traces, 0.65 mm servo pitch with 0.35 mm) stay
    # routable. Conservative floor/ceil rounding here over-blocked by up to
    # half a cell and sealed every other pin of a dense field.
    i0 = max(0, int(math.ceil(r[0] / PITCH)))
    i1 = min(NX - 1, int(math.floor(r[2] / PITCH)))
    j0 = max(0, int(math.ceil(r[1] / PITCH)))
    j1 = min(NY - 1, int(math.floor(r[3] / PITCH)))
    if i1 >= i0 and j1 >= j0:
        blocked[L][c][j0:j1 + 1, i0:i1 + 1] = True
        sub = trace_owner[L][c][j0:j1 + 1, i0:i1 + 1]
        # first owner wins: a later net's fill must never erase an earlier
        # net's ownership mark, or the own-corridor allowance would let a net
        # pass through a cell a foreign trace already holds clearance on
        sub[(sub == -1) | (sub == ni)] = ni

# blocked[layer][class] grids; built from pads inflated by CLR + class/2
blocked = {L: {c: np.zeros((NY, NX), dtype=bool) for c in CLASSES} for L in LAYERS}
for p in pads:
    if not p['net']:
        continue
    for L in LAYERS:
        if L == 'B.Cu' and not p['tht']:
            continue
        for c in CLASSES:
            inf = CLR + c / 2.0
            fill(blocked[L][c], (p['x'] - p['w']/2 - inf, p['y'] - p['h']/2 - inf,
                                 p['x'] + p['w']/2 + inf, p['y'] + p['h']/2 + inf))
# antenna keepout: U1 local (-9,-15.75)..(9,-9.8) at (46,40), 1 mm clearance
for L in LAYERS:
    for c in CLASSES:
        fill(blocked[L][c], (46 - 10, 40 - 16.75, 46 + 10, 40 - 8.8))
# board edge margin
for L in LAYERS:
    for c in CLASSES:
        blocked[L][c][:6, :] = True; blocked[L][c][-6:, :] = True
        blocked[L][c][:, :6] = True; blocked[L][c][:, -6:] = True

# which net's copper (segments/vias only, not pads) last filled each cell; the
# own_free pad-escape exemption must never step onto another net's trace
NETIDX = {n: k for k, n in enumerate(sorted(by_net))}
trace_owner = {L: {c: np.full((NY, NX), -1, dtype=np.int32) for c in CLASSES} for L in LAYERS}

PAD_RECTS = [(p['net'], int((p['x'] - p['w']/2) / PITCH), int((p['y'] - p['h']/2) / PITCH),
              int((p['x'] + p['w']/2) / PITCH), int((p['y'] + p['h']/2) / PITCH))
             for p in pads if p['net']]

def cell_free(L, c, i, j, own_free, net):
    r = resv.get((0 if L == 'F.Cu' else 1, i, j))
    if r is not None and net != r:
        for rr in own_free:
            if rr[0] <= i <= rr[2] and rr[1] <= j <= rr[3]:
                for (pnet, x0, y0, x1, y1) in PAD_RECTS:
                    if pnet != net and x0 <= i <= x1 and y0 <= j <= y1:
                        return False
                o = trace_owner[L][c][j, i]
                if o >= 0 and o != NETIDX.get(net, -1):
                    return False
                return True
        return False
    if not blocked[L][c][j, i]:
        return True
    o = trace_owner[L][c][j, i]
    if o >= 0 and o == NETIDX.get(net, -1):
        return True  # own copper: same-net overlap is legal, keep the corridor
    for r in own_free:
        if r[0] <= i <= r[2] and r[1] <= j <= r[3]:
            for (pnet, x0, y0, x1, y1) in PAD_RECTS:
                if pnet != net and x0 <= i <= x1 and y0 <= j <= y1:
                    return False
            o = trace_owner[L][c][j, i]
            if o >= 0 and o != NETIDX.get(net, -1):
                return False
            return True
    return False

def own_free_rects(net_pads):
    out = []
    for p in net_pads:
        wn = WIDTH.get(p['net'], 0.35)
        long_axis = max(p['w'], p['h'])
        short_axis = min(p['w'], p['h'])
        ext = long_axis / 2 + max(1.2, CLR + wn / 2 + 0.3)
        ext_s = short_axis / 2 + max(0.1, CLR + wn / 2 + 0.3)
        if p['w'] >= p['h']:
            out.append((int((p['x'] - ext) / PITCH), int((p['y'] - ext_s) / PITCH),
                        int((p['x'] + ext) / PITCH), int((p['y'] + ext_s) / PITCH)))
        else:
            out.append((int((p['x'] - ext_s) / PITCH), int((p['y'] - ext) / PITCH),
                        int((p['x'] + ext_s) / PITCH), int((p['y'] + ext) / PITCH)))
    return out

def snap(p):
    return (int(round(p['x'] / PITCH)), int(round(p['y'] / PITCH)))

def astar(start, goal, net, cls, own_free, soft=None):
    w = cls
    L0 = 'F.Cu'
    heap = [(0, 0, start[0], start[1], 0)]
    best = {(start[0], start[1], 0): 0}
    parent = {}
    gi, gj = goal
    h0 = abs(start[0] - gi) + abs(start[1] - gj)
    heap = [(h0, 0, start[0], start[1], 0)]
    pops = 0
    while heap:
        f, g, i, j, li = heapq.heappop(heap)
        if (i, j, li) == (gi, gj, 0):
            path = [(i, j, li)]
            k = (i, j, li)
            while k in parent:
                k = parent[k]
                path.append(k)
            return path[::-1]
        pops += 1
        if pops > 8000000:
            print('  A* budget exhausted at %d pops' % pops)
            return None
        L = LAYERS[li]
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ni, nj = i + di, j + dj
            if not (0 <= ni < NX and 0 <= nj < NY):
                continue
            st = (ni, nj, li)
            # soft congestion cost: cells hugging UNROUTED nets' pads cost more,
            # so an early net's path does not seal a later pin's only exit
            _b = LAYER_BIAS.get(net, (0, 0))
            ng = g + 1 + (_b[li] if li < 2 else 0) + (0 if soft is None else int(soft[nj, ni]))
            if st in best and best[st] <= ng:
                continue
            cf = cell_free(L, cls, ni, nj, own_free, net)
            if not cf and st == (gi, gj, li):
                # the goal pad may sit under neighbouring pads' static fills,
                # but it must never sit under another net's copper
                o = trace_owner[L][cls][nj, ni]
                if o < 0 or o == NETIDX.get(net, -1):
                    cf = True
            if not cf:
                continue
            best[st] = ng
            parent[st] = (i, j, li)
            heapq.heappush(heap, (ng + abs(ni - gi) + abs(nj - gj), ng, ni, nj, li))
        # via transition
        if cell_free(LAYERS[1 - li], 0.7, i, j, own_free, net) and \
           cell_free(LAYERS[li], 0.7, i, j, own_free, net):
            st = (i, j, 1 - li)
            ng = g + 50
            if not (st in best and best[st] <= ng):
                best[st] = ng
                parent[st] = (i, j, li)
                heapq.heappush(heap, (ng + abs(i - gi) + abs(j - gj) + 50, ng, i, j, 1 - li))
    globals()['_DBG'] = (dict(best), start, goal, net, cls)
    return None

def commit(path, net, w):
    inf_map = {c: w / 2 + 0.25 + c / 2.0 for c in CLASSES}
    ni = NETIDX.get(net, -1)
    segs = []
    # compress: split on layer changes and direction changes
    runs = []
    i = 0
    while i < len(path):
        j = i + 1
        li = path[i][2]
        d = None
        while j < len(path) and path[j][2] == li:
            dd = (path[j][0] - path[j-1][0], path[j][1] - path[j-1][1])
            if d is None:
                d = dd
            elif dd != d:
                break
            j += 1
        runs.append((path[i], path[j - 1], li))
        i = max(j - 1, i + 1)
    out = []
    for (a, b, li) in runs:
        if (a[0], a[1]) == (b[0], b[1]):
            continue
        L = LAYERS[li]
        x1, y1 = a[0] * PITCH, a[1] * PITCH
        x2, y2 = b[0] * PITCH, b[1] * PITCH
        out.append((x1, y1, x2, y2, L))
        for c in CLASSES:
            # own class gets a touching barrier only, so the same net's next
            # chain hop can still leave its own corridor
            inf = w / 2 + 0.25 + c / 2.0
            r = (min(x1, x2) - inf, min(y1, y2) - inf, max(x1, x2) + inf, max(y1, y2) + inf)
            fill_owned(L, c, r, ni)
    # vias at layer changes
    vs = []
    for k in range(1, len(path)):
        if path[k][2] != path[k-1][2]:
            x, y = path[k][0] * PITCH, path[k][1] * PITCH
            vs.append((x, y))
            for L in LAYERS:
                for c in CLASSES:
                    rad = 0.6 + c / 2.0
                    fill_owned(L, c, (x - rad, y - rad, x + rad, y + rad), ni)
    return out, vs

def escape_stub(net, p, w, own):
    """Committed escape geometry: walk a short trace away from a pad in a dense
    fanout field and commit it, so the net's chain starts past the pin wall."""
    if w >= 1.0:
        return None  # wide traces self-seal on a stub's own touching barrier
    if p['ref'] == 'U3':
        dx = 1 if p['x'] >= 72 else -1
        dy, length = 0, 1.3
    elif p['ref'] == 'J5':
        dy = 1 if p['net'] in ('PWR_3V3', 'I2C_SDA', 'I2C_SCL') else -1
        dx, length = 0, 1.9
    else:
        return None
    si, sj = snap(p)
    cells = [(si, sj, 0)]
    i, j = si, sj
    for s in range(int(length / PITCH)):
        i += dx
        j += dy
        if not (0 <= i < NX and 0 <= j < NY):
            break
        if not cell_free(LAYERS[0], w, i, j, own, net):
            break
        cells.append((i, j, 0))
    if len(cells) < 3:
        return None
    out, vs = commit(cells, net, w)
    # geometry is handed back to the caller so a failed net's stubs can be
    # rolled back wholesale
    return cells[-1][:2], out, vs

# ---- escape reservations: hold one open lane away from every pad in the
# dense fanout fields (U1 pin field, J5 FPC row, U3 TSSOP rows) so early
# nets cannot seal the pads that route later.
resv = {}
def _lane(net, x0, y0, dx, dy, length):
    own = own_free_rects(by_net[net])
    steps = int(length / PITCH)
    for s in range(1, steps + 1):
        x = x0 + dx * PITCH * s
        y = y0 + dy * PITCH * s
        i, j = int(round(x / PITCH)), int(round(y / PITCH))
        if not (0 <= i < NX and 0 <= j < NY):
            break
        if not cell_free('F.Cu', 0.2, i, j, own, net):
            break
        resv.setdefault((0, i, j), net)
for p in pads:
    if not p['net']:
        continue
    if p['ref'] == 'U1':
        if p['x'] > 50:
            _lane(p['net'], p['x'], p['y'], 1, 0, 2.5)
        elif p['x'] < 42:
            _lane(p['net'], p['x'], p['y'], -1, 0, 2.5)
        elif p['y'] > 49:
            _lane(p['net'], p['x'], p['y'], 0, 1, 2.0)
    elif p['ref'] == 'J5':
        _lane(p['net'], p['x'], p['y'] - p['h'] / 2 - 0.1, 0, -1, 3.5)
    elif p['ref'] == 'U3':
        if p['x'] < 72:
            _lane(p['net'], p['x'], p['y'], -1, 0, 2.0)
        else:
            _lane(p['net'], p['x'], p['y'], 1, 0, 2.0)
own3v3 = own_free_rects(by_net['PWR_3V3'])
for i in range(int(33.6 / PITCH), int(36.3 / PITCH) + 1):
    for j in range(int(20.0 / PITCH), int(31.7 / PITCH) + 1):
        if cell_free('F.Cu', 0.2, i, j, own3v3, 'PWR_3V3'):
            resv.setdefault((0, i, j), 'PWR_3V3')  # 3V3: U1 west slot down to R9
print('reserved escape lanes: %d cells' % len(resv))

ORDER = (['CAM_D%d' % i for i in range(8)] +
         ['CAM_VSYNC', 'CAM_HREF', 'CAM_PCLK', 'CAM_RESET', 'CAM_PWDN', 'CAM_XCLK'] +
         ['SERVO_SIG_%d' % i for i in range(12)] +
         ['BAT_FUSED', 'BAT_IN', 'PWR_5V', 'EN_RC', 'BATT_DIV',
          'SONAR_TRIG', 'SONAR_ECHO',
          'I2C_SDA', 'PWR_3V3', 'I2C_SCL'])
ordered = [n for n in ORDER if n in by_net] + \
          [n for n in sorted(by_net) if n not in ORDER and n != 'GND']
_first = LAYER_BIAS.get('__ORDER_FIRST__')
if _first:
    front = [n for n in _first if n in ordered]
    ordered = front + [n for n in ordered if n not in front]
ordered_all = list(ordered)

G_SEGS, G_VIAS = [], []
NAMES = sorted(by_net)

# ---- reachability diagnostics (Nov 21 evening): numpy connected-component
# flood over BOTH layers with via bridges, so a "wall" finding means a true
# wall, not an artifact of the old same-layer stack flood. Also counts the
# routed nets whose copper forms the region boundary, ranked by wall share,
# which is what rip-up should lift.
from scipy import ndimage as _ndi

def free_mask(L, cls, own_free, net):
    own = NETIDX.get(net, -1)
    m = ~blocked[L][cls].copy()
    m |= (trace_owner[L][cls] == own)
    allow = np.zeros((NY, NX), dtype=bool)
    for (x0, y0, x1, y1) in own_free:
        allow[max(0, y0):min(NY, y1 + 1), max(0, x0):min(NX, x1 + 1)] = True
    if allow.any():
        fpads = np.zeros((NY, NX), dtype=bool)
        for (pnet, a0, b0, a1, b1) in PAD_RECTS:
            if pnet != net:
                fpads[b0:b1 + 1, a0:a1 + 1] = True
        fowner = (trace_owner[L][cls] >= 0) & (trace_owner[L][cls] != own)
        allow &= ~(fpads | fowner)
        m |= allow
    resv_other = np.zeros((NY, NX), dtype=bool)
    for (li2, i2, j2), r in resv.items():
        if li2 == (0 if L == 'F.Cu' else 1) and r != net:
            resv_other[j2, i2] = True
    m &= ~resv_other
    return m

def reach_ok(cur, goal, net, cls, own_free):
    """Two-layer flood with via bridges. Returns (connected, reach_mask,
    wall_owner_counts). reach covers every cell in the start component (both
    layers, via-merged); wall counts are routed nets owning cells adjacent to
    the region boundary, ranked by count."""
    mF = free_mask('F.Cu', cls, own_free, net)
    mB = free_mask('B.Cu', cls, own_free, net)
    labF = _ndi.label(mF)[0]
    labB = _ndi.label(mB)[0]
    si, sj = cur
    gi, gj = goal
    sF = int(labF[sj, si]) if cell_free('F.Cu', cls, si, sj, own_free, net) else 0
    # a B-side start is real only if the start cell can actually take a via
    sB = int(labB[sj, si]) if (cell_free('B.Cu', 0.7, si, sj, own_free, net)
                               and cell_free('F.Cu', 0.7, si, sj, own_free, net)) else 0
    gF_ok = (cell_free('F.Cu', cls, gi, gj, own_free, net)
             or trace_owner['F.Cu'][cls][gj, gi] in (-1, NETIDX.get(net, -1)))
    gF = int(labF[gj, gi]) if gF_ok else 0
    gB = int(labB[gj, gi]) if (cell_free('B.Cu', 0.7, gi, gj, own_free, net)
                               and cell_free('F.Cu', 0.7, gi, gj, own_free, net)) else 0
    # union-find across the two layers at via-capable cells
    m07F = free_mask('F.Cu', 0.7, own_free, net)
    m07B = free_mask('B.Cu', 0.7, own_free, net)
    via_cells = m07F & m07B
    parent = {}
    def find(a):
        while parent.get(a, a) != a:
            parent[a] = parent.get(parent[a], parent[a])
            a = parent[a]
        return a
    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    bridge = via_cells & (labF > 0) & (labB > 0)
    vf = labF[bridge]
    vb = labB[bridge]
    for a, b in zip(vf.tolist(), vb.tolist()):
        union(('F', a), ('B', b))
    sroot = None
    for s in (('F', sF) if sF > 0 else None, ('B', sB) if sB > 0 else None):
        if s is not None:
            r = find(s)
            if sroot is None:
                sroot = r
            elif r != sroot:
                # start reachable on both layers in two separate islands:
                # keep the first (F) as the reference region
                pass
    ok = False
    if sroot is not None:
        for g in (('F', gF) if gF > 0 else None, ('B', gB) if gB > 0 else None):
            if g is not None and find(g) == sroot:
                ok = True
    # reach mask of the start region
    reach = np.zeros((NY, NX), dtype=bool)
    if sroot is not None:
        # map every label to its root once
        roots = {}
        for a in list(parent.keys()):
            roots[a] = find(a)
        if sF > 0:
            mF_labels = np.zeros(len(roots) + 2, dtype=bool) if roots else None
        # vectorized: build lookup via dict per label value present
        lutF = {}
        lutB = {}
        for (k, v) in roots.items():
            pass
        # simpler: iterate unique labels of each layer (cheap: few hundred)
        for v in np.unique(labF):
            if v > 0 and find(('F', int(v))) == sroot:
                reach |= (labF == v)
        for v in np.unique(labB):
            if v > 0 and find(('B', int(v))) == sroot:
                reach |= (labB == v)
    wall = _ndi.binary_dilation(reach, structure=np.array([[0,1,0],[1,1,1],[0,1,0]], dtype=bool)) & ~reach
    counts = {}
    for L in ('F.Cu', 'B.Cu'):
        o = trace_owner[L][cls][wall]
        vals, cnts = np.unique(o[o >= 0], return_counts=True)
        for v, c in zip(vals.tolist(), cnts.tolist()):
            if v != NETIDX.get(net, -1):
                counts[v] = counts.get(v, 0) + c
    ranked = [(NAMES[v], c) for v, c in sorted(counts.items(), key=lambda kv: -kv[1])]
    return ok, reach, ranked

def route_net(net, routed_set, order):
    """Route one net against the copper already in G_SEGS/G_VIAS. Appends its
    geometry on success; on failure rolls back everything it added and returns
    (False, sealing-net-names)."""
    ps = sorted(by_net[net], key=lambda p: (p['x'], p['y']))
    if net == 'PWR_3V3':
        u1 = [p for p in ps if p['ref'] == 'U1']
        r9 = [p for p in ps if p['ref'] == 'R9']
        mid = [p for p in ps if p not in u1 + r9]
        MID_ORDER = ['C3', 'C2', 'C5', 'C7', 'U3', 'U5', 'U4', 'R7', 'C4', 'J5']
        mid.sort(key=lambda p: MID_ORDER.index(p['ref']) if p['ref'] in MID_ORDER else 99)
        ps = u1 + mid + r9
    w = WIDTH.get(net, 0.35)
    own = own_free_rects(ps)
    soft = np.zeros((NY, NX), dtype=np.int32)
    for other in order:
        if other == net or other in routed_set or other == 'GND':
            continue
        for p in by_net[other]:
            r0 = (p['x'] - p['w']/2 - 1.0, p['y'] - p['h']/2 - 1.0,
                  p['x'] + p['w']/2 + 1.0, p['y'] + p['h']/2 + 1.0)
            i0, i1 = max(0, int(r0[0]/PITCH)), min(NX-1, int(r0[2]/PITCH))
            j0, j1 = max(0, int(r0[1]/PITCH)), min(NY-1, int(r0[3]/PITCH))
            if i1 >= i0 and j1 >= j0:
                soft[j0:j1+1, i0:i1+1] = 20
    for p in ps:
        ring = (p['x'] - p['w']/2 - 0.3, p['y'] - p['h']/2 - 0.3,
                p['x'] + p['w']/2 + 0.3, p['y'] + p['h']/2 + 0.3)
        i0, i1 = max(0, int(ring[0]/PITCH)), min(NX-1, int(ring[2]/PITCH))
        j0, j1 = max(0, int(ring[1]/PITCH)), min(NY-1, int(ring[3]/PITCH))
        if i1 >= i0 and j1 >= j0:
            soft[j0:j1+1, i0:i1+1] = 0
    owner_snap = {L: {c: trace_owner[L][c].copy() for c in CLASSES} for L in LAYERS}
    n0, v0 = len(G_SEGS), len(G_VIAS)
    if net in STAR_SPLIT:
        tw, sw = STAR_SPLIT[net]
        trunks = [p for p in ps if not p['ref'].startswith('SV')]
        stubs = [p for p in ps if p['ref'].startswith('SV')]
        def star_leg(cur, goal, ww):
            path = astar(cur, goal, net, ww, own, soft)
            if path is None:
                return None
            segs, vs = commit(path, net, ww)
            G_SEGS.extend([(a[0], a[1], a[2], a[3], ww, net, a[4]) for a in segs])
            G_VIAS.extend([(b[0], b[1], net) for b in vs])
            return goal
        cur = snap(trunks[0])
        for p in trunks[1:]:
            r = star_leg(cur, snap(p), tw)
            if r is None:
                ok2, reach, ranked = reach_ok(cur, snap(p), net, tw, own)
                print('  %s trunk: start %s goal %s connected=%s wall-top=%s'
                      % (net, cur, snap(p), ok2, ranked[:4]))
                sealers = [nm for nm, _ in ranked[:6]]
                for L in LAYERS:
                    for c in CLASSES:
                        trace_owner[L][c][:] = owner_snap[L][c]
                del G_SEGS[n0:], G_VIAS[v0:]
                return False, sealers
            cur = r
        anchors = [snap(q) for q in trunks]
        for (x1, y1, x2, y2, ww2, nn, LL) in G_SEGS[n0:]:
            anchors.append((int(round(x1/PITCH)), int(round(y1/PITCH))))
            anchors.append((int(round(x2/PITCH)), int(round(y2/PITCH))))
        for p in stubs:
            sp = snap(p)
            cands = sorted(anchors, key=lambda t: abs(t[0]-sp[0]) + abs(t[1]-sp[1]))
            done = False
            for start in cands[:6]:
                if not cell_free('F.Cu', sw, start[0], start[1], own, net):
                    continue
                r = star_leg(start, sp, sw)
                if r is not None:
                    done = True
                    break
            if not done:
                start = cands[0]
                ok2, reach, ranked = reach_ok(cands[0], sp, net, sw, own)
                print('  %s stub %s: start %s goal %s connected=%s wall-top=%s'
                      % (net, p['ref'], cands[0], sp, ok2, ranked[:4]))
                sealers = [nm for nm, _ in ranked[:6]]
                for L in LAYERS:
                    for c in CLASSES:
                        trace_owner[L][c][:] = owner_snap[L][c]
                del G_SEGS[n0:], G_VIAS[v0:]
                return False, sealers
        return True, []
    ends = {}
    for p in ps:
        e = escape_stub(net, p, w, own)
        if e is not None:
            end, out, vs = e
            ends[snap(p)] = end
            G_SEGS.extend([(s[0], s[1], s[2], s[3], w, net, s[4]) for s in out])
            G_VIAS.extend([(v[0], v[1], net) for v in vs])
    cur = ends.get(snap(ps[0]), snap(ps[0]))
    left = ps[1:]
    while left:
        if net == 'PWR_3V3':
            nxt = left[0]
        else:
            nxt = min(left, key=lambda p: abs(snap(p)[0]-cur[0]) + abs(snap(p)[1]-cur[1]))
        goal = ends.get(snap(nxt), snap(nxt))
        path = astar(cur, goal, net, w, own, soft)
        if path is None:
            ok2, reach, ranked = reach_ok(cur, goal, net, w, own)
            print('  %s: start %s goal %s connected=%s wall-top=%s'
                  % (net, cur, goal, ok2, ranked[:4]))
            sealers = [nm for nm, _ in ranked[:6]]
            for L in LAYERS:
                for c in CLASSES:
                    trace_owner[L][c][:] = owner_snap[L][c]
            del G_SEGS[n0:], G_VIAS[v0:]
            return False, sealers
        segs, vs = commit(path, net, w)
        G_SEGS.extend([(s[0], s[1], s[2], s[3], w, net, s[4]) for s in segs])
        G_VIAS.extend([(v[0], v[1], net) for v in vs])
        cur = goal
        left.remove(nxt)
    return True, []

def rebuild_owner():
    """Rebuild trace_owner from the surviving copper, in commit order."""
    for L in LAYERS:
        for c in CLASSES:
            trace_owner[L][c][:] = -1
    for (x1, y1, x2, y2, w, net, L) in G_SEGS:
        ni = NETIDX.get(net, -1)
        for c in CLASSES:
            inf = w / 2 + 0.25 + c / 2.0
            fill_owned(L, c, (min(x1, x2) - inf, min(y1, y2) - inf,
                              max(x1, x2) + inf, max(y1, y2) + inf), ni)
    for (x, y, net) in G_VIAS:
        ni = NETIDX.get(net, -1)
        for L in LAYERS:
            for c in CLASSES:
                fill_owned(L, c, (x - 0.6 - c/2.0, y - 0.6 - c/2.0,
                                  x + 0.6 + c/2.0, y + 0.6 + c/2.0), ni)

def run_pass(order):
    G_SEGS[:] = []
    G_VIAS[:] = []
    for L in LAYERS:
        for c in CLASSES:
            trace_owner[L][c][:] = -1
    routed_set, done, failed, sealed = set(), 0, [], {}
    for net in order:
        ok, sealers = route_net(net, routed_set, order)
        if ok:
            done += 1
            routed_set.add(net)
        else:
            failed.append(net)
            if sealers:
                sealed[net] = sealers
            print('unrouted %s (width %g)' % (net, WIDTH.get(net, 0.35)))
    return done, failed, sealed, list(G_SEGS), list(G_VIAS)

base_order = [n for n in ORDER if n in by_net] + \
             [n for n in sorted(by_net) if n not in ORDER and n != 'GND']

best = None
order = list(base_order)
for pass_i in range(1, 4):
    done, failed, sealed, segs, vias = run_pass(order)
    print('pass %d: routed %d/%d, %d segments, %d vias, failed: %s'
          % (pass_i, done, len(order), len(segs), len(vias), ','.join(failed) or '-'))
    if best is None or done > best[0]:
        best = (done, segs, vias, list(order), dict(sealed))
    if not failed:
        break
    break  # reorder dropped Nov 21 evening: always degraded

# ---- local rip-up-and-reroute on the best pass: a failed net walled in by
# one routed net lifts that net, routes itself, then the lifted net is
# re-routed around it; kept only if both land, else reverted.
done, G_SEGS[:], G_VIAS[:], order, sealed = best
routed_now = set(n for (_, _, _, _, _, n, _) in G_SEGS)
failed_now = [n for n in order if n not in routed_now]
print('rip-up phase: %d failed candidates: %s' % (len(failed_now), ','.join(failed_now)))
for round_i in range(3):
    progressed = False
    for f in list(failed_now):
        if f in routed_now:
            continue
        sealers = [s2 for s2 in sealed.get(f, []) if s2 in routed_now]
        if not sealers:
            continue
        snap_owner = {L: {c: trace_owner[L][c].copy() for c in CLASSES} for L in LAYERS}
        snap_segs, snap_vias = list(G_SEGS), list(G_VIAS)
        landed = None
        for lift_n in (1, 2, 3):
            if lift_n > len(sealers):
                break
            lift = sealers[:lift_n]
            for R in lift:
                G_SEGS[:] = [sg for sg in G_SEGS if sg[5] != R]
                G_VIAS[:] = [v for v in G_VIAS if v[2] != R]
                routed_now.discard(R)
            rebuild_owner()
            ok_f, _ = route_net(f, routed_now, order)
            if ok_f:
                routed_now.add(f)
                ok_all = True
                for R in lift:
                    ok_r, _ = route_net(R, routed_now, order)
                    if ok_r:
                        routed_now.add(R)
                    else:
                        ok_all = False
                if ok_all:
                    landed = lift
                    progressed = True
                    print('rip-up kept: %s routed by lifting %s' % (f, ','.join(lift)))
                    break
            for L in LAYERS:
                for c in CLASSES:
                    trace_owner[L][c][:] = snap_owner[L][c]
            G_SEGS[:] = snap_segs
            G_VIAS[:] = snap_vias
            routed_now = set(n for (_, _, _, _, _, n, _) in G_SEGS)
        if landed is None:
            for L in LAYERS:
                for c in CLASSES:
                    trace_owner[L][c][:] = snap_owner[L][c]
            G_SEGS[:] = snap_segs
            G_VIAS[:] = snap_vias
            routed_now = set(n for (_, _, _, _, _, n, _) in G_SEGS)
            print('rip-up reverted: %s' % f)
        else:
            failed_now.remove(f)
            for g2 in list(failed_now):
                if g2 in routed_now:
                    continue
                ok_g, _ = route_net(g2, routed_now, order)
                if ok_g:
                    routed_now.add(g2)
                    failed_now.remove(g2)
                    progressed = True
                    print('re-attempt kept: %s' % g2)
    if not progressed:
        break
print('after rip-up: routed %d/%d nets, %d segments, %d vias' % (len(routed_now), len(order), len(G_SEGS), len(G_VIAS)))

import uuid as _u
for (x1, y1, x2, y2, w, net, L) in G_SEGS:
    tree.append(['gr_line',
        ['start', ('a', '%g' % x1), ('a', '%g' % y1)],
        ['end', ('a', '%g' % x2), ('a', '%g' % y2)],
        ['layer', ('s', L)], ['width', ('a', '%g' % w)],
        ['net', ('a', str(netnum_of.get(net, 0)))],
        ['net_name', ('s', net)],
        ['uuid', ('s', str(_u.uuid4()))]])
for (x, y, net) in G_VIAS:
    tree.append(['via',
        ['at', ('a', '%g' % x), ('a', '%g' % y)],
        ['size', ('a', '0.7')], ['drill', ('a', '0.35')],
        ['layers', ('s', '*.Cu')],
        ['net', ('a', str(netnum_of.get(net, 0)))],
        ['net_name', ('s', net)],
        ['uuid', ('s', str(_u.uuid4()))]])
open('rev3_kicad/hexavision_rev3.kicad_pcb', 'w').write(ser(tree) + '\n')
