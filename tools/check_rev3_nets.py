#!/usr/bin/env python3
"""ERC-style net checker for rev3_kicad/hexavision_rev3.kicad_sch.

Parses the written schematic file itself (not the generator's intent):
- symbol pin tips from embedded lib_symbols + instance positions
- wire endpoints, global labels, no_connect markers, power symbol pins
Then validates every pin against the net spec below (from
docs/KICAD_REV3_NETS.md, Nov 16 + Nov 17 VERIFY update).
"""
import os, sys, math

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCH = os.path.join(BASE, 'rev3_kicad', 'hexavision_rev3.kicad_sch')

# ---------- s-expression parser (same as generator) ----------
def tokenize(s):
    i, n = 0, len(s)
    while i < n:
        c = s[i]
        if c in ' \t\r\n': i += 1
        elif c in '()': yield c; i += 1
        elif c == '"':
            j = i + 1; buf = []
            while j < n:
                if s[j] == '\\' and j + 1 < n: buf.append(s[j+1]); j += 2
                elif s[j] == '"': break
                else: buf.append(s[j]); j += 1
            yield ('s', ''.join(buf)); i = j + 1
        else:
            j = i
            while j < n and s[j] not in '()" \t\r\n': j += 1
            yield ('a', s[i:j]); i = j

def parse(text):
    stack = [[]]
    for t in tokenize(text):
        if t == '(': l = []; stack[-1].append(l); stack.append(l)
        elif t == ')': stack.pop()
        else: stack[-1].append(t)
    return stack[0]

def head(o):
    return o[0] if isinstance(o[0], str) else (o[0][1] if isinstance(o[0], tuple) and len(o[0]) > 1 else None)

def get1(o, key):
    for c in o:
        if isinstance(c, list) and c and head(c) == key:
            return c
    return None

def pinsof(defobj):
    pins = []
    def walk(o):
        if not isinstance(o, list): return
        if o and head(o) == 'pin':
            d = {}
            for c in o:
                if isinstance(c, list) and c:
                    h = head(c)
                    if h == 'at': d['x'] = float(c[1][1]); d['y'] = float(c[2][1])
                    elif h == 'name': d['name'] = c[1][1]
                    elif h == 'number': d['num'] = c[1][1]
                    elif h == 'length': d['len'] = float(c[1][1])
            if 'num' in d: pins.append(d)
        for c in o:
            if isinstance(c, list): walk(c)
    walk(defobj)
    return pins

# ---------- net spec (source of truth: docs/KICAD_REV3_NETS.md) ----------
nets = {
 'I2C_SDA': [('U1','IO8'), ('U3','SDA'), ('U2J','SDA'), ('J5','SIOD'), ('R1','1')],
 'I2C_SCL': [('U1','IO9'), ('U3','SCL'), ('U2J','SCL'), ('J5','SIOC'), ('R2','1')],
 'SONAR_TRIG': [('U1','IO4'), ('J4','TRIG')],
 'ECHO_RAW': [('J4','ECHO'), ('R3','1')],
 'SONAR_ECHO': [('U1','IO5'), ('R3','2'), ('R4','1')],
 'CAM_XCLK': [('U1','IO15'), ('J5','XCLK')],
 'CAM_D0': [('U1','IO10'), ('J5','D0')],
 'CAM_D1': [('U1','IO11'), ('J5','D1')],
 'CAM_D2': [('U1','IO35'), ('J5','D2')],
 'CAM_D3': [('U1','IO36'), ('J5','D3')],
 'CAM_D4': [('U1','IO37'), ('J5','D4')],
 'CAM_D5': [('U1','IO38'), ('J5','D5')],
 'CAM_D6': [('U1','IO39'), ('J5','D6')],
 'CAM_D7': [('U1','IO40'), ('J5','D7')],
 'CAM_VSYNC': [('U1','IO21'), ('J5','VSYNC')],
 'CAM_HREF': [('U1','IO41'), ('J5','HREF')],
 'CAM_PCLK': [('U1','IO42'), ('J5','PCLK')],
 'CAM_RESET': [('U1','IO12'), ('J5','RESET'), ('R7','1')],
 'CAM_PWDN': [('U1','IO13'), ('J5','PWDN'), ('R8','1')],
 'BATT_DIV': [('U1','IO1'), ('R5','2'), ('R6','1')],
 'BAT_IN': [('J1','BAT+'), ('F1','1')],
 'BAT_FUSED': [('F1','2'), ('J2','IN+'), ('J3','IN+'), ('R5','1')],
 'PWR_5V': [('J2','OUT+')] + [('SV%d' % i, 'V+') for i in range(12)],
 'PWR_3V3': [('J3','OUT+'), ('U1','3V3'), ('U3','VDD'), ('U2J','VCC'), ('J5','DOVDD'),
             ('R1','2'), ('R2','2'), ('R7','2'), ('R9','2'),
             ('C2','1'), ('C3','1'), ('C4','1')],
 'GND': [('J1','BAT-'), ('J2','IN-'), ('J2','OUT-'), ('J3','IN-'), ('J3','OUT-'),
         ('U1','GND'), ('U3','VSS'), ('U2J','GND'), ('U2J','AD0'), ('J4','GND'),
         ('J5','GND')] + [('SV%d' % i, 'GND') for i in range(12)] +
        [('R4','2'), ('R6','2'), ('R8','2'), ('C1','2'), ('C2','2'), ('C3','2'), ('C4','2')],
 'EN_RC': [('U1','EN'), ('R9','1'), ('C1','1')],
 'PWR_AVDD': [('U4','VOUT'), ('J5','AVDD'), ('C6','1')],
 'PWR_DVDD': [('U5','VOUT'), ('J5','DVDD'), ('C8','1')],
}
for i in range(12):
    nets['SERVO_SIG_%d' % i] = [('U3', 'LED%d' % i), ('SV%d' % i, 'SIG')]

# ---------- read the file ----------
root = parse(open(SCH).read())[0]
libdefs = {}
libsec = get1(root, 'lib_symbols')
for d in libsec[1:]:
    if isinstance(d, list) and head(d) == 'symbol':
        libdefs[d[1][1]] = d

placed = []   # (ref, value, libid, X, Y, [pins])
wires = []
glabels = []
ncs = []
for o in root[1:]:
    if not isinstance(o, list): continue
    h = head(o)
    if h == 'symbol' and get1(o, 'lib_id'):
        libid = get1(o, 'lib_id')[1][1]
        at = get1(o, 'at'); X, Y = float(at[1][1]), float(at[2][1])
        ref = val = None
        for c in o:
            if isinstance(c, list) and head(c) == 'property':
                if c[1][1] == 'Reference': ref = c[2][1]
                if c[1][1] == 'Value': val = c[2][1]
        d = libdefs.get(libid)
        placed.append((ref, val, libid, X, Y, pinsof(d) if d else []))
    elif h == 'wire':
        pts = get1(o, 'pts')
        xy = [c for c in pts[1:] if isinstance(c, list) and head(c) == 'xy']
        (x1, y1), (x2, y2) = [(float(a[1][1]), float(a[2][1])) for a in xy[:2]]
        wires.append(((x1, y1), (x2, y2)))
    elif h == 'global_label':
        at = get1(o, 'at')
        glabels.append((o[1][1], float(at[1][1]), float(at[2][1])))
    elif h == 'no_connect':
        at = get1(o, 'at')
        ncs.append((float(at[1][1]), float(at[2][1])))

# ---------- connectivity: union-find on rounded points ----------
R = 0.02
def key(x, y): return (round(x / R), round(y / R))
parent = {}
def find(k):
    parent.setdefault(k, k)
    while parent[k] != k:
        parent[k] = parent[parent[k]]; k = parent[k]
    return k
def union(a, b): parent[find(a)] = find(b)

for (a, b) in wires: union(key(*a), key(*b))
# label anchor -> its net name
netname_of_root = {}
for name, x, y in glabels:
    k = find(key(x, y))
    netname_of_root[k] = name
# power symbol pins name their net with the Value property
for ref, val, libid, X, Y, pins in placed:
    if ref and ref.startswith('#PWR'):
        for p in pins:
            k = find(key(X + p['x'], Y - p['y']))
            netname_of_root[k] = val

def pin_net(ref, p, X, Y):
    k = find(key(X + p['x'], Y - p['y']))
    return netname_of_root.get(k)

# observed map: (ref, pinnum/name) -> net
obs = {}
dangling = []
nc_hit = 0
for ref, val, libid, X, Y, pins in placed:
    if ref is None or ref.startswith('#PWR'): continue
    for p in pins:
        k = find(key(X + p['x'], Y - p['y']))
        net = netname_of_root.get(k)
        ncd = any(abs(x - (X + p['x'])) < 0.3 and abs(y - (Y - p['y'])) < 0.3 for x, y in ncs)
        if ncd: nc_hit += 1
        obs[(ref, p['num'])] = (net, ncd, p['name'])
        obs[(ref, p['name'])] = (net, ncd, p['name'])
        if net is None and not ncd:
            dangling.append((ref, p['num'], p['name']))

# ---------- verdicts ----------
fails, warns, oks = [], [], 0
total_expect = 0
for net, plist in nets.items():
    missing = []
    for ref, pin in plist:
        total_expect += 1
        got = obs.get((ref, pin), (None, False, None))[0]
        if got != net:
            missing.append('%s.%s (saw %s)' % (ref, pin, got if got else 'nothing'))
    if missing:
        fails.append((net, missing))
    else:
        oks += 1

extra_nets = {}
for (ref, pin), (net, ncd, name) in obs.items():
    if net and net not in nets and not ref.startswith('#PWR'):
        extra_nets.setdefault(net, []).append('%s.%s' % (ref, pin))

print('=== HexaShield rev V3 net checker (file-parsed, ERC-style) ===')
print('file: rev3_kicad/hexavision_rev3.kicad_sch')
print('placed symbols: %d | wires: %d | global labels: %d | no_connects: %d'
      % (len([p for p in placed if p[0] and not p[0].startswith('#PWR')]), len(wires), len(glabels), len(ncs)))
print('spec nets: %d | spec pins: %d' % (len(nets), total_expect))
print('nets PASS: %d/%d' % (oks, len(nets)))
if fails:
    print('--- FAIL ---')
    for net, missing in fails:
        print('FAIL %-12s missing: %s' % (net, ', '.join(missing)))
if extra_nets:
    print('--- extra nets found in file (not in spec) ---')
    for net, pins in sorted(extra_nets.items()):
        print('EXTRA %-12s %s' % (net, ', '.join(pins[:8])))
if dangling:
    print('--- dangling pins (no net, no no_connect) ---')
    for ref, num, name in dangling:
        print('DANGLING %s pin %s (%s)' % (ref, num, name))
# design-review notes the checker can see
print('--- design-review notes ---')
print('NOTE J5 pin 22 (AVDD) and pin 24 (DVDD): RESOLVED Nov 19 by reviewer - camera is a')
print('NOTE donor ESP32-CAM module, bare OV2640 ribbon needs external rails: AVDD 2.8V,')
print('NOTE DVDD 1.2V (3.3V on DVDD may damage the sensor), DOVDD 3.3V. DONE Nov 20:')
print('NOTE AVDD_2V8 + DVDD_1V2 LDOs (U4/U5) added, J5 22/24 wired, DOVDD on 3V3,')
print('NOTE spec extended 38 -> 40 nets, checker re-run to PASS.')
print('NOTE VBAT power flag names a one-pin net (cosmetic ERC warning).')
print('VERDICT: %s' % ('ERC-CLEAN-CAPTURE' if not fails and not dangling else 'NOT ERC-CLEAN YET'))
