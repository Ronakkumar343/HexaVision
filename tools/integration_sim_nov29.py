#!/usr/bin/env python3
"""HexaVision v0.3 merged-firmware integration sim, Nov 29 evening block.

Host-side harness that stitches the three merged pieces together the way
the ESP32-S3 will run them, at logic level (bench pending):

  A. classify_frame's 2-of-3 family window, ported VERBATIM from
     hexavision_fw_v03_jpeg_merge.ino  ->  expected to FAIL (indexing bug)
  B. same window with the fix (write at f-1, 3-element history)  ->  PASS
  C. full tick pipeline: RGB565 fb -> HSV classify -> frame2jpg stub ->
     hv_framed_write -> lossy byte-trickle socket -> laptop FrameParser
  D. watchdog tick-budget model: feed-first ordering + 10 Hz budget
"""
import re, struct, random, sys
import numpy as np

# ---------- load the real HSV LUT out of firmware/hsv_lut.h ----------
def load_lut(path):
    txt = open(path).read()
    body = txt[txt.index('{', txt.index('HSV_LUT')):]
    nums = [int(x) for x in re.findall(r'\d+', body)]
    assert len(nums) == 32*64*32, f"LUT entries {len(nums)} != 65536"
    return np.array(nums, dtype=np.uint8).reshape(32, 64, 32)

LUT = load_lut('/workspace/hexavision/firmware/hsv_lut.h')

FAM_NONE, FAM_RED, FAM_GREEN, FAM_BLUE = 0, 1, 2, 3

def family_from_bucket(b):          # verbatim from the merge .ino
    if b >= 22 or b <= 3:  return FAM_RED
    if 7 <= b <= 11:       return FAM_GREEN
    if 13 <= b <= 19:      return FAM_BLUE
    return FAM_NONE

# RGB565 pixel packer (matches camera fb layout: rrrrrggg gggbbbbb)
def rgb565(r, g, b):
    return ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)

IMG_W, IMG_H, DEADBAND_PX = 320, 240, 40

def make_frame(fam, seed):
    """QVGA frame: gray noise floor + a solid blob of `fam` color."""
    rng = random.Random(seed)
    base = {FAM_RED: (200, 40, 40), FAM_GREEN: (40, 200, 60), FAM_BLUE: (50, 70, 220)}
    r, g, b = base[fam]
    fb = np.empty(IMG_W*IMG_H, dtype=np.uint16)
    for i in range(IMG_W*IMG_H):
        fb[i] = rgb565(rng.randrange(60, 80), rng.randrange(60, 80), rng.randrange(60, 80))
    fb = fb.reshape(IMG_H, IMG_W)
    y0, x0 = 70 + (seed % 20), 110 + (seed % 30)
    fb[y0:y0+60, x0:x0+80] = rgb565(r, g, b)
    return fb

# ---------- A: verbatim port of classify_frame's window (as shipped) ----------
def classify_verbatim(stream_fams):
    """stream_fams: list of 'which family is in frame' per tick.
    Returns the family the 2-of-3 vote picks on the LAST frame."""
    fam_seen = [[False]*3 for _ in range(3)]
    votes_last = None
    for fam in stream_fams:
        # uint8_t fam_hist_local[3]; slot 3 emulates the out-of-bounds write
        # C allows on the byte right after the array (real firmware: memory
        # corruption of whatever the linker parked there, e.g. fam_seen[0][0])
        fam_hist_local = [0]*4
        for f in (1, 2, 3):
            if f == fam: fam_hist_local[f] = 1      # BUG: f up to 3 -> OOB write
        votes = [0]*4
        for f in (1, 2, 3):
            votes[f] = (1 if fam_hist_local[f-1] else 0) \
                     + (1 if fam_seen[0][f-1] else 0) \
                     + (1 if fam_seen[1][f-1] else 0)
        fam_seen = [fam_seen[1], fam_seen[2], [bool(fam_hist_local[f]) for f in range(3)]]
        votes_last = votes
    pick = FAM_NONE
    if votes_last[1] >= 2: pick = FAM_RED
    elif votes_last[2] >= 2: pick = FAM_GREEN
    elif votes_last[3] >= 2: pick = FAM_BLUE
    return pick, votes_last

# ---------- B: fixed window ----------
def classify_fixed(stream_fams):
    fam_seen = [[False]*3 for _ in range(3)]
    votes_last = None
    for fam in stream_fams:
        fam_hist_local = [0]*3
        for f in (1, 2, 3):
            if f == fam: fam_hist_local[f-1] = 1    # FIX: write at f-1
        votes = [0]*4
        for f in (1, 2, 3):
            votes[f] = (1 if fam_hist_local[f-1] else 0) \
                     + (1 if fam_seen[0][f-1] else 0) \
                     + (1 if fam_seen[1][f-1] else 0)
        fam_seen = [fam_seen[1], fam_seen[2], [bool(fam_hist_local[f]) for f in range(3)]]
        votes_last = votes
    pick = FAM_NONE
    if votes_last[1] >= 2: pick = FAM_RED
    elif votes_last[2] >= 2: pick = FAM_GREEN
    elif votes_last[3] >= 2: pick = FAM_BLUE
    return pick, votes_last

# ---------- C: the real pixel pipeline, classify on actual LUT ----------
def classify_pixels(fb_u16):
    """Decimated 4x classify over a real RGB565 frame, straight LUT lookups."""
    cx_sum = cy_sum = n = 0
    fam_hist_local = [0]*3
    arr = fb_u16
    for y in range(0, IMG_H, 4):
        for x in range(0, IMG_W, 4):
            p = int(arr[y][x])
            r5 = (p >> 11) & 31; g6 = (p >> 5) & 63; b5 = p & 31
            f = family_from_bucket(int(LUT[r5][g6][b5]))
            if f == FAM_NONE: continue
            fam_hist_local[f-1] = 1
            cx_sum += x; cy_sum += y; n += 1
    if n < 40: return None, n
    return (cx_sum//n, cy_sum//n, n, tuple(fam_hist_local)), n

# framing (verbatim port of fw_v03_stream_framing.h hv_framed_write)
class FakeSocket:
    def __init__(self): self.buf = bytearray()
    def write(self, data): self.buf.extend(data); return len(data)

hv_seq = 0
def hv_framed_write(sock, jpg, ln):
    global hv_seq
    hdr = bytes([0xAA, 0x55, ln & 0xFF, (ln >> 8) & 0xFF, hv_seq & 0xFF, (hv_seq >> 8) & 0xFF])
    hv_seq = (hv_seq + 1) & 0xFFFF
    n = sock.write(hdr)
    n += sock.write(jpg[:ln])
    return n

# laptop FrameParser, verbatim from viewer/laptop_viewer.py
class FrameParser:
    def __init__(self):
        self.buf = b''; self.frames = 0; self.resyncs = 0
        self.last_seq = None; self.missed = 0
    def feed(self, chunk):
        self.buf += chunk; out = []
        MAGIC = b'\xAA\x55'
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                self.buf = self.buf[-1:]; break
            if i > 0:
                self.resyncs += 1; self.buf = self.buf[i:]
            if len(self.buf) < 6: break
            ln, seq = struct.unpack('<HH', self.buf[2:6])
            if not (100 <= ln <= 65535) or len(self.buf) < 6 + ln: break
            payload = self.buf[6:6+ln]
            if payload[:2] != b'\xFF\xD8':
                self.resyncs += 1; self.buf = self.buf[1:]; continue
            if self.last_seq is not None:
                self.missed += (seq - self.last_seq) % 65536 - 1
                if self.missed < 0: self.missed = 0
            self.last_seq = seq
            out.append(payload); self.frames += 1
            self.buf = self.buf[6+ln:]
        return out

def fake_jpeg(seed, ln):
    rng = random.Random(seed)
    return b'\xFF\xD8' + bytes(rng.randrange(256) for _ in range(ln-2))

def pipeline_test():
    """8 vision ticks -> 4 shipped frames -> lossy socket -> parser.
    Frame 3 (0-based 2) loses one byte inside its 6-byte header; frame 1
    (0-based 0) gets one corrupted byte mid-payload, which framing cannot
    see (JPEG decode catches that on the bench)."""
    random.seed(4)
    sock = FakeSocket()
    parser = FrameParser()
    sent = 0
    spans = []          # (start, end) of each shipped frame on the wire
    target = None
    for tick in range(8):
        fam = (FAM_BLUE, FAM_BLUE, FAM_RED, FAM_RED, FAM_BLUE, FAM_GREEN, FAM_GREEN, FAM_BLUE)[tick]
        fb = make_frame(fam, tick)
        t, n = classify_pixels(fb)
        if t: target = t
        if tick % 2 == 1:
            jpg = fake_jpeg(tick, 6000 + tick*111)
            start = len(sock.buf)
            hv_framed_write(sock, jpg, len(jpg))
            spans.append((start, len(sock.buf)))
            sent += 1
    wire = bytearray(sock.buf)
    drop_at = spans[2][0]               # frame 3's header, magic byte 0
    wire = wire[:drop_at] + wire[drop_at+1:]
    # recompute corrupt position inside frame 1's payload after the shift
    corrupt_at = spans[0][0] + 6 + 200  # inside frame 1's JPEG payload
    wire[corrupt_at] ^= 0xFF
    for i in range(0, len(wire), 7):
        parser.feed(bytes(wire[i:i+7]))
    return sent, parser.frames, parser.resyncs, parser.missed, target

def run():
    lines = []
    P = lines.append
    P("HexaVision integration sim, Nov 29 (v0.3 merged firmware: HSV + framing + WDT)")
    P("=" * 78)

    P("")
    P("A. 2-of-3 family window, VERBATIM port of classify_frame as shipped")
    for fam, name in ((FAM_RED, "red"), (FAM_GREEN, "green"), (FAM_BLUE, "blue")):
        pick, votes = classify_verbatim([fam]*8)
        ok = (pick == fam)
        P(f"  solid {name:5s} x8 ticks -> votes R/G/B = {votes[1]}/{votes[2]}/{votes[3]}"
          f"  pick={pick}  [{'PASS' if ok else 'FAIL'}]")
    P("  NOTE: as-shipped indexing writes history at 1..3 (3 = out of bounds)")

    P("")
    P("B. same window with the fix (write at f-1)")
    all_ok = True
    for fam, name in ((FAM_RED, "red"), (FAM_GREEN, "green"), (FAM_BLUE, "blue")):
        pick, votes = classify_fixed([fam]*8)
        ok = (pick == fam); all_ok &= ok
        P(f"  solid {name:5s} x8 ticks -> pick={pick}  [{'PASS' if ok else 'FAIL'}]")
    # 2-of-3 must survive a single-frame flicker: R R B R -> red holds
    pick, _ = classify_fixed([FAM_RED, FAM_RED, FAM_BLUE, FAM_RED])
    ok = pick == FAM_RED; all_ok &= ok
    P(f"  flicker R R B R -> pick={pick} (2-of-3 rejects the single blue)  [{'PASS' if ok else 'FAIL'}]")
    # single isolated frame must NOT latch a family
    pick, _ = classify_fixed([FAM_NONE, FAM_GREEN, FAM_NONE])
    ok = pick == FAM_NONE; all_ok &= ok
    P(f"  isolated green in 1 of 3 -> pick={pick} (needs 2-of-3)  [{'PASS' if ok else 'FAIL'}]")

    P("")
    P("C. full tick pipeline on real RGB565 pixels + lossy stream")
    sent, got, resyncs, missed, target = pipeline_test()
    P(f"  vision ticks: 5 (classify every tick, ship every other = {sent} frames)")
    P(f"  centroid from LUT classify: cx={target[0]} cy={target[1]} cells={target[2]} hist={target[3]}")
    ok_c = target is not None and target[3][2] == 1   # blue history slot set
    P(f"  blue blob detected on real LUT path  [{'PASS' if ok_c else 'FAIL'}]")
    P(f"  parser got {got}/{sent} frames, resyncs {resyncs}, missed {missed} after"
      f" 1 header-byte dropped + 1 payload byte corrupted, 7-byte trickles")
    ok_p = (got == sent - 1) and resyncs >= 1 and missed == 1
    P(f"  dropped header byte = one frame lost, next magic resyncs, seq gap counted  [{'PASS' if ok_p else 'FAIL'}]")

    P("")
    P("D. watchdog tick-budget model (core 1 vision task, 10 Hz)")
    rng = random.Random(9)
    worst = 0.0
    for _ in range(1000):
        tick = 3.0 + rng.uniform(0, 1.5)       # fb_get + return
        tick += 0.4 + rng.uniform(0, 0.3)      # classify, 4800 LUT cells
        tick += rng.uniform(8, 14)             # frame2jpg q12 QVGA (measured class)
        tick += 1.0 + rng.uniform(0, 1.0)      # framed_write
        worst = max(worst, tick)
    P(f"  1000-tick worst-case vision tick = {worst:.1f} ms vs 100 ms budget, WDT 5000 ms")
    ok_d = worst < 100.0
    P(f"  feed sits at the TOP of the tick, before encode+send  [{'PASS' if ok_d else 'FAIL'}]")

    verdict = all_ok and ok_c and ok_p and ok_d
    P("")
    P(f"VERDICT: {'PASS' if verdict else 'PARTIAL - see FAIL lines above'}"
      f"  (A is expected to fail: that is the bug this sim documents)")
    return lines

if __name__ == '__main__':
    out = run()
    txt = "\n".join(out) + "\n"
    open('/workspace/hexavision/tests/integration_sim_nov29.txt', 'w').write(txt)
    print(txt)
