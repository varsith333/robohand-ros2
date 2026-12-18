#!/bin/bash
source /opt/ros/lyrical/setup.bash
source ~/robohand_ws/install/setup.bash

python3 - << 'EOF'
import math

yaml_path = '/home/varsith/robohand_ws/maps/route_ab.yaml'
meta = {}
for line in open(yaml_path):
    if ':' in line:
        k, v = line.split(':', 1); meta[k.strip()] = v.strip()
img = yaml_path.replace('.yaml', '.pgm')
with open(img, 'rb') as f:
    assert f.readline().strip() == b'P5'
    l = f.readline()
    while l.startswith(b'#'): l = f.readline()
    W, H = map(int, l.split()); maxv = int(f.readline())
    px = bytearray(f.read(W*H))
ox, oy = [float(x) for x in meta['origin'][1:-1].split(',')[:2]]
res = float(meta['resolution'])

def g(mx, my): return px[(H-1-my)*W + mx]
def occ(mx, my): return 0 <= mx < W and 0 <= my < H and px[(H-1-my)*W+mx] < 50
def w2c(wx, wy): return int((wx-ox)/res), int((wy-oy)/res)

def nearest_occ(wx, wy, exclude_r=0.0):
    cx, cy = w2c(wx, wy)
    best = 1e9
    for my in range(max(0,cy-40), min(H,cy+41)):
        for mx in range(max(0,cx-40), min(W,cx+41)):
            if occ(mx,my):
                d = math.hypot(mx-cx, my-cy)*res
                if d >= exclude_r and d < best: best = d
    return best

# 1. occupied cells near origin
print('=== static occupied cells within 0.7 m of START (0,0) ===')
cx, cy = w2c(0,0)
near = []
for my in range(max(0,cy-14), min(H,cy+15)):
    for mx in range(max(0,cx-14), min(W,cx+15)):
        if occ(mx,my):
            wx, wy = ox+mx*res, oy+my*res
            near.append((math.hypot(wx,wy), wx, wy))
near.sort()
for d, wx, wy in near[:12]: print(f'  dist={d:.3f} m  at ({wx:.3f}, {wy:.3f})')
print(f'  total: {len(near)}   nearest = {nearest_occ(0,0):.3f} m')

# 2. corridor S->G: occupied within 0.35 m of line (excluding roadblock zone)
print('=== corridor (0,0)->(3,-2): occupied cells within 0.35 m of line ===')
cnt = 0
for t in [i/60 for i in range(61)]:
    lx, ly = 3.0*t, -2.0*t
    if math.hypot(lx-0.9, ly+0.6) < 0.7: continue  # roadblock itself
    mx, my = w2c(lx, ly)
    for myy in range(my-7, my+8):
        for mxx in range(mx-7, mx+8):
            if occ(mxx,myy):
                wx, wy = ox+mxx*res, oy+myy*res
                # distance to line segment
                px_, py_ = wx, wy
                tt = max(0, min(1, (px_*3 + py_*(-2))/13))
                d = math.hypot(px_-3*tt, py_+2*tt)
                if d < 0.35 and math.hypot(wx-0.9, wy+0.6) > 0.7:
                    cnt += 1
                    if cnt <= 10: print(f'  ({wx:.2f},{wy:.2f}) d_line={d:.2f}')
print(f'  total corridor-artifact cells: {cnt}')

# 3. isolated occupied cells map-wide (<=1 occupied 8-neighbor)
iso = 0; occ_total = 0
for my in range(H):
    for mx in range(W):
        if occ(mx,my):
            occ_total += 1
            n = sum(1 for dy in (-1,0,1) for dx in (-1,0,1)
                    if (dx or dy) and occ(mx+dx,my+dy))
            if n <= 1: iso += 1
print(f'=== map: {occ_total} occupied, {iso} isolated (<=1 neighbor) ===')

# 4. roadblock cluster (0.9,-0.6): cells within 0.4 m + neighbor stats
rb = []
mx0, my0 = w2c(0.9,-0.6)
for my in range(max(0,my0-8), min(H,my0+9)):
    for mx in range(max(0,mx0-8), min(W,mx0+9)):
        if occ(mx,my):
            wx, wy = ox+mx*res, oy+my*res
            n = sum(1 for dy in (-1,0,1) for dx in (-1,0,1) if (dx or dy) and occ(mx+dx,my+dy))
            rb.append((wx,wy,n))
print(f'=== roadblock zone: {len(rb)} occupied cells (neighbors: {[n for _,_,n in rb]}) ===')
print(f'  nearest occupied to goal(3,-2): {nearest_occ(3,-2):.3f} m')

# ===== DESPECKLE: remove occupied cells with <=1 neighbor, 2 passes =====
removed = 0
for it in range(2):
    kill = []
    for my in range(H):
        for mx in range(W):
            if occ(mx,my):
                n = sum(1 for dy in (-1,0,1) for dx in (-1,0,1)
                        if (dx or dy) and occ(mx+dx,my+dy))
                if n <= 1: kill.append((mx,my))
    for mx,my in kill:
        px[(H-1-my)*W+mx] = 254   # free
    removed += len(kill)
    print(f'pass {it+1}: removed {len(kill)} cells')

print(f'=== AFTER: nearest occupied to START = {nearest_occ(0,0):.3f} m, to GOAL = {nearest_occ(3,-2):.3f} m ===')
iso2 = 0; occ2 = 0
for my in range(H):
    for mx in range(W):
        if occ(mx,my):
            occ2 += 1
            n = sum(1 for dy in (-1,0,1) for dx in (-1,0,1) if (dx or dy) and occ(mx+dx,my+dy))
            if n <= 1: iso2 += 1
print(f'  occupied {occ_total} -> {occ2}, isolated {iso} -> {iso2}')
# roadblock survival
rb2 = sum(1 for wx,wy,n in rb if occ(*w2c(wx,wy)))
print(f'  roadblock cells surviving: {rb2}/{len(rb)}')
# wall survival spot check: count occupied in outer band (walls at +-8)
band = sum(1 for my in range(H) for mx in range(W)
           if occ(mx,my) and (abs(ox+mx*res) > 7.5 or abs(oy+my*res) > 7.5))
print(f'  wall-band occupied cells: {band}')

# write cleaned map
out_pgm = '/home/varsith/robohand_ws/maps/route_ab_clean.pgm'
out_yaml = '/home/varsith/robohand_ws/maps/route_ab_clean.yaml'
with open(out_pgm, 'wb') as f:
    f.write(b'P5\n%d %d\n255\n' % (W, H)); f.write(bytes(px))
import re
txt = open(yaml_path).read()
txt = txt.replace('route_ab.pgm', 'route_ab_clean.pgm')
open(out_yaml, 'w').write(txt)
print(f'wrote {out_pgm} and {out_yaml}')
EOF
echo "DESPECKLE_DONE"
