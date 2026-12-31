"""K1 raised by d + 100x50x10 speaker-mic on the USB / RJ45 tops vs the egg shell (inner surface) and the eye parts.
Read-only. Port numbers from the official MUSE Pi Pro drawing (ports 3 mm past the PCB edge)."""
import math
import numpy as np
from microchick import geometry as P
from wlib import load_stl
cx, cz = P.EGG_C[0], P.EGG_C[2]
rx, rz = P.EGG_R[0] - P.SHELL_T, P.EGG_R[2] - P.SHELL_T
print("egg centre", P.EGG_C, "outer radii", P.EGG_R, "shell", P.SHELL_T, "z split", getattr(P, "Z_SPLIT", None))
def gap(p):   # approx distance inside the inner surface (>0 inside), along the radial direction
    x, y, z = p
    k = math.sqrt(((x - cx) / rx) ** 2 + (y / rx) ** 2 + ((z - cz) / rz) ** 2)
    return (1 - k) * min(rx, rz) if k > 0 else 99
def box_pts(b, n=9):
    xs, ys, zs = (np.linspace(b[2*i], b[2*i+1], n) for i in range(3))
    return [(x, y, z) for x in xs for y in ys for z in zs]
eyes = {}
for nm in ("eye_holder_l", "eye_holder_r", "eye_lcd_l", "eye_lcd_r", "camera", "speaker_mic"):
    v = load_stl(nm).reshape(-1, 3)
    eyes[nm] = (v.min(0), v.max(0))
    print("%-13s bbox %s .. %s" % (nm, v.min(0).round(1), v.max(0).round(1)))
PCB, YF = 76.6, 45.5
for d in (0, 3, 7):
    z0 = PCB + d
    items = {
        "K1 board + parts": (-35, 21, -42.5, 42.5, z0 - 1.6, z0 + 16),
        "RJ45 (front-left)": (21 - 10.2 - 8, 21 - 10.2 + 8, 25, YF, z0, z0 + 13.5),
        "USB lower row, 90deg plugs": (-35, 1, YF, YF + 13, z0, z0 + 8),
        "USB upper row, 90deg plugs": (-35, 1, YF, YF + 13, z0 + 8, z0 + 16),
        "USB-C power 90deg": (21, 36, -31.3 - 7, -31.3 + 7, z0 - 6, z0 + 6),
    }
    top = z0 + 16
    for tag, b in (("speaker 100(y)x50(x) centred x -15", (-40, 10, -50, 50, top, top + 10)),
                   ("speaker 100(y)x50(x) on board x -7", (-32, 18, -50, 50, top, top + 10)),
                   ("speaker 100(x)x50(y) centred x -15", (-65, 35, -25, 25, top, top + 10))):
        items[tag] = b
    print("\n== K1 raised %d mm (PCB top z %.1f) ==" % (d, z0))
    for k, b in items.items():
        g = min(gap(p) for p in box_pts(b))
        hit = [n for n, (lo, hi) in eyes.items() if n != "speaker_mic" and
               all(lo[i] < b[2*i+1] and hi[i] > b[2*i] for i in range(3))]
        print("  %-38s min gap to shell %6.1f mm %s" % (k, g, ("; overlaps bbox of " + ", ".join(hit)) if hit else ""))
    # egg top growth needed for the speaker slab centred at x -15 (keep rx, stretch rz) with 1 mm clearance
    hd = math.hypot(25, 50) + 1.0
    need = (top + 10 - cz) / math.sqrt(1 - (hd / rx) ** 2)
    print("  speaker flat on top needs inner rz >= %.1f (now %.1f): +%.1f mm on the head top" % (need, rz, need - rz))
