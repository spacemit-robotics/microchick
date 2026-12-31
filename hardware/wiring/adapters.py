"""Motor adapter and connector envelopes in the hip frame (mm)."""

# Illustrative outline for the K1 converter under the rear left of the tray.
# This is a visual landmark, not a measured enclosure or mounting footprint.
BUCK = (-36.5, -24.5, 5.0, 23.0, 62.8, 67.8)

# Damiao adapter board 28 x 19 mm (measured with a ruler), ~8 thick. One short edge: SH1.0 8P + 3P to the motor;
# the other short
# edge: right-angle XT30 + GH1.25 2P CAN; one long edge: GH1.25 3P debug + two solder pads H / L. Cables leave both
# short edges, so the long axis lies along x. Both boards on a given
# side face the same way. The layer determines position, not the motor ID.
BL, BW, BT = 28.0, 19.0, 8.0
X0, Z0 = -22.0, 33.0
PLUG, CABLE = 28.0, 12.0  # XT30 plug + wire bend beyond the edge; SH1.0 plug + cable bend


def board(side, layer):
    """-> (pcb box, xt30+plug box, motor cable box); side +1 left / -1 right; layer 0 inner, 1 outer."""
    ya = (3.0 if side > 0 else 6.0) + layer * BT
    y0, y1 = (ya, ya + BT) if side > 0 else (-ya - BT, -ya)
    pcb = (X0, X0 + BL, y0, y1, Z0, Z0 + BW)
    zc = Z0 + BW / 2
    if side < 0:  # right: XT30 to the front, motor cable to the rear
        xt = (X0 + BL - 12, X0 + BL + PLUG, y0 + 1.6, y1 - 1.0, zc - 8.5, zc + 2.0)
        cab = (X0 - CABLE, X0 + 4, y0 + 1.6, y0 + 4.6, zc - 6, zc + 6)
    else:  # left: XT30 to the rear, motor cable to the front
        xt = (X0 - PLUG, X0 + 12, y0 + 1.6, y1 - 1.0, zc - 2.0, zc + 8.5)
        cab = (X0 + BL - 4, X0 + BL + CABLE, y0 + 1.6, y0 + 4.6, zc - 6, zc + 6)
    return pcb, xt, cab
