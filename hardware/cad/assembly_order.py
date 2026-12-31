"""Assembly order shared by the fastener and path checks: (step, part-name prefixes) in install order.
Sub-assemblies built on the bench list their own parts."""
ORDER = [
    ("chassis halves", ["chassis_l", "j3507_l", "j3507_plug_l", "chassis_r", "j3507_r", "j3507_plug_r"]),
    ("join halves", []),
    ("chassis fit-out", ["imu_dm_l1", "usb_c_imu_plug"]),
    ("speaker", ["speaker_mic"]),  # under the IMU screw heads: after the IMU
    (
        "body",
        [
            "shell_lower",
            "power_button",
            "eye_holder",
            "eye_lcd",
            "camera",
            "beak",
            "battery_6s850",
            "battery_strap",
            "buck_switch_xt30",
            "magnet_hatch",
            "steel_disc_hatch",
            "tail_hatch",
        ],
    ),
    ("head tray", ["usb_can", "head_tray", "magnet_post"]),  # USB-CAN taped under the tray first
    ("K1", ["k1_muse_pi_pro"]),
    (
        "legs",
        ["pocket_", "thigh_", "link_", "pin_u_", "washer_u_", "calf_", "h3510_", "hub_", "tyre_", "pin_k_", "pin_c_"],
    ),
    ("wings", ["wing_"]),
    ("cap", ["shell_upper", "magnet_head", "tuft"]),
]
BENCH = {   # what is on the bench when a sub-assembly fastener goes in
    "chassis halves": ["chassis_l", "j3507_l", "j3507_plug_l"],
    "wheel module": ["calf_l", "h3510_stator_l", "h3510_plug_l", "h3510_rotor_l", "hub_l"],
}


def step_index(step):
    return [s for s, _ in ORDER].index(step)


def installed_by(names, step):
    """parts in place when a fastener of 'step' goes in (that step's own parts included)."""
    if step in BENCH:
        return [n for n in names if any(n.startswith(p) for p in BENCH[step])]
    k = step_index(step)
    pre = [p for s, ps in ORDER[:k + 1] for p in ps]
    return [n for n in names if any(n.startswith(p) for p in pre)]


def unplaced(names):
    return [n for n in names if not any(n.startswith(p) for s, ps in ORDER for p in ps)]
