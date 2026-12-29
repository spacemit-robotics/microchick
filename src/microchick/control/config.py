"""Wiring, rates and limits of the robot runtime. Per-robot calibration (signs, offsets, IMU mounting, pad buttons,
serial ports) is state/calib.json, written by src/microchick/calibration/check.py."""
import math

# Damiao motors: name, slave CAN id (commands), master id (feedback). Set them with Damiao's 调试助手 (Windows,
# USB2CAN in UART mode on the motor's 3-pin debug lead) before the first run; all on one bus at 1 Mbps, MIT mode.
MOTORS = [("hip_l", 0x01, 0x11), ("hip_r", 0x02, 0x12), ("wheel_l", 0x03, 0x13), ("wheel_r", 0x04, 0x14)]
HIPS, WHEELS = ("hip_l", "hip_r"), ("wheel_l", "wheel_r")

IO_HZ = 200                 # motor command resend + feedback rate; the policy runs every POLICY_EVERY ticks
POLICY_EVERY = 2            # -> 100 Hz, the training rate
IMU_INTERVAL_MS = 5         # gyro + quaternion at 200 Hz (500 Hz = 1000 frames / s to parse in Python on the K1)

# Default manual limits at full stick deflection.
VX_LIM, WZ_LIM = 0.3, 1.0
H_LO, H_HI, H_STEP = 0.12, 0.17, 0.005  # Height bounds and increment (m).
THRUST_T0, THRUST_WAIT, THRUST_PERIOD = 8.0, 4.0, 9.0   # s: first thrust cycle after RUN, low before the thrust, cycle
AIR_ARM_S = 1.0                                 # s after a thrust in which the airborne rule may act
AIR_LOAD_OFF, AIR_LOAD_ON, AIR_ON_TICKS = 0.1, 0.2, 2   # N m (both hips): airborne below, landed above for this many ticks (
AIR_LOAD_EACH, AIR_LOAD_SURE = 0.1, 1.0  # Landing thresholds in N m for individual hips.
AIR_KD = 0.002  # Wheel damping in flight (N m s/rad). Limit gain to avoid oscillation with delayed feedback.
THRUST_HOLD = 0.5                               # s after a thrust the hips stay on the height table before the policy has them again
THRUST_V_MAX, THRUST_FF_MAX = 0.6, 20.0  # Maximum forward command (m/s) and hip feedforward speed (rad/s).
# jump plan (run.py --jump): the push = the hip drives' own spring to the angle of H_HI
JUMP_KD = 0.05  # Hip damping during push-off (N m s/rad).
JUMP_NEAR, JUMP_PUSH_MAX = 0.05, 0.3            # the push is over this close to the target (rad) or after this long (s)
JUMP_HOLD = 1.5                                 # s from the push: hips on the height table, airborne rule may act
JUMP_KP_MIN, JUMP_KP_MAX = 2.0, 30.0  # Permitted hip stiffness during push-off (N m/rad).
JUMP_WHEELS_OFF = True  # Disable wheel torque during push-off.
JUMP_TUCK_H, JUMP_LAND_H = 0.13, 0.16           # m: legs pulled up to this while rising, stretched to this for the landing 
JUMP_LEG_V = 0.6                                # m/s of the height command in the air (hips ~7.5 rad/s, only the legs to move)
JUMP_V_K = 0.065  # Convert hip speed at take-off to estimated vertical speed (m/rad).
JUMP_TUCK_PART = 0.45                           # of the expected flight: legs go up until then, down after (done well before landing)
JUMP_T_MIN = 0.10                               # s: a shorter expected flight keeps the legs straight
JUMP_OFF_MAX = 0.1                              # s after the push without the airborne flag = no take-off
JUMP_PUSH_MIN = 0.02  # Ignore take-off detections until this many seconds after push-off begins.
JKEY_SETTLE, JKEY_MAX = 0.4, 4.0  # Crouch settling time and maximum wait for a key-triggered jump (s).
JKEY_V_MAX = 0.30  # Default forward command limit during a key-triggered jump (m/s).
JKEY_STEADY, JKEY_DV = 0.6, 0.03  # Minimum stable-command time (s) and allowed drift (m/s).
STOP_V, STOP_ERR = 0.08, 0.03                   # m/s: at rest after a drive = below this (low-passed wheel speed); m: a line in the log when the reference moves by more 
JKEY_V_SLACK = 0.15                             # m/s: ... nor when the wheels show more than JKEY_V_MAX + this 
# Maximum selectable jump speed, cancellation margin, and take-off tolerance (m/s).
JKEY_V_TOP, JKEY_V_OVER, JKEY_V_NEAR = 1.0, 0.30, 0.10
JKEY_VSTEADY, JKEY_DVM = 0.4, 0.15  # Window (s) and maximum measured speed range (m/s) before take-off.
JKEY_DV_OFF = 0.2  # Cancel a pending jump after this much change in commanded speed (m/s).
JKEY_FWD_W = 2.0                                # rad/s: a key jump with a wheel faster than this (0.065 m/s) counts as driving 
JUMP_RUNUP, JUMP_RUNOUT = 1.5, 0.8              # s: a KP@VX jump drives at VX from this long before the push to this long after
AIR_FRIC, AIR_FRIC_W = 0.011, 1.0               # N m against the wheel's friction while it is held at a speed above this (rad/s)
AIR_PITCH_KP, AIR_PITCH_KD = 1.0, 0.08          # N m per rad / per rad/s on each wheel in a jump's flight: the wheels as reaction wheels
                                                # hold the body at its pitch from before the push (0 = off: wheels held at their speed) 
AIR_PITCH_TAU, AIR_PITCH_W = 0.10, 80.0         # N m at most for that; no more of it on a wheel beyond this speed, rad/s 
AIR_PITCH_FWD = 1.0                             # 1 = the pitch hold also in a jump that left the ground driving (else the wheels keep their speed)
JUMP_PUSH_TAU = 0.0                             # N m on each wheel during the push while the wheels carry (+ = forward = body nose up)
# Speed-dependent wheel torque during push-off, in N m per m/s and N m.
JUMP_PUSH_TAU_V, JUMP_PUSH_TAU_MAX = 0.036, 0.015
AIR_SPIN_T = 0.0  # Seconds before touchdown to restore wheel speed. Zero keeps pitch hold until landing.
AIR_SPIN_KD, AIR_SPIN_TAU = 0.004, 0.2  # Wheel speed damping (N m s/rad) and torque limit (N m).
AIR_PITCH_AVG = 3  # Number of gyro samples in the pitch rate average.
AIR_PITCH_LP = 0.01                             # per tick: low-pass (0.5 s) of the pitch on the ground = the pitch to hold in the air
AIR_W_LP = 0.1                                  # per tick: low-pass of the wheel speeds (50 ms) that the airborne rule holds
JUMP_LAND_KP, JUMP_LAND_KD = 6.0, 0.15          # hip drives while waiting for the ground and giving way under the landing 
JUMP_AIR_KP, JUMP_AIR_KD = 6.0, 0.15  # Hip gains in flight. Limit stiffness to avoid oscillation with unloaded legs.
JUMP_READY = 0.07  # Lead time for the legs to extend and settle before touchdown (s).
JUMP_TURN_MIN = 0.02                            # s of pulling up worth doing; less = legs stay
JUMP_DOWN_W = 3.0                               # rad/s: a hip extending faster than this is being driven, not carrying
JUMP_TURN_MAX = 0.1                             # s after which a leg counts as down whatever it did
JUMP_SQUAT_MAX = 0.3                            # s on the soft legs after the landing at most (a landing too light to push them in)
JUMP_DOWN_MAX = 0.12                            # s the legs' way down may take before the landing is awaited anyway
JUMP_SINK = 0.06                                # rad the hips must have given way before the end of the sinking is looked for
JUMP_RISE_V = 0.1                               # m/s back up to the stand height after the squat
JUMP_SETTLE = 0.03                              # s after the legs are down before the airborne flag may end (their stop shakes the hips)
JUMP_H_RATE = 100.0                             # m/s: the height command goes to H_HI at once when the push starts
H_RATE = 0.02                  # m/s: the height command moves to the height asked by the buttons at this rate 

# trips (-> damping, then all motors off)
TILT_TRIP_DEG = 45.0        # RUN; the training env ends an episode at ~53 deg
HOLD_TILT_TRIP_DEG = 60.0   # HOLD (robot held by hand)
START_TILT_MAX_DEG = 20.0   # refuse to switch the motors on beyond this
IMU_STALE_S = 0.025
FB_STALE_S = 0.025
ROTOR_TEMP_MAX = 50         # deg C: PLA legs / hubs sit on the motors
MOS_TEMP_MAX = 75
HIP_MARGIN = 0.15           # rad outside the trained hip range
WHEEL_SPEED_MAX = 1.1 * 1700 * 2 * math.pi / 60
# Estimate wheel speed from angle increments. Motor speed feedback can overestimate motion under load.
WHEEL_SPEED_FROM_ANGLE = True
# Position hold integrates wheel motion relative to the pose at stick release.
WHEEL_R, WHEEL_TRACK = 0.0325, 0.161         # m
HOLD_KP, HOLD_KI = 0.3, 0.08  # Position PI gains in 1/s and 1/s².
HOLD_V, HOLD_XI = 0.15, 0.4                  # limits: speed command (m/s), integral (m s)
HOLD_KP_YAW, HOLD_WZ = 2.0, 0.5              # turn command per rad off (1/s), its limit (rad/s)
YAW_HOLD_VMIN, YAW_HOLD_MAX = 1.5, 0.3  # Heading control with steering centered. Minimum forward speed (m/s), maximum correction (rad/s).
LATE_TRIP_S = 0.02          # one tick this late in RUN = trip
HOLD_RAMP_S = 1.0           # hips from where they are to the stand angle
DAMP_S, DAMP_KD_HIP, DAMP_KD_WHEEL = 0.5, 1.0, 0.02
ESTOP_LOCK_S = 1.0           # s after an e-stop press in which START is ignored (a START already on its way, e.g. a page's 0.5 s hold, must not undo the e-stop)
MOTOR_TIMEOUT_NOTE = "set TIMEOUT in 调试助手 so a motor drops out by itself when commands stop (e.g. 50 ms)"
VX_ACC, WZ_ACC = 1.0, 4.0   # command slew limits (m/s^2, rad/s^2)
VX_TOP, VX_TOP_FAST = 2.0, 4.0   # m/s: --vx-lim takes at most this; the second with a network of FAST_POLICIES and --late-wheel-angles
# Identify the high-speed policy by file content, independent of the path.
FAST_POLICIES = ("c761c27e10cb8fde084e2aca151475c5f850076933ddf555491e94fd4d446dc7",)
V_FOLLOW_FAST = 4.0  # Default speed follower acceleration for the high-speed policy (m/s²).
HOLD_FOLLOW_TRIP = 0.35     # rad between a hip and its HOLD ramp target after HOLD_FOLLOW_GRACE s (wrong sign / offset)
HOLD_FOLLOW_GRACE = 0.3
ENABLE_GRACE_S = 0.1        # motors must report "enabled" this long after the enable frame
# Stand-up bounds for the simulated folded pose. Actual recovery depends on contact geometry and grip.
RISE_PITCH_LO, RISE_PITCH_HI = -55.0, -8.0  # START admission limits (degrees), independent of shell contact geometry.
RISE_ROLL_MAX, RISE_HIP_MIN, RISE_GYRO_MAX = 8.0, 0.2, 20.0   # ... roll (deg), legs folded (rad), lying still (deg/s)
RISE_KP, RISE_TD = 0.7, 0.096                    # N m per wheel per rad of (pitch off balance + TD x pitch rate) while it comes up; TD = sqrt(l / g), s
RISE_BAL_DEG = 13.0                              # balance pitch with the legs folded (model 13.2; + the run's pitch trim)
RISE_KD2, RISE_KV, RISE_VCLIP = 0.035, 0.27, 0.75   # then: damping, N m per m/s of speed (at most this speed) = leans forward and brakes
RISE_KYAW, RISE_DMAX = 0.02, 0.06                # N m per rad/s of turning, between the wheels, at most
RISE_TAU_MAX = 0.45                              # N m per wheel
# Increase the torque budget at TAU_UP from TAU0. After slip, hold TAU_MIN
# until traction recovers and cap torque at SPIN_CUT times the slip torque.
RISE_TAU0, RISE_TAU_UP, RISE_TAU_MIN = 0.12, 1.0, 0.02
RISE_TAU_HOLD = 0.18                             # N m per wheel x tan(angle to the balance pitch) holds the body there (1.14 kg x g x 32.5 mm / 2)
RISE_A_MAX, RISE_SLIP = 8.0, 0.10                  # m/s2 a gripping wheel can give the robot; m/s of rim speed ahead of that = grip lost
RISE_L = 0.06                                    # m: centre of mass above the axle with the legs folded (model)
RISE_SYNC_S = 0.03                               # s without the grip check after the torque has turned round
RISE_SPIN_CUT, RISE_SPIN_HOLD = 0.85, 0.04       # back to this part of the torque that broke the grip, after at most this long at TAU_MIN
RISE_CAP_UP = 0.3                                # N m/s: the ceiling left by a grip loss creeps up again
RISE_NEAR_DEG = 5.0                              # braking (the speed term) starts this far before the balance pitch
RISE_KV_S = 0.15                                 # s over which the speed term comes in when the braking starts
RISE_W_TRIP = 100.0                              # rad/s: wheels this fast during the stand-up = off, and they coast
RISE_HAND_DEG, RISE_HAND_RATE, RISE_HAND_V = 10.0, 150.0, 0.4   # the policy takes over within this of the balance pitch, deg/s, m/s
RISE_HIP_S = 0.3                                 # s: the hips go from where they lie to the folded end of the trained range
RISE_LIFT_S, RISE_LIFT_DEG = 0.40, 10.0          # not this far up by then (from the moment the wheels start) = no grip: motors off
RISE_BACK_DEG = 6.0                              # tipped further back by this = motors off
RISE_MAX_S = 2.0                                 # no hand-over by then = motors off (simulator: 0.5-1.0 s)
START_HIP_SLACK = 0.3       # rad outside the trained hip range still accepted at START (legs hanging / folded)
IDLE_REFRESH_EVERY = 10     # IDLE: ask each motor for feedback every 10 ticks (20 Hz)
IDLE_STALE_S = 0.2
ROLL_TRIP_DEG, ROLL_TRIP_S = 10.0, 0.3  # Maximum sustained roll in RUN on flat ground (degrees, s).

# Worst-case policy latency limit before enabling motors. Reserve time in each 5 ms tick for I/O.
POLICY_MAX_MS = 3.5
