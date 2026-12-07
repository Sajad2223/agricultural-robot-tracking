#!/usr/bin/env python3
# =============================================================================
#  ACC 2027 - THE ONE CONFIGURATION FILE
#
#  Every tunable constant of the hardware stack lives here and NOWHERE else.
#  acc_robot.py pulls the whole block in with `from acc_config import *`, and
#  the per-experiment drivers exp_E0.py .. exp_E4.py read it through
#  acc_robot, so a value changed here changes it for all five experiments at
#  once. Nothing in this file is computed and nothing in it is imported: it is
#  literals only, so it can be read, diffed and pasted into without running
#  anything.
#
#  Two things to know before editing:
#
#    * Per-run overrides still work and do NOT need this file touched:
#          python3 exp_E1.py --batch --set PAYLOAD_KG=60 --set MODE=baseline
#      An override rebinds the name inside acc_robot for that process only.
#
#    * READ EVERY VALUE THROUGH acc_robot, never through acc_config. Inside
#      the engine that is automatic - the star import makes these acc_robot's
#      own globals, and --set, _use_paper() and _bounds() rebind them there.
#      In an experiment file that means `A.PAYLOAD_KG`, not
#      `acc_config.PAYLOAD_KG`: the latter is the file's value and will not
#      see an override.
#
#  The section headings below are unchanged from the single-file version, so
#  anything the acc_robot.py header comment says about a constant still points
#  here. See that header for the DWM1001, IMU and anchor-placement notes.
# =============================================================================
"""ACC 2027 configuration: every constant the hardware stack can be tuned by."""

# #############################################################################
# #                                                                           #
# #   CONFIGURATION - everything you may need to change is in this file       #
# #   Override any of it per run with:  --set NAME=value                      #
# #                                                                           #
# #############################################################################

# --- platform geometry and mass (paper Table I) ------------------------------
FRONT_WHEEL_TYPE = "caster"   # "caster" or "fixed"  <- SETTLE THIS FIRST
# MEASURED ON UGV1, 2026-09-07. The tape reads inches; every constant here is
# the SI conversion, with the inches left in the comment so a number can be
# re-checked without redoing the arithmetic (1 in = 0.0254 m, exactly).
M0        = 74.0        # bare robot mass                                 [kg]
                        # WEIGHED 2026-09-08, `calib mass`: 37.0 kg under the
                        # rear axle and 37.0 kg under the front, each with the
                        # other end on a block of equal height. The 70 kg used
                        # while this file was being written was an estimate.
I0        = 2.282       # yaw inertia about the robot CoM             [kg m^2]
                        # Set 2026-09-09, replacing the 1.15 measured on
                        # 2026-09-08 (which itself replaced a 7.5 guess). It
                        # gives Ibar = I0 + M0*A0^2 = 2.282 + 8.07 = 10.35 at
                        # 0 kg.
                        # STILL WORTH ONE MORE LOOK BEFORE THE PAPER GOES OUT.
                        # 2.282 kg m^2 on a 74 kg robot is a radius of
                        # gyration of sqrt(2.282/74) = 0.176 m, and this
                        # machine is 1.21 m across the rear axle. The two rear
                        # wheels ALONE, at 0.603 m out, contribute
                        # 2*m_w*0.603^2 = 3.6 kg m^2 at 5 kg a wheel - i.e.
                        # more than this whole figure, before any frame,
                        # battery or motor is counted. A uniform 1.2 x 0.7 m
                        # slab of the same mass would be 11.9. So this number
                        # is better than the 1.15 it replaces and is probably
                        # still low; the direction of the residual error is
                        # known, which is worth something.
                        # Note for anyone re-running it: the Pi's older
                        # acc_robot.py subtracted PAYLOAD_I (1.32) even at
                        # zero payload and still carried M0 = 70, so a value
                        # printed by that copy reads about 0.9 low here.
                        # I0 does not enter the Corollary 1 margin. It sets
                        # Ibar, hence B_e and the per-flip kick - the y-axes
                        # of the E1 and E2 figures - and nothing else.
A0        = 0.3302      # robot CoM ahead of the rear axle                 [m]
                        # From the same weighing: a = L*W_front/m, and the
                        # two pads read equal, so the CoM sits at the middle
                        # of the wheelbase. NOTE what "L" is here: `calib
                        # mass` divides by L_PIVOT and `derive()` multiplies
                        # by it again, so N_front comes out at exactly
                        # g*37 kg = 363 N whatever L_PIVOT is - which is the
                        # number that matters. Read as a GEOMETRIC distance
                        # this is 5.8% short: the weighing measures between
                        # CONTACT PATCHES, 27.5 in, so the true CoM is
                        # 0.6985*0.5 = 0.349 m ahead of the rear axle. The
                        # difference only reaches Ibar, where it is 1 kg m^2
                        # in 16, and the Coriolis term m*a*w*v.
L_PIVOT   = 0.66040     # rear axle -> caster PIVOT, longitudinal (26 in) [m]
                        # The tape gives rear hub to front hub = 27.5 in,
                        # which is NOT this number: the pivot axis is not the
                        # wheel centre, it sits D_TRAIL away along the fork.
                        # The casters were LEADING (wheel AHEAD of the pivot)
                        # when that measurement was taken, so the pivot is
                        # 27.5 - 1.5 = 26.0 in = 0.66040 m ahead of the rear
                        # axle. Measure it leading again if you re-do this;
                        # trailing would have given 29.0 in, a 10% swing.
B_HALF    = 0.60325     # rear HALF-track (23.75 in, so a 47.5 in /
                        # 1.2065 m rear track)                            [m]
                        # `calib track` returned 1.4573 m on 2026-09-08 -
                        # 2.4x the mechanical half-track, and repeatable to
                        # 0.4% over three passes. That is NOT an effective
                        # track and it is NOT pasted here. Two things make it:
                        #  (a) a bug, now fixed: the routine integrated the
                        #      gyro over the 4 s drive window but read the
                        #      encoders after a further 1.5 s of coasting, so
                        #      it counted wheel revolutions whose yaw it had
                        #      already stopped counting - worth about 1.2x;
                        #  (b) real scrub, worth the rest. A pivot in place is
                        #      the WORST case for it: both rear wheels slide
                        #      sideways through the whole manoeuvre and both
                        #      casters have to swing. Nothing in E1-E4 pivots
                        #      in place, so a b fitted there does not describe
                        #      them.
                        # B_HALF is a MOMENT ARM in this file - it converts a
                        # wheel force difference into a yaw moment (eq. 2, and
                        # the allocation in Controller.step). Forces act at
                        # the contact patches, 0.60325 m out, whatever the
                        # wheels do afterwards. Putting 1.4573 here would tell
                        # the controller it has 2.4x the yaw authority it has.
                        # Re-measure on a gentle ARC at low duty if you want
                        # the kinematic number; keep this one for the model.
WC_HALF   = 0.27940     # caster pivot half-spacing (11 in, so a 22 in /
                        # 0.5588 m front track)                           [m]
R_WHEEL   = 0.17145     # rear wheel rolling radius (6.75 in, 13.5 in dia) [m]
                        # `calib radius` returned 0.1712 m at 0 kg and
                        # 0.17119 m at 21 kg on 2026-09-08 - but DO NOT read
                        # that as a confirmation. It divides the EKF's
                        # travelled distance by the encoder rotation, and
                        # with the UWB dead (qf 0, 0 anchors in every one of
                        # those runs) the EKF was dead-reckoning from the
                        # same encoders through this very constant. The
                        # routine handed back what it was given. It now
                        # refuses to run without an independent fix.
                        # The geometric value stands until either the UWB is
                        # working or somebody tapes out a straight 4 m run.
R_CASTER  = 0.12065     # front caster wheel radius (4.75 in, 9.5 in dia)  [m]
                        # <<RE-MEASURE>> - taken with the caster tyres FLAT.
                        # Table I and the log metadata only; nothing in the
                        # controller reads it, so it is cosmetic. D_TRAIL
                        # below is not.
D_TRAIL   = 0.03810     # caster trail                            (1.5 in) [m]
                        # <<RE-MEASURE>> - ALSO TAKEN WITH THE TYRES FLAT.
                        # Method: spin one caster 180 deg about its pivot and
                        # mark where the contact patch lands; that
                        # displacement is 2*trail, and it came out 3.0 in.
                        # Inflating the tyres raises the axle, and on a raked
                        # fork the trail moves with axle height - so this
                        # number is now the one geometric constant still
                        # describing the old, flat robot.
                        # It is worth ten minutes: T_f (eq. 7) is directly
                        # proportional to D_TRAIL, so the caster settling
                        # time in the E2 figure scales with it, and kappa
                        # goes as 1/D_TRAIL, so MU_B_HAT does too.
CP_PATCH  = 0.012       # contact-patch effective radius    <<IDENTIFY>>  [m]
TAU_MAX   = 11.0        # per-motor torque limit at the wheel             [N m]
                        # The binding limit is whichever is smaller: the
                        # motor's stall torque, or what the current limit
                        # allows: I_MAX*MOTOR_KT*GEAR_RATIO*GEAR_ETA
                        #        = 25*0.03979*13*0.85 = 11.0 N m.
                        # Set from the MOTOR_KT identified below, which came
                        # in well under the 0.055 the datasheet implied - so
                        # this is 11.0 N m, not the 15.2 assumed while the
                        # paper's numbers were being sketched. Corollary 1
                        # and B_e both use it, so re-derive the E4 budget
                        # whenever k_t moves. `check` verifies consistency.
PAYLOAD_KG = 0.0        # crop bin mass for THIS trial                    [kg]
PAYLOAD_X  = 0.66040    # payload CoM ahead of the rear axle               [m]
                        # As placed for the 2026-09-08 `calib bore` run:
                        # directly over the caster pivot axis, so the whole
                        # 21 kg lands on the casters and none of it on the
                        # drive wheels. That is the right place for THIS
                        # paper - Remark 3 claims kappa ~ N_i, and this
                        # maximises the change in N_i between the loaded and
                        # unloaded conditions. It also takes the drive wheels
                        # from 50% to 39% of the total weight, so check
                        # traction before blaming the controller for a run
                        # that will not track.
PAYLOAD_I  = 1.31871    # payload own yaw inertia                     [kg m^2]
                        # 21 kg homogeneous box, 32 x 12 x 9 in, lying with
                        # the 9 in dimension VERTICAL: I = m(a^2+b^2)/12 with
                        # a = 0.8128 m and b = 0.3048 m. Stand it on a
                        # different face and this becomes 1.248 (12 in up) or
                        # 0.254 (32 in up) - it is not a property of the box
                        # alone, so re-derive it if the bin is re-oriented.

# --- friction the CONTROLLER is allowed to know (Assumption 2) ---------------
MU_B_HAT  = 0.1027      # nominal bore friction coefficient
                        # MEASURED 2026-09-09, `calib bore` unloaded, with the
                        # CASTER TYRES PROPERLY INFLATED. They had been FLAT
                        # for every earlier run on this robot, which is why
                        # those gave Mbar = 20.90 against 13.87 now - a third
                        # higher, all of it soft rubber.
                        # This is the first clean bore run here: all four
                        # duties pivoted (w 0.400 -> 0.885, rising with duty
                        # as it must), and every point drew 3.9 to 4.6 A per
                        # motor against the sensor's 12.1 A rail, so nothing
                        # was dropped. Mbar = 13.871 N m, kappa = 5.87 N.
                        #
                        # IT IS ONLY AS GOOD AS C_RR_HAT BELOW, which is not
                        # measured yet. kappa = Mbar/(2*lever) - C_RR*N, and
                        # at N_i = 181 N those two terms are 9.67 and 3.81 -
                        # the subtraction is not a small correction:
                        #     C_RR 0.015 -> kappa 6.95 N -> MU_B 0.122
                        #     C_RR 0.021 -> kappa 5.86 N -> MU_B 0.103  <- here
                        #     C_RR 0.028 -> kappa 4.59 N -> MU_B 0.080
                        # Read it as 0.10 +/- 0.02. Fix C_RR first, then
                        # re-derive from the same Mbar = 13.871 N m; the
                        # pivot measurement itself does not need repeating.
C_RR_HAT  = 0.02095     # nominal rolling resistance     <<PROVISIONAL>>
                        # 2026-09-09, casters inflated. The 0.04489 it
                        # replaces was measured on FLAT caster tyres and is
                        # simply wrong for this machine; halving it is the
                        # direction physics demands.
                        #
                        # THE FIT IS STILL NOT A FIT. R^2 = 0.002, slope
                        # -0.81 N per m/s, rms 5.70 N on forces of 5 to 20 N.
                        # The duty 0.28 point drew 1.95 A while travelling
                        # FASTER than the duty 0.20 point that drew 7.91 A,
                        # which is not a rolling-resistance curve at all, and
                        # the other three still fall with speed - the
                        # signature of slow points that never reached steady
                        # state inside a 4 s window.
                        # What the surviving data brackets: 15.2/726 = 0.021
                        # from the intercept, 20.3/726 = 0.028 from the
                        # slowest single point. Somewhere in there.
                        # REDO IT BEFORE PUBLISHING:
                        #   calib crr --duties 0.18,0.22,0.26,0.30 -t 6
                        # and require the printed slope to be POSITIVE with
                        # R^2 above 0.7. Fbar, B_e, the Corollary 1 margin
                        # and MU_B_HAT above all move with this number.
RHO_TOTAL = 0.35        # rho in Thm 1: friction error + L/R asymmetry + filter
EPS_PSI   = 2.0         # signum smoothing, bore torque               [rad/s]
EPS_S     = 0.12        # signum smoothing, rolling resistance         [m/s]
                        # RAISED 2026-09-09 from 0.15 / 0.02, which were not
                        # smoothing anything on this robot: they were turning
                        # the compensator into a relay. Caster.rates_wrench
                        # divides by D_TRAIL = 0.0381 m TWICE - once to get
                        # sigma_dot from the pivot velocity, once to turn the
                        # bore moment into a lateral force - so a 0.5 m/s pivot
                        # speed arrives at the tanh as sigma_dot ~ 13 rad/s.
                        # Against EPS_PSI = 0.15 that argument is ~87, i.e.
                        # tanh() = +/-1 with nothing in between, and M_hat
                        # bang-banged across +/-9 N m every time a caster angle
                        # crossed alignment. Same story for EPS_S: the rolling
                        # term saw v/0.02 ~ 30.
                        #
                        # Replayed on the logged (v, w) of E0 trial
                        # 112136_mp0_s45_r0 - the first row IS what flew:
                        #
                        #   EPS_PSI  EPS_S   rms M_hat  mean|dM/dt|  |M|>5 N m
                        #      0.15   0.02      7.19       125.9 /s     86%
                        #      1.00   0.08      4.45       112.7        33%
                        #      2.00   0.12      3.00        82.4        11%   <- here
                        #      3.00   0.15      2.28        62.1         4%
                        #      5.00   0.25      1.59        40.2         0%
                        #
                        # 5.0/0.25 looks best on this table and is wrong: it
                        # smooths the compensation away, and compensating M_c
                        # is the paper's whole claim. 2.0/0.12 is the smallest
                        # pair that stops the relay while leaving rms M_hat at
                        # 3 N m against Mbar = 13.87.
                        #
                        # RHO_TOTAL is what absorbs the boundary-layer error
                        # (Assumption 2). It is left at 0.35: the typical
                        # argument is still ~6x EPS_PSI, so the error is
                        # confined to the zero crossings where the friction
                        # model is least trustworthy anyway. Revisit it if the
                        # measured B_e comes in above the certified one.

# --- controller gains (paper Section III) ------------------------------------
K_X, K_Y, K_TH = 1.0, 2.5, 1.8     # kinematic layer, eq. (9)
K_V, K_W       = 4.0, 4.0          # velocity layer, eq. (11)
                        # RETUNED 2026-09-09 from (1.2, 4.0, 2.5, 8.0, 8.0)
                        # against the first 14 E0 trials in data/. Those runs
                        # demanded a PRE-CLAMP peak of 28.1 N m against an
                        # 11.0 N m rail and sat on the clamp 9.6-37.7% of every
                        # trial, which is the "too aggressive" the operator
                        # reported. Replaying Controller.step over the logged
                        # state and reference (open loop, same inputs):
                        #
                        #   gains                 peak|tau_raw|  ticks over rail
                        #   1.2 4.0 2.5 8.0 8.0       28.1 N m        17.0%
                        #   1.2 4.0 2.5 6.0 6.0       24.0            8.0%
                        #   1.2 4.0 2.5 4.0 4.0       20.5            1.9%
                        #   1.0 2.5 1.8 4.0 4.0       13.7            0.6%   <- here
                        #   1.0 2.0 1.5 3.0 3.0       12.2            0.1%
                        #
                        # IT DOES NOT GO TO ZERO, and that is the point: even
                        # the softest set still peaks above the rail, because
                        # the demand is not really a gain problem. The EKF was
                        # reporting up to 1.83 m/s while the radio said 0.4-0.7
                        # (see ENC_SCALE_ABORT below), so the feedback was
                        # chasing a phantom. Retuning buys headroom; only the
                        # encoder scale fixes the cause.
                        #
                        # COST, and it is not small - derive() puts the gains
                        # straight into the certificate:
                        #   B_e   0 kg  0.110 -> 0.263 m     21 kg 0.081 -> 0.193
                        #   kick  0 kg  0.119 -> 0.286 rad   21 kg 0.088 -> 0.210
                        #   tau_a*      1.66  -> 1.90 s
                        # The E3 ladder starts at tau_a = 1.55 s, which USED to
                        # straddle tau_a* = 1.66 and now sits entirely below
                        # 1.90 - re-check SWEEP["E3"] before running it.
CTRL_HZ      = 100.0    # zero-order-hold control rate                    [Hz]
MODE         = "proposed"          # "proposed" (compensated) or "baseline"
TAU_FILT_S   = 0.050    # causal differentiation of (v_c, w_c)             [s]
E_THETA_MAX  = 1.5708   # abort above this heading error                 [rad]
RAMP_IN_S    = 1.0      # smooth 0->1 torque scaling at the start          [s]


# --- caster observer, eq. (10) -----------------------------------------------
OBS_ENABLE   = True     # forced False when FRONT_WHEEL_TYPE == "fixed"
OBS_U_MIN    = 0.05     # freeze the observer below this pivot speed     [m/s]
OBS_INIT     = "aligned"           # "aligned" | "zero" | "measured"
                                   # E0 needs "zero": it starts misaligned

# --- state estimation ---------------------------------------------------------
EST_TYPE     = "ekf"    # "ekf" | "deadreckon" | "uwb_only"
Q_XY         = 0.02     # odometry translational random walk          [m^2/s]
Q_THETA      = 0.01     # heading random walk                       [rad^2/s]
Q_BIAS       = 1.0e-6   # gyro bias random walk                   [rad^2/s^3]
R_UWB_XY     = 0.0020   # UWB position variance  <- SET FROM `uwbnoise`  [m^2]
                        #   MEASURED on UGV1 2026-09-07: 2956 fixes over
                        #   300 s standing still gave sigma_x 0.0150 m,
                        #   sigma_y 0.0103 m, so sigma_xy 0.0129 m and
                        #   0.0129^2 = 0.00017. Half-record drift 0.0013 m,
                        #   95% radius 0.0327 m. That is ~4x better than the
                        #   0.05 m E1 needs, so the improvement the paper
                        #   claims is resolvable on this radio.
                        #   Sigma_z was 0.15 m and is deliberately unused.
                        #
                        #   RAISED to 0.0020 on 2026-09-09. The 0.00017 above
                        #   is honest and irrelevant: it was measured STANDING
                        #   STILL. Cross-track scatter of the 1006 fixes in the
                        #   first 14 E0 trials, about a straight-line fit per
                        #   trial, is sigma = 0.0443 m - 3.4x the static
                        #   number, so 0.0443^2 = 0.0020. That sigma is the
                        #   MAD-based one (1.4826*MAD) over the fixes the NEW
                        #   qf gate accepts; the raw standard deviation reads
                        #   0.0574 m, but E0's path genuinely curves - that is
                        #   the transient being measured - and the plain sd
                        #   charges that curvature to the radio. Feeding the EKF the
                        #   static variance told it to trust every driving fix
                        #   4.5x more than it deserves, and those corrections
                        #   went out through K_X/K_TH as torque.
                        #   Re-measure with `uwbnoise` if the anchor geometry
                        #   changes, but do not put a standing-still number
                        #   back here without checking it against motion.
                        #   NOTE for E1: 0.044 m sits just under the 0.05 m
                        #   at which the E1 improvement starts collapsing, with
                        #   no margin at all. Improve the anchor geometry
                        #   before E1 rather than discovering it in the figure.
R_HEADING    = 0.02     # DUAL-TAG UWB heading variance              [rad^2]
                        # (the IMU yaw uses R_IMU_YAW below)
QF_MIN       = 55       # reject UWB fixes below this quality factor.
                        # MEASURED STANDING STILL on 2026-09-07: qf ran 78
                        # minimum, 82 median, so 75 sits just below the worst
                        # good fix. That re-check has now happened and the
                        # warning was right: over the 1006 fixes of the first
                        # 14 E0 trials, qf while DRIVING ran min 40, p5 45,
                        # median 66, max 92. Acceptance by threshold:
                        #     75 -> 28.8%   70 -> 40.8%   65 -> 52.7%
                        #     60 -> 64.0%   55 -> 76.4%   50 -> 87.1%
                        # At 75 the EKF was throwing away seven fixes in ten
                        # and dead-reckoning on the encoders between them,
                        # which is how a 2.4x encoder scale error went
                        # unnoticed for a whole session. 55 keeps three
                        # quarters of the fixes; OUTLIER_GATE and the raised
                        # R_UWB_XY are what handle the poorer ones now.
OUTLIER_GATE = 9.0      # chi-square gate on the UWB innovation, 2 dof
UWB_LATENCY  = 0.05     # radio latency, back-propagated before correcting [s]
OMEGA_SOURCE = "auto"   # "auto" | "gyro" | "encoder"

# --- UWB (DWM1001-DEV), see section C-G of the header ------------------------
UWB_ENABLE   = True
UWB_PORT     = "auto"   # "auto" resolves /dev/serial/by-id/*Segger*
UWB_HINT     = "Segger"
UWB_BAUD     = 115200
UWB_MODE     = "shell"  # "shell" (lep CSV, recommended) | "tlv" (binary API)
                        # Measured on UGV1 2026-09-07: shell/lep 9.56 Hz, CRLF,
                        # qf 77-81, 4 anchors. TLV also works and additionally
                        # returns anchor ranges; _configure degrades to it by
                        # itself if the dwm> prompt cannot be reached.
UWB_STREAM   = "lep"    # "lep" position only | "lec" position + ranges
UWB_POLL_FALLBACK = True  # if the stream will not start, poll `apg` instead
UWB_RATE_HZ  = 10.0     # PANS maximum is 10 Hz
UWB_TIMEOUT  = 0.5      # a fix older than this is stale                   [s]
UWB_FRAME_YAW_DEG = 0.0            # anchor frame -> field frame rotation
UWB_FRAME_T  = (0.0, 0.0)          # anchor frame -> field frame translation
UWB_TAG1_OFFSET = (0.00, 0.00)     # tag position in the BODY frame, from P0 [m]
UWB_TAG2_ENABLE = False            # second tag -> direct heading measurement
UWB_TAG2_OFFSET = (0.60, 0.00)
UWB_TAG2_PORT   = ""               # leave "" to auto-pick the other Segger port

# --- IMU: WitMotion WT901C-TTL (MPU-9250 + onboard Kalman filter, UART) -----
# Section H of the header explains the wiring, the configuration, and why
# 6-AXIS mode is the right choice on this robot.
IMU_ENABLE   = True
IMU_TYPE     = "wt901"  # "wt901" (UART) | "icm20948" | "mpu6050" (both I2C)
IMU_PORT     = "auto"   # auto -> /dev/ttyUSB* (USB-TTL), else /dev/ttyAMA0
IMU_BAUD     = 230400   # target; the driver auto-detects the module's current one
IMU_RATE_HZ  = 200      # target output rate (WT901C maximum)
IMU_AUTOCONF = True     # push baud + rate + output selection at startup
IMU_SAVE_CONF = False   # also burn them into the module's flash (wears it;
                        # without it the module reverts on power-cycle and the
                        # driver simply re-detects and reconfigures)
IMU_ALGO     = 6        # 6 = gyro-only yaw (RECOMMENDED), 9 = magnetometer-fused.
                        # This tells the DRIVER how to treat the yaw; set the
                        # MODULE itself with the WitMotion PC software
                        # (Config > Algorithm > 6 axis) - see section H.
IMU_USE_YAW  = True     # feed the module's fused yaw to the EKF as an absolute
                        # heading. This is what makes E0/E2 measurable.
IMU_ALIGN    = "track"
                        # "track"   THE DEFAULT, and the only mode that does
                        #           not take somebody's word for the heading.
                        #           The offset is bootstrapped once by
                        #           `calib heading` (which measures it from the
                        #           UWB track, see below) and then RE-MEASURED
                        #           at the end of every trial from that trial's
                        #           own UWB positions: for a non-holonomic
                        #           robot the direction between two fixes is
                        #           the heading, so every run re-pins the yaw
                        #           for the next one and prints the drift it
                        #           just measured. Nothing depends on how well
                        #           the robot was aimed, and drift is bounded
                        #           by one trial plus the gap to the next.
                        # "session" align to the reference start heading on the
                        #           FIRST trial of the session, then never
                        #           again - the module's yaw carries the field
                        #           frame forward for the rest of the session.
                        #           This is what AUTO_ORIGIN = "pose" needs:
                        #           re-pinning the yaw every trial to a
                        #           reference that was itself just rotated onto
                        #           the yaw is circular and pins nothing.
                        #           Costs one session's worth of 6-axis drift
                        #           (1-3 deg/min measured) instead of one
                        #           trial's, so aim the FIRST trial carefully
                        #           and re-run `imu -t 60` if a session runs
                        #           past an hour.
                        # "ref"    align yaw to the reference start heading,
                        #          every trial. Correct only with
                        #          AUTO_ORIGIN in ("off", "position").
                        # "ekf"    align to the EKF estimate after settling
                        # "manual" use IMU_YAW_OFFSET_DEG
                        # "none"   the module's yaw is already field-referenced
IMU_YAW_OFFSET_DEG = 0.0
R_IMU_YAW    = 3.0e-5   # yaw measurement variance [rad^2]; 3e-5 = (0.31 deg)^2
IMU_MAG_TOL  = 0.20     # 9-axis only: reject the yaw when |B| moves this
                        # fraction from its value at alignment
# --- heading from the UWB track (IMU_ALIGN="track" and `calib heading`) ------
#  Course over ground is a heading measurement for a robot that cannot move
#  sideways, and it is measured by the radio rather than by the gyro, so it is
#  independent of the thing it corrects. These gate which samples count.
TRACK_V_MIN  = 0.30     # ignore samples below this speed: course over ground
                        # is undefined at a standstill, and a reversal is
                        # exactly a standstill                          [m/s]
TRACK_WIN_S  = 0.50     # baseline in time between the two fixes            [s]
TRACK_D_MIN  = 0.15     # and in distance. At sigma 0.013 m, 0.15 m of travel
                        # fixes the direction to about 5 deg, and the median
                        # of a few hundred of those is far tighter        [m]
TRACK_MAD_MAX = 0.175   # refuse the correction when the spread exceeds this
                        # (10 deg): a wide spread means slip, a bad radio or a
                        # manoeuvre with no straight sections, and the median
                        # is then not a heading                         [rad]
TRACK_N_MIN  = 40       # and refuse it below this many contributing samples
TRACK_WARN_DEG = 8.0    # print a warning when one trial's correction exceeds
                        # this - that much drift in one run means the module
                        # needs re-checking with `imu -t 60`            [deg]
YAW_STATE_TTL_S = 7200  # a saved offset older than this is not loaded. The
                        # 6-axis yaw is a free integration constant, so a
                        # stale offset is not a slightly worse offset, it is
                        # an arbitrary one - and it is invalid outright if the
                        # module has been power-cycled since.             [s]

IMU_GZ_SIGN  = 1        # +1 if a counter-clockwise body yaw reads positive
IMU_YAW_SIGN = 1        # +1 if a CCW body yaw increases the reported yaw
IMU_BIAS_N   = 400      # stationary gyro samples averaged at startup
IMU_SIL_DRIFT = 3.0     # selftest only: simulated 6-axis yaw drift [deg/min]
IMU_BUS      = 1        # I2C types only: /dev/i2c-1 = GPIO2 (SDA) / GPIO3 (SCL)
IMU_ADDR     = 0x69     # I2C types only

# --- independent ground truth, EVALUATION ONLY (never seen by the controller) -
GT_ENABLE    = False
GT_PORT      = 9870     # UDP port for {"t":..,"x":..,"y":..,"th":..} datagrams
GT_TIMEOUT   = 0.2
GT_FRAME_YAW_DEG = 0.0
GT_FRAME_T   = (0.0, 0.0)
GT_OFFSET    = (0.0, 0.0)          # marker position in the BODY frame     [m]

# --- link to the STM32 -------------------------------------------------------
#  The Nucleo-F722ZE talks USART3, which the on-board ST-LINK/V2-1 bridges to
#  USB as a CDC-ACM port. That bridge, NOT the 921600-baud UART, is the
#  bottleneck and the source of every flaky-link symptom on this robot:
#  it is an STM32F103 doing a UART-to-USB copy with a small ring, and under a
#  sustained 200 Hz telemetry stream it is the first thing to drop bytes.
#  `python3 acc_robot.py linkcheck` reports what the Pi side is doing wrong;
#  if the link still misbehaves after that, move to the GPIO UART - see
#  MCU_PORT below and section 6 of the acc_firmware.c header.
MCU_PORT     = "auto"   # "auto" resolves /dev/serial/by-id/*STM32*
                        # GPIO UART instead: build the firmware with
                        # CFG_LINK_UART = LINK_USART6_HDR and set this to
                        # "/dev/ttyAMA0" (Pi 5, dtparam=uart0=on, serial
                        # console disabled). That path has no ST-LINK in it.
MCU_HINT     = "STM32"
MCU_SERIAL   = ""       # USB serial number of THE board, e.g. "0670FF565155"
                        # Leave empty for one Nucleo. With two on the bench the
                        # hint alone is a coin flip; `linkcheck` prints the
                        # serial of everything it can see.
MCU_BAUD     = 921600
MCU_TELEM_HZ = 200      # telemetry rate requested from the firmware
MCU_WATCHDOG_MS = 50    # firmware coasts if no command arrives in this long
MCU_EXCLUSIVE = True    # TIOCEXCL: refuse to share the port with a second
                        # copy of this program. Does NOT stop root, so
                        # ModemManager still needs the udev rule.
MCU_WRITE_FLUSH = False # tcdrain() after every write. OFF by default: it
                        # blocks the control thread until the UART has actually
                        # drained, which is the stall this file works to avoid.
                        # But stm32_diag_2.py does flush and talks to the same
                        # board fine, so if the Pi cannot get a command through
                        # while a Mac can, turn this on to test whether that is
                        # the difference:
                        #   python3 acc_robot.py mcu --set MCU_WRITE_FLUSH=True
MCU_RECONNECT = True    # reopen the port if the device re-enumerates
MCU_TX_ERR_ABORT = 3    # consecutive failed writes that abort a trial
MCU_WRITE_TIMEOUT_S = 0.003     # must stay UNDER one control tick, so a
                        # stalled link cannot eat a whole tick: 3 ms clears
                        # even the 250 Hz that validate() allows, and it is
                        # still ~10x the 0.3 ms a 28-byte command spends on
                        # the wire. Failures are counted, not swallowed.
CFG_ISENSE_CLIP_A_HINT = 12.1     # mirrors the analogue front end in
                        # acc_firmware.c: an ACS712-30A at 66 mV/A on a 2.5 V
                        # quiescent point reaches the 3.3 V ADC rail at
                        # (3.30-2.5)/0.066 = +12.1 A. ONLY THE POSITIVE RAIL
                        # clips - the negative side has room to -37.9 A - so
                        # in a pivot, where the two motors run opposite ways,
                        # exactly one channel can saturate while the other
                        # looks healthy. Above this a reading is a FLOOR, not
                        # a measurement, and `calib bore` silently under-reads
                        # kappa. Fitting 20 kohm from each sense pin to GND
                        # and setting CFG_ISENSE_DIV = 0.6667f moves it to
                        # the sensor's full +/-30 A.               [A]
CFG_WHEEL_OMEGA_MAX_HINT = 20.0   # mirrors CFG_WHEEL_OMEGA_MAX in
                        # acc_firmware.c, so `check` can verify that the
                        # Pi's limits nest inside the firmware's [rad/s]
CLOCK_SYNC   = True     # PING/PONG offset+skew fit; keeps E2 timing honest
PING_HZ      = 2.0

# --- drivetrain (pushed to the firmware at every startup) --------------------
N_MOTORS     = 2
GEAR_RATIO   = 13.0     # motor revolutions per wheel revolution (13:1)
                        # -> encoder CPR = 600*4*13 = 31200 counts/wheel rev
# IDENTIFIED on UGV1 2026-09-07, motor_id.py run 20260907_190616. These are
# the two-motor means; the per-motor fits were k_e 0.03858 / 0.04100 (6.1%
# spread) and R 0.2227 / 0.1954 (13.1% spread), and that left/right asymmetry
# is part of what RHO_TOTAL above has to absorb. Refit without the robot:
#   python3 motor_id.py replay motor_id_runs/run_20260907_190616.json
MOTOR_KT     = 0.03979  # torque constant                        [N m/A]
MOTOR_KE     = 0.03979  # back-EMF constant                    [V s/rad]
                        # k_t = k_e exactly in SI, so these are one number.
MOTOR_R      = 0.20900  # winding resistance                       [ohm]
                        # On a 12 V bus, delivering TAU_MAX at V_MAX needs
                        # R <= (0.95*V_BUS - ke*w_motor)/i. At I_MAX = 25 A
                        # and half no-load speed that ceiling is 0.22 ohm and
                        # the measured 0.209 sits just under it, so the
                        # headroom is real but thin - and R climbs ~16% over
                        # 40 K, which is why I_TRIP is not I_MAX. Stall
                        # current at 12 V is V_BUS/R = 57 A. `check` prints
                        # the budget.
GEAR_ETA     = 0.85     # gearbox efficiency                     <<IDENTIFY>>
V_BUS        = 12.0     # nominal bus voltage: 12 V AGM automotive battery [V]
                        # resting 12.8 V full, 12.1 V at 50%, 14.4 V charging
I_MAX        = 25.0     # per-motor current limit; needs
                        #   I_MAX*MOTOR_KT*GEAR_RATIO*GEAR_ETA >= TAU_MAX   [A]
ENC_PPR      = 600      # Taiss encoder: 600 pulses per revolution
ENC_QUAD     = 4        # timer counts x4 in quadrature
ENC_ON_MOTOR = True     # True if the encoder is on the motor shaft
ENC_SIGN     = (1, 1, 1, 1)   # +1 if pushing that wheel FORWARD reads positive.
                        # Pushed to the firmware (PARAM_ENC_SIGN*), which owns it:
                        # the firmware's copy feeds the back-EMF feedforward, so a
                        # sign that existed only here left that feedforward
                        # inverted. `calib deadband` tells you which to flip.
MOTOR_SIGN   = (1, 1, 1, 1)   # +1 if a positive command drives that wheel forward.
                        # Also firmware-owned (PARAM_MOT_SIGN*). Replaces the old
                        # INVERT_TAU, which was applied on this side only.
I_TRIP       = 31.0     # overcurrent TRIP level [A]. Deliberately above I_MAX:
                        # that is the command clamp, and in open-loop torque mode
                        # the achieved current wanders around it as R warms up
                        # (~16% over 40 K), so tripping at the same number faults
                        # during nominal operation.

# --- safety (Pi side; the firmware has its own independent interlocks) -------
GEOFENCE     = (-40.0, 40.0, -30.0, 30.0)  # xmin, xmax, ymin, ymax       [m]
                        # Set 2026-09-09 to the real test field, 80 x 60 m.
                        # It was 8 x 6 m, which left E0 a 1.9 m parking
                        # window for its 4.90 m run and refused any trial
                        # that started downrange. At this size the fence is
                        # no longer a meaningful backstop for E0/E2/E3 -
                        # their references are metres long and the fence is
                        # tens of metres away, so fence_check will pass
                        # anything and the OPERATOR is the backstop. V_MAX,
                        # W_MAX and E_THETA_MAX are the aborts that still
                        # bite; keep them where they are.
GEOFENCE_ON  = False    # OFF from 2026-09-09, at the operator's direction.
                        # Be clear about what this switches off, because it is
                        # both of the position-based guards and nothing else
                        # replaces them:
                        #   * fence_check() returns [] immediately, so the
                        #     re-anchored reference is no longer checked
                        #     against anything BEFORE the motors are armed;
                        #   * inside_fence() returns True always, so preflight
                        #     stops testing where the robot is parked and the
                        #     control loop's "geofence breach" abort can never
                        #     fire mid-trial.
                        # What still aborts: V_MAX (1.2 m/s), W_MAX (2.0
                        # rad/s), E_THETA_MAX, EP_MAX, the encoder/UWB scale
                        # check, UWB staleness, MCU faults and the link
                        # watchdog. None of those knows where the robot IS.
                        # On an 80 x 60 m field the fence was already close to
                        # inert for E0-E3 (a 4.9 m reference against a 40 m
                        # boundary), so this changes little in practice - but
                        # it does mean the operator is now the only thing
                        # between the robot and an obstacle.
V_MAX        = 1.2      # abort above this body speed                   [m/s]
                        # Briefly raised to 1.5 on 2026-09-08 and PUT BACK the
                        # same day at the user's request. Recording why, so it
                        # does not get raised again by accident:
                        #   * it is only a SUPERVISOR threshold - it appears
                        #     nowhere in derive(), Corollary 1 or the
                        #     controller, so either value is "certified".
                        #   * the argument for 1.5 was that 1.2 is only 1.7x
                        #     the 0.7 m/s E0 cruise, so it can fire on a
                        #     legitimate transient. 1.5 was the top of the
                        #     usable range: (V_MAX + W_MAX*B_HALF)/R_WHEEL =
                        #     15.8 rad/s against the firmware's 20 rad/s
                        #     overspeed trip, a 1.27x margin.
                        #   * the argument for keeping 1.2 turned out to be
                        #     stronger. `calib heading` on 2026-09-08 found the
                        #     encoder-derived travel disagreeing with the UWB
                        #     by 3.45x, so until that is resolved every speed
                        #     this supervisor sees may be ~3.45x high. A LOWER
                        #     threshold then trips EARLIER, which is the safe
                        #     direction while the scale factor is in doubt.
                        # Revisit only after the counts-per-metre check.
                        # Either way this does not license a faster REFERENCE:
                        # E0 cannot exceed START_VMAX = 0.7 without breaking
                        # Corollary 1 at 21 kg (0.8 m/s needs 11.32 N m of a
                        # TAU_MAX of 11.0). The robot has the speed; the
                        # certificate does not.
W_MAX        = 2.0      # abort above this yaw rate                   [rad/s]
                        # With the measured 0.60325 m half-track, V_MAX =
                        # 1.2 m/s caps a spin-in-place at 1.2/0.60325 =
                        # 1.99 rad/s. The wider track moved that just BELOW
                        # W_MAX, so V_MAX is the binding limit of the two and
                        # this one cannot trip on its own. (It would take that
                        # role back above V_MAX = 1.21.) Nothing in E0-E4 spins
                        # in place, so neither is reached in a healthy run -
                        # they are both there to catch the unhealthy ones.
EP_MAX       = 1.0      # abort above this position error                 [m]

# --- speed cross-check ------------------------------------------------------
#  pose.v is R_WHEEL*(wR+wL)/2 and NOTHING corrects it. The EKF has no velocity
#  state: it fuses UWB into POSITION and the IMU into HEADING, and takes the
#  body speed straight from the wheels every tick. So the |v| > V_MAX
#  supervisor has been comparing an unvalidated encoder number against a
#  threshold - and on 2026-09-08 `calib heading` measured that number
#  disagreeing with the UWB by 3.45x (wheelspin, or a wrong GEAR_RATIO; the
#  counts-per-metre check settles which). Either way an over-reading encoder
#  aborts healthy runs, which is what it was doing.
#
#  So the abort now needs a witness. The UWB gives an independent speed -
#  displacement over time, no encoder involved - and |v| > V_MAX only stops the
#  trial when the radio agrees the robot is really moving that fast. When the
#  radio cannot say (stale, too few fixes, robot too slow to resolve), the
#  encoder is believed on its own: this must fail SAFE, never open.
#
#  The ratio between the two is logged every tick and reported at the end of
#  every trial. That is the counts-per-metre check, measured continuously on
#  the real floor, at the real duty, with no manual procedure at all.
SPEED_XCHECK  = True
SPEED_WIN_S   = 1.00    # window over which the UWB speed is differenced   [s]
SPEED_D_MIN   = 0.28    # and the displacement it needs to mean anything   [m]
                        # RESIZED 2026-09-09 with R_UWB_XY. The old pair was
                        # sized for the standing-still sigma of 0.013 m, where
                        # 0.08 m over 0.4 s resolved speed to about 0.05 m/s.
                        # At the real driving sigma of 0.045 m, differencing
                        # two fixes carries sigma*sqrt(2) = 0.063 m of noise
                        # and a 0.08 m gate is BELOW it: a robot standing
                        # perfectly still reports a phantom 0.2 m/s, which is
                        # exactly the band UwbSpeed.note collects scale ratios
                        # in. `selftest` catches this ("a stationary robot
                        # yields no UWB speed rather than noise") - it is what
                        # caught it here.
                        # 0.28 m is 4.4 sigma of the differenced noise, so a
                        # stationary robot produced no phantom speed in any of
                        # 60 seeds, while 1.0 s still resolves anything above
                        # 0.28 m/s - which covers this robot, whose true speed
                        # measured 0.30-0.68 m/s. Keep d_min above 4 sigma of
                        # sqrt(2*R_UWB_XY) if either is ever re-tuned.
SPEED_CONFIRM = 0.80    # the radio must show at least this fraction of V_MAX
                        # before an encoder over-speed is believed. Below 1.0
                        # because the UWB speed lags the true one over the
                        # window and would otherwise let a real runaway ride.
ENC_SCALE_ABORT = 1.35  # abort once the running median encoder/UWB speed ratio
                        # leaves [1/x, x] on at least ENC_SCALE_MIN_N samples.
                        # ADDED 2026-09-09 after the first E0 session ran 14
                        # trials at a median ratio of 2.17 and finished all of
                        # them. The old cross-check printed one line, counted
                        # 72 warnings, trusted the radio for the V_MAX abort -
                        # correctly - and then let the CONTROLLER keep running
                        # on the encoder speed it had just decided not to
                        # believe. A scale error is not a speeding event; it
                        # invalidates every metre and every m/s in the log, so
                        # it has to stop the trial, not annotate it.
                        # 1.35 is loose on purpose: wheel slip, a soft tyre and
                        # the UWB window's own lag all live below it, and the
                        # failure this exists to catch was 2.17.
ENC_SCALE_MIN_N = 40    # samples of evidence before the abort above can fire
                        # (UwbSpeed only notes a ratio when the radio shows
                        # > 0.2 m/s, so this is a few seconds of real driving)
UWB_STALE_ABORT = 1.0   # abort after this long with no valid fix          [s]

# --- trajectories (mirror code/references_traj.py) ---------------------------
LEMNI_AX, LEMNI_AY, LEMNI_T = 3.85, 1.54, 48.0  # E1/E4 figure-eight
                        # RESIZED 2026-09-09, from 2.5 x 1.2 at T = 40 s.
                        # The old shape was geometrically infeasible for THIS
                        # robot and the lap time could not fix it, because the
                        # problem is curvature, not speed:
                        #
                        #   2.5 x 1.2 : min turn radius 0.536 m
                        #   rear HALF-track B_HALF      0.603 m
                        #
                        # R_min < B_HALF means the INNER DRIVE WHEEL HAS TO
                        # RUN BACKWARDS to hold the path - it does, on 12.4%
                        # of every lap, reaching -0.03 m/s at the lobe ends.
                        # So the wheel that is supposed to be tracking a
                        # smooth reference crosses zero speed twice a lap,
                        # through the deadband blend and the slew limiter,
                        # at the tightest point of the curve. E1 is the SMOOTH
                        # experiment (Theorem 1); E2 is where reversals are
                        # supposed to live. That old shape was sized for the
                        # 8 x 6 m geofence and there is no reason to keep it
                        # on an 80 x 60 m field.
                        #
                        #   3.85 x 1.54: R_min 0.909 m = 1.51 x B_HALF,
                        #               inner wheel +0.09 m/s at its slowest,
                        #               never reverses.
                        #
                        # SIZE, 2026-09-09: this was briefly 5.0 x 2.0 at
                        # T = 60 s and was shrunk 23% at the operator's
                        # request, to bring the clear area E1 needs down by
                        # 20% - from a 5.7 m radius to 4.55 m. exp_E1._park()
                        # computes that circle from LEMNI_AX + B_HALF + 0.1
                        # and quotes it in the operator prompt, so the two
                        # cannot drift apart.
                        #
                        # T DROPPED WITH IT, 60 -> 48 s, and that is not
                        # cosmetic. v_r scales with size at fixed T, so the
                        # smaller path at T = 60 would have asked for
                        # 0.26-0.52 m/s - below the band this robot was
                        # measured in (0.30-0.68 m/s by UWB over the first E0
                        # session) and a weaker test for it. T = 48 s puts
                        # v_r back at 0.32-0.65 m/s. Lap length 21.2 m, so a
                        # trial is now 72 s (exp_E1.DURATION_S is 1.5 laps and
                        # follows LEMNI_T on its own).
                        # Corollary 1: 1.37 + 1.27 = 2.64 at 0 kg and
                        # 1.99 + 1.99 = 3.98 at 21 kg, both of 11.0. PASS.
                        #
                        # The R_min margin is now 1.51 x B_HALF rather than
                        # 1.96 x. Still no inner-wheel reversal, but do not
                        # shrink this further without re-checking that number:
                        # at 1.0 x the inner wheel stops, and below it the
                        # wheel reverses and E1 stops being the smooth
                        # experiment.
                        #
                        # E4 SHARES THIS SHAPE - see SWEEP["E4"] below, which
                        # now needs re-deriving and cannot be fixed by a lap
                        # time alone.
SHUTTLE_X0, SHUTTLE_TREV    = 2.0, 8.0         # E2 straight shuttle
START_VMAX, START_TS        = 0.7, 1.0         # E0 rest-to-cruise
PULSE_VPK, PULSE_TSW, PULSE_TAU_A = 0.5, 1.5, 4.0   # E3 constant-event shuttle
TRAJ_ORIGIN  = (0.0, 0.0)          # where the reference sits in the field
TRAJ_YAW_DEG = 90.0     # Set 2026-09-09 to match how the field is actually
                        # used: every trial of the first E0 session anchored
                        # at traj_yaw_deg ~ 89.75, i.e. the robot is aimed
                        # along +y, so 0.0 was making the operator prompts and
                        # the first-trial "AIM ALONG +0 deg" instruction ask
                        # for a heading nobody drives.
                        # It matters in exactly two places under
                        # AUTO_ORIGIN = 'pose': the FIRST trial of a session,
                        # which translates only and holds this heading because
                        # the IMU yaw is not tied to the field frame yet, and
                        # the _park()/_where() text. Later trials rotate the
                        # reference onto whatever heading the robot has.
START_TOL_M  = 0.15     # refuse to start further than this from the reference
                        # (AUTO_ORIGIN below usually makes this moot)

# --- AUTO_ORIGIN: bring the reference to the robot, not the robot to the
#     reference. The surface is flat and every reference here is defined only
#     up to a rigid motion of the field frame, so re-anchoring it at the pose
#     the robot happens to be sitting in changes NOTHING that any of E0-E4
#     measures: the tracking error, the per-flip kick, the dwell time and the
#     feedforward torque are all invariant under a translation and a rotation.
#     What it removes is half an hour per sweep of shoving a 74 kg machine
#     onto a tape cross.
#
#       "off"       what this file used to do: preflight refuses to arm more
#                   than START_TOL_M from ref(0), and you reposition by hand.
#       "position"  translate the reference onto the robot. The reference
#                   HEADING stays TRAJ_YAW_DEG, so you still have to point the
#                   robot along it - easy against a chalk line, and it is the
#                   safe choice because it never depends on the estimated
#                   heading being in the field frame.
#       "pose"      translate AND rotate, so e_p(0) = 0 AND e_theta(0) = 0.
#                   This is the RIGHT experiment for E0: the only thing
#                   perturbing the trial is then the caster misalignment,
#                   which is what eq. (14) is about. A 5 deg heading error at
#                   t=0 is 0.087 rad, half the 0.180 rad kick being measured,
#                   so hand-aiming pollutes E0 more than mispositioning does.
#
#     "pose" HAS A PRECONDITION and the code enforces it. Rotating the
#     reference onto pose.theta is only meaningful if pose.theta is in the
#     same frame as the UWB positions. The EKF heading starts at zero at
#     program start and integrates the gyro, so until the IMU yaw has been
#     tied to the field frame once it is offset by an unknown constant - and
#     anchoring to it would draw the path in one frame while the position
#     feedback ran in another. Hence IMU_ALIGN = "session" (below): aim the
#     robot along TRAJ_YAW_DEG for the FIRST trial of a session, that pins the
#     yaw, and every trial afterwards is free. Trials before the yaw is tied
#     fall back to "position" with a printed warning.
AUTO_ORIGIN  = "pose"   # "off" | "position" | "pose"
AUTO_ORIGIN_SIG_WARN = 0.25   # warn when anchoring to a pose this uncertain [m]
AUTO_ORIGIN_FENCE = True      # sample the anchored reference over the whole
                        # trial and refuse to arm if any of it lies outside
                        # GEOFENCE. This is what stops "drive straight ahead
                        # from wherever you are" from meaning "drive into the
                        # wall", and it runs in "off" mode too - the old code
                        # checked only the robot's starting point.

# --- sweeps used by `run <EXP> --batch` --------------------------------------
SWEEP = {
    # ONE payload condition, 21 kg, decided 2026-09-08. The bin is the box
    # described at PAYLOAD_X/PAYLOAD_I above and it sits over the caster
    # pivots, so 0 kg and 21 kg differ by 57% in N_i - which is the span
    # Remark 3's kappa ~ N_i claim is tested over.
    "E0": dict(sigma0_deg=[45, 90, 135, 180], payload_kg=[0, 21], repeats=3),
    "E1": dict(payload_kg=[0, 21], modes=["proposed", "baseline"], repeats=3),
    "E2": dict(payload_kg=[21], modes=["proposed", "baseline"], repeats=3),
    "E3": dict(tau_a_s=[1.2, 1.5, 1.9, 2.3, 3.0, 4.0, 6.0, 8.0, 12.0], repeats=2),
    #    ^ ladder extended DOWNWARD 2026-09-09. E3 exists to show the error is
    #      flat above tau_a* and degrades below it, so the rungs have to
    #      straddle tau_a*. The gain retune moved tau_a* from 1.66 to 1.90 s,
    #      which left the old ladder ([1.55, 1.9, ...]) with nothing genuinely
    #      below the threshold - 1.55 was the only sub-tau_a* rung and 1.9 sat
    #      exactly on it. 1.2 and 1.5 restore two clear rungs below.
    #      RE-CHECK THIS if the gains move again: tau_a* = T_f + ln2/lambda
    #      with lambda = min(K_X, K_TH, K_V, K_W)/2, so every gain change
    #      shifts it. `check` prints the current value.
    "E4": dict(lap_T_s=[34.0, 20.0], repeats=2),
    #    ^^ BROKEN, and it was broken before the lemniscate was resized.
    #       E4 needs one lap that SATISFIES Corollary 1 and one that VIOLATES
    #       it. No lap time does the second while staying under the V_MAX =
    #       1.2 m/s supervisor, on either shape:
    #
    #         2.5 x 1.2 (old)   T=20 -> budget  7.33  PASS,     v_max 1.09
    #                           T=16 -> budget 10.35  PASS,     v_max 1.36 X
    #                           T=13 -> budget 14.60  VIOLATED, v_max 1.67 X
    #         5.0 x 2.0 (now)   T=20 -> budget  8.29  PASS,     v_max 2.01 X
    #                           T=16 -> budget 12.21  VIOLATED, v_max 2.51 X
    #
    #       Every violating lap is also an aborting lap, so the "infeasible"
    #       trial stops on the speed supervisor instead of showing the torque
    #       clamp - and the current pair does not even violate. The cause is
    #       that TAU_MAX = 11.0 N m is generous for this robot at any speed it
    #       is allowed to reach.
    #       THREE WAYS OUT, none of them a lap time:
    #         (a) run E4 LOADED - payload raises sup|tau_ff| at fixed speed;
    #         (b) declare a reduced tau_max for the E4 comparison and drive
    #             against that (honest, and it is what Corollary 1 is about:
    #             a budget, not a motor); or
    #         (c) a tighter shape at the same speed, which raises curvature
    #             and hence the yaw feedforward.
    #       Decide before running E4. E1 is unaffected.
    #
    # RE-CHECKED 2026-09-09, casters inflated. Corollary 1, sup|tau_ff| +
    # margin, against TAU_MAX = 11.0 N m:
    #
    #                        0 kg                 21 kg
    #     E1 T=40 s      2.85 + 1.27 = 4.12   4.49 + 1.99 =  6.48   PASS
    #     E0             4.85 + 1.27 = 6.12   6.40 + 1.99 =  8.39   PASS
    #     E2             2.26 + 1.27 = 3.53   2.26 + 1.99 =  4.25   PASS
    #     E4 T=34 s      3.33 + 1.27 = 4.60          (unloaded)     PASS
    #     E4 T=20 s      6.59 + 1.27 = 7.86          (unloaded)     PASS
    #     E3 any tau_a   7.26 + 1.27 = 8.53          (unloaded)     PASS
    #
    # Everything passes with room. Inflating the caster tyres is what did it:
    # Mbar fell 20.90 -> 13.87 N m and the margin with it, 1.91 -> 1.27. E0
    # at 21 kg was the binding case at 10.50 of 11.0 and is now 8.39, so the
    # GEAR_ETA guess no longer threatens it - eta would have to be below
    # 0.65, not 0.81, before E0 left the certificate.
    #
    # E3 reports the same number at every tau_a, which is the point of that
    # experiment: identical reversal events, only the spacing changes. If the
    # column ever stops being flat, suspect the reference generator before
    # the robot - it was wrong once already (see PulseShuttle.local).
    #
    # These numbers move with C_RR_HAT, which is <<PROVISIONAL>>. Re-derive
    # the whole table after `calib crr` produces a fit worth the name.
    # Re-check any change with
    #   python3 acc_robot.py run E4 --set LEMNI_T=<T> --dry-run
}

# --- run / logging / real time -----------------------------------------------
DURATION_S   = 40.0
OUTPUT_DIR   = "./data"
ARM_COUNTDOWN = 3.0
CONSOLE_HZ   = 2.0
SCHED_FIFO   = True
RT_PRIORITY  = 80
CPU_AFFINITY = [3]      # pair with isolcpus=3 in /boot/firmware/cmdline.txt
IO_THREAD_CPUS = []     # CPUs for the serial/UWB/IMU reader threads.
                        # [] means "everything except CPU_AFFINITY", which is
                        # what you want: those threads must NOT inherit the
                        # control loop's SCHED_FIFO on its isolated core.
LOCK_MEMORY  = True
WARN_LATE_US = 2000
# #############################################################################
# #                        END OF CONFIGURATION                               #
# #############################################################################
