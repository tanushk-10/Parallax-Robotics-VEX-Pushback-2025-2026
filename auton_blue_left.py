# ============================================================
#  AUTON, BLUE LEFT  -  VEX V5RC Override  -  VEXcode V5 Python
#
#  One file per starting spot. This one is the blue LEFT quadrant.
#  auton.py is the blue RIGHT route this was copied from.
#
#  The Toggle, the preloaded pin, then a second pin, both scored
#  in our Alliance Goal.
#  The Toggle disc is on the BACK of the robot and the claw is on
#  the FRONT. So the back sets the Toggle at the wall, and from then
#  on the robot drives claw first to the goal and to the next pin.
#
#  THE ROUTE
#    1. spin the Toggle
#    2. forward off the wall
#    3. turn 90 LEFT, forward to the goal, drop the preloaded pin
#    4. back the same distance, turn back to straight
#    5. forward to the next pin, grab it, lift it a little
#    6. back the same distance, turn 90 LEFT again
#    7. forward to the goal, drop the second pin
#
#  WHERE TO PUT THE ROBOT
#    Blue, LEFT quadrant. Against the left-hand wall, under that
#    wall's Toggle, rotated 45 degrees so the back-LEFT corner (the
#    one the disc is on) touches the wall. That is the same tilt as
#    the blue right start; only the goal is on the other side.
#    Pin in the claw, nothing touching the Toggle.
#    LIFT ALL THE WAY DOWN: the routine does not home it, it takes
#    wherever the arm is at the start as the bottom.
#
#  HOW TO RUN IT
#    Press Run. Two second countdown, then it goes. No field control
#    needed, no button. That is STANDALONE below.
#
#  WHICH MODE
#    SELFTEST  - test each subsystem one at a time (start here)
#    BRING_UP  - skip the Toggle, go straight to driving
#    MEASURE   - do not drive; push the robot to read the gear ratio
#    STEP_MODE - one move per press of A, for tape measuring
#    none of them - run the real routine
#
#  EVERYTHING YOU EDIT IS IN THE SETTINGS BLOCK BELOW.
#  Below that is implementation. Reference notes are at the bottom.
# ============================================================

from vex import *
import math

brain = Brain()
controller = Controller()

BUILD = "blue left v5"


# ############################################################
# #                                                          #
# #                      S E T T I N G S                     #
# #                                                          #
# ############################################################

# ============================================================
#  >>>  START HERE  <<<
#
#  Things still WRONG or UNKNOWN, in the order to fix them.
#  Search this file for  "FIX ME"  to jump to each one.
#
#    [x] 1. SELFTEST           - DONE, drive/turn/lift all work.
#    [~] 2. TRACK_WIDTH        - trimmed to 11.86, re-check the turn.
#    [ ] 3. SCORE_LIFT_DEG     - RE-MEASURE. 350 was set with green lift
#                                cartridges; the lift is on blue now.
#    [ ] 4. CLAW_REACH_IN      - never measured. Bumper hits goal.
#    [ ] 5. TOGGLE_SPIN_DIR    - unknown which way rolls it right.
#    [x] 6. DRIVE_GEAR_RATIO   - DONE, measured 2.137.
#    [ ] 7. THE LEGS           - v1 over-turned badly. v3 is 4 in,
#                                a slow 90 LEFT, 9.5 in forward to the
#                                goal. Not run yet.
#    [ ] 8. THE SECOND PIN     - DRIVE_TO_PIN_IN and CARRY_LIFT_DEG
#                                are guesses. Measure both.
#    [ ] 9. THE CLOCK          - the lift moves while the robot does,
#                                so two pins fit in 15 s. Read "DONE"
#                                on the brain for the real time. See
#                                THE CLOCK below.
#    [x] 10. DRIVE CARTRIDGE   - FIXED in v5. The drive motors are BLUE
#                                (600 rpm) and the code said green. The
#                                v4 field run drove 4 in as about 10 and
#                                turned 90 as about 405 because of it.
#                                v5 not run yet.
#
#  Already fixed, do not undo:
#    DRIVE_GEAR_RATIO -> 2.137       (measured; turn was 10 not 65)
#    lift now raises on raw volts    (it never rose before)
#    TOGGLE_SPIN_PCT 60 -> 100       (Toggle spin was weak)
# ============================================================

# ---------------- MODES ----------------

SELFTEST = False       # <<<<< FIX ME 1: SET True AND RUN THIS FIRST
                       #       tests every subsystem one at a time
BRING_UP = False       # skip the Toggle, drive immediately
MEASURE_MODE = False   # do not drive; read the gear ratio by hand
STEP_MODE = False      # one move per press of A

# TURN_TEST: four 90 degree RIGHT turns and nothing else. The robot
# should finish facing exactly where it started. Error compounds, so
# a 5 percent error that is only 4 degrees on one turn shows up as 18
# degrees after four - far easier to see by eye than one turn is.
#
# Square the robot on a tile seam first. Then:
#     new TRACK_WIDTH = old * 360 / (360 + degrees it went PAST)
# Overshoots (past the start) -> lower it. Stops short -> raise it.
TURN_TEST = False
STANDALONE = True      # run on the Run button, no Competition object

MEASURE_DISTANCE_IN = 24.0   # how far you push it in MEASURE_MODE
BENCH_START_DELAY_MS = 2000  # countdown before it moves
START_DELAY_MS = 0           # extra delay inside the routine; 0 at a comp


# ---------------- DRIVETRAIN ----------------

WHEEL_CIRCUMFERENCE = 12.56  # 4 in wheel. A 3.25 in wheel is 10.21
# <<<<< FIX ME 2: NEVER MEASURED. Decides whether a 54 degree turn
#       is really 54.
#
#       SIDE TO SIDE, across the robot - NOT front to back:
#
#                  FRONT
#          +-----------------+
#         (L)               (R)
#         (L)               (R)
#          +-----------------+
#             BACK (Toggle disc)      the claw is on the FRONT
#          |<-- TRACK_WIDTH -->|
#
#       Centre of the left tread to centre of the right tread,
#       perpendicular to the way the robot drives. Four wheels:
#       either pair, same number.
#
#       Pivoting in place, the wheels trace a circle whose
#       DIAMETER is this gap, and that circle is what turns
#       "54 degrees" into inches of wheel travel.
#
#       TRIMMING IT. Run SELFTEST, watch "turn RIGHT 90", and
#       measure what it actually turned. Then:
#
#            new TRACK_WIDTH = 14.5 * 90 / (degrees it really turned)
#
#       turned  80 -> 16.31     turned  95 -> 13.74
#       turned  85 -> 15.35     turned 100 -> 13.05
#       turned  90 -> 14.50     turned 105 -> 12.43
#
#       Under-turns -> RAISE it. Over-turns -> LOWER it.
#
#       If RIGHT and LEFT are off by DIFFERENT amounts, this
#       constant will not fix that - both turns share it. That is
#       one side slipping or dragging, and it is mechanical.
#
#       (Front to back is a different constant: see
#        TURN_CENTER_FROM_BACK_IN below.)
TRACK_WIDTH = 10.6           # TRIMMED BY TEST, not by tape.
                             # tape 14.5 -> over-turned ~110 -> 11.86
                             # 11.86 -> still slightly over -> 11.25
                             # 11.25 -> still over -> 10.6 (current)
                             # still over? new = 10.6 * 90 / actual
# The drive motors have BLUE cartridges. This and the four drive
# Motor(...) lines under DEVICES must both say blue. When they said
# green, the motors reported a third of the distance they had really
# turned, so every drive and every turn went about 3 times too far.
DRIVE_MOTOR_RPM = 600        # blue cartridge

# Motor turns per wheel turn. 3.5 = our 2:7 gearing, small gear on
# the motor (24t -> 84t). CONFIRMED: the selftest drives correctly
# with this value.
#
# The push test once read 2.137, which is what you get from pushing
# about 15 in instead of 24, or from the wheels slipping under your
# hand. The tooth count won. Do not "fix" this from a push test
# unless the selftest distances actually come out wrong.
DRIVE_GEAR_RATIO = 3.5


# ---------------- OUR ROBOT ----------------

ROBOT_LENGTH_IN = 18.0   # back bumper to front face
ROBOT_WIDTH_IN = 18.0    # side to side

# Back bumper to the point it pivots around (middle of the drive
# wheels). Half the length on most drivetrains.
TURN_CENTER_FROM_BACK_IN = ROBOT_LENGTH_IN / 2.0

# How far PAST the front bumper the held pin sits, with the lift up
# and the wrist over. 0 = inside our footprint. MEASURE THIS: under
# 2.8 the bumper hits the goal base instead of the pin going in.
# <<<<< FIX ME 4: NEVER MEASURED. At 0.0 the brain warns the bumper
#       hits the goal base instead of the pin going in.
CLAW_REACH_IN = 0.0

# Pin off the centre line, looking forward. + is right, - is left.
CLAW_SIDE_OFFSET_IN = 0.0

# Which side of the BACK the Toggle disc is on, looking FORWARD from
# inside the robot. Ours is LEFT. A tilted robot touches the wall
# with one back corner only, and the disc must be on that corner.
DISC_ON_RIGHT = False


# ---------------- THE ROUTE ----------------

MIRROR_TURNS = False    # False = blue LEFT quadrant (or red RIGHT)
# Tilt on the wall. 0 = square. Negative here because the Toggle
# disc is on the back-LEFT corner and that corner has to be the one
# on the wall; +45 would put the back-RIGHT corner there instead.
START_ANGLE_DEG = -45.0

# THE LEGS, set by hand from the first field run (v1 drove
# 8 in, was asked for 150 degrees and spun far past it).
# Each one: a number is used as it stands, None = use the route maths.
DRIVE_OFF_WALL_IN = 4.0   # forward off the wall. Was 8, halved.
TURN_DEG = -90.0          # the turn to face the goal. + is RIGHT,
                          # - is LEFT. Was +90: the goal is on the left.
                          # The robot turns the opposite way by the
                          # same amount to face straight again.
FORWARD_TO_GOAL_IN = 9.5  # forward into the goal, claw first. It backs
                          # off this same distance after the first pin.

# THE SECOND PIN. After the first pin is dropped the robot backs off
# the goal, turns back to straight, drives forward to the next pin,
# grabs it, lifts it a little, then goes back and scores it the same
# way as the first.
# False = stop after the first pin. Use that if two pins do not fit
# in the 15 seconds.
SECOND_PIN = True
# <<<<< FIX ME 8: NOT MEASURED. Forward from the turning spot to the
#       next pin. The pin is a little over 12 in from the START, and
#       the robot has already driven DRIVE_OFF_WALL_IN of that, so
#       this is what is left. Run STEP_MODE and tape measure it.
#       The robot backs up this same distance afterwards.
DRIVE_TO_PIN_IN = 9.0
# <<<<< FIX ME 8: A GUESS. How far the lift comes up once the pin is
#       gripped, before the robot moves, in lift motor degrees.
#       Just enough to get the pin off the floor. SCORE_LIFT_DEG is
#       the full height, for comparison.
CARRY_LIFT_DEG = 60.0

# THE CLOCK. Two pins is about 50 in of driving and three 90 degree
# turns. On blue cartridges this drivetrain tops out near 36 in a
# second, so there is time to spare and none of these needs to be
# anywhere near 100. Percent of top speed:
#   50 on a straight is about 18 in a second
#   35 on a turn is about 135 degrees a second
#   Runs out of time     -> raise DRIVE_SPEED_PCT and TURN_SPEED_PCT
#                           by 10 each.
#   Moves land wrong     -> lower them. There is room to.
#   Still does not fit   -> SECOND_PIN = False.
DRIVE_SPEED_PCT = 50      # every straight leg except the one below
PIN_SPEED_PCT = 35        # the leg that drives the open claw onto the
                          # pin. Lower it if the claw knocks the pin over.
# Every turn, percent.
# If a 90 is not 90, read the brain after the turn. It shows
# "turn ask 90 enc NN":
#   enc near 90, robot is not  -> TRACK_WIDTH is off:
#       new TRACK_WIDTH = old * 90 / (degrees it really turned)
#   enc far from 90            -> the turn never finished (TIMEOUT)
#                                 or the encoders are not being read
TURN_SPEED_PCT = 35

# Only used when TURN_DEG is None. Extra degrees on the ONE auton turn, on top of whatever the route
# maths works out. Positive always means "turn further", whichever
# way it is already going.
#
# WHICH KNOB TO USE:
#   a commanded 90 in SELFTEST is not 90   -> TRACK_WIDTH, line 129
#                                             (that one scales EVERY turn)
#   90 is 90, but the auton still does not
#   end up pointing at the goal            -> TURN_TRIM_DEG, here
#                                             (only the auton turn)
#
# The second case means the geometry model is slightly off - the
# robot does not start exactly where the maths assumes - and no
# amount of TRACK_WIDTH fiddling fixes that without breaking the
# turns that are already right.
#
# Turn short of the goal by ~5 deg? Put 5 here. Overshoots it? -5.
# 0 here: the 40 in auton.py was found on the blue RIGHT route.
TURN_TRIM_DEG = 0.0

OVERSHOOT_IN = 0.0      # extra on the last leg, to trim where it lands
BACK_AWAY_IN = 6.0      # pull off the goal at the end


# ---------------- TOGGLE ----------------

SPIN_TOGGLE_FIRST = True
# Turns of the PORT15 motor, counted on its encoder, not timed. At
# 100 percent on a green cartridge two turns take roughly 0.7 s.
# If the mech is geared, this is motor turns, not disc turns.
TOGGLE_TURNS = 2.0
TOGGLE_TIMEOUT_MS = 3000    # give up if it jams, so the route still runs
TOGGLE_SPIN_PCT = 100       # FIXED: was 60, you asked for stronger
# <<<<< FIX ME 5: nobody has checked which way rolls the Toggle to
#       our colour. Wrong way -> change to FORWARD.
#       REVERSE was set when the intake chain spun the Toggle. The
#       PORT15 toggle mech spins it now and may need FORWARD.
TOGGLE_SPIN_DIR = REVERSE


# ---------------- LIFT ----------------

# No homing: the arm always starts at the bottom, so the routine
# calls that zero and does not move the lift until it raises to score.
SCORE_LIFT_DEG = 350.0       # field value from competition.py, 2026-09-26 (bench measured 270)
# FIXED: the lift never rose because it used spin_to_position at 60
# percent. It now goes up on raw volts, like driver_control.py.
LIFT_VOLTS = 12.0       # UP runs on raw volts; this arm needs all of it
LIFT_DOWN_PCT = 100     # full speed for now (was 35). Lower it if the arm slams the bottom
# How fast the hold may pull the arm back to where it stopped. Same
# as HOLD_SPEED_PCT in driver_control.py: at 100 the arm coasted past
# on the blue cartridges and the hold yanked it back at full speed.
LIFT_HOLD_PCT = 25
LIFT_TOL_DEG = 5
LIFT_TIMEOUT_MS = 2500


# ---------------- CLAW ----------------

PRELOAD_PIN = True         # grip closed at boot, on the preloaded pin
PNEUMATIC_SETTLE_MS = 300  # air takes a moment to move the piston


# ---------------- DRIVE TUNING ----------------

# There are no KP gains here any more. Each drive motor is handed a
# target and a top speed and its own built-in controller slows it
# into the target, so the only speed knobs are the three percents
# under THE CLOCK. The numbers below only decide when a move counts
# as finished.
DRIVE_TOL_IN = 0.5         # close enough on distance
TURN_TOL_DEG = 2.0         # close enough on turns
SETTLE_SPEED_IN_S = 1.0    # "stopped" = wheels slower than this
SETTLE_MS = 100            # ...while close, for this long
MOVE_TIMEOUT_FACTOR = 2.5  # times the ideal duration, before giving up

AUTON_TIME_LIMIT_MS = 14500  # hard stop. Never raise past 15000.


# ############################################################
# #                 END OF SETTINGS                          #
# #   Below here is implementation. Field numbers come from   #
# #   the Game Manual drawings and should not need editing.   #
# ############################################################


# ============================================================
#  DEVICES  -  ports must match driver_control.py
# ============================================================

# Do NOT flip these reverse flags to fix forward/backward: that
# also flips the turning. Use REVERSE_FORWARD below instead.
# BLUE 600 rpm cartridges, so RATIO_6_1. This is not just a label:
# the motor uses it to turn its encoder counts into degrees. With
# RATIO_18_1 on a blue motor every position read back is a third of
# the truth. Keep DRIVE_MOTOR_RPM in the settings the same colour.
left_motor_a = Motor(Ports.PORT11, GearSetting.RATIO_6_1, True)    # back left
left_motor_b = Motor(Ports.PORT12, GearSetting.RATIO_6_1, True)    # front left
left_drive = MotorGroup(left_motor_a, left_motor_b)

right_motor_a = Motor(Ports.PORT13, GearSetting.RATIO_6_1, False)  # back right
right_motor_b = Motor(Ports.PORT14, GearSetting.RATIO_6_1, False)  # front right
right_drive = MotorGroup(right_motor_a, right_motor_b)

# True = swap which way is forward and backward, and nothing else.
# Turning is not touched. True because forward drove the robot
# backward. Keep it the same in driver_control.py and
# competition.py.
REVERSE_FORWARD = True

# Blue 600 rpm cartridges. Must match the real motors, and
# LIFT_CARTRIDGE in driver_control.py and competition.py.
lift_left = Motor(Ports.PORT10, GearSetting.RATIO_6_1, False)
lift_right = Motor(Ports.PORT9, GearSetting.RATIO_6_1, True)
lift = MotorGroup(lift_left, lift_right)

# Toggle mech on PORT15: the motor that spins the Toggle disc. The
# robot has no intake any more, so nothing is on PORT8. Check the
# cartridge (green assumed) and the reverse flag.
# Keep it the same in driver_control.py and competition.py.
toggle_motor = Motor(Ports.PORT15, GearSetting.RATIO_18_1, False)

claw_pivot = DigitalOut(brain.three_wire_port.a)   # wrist, up / down
claw_grab = DigitalOut(brain.three_wire_port.b)    # fingers, grip / release


# ============================================================
#  FIELD  -  Game Manual v1.0, Appendix A, sheets A10 and A12
# ============================================================

FIELD_INSIDE_IN = 140.41   # inside wall to wall

GOAL_X_IN = 46.66          # our Alliance Goal, on the goal grid
GOAL_Y_IN = 23.11          # ...23.11 in out from our wall
GOAL_BASE_DIAMETER_IN = 5.61

START_X_IN = 70.20         # middle of the wall = middle of the Toggle

# Cup/pin/cup groups sit against the wall either side of the Toggle.
# Starting in contact with one is illegal <SG1>b.
WALL_GAP_LEFT_IN = 51.40
WALL_GAP_RIGHT_IN = 89.01

PI = 3.14159265


# ============================================================
#  ROUTE MATH  -  all derived. Change the settings, not this.
#
#  Local frame: we face INTO the field. "out" is away from our wall,
#  "lat" is to our right. Our goal sits 23.11 out and 23.55 to one
#  side, which side depending on the quadrant.
# ============================================================

_SIDE = -1 if MIRROR_TURNS else 1
_HALF = ROBOT_LENGTH_IN / 2.0

GOAL_OUT_IN = GOAL_Y_IN
GOAL_LAT_IN = -_SIDE * (FIELD_INSIDE_IN / 2.0 - GOAL_X_IN)

_A = math.radians(_SIDE * START_ANGLE_DEG)

# Rearmost corner on the wall, so the centre sits this far out.
START_OUT_IN = _HALF * (abs(math.cos(_A)) + abs(math.sin(_A)))

if DRIVE_OFF_WALL_IN is None:
    if abs(START_ANGLE_DEG) < 1.0:
        # Square: stop level with the goal, so the turn is a clean 90.
        DRIVE_OFF_WALL_IN = GOAL_OUT_IN - TURN_CENTER_FROM_BACK_IN
    else:
        # Tilted: clear the wall to pivot, plus real margin. At 45 deg
        # the max() term is exactly zero, so this margin IS the leg -
        # it was 2.0 once and the robot barely twitched.
        DRIVE_OFF_WALL_IN = max(
            0.0, math.sqrt(2.0) * _HALF - START_OUT_IN) + 8.0

_c_out = START_OUT_IN + DRIVE_OFF_WALL_IN * math.cos(_A)
_c_lat = DRIVE_OFF_WALL_IN * math.sin(_A)

_v_out = GOAL_OUT_IN - _c_out
_v_lat = GOAL_LAT_IN - _c_lat
_range = math.sqrt(_v_out * _v_out + _v_lat * _v_lat)

# Point the FRONT down that line: the claw is on the front.
TURN_TO_GOAL_DEG = math.degrees(math.atan2(_v_lat, _v_out) - _A)
while TURN_TO_GOAL_DEG > 180.0:
    TURN_TO_GOAL_DEG -= 360.0
while TURN_TO_GOAL_DEG < -180.0:
    TURN_TO_GOAL_DEG += 360.0

# Hand trim, applied in whichever direction the turn already goes.
if TURN_TO_GOAL_DEG < 0:
    TURN_TO_GOAL_DEG -= TURN_TRIM_DEG
else:
    TURN_TO_GOAL_DEG += TURN_TRIM_DEG

# Positive = driven FORWARD, claw first.
DRIVE_TO_GOAL_IN = (_range - (ROBOT_LENGTH_IN - TURN_CENTER_FROM_BACK_IN)
                    - CLAW_REACH_IN + OVERSHOOT_IN)

# Hand-set legs win over the maths above.
if TURN_DEG is not None:
    TURN_TO_GOAL_DEG = TURN_DEG
if FORWARD_TO_GOAL_IN is not None:
    DRIVE_TO_GOAL_IN = abs(FORWARD_TO_GOAL_IN)

# Startup checks, shown on the brain.
_TOUCH_RIGHT = (_SIDE * START_ANGLE_DEG) > 0
DISC_AT_WALL = (abs(START_ANGLE_DEG) < 1.0
                or _TOUCH_RIGHT == DISC_ON_RIGHT)
DISC_GAP_IN = 0.0 if DISC_AT_WALL else 2.0 * _HALF * abs(math.sin(_A))
TURN_CLEARS_WALL = _c_out >= math.sqrt(2.0) * _HALF
BUMPER_HITS_GOAL = (CLAW_REACH_IN - OVERSHOOT_IN
                    < GOAL_BASE_DIAMETER_IN / 2.0)
START_SPOT_BAD = (START_X_IN - ROBOT_WIDTH_IN / 2.0 <= WALL_GAP_LEFT_IN
                  or START_X_IN + ROBOT_WIDTH_IN / 2.0 >= WALL_GAP_RIGHT_IN)


# ============================================================
#  STATE
# ============================================================

step_number = 0
last_turn = ""   # result of the last turn, kept on screen
bench_run = False


# ============================================================
#  HELPERS
# ============================================================

def sign_of(x):
    if x < 0:
        return -1
    return 1


def out_of_time():
    # Every move checks this so nothing runs past the whistle.
    # Off on the bench in STEP_MODE and SELFTEST, where the clock
    # keeps running while you measure and would kill every move.
    if SELFTEST:
        return False
    if STEP_MODE and bench_run:
        return False
    return brain.timer.time(MSEC) >= AUTON_TIME_LIMIT_MS


def motor_deg_per_inch():
    return (360.0 / WHEEL_CIRCUMFERENCE) * DRIVE_GEAR_RATIO


def top_speed_in_s(pct):
    return (DRIVE_MOTOR_RPM * pct / 100.0 / DRIVE_GEAR_RATIO
            * WHEEL_CIRCUMFERENCE / 60.0)


def move_timeout_ms(inches, pct):
    return int(1500 + MOVE_TIMEOUT_FACTOR * abs(inches)
               / top_speed_in_s(pct) * 1000)


def wheel_speed_in_s():
    rpm = (abs(left_drive.velocity(RPM))
           + abs(right_drive.velocity(RPM))) / 2.0
    return rpm * 6.0 / motor_deg_per_inch()


def reset_drive_encoders():
    left_drive.set_position(0, DEGREES)
    right_drive.set_position(0, DEGREES)


def drive_motors_to(left_deg, right_deg, speed):
    # Starts all four drive motors toward a position and returns at
    # once. Each motor runs its own built-in position controller: it
    # travels at "speed" percent and slows itself into the target.
    # Positions are counted from the last reset_drive_encoders().
    left_motor_a.spin_to_position(left_deg, DEGREES, speed, PERCENT, wait=False)
    left_motor_b.spin_to_position(left_deg, DEGREES, speed, PERCENT, wait=False)
    right_motor_a.spin_to_position(right_deg, DEGREES, speed, PERCENT, wait=False)
    right_motor_b.spin_to_position(right_deg, DEGREES, speed, PERCENT, wait=False)


def lift_position():
    return (lift_left.position(DEGREES)
            + lift_right.position(DEGREES)) / 2.0


def status(text):
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print(text)
    brain.screen.set_cursor(2, 1)
    brain.screen.print("t = {:.1f} s".format(brain.timer.time(MSEC) / 1000.0))

    controller.screen.set_cursor(1, 1)
    controller.screen.print("{:<18}".format(text))

    # Redrawn every refresh. A one-off print gets wiped by the
    # clear_screen above before anyone can read it.
    brain.screen.set_cursor(12, 1)
    brain.screen.print("BUILD " + BUILD + "   ")
    if last_turn:
        brain.screen.set_cursor(9, 1)
        brain.screen.print(last_turn)


def step(text):
    global step_number
    step_number += 1
    status("{}. {}".format(step_number, text))

    # Bench only. Under field control nobody can press A.
    if not (STEP_MODE and bench_run):
        return
    brain.screen.set_cursor(4, 1)
    brain.screen.print("STEP MODE - press A")
    while not controller.buttonA.pressing():
        lift_update()
        wait(20, MSEC)
    while controller.buttonA.pressing():
        lift_update()
        wait(20, MSEC)


def time_left_ms():
    # How much of the autonomous budget is left.
    return AUTON_TIME_LIMIT_MS - brain.timer.time(MSEC)


def pause(ms):
    # Never wait past the whistle. Field control disables the robot at
    # 15 s, so a wait that runs over does nothing except make the DONE
    # time look bad - but it also eats budget the tail steps need.
    budget(ms)


def budget(ms):
    # Wait, but never longer than the time we have left. In 20 ms
    # slices, so a lift that is moving still gets stopped on time.
    waited = 0
    while waited < ms and not out_of_time():
        lift_update()
        wait(20, MSEC)
        waited += 20


def countdown(ms):
    left = ms
    while left > 0:
        status("Starting in {:.0f}s".format((left + 999) / 1000))
        wait(250, MSEC)
        left -= 250


# ============================================================
#  MOVEMENT
# ============================================================

def drive_inches(inches, speed=50, timeout_ms=None):
    # Positive forward, negative backward.
    # Straight drives only. turn_degrees() is not affected.
    #
    # The motors run the move themselves (see drive_motors_to). This
    # loop only watches for the finish and keeps the lift serviced.
    # It used to steer the motors itself every 20 ms with hand-tuned
    # gains; those were tuned for the wrong cartridge.
    if out_of_time():
        return
    if REVERSE_FORWARD:
        inches = -inches
    if timeout_ms is None:
        timeout_ms = move_timeout_ms(inches, speed)
    dpi = motor_deg_per_inch()
    target = inches * dpi
    reset_drive_encoders()
    drive_motors_to(target, target, speed)

    elapsed = 0
    settled = 0
    while elapsed < timeout_ms and not out_of_time():
        l = left_drive.position(DEGREES)
        r = right_drive.position(DEGREES)
        error_in = (target - (l + r) / 2.0) / dpi

        # Done only once close AND stopped. Quitting the moment we
        # are close leaves it rolling and it coasts past the mark.
        close = abs(error_in) < DRIVE_TOL_IN
        if close and wheel_speed_in_s() < SETTLE_SPEED_IN_S:
            settled += 20
            if settled >= SETTLE_MS:
                break
        else:
            settled = 0

        lift_update()
        wait(20, MSEC)
        elapsed += 20

    left_drive.stop()
    right_drive.stop()


def turn_degrees(angle, speed=40, timeout_ms=None):
    # Positive turns right. One robot degree is a little arc of the
    # turning circle, which is where TRACK_WIDTH comes in.
    # The two sides are sent equal and opposite distances.
    global last_turn
    if out_of_time():
        return
    if timeout_ms is None:
        timeout_ms = move_timeout_ms(
            abs(angle) * PI * TRACK_WIDTH / 360.0, speed)
    dpi = motor_deg_per_inch()
    per_robot_deg = (PI * TRACK_WIDTH / 360.0) * dpi
    direction = sign_of(angle)
    target_deg = abs(angle)

    reset_drive_encoders()
    side = direction * target_deg * per_robot_deg
    drive_motors_to(side, -side, speed)

    elapsed = 0
    settled = 0
    while elapsed < timeout_ms and not out_of_time():
        l = left_drive.position(DEGREES) * direction
        r = right_drive.position(DEGREES) * direction * -1
        error_deg = target_deg - ((l + r) / 2.0) / per_robot_deg

        close = abs(error_deg) < TURN_TOL_DEG
        if close and wheel_speed_in_s() < SETTLE_SPEED_IN_S:
            settled += 20
            if settled >= SETTLE_MS:
                break
        else:
            settled = 0

        lift_update()
        wait(20, MSEC)
        elapsed += 20

    left_drive.stop()
    right_drive.stop()

    # What the ENCODERS think we turned, and whether the loop
    # finished or timed out. Stored, not just printed, so status()
    # can keep redrawing it - a one-off print is wiped by the next
    # step's clear_screen before anyone can read it.
    #
    #   says 90, robot turned 80  -> TRACK_WIDTH wrong, trim it
    #   says 60, robot turned 60  -> never finished: power or timeout
    done = ((left_drive.position(DEGREES) * direction
             + right_drive.position(DEGREES) * direction * -1) / 2.0
            ) / per_robot_deg
    last_turn = "turn ask {:.0f} enc {:.0f} {:<7}".format(
        target_deg, done, "TIMEOUT" if elapsed >= timeout_ms else "ok")
    brain.screen.set_cursor(9, 1)
    brain.screen.print(last_turn)


# ============================================================
#  CLAW
# ============================================================

def wrist_up():
    claw_pivot.set(True)
    budget(PNEUMATIC_SETTLE_MS)


def wrist_down():
    claw_pivot.set(False)
    budget(PNEUMATIC_SETTLE_MS)


def grip_close():
    claw_grab.set(True)
    budget(PNEUMATIC_SETTLE_MS)


def grip_open():
    claw_grab.set(False)
    budget(PNEUMATIC_SETTLE_MS)


# ============================================================
#  LIFT
# ============================================================

def lift_zero():
    # The arm starts at the bottom, so call where it is now zero.
    # Encoders only: this does not move the lift or power it.
    lift_left.set_position(0, DEGREES)
    lift_right.set_position(0, DEGREES)


# The lift moves WHILE the robot drives and turns. 15 seconds is not
# enough to stand still and wait for it.
#   lift_start()  sets it going and returns at once
#   lift_update() is called by every loop that waits (drives, turns,
#                 pauses) and stops the arm when it arrives
#   lift_wait()   blocks until it has arrived
#   lift_to()     start and wait, for when nothing else is moving
lift_goal = None        # where the arm is heading. None = not moving
lift_going_up = False
lift_start_ms = 0


def lift_start(target_deg):
    # UP runs on raw volts. spin_to_position asks for a velocity and
    # the built-in loop backs off long before a 1:1 DR4B breaks free -
    # driver_control.py found the same thing. DOWN is on velocity, so
    # the motors brake the fall.
    global lift_goal, lift_going_up, lift_start_ms
    if out_of_time():
        return

    lift.set_stopping(HOLD)
    lift.set_max_torque(100, PERCENT)

    lift_going_up = target_deg > lift_position()
    if lift_going_up:
        lift_left.spin(FORWARD, LIFT_VOLTS, VOLT)
        lift_right.spin(FORWARD, LIFT_VOLTS, VOLT)
    else:
        lift_left.spin(REVERSE, LIFT_DOWN_PCT, PERCENT)
        lift_right.spin(REVERSE, LIFT_DOWN_PCT, PERCENT)

    lift_goal = target_deg
    lift_start_ms = brain.timer.time(MSEC)


def lift_update():
    # Cheap when the lift is not moving: one check and out.
    global lift_goal
    if lift_goal is None:
        return

    pos = lift_position()
    moving_ms = brain.timer.time(MSEC) - lift_start_ms
    if lift_going_up:
        arrived = pos >= lift_goal - LIFT_TOL_DEG
    else:
        arrived = pos <= lift_goal + LIFT_TOL_DEG
        # Sitting on the bottom stop counts as down, whatever the
        # encoder says. Without this, a zero that is a few degrees
        # off keeps pushing into the stop until LIFT_TIMEOUT_MS, and
        # the robot waits for it with the clock running.
        stopped = (abs(lift_left.velocity(RPM))
                   + abs(lift_right.velocity(RPM))) < 4
        if moving_ms >= 300 and stopped:
            arrived = True
    gave_up = moving_ms >= LIFT_TIMEOUT_MS
    if not (arrived or gave_up or out_of_time()):
        return

    # Hold where each motor actually ended up. Holding both to one
    # shared number makes them fight over gear backlash.
    lift_left.spin_to_position(lift_left.position(DEGREES), DEGREES,
                               LIFT_HOLD_PCT, PERCENT, wait=False)
    lift_right.spin_to_position(lift_right.position(DEGREES), DEGREES,
                                LIFT_HOLD_PCT, PERCENT, wait=False)

    if not arrived:
        # On a row status() does not immediately wipe, or a short arm
        # reads as a drive problem.
        brain.screen.set_cursor(10, 1)
        brain.screen.print("LIFT SHORT {:.0f} of {:.0f}   ".format(
            pos, lift_goal))
    lift_goal = None


def lift_wait():
    while lift_goal is not None:
        lift_update()
        wait(20, MSEC)


def lift_to(target_deg):
    lift_start(target_deg)
    lift_wait()


# ============================================================
#  TOGGLE
# ============================================================

def spin_toggle():
    # Roll the Toggle to our colour, then stop and drive away - it
    # only counts once nothing is touching it <SC4>.
    # Spun by the toggle mech on PORT15.
    if not toggle_motor.installed():
        status("NO TOGGLE MOTOR p15")
        wait(700, MSEC)
        return

    # A set number of turns on the motor's own encoder. spin_for
    # slows into the target instead of coasting past it. We watch the
    # encoder ourselves so a jammed Toggle cannot hang the routine.
    toggle_motor.set_stopping(HOLD)
    toggle_motor.set_max_torque(100, PERCENT)
    toggle_motor.set_position(0, TURNS)
    toggle_motor.spin_for(TOGGLE_SPIN_DIR, TOGGLE_TURNS, TURNS,
                          TOGGLE_SPIN_PCT, PERCENT, wait=False)

    waited = 0
    turned = 0.0
    while waited < TOGGLE_TIMEOUT_MS and not out_of_time():
        turned = abs(toggle_motor.position(TURNS))
        if turned >= TOGGLE_TURNS - 0.03:
            break
        wait(20, MSEC)
        waited += 20

    toggle_motor.stop()

    if turned < TOGGLE_TURNS - 0.03:
        # Same idea as LIFT SHORT: say so, on a row that stays put.
        brain.screen.set_cursor(11, 1)
        brain.screen.print("TOGGLE SHORT {:.2f} of {:.1f}   ".format(
            turned, TOGGLE_TURNS))


# ============================================================
#  THE ROUTINE
# ============================================================

def autonomous():
    global step_number
    step_number = 0

    left_drive.set_stopping(BRAKE)
    right_drive.set_stopping(BRAKE)
    toggle_motor.set_stopping(HOLD)
    toggle_motor.stop()

    brain.timer.clear()          # the 15 s clock starts here

    if START_DELAY_MS > 0:
        status("Starting in {:.0f}s".format(START_DELAY_MS / 1000.0))
        wait(START_DELAY_MS, MSEC)

    # Grip the preload, wrist down while driving to keep the load low.
    if PRELOAD_PIN:
        claw_grab.set(True)
    claw_pivot.set(False)

    # The lift is not moved or powered here. It first moves during
    # the first turn.
    lift_zero()

    # Toggle first, while the disc is still parked at the bar. The
    # yellow pin already in this quadrant's neutral goal becomes ours
    # once it is set <SC5>.
    if SPIN_TOGGLE_FIRST and not BRING_UP:
        step("spin toggle")
        spin_toggle()

    # No pauses between moves: every drive and turn already waits
    # until the wheels have stopped before it returns.
    step("off wall {:.1f}in".format(DRIVE_OFF_WALL_IN))
    drive_inches(DRIVE_OFF_WALL_IN, DRIVE_SPEED_PCT)

    # The arm goes up DURING the turn, so it is at height by the time
    # we face the goal.
    step("turn {:.0f} + raise".format(TURN_TO_GOAL_DEG))
    lift_start(SCORE_LIFT_DEG)
    turn_degrees(TURN_TO_GOAL_DEG, TURN_SPEED_PCT)

    score_pin()                  # the preloaded pin
    if stopped_for_time():
        return

    if SECOND_PIN:
        # Back off the goal the same distance we drove into it, so we
        # are on the spot where we turned.
        step("back {:.1f}in".format(DRIVE_TO_GOAL_IN))
        drive_inches(-DRIVE_TO_GOAL_IN, DRIVE_SPEED_PCT)

        # Arm to the floor DURING the turn, claw still open. Not
        # before: it has to be clear of the goal first.
        step("turn straight + drop")
        claw_pivot.set(False)
        lift_start(0)
        turn_degrees(-TURN_TO_GOAL_DEG, TURN_SPEED_PCT)

        # The arm must be all the way down before the claw gets to
        # the pin, or it comes down on top of it.
        lift_wait()
        step("to pin {:.1f}in".format(DRIVE_TO_PIN_IN))
        drive_inches(DRIVE_TO_PIN_IN, PIN_SPEED_PCT)
        if stopped_for_time():
            return

        step("grab pin")
        grip_close()

        # Off the floor BEFORE the robot moves, or the pin drags.
        step("lift pin {:.0f}deg".format(CARRY_LIFT_DEG))
        lift_to(CARRY_LIFT_DEG)

        step("back {:.1f}in".format(DRIVE_TO_PIN_IN))
        drive_inches(-DRIVE_TO_PIN_IN, DRIVE_SPEED_PCT)

        step("turn {:.0f} + raise".format(TURN_TO_GOAL_DEG))
        lift_start(SCORE_LIFT_DEG)
        turn_degrees(TURN_TO_GOAL_DEG, TURN_SPEED_PCT)
        if stopped_for_time():
            return

        score_pin()              # the second pin
        if stopped_for_time():
            return

    # Both pins are down by here. What is left only tidies up, so it
    # does not matter if the clock cuts it short.
    # Reverse pulls us off the goal, since we drove forward into it.
    step("clear goal {:.0f}in".format(BACK_AWAY_IN))
    drive_inches(-BACK_AWAY_IN, DRIVE_SPEED_PCT)

    step("reset")
    wrist_down()
    lift_to(0)

    left_drive.stop()
    right_drive.stop()
    status("DONE {:.1f}s".format(brain.timer.time(MSEC) / 1000.0))


def score_pin():
    # Scores the pin in the claw. Start facing the goal, on the spot
    # where the robot turned, with the arm already on its way up.
    # The arm must be UP before the approach, so the pin clears the
    # 3.25 in goal instead of hitting its side.
    lift_wait()

    # Forward, because the claw is on the front.
    if abs(DRIVE_TO_GOAL_IN) > 0.1:
        step("to goal {:.1f}in".format(DRIVE_TO_GOAL_IN))
        drive_inches(DRIVE_TO_GOAL_IN, DRIVE_SPEED_PCT)

    # Out of time on the way in: keep hold of the pin instead of
    # letting go of it short of the goal.
    if out_of_time():
        return

    # Wrist over the goal FIRST, then let go. Order matters.
    step("wrist over goal")
    wrist_up()

    step("release pin")
    grip_open()


def stopped_for_time():
    # True once the autonomous clock has run out. The pistons do not
    # check the clock themselves, so without this the rest of the
    # routine would still open and close the claw with the robot
    # standing still.
    if not out_of_time():
        return False
    left_drive.stop()
    right_drive.stop()
    status("STOPPED {:.1f}s".format(brain.timer.time(MSEC) / 1000.0))
    return True


# ============================================================
#  SELFTEST  -  one subsystem at a time
#
#  Nothing here depends on the field or the route maths. Watch the
#  screen; whatever does not happen is the broken thing.
# ============================================================

def turn_test():
    # Four right angles. Ends where it started if TRACK_WIDTH is right.
    brain.timer.clear()
    status("square it on a seam")
    wait(3000, MSEC)
    for i in range(4):
        step("turn {} of 4".format(i + 1))
        turn_degrees(90.0, 40)
        pause(1200)
    left_drive.stop()
    right_drive.stop()
    status("TURN TEST DONE")
    brain.screen.set_cursor(6, 1)
    brain.screen.print("past start -> LOWER TRACK_WIDTH")
    brain.screen.set_cursor(7, 1)
    brain.screen.print("short       -> RAISE it")


def selftest():
    brain.timer.clear()

    step("drive fwd 12in")
    drive_inches(12.0, 60)
    pause(700)

    step("drive back 12in")
    drive_inches(-12.0, 60)
    pause(700)

    # Long pauses here on purpose: measure the REAL angle against a
    # tile seam while the screen still shows what the encoders think.
    step("turn RIGHT 90")
    turn_degrees(90.0, 40)
    pause(4000)

    step("turn LEFT 90")
    turn_degrees(-90.0, 40)
    pause(4000)

    step("lift UP")
    lift_to(SCORE_LIFT_DEG)
    pause(900)

    step("lift DOWN")
    lift_to(0.0)
    pause(900)

    step("wrist UP")
    wrist_up()
    pause(900)

    step("wrist DOWN")
    wrist_down()
    pause(900)

    step("grip OPEN")
    grip_open()
    pause(900)

    step("grip CLOSE")
    grip_close()
    pause(900)

    if toggle_motor.installed():
        step("toggle mech FWD (R1)")
        toggle_motor.set_max_torque(100, PERCENT)
        toggle_motor.spin(FORWARD, 100, PERCENT)
        pause(1500)
        toggle_motor.stop()
        pause(500)

        step("toggle mech REV (R2)")
        toggle_motor.spin(REVERSE, 100, PERCENT)
        pause(1500)
        toggle_motor.stop()
    else:
        step("NO TOGGLE MOTOR p15")
        pause(1500)

    left_drive.stop()
    right_drive.stop()
    status("SELFTEST DONE")


# ============================================================
#  MEASURE MODE
#
#  Finds DRIVE_GEAR_RATIO by experiment instead of counting teeth,
#  and absorbs any error in WHEEL_CIRCUMFERENCE while it does.
#  Also shows the lift angle, for SCORE_LIFT_DEG.
#  Y flips the wrist, A opens/closes the grip.
# ============================================================

def measure_mode():
    left_drive.set_stopping(COAST)
    right_drive.set_stopping(COAST)
    left_drive.stop()
    right_drive.stop()
    lift.set_stopping(COAST)
    lift.stop()
    reset_drive_encoders()
    lift_left.set_position(0, DEGREES)
    lift_right.set_position(0, DEGREES)

    wrist = False
    grip = PRELOAD_PIN
    claw_pivot.set(wrist)
    claw_grab.set(grip)
    y_prev = False
    a_prev = False
    loops = 0

    brain.screen.clear_screen()

    while True:
        y = controller.buttonY.pressing()
        a = controller.buttonA.pressing()
        if y and not y_prev:
            wrist = not wrist
            claw_pivot.set(wrist)
        if a and not a_prev:
            grip = not grip
            claw_grab.set(grip)
        y_prev = y
        a_prev = a

        loops += 1
        wait(20, MSEC)
        if loops % 5 != 0:
            continue

        l = left_drive.position(DEGREES)
        r = right_drive.position(DEGREES)
        ratio = ((l + r) / 2.0) * WHEEL_CIRCUMFERENCE / (
            MEASURE_DISTANCE_IN * 360.0)
        if REVERSE_FORWARD:
            ratio = -ratio      # pushing forward should still read +

        brain.screen.set_cursor(1, 1)
        brain.screen.print("MEASURE: push robot fwd      ")
        brain.screen.set_cursor(2, 1)
        brain.screen.print("{:.0f} in, then read:        ".format(
            MEASURE_DISTANCE_IN))
        brain.screen.set_cursor(4, 1)
        brain.screen.print("motor deg L{:>6.0f} R{:>6.0f} ".format(l, r))
        brain.screen.set_cursor(6, 1)
        brain.screen.print("DRIVE_GEAR_RATIO = {:.3f}    ".format(ratio))
        brain.screen.set_cursor(8, 1)
        brain.screen.print("(L and R should be close)    ")
        brain.screen.set_cursor(10, 1)
        brain.screen.print("lift {:>5.0f} deg             ".format(
            lift_position()))
        brain.screen.set_cursor(11, 1)
        brain.screen.print("Y wrist {}  A grip {}  ".format(
            "UP  " if wrist else "DOWN", "SHUT" if grip else "OPEN"))


# ============================================================
#  DRIVER CONTROL
#
#  Minimal on purpose. This file is a test program; the real driver
#  code is driver_control.py. This is only here so you can drive the
#  robot off the field after a run.
# ============================================================

def user_control():
    left_drive.set_stopping(BRAKE)
    right_drive.set_stopping(BRAKE)
    lift.set_stopping(HOLD)
    lift_moving = False

    while True:
        throttle = controller.axis3.position()
        steering = controller.axis1.position()
        if REVERSE_FORWARD:
            throttle = -throttle    # forward/backward only
        if abs(throttle) < 5:
            throttle = 0
        if abs(steering) < 5:
            steering = 0

        left_drive.spin(FORWARD, throttle + steering, PERCENT)
        right_drive.spin(FORWARD, throttle - steering, PERCENT)

        if controller.buttonA.pressing():
            claw_grab.set(False)
        if controller.buttonY.pressing():
            claw_pivot.set(False)

        if controller.buttonL1.pressing():
            lift.spin(FORWARD, 100, PERCENT)    # full speed for now (was 50)
            lift_moving = True
        elif controller.buttonL2.pressing():
            lift.spin(REVERSE, 100, PERCENT)    # full speed for now (was 30)
            lift_moving = True
        elif lift_moving:
            # Stop ONCE on release. Calling stop() every loop
            # re-captures the hold point and the arm creeps down.
            lift.stop()
            lift_moving = False

        wait(20, MSEC)


# ============================================================
#  STARTUP CHECKS
# ============================================================

def setup_problems():
    problems = []
    if START_SPOT_BAD:
        problems.append("START_X_IN: robot hits wall cups")
    if BUMPER_HITS_GOAL:
        problems.append("CLAW_REACH_IN: bumper hits goal")
    if SPIN_TOGGLE_FIRST and not DISC_AT_WALL:
        problems.append("Disc {:.1f}in off Toggle".format(DISC_GAP_IN))
    if not TURN_CLEARS_WALL:
        problems.append("Turn clips wall: raise DRIVE_OFF_WALL_IN")
    if TURN_TEST:
        problems.append("TURN_TEST on - not the route")
    if SELFTEST:
        problems.append("SELFTEST on - not the route")
    if BRING_UP:
        problems.append("BRING_UP on - no toggle")
    if STEP_MODE:
        problems.append("STEP_MODE on")
    if START_DELAY_MS > 0:
        problems.append("START_DELAY_MS is not 0")
    return problems


def show_problems():
    brain.screen.set_cursor(4, 1)
    brain.screen.print("start {:.0f}deg  turn {:+.0f}  fwd {:.1f}in  ".format(
        START_ANGLE_DEG, TURN_TO_GOAL_DEG, abs(DRIVE_TO_GOAL_IN)))

    problems = setup_problems()
    row = 6
    for text in problems:
        brain.screen.set_cursor(row, 1)
        brain.screen.print("CHECK " + text)
        row += 1
    if problems:
        controller.screen.set_cursor(3, 1)
        controller.screen.print("! {:<16}".format(problems[0][:16]))


# ============================================================
#  ENTRY POINT  -  one place, one decision
# ============================================================

# Both pistons to a known state the moment the program loads.
claw_pivot.set(False)
claw_grab.set(PRELOAD_PIN)

if MEASURE_MODE:
    measure_mode()          # never returns
elif STANDALONE:
    show_problems()
    countdown(BENCH_START_DELAY_MS)
    if TURN_TEST:
        turn_test()
    elif SELFTEST:
        selftest()
    else:
        autonomous()
    user_control()
else:
    # Real match: the field runs autonomous() then user_control().
    show_problems()
    competition = Competition(user_control, autonomous)


# ============================================================
#  NOTES
#
#  CALIBRATION, in order:
#   1. MEASURE_MODE = True. Push the robot exactly 24 in. Read
#      DRIVE_GEAR_RATIO off the screen. Should land near 3.5.
#   2. TRACK_WIDTH: tape measure, wheel centre to wheel centre.
#      The turn is wrong until this is right.
#   3. SELFTEST = True. Watch which subsystems work.
#   4. STEP_MODE = True. Run each move, measure what it actually did.
#   5. CLAW_REACH_IN: lift up, wrist over, measure front bumper to
#      the centre of the held pin.
#   6. SCORE_LIFT_DEG: raise by hand until the pin clears the goal
#      rim, read the angle in MEASURE_MODE, add a few degrees.
#   7. Run it ten times from the same spot. Nine out of ten is good.
#
#  RULES THIS IS BUILT AROUND (Game Manual v1.0, body numbering):
#   <SG1>  start: 18 in cube, touching the tiles AND the perimeter on
#          our side of the Autonomous Line, not touching Goals,
#          Loaders, Load Zones or Toggles, not sharing a Quadrant
#          with our partner, nothing moving, and touching no scoring
#          object except the one preload.
#   <SG5>  one Pin as a Preload, and only one. Not a cup.
#   <SG6>  possession capped at one Pin and one Cup.
#   <SG7>  do not touch anything on the opponent's side of the
#          Autonomous Line during auton.
#   <SC4>  a Toggle counts as set only when fully seated AND no robot
#          is touching it, so we spin it then drive away.
#   <SC5>  yellow pins in a Quadrant belong to whoever owns that
#          Quadrant's Toggle.
#   <SC7>  Autonomous Bonus is 12 points. ANY violation hands it to
#          the other alliance, so a legal start beats a fast one.
#   <SC8>  the Autonomous Win Point needs seven pins. A one pin auton
#          cannot get it; this plays for the Bonus.
#
#  AT A REAL MATCH: field control runs ONE program for both periods.
#  Set STANDALONE = False, or better, copy autonomous() and its
#  helpers into driver_control.py over its empty stub. Carry the
#  preload grip with it - driver_control.py boots with the grip OPEN
#  and nobody can close it once the robot is on the field.
# ============================================================
