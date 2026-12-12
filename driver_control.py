# ============================================================
#  FINAL DRIVER CONTROL - MAIN FILE
#  VEXcode V5 (Python)
#
#  Drivetrain : PORT11 back left,  PORT12 front left
#               PORT13 back right, PORT14 front right
#  Lift (DR4B): TWO motors, PORT10 left + PORT9 right (reversed)
#               blue cartridge (600 rpm), mirrored gear train
#  Toggle mech: PORT15, one motor that spins the Toggle disc
#  (No intake. The old intake motor on PORT8 is gone.)
#  Claw       : two pneumatic pistons, two separate jobs
#               port A = wrist, pivots the claw up and down
#               port B = fingers, grab and release the pin
#
#  Controls:
#    Left stick vertical  (axis3) - forward/backward
#    Right stick horiz.   (axis1) - pivot turning
#    L1 - lift up
#    L2 - lift down
#    R1 - toggle mech forward (hold)
#    R2 - toggle mech reverse (hold)
#    A  - claw fingers grab / release (toggle)
#    Y  - claw wrist pivot up / down (toggle)
#    B + DOWN - re-home the lift
#    B + UP   - lift motor direction diagnostic
# ============================================================

from vex import *

brain = Brain()
controller = Controller()

# drive train motors
# Both motors on a side always get the same command, so which
# one is front or back does not matter to the code.
# Do NOT flip these reverse flags to fix forward/backward: that
# also flips the turning. Use REVERSE_FORWARD below instead.
left_motor_a = Motor(Ports.PORT11, GearSetting.RATIO_18_1, True)    # back left
left_motor_b = Motor(Ports.PORT12, GearSetting.RATIO_18_1, True)    # front left
left_drive = MotorGroup(left_motor_a, left_motor_b)

right_motor_a = Motor(Ports.PORT13, GearSetting.RATIO_18_1, False)  # back right
right_motor_b = Motor(Ports.PORT14, GearSetting.RATIO_18_1, False)  # front right
right_drive = MotorGroup(right_motor_a, right_motor_b)

# True = swap which way is forward and backward, and nothing else.
# Turning is not touched. It is True because pushing the stick
# forward drove the robot backward. Keep it the same in auton.py
# and competition.py.
REVERSE_FORWARD = True

# lift motors
# LIFT_CARTRIDGE must match the cartridge that is really inside
# the two lift motors. Blue is what is on the robot now.
#   blue  = GearSetting.RATIO_6_1    600 rpm, least torque
#   green = GearSetting.RATIO_18_1   200 rpm, 3x the torque of blue
#   red   = GearSetting.RATIO_36_1   100 rpm, 6x the torque of blue
# If this does not match the real cartridge, every lift position
# and speed the code reads is wrong by that same factor. If the
# lift stalls, a slower cartridge is the cheapest real fix: change
# the cartridges, change this one line, nothing else moves.
# Keep it the same in auton.py and competition.py.
LIFT_CARTRIDGE = GearSetting.RATIO_6_1

# BOTH lift motors are mapped right here. The numbers must match
# the ports the two lift cables are REALLY plugged into on the
# brain. A motor on the wrong port gives no error at all: that
# motor just never moves, and the other one tries to lift alone.
# The brain screen names any lift motor it cannot find.
LIFT_LEFT_PORT  = 10
LIFT_RIGHT_PORT = 9
lift_left  = Motor(getattr(Ports, "PORT" + str(LIFT_LEFT_PORT)),  LIFT_CARTRIDGE, False)
lift_right = Motor(getattr(Ports, "PORT" + str(LIFT_RIGHT_PORT)), LIFT_CARTRIDGE, True)
lift = MotorGroup(lift_left, lift_right)

# toggle mech
# One motor on PORT15 that spins the Toggle disc. The robot has no
# intake any more, so nothing is on PORT8. Check two things here:
#   - the cartridge (green assumed; change RATIO_18_1 to match)
#   - the reverse flag, so R1 spins it the way you want
# Keep this line the same in auton.py and competition.py.
toggle_motor = Motor(Ports.PORT15, GearSetting.RATIO_18_1, False)

# claw (pneumatic)
# Two pistons doing two completely different jobs, so they get
# two separate buttons. Never wire these together.
#
# Port A = the wrist. Pivots the whole claw up and down.
# Port B = the fingers. Opens and closes on the pin.
#
# They have to stay independent because we need to pivot while
# still holding a pin, and let go without the wrist moving. The
# rules also let us carry a pin and a cup at the same time, so
# losing one grip should never cost us the other.
claw_pivot = DigitalOut(brain.three_wire_port.a)
claw_grab  = DigitalOut(brain.three_wire_port.b)


# ============================================================
#  TUNING CONSTANTS
# ============================================================

# ---- Drivetrain ----
DEADBAND  = 5       # ignore joystick noise below this percent
<<<<<<< HEAD
=======
# Drive and turn speed follow how far the stick is pushed. All
# speeds are percent of the drive motors' top speed.
#   DRIVE_MIN_PCT - speed with the stick barely off center.
#                   17 = about 100 rpm on a 600 rpm drive.
#   DRIVE_MAX_PCT - speed with the stick pushed all the way.
#   DRIVE_CURVE   - the shape in between. 1 = straight line.
#                   2 = speed builds slowly at first and faster
#                   near the end of the stick, so the slow end is
#                   easier to control. Higher = even gentler start.
# Keep these the same in competition.py.
DRIVE_MIN_PCT = 17
DRIVE_MAX_PCT = 100
DRIVE_CURVE   = 2
>>>>>>> accc5c30df619968a9e4077f7d264054eeca9efa

# ---- Toggle mech ----
TOGGLE_SPEED = 100      # R1 forward / R2 reverse

# ---- Claw ----
# Where both pistons sit when the program boots. We want a
# known state every time, not wherever the air left them.
#
# Starting the wrist DOWN and the fingers OPEN is the safe
# combo: nothing is sticking up to hit the 18" sizing box at
# inspection, and we are ready to grab straight away.
#
# If a piston boots the wrong way, flip its flag here. Swapping
# the two air lines on that cylinder does the same thing.
PIVOT_START_UP    = False
GRAB_START_CLOSED = False

# ---- Lift: protection ----
# Full torque. At 1:1 a DR4B needs everything the motors have.
# If the motors run hot in normal use, the answer is more rubber
# band (or red cartridges), not a lower number here.
MAX_TORQUE_PCT = 100

# ---- Lift: upper soft limit (motor degrees; at 1:1 = arm degrees)
# OFF until someone measures it. 135 was a placeholder guess, and
# a wrong guess here stops the lift early, which looks exactly
# like a lift that "won't go all the way up". With it off, the
# top of travel is protected by the stall guard instead.
# Measure it (CALIBRATION, bottom of file), then set True.
USE_MAX_LIMIT = False
LIFT_MAX_DEG  = 135     # only used when USE_MAX_LIMIT is True
# There is NO lower soft limit. The old one trusted the homed
# zero; if homing ever zeroed the lift too high (bands holding
# the arm up, someone's hand in the way), the down button went
# dead below that point. Down is now always allowed and the
# down-stall check stops it pushing into the bottom stop.

# ---- Lift: drive ----
# UP is driven by VOLTAGE, not velocity. 12 V is every bit of
# thrust a V5 motor has, with no speed controller in between
# deciding to give less. DOWN stays on velocity control so the
# motors actively brake the descent instead of letting it fall.
UP_VOLTS = 12.0
# DOWN speed, percent of the motor's top speed. 100 = 600 rpm on
# blue cartridges, the same as UP. It was 40 (240 rpm), which is
# why down looked like "200 rpm" next to up. At 100 the arm
# reaches the bottom stop fast: lower this (try 60-70) if it slams.
DOWN_PCT = 100
SLEW_VOLTS_PER_LOOP = 3.0     # 0 -> 12 V in 80 ms, softens the spike

# ---- Lift: position hold ----
# Whenever no button is pressed, each motor holds the position it
# was released at, using the motor's own position controller with
# full current available. That includes sitting on the bottom
# stop: it used to switch to BRAKE there, and BRAKE does not hold
# a position, so the bands could lift the arm on their own.
# At 1:1 BRAKE is close to free-fall -- that was also the old
# "goes up a little, then slams down".
# HOLD_SPEED_PCT caps how fast the hold may move the arm back to
# where it was let go. It was 100, so after releasing L1 the arm
# coasted on and the hold then yanked it back at full speed - a
# lift that moves with no button pressed. Holding still needs
# almost no speed; 25 keeps any correction slow.
HOLD_SPEED_PCT = 25           # speed allowed while correcting sag
# True = hold switched off so the arm can be moved by hand while
# measuring LIFT_MAX_DEG. The arm will NOT stay up. Bench only.
CALIBRATING = False

# ---- Lift: thermal guard (Celsius) ----
# DISABLED at driver request while chasing a no-move problem.
# Set back to True once the lift actually lifts. Note the V5
# firmware still derates the motors on its own near 55C, so
# with this off you get no warning before that happens -- the
# lift just quietly goes weak. Temperature is still shown on
# the controller screen; watch it. A lift that has been stalled
# a few times in a row IS hot: let it cool before judging power.
THERMAL_GUARD = False
TEMP_CUTOFF_C = 50      # V5 motors self-limit near 55C
TEMP_RESUME_C = 45

# ---- Lift: stall detection ----
# A stall never drops the arm. Going UP, the lift HOLDS where it
# stalled, the controller shows STALL, and the driver lets go and
# presses again to retry. Each press gets STALL_MS of full push.
# Set STALL_GUARD False to remove that limit entirely -- the lift
# will then push for as long as L1 is held, and a jammed lift will
# cook both motors in well under a minute.
# Going DOWN, the check is always on: it is how the code knows
# the arm has reached the bottom stop.
STALL_GUARD     = True
STALL_VEL_RPM   = 2
STALL_MS        = 1200  # going up
STALL_DOWN_MS   = 300   # going down: that is just the bottom stop
STALL_ARM_VOLTS = 6.0   # don't judge a stall during the ramp

# ---- Lift: homing ----
HOMING_PCT        = 25    # gentle downward power while homing
HOMING_TORQUE_PCT = 30    # low, so we touch the stop softly
HOMING_GRACE_MS   = 300   # ignore velocity while it gets moving
HOMING_SETTLE_MS  = 250   # not moving this long = at bottom
HOMING_TIMEOUT_MS = 2500  # give up rather than grind forever

# ---- Controller screen ----
# The controller screen cannot keep up with a 20 ms loop.
# Updating it too often causes visible lag.
SCREEN_UPDATE_MS = 250


# ============================================================
#  STATE
# ============================================================
lift_volts   = 0.0      # upward voltage actually being applied
lift_mode    = ""       # REST / UP / DOWN / HOLD / COOL, as last commanded
stall_timer  = 0        # ms spent stalled
stall_lock   = False    # stalled: hold until the driver lets go
thermal_lock = False    # True = lift disabled, too hot
is_homed     = False    # has the lift found its bottom yet
screen_timer = 0        # ms since last screen update
on_stop      = False    # True = arm is known to be on its bottom stop
lift_verdict = ""       # last per-motor verdict shown on the brain
lift_press_moved = False  # did the arm move at all during this L1 press
pivot_up       = False  # is the wrist raised
grab_closed    = False  # are the fingers clamped
pivot_btn_prev = False  # Y last loop, so a hold counts as one press
grab_btn_prev  = False  # A last loop, same idea


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


# ============================================================
#  LIFT HOMING
#
#  Drives the lift down at low power until it stops moving
#  against its own bottom stop, then calls that zero. This
#  means the lift can start at ANY height -- you never have to
#  remember to rest it down before running the program.
# ============================================================
def lift_home():
    global lift_volts, lift_mode, stall_timer, stall_lock
    global thermal_lock, is_homed, on_stop

    lift.set_stopping(BRAKE)
    lift.set_max_torque(HOMING_TORQUE_PCT, PERCENT)

    controller.screen.set_cursor(1, 1)
    controller.screen.print("HOMING LIFT...    ")

    lift.spin(REVERSE, HOMING_PCT, PERCENT)

    elapsed = 0
    settled = 0
    while elapsed < HOMING_TIMEOUT_MS:
        wait(20, MSEC)
        elapsed += 20

        # Give it a moment to start moving before judging it as
        # stopped, or it "finds" the bottom instantly by itself.
        if elapsed < HOMING_GRACE_MS:
            continue

        if abs(lift.velocity(RPM)) < STALL_VEL_RPM:
            settled += 20
            if settled >= HOMING_SETTLE_MS:
                break
        else:
            settled = 0

    lift.stop()
    # Zero BOTH motors, not just the group's first one: the hold
    # uses each motor's own encoder.
    lift_left.set_position(0, DEGREES)
    lift_right.set_position(0, DEGREES)

    lift.set_max_torque(MAX_TORQUE_PCT, PERCENT)
    lift_volts   = 0.0
    lift_mode    = ""       # force the next loop to re-command
    stall_timer  = 0
    stall_lock   = False
    thermal_lock = False
    is_homed     = True
    on_stop      = True     # homing ends on the stop

    controller.screen.set_cursor(1, 1)
    controller.screen.print("LIFT READY        ")


# ============================================================
#  LIFT DIAGNOSTIC  -- hold B + UP   (start with the lift DOWN)
#
#  Answers one question: are the two lift motors helping each
#  other or fighting? Fighting motors feel EXACTLY like "not
#  enough thrust": net torque near zero, both at stall current.
#
#  How: power ONE motor while the other coasts, and read the
#  speed of the one that is NOT powered. It is being dragged
#  along through the gear train, so its reading shows which way
#  the mechanism really turned.
#    passive reads the same sign as the driven one -> they agree
#    passive reads the opposite sign                -> FIGHTING
#  (The old test read each motor's own speed while driving it.
#  A motor always calls its own forward "positive", so that test
#  said OK no matter what.)
#
#  Verdicts:
#    OK same dir    - wiring/reverse flags are right. The problem
#                     is torque: bands, gearing, cartridges.
#    FIGHTING       - flip ONE lift reverse flag at the top.
#    NO MOVE        - one motor alone can't budge the lift, so the
#                     test can't tell. Take the load off (lift the
#                     arm by hand a little) and run it again.
#    NOT LINKED     - one side moved, the other read nothing:
#                     loose shaft, stripped gear, bad cable.
# ============================================================
def lift_diagnostic():
    global lift_volts, lift_mode, stall_timer, stall_lock

    lift.stop()
    lift.set_max_torque(100, PERCENT)

    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print("DIAG: hands clear ")
    wait(1000, MSEC)

    results = []    # (driven rpm, passive rpm) for L driven, then R driven
    for driven, passive in ((lift_left, lift_right), (lift_right, lift_left)):
        passive.set_stopping(COAST)
        passive.stop()
        driven.spin(FORWARD, 8, VOLT)
        wait(400, MSEC)
        dv = driven.velocity(RPM)
        pv = passive.velocity(RPM)
        driven.set_stopping(BRAKE)
        driven.stop()
        passive.set_stopping(BRAKE)
        passive.stop()
        wait(600, MSEC)
        results.append((dv, pv))

    MOVED = 3   # rpm; below this counts as "did not move"
    fighting   = False
    not_linked = False
    no_move    = False
    for dv, pv in results:
        if abs(dv) < MOVED:
            no_move = True
        elif abs(pv) < MOVED:
            not_linked = True
        elif (dv > 0) != (pv > 0):
            fighting = True

    controller.screen.clear_screen()
    controller.screen.set_cursor(1, 1)
    controller.screen.print("L>{:+4.0f} R{:+4.0f}".format(results[0][0], results[0][1]))
    controller.screen.set_cursor(2, 1)
    controller.screen.print("R>{:+4.0f} L{:+4.0f}".format(results[1][0], results[1][1]))
    controller.screen.set_cursor(3, 1)
    if fighting:
        controller.screen.print("FIGHTING flip one ")
    elif not_linked:
        controller.screen.print("NOT LINKED        ")
    elif no_move:
        controller.screen.print("NO MOVE too heavy ")
    else:
        controller.screen.print("OK same dir       ")

    wait(5000, MSEC)
    controller.screen.clear_screen()

    lift.set_max_torque(MAX_TORQUE_PCT, PERCENT)
    lift_volts  = 0.0
    lift_mode   = ""        # force the next loop to re-command
    stall_timer = 0
    stall_lock  = False


def ensure_homed():
    # Homes only once per power cycle. Called at the start of
    # autonomous only. Driver control does NOT home by itself any
    # more: homing drives the lift down with nobody touching the
    # controller. In driver control, hold B + DOWN to home.
    if not is_homed:
        lift_home()


# ============================================================
#  LIFT MOTOR CHECK + LIVE READOUT  (brain screen)
#
#  Answers "is the second motor actually doing anything?".
#  The brain screen shows, for EACH lift motor: whether the brain
#  can see it, its speed, the current it is drawing and its
#  temperature. Hold L1 and read the bottom line:
#    BOTH PULLING          - both motors are working. If the lift
#                            still won't rise it is torque: bands,
#                            red cartridges, gearing.
#    ONLY LEFT/RIGHT PULLS - the other motor is idle. Bad cable,
#                            dead port, dead motor, or its shaft
#                            is not gripping the gear.
#    NOT FOUND             - the brain cannot see that motor on
#                            the port number set at the top.
#    BOTH PULL, THEN STALLED - it rose, then stopped with both at
#                            full current: top of travel, or the
#                            motors ran out of torque part way up.
#    BOTH MAXED, NO MOVE   - both at full current and it never
#                            moved: fighting each other (run B+UP)
#                            or the load is simply too heavy.
# ============================================================
def lift_missing():
    names = []
    if not lift_left.installed():
        names.append("LEFT p" + str(LIFT_LEFT_PORT))
    if not lift_right.installed():
        names.append("RIGHT p" + str(LIFT_RIGHT_PORT))
    return names


def lift_check():
    # Run once when driver control starts. Does not block the
    # program: a robot with one dead lift motor can still drive.
    missing = lift_missing()
    if not missing:
        return
    brain.screen.clear_screen()
    brain.screen.set_cursor(1, 1)
    brain.screen.print("LIFT MOTOR NOT FOUND:")
    row = 2
    for name in missing:
        brain.screen.set_cursor(row, 1)
        brain.screen.print("  " + name)
        row += 1
    brain.screen.set_cursor(row + 1, 1)
    brain.screen.print("Check the cable and the port")
    brain.screen.set_cursor(row + 2, 1)
    brain.screen.print("numbers at the top of the code.")
    controller.screen.set_cursor(3, 1)
    controller.screen.print("NO " + missing[0] + "     ")
    controller.rumble("- - -")
    wait(1500, MSEC)


def lift_telemetry(mode, pos):
    global lift_verdict, lift_press_moved

    rows = []
    amps = []
    for name, port, m in (("L", LIFT_LEFT_PORT, lift_left),
                          ("R", LIFT_RIGHT_PORT, lift_right)):
        if m.installed():
            a = m.current(CurrentUnits.AMP)
            amps.append(a)
            rows.append("{} p{:<2} {:>4.0f}rpm {:>4.1f}A {:>3.0f}C   ".format(
                name, port, m.velocity(RPM), a,
                m.temperature(TemperatureUnits.CELSIUS)))
        else:
            amps.append(-1.0)
            rows.append("{} p{:<2} NOT FOUND              ".format(name, port))

    # Only judge while really pushing up; keep the last verdict on
    # screen after L1 is released so it can be read.
    if mode != "UP" and mode != "STALL":
        lift_press_moved = False           # new press starts fresh
    moving = abs(lift.velocity(RPM)) >= STALL_VEL_RPM
    if mode == "UP" and moving:
        lift_press_moved = True

    if mode == "UP" and lift_volts >= STALL_ARM_VOLTS:
        la, ra = amps[0], amps[1]
        if la < 0 or ra < 0:
            lift_verdict = "MOTOR NOT FOUND - see above"
        elif max(la, ra) > 0.6 and min(la, ra) < 0.25 * max(la, ra):
            lift_verdict = "ONLY " + ("LEFT" if la > ra else "RIGHT") + " PULLS - other idle"
        elif min(la, ra) > 1.8 and not moving:
            if lift_press_moved:
                # it did rise, then ran out: a hard stop or not enough torque
                lift_verdict = "BOTH PULL, THEN STALLED"
            else:
                # never moved at all with both maxed: fighting, or far too heavy
                lift_verdict = "BOTH MAXED, NO MOVE (B+UP)"
        else:
            lift_verdict = "BOTH PULLING"

    brain.screen.set_cursor(1, 1)
    brain.screen.print("LIFT {:<6} pos {:>5.0f} deg      ".format(mode, pos))
    brain.screen.set_cursor(2, 1)
    brain.screen.print(rows[0])
    brain.screen.set_cursor(3, 1)
    brain.screen.print(rows[1])
    brain.screen.set_cursor(4, 1)
    brain.screen.print("> {:<30}".format(lift_verdict if lift_verdict else "hold L1 to test"))


# ============================================================
#  LIFT CONTROL  -- called every loop
# ============================================================
def lift_hold_here():
    # Each motor holds ITS OWN encoder reading. Handing both the
    # same number makes them fight over a degree of gear backlash
    # for the whole match.
    lift.set_stopping(HOLD)
    lift_left.spin_to_position(lift_left.position(DEGREES), DEGREES,
                               HOLD_SPEED_PCT, PERCENT, wait=False)
    lift_right.spin_to_position(lift_right.position(DEGREES), DEGREES,
                                HOLD_SPEED_PCT, PERCENT, wait=False)


def lift_control():
    global lift_volts, lift_mode, stall_timer, stall_lock
    global thermal_lock, screen_timer, on_stop

    # --- manual re-home: hold B + DOWN ---
    # Use if the lift gets out of sync mid-practice (someone
    # moved it by hand, a shaft slipped, etc).
    if controller.buttonB.pressing() and controller.buttonDown.pressing():
        lift_home()
        return

    # --- motor direction diagnostic: hold B + UP ---
    if controller.buttonB.pressing() and controller.buttonUp.pressing():
        lift_diagnostic()
        return

    pos  = lift.position(DEGREES)
    vel  = abs(lift.velocity(RPM))
    temp = max(lift_left.temperature(TemperatureUnits.CELSIUS),
               lift_right.temperature(TemperatureUnits.CELSIUS))

    # --- thermal guard (hysteresis so it doesn't chatter) ---
    if not THERMAL_GUARD:
        thermal_lock = False
    else:
        if temp >= TEMP_CUTOFF_C:
            thermal_lock = True
        if thermal_lock and temp <= TEMP_RESUME_C:
            thermal_lock = False

    up   = controller.buttonL1.pressing()
    down = controller.buttonL2.pressing()

    # Letting go of both buttons is what clears a stall.
    if not up and not down:
        stall_lock = False

    # --- decide what the lift should be doing ---
    # The ONLY things that can refuse an UP press are listed right
    # here: thermal lock (off by default), a stall that has not
    # been released yet, and the upper soft limit (off by default).
    blocked = thermal_lock or stall_lock
    at_top  = USE_MAX_LIMIT and pos >= LIFT_MAX_DEG
    if up and not blocked and not at_top:
        mode = "UP"
    elif down and not up and not blocked:
        mode = "DOWN"
    elif thermal_lock:
        mode = "COOL"          # de-energize so it can actually cool
    elif CALIBRATING:
        mode = "REST"          # bench mode only: arm free to move by hand
    else:
        mode = "HOLD"          # always hold, even on the bottom stop

    # --- apply ---
    if mode == "UP":
        # Re-sent every loop because the voltage ramps.
        on_stop = False
        lift_volts = min(UP_VOLTS, lift_volts + SLEW_VOLTS_PER_LOOP)
        # Each motor is commanded by name, not through the group,
        # so there is no doubt that BOTH get the full voltage.
        lift_left.spin(FORWARD, lift_volts, VOLT)
        lift_right.spin(FORWARD, lift_volts, VOLT)
    else:
        lift_volts = 0.0
        if mode != lift_mode:
            # Commanded ONCE on the change, not every loop. A hold
            # that is re-issued every 20 ms re-captures the position
            # each time and the arm creeps down.
            if mode == "DOWN":
                lift.spin(REVERSE, DOWN_PCT, PERCENT)
            elif mode == "HOLD":
                lift_hold_here()
            else:
                lift.set_stopping(BRAKE)
                lift.stop()
    lift_mode = mode

    # --- stall protection ---
    # UP: armed only once real power is on, so the ramp is not
    # mistaken for a stall, and only if STALL_GUARD is on.
    # DOWN: always armed. Not moving while driving down means the
    # arm is on the bottom stop, so stop pushing and rest there.
    if mode == "UP":
        watching = STALL_GUARD and lift_volts >= STALL_ARM_VOLTS
        stall_limit = STALL_MS
    else:
        watching = (mode == "DOWN")
        stall_limit = STALL_DOWN_MS

    if watching and vel < STALL_VEL_RPM:
        stall_timer += 20
    else:
        stall_timer = 0

    if stall_timer > stall_limit:
        stall_lock  = True
        stall_timer = 0
        if mode == "DOWN":
            on_stop = True

    # --- driver feedback (throttled) ---
    screen_timer += 20
    if screen_timer >= SCREEN_UPDATE_MS:
        screen_timer = 0
        if thermal_lock:
            label = "HOT"
        elif stall_lock and not on_stop:
            label = "STALL"
        elif up and at_top:
            label = "MAX"
        else:
            label = mode
        controller.screen.set_cursor(1, 1)
        controller.screen.print(
            "L{:>3.0f}C {:>4.0f} {:<6}".format(temp, pos, label))
        lift_telemetry(label, pos)


# ============================================================
#  TOGGLE MECH CONTROL  -- called every loop
#
#  R1 = spin forward, R2 = spin reverse.
#  Hold to spin, release stops (HOLD, set in user_control).
#  If it spins the wrong way for R1, flip the reverse flag on
#  toggle_motor at the top, not the buttons.
#  (R1 / R2 used to run the intake. The intake is gone.)
# ============================================================
def toggle_control():
    if controller.buttonR1.pressing():
        toggle_motor.spin(FORWARD, TOGGLE_SPEED, PERCENT)
    elif controller.buttonR2.pressing():
        toggle_motor.spin(REVERSE, TOGGLE_SPEED, PERCENT)
    else:
        toggle_motor.stop()


# ============================================================
#  CLAW CONTROL  -- called every loop
#
#  Y = wrist up/down (port A). A = fingers open/closed (port B).
#  Both are toggles: tap once, it stays put until you tap again.
#  You do NOT have to hold the button to keep gripping, which
#  matters because air only moves when the state changes --
#  holding a button would not use more air, but forgetting to
#  hold one would drop the pin. Acts on the press itself, so
#  holding a button does not make it chatter.
# ============================================================
def claw_screen():
    # Both pistons on one line so the driver can see the whole
    # claw at a glance without reading two separate messages.
    a = "UP  " if pivot_up else "DOWN"
    b = "HOLD" if grab_closed else "OPEN"
    controller.screen.set_cursor(2, 1)
    controller.screen.print("Wrist " + a + " Grip " + b)


def pivot_set(up):
    global pivot_up
    pivot_up = up
    claw_pivot.set(up)
    claw_screen()


def grab_set(closed):
    global grab_closed
    grab_closed = closed
    claw_grab.set(closed)
    claw_screen()


def claw_control():
    global pivot_btn_prev, grab_btn_prev
    pivot_btn = controller.buttonY.pressing()
    grab_btn  = controller.buttonA.pressing()
    if pivot_btn and not pivot_btn_prev:
        pivot_set(not pivot_up)
    if grab_btn and not grab_btn_prev:
        grab_set(not grab_closed)
    pivot_btn_prev = pivot_btn
    grab_btn_prev  = grab_btn


# ============================================================
#  DRIVE CONTROL  -- called every loop
#
#  Left stick = straight forward/backward
#  Right stick = pivot turn
#
#  If steering is being used, it overrides throttle.
#
#  Speed is progressive: a small push on the stick is slow, a
#  full push is top speed. Tune it with DRIVE_MIN_PCT,
#  DRIVE_MAX_PCT and DRIVE_CURVE at the top.
# ============================================================
<<<<<<< HEAD
def drive_control():
    throttle = controller.axis3.position()
    steering = controller.axis1.position()
=======
def drive_speed(stick):
    # Turns a stick position (-100 to 100) into a drive speed in
    # percent. Inside the deadband the answer is 0.
    size = abs(stick)
    if size < DEADBAND:
        return 0
    # 0.0 right at the edge of the deadband, 1.0 at full stick
    travel = (size - DEADBAND) / (100 - DEADBAND)
    speed = DRIVE_MIN_PCT + (DRIVE_MAX_PCT - DRIVE_MIN_PCT) * travel ** DRIVE_CURVE
    if stick < 0:
        return -speed
    return speed


def drive_control():
    throttle = drive_speed(controller.axis3.position())
    steering = drive_speed(controller.axis1.position())
>>>>>>> accc5c30df619968a9e4077f7d264054eeca9efa

    # forward/backward only - steering is left alone
    if REVERSE_FORWARD:
        throttle = -throttle

<<<<<<< HEAD
    # deadband
    if abs(throttle) < DEADBAND:
        throttle = 0
    if abs(steering) < DEADBAND:
        steering = 0

=======
>>>>>>> accc5c30df619968a9e4077f7d264054eeca9efa
    # pivot turning
    if steering != 0:
        left_power  = steering
        right_power = -steering
    else:
        left_power  = throttle
        right_power = throttle

    if left_power == 0 and right_power == 0:
        left_drive.stop()
        right_drive.stop()
    else:
        left_drive.spin(FORWARD, left_power, PERCENT)
        right_drive.spin(FORWARD, right_power, PERCENT)


# ============================================================
#  DRIVER CONTROL
# ============================================================
def user_control():
    lift_check()          # names a lift motor the brain cannot see
    # No automatic homing here: it moved the lift with nobody
    # touching the controller. If auton did not home it, call
    # wherever the lift is right now zero. B + DOWN homes properly.
    if not is_homed:
        lift_left.set_position(0, DEGREES)
        lift_right.set_position(0, DEGREES)

    left_drive.set_stopping(BRAKE)
    right_drive.set_stopping(BRAKE)
    left_drive.set_max_torque(100, PERCENT)
    right_drive.set_max_torque(100, PERCENT)
    toggle_motor.set_stopping(HOLD)
    toggle_motor.stop()
    # Re-send both pistons at the start of driver control. The
    # auton period may have left them anywhere, and this also
    # puts the current state back on the controller screen.
    pivot_set(pivot_up)
    grab_set(grab_closed)

    while True:
        drive_control()
        lift_control()
        toggle_control()
        claw_control()
        wait(20, MSEC)   # MUST stay inside the loop


# ============================================================
#  AUTONOMOUS
# ============================================================
def autonomous():
    ensure_homed()
    # ... your auton routine here ...
    pass


# ============================================================
#  COMPETITION
#  Must be at global scope, at the bottom of the file.
# ============================================================
# Put the claw in a known state as soon as the program loads,
# before a match ever starts. Otherwise it sits wherever the
# air pressure left it from last run.
pivot_up = PIVOT_START_UP
grab_closed = GRAB_START_CLOSED
claw_pivot.set(pivot_up)
claw_grab.set(grab_closed)

competition = Competition(user_control, autonomous)


# ============================================================
#  CALIBRATION: finding LIFT_MAX_DEG   (optional)
#
#  The lift works without this. Do it when you want the lift to
#  stop by itself at the top instead of leaning on the stall guard.
#  1. Set CALIBRATING = True. That turns the hold off so the arm
#     can be moved by hand. It will NOT stay up on its own.
#  2. Run the program and let the lift home.
#  3. Raise the lift BY HAND to its safe top position --
#     stop before anything binds or bottoms out.
#  4. Read the middle number on the controller's top line
#     (temperature, POSITION, state).
#  5. Subtract about 10 degrees for margin and put that number
#     into LIFT_MAX_DEG. Set USE_MAX_LIMIT = True and
#     CALIBRATING = False.
#  6. Re-run and confirm the lift stops on its own, showing MAX.
#
#  BANDING (matters more than any of this code at 1:1):
#  With power off, the lift should roughly balance at mid
#  height. If it slams down, add bands. If it flies up, remove
#  some. Anchor bands near the bottom pivot, offset from the
#  pivot point, so tension is highest at the bottom of travel.
#
#  Watch the temperature readout while driving. Past 40C in
#  normal use means the bands are not carrying enough load.
#
#  IF THE LIFT STALLS OR WON'T GO ALL THE WAY UP
#  Work down this list in order. Read the word at the end of the
#  controller's top line while holding L1:
#    MAX   - not a stall. Only appears with USE_MAX_LIMIT on:
#            LIFT_MAX_DEG is too small; re-measure it.
#    STALL - the motors ran out of torque. Let go, then:
#  0. Read the BRAIN screen while holding L1. It shows both lift
#     motors separately and says if only one is pulling or if one
#     is not found on its port. Fix that first.
#  1. Hold B + UP with the lift down and read the verdict. If it
#     says FIGHTING, flip one lift reverse flag. Nothing else will
#     help until that is fixed.
#  2. Check the temperature on the same line. Past ~50C the V5
#     firmware cuts motor power on its own. A lift that has been
#     stalled a few times is hot. Let it cool 10 minutes.
#  3. Bands. With the program stopped, the arm should roughly
#     balance at mid height. If it drops, add bands.
#  4. Still stalls with good bands: the motors do not have enough
#     torque for this lift as geared. Blue cartridges have a third
#     of the torque of green. Swap to green or red cartridges and
#     set LIFT_CARTRIDGE to match (RATIO_18_1 or RATIO_36_1),
#     or gear the lift down (12T driving 36T or 60T). No code
#     setting can add torque the motors do not have -- UP already
#     sends the full 12 V.
#
#  THE HOLD
#  There is nothing to tune. The motors hold the release position
#  themselves. If the arm sags while holding, that is torque too:
#  same list, from step 2.
# ============================================================
