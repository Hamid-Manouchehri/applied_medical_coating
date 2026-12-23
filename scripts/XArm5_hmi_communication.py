#!/usr/bin/env python3
"""xArm 5 HMI control for UFACTORY Studio. Status and application STOP revision.

This is a copy of the full motion application. Running main() enables the
arm and can execute motion from HMI commands. It is not a lamp-only test.
Verify the original setup, motion parameters, stop logic and safeguarding
before use. A lost HMI connection does not stop the robot. This revision
updates the status publisher, gives STOP priority, checks command return
codes for STOP and PAUSE/RESUME, and prevents the cycle from deliberately
issuing its next command while a STOP request is pending. These software
checks do not provide safety-rated stopping or verified standstill.
Verify the machine, controller firmware and installed SDK before use.
The controller SDK must provide write_multiple_holding_registers(addr, regs).
See the companion MAPware template for the HMI display logic and setup.

Reads the HMI button registers on the xArm 5 controller. START goes to
the pick-up waypoint of the selected size, opens the gripper and goes
down to PICK_LOW_POSE, then repeats pick and place in a loop: grasp,
lift to the pick-up waypoint, move to the drop waypoint, open the
gripper to GRIPPER_RELEASE_POSITION, go back to the pick-up waypoint and
down to PICK_LOW_POSE. The needle size buttons select the waypoint
heights (XSMALL to LARGE).
The HMI PAUSE tag pauses / resumes the arm, the RESET tag stops it.
GRIPPER OPEN / CLOSE work only while the arm is not moving. Registers
272-274 drive the HMI lights. Same register map as
maddy_robot_control.py, plus the error register 274.

Buttons:
    - START: not running -> go to the start waypoint and loop, with the
      selected size. Moving or paused -> nothing. Stopped -> drop the
      stopped cycle, go to the start waypoint and loop again.
    - STOP (rb_reset): request controller STOP, even when idle. While
      held, it takes priority over all other buttons and is retried if
      controller STOP feedback has not arrived. Other HMI commands are
      blocked while a STOP request is awaiting confirmation.
    - PAUSE / RESUME (rb_pause): moving -> pause. Paused -> resume.
      Stopped -> continue the stopped cycle, or nothing if the size was
      changed (press START). Not running -> nothing.
    - GRIPPER OPEN / CLOSE: stopped, paused or not running -> move the
      gripper. Moving -> nothing.
    - XSMALL / SMALL / MEDIUM / LARGE: stopped or not running -> select
      the size; START then runs it from the start waypoint. Moving or
      paused -> nothing.
    - HOME (RobotHome): stopped or not running -> drop the stopped cycle,
      move HOME_LIFT_MM above PICK_LOW_POSE, then open the gripper; START
      then loops from the start waypoint. Moving or paused -> nothing.

HMI lights (MAPware template):
    - With the companion MAPware logic, the default display tracks the cycle.
    - Solid green: active cycle. Flashing green: paused cycle.
    - Flashing red: idle, STOP, or no fresh heartbeat while Modbus responds.
    - Solid red: communication unavailable, fresh robot error or invalid state.
    - An HMI STOP leaves this Python loop running. A process suspended by
      the OS cannot report PAUSE. A heartbeat does not prove actual motion.

Inputs:
    - Holding registers 256-265 on the xArm 5 controller, written by the
      HMI (192.168.1.10, Modbus TCP master): 256 START, 257 PAUSE
      (rb_pause, used as PAUSE / RESUME), 258 RESET (rb_reset, used as
      STOP), 259 GRIPPER OPEN, 260 GRIPPER CLOSE, 261 SMALL, 262 XSMALL,
      263 MEDIUM, 264 LARGE, 265 HOME (RobotHome).
    - PICK_LOW_POSE and the pick-up and drop waypoints of each size
      (User Settings).

Outputs:
    - Arm moves and gripper commands.
    - Reply register 270: button number (1-9) after handling it, 11 after
      HOME, 10 if a command or a pick and place failed.
    - Status register 271: 1 (RUNNING) during the loop, 2 after an
      accepted STOP or PAUSE command, else 0. Actual lamp states use
      controller feedback in register 273.
    - Heartbeat register 272: counter 0-32767, then 0. Advance after a
      successful publish. On write errors, retry a full update on the next poll.
    - Light register 273: 1 cycle active, 2 stopped/idle, 3 paused,
      4 going home, 0 unknown state or unconfirmed STOP request.
    - Error register 274: robot error code, 0 if none.
    - Button register values printed in the Studio log when they change.


Use the same controller project and register map as the original application.

Depends on:
    - UFACTORY xArm Python SDK (xarm.wrapper.XArmAPI)
"""

import threading
import time

from xarm.wrapper import XArmAPI


# -------------------- Start User Settings --------------------
# ---- 1. Robot ----
ROBOT_IP = "192.168.1.229"  # TODO xArm 5 IP; HMI Robot node must point here

# ---- 2. Pick and place (START button) ----
# Poses [x, y, z, roll, pitch, yaw] in mm and deg, robot base frame. Jog
# the arm in Studio and copy the values. xArm 5: roll must be +-180 and
# pitch 0 (tool pointing down); only x, y, z and yaw are free.
PICK_LOW_POSE = [291, -280, 248, -180.0, 0.0, 0.0]  # TODO grasp, all sizes
HOME_LIFT_MM = 100  # TODO RobotHome height above PICK_LOW_POSE [mm], 0-300

LINEAR_SPEED_MM_S = 100           # TODO tool speed [mm/s], 1-1000
LINEAR_ACCELERATION_MM_S2 = 1000  # TODO tool accel [mm/s^2], 1-50000

# ---- 3. Needle sizes (HMI buttons 261-264) ----
# Pick-up waypoint (above PICK_LOW_POSE) and drop waypoint of each size.
LARGE_PICK_UP_POSE = [291, -280, 386, -180.0, 0.0, 0.0]   # TODO
LARGE_DROP_POSE = [380, -280, 386, -180.0, 0.0, 0.0]      # TODO
MEDIUM_PICK_UP_POSE = [291, -280, 330, -180.0, 0.0, 0.0]  # TODO
MEDIUM_DROP_POSE = [380, -280, 330, -180.0, 0.0, 0.0]     # TODO
SMALL_PICK_UP_POSE = [291, -280, 320, -180.0, 0.0, 0.0]   # TODO
SMALL_DROP_POSE = [380, -280, 320, -180.0, 0.0, 0.0]      # TODO
XSMALL_PICK_UP_POSE = [291, -280, 310, -180.0, 0.0, 0.0]  # TODO
XSMALL_DROP_POSE = [380, -280, 310, -180.0, 0.0, 0.0]     # TODO
# Size used until a size button is pressed.
DEFAULT_SIZE = 5  # TODO 5 SMALL, 6 XSMALL, 7 MEDIUM, 8 LARGE

# ---- 4. Gripper ----
GRIPPER_OPEN_POSITION = 400  # TODO device units, -10 (tight) to 850 (open)
GRIPPER_RELEASE_POSITION = 255  # TODO drop opening, 30 % of 850, -10 to 850
GRIPPER_CLOSED_POSITION = 0  # TODO device units, -10 to 850
GRIPPER_SPEED = 4000         # TODO device units, 0 to 5000
GRIPPER_MASS_KG = 0.82                  # TODO tool payload [kg]
GRIPPER_CENTER_OF_MASS_MM = [0, 0, 48]  # TODO payload CoM [mm], tool frame

# ---- 5. HMI registers (must match the HMI, see maddy_robot_control.py) --
FIRST_BUTTON_REGISTER = 256  # TODO START button; buttons are 256-265
BUTTON_COUNT = 10            # TODO START to HOME, see the list below
REPLY_REGISTER = 270         # TODO last handled button, read by the HMI
STATUS_REGISTER = 271        # 0 idle, 1 running, 2 paused OR stopped
HEARTBEAT_REGISTER = 272     # counter for a successfully written panel block
LIGHT_REGISTER = 273         # cycle indication, read by the HMI
ERROR_REGISTER = 274         # robot error code, read by the HMI

# ---- 6. Timing ----
REGISTER_READ_INTERVAL_S = 0.05  # TODO button poll period [s], 0.05-0.2
# -------------------- End User Settings --------------------

# Place of each button in the list read from FIRST_BUTTON_REGISTER.
START = 0          # register 256, HMI tag rb_start
PAUSE_RESUME = 1   # register 257, HMI tag rb_pause
STOP = 2           # register 258, HMI tag rb_reset
GRIPPER_OPEN = 3   # register 259
GRIPPER_CLOSE = 4  # register 260
SMALL = 5          # register 261, HMI tag rb_pegsmall
XSMALL = 6         # register 262, HMI tag rb_pegxsmall
MEDIUM = 7         # register 263, HMI tag rb_pegmedium
LARGE = 8          # register 264, HMI tag rb_peglarge
HOME = 9           # register 265, HMI tag RobotHome

# Name and waypoints of each size button.
SIZE_NAMES = {XSMALL: "XSMALL", SMALL: "SMALL", MEDIUM: "MEDIUM",
              LARGE: "LARGE"}
SIZE_PICK_UP_POSES = {XSMALL: XSMALL_PICK_UP_POSE, SMALL: SMALL_PICK_UP_POSE,
                      MEDIUM: MEDIUM_PICK_UP_POSE, LARGE: LARGE_PICK_UP_POSE}
SIZE_DROP_POSES = {XSMALL: XSMALL_DROP_POSE, SMALL: SMALL_DROP_POSE,
                   MEDIUM: MEDIUM_DROP_POSE, LARGE: LARGE_DROP_POSE}

# Values of STATUS_REGISTER and REPLY_REGISTER.
IDLE = 0
RUNNING = 1
PAUSED = 2
REPLY_ERROR = 10
REPLY_HOME = 11  # not HOME + 1, which would be REPLY_ERROR

# Values of LIGHT_REGISTER. See the accompanying HMI template.
LIGHT_UNKNOWN = 0  # unexpected state or unconfirmed STOP request
LIGHT_MOVING = 1   # cycle active, including dwell and gripper operations
LIGHT_STOPPED = 2  # flashing red
LIGHT_PAUSED = 3   # flashing green
LIGHT_HOMING = 4   # moving to the RobotHome pose

# STOP requested; cleared by PAUSE / RESUME or START. The loop waits on it.
hmi_stopped = threading.Event()

# Set by START while stopped: the waiting loop ends, a new one starts.
cancel_loop = threading.Event()

# Set while the RobotHome move runs (light register reports 4).
homing = threading.Event()

# Error codes 19 and 28: end module (gripper RS485) comm glitch.
RECOVERABLE_ERROR_CODES = (19, 28)


def print_message(message):
    """Print a message with a timestamp."""
    current_time = time.strftime("%Y-%m-%d %H:%M:%S")
    print("[{}] {}".format(current_time, message))


def was_pressed(values, previous_values, button_index):
    """True if the button went from 0 to non-zero since the last read."""
    return values[button_index] != 0 and previous_values[button_index] == 0


def pressed_size(values, previous_values):
    """Size button pressed since the last read, None if none."""
    for button in SIZE_NAMES:
        if was_pressed(values, previous_values, button):
            return button
    return None


def wait_while_stopped(label):
    """Wait after an HMI STOP: True on PAUSE (continue), False on START."""
    print_message("{}: stopped. PAUSE continues, START restarts."
                  .format(label))
    while hmi_stopped.is_set() and not cancel_loop.is_set():
        time.sleep(REGISTER_READ_INTERVAL_S)
    if cancel_loop.is_set():
        return False
    print_message("{}: continuing.".format(label))
    return True


def set_gripper(arm, position, label, wait):
    """Move the gripper; after an HMI STOP, redo it on PAUSE."""
    while True:
        if cancel_loop.is_set():
            return False
        if hmi_stopped.is_set() and not wait_while_stopped(label):
            return False
        print_message("{}: gripper to {}".format(label, position))
        # wait_motion=False: move_to has already waited for the arm.
        code = arm.set_gripper_position(
            position, wait=wait, speed=GRIPPER_SPEED, auto_enable=True,
            wait_motion=False
        )
        if code == 0:
            return True
        if not hmi_stopped.is_set():
            print_message("{}: gripper failed, code={}".format(label, code))
            return False
        if not wait_while_stopped(label):
            return False


def hmi_gripper(arm, position, label, button_index):
    """HMI gripper button: send the gripper command, do not wait."""
    print_message("{}: gripper to {}".format(label, position))
    # Internal SDK call: the public set_gripper_position waits while the
    # arm is paused, which would block this button loop.
    code = arm._arm._set_modbus_gripper_position(
        position, wait=False, speed=GRIPPER_SPEED, auto_enable=True,
        wait_motion=False
    )
    if code == 0:
        arm.write_single_holding_register(REPLY_REGISTER, button_index + 1)
    else:
        print_message("{}: gripper failed, code={}".format(label, code))


def move_to(arm, pose, label):
    """Move in a straight line to pose; after an HMI STOP, redo on PAUSE."""
    while True:
        if cancel_loop.is_set():
            return False
        if hmi_stopped.is_set() and not wait_while_stopped(label):
            return False
        print_message("{}: moving to {}".format(label, pose))
        code = arm.set_position(
            *pose, speed=LINEAR_SPEED_MM_S, mvacc=LINEAR_ACCELERATION_MM_S2,
            wait=False
        )
        if code == 0:
            # SDK wait on the arm state, not on the motion-finished packet:
            # ends when the arm is still, waits while paused, -9 if stopped.
            code = arm._arm.wait_move()
        if code == 0:
            return True
        if not hmi_stopped.is_set():
            print_message("{}: move failed, code={}".format(label, code))
            return False
        if not wait_while_stopped(label):
            return False


def go_to_start(arm, pick_up_pose):
    """Pick-up waypoint, open, down to PICK_LOW_POSE."""
    if not move_to(arm, pick_up_pose, "start waypoint"):
        return False
    if not set_gripper(arm, GRIPPER_OPEN_POSITION, "open", wait=True):
        return False
    return move_to(arm, PICK_LOW_POSE, "pick low")


def pick_and_place(arm, pick_up_pose, drop_pose):
    """One cycle from PICK_LOW_POSE (gripper open) back to PICK_LOW_POSE."""
    if not set_gripper(arm, GRIPPER_CLOSED_POSITION, "grasp", wait=True):
        return False
    if not move_to(arm, pick_up_pose, "pick up"):
        return False
    if not move_to(arm, drop_pose, "drop"):
        return False
    if not set_gripper(arm, GRIPPER_RELEASE_POSITION, "release", wait=True):
        return False
    if not move_to(arm, pick_up_pose, "back to pick up"):
        return False
    return move_to(arm, PICK_LOW_POSE, "back to pick low")


def run_loop(arm, size):
    """Go to the start, then loop pick and place with the size waypoints."""
    pick_up_pose = SIZE_PICK_UP_POSES[size]  # also the start waypoint
    drop_pose = SIZE_DROP_POSES[size]

    arm.write_single_holding_register(STATUS_REGISTER, RUNNING)
    loop_ok = go_to_start(arm, pick_up_pose)

    cycle_count = 0
    while loop_ok:
        loop_ok = pick_and_place(arm, pick_up_pose, drop_pose)
        if loop_ok:
            cycle_count += 1
            print_message("START: cycle {} done.".format(cycle_count))

    if cancel_loop.is_set():
        print_message("START: loop dropped after {} cycles, restarting."
                      .format(cycle_count))
        return  # the new loop writes the status
    arm.write_single_holding_register(REPLY_REGISTER, REPLY_ERROR)
    print_message("START: cycle {} failed. Restart the script to clear "
                  "the robot error.".format(cycle_count + 1))
    arm.write_single_holding_register(STATUS_REGISTER, IDLE)


def prepare_arm(arm, old_loop_thread):
    """Drop a stopped loop or home move, clear STOP, make the arm ready."""
    if old_loop_thread is not None and old_loop_thread.is_alive():
        cancel_loop.set()
        old_loop_thread.join()  # it leaves wait_while_stopped
    cancel_loop.clear()
    hmi_stopped.clear()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)  # ready to move, also after a STOP
    time.sleep(1)  # settle before the first move, as at startup


def run_home(arm, home_pose):
    """Move to home_pose, open the gripper. STOP / PAUSE / START as in loop."""
    arm.write_single_holding_register(STATUS_REGISTER, RUNNING)
    home_ok = move_to(arm, home_pose, "home")
    if home_ok:
        home_ok = set_gripper(arm, GRIPPER_OPEN_POSITION, "home", wait=True)
    if home_ok:
        print_message("HOME: done, gripper open. START runs the loop.")
    elif cancel_loop.is_set():
        print_message("HOME: dropped, restarting.")
        homing.clear()
        return  # the new loop writes the status
    else:
        arm.write_single_holding_register(REPLY_REGISTER, REPLY_ERROR)
        print_message("HOME: move or gripper failed.")
    arm.write_single_holding_register(STATUS_REGISTER, IDLE)
    homing.clear()


def start_home(arm, old_loop_thread):
    """HMI RobotHome: drop a stopped loop, go home, open the gripper."""
    prepare_arm(arm, old_loop_thread)
    home_pose = list(PICK_LOW_POSE)
    home_pose[2] = PICK_LOW_POSE[2] + HOME_LIFT_MM
    arm.write_single_holding_register(REPLY_REGISTER, REPLY_HOME)
    print_message("HOME: moving to {}.".format(home_pose))

    homing.set()  # before the thread starts, so the light never shows 1
    home_thread = threading.Thread(target=run_home, args=(arm, home_pose),
                                   daemon=True)
    home_thread.start()
    return home_thread


def start_loop(arm, old_loop_thread, size):
    """HMI rb_start: drop a stopped loop, re-enable, loop with size."""
    prepare_arm(arm, old_loop_thread)
    arm.write_single_holding_register(REPLY_REGISTER, START + 1)
    print_message("START: {}, pick up z {} mm. Going to the start "
                  "waypoint, then looping."
                  .format(SIZE_NAMES[size], SIZE_PICK_UP_POSES[size][2]))

    loop_thread = threading.Thread(target=run_loop, args=(arm, size),
                                   daemon=True)
    loop_thread.start()
    return loop_thread


def stop_arm(arm):
    """HMI rb_reset: stop the arm; PAUSE continues, START restarts."""
    hmi_stopped.set()  # before set_state, so the failed move sees it
    code = arm.set_state(4)  # request controller STOP
    if code != 0:
        arm.write_single_holding_register(REPLY_REGISTER, REPLY_ERROR)
        print_message("STOP command failed, code={}".format(code))
        return

    arm.write_single_holding_register(STATUS_REGISTER, PAUSED)
    arm.write_single_holding_register(REPLY_REGISTER, STOP + 1)
    print_message("STOP command accepted. Waiting for controller feedback.")


def pause_or_resume(arm):
    """HMI rb_pause: continue after STOP, resume if paused, else pause."""
    if hmi_stopped.is_set():
        if arm.state != 4:
            print_message("RESUME blocked: controller STOP not confirmed.")
            arm.write_single_holding_register(REPLY_REGISTER, REPLY_ERROR)
            return
        code = arm.motion_enable(True)
        if code == 0:
            code = arm.set_mode(0)
        if code == 0:
            code = arm.set_state(0)  # ready to move again
        if code == 0:
            time.sleep(1)  # settle before the redone move, as at startup
            hmi_stopped.clear()  # the loop redoes the interrupted step
        status = RUNNING
        message = "continue after STOP"
    elif arm.state == 3:
        code = arm.set_state(0)  # continue the paused move
        status = RUNNING
        message = "resume"
    else:
        code = arm.set_state(3)  # pause; queued moves are kept
        status = PAUSED
        message = "pause"

    if code != 0:
        arm.write_single_holding_register(REPLY_REGISTER, REPLY_ERROR)
        print_message("PAUSE/RESUME command failed, code={}".format(code))
        return

    arm.write_single_holding_register(STATUS_REGISTER, status)
    arm.write_single_holding_register(REPLY_REGISTER, PAUSE_RESUME + 1)
    print_message("PAUSE: {}, code={}".format(message, code))


def publish_panel_status(arm, heartbeat, running, stopped, controller_state):
    """Publish HR 272..274 in one FC16 call. Never issue a motion command.

    A live cycle thread is the application-level run indication. Report a
    controller pause and suppress green on STOP, mode change or decel stop.
    The HMI gives the error word priority over a fresh cycle indication.
    """
    if stopped and controller_state != 4:
        # A STOP was requested, but the controller has not reported STOP.
        light = LIGHT_UNKNOWN
    elif not running or stopped or controller_state in (4, 5, 6):
        light = LIGHT_STOPPED
    elif controller_state == 3:
        light = LIGHT_PAUSED
    elif controller_state in (1, 2) and homing.is_set():
        light = LIGHT_HOMING
    elif controller_state in (1, 2):
        light = LIGHT_MOVING
    else:
        light = LIGHT_UNKNOWN

    next_heartbeat = (heartbeat + 1) & 0x7FFF
    try:
        result = arm.write_multiple_holding_registers(
            HEARTBEAT_REGISTER, [next_heartbeat, light, arm.error_code]
        )
        if next_heartbeat % 20 == 0:
            print_message(
                "LED DEBUG | HB={} | Light={} | Error={} | "
                "ArmState={} | Running={} | Stopped={} | Write={}"
                .format(
                    next_heartbeat,
                    light,
                    arm.error_code,
                    controller_state,
                    running,
                    stopped,
                    result
                )
        )
    except OSError as exc:
        # A TCP timeout can leave the result unknown. Never skip processing
        # an already-read button solely because the lamp update failed.
        result = "I/O error: {}".format(exc)
    return (next_heartbeat if result == 0 else heartbeat), result


def main():
    print_message(
        "reading: HMI button registers {} to {} on {}".format(
            FIRST_BUTTON_REGISTER,
            FIRST_BUTTON_REGISTER + BUTTON_COUNT - 1,
            ROBOT_IP,
        )
    )
    print_message(
        "writing: arm and gripper commands, registers {} reply, {} status, "
        "{} heartbeat, {} light, {} error".format(
            REPLY_REGISTER, STATUS_REGISTER, HEARTBEAT_REGISTER,
            LIGHT_REGISTER, ERROR_REGISTER,
        )
    )

    if not callable(getattr(XArmAPI, "write_multiple_holding_registers", None)):
        raise RuntimeError("Installed xArm SDK lacks write_multiple_holding_registers")
    if (LIGHT_REGISTER, ERROR_REGISTER) != (HEARTBEAT_REGISTER + 1,
                                            HEARTBEAT_REGISTER + 2):
        raise ValueError("Panel registers must be consecutive: heartbeat, light, error")
    button_regs = set(range(FIRST_BUTTON_REGISTER, FIRST_BUTTON_REGISTER + BUTTON_COUNT))
    used_regs = button_regs | {STATUS_REGISTER, REPLY_REGISTER}
    if not 256 <= HEARTBEAT_REGISTER <= 509 or used_regs.intersection(
            {HEARTBEAT_REGISTER, LIGHT_REGISTER, ERROR_REGISTER}):
        raise ValueError("Select unused panel registers in HR 256..511")
    arm = XArmAPI(ROBOT_IP, baud_checkset=False)
    time.sleep(0.5)

    def error_warn_changed(data):
        """Print robot errors and clear gripper comm glitches."""
        print_message("robot error={}".format(data["error_code"]))
        if data["error_code"] in RECOVERABLE_ERROR_CODES:
            arm.clean_error()

    arm.register_error_warn_changed_callback(error_warn_changed)
    arm.clean_warn()
    arm.clean_error()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)
    arm.set_tcp_load(GRIPPER_MASS_KG, GRIPPER_CENTER_OF_MASS_MM)
    time.sleep(1)

    # Start clean, as maddy_robot_control.py does: all buttons 0, no
    # reply, status IDLE.
    for i in range(BUTTON_COUNT):
        arm.write_single_holding_register(FIRST_BUTTON_REGISTER + i, 0)
    arm.write_single_holding_register(REPLY_REGISTER, 0)
    arm.write_single_holding_register(STATUS_REGISTER, IDLE)
    print_message("Ready. Waiting for HMI buttons.")

    loop_thread = None
    selected_size = DEFAULT_SIZE  # set by the size buttons
    loop_size = DEFAULT_SIZE      # size the current loop runs
    heartbeat = 0
    last_panel_result = 0
    previous_values = [0] * BUTTON_COUNT
    while arm.connected:
        # code 129-144 = Modbus exception (code - 128).
        code, values = arm.read_holding_registers(
            FIRST_BUTTON_REGISTER, BUTTON_COUNT
        )
        if code != 0:
            print_message("register read failed, code={}".format(code))
            time.sleep(REGISTER_READ_INTERVAL_S)
            continue

        if values != previous_values:
            print_message("HMI buttons 256-265: {}".format(values))

        running = loop_thread is not None and loop_thread.is_alive()
        stopped = hmi_stopped.is_set()
        controller_state = arm.state
        paused = running and not stopped and controller_state == 3
        moving = running and not stopped and not paused
        size = pressed_size(values, previous_values)

        # Publish before handling a button, as in the original. A changed
        # command state is reported on the next successful poll. A lamp
        # write error does not bypass handling an already-read STOP.
        heartbeat, panel_result = publish_panel_status(
            arm, heartbeat, running, stopped, controller_state
        )
        if panel_result != last_panel_result:
            if panel_result != 0:
                print_message("Panel HR 272-274 write failed, code={}. "
                              "Retrying on next poll.".format(panel_result))
            else:
                print_message("Panel HR 272-274 writes recovered.")
            last_panel_result = panel_result

        # STOP has priority. While STOP is held, discard other button
        # requests. Retry while the controller has not reported STOP.
        if values[STOP] != 0:
            if was_pressed(values, previous_values, STOP) or (
                stopped and controller_state != 4
            ):
                stop_arm(arm)
        elif stopped and controller_state != 4:
            # Do not permit START, resume or gripper commands before
            # controller STOP feedback. Press STOP again to retry.
            pass
        elif was_pressed(values, previous_values, START):
            if moving or paused:
                print_message("START: already running, ignored.")
            else:
                loop_size = selected_size
                loop_thread = start_loop(arm, loop_thread, loop_size)
        elif was_pressed(values, previous_values, PAUSE_RESUME):
            if not running:
                print_message("PAUSE: not running, ignored.")
            elif stopped and selected_size != loop_size:
                print_message("PAUSE: size changed to {}, press START."
                              .format(SIZE_NAMES[selected_size]))
            else:
                pause_or_resume(arm)
        elif was_pressed(values, previous_values, GRIPPER_OPEN):
            if moving:
                print_message("GRIPPER OPEN: robot moving, ignored.")
            else:
                hmi_gripper(arm, GRIPPER_OPEN_POSITION, "GRIPPER OPEN",
                            GRIPPER_OPEN)
        elif was_pressed(values, previous_values, GRIPPER_CLOSE):
            if moving:
                print_message("GRIPPER CLOSE: robot moving, ignored.")
            else:
                hmi_gripper(arm, GRIPPER_CLOSED_POSITION, "GRIPPER CLOSE",
                            GRIPPER_CLOSE)
        elif size is not None:
            if moving or paused:
                print_message("{}: robot not stopped, ignored."
                              .format(SIZE_NAMES[size]))
            else:
                selected_size = size
                arm.write_single_holding_register(REPLY_REGISTER, size + 1)
                print_message("{}: selected, pick up z {} mm. Press START."
                              .format(SIZE_NAMES[size],
                                      SIZE_PICK_UP_POSES[size][2]))
        elif was_pressed(values, previous_values, HOME):
            if moving or paused:
                print_message("HOME: robot not stopped, ignored.")
            else:
                loop_thread = start_home(arm, loop_thread)

        previous_values = values
        time.sleep(REGISTER_READ_INTERVAL_S)

    arm.disconnect()


if __name__ == "__main__":
    main()
