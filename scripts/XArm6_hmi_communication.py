#!/usr/bin/env python3
"""xArm 6 HMI control, to run on the controller (UFactory Studio).

Reads the HMI button registers on the xArm 6 controller. START goes to
the start waypoint above PICK_POSE, opens the gripper and goes down to
PICK_POSE, then repeats pick and place in a loop: grasp, lift, move
above the place, lower, release, and go back to PICK_POSE. The HMI
PAUSE tag pauses / resumes the arm, the RESET tag stops it. GRIPPER
OPEN / CLOSE work only while the arm is not moving. Same register map
as maddy_robot_control.py.

Buttons:
    - START: not running -> go to the start waypoint and loop. Moving or
      paused -> nothing. Stopped -> drop the stopped cycle, go to the
      start waypoint and loop again.
    - STOP (rb_reset): moving or paused -> stop. Stopped or not running
      -> nothing.
    - PAUSE / RESUME (rb_pause): moving -> pause. Paused -> resume.
      Stopped -> continue the stopped cycle. Not running -> nothing.
    - GRIPPER OPEN / CLOSE: stopped, paused or not running -> move the
      gripper. Moving -> nothing.

Inputs:
    - Holding registers 256-260 on the xArm 6 controller, written by the
      HMI (192.168.1.10, Modbus TCP master): 256 START, 257 PAUSE
      (rb_pause, used as PAUSE / RESUME), 258 RESET (rb_reset, used as
      STOP), 259 GRIPPER OPEN, 260 GRIPPER CLOSE. 261-264 (sizes) are
      only logged.
    - PICK_POSE, LIFT_MM, PLACE_ABOVE_POSE, LOWER_MM (User Settings).

Outputs:
    - Arm moves and gripper commands.
    - Reply register 270: button number (1-5) after handling it, 10 if a
      pick and place failed.
    - Status register 271: 1 (RUNNING) during the loop, 2 after STOP or
      PAUSE, else 0.
    - Button register values printed in the Studio log when they change.


Note: Upload this on XArm controller and execute it.

Depends on:
    - none
"""

import threading
import time

from xarm.wrapper import XArmAPI


# -------------------- Start User Settings --------------------
# ---- 1. Robot ----
ROBOT_IP = "192.168.1.200"  # TODO xArm 6 IP; HMI Robot node must point here

# ---- 2. Pick and place (START button) ----
# Poses [x, y, z, roll, pitch, yaw] in mm and deg, robot base frame. Jog
# the arm in Studio and copy the values.
PICK_POSE = [330, 0, 290, 180.0, 0.0, 0.0]  # TODO initial pose and grasp
LIFT_MM = 100  # TODO lift above PICK_POSE before transit [mm], 0-300
PLACE_ABOVE_POSE = [150, 200, 390, 180.0, 0.0, 0.0]  # TODO above place
LOWER_MM = 100  # TODO lower from PLACE_ABOVE_POSE to release [mm], 0-300

LINEAR_SPEED_MM_S = 200           # TODO tool speed [mm/s], 1-1000
LINEAR_ACCELERATION_MM_S2 = 2000  # TODO tool accel [mm/s^2], 1-50000

# ---- 3. Gripper ----
GRIPPER_OPEN_POSITION = 400  # TODO device units, -10 (tight) to 850 (open)
GRIPPER_CLOSED_POSITION = 0  # TODO device units, -10 to 850
GRIPPER_SPEED = 4000         # TODO device units, 0 to 5000
GRIPPER_MASS_KG = 0.82                  # TODO tool payload [kg]
GRIPPER_CENTER_OF_MASS_MM = [0, 0, 48]  # TODO payload CoM [mm], tool frame

# ---- 4. HMI registers (must match the HMI, see maddy_robot_control.py) --
FIRST_BUTTON_REGISTER = 256  # TODO START button; buttons are 256-264
BUTTON_COUNT = 9             # TODO START, PAUSE, RESET, OPEN, CLOSE, sizes
REPLY_REGISTER = 270         # TODO last handled button, read by the HMI
STATUS_REGISTER = 271        # TODO 0 IDLE 1 RUNNING 2 PAUSED 3 GOING HOME

# ---- 5. Timing ----
REGISTER_READ_INTERVAL_S = 0.05  # TODO button poll period [s], 0.05-0.2
# -------------------- End User Settings --------------------

# Derived poses: same x, y and orientation, only z shifted.
PICK_ABOVE_POSE = list(PICK_POSE)  # also the start waypoint
PICK_ABOVE_POSE[2] = PICK_POSE[2] + LIFT_MM
PLACE_POSE = list(PLACE_ABOVE_POSE)
PLACE_POSE[2] = PLACE_ABOVE_POSE[2] - LOWER_MM

# Place of each button in the list read from FIRST_BUTTON_REGISTER.
START = 0          # register 256, HMI tag rb_start
PAUSE_RESUME = 1   # register 257, HMI tag rb_pause
STOP = 2           # register 258, HMI tag rb_reset
GRIPPER_OPEN = 3   # register 259
GRIPPER_CLOSE = 4  # register 260

# Values of STATUS_REGISTER and REPLY_REGISTER.
IDLE = 0
RUNNING = 1
PAUSED = 2
REPLY_ERROR = 10

# Set by STOP, cleared by PAUSE / RESUME or START. The loop waits on it.
hmi_stopped = threading.Event()

# Set by START while stopped: the waiting loop ends, a new one starts.
cancel_loop = threading.Event()

# Error codes 19 and 28: end module (gripper RS485) comm glitch.
RECOVERABLE_ERROR_CODES = (19, 28)


def print_message(message):
    """Print a message with a timestamp."""
    current_time = time.strftime("%Y-%m-%d %H:%M:%S")
    print("[{}] {}".format(current_time, message))


def was_pressed(values, previous_values, button_index):
    """True if the button went from 0 to non-zero since the last read."""
    return values[button_index] != 0 and previous_values[button_index] == 0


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


def go_to_start(arm):
    """Start waypoint above PICK_POSE, open, down to PICK_POSE."""
    if not move_to(arm, PICK_ABOVE_POSE, "start waypoint"):
        return False
    if not set_gripper(arm, GRIPPER_OPEN_POSITION, "open", wait=True):
        return False
    return move_to(arm, PICK_POSE, "pick")


def pick_and_place(arm):
    """One cycle from PICK_POSE (gripper open) back to PICK_POSE."""
    if not set_gripper(arm, GRIPPER_CLOSED_POSITION, "grasp", wait=True):
        return False
    if not move_to(arm, PICK_ABOVE_POSE, "lift"):
        return False
    if not move_to(arm, PLACE_ABOVE_POSE, "above place"):
        return False
    if not move_to(arm, PLACE_POSE, "place"):
        return False
    if not set_gripper(arm, GRIPPER_OPEN_POSITION, "release", wait=True):
        return False
    if not move_to(arm, PLACE_ABOVE_POSE, "retreat"):
        return False
    if not move_to(arm, PICK_ABOVE_POSE, "back above pick"):
        return False
    return move_to(arm, PICK_POSE, "back to pick")


def run_loop(arm):
    """Go to the start, then repeat pick and place until a cycle fails or
    START restarts the loop after a STOP."""
    arm.write_single_holding_register(STATUS_REGISTER, RUNNING)
    loop_ok = go_to_start(arm)

    cycle_count = 0
    while loop_ok:
        loop_ok = pick_and_place(arm)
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


def start_loop(arm, old_loop_thread):
    """HMI rb_start: drop a stopped loop, re-enable, start a new loop."""
    if old_loop_thread is not None and old_loop_thread.is_alive():
        cancel_loop.set()
        old_loop_thread.join()  # it leaves wait_while_stopped
    cancel_loop.clear()
    hmi_stopped.clear()
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)  # ready to move, also after a STOP
    time.sleep(1)  # settle before the first move, as at startup
    arm.write_single_holding_register(REPLY_REGISTER, START + 1)
    print_message("START: going to the start waypoint, then looping.")

    loop_thread = threading.Thread(target=run_loop, args=(arm,),
                                   daemon=True)
    loop_thread.start()
    return loop_thread


def stop_arm(arm):
    """HMI rb_reset: stop the arm; PAUSE continues, START restarts."""
    hmi_stopped.set()  # before set_state, so the failed move sees it
    code = arm.set_state(4)  # stop: decelerate, drop queued moves
    arm.write_single_holding_register(STATUS_REGISTER, PAUSED)
    arm.write_single_holding_register(REPLY_REGISTER, STOP + 1)
    print_message("STOP: arm stopped, code={}. PAUSE continues, START "
                  "restarts.".format(code))


def pause_or_resume(arm):
    """HMI rb_pause: continue after STOP, resume if paused, else pause."""
    if hmi_stopped.is_set():
        arm.motion_enable(True)
        arm.set_mode(0)
        code = arm.set_state(0)  # ready to move again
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

    arm.write_single_holding_register(STATUS_REGISTER, status)
    arm.write_single_holding_register(REPLY_REGISTER, PAUSE_RESUME + 1)
    print_message("PAUSE: {}, code={}".format(message, code))


def main():
    print_message(
        "reading: HMI button registers {} to {} on {}".format(
            FIRST_BUTTON_REGISTER,
            FIRST_BUTTON_REGISTER + BUTTON_COUNT - 1,
            ROBOT_IP,
        )
    )
    print_message(
        "writing: arm and gripper commands, reply register {}, status "
        "register {}".format(REPLY_REGISTER, STATUS_REGISTER)
    )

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
            print_message("HMI buttons 256-264: {}".format(values))

        running = loop_thread is not None and loop_thread.is_alive()
        stopped = running and hmi_stopped.is_set()
        paused = running and not stopped and arm.state == 3
        moving = running and not stopped and not paused

        # One button per read.
        if was_pressed(values, previous_values, START):
            if moving or paused:
                print_message("START: already running, ignored.")
            else:
                loop_thread = start_loop(arm, loop_thread)
        elif was_pressed(values, previous_values, STOP):
            if moving or paused:
                stop_arm(arm)
            else:
                print_message("STOP: not moving, ignored.")
        elif was_pressed(values, previous_values, PAUSE_RESUME):
            if running:
                pause_or_resume(arm)
            else:
                print_message("PAUSE: not running, ignored.")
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

        previous_values = values
        time.sleep(REGISTER_READ_INTERVAL_S)

    arm.disconnect()


if __name__ == "__main__":
    main()
