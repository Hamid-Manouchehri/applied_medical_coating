#!/usr/bin/env python3
"""xArm 6 HMI control, to run on the controller (UFactory Studio).

Reads the HMI button registers on the xArm 6 controller. GRIPPER OPEN /
CLOSE move the gripper; XS, S, M, L run one pick and place with a pick
height per size. Same register map as maddy_robot_control.py. START,
PAUSE and RESET only show up in the log.

Inputs:
    - Holding registers 256-264 on the xArm 6 controller, written by the
      HMI (192.168.1.10, Modbus TCP master): 256 START, 257 PAUSE,
      258 RESET, 259 GRIPPER OPEN, 260 GRIPPER CLOSE, 261-264 sizes.
    - PICK_POSE, PLACE_POSE and the four pick heights (User Settings).

Outputs:
    - Arm moves and gripper commands.
    - Reply register 270: button number (1-9) after handling it, 10 if a
      pick and place failed.
    - Status register 271: 1 (RUNNING) during a pick and place, else 0.
    - Button register values printed in the Studio log when they change.

Depends on:
    - none
"""

import time

from xarm.wrapper import XArmAPI


# -------------------- Start User Settings --------------------
# ---- 1. Robot ----
ROBOT_IP = "192.168.1.200"  # TODO xArm 6 IP; HMI Robot node must point here

# ---- 2. Pick and place (size buttons) ----
# Poses [x, y, z, roll, pitch, yaw] in mm and deg, robot base frame. Jog
# the arm in Studio and copy the values. None = size buttons do nothing.
PICK_POSE = None   # TODO above the pick point; its z is the safe height
PLACE_POSE = None  # TODO where the part is released
PICK_Z_XS_MM = None  # TODO XS pick height [mm], below PICK_POSE z
PICK_Z_S_MM = None   # TODO S pick height [mm], below PICK_POSE z
PICK_Z_M_MM = None   # TODO M pick height [mm], below PICK_POSE z
PICK_Z_L_MM = None   # TODO L pick height [mm], below PICK_POSE z

LINEAR_SPEED_MM_S = 100           # TODO tool speed [mm/s], 1-1000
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

# Place of each button in the list read from FIRST_BUTTON_REGISTER.
# Size order is from the old HMI project; check it in the log.
GRIPPER_OPEN = 3   # register 259
GRIPPER_CLOSE = 4  # register 260
SIZE_S = 5         # register 261
SIZE_XS = 6        # register 262
SIZE_M = 7         # register 263
SIZE_L = 8         # register 264

# Values of STATUS_REGISTER and REPLY_REGISTER.
IDLE = 0
RUNNING = 1
REPLY_ERROR = 10

# Error codes 19 and 28: end module (gripper RS485) comm glitch.
RECOVERABLE_ERROR_CODES = (19, 28)


def print_message(message):
    """Print a message with a timestamp."""
    current_time = time.strftime("%Y-%m-%d %H:%M:%S")
    print("[{}] {}".format(current_time, message))


def was_pressed(values, previous_values, button_index):
    """True if the button went from 0 to non-zero since the last read."""
    return values[button_index] != 0 and previous_values[button_index] == 0


def set_gripper(arm, position, label, wait):
    """Move the gripper; return True if the command succeeded."""
    code = arm.set_gripper_position(
        position, wait=wait, speed=GRIPPER_SPEED, auto_enable=True
    )
    print_message("{}: gripper to {}, code={}".format(label, position, code))
    return code == 0


def move_to(arm, pose, label):
    """Move the tool in a straight line to pose and wait until it arrives."""
    print_message("{}: moving to {}".format(label, pose))
    code = arm.set_position(
        *pose, speed=LINEAR_SPEED_MM_S, mvacc=LINEAR_ACCELERATION_MM_S2,
        wait=True
    )
    if code != 0:
        print_message("{}: move failed, code={}".format(label, code))
    return code == 0


def pick_and_place(arm, pick_z_mm, label):
    """Pick at pick_z_mm under PICK_POSE, release at PLACE_POSE."""
    pick_pose = list(PICK_POSE)
    pick_pose[2] = pick_z_mm  # same x, y and orientation, lower z

    if not set_gripper(arm, GRIPPER_OPEN_POSITION, label, wait=True):
        return False
    if not move_to(arm, PICK_POSE, label + " above pick"):
        return False
    if not move_to(arm, pick_pose, label + " pick"):
        return False
    if not set_gripper(arm, GRIPPER_CLOSED_POSITION, label, wait=True):
        return False
    if not move_to(arm, PICK_POSE, label + " lift"):
        return False
    if not move_to(arm, PLACE_POSE, label + " place"):
        return False
    return set_gripper(arm, GRIPPER_OPEN_POSITION, label, wait=True)


def run_size(arm, pick_z_mm, button_index, label):
    """Run one pick and place and report it to the HMI."""
    if None in (PICK_POSE, PLACE_POSE, pick_z_mm):
        print_message("{}: set PICK_POSE, PLACE_POSE and the pick height "
                      "in User Settings first.".format(label))
        return

    arm.write_single_holding_register(STATUS_REGISTER, RUNNING)
    if pick_and_place(arm, pick_z_mm, label):
        arm.write_single_holding_register(REPLY_REGISTER, button_index + 1)
        print_message("{}: done.".format(label))
    else:
        arm.write_single_holding_register(REPLY_REGISTER, REPLY_ERROR)
        print_message("{}: stopped. Restart the script to clear the "
                      "robot error.".format(label))
    arm.write_single_holding_register(STATUS_REGISTER, IDLE)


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

        if was_pressed(values, previous_values, GRIPPER_OPEN):
            if set_gripper(arm, GRIPPER_OPEN_POSITION, "GRIPPER OPEN",
                           wait=False):
                arm.write_single_holding_register(REPLY_REGISTER,
                                                  GRIPPER_OPEN + 1)

        if was_pressed(values, previous_values, GRIPPER_CLOSE):
            if set_gripper(arm, GRIPPER_CLOSED_POSITION, "GRIPPER CLOSE",
                           wait=False):
                arm.write_single_holding_register(REPLY_REGISTER,
                                                  GRIPPER_CLOSE + 1)

        # Each pick and place blocks: buttons are not read while it runs.
        if was_pressed(values, previous_values, SIZE_XS):
            run_size(arm, PICK_Z_XS_MM, SIZE_XS, "XS")

        if was_pressed(values, previous_values, SIZE_S):
            run_size(arm, PICK_Z_S_MM, SIZE_S, "S")

        if was_pressed(values, previous_values, SIZE_M):
            run_size(arm, PICK_Z_M_MM, SIZE_M, "M")

        if was_pressed(values, previous_values, SIZE_L):
            run_size(arm, PICK_Z_L_MM, SIZE_L, "L")

        previous_values = values
        time.sleep(REGISTER_READ_INTERVAL_S)

    arm.disconnect()


if __name__ == "__main__":
    main()
