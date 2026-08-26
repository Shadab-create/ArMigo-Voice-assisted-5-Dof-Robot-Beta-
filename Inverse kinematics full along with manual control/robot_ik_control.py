import pybullet as p
import pybullet_data
import time
import numpy as np
import serial
import math
import os

# ==========================
# SERIAL CONFIG (ESP32)
# ==========================
SERIAL_PORT = os.environ.get("ARMIGO_PORT", "COM4")
BAUD_RATE = 115200
PACKET_START = 0xAA
SEND_HZ = 50.0

ser = None
try:
    ser = serial.Serial(
        SERIAL_PORT, BAUD_RATE, timeout=0, write_timeout=0.05
    )
    time.sleep(2)
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    print("[Serial] Connected")
except Exception as e:
    print("[Serial Warning]", e)
    ser = None

# ==========================
# JOINT FLIPS (ARM ONLY)
# ==========================
joint_flips = [-1, -1, -1, -1, -1]

# ==========================
# SEND ANGLES (5 ARM + 1 GRIPPER)
# ==========================
packet_sequence = 0


def send_angles(arm_joints, gripper_angle):
    """Send one fixed-size binary packet; the ESP32 always uses the newest target."""
    global ser
    global packet_sequence
    if ser is None:
        return
    try:
        servo_angles = []

        # Arm joints (rad → deg)
        for i, rad in enumerate(arm_joints):
            deg = math.degrees(rad) * joint_flips[i] + 90
            deg = int(round(np.clip(deg, 0, 180)))
            servo_angles.append(deg)

        # Gripper (already in degrees: 0–70)
        servo_angles.append(int(round(np.clip(gripper_angle, 0, 70))))

        payload = bytes([packet_sequence, *servo_angles])
        checksum = PACKET_START
        for value in payload:
            checksum ^= value
        ser.write(bytes([PACKET_START]) + payload + bytes([checksum]))
        packet_sequence = (packet_sequence + 1) & 0xFF

    except Exception as e:
        print("[Serial Write Error]", e)
        ser = None

# ==========================
# URDF PATH
# ==========================
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
URDF_PATH = os.path.join(SCRIPT_DIR, "my_robot", "robot.urdf")
if not os.path.exists(URDF_PATH):
    raise FileNotFoundError(f"URDF not found: {URDF_PATH}")

# ==========================
# PYBULLET SETUP
# ==========================
p.connect(p.GUI)
p.setAdditionalSearchPath(os.path.join(SCRIPT_DIR, "my_robot"))
p.setGravity(0, 0, -9.81)
p.loadURDF(os.path.join(pybullet_data.getDataPath(), "plane.urdf"))

robot = p.loadURDF(URDF_PATH, useFixedBase=True)
# Invisible, collision-free copy used only for forward-kinematics evaluation
# and the orientation-refinement IK pass.  This avoids resetting the simulated
# robot while the controller is running.
ik_probe = p.loadURDF(
    URDF_PATH,
    useFixedBase=True,
    flags=(p.URDF_IGNORE_VISUAL_SHAPES |
           p.URDF_IGNORE_COLLISION_SHAPES)
)
num_joints = p.getNumJoints(robot)

# Arm joints ONLY (5 joints)
movable_joints = [
    i for i in range(num_joints)
    if p.getJointInfo(robot, i)[2] != p.JOINT_FIXED
]

# ==========================
# GUI SLIDERS
# ==========================
gripper_slider = p.addUserDebugParameter("Gripper (0=open,70=close)", 0, 70, 0)
pitch_target_slider = p.addUserDebugParameter(
    "Gripper Pitch (90=horizontal 0=up 180=down)", 0, 180, 90
)

# ==========================
# JOINT LIMITS FOR IK
# ==========================
lower_limits = []
upper_limits = []
joint_ranges = []
rest_poses = []

for j in movable_joints:
    info = p.getJointInfo(robot, j)
    ll = info[8] if info[8] is not None else -math.pi / 2
    ul = info[9] if info[9] is not None else math.pi / 2
    lower_limits.append(ll)
    upper_limits.append(ul)
    joint_ranges.append(ul - ll if ul > ll else math.pi)
    rest_poses.append(0)

# ==========================
# INITIAL POSES
# ==========================
current_angles = [0] * len(movable_joints)
target_angles = current_angles.copy()

# Gripper (hardware only)
gripper_angle = 0  # 0=open, 70=close

for idx, joint in enumerate(movable_joints):
    p.resetJointState(robot, joint, current_angles[idx])
    p.setJointMotorControl2(robot, joint, p.POSITION_CONTROL,
                            targetPosition=current_angles[idx])

send_angles(current_angles, gripper_angle)

# ==========================
# END EFFECTOR
# ==========================
EE_INDEX = None
for i in range(num_joints):
    if p.getJointInfo(robot, i)[12].decode() == "ee":
        EE_INDEX = i
        break
if EE_INDEX is None:
    raise ValueError("EE link 'ee' not found")

ee_state = p.getLinkState(robot, EE_INDEX, computeForwardKinematics=True)
ee_pos = np.array(ee_state[4])
ee_orn = ee_state[5]

# ==========================
# AUTO-LEVEL / PITCH CONTROL
# ==========================
desired_pitch = p.getEulerFromQuaternion(ee_orn)[0]
PITCH_SMOOTHING = 0.25
PITCH_UPDATE_INTERVAL = 0.05
last_pitch_update = -math.inf


def update_pitch_target(now):
    """Return the smoothed pitch target and whether it changed this cycle."""
    global desired_pitch, last_pitch_update

    if now - last_pitch_update < PITCH_UPDATE_INTERVAL:
        return desired_pitch, False
    last_pitch_update = now

    slider_pitch = math.radians(
        p.readUserDebugParameter(pitch_target_slider)
    )
    error = (slider_pitch - desired_pitch + math.pi) % (2 * math.pi) - math.pi
    old_pitch = desired_pitch
    if abs(error) < math.radians(0.05):
        desired_pitch = slider_pitch
    else:
        desired_pitch += PITCH_SMOOTHING * error
    changed = abs(desired_pitch - old_pitch) > 1e-7
    return desired_pitch, changed

# ==========================
# MAIN LOOP PARAMETERS
# ==========================
EE_SPEED = 0.05  # metres/second while a movement key is held
workspace_min = np.array([-0.5, -0.5, 0])
workspace_max = np.array([0.5, 0.5, 0.5])
JOINT_SPEED = math.radians(120)  # simulation slew rate, radians/second
LOOP_HZ = 100.0
MOVEMENT_THRESHOLD = 1e-6
IK_SETTLE_FRAMES = 5
MAX_SINGLE_JUMP = 1.2
MAX_ORIENTED_POSITION_ERROR = 0.004

# Advance physics by the same amount of time as the control loop.  PyBullet's
# default 1/240 s step otherwise makes the simulated joints lag a 100 Hz loop.
p.setTimeStep(1.0 / LOOP_HZ)

ee_pos_prev = ee_pos.copy()
ik_settle_counter = 0
ik_frozen = False


def is_flip(new_solution, reference):
    """Reject a discontinuous IK branch while allowing normal joint motion."""
    for new_angle, old_angle in zip(new_solution, reference):
        diff = (new_angle - old_angle + math.pi) % (2 * math.pi) - math.pi
        if abs(diff) > MAX_SINGLE_JUMP:
            return True
    return False


def set_probe_pose(joint_angles):
    for joint, angle in zip(movable_joints, joint_angles):
        p.resetJointState(ik_probe, joint, angle)


def solve_coordinated_ik(target_position, target_pitch):
    """Solve XYZ first, then add pitch without forcing an incompatible yaw."""
    position_solution = list(p.calculateInverseKinematics(
        robot,
        EE_INDEX,
        target_position.tolist(),
        lowerLimits=lower_limits,
        upperLimits=upper_limits,
        jointRanges=joint_ranges,
        restPoses=current_angles,
        maxNumIterations=300,
        residualThreshold=1e-6
    )[:len(movable_joints)])

    # Determine the roll/yaw naturally required by the position-only solution.
    # Only pitch is replaced, so a base rotation needed for X movement remains
    # free instead of being incorrectly forced back to zero.
    set_probe_pose(position_solution)
    position_orn = p.getLinkState(
        ik_probe, EE_INDEX, computeForwardKinematics=True
    )[5]
    target_euler = list(p.getEulerFromQuaternion(position_orn))
    target_euler[0] = target_pitch
    target_orn = p.getQuaternionFromEuler(target_euler)

    oriented_solution = list(p.calculateInverseKinematics(
        ik_probe,
        EE_INDEX,
        target_position.tolist(),
        targetOrientation=target_orn,
        lowerLimits=lower_limits,
        upperLimits=upper_limits,
        jointRanges=joint_ranges,
        restPoses=position_solution,
        maxNumIterations=500,
        residualThreshold=1e-7
    )[:len(movable_joints)])

    # Position has priority when the requested position/pitch combination is
    # outside the five-DOF arm's reachable pose space.
    set_probe_pose(oriented_solution)
    solved_position = np.array(p.getLinkState(
        ik_probe, EE_INDEX, computeForwardKinematics=True
    )[4])
    if np.linalg.norm(solved_position - target_position) > MAX_ORIENTED_POSITION_ERROR:
        return position_solution
    return oriented_solution


def is_key_down(keys, key_code):
    return key_code in keys and keys[key_code] & p.KEY_IS_DOWN


target_triad_ids = [-1, -1, -1]


def update_target_triad(pos, orn, scale=0.08):
    rot = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
    colors = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]
    for i in range(3):
        target_triad_ids[i] = p.addUserDebugLine(
            pos,
            pos + rot[:, i] * scale,
            colors[i],
            lineWidth=2,
            lifeTime=0,
            replaceItemUniqueId=target_triad_ids[i]
        )


print("\n[Controls]")
print("  Arrow keys / WASD -> X / Y position")
print("  PgUp/PgDn / Q/E -> Z position")
print("  Pitch slider -> automatic gripper leveling")
print("  Click inside the PyBullet window before using the keys.\n")

# ==========================
# MAIN LOOP
# ==========================
try:
    last_loop = time.perf_counter()
    next_loop = last_loop
    last_send = 0.0
    while True:
        now = time.perf_counter()
        dt = min(now - last_loop, 0.05)
        last_loop = now
        keys = p.getKeyboardEvents()

        # --- Gripper slider ---
        gripper_angle = p.readUserDebugParameter(gripper_slider)

        # --- Move EE ---
        step_size = EE_SPEED * dt
        if is_key_down(keys, p.B3G_LEFT_ARROW) or is_key_down(keys, ord('a')):
            ee_pos[0] -= step_size
        if is_key_down(keys, p.B3G_RIGHT_ARROW) or is_key_down(keys, ord('d')):
            ee_pos[0] += step_size
        if is_key_down(keys, p.B3G_UP_ARROW) or is_key_down(keys, ord('w')):
            ee_pos[1] += step_size
        if is_key_down(keys, p.B3G_DOWN_ARROW) or is_key_down(keys, ord('s')):
            ee_pos[1] -= step_size
        if is_key_down(keys, p.B3G_PAGE_UP) or is_key_down(keys, ord('q')):
            ee_pos[2] += step_size
        if is_key_down(keys, p.B3G_PAGE_DOWN) or is_key_down(keys, ord('e')):
            ee_pos[2] -= step_size

        ee_pos = np.clip(ee_pos, workspace_min, workspace_max)
        pitch_target, pitch_moved = update_pitch_target(now)

        # --- IK ---
        # Re-solving an unchanged target produces tiny numerical differences
        # that become visible motor jitter.  Re-solve while the target moves,
        # then keep the last valid solution once it has settled.
        ee_moved = np.linalg.norm(ee_pos - ee_pos_prev) > MOVEMENT_THRESHOLD
        ee_pos_prev = ee_pos.copy()
        if ee_moved or pitch_moved:
            ik_settle_counter = 0
            ik_frozen = False
        else:
            ik_settle_counter += 1
            if ik_settle_counter >= IK_SETTLE_FRAMES:
                ik_frozen = True

        if not ik_frozen:
            new_target = solve_coordinated_ik(ee_pos, pitch_target)
            if not is_flip(new_target, target_angles):
                target_angles = new_target

        # --- Smooth arm motion ---
        for i in range(len(current_angles)):
            diff = target_angles[i] - current_angles[i]
            if diff > math.pi:
                diff -= 2 * math.pi
            elif diff < -math.pi:
                diff += 2 * math.pi
            max_step = JOINT_SPEED * dt
            current_angles[i] += np.clip(diff, -max_step, max_step)
            current_angles[i] = float(np.clip(
                current_angles[i], lower_limits[i], upper_limits[i]
            ))

        # --- Apply to simulation ---
        for idx, joint in enumerate(movable_joints):
            p.setJointMotorControl2(
                robot, joint, p.POSITION_CONTROL,
                targetPosition=current_angles[idx]
            )

        # --- Send to ESP32 ---
        # Send IK targets, not the already-smoothed simulation positions.  The
        # ESP32 is the single source of servo smoothing, avoiding double lag.
        if now - last_send >= 1.0 / SEND_HZ:
            send_angles(target_angles, gripper_angle)
            last_send = now

        update_target_triad(ee_pos, p.getQuaternionFromEuler([0, 0, 0]))

        p.stepSimulation()
        next_loop += 1.0 / LOOP_HZ
        delay = next_loop - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            next_loop = time.perf_counter()

except KeyboardInterrupt:
    print("Exiting simulation...")

finally:
    if ser:
        ser.close()
    p.disconnect()
    input("Press Enter to exit...")
