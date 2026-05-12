import pybullet as p
import time
import pybullet_data

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.configureDebugVisualizer(p.COV_ENABLE_KEYBOARD_SHORTCUTS, 0)
p.setGravity(0, 0, -9.8)

plane = p.loadURDF("plane.urdf")
robot = p.loadURDF("r2d2.urdf", [0, 0, 0.1], useFixedBase=False)
robot2 = p.loadURDF("r2d2.urdf", [2, 0, 0.1], useFixedBase=False)

arm_joint1 = None
arm_joint2 = None
for j in range(p.getNumJoints(robot)):
    info = p.getJointInfo(robot, j)
    name = info[1]
    if isinstance(name, bytes):
        name = name.decode("utf-8", errors="ignore")
    if str(name).lower() == "gripper_extension":
        arm_joint1 = j
        break

for j in range(p.getNumJoints(robot2)):
    info = p.getJointInfo(robot2, j)
    name = info[1]
    if isinstance(name, bytes):
        name = name.decode("utf-8", errors="ignore")
    if str(name).lower() == "gripper_extension":
        arm_joint2 = j
        break

print("Robot 1 arm joint:", arm_joint1)
print("Robot 2 arm joint:", arm_joint2)

gripper_joints1 = []
for j in range(p.getNumJoints(robot)):
    info = p.getJointInfo(robot, j)
    name = info[1]
    if isinstance(name, bytes):
        name = name.decode("utf-8", errors="ignore")
    if str(name).lower() in ("left_gripper_joint", "right_gripper_joint"):
        gripper_joints1.append(j)

print("Robot 1 gripper joints:", gripper_joints1)

gripper_joints2 = []
for j in range(p.getNumJoints(robot2)):
    info = p.getJointInfo(robot2, j)
    name = info[1]
    if isinstance(name, bytes):
        name = name.decode("utf-8", errors="ignore")
    if str(name).lower() in ("left_gripper_joint", "right_gripper_joint"):
        gripper_joints2.append(j)

print("Robot 2 gripper joints:", gripper_joints2)

speed1 = 1.0
speed2 = 1.0
arm_pos1 = 0.0
arm_pos2 = 0.0
gripper_pos1 = 0.0
gripper_pos2 = 0.0
arm_step = 0.05
grip_step = 0.05
grip_min = 0.0
grip_max = 0.548

print("Robot 1 controls: arrow keys move, U/J extend/retract, I/K open/close gripper")
print("Robot 2 controls: WASD move, T/G extend/retract, Y/H open/close gripper")

try:
    while True:
        keys = p.getKeyboardEvents()

        vx1 = 0
        vy1 = 0
        vx2 = 0
        vy2 = 0

        if keys.get(p.B3G_LEFT_ARROW, 0) & p.KEY_IS_DOWN:
            vx1 = -speed1
        if keys.get(p.B3G_RIGHT_ARROW, 0) & p.KEY_IS_DOWN:
            vx1 = speed1
        if keys.get(p.B3G_UP_ARROW, 0) & p.KEY_IS_DOWN:
            vy1 = speed1
        if keys.get(p.B3G_DOWN_ARROW, 0) & p.KEY_IS_DOWN:
            vy1 = -speed1

        if keys.get(ord("a"), 0) & p.KEY_IS_DOWN or keys.get(ord("A"), 0) & p.KEY_IS_DOWN:
            vx2 = -speed2
        if keys.get(ord("d"), 0) & p.KEY_IS_DOWN or keys.get(ord("D"), 0) & p.KEY_IS_DOWN:
            vx2 = speed2
        if keys.get(ord("w"), 0) & p.KEY_IS_DOWN or keys.get(ord("W"), 0) & p.KEY_IS_DOWN:
            vy2 = speed2
        if keys.get(ord("s"), 0) & p.KEY_IS_DOWN or keys.get(ord("S"), 0) & p.KEY_IS_DOWN:
            vy2 = -speed2

        if (keys.get(ord("u"), 0) & p.KEY_IS_DOWN or keys.get(ord("U"), 0) & p.KEY_IS_DOWN) and arm_joint1 is not None:
            arm_pos1 = max(-0.38, arm_pos1 - arm_step)
        if (keys.get(ord("j"), 0) & p.KEY_IS_DOWN or keys.get(ord("J"), 0) & p.KEY_IS_DOWN) and arm_joint1 is not None:
            arm_pos1 = min(0.0, arm_pos1 + arm_step)
        if keys.get(ord("i"), 0) & p.KEY_IS_DOWN or keys.get(ord("I"), 0) & p.KEY_IS_DOWN:
            gripper_pos1 = min(grip_max, gripper_pos1 + grip_step)
        if keys.get(ord("k"), 0) & p.KEY_IS_DOWN or keys.get(ord("K"), 0) & p.KEY_IS_DOWN:
            gripper_pos1 = max(grip_min, gripper_pos1 - grip_step)

        if (keys.get(ord("t"), 0) & p.KEY_IS_DOWN or keys.get(ord("T"), 0) & p.KEY_IS_DOWN) and arm_joint2 is not None:
            arm_pos2 = max(-0.38, arm_pos2 - arm_step)
        if (keys.get(ord("g"), 0) & p.KEY_IS_DOWN or keys.get(ord("G"), 0) & p.KEY_IS_DOWN) and arm_joint2 is not None:
            arm_pos2 = min(0.0, arm_pos2 + arm_step)
        if keys.get(ord("y"), 0) & p.KEY_IS_DOWN or keys.get(ord("Y"), 0) & p.KEY_IS_DOWN:
            gripper_pos2 = min(grip_max, gripper_pos2 + grip_step)
        if keys.get(ord("h"), 0) & p.KEY_IS_DOWN or keys.get(ord("H"), 0) & p.KEY_IS_DOWN:
            gripper_pos2 = max(grip_min, gripper_pos2 - grip_step)

        if arm_joint1 is not None:
            p.resetJointState(robot, arm_joint1, arm_pos1)
        if arm_joint2 is not None:
            p.resetJointState(robot2, arm_joint2, arm_pos2)

        for joint in gripper_joints1:
            p.resetJointState(robot, joint, gripper_pos1)
        for joint in gripper_joints2:
            p.resetJointState(robot2, joint, gripper_pos2)

        p.resetBaseVelocity(robot, linearVelocity=[vx1, vy1, 0], angularVelocity=[0, 0, 0])
        p.resetBaseVelocity(robot2, linearVelocity=[vx2, vy2, 0], angularVelocity=[0, 0, 0])

        p.stepSimulation()
        time.sleep(1 / 240)
finally:
    p.disconnect()
