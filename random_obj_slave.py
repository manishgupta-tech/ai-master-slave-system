import pybullet as p
import pybullet_data
import math
import time
import random

# --- INITIALIZE ---
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

# --- PARAMETERS ---
ROBOT_BASE_POS = [0, 0, 0]
MAX_REACH = 0.85  # The limit of the Kuka IIWA arm
BOX_POS = [0.5, 0.5, 0.05] # Target placement box

# --- LOAD MODELS ---
robot = p.loadURDF("kuka_iiwa/model.urdf", ROBOT_BASE_POS, useFixedBase=True)
box = p.loadURDF("tray/tray.urdf", BOX_POS, useFixedBase=True)

# --- FUNCTIONS ---
def show_alert(message, color=[1, 0, 0]):
    """Displays a floating 3D message in the simulation"""
    return p.addUserDebugText(message, [0, 0, 1.2], color, textSize=2, lifeTime=2)

def move_smoothly(target_pos, grasp_obj=-1):
    """Calculates IK and moves the arm over 40 steps for smoothness"""
    steps = 40
    start_pos = p.getLinkState(robot, 6)[0]
    
    for i in range(steps):
        t = i / steps
        # Linear interpolation
        curr_pos = [start_pos[j] + (target_pos[j] - start_pos[j]) * t for j in range(3)]
        
        # Calculate Brain (IK)
        joint_angles = p.calculateInverseKinematics(robot, 6, curr_pos)
        for j in range(7):
            p.setJointMotorControl2(robot, j, p.POSITION_CONTROL, joint_angles[j])
        
        p.stepSimulation()
        time.sleep(1/240)

# --- GUI CONTROLS ---
btn_spawn = p.addUserDebugParameter("Spawn Random Object", 1, 0, 1)
last_btn_val = 1
current_obj = -1
grasp_constraint = -1



print("Ready. Click 'Spawn Random Object' slider to test.")

while True:
    # 1. Check for Button Click to spawn a random object
    btn_val = p.readUserDebugParameter(btn_spawn)
    if btn_val != last_btn_val:
        # Delete old object if it exists
        if current_obj != -1:
            p.removeBody(current_obj)
        
        # Spawn object anywhere in a wide area (-1.2 to 1.2)
        rx = random.uniform(-1.2, 1.2)
        ry = random.uniform(-1.2, 1.2)
        current_obj = p.loadURDF("block.urdf", [rx, ry, 0.1])
        print(f"Object spawned at: {rx}, {ry}")
        
        # --- BRAIN ANALYSIS ---
        obj_pos, _ = p.getBasePositionAndOrientation(current_obj)
        dist_to_robot = math.dist([0,0,0], obj_pos)
        
        if dist_to_robot > MAX_REACH:
            show_alert("ALERT: OUT OF RANGE!", [1, 0, 0])
            print("System: Object too far for the arm to reach.")
        else:
            show_alert("OBJECT IN RANGE. PICKING...", [0, 1, 0])
            
            # --- PICK AND PLACE SEQUENCE ---
            # 1. Hover above
            move_smoothly([obj_pos[0], obj_pos[1], 0.3])
            # 2. Lower to object
            move_smoothly(obj_pos)
            # 3. Close Gripper (Attach)
            grasp_constraint = p.createConstraint(robot, 6, current_obj, -1, p.JOINT_FIXED, [0,0,0], [0,0,0], [0,0,0])
            # 4. Lift up
            move_smoothly([obj_pos[0], obj_pos[1], 0.4])
            # 5. Move to Box
            move_smoothly([BOX_POS[0], BOX_POS[1], 0.4])
            # 6. Lower into Box
            move_smoothly([BOX_POS[0], BOX_POS[1], 0.15])
            # 7. Open Gripper (Release)
            p.removeConstraint(grasp_constraint)
            # 8. Return to Home
            move_smoothly([0.5, 0, 0.5])
            show_alert("SUCCESS!", [0, 0, 1])

        last_btn_val = btn_val

    p.stepSimulation()
    time.sleep(1./240.)