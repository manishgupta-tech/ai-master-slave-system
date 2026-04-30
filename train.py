import pybullet as p
import pybullet_data
import math
import csv
import random

# --- SETUP ---
# Use DIRECT mode for high-speed data generation (no GUI)
p.connect(p.DIRECT) 
p.setAdditionalSearchPath(pybullet_data.getDataPath())
robot_id = p.loadURDF("kuka_iiwa/model.urdf", [0, 0, 0], useFixedBase=True)

# --- CONFIGURATION ---
DATA_SAMPLES = 50000
FILE_NAME = "picking_data.csv"
REACH_MIN = 0.4
REACH_MAX = 0.8

def get_random_reachable_pos():
    """Generates a random XYZ coordinate within the robot's workspace"""
    angle = random.uniform(-math.pi/2, math.pi/2)
    radius = random.uniform(REACH_MIN, REACH_MAX)
    x = radius * math.cos(angle)
    y = radius * math.sin(angle)
    z = 0.05 # Surface level
    return [x, y, z]

# --- GENERATION LOOP ---
print(f"Generating {DATA_SAMPLES} samples. Please wait...")

with open(FILE_NAME, mode='w', newline='') as file:
    writer = csv.writer(file)
    # Header: Obj position, Target position, and resulting 7 Joint Angles
    header = ['obj_x', 'obj_y', 'obj_z', 'tar_x', 'tar_y', 'tar_z']
    for j in range(7): header.append(f'joint_{j}')
    writer.writerow(header)

    for i in range(DATA_SAMPLES):
        # 1. Generate Random Scenarios
        obj_pos = get_random_reachable_pos()
        tar_pos = get_random_reachable_pos()
        
        # 2. Calculate "The Brain's" solution (IK)
        # We solve for the object position (The Pick)
        joint_angles = p.calculateInverseKinematics(robot_id, 6, obj_pos)
        
        # 3. Save Data
        row = obj_pos + tar_pos + list(joint_angles)
        writer.writerow(row)
        
        if i % 5000 == 0:
            print(f"Progress: {i}/{DATA_SAMPLES} samples saved.")

print(f"Done! File saved as {FILE_NAME}")
p.disconnect()