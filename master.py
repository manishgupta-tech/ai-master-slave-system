import pybullet as p
import pybullet_data
import math
import time
import psycopg2

# ==========================================
#        POSTGRESQL CONNECTION
# ==========================================
conn = psycopg2.connect(
    dbname="robo",
    user="postgres",
    password="2622",
    host="localhost",
    port="5432"
)

cursor = conn.cursor()

# Create table if not exists
cursor.execute("""
CREATE TABLE IF NOT EXISTS packing_data (
    id SERIAL PRIMARY KEY,
    timestamp FLOAT,
    x FLOAT,
    y FLOAT,
    z FLOAT,
    gripper FLOAT
)
""")
conn.commit()

# ==========================================
#        PYBULLET SETUP
# ==========================================
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

ARM_DIST = 2.0
MAX_REACH = 0.85

MASTER_BASE = [0, 0, 0]
SLAVE_BASE  = [ARM_DIST, 0, 0]

# ==========================================
#        LOAD ROBOTS
# ==========================================
master_arm = p.loadURDF("kuka_iiwa/model.urdf", MASTER_BASE, useFixedBase=True)
slave_arm  = p.loadURDF("kuka_iiwa/model.urdf", SLAVE_BASE, useFixedBase=True)

# ==========================================
#        LOAD TRAY BOXES
# ==========================================
MASTER_BOX_POS = [0.4, 0, 0]
SLAVE_BOX_POS  = [ARM_DIST + 0.4, 0, 0]

master_box = p.loadURDF("tray/tray.urdf",
                        MASTER_BOX_POS,
                        useFixedBase=True,
                        globalScaling=0.25)

slave_box = p.loadURDF("tray/tray.urdf",
                       SLAVE_BOX_POS,
                       useFixedBase=True,
                       globalScaling=0.25)

# Make trays black
p.changeVisualShape(master_box, -1, rgbaColor=[0,0,0,1])
p.changeVisualShape(slave_box, -1, rgbaColor=[0,0,0,1])

# ==========================================
#        SPAWN OBJECTS (16)
# ==========================================
master_objs = []
slave_objs  = []

for i in range(16):
    row = i // 4
    col = i % 4

    pos_m = [0.65 + row*0.12, (col-1.5)*0.20, 0.05]
    pos_s = [0.65 + ARM_DIST + row*0.12, (col-1.5)*0.20, 0.05]

    uid_m = p.loadURDF("block.urdf", pos_m, globalScaling=0.5)
    uid_s = p.loadURDF("block.urdf", pos_s, globalScaling=0.5)

    dist_m = math.dist(MASTER_BASE, pos_m)
    dist_s = math.dist(SLAVE_BASE, pos_s)

    color_m = [0, 0.6, 1, 1] if dist_m <= MAX_REACH else [0.2,0.2,0.2,1]
    color_s = [0, 0.6, 1, 1] if dist_s <= MAX_REACH else [0.2,0.2,0.2,1]

    p.changeVisualShape(uid_m, -1, rgbaColor=color_m)
    p.changeVisualShape(uid_s, -1, rgbaColor=color_s)

    master_objs.append(uid_m)
    slave_objs.append(uid_s)

# ==========================================
#        CONTROLS
# ==========================================
sx = p.addUserDebugParameter("X", -0.8, 0.8, 0.5)
sy = p.addUserDebugParameter("Y", -0.8, 0.8, 0)
sz = p.addUserDebugParameter("Z", 0.1, 1.0, 0.3)
btn_grip = p.addUserDebugParameter("GRIPPER", 0, 1, 1)

# ==========================================
#        HELPER FUNCTION
# ==========================================
def move_arm(robot, target):
    joint_angles = p.calculateInverseKinematics(robot, 6, target)
    for i in range(7):
        p.setJointMotorControl2(robot, i,
                                p.POSITION_CONTROL,
                                joint_angles[i])

# ==========================================
#        MAIN LOOP
# ==========================================
grasp_m = -1
grasp_s = -1
start_time = time.time()

while True:

    x = p.readUserDebugParameter(sx)
    y = p.readUserDebugParameter(sy)
    z = p.readUserDebugParameter(sz)
    grip = p.readUserDebugParameter(btn_grip)

    target_m = [x, y, z]

    # Move Master
    move_arm(master_arm, target_m)

    # Mirror Slave
    move_arm(slave_arm, [x + ARM_DIST, y, z])

    # MASTER GRIP
    if grip < 0.3 and grasp_m == -1:
        hand = p.getLinkState(master_arm, 6)[0]
        for obj in master_objs:
            if math.dist(hand, p.getBasePositionAndOrientation(obj)[0]) < 0.15:
                grasp_m = p.createConstraint(master_arm,6,obj,-1,
                                             p.JOINT_FIXED,[0,0,0],[0,0,0],[0,0,0])
    elif grip > 0.7 and grasp_m != -1:
        p.removeConstraint(grasp_m)
        grasp_m = -1

    # SLAVE GRIP
    if grip < 0.3 and grasp_s == -1:
        hand = p.getLinkState(slave_arm, 6)[0]
        for obj in slave_objs:
            if math.dist(hand, p.getBasePositionAndOrientation(obj)[0]) < 0.15:
                grasp_s = p.createConstraint(slave_arm,6,obj,-1,
                                             p.JOINT_FIXED,[0,0,0],[0,0,0],[0,0,0])
    elif grip > 0.7 and grasp_s != -1:
        p.removeConstraint(grasp_s)
        grasp_s = -1

    # ==========================================
    #        INSERT DATA INTO POSTGRESQL
    # ==========================================
    current_time = time.time() - start_time

    cursor.execute("""
        INSERT INTO packing_data (timestamp, x, y, z, gripper)
        VALUES (%s, %s, %s, %s, %s)
    """, (current_time, x, y, z, grip))

    conn.commit()

    p.stepSimulation()
    time.sleep(1/240)