import pybullet as p
import pybullet_data
import math
import time
import psycopg2

# ==========================================
#        DATABASE CONNECTION
# ==========================================
conn = psycopg2.connect(
    dbname="robo",
    user="postgres",
    password="2622",
    host="localhost",
    port="5432"
)

cursor = conn.cursor()

cursor.execute("""
CREATE TABLE IF NOT EXISTS packing_log (
    id SERIAL PRIMARY KEY,
    object_id INT,
    object_x FLOAT,
    object_y FLOAT,
    object_z FLOAT,
    placed BOOLEAN,
    timestamp FLOAT
)
""")
conn.commit()

# ==========================================
#        1. INITIALIZE
# ==========================================
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0, 0, -9.81)
p.loadURDF("plane.urdf")

# ==========================================
#        2. CONFIGURATION
# ==========================================
MAX_REACH = 0.85
SLAVE_BASE = [0, -1, 0]
BOX_POS = [0.4, -1.2, 0.01]

# ==========================================
#        3. LOAD ARMS
# ==========================================
master_robot = p.loadURDF("kuka_iiwa/model.urdf", [0, 1, 0], useFixedBase=True)
p.changeVisualShape(master_robot, -1, rgbaColor=[1, 0, 0, 0.3])

slider_x = p.addUserDebugParameter("Master X", -0.7, 0.7, 0.4)
slider_y = p.addUserDebugParameter("Master Y", 0.5, 1.5, 1.0)
slider_z = p.addUserDebugParameter("Master Z", 0.0, 0.8, 0.5)

slave_robot = p.loadURDF("kuka_iiwa/model.urdf", SLAVE_BASE, useFixedBase=True)
p.changeVisualShape(slave_robot, -1, rgbaColor=[0, 0.4, 0.8, 1])

# ==========================================
#        4. OBJECTS
# ==========================================
manual_positions = [
    [0.3, -0.7, 0.05], [0.5, -0.8, 0.05], [0.2, -1.3, 0.05], [0.6, -1.1, 0.05],
    [0.4, -1.0, 0.05], [0.1, -0.8, 0.05], [0.5, -1.3, 0.05], [0.7, -0.9, 0.05],
    [0.3, -1.4, 0.05], [0.0, -1.2, 0.05], [0.6, -0.7, 0.05], [0.2, -0.6, 0.05],
    [1.1, -1.0, 0.05], [-0.3, -1.9, 0.05], [0.9, -0.4, 0.05], [1.3, -1.5, 0.05]
]

box = p.loadURDF("tray/tray.urdf", BOX_POS, useFixedBase=True, globalScaling=0.25)

object_ids = []
for pos in manual_positions:
    uid = p.loadURDF("block.urdf", pos, globalScaling=0.5)
    dist = math.dist(SLAVE_BASE, pos)
    color = [0, 0.6, 1, 1] if dist <= MAX_REACH else [0.2, 0.2, 0.2, 1]
    p.changeVisualShape(uid, -1, rgbaColor=color)
    object_ids.append(uid)

# ==========================================
#        FUNCTIONS
# ==========================================
def update_master():
    tx = p.readUserDebugParameter(slider_x)
    ty = p.readUserDebugParameter(slider_y)
    tz = p.readUserDebugParameter(slider_z)
    joints = p.calculateInverseKinematics(master_robot, 6, [tx, ty, tz])
    for j in range(7):
        p.setJointMotorControl2(master_robot, j, p.POSITION_CONTROL, joints[j])

def move_fast(target):
    steps = 50
    start = p.getLinkState(slave_robot, 6)[0]
    for i in range(steps):
        update_master()
        t = i / steps
        curr = [start[j] + (target[j] - start[j]) * t for j in range(3)]
        joints = p.calculateInverseKinematics(slave_robot, 6, curr)
        for j in range(7):
            p.setJointMotorControl2(slave_robot, j, p.POSITION_CONTROL, joints[j])
        p.stepSimulation()
        time.sleep(1/240)

# ==========================================
#        EXECUTION
# ==========================================
start_time = time.time()
time.sleep(1)

for obj in object_ids:
    pos, _ = p.getBasePositionAndOrientation(obj)
    distance = math.dist(SLAVE_BASE, pos)

    if distance > MAX_REACH:
        alert_id = p.addUserDebugText(
            "ALERT: OUT OF REACH",
            [pos[0], pos[1], pos[2]+0.2],
            [1, 0, 0], 1.5)
        time.sleep(1.5)
        p.removeUserDebugItem(alert_id)

        # Log unreachable object
        cursor.execute("""
            INSERT INTO packing_log
            (object_id, object_x, object_y, object_z, placed, timestamp)
            VALUES (%s, %s, %s, %s, %s, %s)
        """, (obj, pos[0], pos[1], pos[2], False,
              time.time() - start_time))
        conn.commit()

        continue

    # PICK
    move_fast([pos[0], pos[1], 0.25])
    move_fast([pos[0], pos[1], 0.04])
    cid = p.createConstraint(slave_robot, 6, obj, -1,
                             p.JOINT_FIXED, [0,0,0], [0,0,0], [0,0,0])

    # PLACE
    move_fast([pos[0], pos[1], 0.4])
    move_fast([BOX_POS[0], BOX_POS[1], 0.4])
    move_fast([BOX_POS[0], BOX_POS[1], 0.1])

    p.removeConstraint(cid)
    move_fast([0.3, -1.0, 0.4])

    # Log successful placement
    cursor.execute("""
        INSERT INTO packing_log
        (object_id, object_x, object_y, object_z, placed, timestamp)
        VALUES (%s, %s, %s, %s, %s, %s)
    """, (obj, pos[0], pos[1], pos[2], True,
          time.time() - start_time))
    conn.commit()

# Keep simulation running
while True:
    update_master()
    p.stepSimulation()
    time.sleep(1/240)