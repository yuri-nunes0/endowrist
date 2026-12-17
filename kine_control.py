import mujoco
import mujoco.viewer
import time
import numpy as np

model = mujoco.MjModel.from_xml_path("mjmodel.xml")
data = mujoco.MjData(model)

# ID das juntas
pos_x = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "pos_x")
pos_y = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "pos_y")
pos_z = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "pos_z")
roll = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "roll")
wrist_pitch = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "wrist_pitch")
wrist_yaw = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "wrist_yaw")
jaw = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "jaw")

# Índice de cada junta dentro de data.qpos
idx_x = model.jnt_qposadr[pos_x]
idx_y = model.jnt_qposadr[pos_y]
idx_z = model.jnt_qposadr[pos_z]
idx_roll = model.jnt_qposadr[roll]
idx_wrist_pitch = model.jnt_qposadr[wrist_pitch]
idx_wrist_yaw = model.jnt_qposadr[wrist_yaw]
idx_jaw = model.jnt_qposadr[jaw]

# Modelo Cinemático Direto
def kinematic_model(q_roll, q_pitch, q_yaw, pos_x, pos_y, pos_z):

    def dh_matrix(a, alpha, d, theta):
        ct = np.cos(theta)
        st = np.sin(theta)

        ca = np.cos(alpha)
        sa = np.sin(alpha)

        return np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0,       sa,       ca,      d],
            [0,        0,        0,      1]
        ], dtype=float)

    def homogeneous_matrix(R, p):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = p

        return T

    R_A = np.array([
        [0, -1,  0],
        [-1, 0,  0],
        [0,  0, -1]
    ], dtype=float)

    R_A = np.array([
        [0, -1,  0],
        [-1, 0,  0],
        [0,  0, -1]
    ], dtype=float)

    p_B0 = np.array([
        -pos_y,
        0.025 - pos_x,
        0.0156 - pos_z
    ])

    T_B0 = homogeneous_matrix(R_A, p_B0)

    A1 = dh_matrix(a=0.0, alpha=-np.pi / 2, d=0.0, theta=q_roll)
    A2 = dh_matrix(a=0.0091, alpha=-np.pi / 2, d=0.0, theta=q_pitch - np.pi / 2)
    A3 = dh_matrix(a=0.0, alpha=0.0, d=0.0, theta=q_yaw - np.pi / 2)

    T_B3 = T_B0 @ A1 @ A2 @ A3

    p_virtual = np.array([5e-7, 0.009652, 0.0])

    T_3E = np.eye(4)
    T_3E[:3, 3] = p_virtual

    T_BE = T_B3 @ T_3E

    return print(T_BE[:3, 3].copy())

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():

        # Fixando a posição
        data.qpos[idx_x] = 0
        data.qpos[idx_y] = 0
        data.qpos[idx_z] = 0
        
        q_roll = np.deg2rad(0)
        q_pitch = np.deg2rad(0)
        q_yaw = np.deg2rad(0)
        q_jaw = np.deg2rad(0)
        
        data.qpos[idx_roll] = q_roll
        data.qpos[idx_wrist_pitch] = q_pitch
        data.qpos[idx_wrist_yaw] = q_yaw
        data.qpos[idx_jaw] = q_jaw

        kinematic_model(q_roll, q_pitch, q_yaw, pos_x=0 , pos_y=0, pos_z=0)
        
        # Posição obtida pelo simulador
        tip_id = mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_SITE, "gripper_tip")
        position_mujoco = data.site_xpos[tip_id].copy()
        print(position_mujoco)
        
        mujoco.mj_step(model, data)
        viewer.sync()

        time.sleep(0.01)