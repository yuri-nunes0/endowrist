import mujoco
import mujoco.viewer
import numpy as np
import time

model = mujoco.MjModel.from_xml_path("mjmodel.xml")
data = mujoco.MjData(model)
data_dyn = mujoco.MjData(model)

# Handles
joint_names = ["roll", "wrist_pitch", "wrist_yaw", "jaw", "pos_x", "pos_y", "pos_z"]
actuator_names = ["roll_vel", "wrist_pitch_vel", "wrist_yaw_vel", "jaw_vel"]

qpos_adr = {}
dof_adr = {}
actuator_ids = {}

for name in joint_names:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    qpos_adr[name] = model.jnt_qposadr[jid]
    dof_adr[name] = model.jnt_dofadr[jid]

for name in actuator_names:
    aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
    actuator_ids[name] = aid

jaw1_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "jaw_1")
jaw2_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "jaw_2")

jaw1_qpos = model.jnt_qposadr[jaw1_id]
jaw2_qpos = model.jnt_qposadr[jaw2_id]

jaw1_dof = model.jnt_dofadr[jaw1_id]
jaw2_dof = model.jnt_dofadr[jaw2_id]

# Matriz S
S = np.zeros((model.nv, len(joint_names)))

for i, name in enumerate(joint_names):
    S[dof_adr[name], i] = 1.0

S[jaw1_dof, 3] = 0.5
S[jaw2_dof, 3] = -0.5

# Modelo Dinâmico Direto
def dynamic_model(q, q_dot, q_ddot):

    data_dyn.qpos[:] = model.qpos0

    for i, name in enumerate(joint_names):
        data_dyn.qpos[qpos_adr[name]] = q[i]

    # Posições das garras dependentes
    data_dyn.qpos[jaw1_qpos] = 0.5 * q[3]
    data_dyn.qpos[jaw2_qpos] = -0.5 * q[3]

    data_dyn.qvel[:] = S @ q_dot

    mujoco.mj_forward(model, data_dyn)

    M_full = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data_dyn, M_full)

    M = S.T @ M_full @ S

    bias = S.T @ data_dyn.qfrc_bias
    passive = S.T @ data_dyn.qfrc_passive

    tau = M @ q_ddot + bias - passive

    return tau[:4]


# Configuração inicial
mujoco.mj_resetData(model, data)

for name in joint_names[4:]:
    data.qpos[qpos_adr[name]] = 0.0

data.qvel[:] = 0.0
data.ctrl[:] = 0.0

mujoco.mj_forward(model, data)

# Velocidades desejadas
v_roll = 0.1
v_pitch = 0.1
v_yaw = 0.1
v_jaw = 0.5

last_print = 0.0

with mujoco.viewer.launch_passive(model, data) as viewer:

    while viewer.is_running():

        with viewer.lock():

            for _ in range(10):

                # Fixação das juntas prismáticas
                for name in joint_names[4:]:
                    data.qpos[qpos_adr[name]] = 0.0
                    data.qvel[dof_adr[name]] = 0.0

                # Comandos de velocidade
                data.ctrl[:] = 0.0

                data.ctrl[actuator_ids["roll_vel"]] = v_roll
                data.ctrl[actuator_ids["wrist_pitch_vel"]] = v_pitch
                data.ctrl[actuator_ids["wrist_yaw_vel"]] = v_yaw
                data.ctrl[actuator_ids["jaw_vel"]] = v_jaw

                # Simulação
                mujoco.mj_step(model, data)

            # Manter prismáticas fixas após a simulação
            for name in joint_names[4:]:
                data.qpos[qpos_adr[name]] = 0.0
                data.qvel[dof_adr[name]] = 0.0

            mujoco.mj_forward(model, data)

            # Estado das juntas independentes
            q = np.array([
                data.qpos[qpos_adr[name]]
                for name in joint_names
            ])

            q_dot = np.array([
                data.qvel[dof_adr[name]]
                for name in joint_names
            ])

            q_ddot = np.array([
                data.qacc[dof_adr[name]]
                for name in joint_names
            ])

            # Aceleração das prismáticas fixas
            q_ddot[4:] = 0.0

            # Calcular torques
            tau = dynamic_model(q, q_dot, q_ddot)

            # Exibir somente os torques
            if data.time - last_print >= 0.1:

                print(
                    f"Roll: {tau[0]:.5f} Nm | "
                    f"Pitch: {tau[1]:.5f} Nm | "
                    f"Yaw: {tau[2]:.5f} Nm | "
                    f"Jaw: {tau[3]:.5f} Nm"
                )

                last_print = data.time

        viewer.sync()
        time.sleep(0.01)