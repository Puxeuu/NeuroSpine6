# Jacobià: una matriu 6x6 que diu com es mou la punta quan es mou cada articulació una
# mica. Les tres primeres files són velocitat de posició i les tres últimes, velocitat
# de gir. Serveix per resoldre la cinemàtica inversa (veure src/control/dls_solver.py).

import numpy as np
from src.kinematics.forward import forward_kinematics


# Per a rotacions petites, el vector de gir surt directament de la part antisimètrica de
# la matriu.
def rotation_vector_from_R(R):
    return np.array([(R[2, 1] - R[1, 2]) / 2, (R[0, 2] - R[2, 0]) / 2, (R[1, 0] - R[0, 1]) / 2])


# No es calcula amb fórmules, sinó per diferències finites: es mou cada articulació
# epsilon radians, es torna a calcular la posició de la punta i es mira quant ha
# canviat. Cada articulació és una columna. Epsilon ha de ser petit perquè la
# aproximació sigui bona, però no tant que els errors d'arrodoniment dominin.
def compute_jacobian(robot, q, epsilon=1e-6):

    q = np.asarray(q, dtype=float)
    poses_ref = forward_kinematics(robot, q)
    T_ref = poses_ref["tcp_link"]
    p_ref = T_ref[:3, 3]
    R_ref = T_ref[:3, :3]

    J = np.zeros((6, 6))

    for i in range(6):

        q_pert = q.copy()
        q_pert[i] += epsilon

        poses_pert = forward_kinematics(robot, q_pert)
        T_pert = poses_pert["tcp_link"]
        p_pert = T_pert[:3, 3]
        R_pert = T_pert[:3, :3]

        dp = (
            p_pert - p_ref
        ) / epsilon  # Per saber la velocitat fem la derivada (quant ha canviat la posició de la punta (canvi de la sortida)) / epsilon (canvi de l'entrada)))
        J[0:3, i] = dp  # Volitat de posicio, seria com xyz

        R_diff = (
            R_pert @ R_ref.T
        )  # Volem saber quina rotació cal aplicar a la primera per arribar a la segona. Això és R_diff.
        w = rotation_vector_from_R(R_diff) / epsilon
        J[3:6, i] = w  # Velocitat de gir, seria com roll pitch yaw

    return J
