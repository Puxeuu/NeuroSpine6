# Cinemàtica directa: a partir dels angles de les articulacions calcula on queda cada
# peça del robot. El robot es llegeix del fitxer URDF (veure src/model/urdf_loader.py),
# que és una llista de peces unides per articulacions.

import numpy as np
from src.math.transforms import Rx, Ry, Rz, rpy_to_R, make_T, axis_angle_to_R


# Moviment que fa una articulació sola. Una articulació fixa no es mou. Una de revolució
# gira q radians al voltant del seu eix; si l'eix és X, Y o Z es fa servir la rotació
# directa, i si no, es fa amb la fórmula general d'eix i angle. Una de prismàtica es
# desplaça q al llarg del seu eix.
def joint_transform(joint, q):

    if joint.type == "fixed":
        return np.eye(4)

    if joint.type == "revolute":
        ax = joint.axis

        if ax == (1.0, 0.0, 0.0):
            R = Rx(q)
        elif ax == (0.0, 1.0, 0.0):
            R = Ry(q)
        elif ax == (0.0, 0.0, 1.0):
            R = Rz(q)

        else:
            R = axis_angle_to_R(np.array(ax, dtype=float) / np.linalg.norm(ax), q)

        return make_T(R, [0.0, 0.0, 0.0])

    if joint.type == "prismatic":
        ax = joint.axis
        translation = [ax[0] * q, ax[1] * q, ax[2] * q]
        return make_T(np.eye(3), translation)

    raise ValueError(f"Tipus de joint no vàlid: {joint.type}")


# Recorre les articulacions en ordre. Per cada una, la posició de la peça filla és la de
# la peça pare, multiplicada per com està muntada l'articulació (xyz i rpy del URDF) i
# pel moviment actual.
def forward_kinematics(robot, q):

    poses = {}
    poses["world"] = np.eye(4)

    for link_name in robot.links.keys():
        if link_name not in poses:
            has_parent = any(j.child == link_name for j in robot.joints.values())
            if not has_parent:
                poses[link_name] = np.eye(4)

    i = 0
    for joint in robot.joints.values():

        if joint.type == "fixed":
            qj = 0.0
        else:
            qj = q[i]
            i += 1

        R_mount = rpy_to_R(joint.rpy)  # Peça anterior.
        T_mount = make_T(
            R_mount, joint.xyz
        )  # L'articulació del robot (xyz i rpy de l'URDF). Això és fix.
        T_move = joint_transform(joint, qj)  # És el que fa ara l'articulació (depèn de l'angle q).

        T_parent = poses[joint.parent]
        T_child = T_parent @ T_mount @ T_move

        poses[joint.child] = T_child

    return poses
