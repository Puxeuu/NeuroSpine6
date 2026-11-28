# Càlcul del parell que ha de fer cada motor només per aguantar el pes del braç en una
# postura donada (compensació de gravetat). El fa servir el mode hand-guide. No és una
# dinàmica completa: només es calcula el parell estàtic, com si el braç estigués aturat.

import numpy as np
from src.kinematics.forward import forward_kinematics
from src.math.transforms import rpy_to_R, make_T


# Primer es calcula amb la cinemàtica directa on és cada peça al món. Després, per cada
# articulació, es sumen els parells que fan sobre ella totes les peces que pengen d'ella:
# per cada peça, es pren el vector des de l'articulació fins al seu centre de massa, es
# fa el producte vectorial amb la força de la gravetat (massa per g) i es projecta sobre
# l'eix de l'articulació. El resultat es posa amb signe canviat perquè és el parell que
# el motor ha de fer per compensar-ho. La massa i el centre de massa venen de params, i
# la posició de les peces, de robot.
def gravity_torques(robot, q, params):
    q = np.asarray(q, dtype=float)
    g_world = params.gravity
    poses = forward_kinematics(robot, q)

    tau = np.zeros(6)
    descendants = _get_descendants(robot)

    q_idx = 0  # Compta només les articulacions que es mouen (J1 a J6).
    for joint in robot.joints.values():
        if joint.type == "fixed":  # Les fixes no tenen motor: se salten.
            continue

        T_parent = poses[joint.parent]  # On és el pare al món.
        R_mount = rpy_to_R(joint.rpy)  # Com està girada l'articulació respecte del pare.
        # Punt: es multipliquen dues matrius 4x4 (pare al món i muntatge respecte del pare),
        # i [:3, 3] és la posició. Surt R_pare * xyz + p_pare.
        origin_joint_world = (T_parent @ make_T(R_mount, joint.xyz))[:3, 3]
        # Eix: només rotacions 3x3, de dreta a esquerra (muntatge i després pare). Sense
        # posicions, perquè una direcció no té lloc. L'angle del motor no hi intervé.
        axis_world = T_parent[:3, :3] @ R_mount @ np.array(joint.axis)

        tau_joint = 0.0  # Parell total de la gravetat sobre aquesta articulació.
        for link_name in descendants[joint.name]:  # Totes les peces que pengen d'ella.
            if link_name not in params.links:
                continue

            # Centre de massa de la peça, passat de coordenades de la peça al món.
            link_params = params.links[link_name]
            com = link_params.com
            com_h = np.array([com[0], com[1], com[2], 1.0])
            com_world = (poses[link_name] @ com_h)[:3]
            F_gravity = link_params.mass * g_world  # Pes de la peça (massa per g).
            # Braç de palanca: vector de l'articulació al centre de massa.
            r = com_world - origin_joint_world
            # Parell = r x F. Només compta la part que fa girar al voltant de l'eix.
            tau_joint += np.dot(np.cross(r, F_gravity), axis_world)

        tau[q_idx] = -tau_joint  # Signe canviat: és el que ha de fer el motor per aguantar-ho.
        q_idx += 1

    return tau


# Per a cada articulació, llista totes les peces que hi ha darrere seu (la filla i tot
# el que hi penja).
def _get_descendants(robot):
    children = {}
    for joint in robot.joints.values():
        children.setdefault(joint.parent, []).append(joint.child)

    result = {}
    for joint in robot.joints.values():
        descendants = []
        stack = [joint.child]
        while stack:
            current = stack.pop()
            descendants.append(current)
            for c in children.get(current, []):
                stack.append(c)
        result[joint.name] = descendants

    return result
