# Funcions per treballar amb rotacions i posicions en 3D. Tot el robot es descriu amb
# matrius 4x4 (orientació + posició). Aquest fitxer només té matemàtica!

import numpy as np


# Les tres rotacions bàsiques al voltant dels eixos X, Y i Z (angle en radians). Les
# altres rotacions es construeixen combinant aquestes.
def Rx(theta):
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(theta):
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(theta):
    c = np.cos(theta)
    s = np.sin(theta)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# Roll, pitch i yaw són tres angles que descriuen una orientació. Aquí es combinen en
# l'ordre Z, Y, X, que és la convenció que fa servir el fitxer URDF del robot.
def rpy_to_R(rpy):
    roll, pitch, yaw = rpy
    return Rz(yaw) @ Ry(pitch) @ Rx(roll)


# Ajunta una rotació 3x3 i una posició en una sola matriu 4x4.
def make_T(R, p):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


# Inversa d'una T. En una matriu de rotació la inversa és la transposada, així que no
# cal invertir res. S'utilitza per passar d'un sistema de coordenades a l'altre, com del robot al TAC.
def inverse_T(T):
    R = T[:3, :3]
    p = T[:3, 3]

    T_inv = np.eye(4)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ p
    return T_inv


# Rotació a partir d'un eix i un angle (fórmula de Rodrigues).
# R = I + sin θ · K + (1 − cos θ) · K²
def axis_angle_to_R(axis, angle):
    axis = np.asarray(axis, dtype=float)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)


# El camí invers: d'una rotació treu l'eix i l'angle. És l'error d'orientació que fa servir pose_error.
# Si l'angle és 0 o π, retorna un vector nul. Això és correcte, perquè en aquests casos no hi ha un únic eix de rotació.
# L'eix k = (kx, ky, kz) té longitud 1, per tant, kx² + ky² + kz² = 1.
#
# K = [  0   -kz   ky ]         K² =  [ -(ky²+kz²)    kx·ky        kx·kz     ]
#     [  kz   0   -kx ]               [  kx·ky       -(kx²+kz²)    ky·kz     ]
#     [ -ky   kx   0  ]               [  kx·kz        ky·kz       -(kx²+ky²) ]
#
# Si kx² + ky² + kz² = 1, la diagonal es pot escriure: −(ky²+kz²) = kx² − 1
#
# K² = [ kx²    kx·ky  kx·kz ]     [1 0 0]
#      [ kx·ky  ky²    ky·kz ]  −  [0 1 0]        Per tant K² = k·kᵀ − I. La seva diagonal és kx², ky², kz², que sumen 1 (traça)
#      [ kx·kz  ky·kz  kz²   ]     [0 0 1]        Per tant traça(K²) = −2
#
# La fórmula de partida és R = I + sinθ·K + (1−cosθ)·K². Cal la transposada de cada terme:
# Iᵀ = I      Kᵀ = −K (es veu a la matriu: l'element (1,2) és −kz i l'(2,1) és kz)        (K²)ᵀ = (Kᵀ)² = (−K)² = K² (és simètrica)
# Així: Rᵀ = I − sinθ·K + (1−cosθ)·K².
#
# Si restem R − Rᵀ. La I i la part de K² es cancel·len, i només queda el terme del sinθ, dues vegades:
# R − Rᵀ = 2 sinθ · K


def R_to_axis_angle_vector(R):
    cos_theta = (np.trace(R) - 1) / 2
    cos_theta = np.clip(cos_theta, -1.0, 1.0)
    theta = np.arccos(cos_theta)

    if theta < 1e-9:
        return np.zeros(3)

    if np.abs(np.pi - theta) < 1e-9:
        return np.zeros(3)

    sin_theta = np.sin(theta)
    kx = (R[2, 1] - R[1, 2]) / (2 * sin_theta)
    ky = (R[0, 2] - R[2, 0]) / (2 * sin_theta)
    kz = (R[1, 0] - R[0, 1]) / (2 * sin_theta)

    return np.array([kx, ky, kz]) * theta
