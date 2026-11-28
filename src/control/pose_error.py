# Diferència entre la pose desitjada i la pose actual de la punta.

import numpy as np
from src.math.transforms import R_to_axis_angle_vector


# L'error de posició és la resta directa. L'error d'orientació és la rotació que falta
# (objectiu per l'actual transposada) convertida en un vector d'eix per angle. Surten
# sis números, que són la velocitat que demana el DLS.
def pose_error(T_actual, T_target):

    p_actual = T_actual[:3, 3]
    p_target = T_target[:3, 3]
    e_pos = p_target - p_actual

    R_actual = T_actual[:3, :3]
    R_target = T_target[:3, :3]
    R_err = R_target @ R_actual.T

    e_ori = R_to_axis_angle_vector(R_err)
    return np.concatenate([e_pos, e_ori])   # És un vector de 6 elements, 3 de posició i 3 d'orientació.
