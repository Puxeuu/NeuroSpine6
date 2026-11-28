# Resolució de la cinemàtica inversa amb mínims quadrats amortits (DLS, de Damped Least
# Squares).

import numpy as np


# Donada la velocitat desitjada de la punta v, calcula la velocitat de cada articulació:
# q_punt = Jt (J Jt + lambda^2 I)^-1 v. El terme lambda^2 I és l'amortiment.
# EL PREU ÉS LA PRECISIÓ: quan λ és gran el robot va més lent i s'allunya una mica del punt demanat, però no s'esvera.
def dls(J, v, damping):
    I = np.eye(J.shape[0])
    JJt = J @ J.T
    inv = np.linalg.inv(JJt + (damping**2) * I)
    q_dot = J.T @ inv @ v
    return q_dot
