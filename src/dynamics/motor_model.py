# Converteix parells (N·m) en corrents de motor (mA), amb la constant de parell Kt de
# cada motor.

import numpy as np


# Per a cada articulació, I_grav és el corrent que equilibra la gravetat (parell dividit
# per Kt). La fricció s'hi suma o s'hi resta segons el sentit del parell: I_up és el
# corrent per al cas en què el braç tendeix a pujar, i I_down per al cas en què tendeix
# a baixar. Retorna els tres perquè el mode hand-guide triï quin aplica. Es treballa en
# amperes i es retorna en mil·liamperes.
def torques_to_currents_handguide(tau, params):

    tau = np.asarray(tau, dtype=float)
    n = 6
    joint_names = ["j1", "j2", "j3", "j4", "j5", "j6"]

    I_grav = np.zeros(n)
    I_up = np.zeros(n)
    I_down = np.zeros(n)

    for i, joint_name in enumerate(joint_names):
        motor = params.motors[joint_name]

        Kt = motor.kt
        I_grav_A = tau[i] / Kt

        fric_Nm = params.friction.get(joint_name, 0.0)
        I_fric_A = fric_Nm / Kt

        sign_tau = np.sign(tau[i]) if tau[i] != 0 else 0.0
        I_grav[i] = I_grav_A * 1000.0
        I_up[i] = (I_grav_A + sign_tau * I_fric_A) * 1000.0
        I_down[i] = (I_grav_A - sign_tau * I_fric_A) * 1000.0

    return {"I_grav": I_grav, "I_up": I_up, "I_down": I_down}
