# Conversió entre l'angle de l'articulació (radians) i el valor de l'encoder del motor
# (compts). Els motors parlen en compts enters, la resta del programa en radians.

import numpy as np

TWO_PI = 2 * np.pi


# De l'angle de cada articulació als compts que s'envien al motor. Fórmula: voltes =
# (angle / 2pi) per la direcció; compts = voltes per compts_per_volta més el desplaçament
# de zero. Aquest càlcul no fa servir gear_ratio, només els compts per volta de cada
# articulació.
def q_to_motor_counts(q_rad, config):
    return np.array(
        [
            int((q / TWO_PI) * j.direction * j.encoder_counts_per_rev + j.zero_offset_counts)
            for q, j in zip(q_rad, config.joints)
        ],
        dtype=np.int64,
    )


# El camí invers, per llegir on és el robot real.
def motor_counts_to_q(counts, config):
    return np.array(
        [
            ((c - j.zero_offset_counts) / j.encoder_counts_per_rev / j.direction) * TWO_PI
            for c, j in zip(counts, config.joints)
        ],
        dtype=np.float64,
    )
