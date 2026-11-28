# Mesures per saber quan el robot s'acosta a una postura problemàtica (una
# singularitat), on algunes direccions de moviment es perden.

import numpy as np


# Índex de manipulabilitat de Yoshikawa: un número que diu quant de bé es pot moure la
# punta en aquesta postura. Com més gran, millor; gairebé zero vol dir singularitat.
# Es calcula amb el jacobià, només amb les files de posició (x, y, z) i J1 a J5 (J6 és la
# broca i no mou la punta). Jp @ Jp.T la fa quadrada, i l'arrel del determinant és com el
# «volum» dels moviments possibles de la punta: si en perd una direcció, s'aplana i val 0.
# Exemple real del robot (J1=0, J2=0,3, J3=-1,2, J4=0, J6=0 rad): amb J5=0 val 5,6e-3 i
# amb J5=1 rad val 0,19e-3, unes 30 vegades menys: el braç ja va molt més «tou» cap a una
# direcció.
def yoshikawa_position(J):
    Jp = J[0:3, 0:5]
    return np.sqrt(max(0.0, np.linalg.det(Jp @ Jp.T)))


# Tria l'amortiment del DLS segons aquesta manipulabilitat. Si és prou alta, s'utilitza
# l'amortiment mínim. Si baixa del llindar, l'amortiment creix de manera quadràtica fins
# al màxim, perquè el robot es mogui més a poc a poc i no s'esvera prop de la
# singularitat.
def adaptive_damping(w, lambda_min, lambda_max, w_threshold):
    if w >= w_threshold:  # Manipulabilitat alta: fre mínim, el robot va normal.
        return lambda_min

    ratio = 1.0 - (w / w_threshold)
    return lambda_min + (lambda_max - lambda_min) * (
        ratio**2
    )  # Manipulabilitat baixa: el robot va més lent i suau. És quadràtica
