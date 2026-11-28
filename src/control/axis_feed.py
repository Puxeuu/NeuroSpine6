# Avanç de la broca al llarg de l'eix del cargol. Només passa a la
# pantalla del robot (workspaces/robot.py) quan l'eix està bloquejat, i el moviment és
# sempre endavant o endarrere per aquesta recta.

import numpy as np


class AxisFeed:

    # Tres paràmetres: gain és quant es mou la broca per cada unitat de moviment del
    # mando, alpha és el pes del filtre que suavitza el senyal, i max_speed_m_s és la
    # velocitat màxima de la broca.
    def __init__(self, gain=0.2, alpha=0.25, max_speed_m_s=0.001):
        self.gain = float(gain)
        self.alpha = float(alpha)
        self.max_speed_m_s = float(max_speed_m_s)
        self.active = False
        self._zero = None
        self._s0 = 0.0
        self._filt = 0.0
        self._cmd = 0.0

    # Quan s'activa, es guarda la lectura actual del mando com a zero i la profunditat
    # actual com a punt de partida. Així no hi ha cap salt en connectar-lo.
    def start(self, mando_vec_m, depth_now_m):
        self._zero = np.asarray(mando_vec_m, dtype=float).copy()
        self._s0 = float(depth_now_m)
        self._filt = 0.0
        self._cmd = float(depth_now_m)
        self.active = True

    def stop(self):
        self.active = False
        self._zero = None

    # Es crida cada 10 ms. Converteix el moviment del mando en la profunditat a la qual ha
    # d'anar la broca, i la retorna. Profunditat vol dir distància recorreguda per l'eix
    # del cargol. A l'aplicació, gain val 0,5, alpha 0,5, la velocitat màxima 3 mm/s i
    # max_lead_m 1 mm.
    # La mà demana una profunditat, però la broca hi va a poc a poc: es projecta el
    # mando sobre l'eix, es multiplica pel guany, es filtra el tremolor i, a cada cicle,
    # la broca només avança el que permet la velocitat màxima.
    # Exemple: amb el mando 10 mm endavant, la mà demana 5 mm (10 x 0,5) al cap de 0,1 s,
    # però la broca avança 0,03 mm per cicle (3 mm/s x 0,01 s) i hi arriba a 1,67 s.
    def step(self, mando_vec_m, axis_unit, dt, s_min, s_max, s_actual=None, max_lead_m=None):
        if (
            not self.active or self._zero is None
        ):  # Si l'avanç no està activat, no fa res i deixa l'última ordre.
            return self._cmd
        delta = (
            np.asarray(mando_vec_m, dtype=float) - self._zero
        )  # Quant s'ha mogut el mando des que s'ha activat (un vector 3D).
        raw = self.gain * float(
            np.dot(delta, np.asarray(axis_unit, dtype=float))
        )  # Producte escalar amb l'eix: es queda només amb el moviment en la direcció de l'eix
        self._filt = self.alpha * raw + (1.0 - self.alpha) * self._filt  # Filtre exponencial
        goal = float(np.clip(self._s0 + self._filt, s_min, s_max))  # Profunditat objectiu
        max_step = self.max_speed_m_s * max(float(dt), 0.0)  # Velocitat màxima per temps.
        step = float(
            np.clip(goal - self._cmd, -max_step, max_step)
        )  # El que falta per arribar a l'objectiu
        self._cmd = float(
            np.clip(self._cmd + step, s_min, s_max)
        )  # Nova profunditat: s'avança aquest pas i es torna a comprovar que no passa dels límits.
        if s_actual is not None and max_lead_m is not None:
            self._cmd = float(
                np.clip(self._cmd, s_actual - max_lead_m, s_actual + max_lead_m)
            )  # L'ordre no pot anar més lluny que max_lead_m per davant ni per darrere (seguretat)
        return self._cmd
