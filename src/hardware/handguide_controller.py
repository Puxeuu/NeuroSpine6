# Mode hand-guide: es poden moure els braços amb la mà perquè els motors compensen el
# pes del braç. Els motors es posen en mode corrent (no en posició). Cada pas del bucle
# (el crida la pantalla del robot, de l'ordre de 50 cops per segon) fa això: llegeix les
# posicions, calcula amb gravity_torques el corrent que equilibra la gravetat en aquesta
# postura i, si es detecta que l'usuari mou una articulació, hi afegeix un petit corrent
# d'ajuda en el sentit del moviment per vèncer la fricció. Si alguna cosa falla (dades
# incompletes, límit assolit, error de càlcul), s'envia corrent 0 a tots els motors.

import time
from collections import namedtuple

import numpy as np

from src.hardware.sitodrive import Mode, encode_mode_selection, encode_current
from src.hardware.motor_converter import motor_counts_to_q
from src.dynamics.newton_euler import gravity_torques
from src.dynamics.motor_model import torques_to_currents_handguide

# Corrent màxim que es pot ordenar a un motor (mA).
MAX_CURRENT_ABS = 1500

# Canvi màxim de corrent entre dos passos (mA, a 50 passos per segon): evita estirades.
SLEW_MA = 40

# Fracció de la fricció calibrada que es compensa (amb 1 el braç no tindria cap resistència
# i s'escaparia).
FRIC_COMP = 0.4

# Paràmetres de cada articulació, de J1 a J6. q_min_deg i q_max_deg són els límits en
# graus. v_low i v_high són les velocitats entre les quals l'ajuda creix de zero a màxim,
# i v_alpha és el pes del filtre de la velocitat (més baix vol dir que reacciona més
# tard i més suau). i_push_up i i_push_dn són el corrent d'ajuda segons si el moviment
# va contra la gravetat o a favor. k_damp és el fre: mA per cada unitat de velocitat, fins
# a v_high perquè no creixi sense límit, en sentit contrari al moviment. Valors triats
# provant el robot (2026-11-06).
JointCfg = namedtuple(
    "JointCfg", "q_min_deg q_max_deg v_low v_high v_alpha i_push_up i_push_dn k_damp"
)
JOINT_CONFIGS = [
    JointCfg(-170.0, 170.0, 0.5, 8.0, 0.3, 150, 150, 2.0),
    JointCfg(-90.0, 90.0, 0.5, 4.0, 0.3, 60, 30, 3.0),
    JointCfg(-130.0, 130.0, 2.0, 18.0, 0.3, 10, 50, 4.0),
    JointCfg(-170.0, 170.0, 0.3, 5.0, 0.5, 250, 250, 1.5),
    JointCfg(-130.0, 130.0, 0.15, 2.5, 0.5, 500, 500, 1.5),
    JointCfg(-180.0, 180.0, 1.0, 10.0, 0.3, 180, 180, 8.0),
]


# Funcions petites per enviar paquets en cru: un corrent, un canvi de mode, o corrent
# zero a tots.
def _send_current_to_motor(bus, motor_id, current_mA):
    bus.send_packet(encode_current(motor_id, int(current_mA)))


def _send_mode_to_motor(bus, motor_id, mode):
    bus.send_packet(encode_mode_selection(motor_id, mode, 10, 10, 10))


def _send_zero_current_to_all(bus, motor_ids):
    for mid in motor_ids:
        try:
            _send_current_to_motor(bus, mid, 0)
        except Exception as e:
            print(f"[handguide] error current=0 motor {mid}: {e}")


# Rep el controlador dels motors, els paràmetres dinàmics i el robot, i tres funcions
# opcionals que avisen de la posició nova, d'un límit assolit o d'un error. Per cada
# articulació calcula el corrent equivalent a la fricció (fricció dividida per Kt).
class HandGuideController:

    def __init__(
        self,
        motor_controller,
        dyn_params,
        robot,
        on_q_updated=None,
        on_limit_hit=None,
        on_error=None,
    ):
        self.mc = motor_controller
        self.dyn_params = dyn_params
        self.robot = robot
        self.on_q_updated = on_q_updated
        self.on_limit_hit = on_limit_hit
        self.on_error = on_error

        self.cfg = motor_controller.config
        self.bus = motor_controller.bus
        self.target_mids = list(self.cfg.motor_ids)

        self._fric_mA = [
            dyn_params.friction.get(f"j{j + 1}", 0.0)
            / dyn_params.motors[f"j{j + 1}"].kt
            * 1000.0
            * FRIC_COMP
            for j in range(6)
        ]

        self._v_filt = [0.0] * 6
        self._i_last = [0] * 6
        self._first_iter = True
        self._active = False

    # Corrent zero a tots els motors, i el limitador de canvi de corrent torna a zero.
    def _zero_all(self):
        self._i_last = [0] * 6
        _send_zero_current_to_all(self.bus, self.target_mids)

    # Prepara els motors: llegeix la posició inicial, envia RESET a tot, espera, posa
    # els motors en mode corrent amb corrent zero i espera que arribin les respostes.
    # Les pauses curtes són perquè els motors només canvien de mode des de RESET i
    # necessiten una estona entre ordres.
    def start(self):
        if self._active:
            return

        self.bus = self.mc.bus
        if self.bus is None:
            if self.on_error:
                self.on_error("motor_controller sense bus")
            return

        try:
            self.mc.read_q()
        except Exception as e:
            if self.on_error:
                self.on_error(f"error llegint q inicial: {e}")
            return

        try:
            self.bus.reset_all()
            print("[handguide] bus.reset_all() enviat")
            time.sleep(0.2)
        except Exception as e:
            print(f"[handguide] error reset_all: {e}")

        print(f"[handguide] RESET individual dels motors {self.target_mids}")
        for mid in self.target_mids:
            _send_mode_to_motor(self.bus, mid, Mode.RESET)
            time.sleep(0.05)
        time.sleep(0.15)

        print(f"[handguide] posant motors {self.target_mids} en CURRENT_MODE")
        for mid in self.target_mids:
            _send_mode_to_motor(self.bus, mid, Mode.CURRENT_MODE)
            time.sleep(0.05)
        time.sleep(0.2)

        self._zero_all()
        time.sleep(0.05)

        for _ in range(20):
            status = self.bus.poll_feedback()
            if all(m in status for m in self.target_mids):
                break
            time.sleep(0.05)

        self._v_filt = [0.0] * 6
        self._i_last = [0] * 6
        self._first_iter = True
        self._active = True
        print("[handguide] controller iniciat (J1-J6 en CURRENT_MODE)")

    # Corrent zero i RESET a tots els motors: queden lliures.
    def stop(self):
        if not self._active:
            return

        self._zero_all()
        time.sleep(0.05)

        for mid in self.target_mids:
            try:
                _send_mode_to_motor(self.bus, mid, Mode.RESET)
                time.sleep(0.02)
            except Exception as e:
                print(f"[handguide] error RESET motor {mid}: {e}")

        time.sleep(0.1)

        self._active = False
        print("[handguide] controller aturat (motors en RESET)")

    def is_active(self):
        return self._active

    # Un pas del bucle. Primer comprova que hi ha respostes de tots els motors; si no,
    # corrent zero. Després llegeix posicions, avisa la finestra, comprova els límits en
    # graus, i calcula el corrent de gravetat. Per cada articulació filtra la velocitat
    # amb una mitjana exponencial, calcula quant d'ajuda cal (zero per sota de v_low,
    # màxim per sobre de v_high, lineal entremig), tria el corrent d'ajuda segons si el
    # moviment va contra la gravetat, ho suma al corrent de gravetat, el limita a
    # MAX_CURRENT_ABS i l'envia al motor.
    def step(self):
        if not self._active:
            return

        st = self.bus.poll_feedback()

        if not all(m in st for m in self.target_mids):
            self._zero_all()
            return

        q_counts = np.array([st[m].actuator_position for m in self.cfg.motor_ids], dtype=np.int64)
        q_rad = motor_counts_to_q(q_counts, self.cfg)
        q_deg = np.degrees(q_rad)

        if self.on_q_updated:
            try:
                self.on_q_updated(q_rad)
            except Exception as e:
                print(f"[handguide] callback on_q_updated: {e}")

        for j, cfg_j in enumerate(JOINT_CONFIGS):
            if q_deg[j] <= cfg_j.q_min_deg or q_deg[j] >= cfg_j.q_max_deg:
                print(f"[handguide] fora de límit a j{j+1}: {q_deg[j]:.2f}°")
                self._zero_all()
                if self.on_limit_hit:
                    self.on_limit_hit(j)
                return

        try:
            tau = gravity_torques(self.robot, q_rad, self.dyn_params)
            I_grav_all = torques_to_currents_handguide(tau, self.dyn_params)["I_grav"]
        except Exception as e:
            print(f"[handguide] error gravetat: {e}")
            self._zero_all()
            if self.on_error:
                self.on_error(f"gravetat: {e}")
            return

        # QUÈ PASSA QUAN LA MÀ MOU EL BRAÇ (es repeteix unes 50 vegades per segon i per cada
        # articulació):
        #   1. El motor ja aguanta el pes del braç (I_grav): quiet, no cau.
        #   2. La mà empeny i l'articulació es mou una mica: el motor diu a quina velocitat.
        #   3. El programa veu aquesta velocitat i empeny en el MATEIX sentit (I_assist),
        #      per treure la fricció del reductor. La mà ho nota més lleuger.
        #   4. La mà para: la velocitat torna a zero, l'ajuda desapareix i el braç es queda.
        # Exemple a J2, pujant: velocitat 2 -> uns 100 mA d'ajuda; velocitat 4 o més -> 254 mA.
        for j, cfg_j in enumerate(JOINT_CONFIGS):
            mid = self.cfg.motor_ids[j]
            # No hi ha sensor de força ni de deformació: només la velocitat que diu el motor.
            vel = st[mid].velocity

            # Filtre: barreja la lectura nova amb l'anterior perquè el soroll no faci estirades.
            if self._first_iter:
                self._v_filt[j] = float(vel)
            else:
                a = cfg_j.v_alpha
                self._v_filt[j] = a * vel + (1.0 - a) * self._v_filt[j]

            # Quanta ajuda, de 0 a 1: res per sota de v_low (soroll), tota per sobre de v_high.
            abs_v = abs(self._v_filt[j])
            alpha = min(1.0, max(0.0, (abs_v - cfg_j.v_low) / (cfg_j.v_high - cfg_j.v_low)))
            alpha = alpha * alpha * (3.0 - 2.0 * alpha)  # La mateixa rampa, amb inici i final suaus.

            I_grav = float(I_grav_all[j])  # Corrent que aguanta el pes en aquesta postura.

            I_assist = 0.0
            if alpha > 0.0:
                sign_v = np.sign(self._v_filt[j])  # Cap on es mou: +1 o -1.
                # A J1 (base) la gravetat no hi juga; a la resta es mira si va contra el pes.
                against_grav = j == 0 or sign_v == np.sign(I_grav)
                I_push = cfg_j.i_push_up if against_grav else cfg_j.i_push_dn
                I_assist = alpha * sign_v * (self._fric_mA[j] + I_push)

            # Fre proporcional a la velocitat, en contra: perquè el braç no s'escapi.
            I_damp = -cfg_j.k_damp * np.clip(self._v_filt[j], -cfg_j.v_high, cfg_j.v_high)
            I_goal = int(I_grav + I_assist + I_damp)  # Total = pes + ajuda - fre.
            I_goal = int(np.clip(I_goal, -MAX_CURRENT_ABS, MAX_CURRENT_ABS))  # Mai més d'1,5 A.
            # No s'hi va de cop: com a molt 40 mA de canvi per pas.
            I_target = self._i_last[j] + int(np.clip(I_goal - self._i_last[j], -SLEW_MA, SLEW_MA))
            self._i_last[j] = I_target
            _send_current_to_motor(self.bus, mid, I_target)

        self._first_iter = False
