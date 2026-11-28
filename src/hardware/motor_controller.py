# Porta d'entrada als motors des de la resta del programa. La resta de codi li parla en
# radians (send_q, read_q) i aquest fitxer ho converteix a compts i ho passa al MotorBus
# (sitodrive.py), que ho envia al Ventuno. També porta el control de l'arrencada lenta i
# la possibilitat d'excloure un motor (la broca, J6) de les ordres de posició.

import time
import numpy as np
from typing import Optional
from src.hardware.sitodrive import MotorBus, Mode, encode_position, encode_mode_selection
from src.hardware.motor_config import MotorConfig
from src.hardware.motor_converter import q_to_motor_counts, motor_counts_to_q

# Paràmetres de l'arrencada lenta: velocitat en graus per segon, temps màxim en segons i
# tolerància en graus per considerar que s'ha arribat.
SLOW_START_DEG_S = 20.0
SLOW_START_MAX_S = 12.0
SLOW_START_TOL_DEG = 1.0


class MotorController:

    def __init__(self, config: MotorConfig, port: Optional[str] = None):
        self.config = config
        self.port = port
        self.bus: Optional[MotorBus] = None
        self._connected = False
        self._mode: Optional[Mode] = None

        self._auto_exclude_motor_ids: list = []
        self._slow_t0: Optional[float] = None
        self._slow_until: Optional[float] = None

    # Crea el MotorBus amb els identificadors dels motors, el port i la velocitat.
    # Encara no es posa cap motor en un mode: això ho fa enable_position_control.
    def connect(self) -> None:
        if self._connected:
            return
        self.bus = MotorBus(
            motor_ids=self.config.motor_ids, port=self.port, baudrate=self.config.baudrate
        )
        self._connected = True

    # Tanca el bus (i el subprocés que parla amb el Ventuno) i oblida el mode.
    def disconnect(self) -> None:
        if not self._connected:
            return
        if self.bus is not None:
            self.bus.close()
        self.bus = None
        self._connected = False
        self._mode = None

    @property
    def is_connected(self) -> bool:
        return self._connected

    # Posa els motors en mode posició. Si hi ha motors exclosos (la broca mentre
    # treballa), no els toca i només envia l'ordre als altres.
    def enable_position_control(self) -> None:
        self._require_connected()
        exclude = self._auto_exclude_motor_ids
        if not exclude:
            self.bus.select_mode(Mode.POSITION_MODE)
        else:
            for joint in self.config.joints:
                if joint.motor_id in exclude:
                    continue
                self.bus.send_packet(
                    encode_mode_selection(joint.motor_id, Mode.POSITION_MODE, 10, 10, 0)
                )
        self._mode = Mode.POSITION_MODE

    # Posa el mode posició sense salts: abans i després del canvi de mode envia la
    # posició actual com a objectiu, perquè els motors recorden l'últim objectiu i, si
    # no, anirien cap a una posició vella.
    def enable_position_control_at(self, q_rad: np.ndarray) -> None:
        self._require_connected()
        self._mode = Mode.POSITION_MODE
        try:
            self.send_q(q_rad)
        except Exception:
            pass
        self.enable_position_control()
        for _ in range(3):
            self.send_q(q_rad)

    # Envia RESET a tots els motors: queden lliures, sense força.
    def reset_all(self) -> None:
        self._require_connected()
        self.bus.reset_all()

    # Funció que mou el robot real. Converteix els angles a compts i envia una ordre de
    # posició a cada motor amb el corrent màxim i la velocitat indicats; si no se'n
    # donen, usa els de la configuració, o els de l'arrencada lenta si està activa.
    # Sense motors exclosos s'envia tot de cop pel bus; amb motors exclosos es munta i
    # s'envia un paquet per cada motor, saltant-se els exclosos.
    def send_q(
        self,
        q_rad: np.ndarray,
        current_mA: Optional[np.ndarray] = None,
        velocity_counts: Optional[np.ndarray] = None,
    ) -> None:
        self._require_connected()
        if self._mode is None:
            raise RuntimeError("Cal cridar enable_position_control() abans")

        counts = q_to_motor_counts(q_rad, self.config)
        if current_mA is None:
            current_mA = np.array([j.default_current_mA for j in self.config.joints])
        if velocity_counts is None:
            velocity_counts = self._slow_velocity(q_rad)
        if velocity_counts is None:
            velocity_counts = np.array([j.default_velocity_counts for j in self.config.joints])

        exclude = self._auto_exclude_motor_ids
        if not exclude:
            if self._mode == Mode.POSITION_MODE:
                self.bus.write_positions_pure(current_mA, velocity_counts, counts)
            elif self._mode == Mode.PROFILE_POSITION_MODE:
                self.bus.write_positions(current_mA, velocity_counts, counts)
            else:
                raise RuntimeError(f"Mode no suportat per send_q: {self._mode}")
            return

        for i, joint in enumerate(self.config.joints):
            if joint.motor_id in exclude:
                continue
            if self._mode not in (Mode.POSITION_MODE, Mode.PROFILE_POSITION_MODE):
                raise RuntimeError(f"Mode no suportat per send_q: {self._mode}")
            self.bus.send_packet(
                encode_position(
                    joint.motor_id,
                    int(current_mA[i]),
                    int(velocity_counts[i]),
                    int(counts[i]),
                    self._mode,
                )
            )

    # Llegeix l'última posició que ha dit cada motor i la converteix en angles.
    def read_q(self) -> np.ndarray:
        self._require_connected()
        status = self.bus.poll_feedback()

        counts = np.zeros(6, dtype=np.int64)
        for i, j in enumerate(self.config.joints):
            s = status.get(j.motor_id)
            if s is not None:
                counts[i] = s.actuator_position

        return motor_counts_to_q(counts, self.config)

    # Activa la velocitat lenta durant un màxim de max_s segons. Serveix perquè el
    # primer moviment, en connectar, no sigui brusc.
    def start_slow(self, max_s: float = SLOW_START_MAX_S) -> None:
        self._slow_t0 = time.monotonic()
        self._slow_until = self._slow_t0 + max_s

    # Mentre l'arrencada lenta és activa retorna la velocitat per a cada motor: els
    # graus per segon de l'articulació passats a voltes per minut (dividint per 6) i
    # multiplicats per la reducció. Quan s'acaba el temps o ja s'ha arribat a la
    # posició, torna a la velocitat normal.
    def _slow_velocity(self, q_rad) -> Optional[np.ndarray]:
        if self._slow_until is None:
            return None
        now = time.monotonic()
        if now >= self._slow_until or self._slow_reached(q_rad):
            self._slow_until = None
            print("[connect] posició assolida: velocitat normal")
            return None
        return np.array(
            [int(round(SLOW_START_DEG_S / 6.0 * j.gear_ratio)) for j in self.config.joints]     # El 6 és per passar de rpm a voltes per minut.
        )

    # Pregunta «ja hem arribat?», per saber si es pot deixar d'anar a poc a poc. last_b2
    # és l'hora de l'últim missatge d'estat de cada motor (0 si no ha contestat mai).
    def _slow_reached(self, q_rad) -> bool:
        daemon = self.bus._daemon
        # Sense daemon, o fa menys de 0,3 s de l'inici: encara no.
        if daemon is None or time.monotonic() - (self._slow_t0 or 0.0) < 0.3:
            return False
        latest = daemon.latest_status()  # Últim estat rebut de cada motor.
        exclude = self._auto_exclude_motor_ids  # Motors que no compten (la broca treballant).
        idx = [i for i, j in enumerate(self.config.joints) if j.motor_id not in exclude]
        # Tots han d'haver contestat després de l'inici, per no fer servir dades velles.
        if not all(
            float(latest.get(self.config.joints[i].motor_id, {}).get("last_b2", 0.0))
            > self._slow_t0 + 0.1
            for i in idx
        ):
            return False
        q_fb = self.read_q()  # Angles reals ara.
        err = np.abs(np.asarray(q_rad, dtype=float) - q_fb)  # Diferència amb l'objectiu.
        return bool(np.all(err[idx] <= np.radians(SLOW_START_TOL_DEG)))  # Tots a menys d'1 grau.

    # Pregunta «on sou ara?»: dona els angles reals només si són frescos (menys de
    # max_age_s). Si algun motor no contesta dins de wait_s, torna None.
    def recent_q(self, max_age_s: float = 0.2, wait_s: float = 0.3) -> Optional[np.ndarray]:
        self._require_connected()  # Error si no hi ha connexió.
        daemon = self.bus._daemon
        if daemon is None:
            return None
        exclude = self._auto_exclude_motor_ids
        mids = [j.motor_id for j in self.config.joints if j.motor_id not in exclude]
        t_end = time.monotonic() + wait_s  # Hora límit.
        while True:  # Es torna a provar fins que hi ha dades o s'acaba el temps.
            now = time.monotonic()
            latest = daemon.latest_status()
            # Tots els motors tenen dades prou recents?
            if all(
                now - float(latest.get(mid, {}).get("last_b2", 0.0)) <= max_age_s for mid in mids
            ):
                return self.read_q()
            if now >= t_end:  # S'ha acabat el temps: no hi ha dades bones.
                return None
            time.sleep(0.02)  # Espera 20 ms i torna-hi.

    # Comprovació comuna: si no hi ha connexió, dona un error.
    def _require_connected(self):
        if not self._connected:
            raise RuntimeError("Motor controller no està connectat")
