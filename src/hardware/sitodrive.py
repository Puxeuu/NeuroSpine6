# Protocol dels motors SitoDrive i el bus que hi parla. Té dues parts: (1) la construcció
# dels paquets de 13 bytes que entenen els motors, i (2) el MotorBus, que envia les
# ordres. Quan hi ha motors reals, les ordres no surten d'aquí directament: es passen a un
# subprocés (_daemon.py) que les envia per TCP al Ventuno. Sense maquinari, el MotorBus
# fa de motors simulats: cada motor recorda l'última ordre i hi arriba a l'instant.

import json
import os
import struct
import subprocess
import sys
import threading
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import Dict, Optional, Sequence

# Format del paquet: 13 bytes. Un byte de capçalera (0x88), dos de prefix (0x05 0x06),
# l'identificador del motor, l'ordre i 8 bytes de dades.
HEADER = 0x88
PREFIX = bytes([0x05, 0x06])
PACKET_SIZE = 13


# Codis d'ordre dels motors. Els modes que fa servir el programa són RESET (motor
# lliure), MODE_SELECTION (canviar de mode), CURRENT_MODE (força per corrent: la broca i
# el hand-guide), POSITION_MODE i PROFILE_POSITION_MODE (anar a una posició).
class Mode(IntEnum):
    RESET = 0x00
    MODE_SELECTION = 0x01
    CURRENT_MODE = 0x05
    PROFILE_POSITION_MODE = 0x07
    POSITION_MODE = 0x08


# Tipus de resposta del motor que fa servir el programa: tensió, PWM, corrent i velocitat,
# i posicions.
class FeedbackType(IntEnum):
    VOLT_PWM_CUR_VEL = 0xB1
    POSITIONS = 0xB2


# Últim estat conegut d'un motor.
@dataclass
class MotorStatus:
    motor_id: int = 0
    current_mA: int = 0
    velocity: int = 0
    motor_position: int = 0
    actuator_position: int = 0


# Munta un paquet a partir de l'identificador, l'ordre i les 8 bytes de dades.
def _build_packet(motor_id: int, command: int, data: bytes) -> bytes:
    return bytes([HEADER]) + PREFIX + bytes([motor_id, command]) + data


# Ordre RESET. Les dades són 0x55, que el motor ignora.
def encode_reset(motor_id: int) -> bytes:
    return _build_packet(motor_id, Mode.RESET, b'\x55' * 8)


# Canvia el mode del motor i indica cada quant ha d'enviar els tres tipus de resposta
# (fb_cycle1, 2 i 3).
def encode_mode_selection(
    motor_id: int, mode: Mode, fb_cycle1: int = 10, fb_cycle2: int = 0, fb_cycle3: int = 0
) -> bytes:
    data = bytes([int(mode), fb_cycle1, fb_cycle2, fb_cycle3, 0x55, 0x55, 0x55, 0x55])
    return _build_packet(motor_id, Mode.MODE_SELECTION, data)


# Mode corrent: el corrent en mil·liamperes va en dos bytes amb signe (big-endian).
def encode_current(motor_id: int, current_mA: int) -> bytes:
    return _build_packet(motor_id, Mode.CURRENT_MODE, struct.pack('>h', current_mA) + b'\x55' * 6)


# Ordre de posició: corrent màxim, velocitat i posició objectiu (quatre bytes amb signe).
# Per defecte és en mode posició directa; amb mode PROFILE_POSITION_MODE, en mode perfil.
def encode_position(
    motor_id: int, current_mA: int, velocity: int, position: int, mode: Mode = Mode.POSITION_MODE
) -> bytes:
    return _build_packet(motor_id, mode, struct.pack('>hhi', current_mA, velocity, position))


# Connexió amb el maquinari real. Arrenca el subprocés _daemon.py amb el port (o
# l'adreça TCP) i els identificadors dels motors, i s'hi comunica amb línies de JSON:
# ordres per l'entrada i estat dels motors per la sortida. Dos fils llegeixen la sortida
# i els errors, i deixen l'últim estat a punt de consulta.
class _DaemonBackend:

    READY_TIMEOUT_S = 8.0

    def __init__(self, port: str, baudrate: int, motor_ids: Sequence[int]) -> None:
        self._latest: Dict[int, dict] = {}
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._closed = threading.Event()
        self._error: Optional[str] = None

        src_dir = str(Path(__file__).resolve().parent.parent.parent)
        env = os.environ.copy()
        existing = env.get("PYTHONPATH", "")
        env["PYTHONPATH"] = src_dir + os.pathsep + existing if existing else src_dir
        cmd = [sys.executable, "-u", "-m", "src.hardware._daemon", port, str(baudrate)] + [
            str(m) for m in motor_ids
        ]

        try:
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                encoding="utf-8",
                bufsize=1,
                env=env,
                creationflags=0x08000000 if sys.platform == "win32" else 0,
            )
        except Exception as e:
            raise RuntimeError(f"No s'ha pogut arrencar el daemon: {e}") from e

        threading.Thread(target=self._read_stdout, daemon=True).start()
        threading.Thread(target=self._read_stderr, daemon=True).start()

        if not self._ready.wait(self.READY_TIMEOUT_S):
            self.close()
            if self._error:
                raise RuntimeError(f"Daemon no ready: {self._error}")
            raise RuntimeError("Daemon no ha respost dins del timeout. ")

        if self._error:
            self.close()
            raise RuntimeError(f"Error del daemon: {self._error}")

    # Llegeix les línies de JSON del subprocés: 'ready' (connectat), 'status' (estat
    # dels motors, que es desa), 'error' i 'closed'. Les línies buides o malformades
    # s'ignoren.
    def _read_stdout(self) -> None:
        try:
            for line in self._proc.stdout:
                if self._closed.is_set():
                    break
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue

                ev = msg.get("event")
                if ev == "ready":
                    self._ready.set()
                elif ev == "status":
                    with self._lock:
                        for m in msg.get("motors", []):
                            mid = m.get("id")
                            if mid is not None:
                                self._latest[mid] = m
                elif ev == "error":
                    if self._error is None:
                        self._error = msg.get("msg", "unknown")
                    self._ready.set()
                elif ev == "closed":
                    break
        finally:
            self._closed.set()
            self._ready.set()

    # Reenvia els missatges d'error del subprocés a la consola.
    def _read_stderr(self) -> None:
        try:
            for line in self._proc.stderr:
                sys.stderr.write(line)
                sys.stderr.flush()
        except Exception:
            pass

    # Envia una ordre al subprocés com una línia de JSON.
    def send(self, cmd: dict) -> None:
        if self._closed.is_set():
            return
        try:
            self._proc.stdin.write(json.dumps(cmd) + "\n")
            self._proc.stdin.flush()
        except (BrokenPipeError, OSError) as e:
            self._error = f"error d'escriptura: {e}"
            self._closed.set()

    # Còpia de l'últim estat conegut de cada motor.
    def latest_status(self) -> Dict[int, dict]:
        with self._lock:
            return dict(self._latest)

    # Demana al subprocés que s'aturi i, si no ho fa en dos segons, el mata.
    def close(self) -> None:
        self.send({"cmd": "stop"})
        try:
            self._proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            self._proc.kill()
        self._closed.set()


# El bus que fa servir la resta del programa. Si no se li dona cap port funciona amb motors
# simulats; amb port, amb el subprocés. En mode simulat, self.status guarda directament el
# que els motors "han fet".
class MotorBus:

    def __init__(
        self, motor_ids: Sequence[int], port: Optional[str] = None, baudrate: int = 921600
    ) -> None:
        self.motor_ids = list(motor_ids)
        self.lock = threading.Lock()
        self.status: Dict[int, MotorStatus] = {
            mid: MotorStatus(motor_id=mid) for mid in self.motor_ids
        }
        self._daemon = None if port is None else _DaemonBackend(port, baudrate, self.motor_ids)

    def close(self) -> None:
        if self._daemon is not None:
            self._daemon.close()

    # Envia una ordre a tots els motors. Amb maquinari va al subprocés com a missatge de
    # JSON; sense, cal passar els paquets que rebrien els motors simulats. Els paquets
    # arriben com un generador perquè només es muntin si fan falta.
    def _command(self, msg: dict, packets) -> None:
        with self.lock:
            if self._daemon is not None:
                self._daemon.send(msg)
            else:
                for pkt in packets:
                    self._feed_sim(pkt)

    # Envia un sol paquet ja muntat a un motor.
    def send_packet(self, pkt: bytes) -> None:
        if self._daemon is not None:
            self._daemon.send({"cmd": "raw_bytes", "bytes": list(pkt)})
        else:
            self._feed_sim(pkt)

    # Motor simulat: si rep una posició hi "arriba" a l'instant, i si rep un corrent, el
    # guarda. La resta d'ordres s'ignoren.
    def _feed_sim(self, pkt: bytes) -> None:
        s = self.status.get(pkt[3])
        if s is None:
            return
        if pkt[4] in (Mode.PROFILE_POSITION_MODE, Mode.POSITION_MODE):
            s.actuator_position = s.motor_position = struct.unpack('>i', pkt[9:13])[0]
        elif pkt[4] == Mode.CURRENT_MODE:
            s.current_mA = struct.unpack('>h', pkt[5:7])[0]

    # RESET a tots els motors.
    def reset_all(self) -> None:
        self._command({"cmd": "reset"}, (encode_reset(mid) for mid in self.motor_ids))

    # Posa tots els motors en un mode.
    def select_mode(
        self, mode: Mode, fb_cycle1: int = 10, fb_cycle2: int = 10, fb_cycle3: int = 0
    ) -> None:
        msg = {
            "cmd": "select_mode",
            "mode": mode.name,
            "fb1": fb_cycle1,
            "fb2": fb_cycle2,
            "fb3": fb_cycle3,
        }
        self._command(
            msg,
            (
                encode_mode_selection(mid, mode, fb_cycle1, fb_cycle2, fb_cycle3)
                for mid in self.motor_ids
            ),
        )

    # Envia a cada motor una posició, amb el corrent màxim i la velocitat indicats.
    def _write(self, cmd, mode, current_mA, velocity, positions) -> None:
        msg = {
            "cmd": cmd,
            "current": [int(x) for x in current_mA],
            "velocity": [int(x) for x in velocity],
            "positions": [int(x) for x in positions],
        }
        packets = (
            encode_position(mid, int(c), int(v), int(p), mode)
            for mid, c, v, p in zip(self.motor_ids, current_mA, velocity, positions)
        )
        self._command(msg, packets)

    # En mode PROFILE_POSITION.
    def write_positions(self, current_mA, velocity, positions) -> None:
        self._write(
            "write_profile_position", Mode.PROFILE_POSITION_MODE, current_mA, velocity, positions
        )

    # En mode POSITION directa, que és el que fa servir send_q.
    def write_positions_pure(self, current_mA, velocity, positions) -> None:
        self._write("write_position", Mode.POSITION_MODE, current_mA, velocity, positions)

    # Retorna l'estat de cada motor. Amb maquinari, es copia l'últim estat del subprocés;
    # amb motors simulats, ja és al dia.
    def poll_feedback(self) -> Dict[int, MotorStatus]:
        if self._daemon is not None:
            latest = self._daemon.latest_status()
            for mid in self.motor_ids:
                d = latest.get(mid)
                if d is None:
                    continue
                s = self.status[mid]
                s.actuator_position = int(d.get("pos", 0))
                s.motor_position = int(d.get("motor_pos", 0))
                s.current_mA = int(d.get("curr", 0))
                s.velocity = int(d.get("vel", 0))
        return dict(self.status)
