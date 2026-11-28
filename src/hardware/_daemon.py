# QUÈ ÉS: el «missatger» entre l'aplicació i els motors.
#   aplicació  --ordres-->  aquest fitxer  --paquets-->  motors
#   aplicació  <--estat---  aquest fitxer  <--respostes-- motors
# Corre com un programa a part (l'engega sitodrive.py, mai a mà). Així, si el cable o la
# xarxa s'encallen, la finestra no es queda penjada.
# Amb l'aplicació parla amb línies de text JSON. Amb els motors, per cable (port sèrie) o
# per xarxa fins al Ventuno (tcp://IP:PORT).

from __future__ import annotations

import json
import os
import select
import socket
import struct
import sys
import threading
import time
import traceback
from pathlib import Path

# On trobar el Ventuno. Primer es prova pel nom, ventunoq.local (definit a l'aplicació),
# que funciona encara que canviï la IP. Si no respon, les dues adreces de reserva: cable
# Ethernet i WiFi. Els TIMEOUT són els segons que s'espera cada una.
TCP_FALLBACK_HOSTS = ["tcp://10.42.0.2:5000", "tcp://192.168.1.140:5000"]
TCP_PRIMARY_TIMEOUT_S = 1.5
TCP_FALLBACK_TIMEOUT_S = 3.0
TCP_LINK_NAMES = {"ventunoq.local": "nom", "10.42.0.2": "Ethernet", "192.168.1.140": "WiFi"}


_THIS_FILE = Path(__file__).resolve()
_SRC_DIR = _THIS_FILE.parent.parent.parent
if str(_SRC_DIR) not in sys.path:
    sys.path.insert(0, str(_SRC_DIR))

try:
    import serial
except ImportError:
    sys.stdout.write('{"event": "error", "msg": "pyserial no instal·lat."}\n')
    sys.stdout.flush()
    sys.exit(1)


from src.hardware.sitodrive import (
    HEADER,
    PACKET_SIZE,
    Mode,
    FeedbackType,
    encode_reset,
    encode_mode_selection,
    encode_position,
)

# Les dues ordres de «ves a aquesta posició» i el mode de motor que fa servir cadascuna.
POSITION_COMMANDS = {
    "write_profile_position": Mode.PROFILE_POSITION_MODE,
    "write_position": Mode.POSITION_MODE,
}


# Envia un missatge A L'APLICACIÓ (una línia JSON). Si l'aplicació ja s'ha tancat, aquest
# programa també es tanca.
def _write_msg(d: dict) -> None:
    try:
        sys.stdout.write(json.dumps(d) + "\n")
        sys.stdout.flush()
    except (BrokenPipeError, OSError):
        os._exit(0)


# Escriu un missatge per a nosaltres: surt a la consola; l'aplicació no el processa.
def _log(msg: str) -> None:
    try:
        sys.stderr.write(f"[motor-daemon] {msg}\n")
        sys.stderr.flush()
    except Exception:
        pass


# Parteix 'tcp://IP:PORT' en les dues parts: adreça i port.
def _parse_tcp_url(url: str) -> tuple:
    hostport = url[len("tcp://") :] if url.startswith("tcp://") else url
    host, _, port = hostport.rpartition(":")
    if not host or not port:
        raise ValueError(f"URL TCP incorrecta: {url!r} (format tcp://IP:PORT)")
    return host, int(port)


# La connexió per xarxa amb el Ventuno. El port sèrie (té read, write i
# close), i així la resta del fitxer fa el mateix per cable que per xarxa.
# El motor entén paquets de 13 bytes; per la xarxa viatgen en trames de 12:
#   0xA5 (marca d'inici) · tipus · motor · ordre · 8 bytes de dades
# Es treuen els 3 primers bytes del paquet (sempre 88 05 06) i s'hi posen la marca i el
# tipus: enviar al motor, resposta del motor, ping o error.
class _TcpLink:

    MAGIC = 0xA5
    T_CAN_TX = 0x01
    T_CAN_RX = 0x02
    T_PING = 0x03
    T_ERROR = 0x04
    FRAME = 12
    PING_PERIOD_S = 0.2
    RETRY_PERIOD_S = 1.0

    def __init__(self, url: str, timeout: float = 0.02, write_timeout: float = 0.5) -> None:
        primary = _parse_tcp_url(url)
        self._candidates = [(primary, TCP_PRIMARY_TIMEOUT_S)]
        for fb in TCP_FALLBACK_HOSTS:
            addr = _parse_tcp_url(fb)
            if all(addr != a for a, _ in self._candidates):
                self._candidates.append((addr, TCP_FALLBACK_TIMEOUT_S))
        self.timeout = timeout
        self.write_timeout = write_timeout
        self._sock: socket.socket | None = None
        self._lock = threading.Lock()
        self._rx = bytearray()
        self._next_retry = 0.0
        self._closed = threading.Event()
        self._connect()
        threading.Thread(target=self._ping_loop, daemon=True, name="tcp-ping").start()

    # Connecta: prova les adreces una per una i es queda amb la primera que respon. Si cap no
    # respon, dona error. TCP_NODELAY vol dir «envia de seguida, no esperis a omplir el paquet».
    def _connect(self) -> None:
        failed = []
        for i, (addr, conn_timeout) in enumerate(self._candidates):
            try:
                sock = None
                for intent in range(3):
                    try:
                        sock = socket.create_connection(addr, timeout=conn_timeout)
                        break
                    except socket.gaierror:
                        # La cerca del nom falla de vegades: es prova fins a 3 cops.
                        if intent == 2:
                            raise
                        time.sleep(0.3)
            except OSError as e:
                failed.append(f"{addr[0]}:{addr[1]} ({e})")
                continue
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            sock.settimeout(self.write_timeout)
            with self._lock:
                self._sock = sock
                self._rx.clear()
            name = TCP_LINK_NAMES.get(addr[0], addr[0])
            if i == 0:
                _log(f"[tcp] connectat per {name} ({addr[0]}:{addr[1]})")
            else:
                _log(
                    f"[tcp] fallback a {name} ({addr[0]}:{addr[1]}); no han respost: {'; '.join(failed)}"
                )
            return
        raise OSError("cap adreça TCP respon: " + "; ".join(failed))

    # Tanca la connexió i apunta que es torni a provar al cap d'un segon.
    def _drop(self) -> None:
        with self._lock:
            sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self._next_retry = time.monotonic() + self.RETRY_PERIOD_S

    @property
    def in_waiting(self) -> int:
        return 0

    # Llegeix el que arriba del Ventuno. Si no hi ha connexió, intenta recuperar-la. El que
    # arriba es talla en trames de 12 bytes:
    #   - resposta d'un motor: se li torna a posar 88 05 06 i es retorna com a paquet de 13;
    #   - error del Ventuno: s'escriu a la consola.
    def read(self, size: int = 1) -> bytes:
        sock = self._sock
        if sock is None:
            if self._closed.is_set() or time.monotonic() < self._next_retry:
                time.sleep(self.timeout)
                return b""
            try:
                self._connect()
                _log("reconnectat")
            except OSError as e:
                self._next_retry = time.monotonic() + self.RETRY_PERIOD_S
                _log(f"reconnexió fallida: {e}")
            return b""

        try:
            ready, _, _ = select.select([sock], [], [], self.timeout)
            if not ready:
                return b""
            data = sock.recv(4096)
        except (OSError, ValueError) as e:
            self._drop()
            raise serial.SerialException(f"TCP: {e}")
        if not data:
            self._drop()
            raise serial.SerialException("el Ventuno ha tancat la connexió TCP")

        rx = self._rx
        rx.extend(data)
        out = bytearray()
        i = 0
        n = len(rx)
        while i + self.FRAME <= n:
            if rx[i] != self.MAGIC:
                i += 1
                continue
            kind = rx[i + 1]
            if kind == self.T_CAN_RX:
                out += bytes([HEADER, 0x05, 0x06]) + rx[i + 2 : i + 12]
            elif kind == self.T_ERROR:
                _log(
                    f"error del Ventuno, codi 0x{rx[i + 4]:02X} (1=sèrie caigut, 2=error escriptura sèrie)"
                )
            i += self.FRAME
        del rx[:i]
        return bytes(out)

    # Envia ordres als motors: a cada paquet de 13 bytes li treu 88 05 06, el converteix en
    # trama de 12 i les envia totes juntes.
    def write(self, data: bytes) -> int:
        data = bytes(data)
        if len(data) % PACKET_SIZE:
            raise ValueError(f"cal un múltiple de {PACKET_SIZE} bytes, n'he rebut {len(data)}")
        frames = bytearray()
        for i in range(0, len(data), PACKET_SIZE):
            if data[i] != HEADER or data[i + 1] != 0x05 or data[i + 2] != 0x06:
                raise ValueError(
                    f"trama sense capçalera 88 05 06: {data[i:i + PACKET_SIZE].hex(' ')}"
                )
            frames += bytes([self.MAGIC, self.T_CAN_TX]) + data[i + 3 : i + PACKET_SIZE]
        self._send(bytes(frames))
        return len(data)

    # L'enviament de debò per la xarxa. Si falla, tanca la connexió perquè es pugui reconnectar.
    def _send(self, payload: bytes) -> None:
        with self._lock:
            sock = self._sock
            if sock is None:
                raise serial.SerialException("TCP desconnectat del Ventuno")
            try:
                sock.sendall(payload)
            except socket.timeout as e:
                raise serial.SerialTimeoutException(f"TCP: {e}")
            except OSError as e:
                self._sock = None
                self._next_retry = time.monotonic() + self.RETRY_PERIOD_S
                try:
                    sock.close()
                except OSError:
                    pass
                raise serial.SerialException(f"TCP: {e}")

    # Cada 0,2 s envia un «sóc viu». El Ventuno, si passa massa estona sense rebre res, dona
    # el Mac per perdut i talla la connexió.
    def _ping_loop(self) -> None:
        ping = bytes([self.MAGIC, self.T_PING]) + bytes(10)
        while not self._closed.wait(self.PING_PERIOD_S):
            try:
                self._send(ping)
            except Exception:
                pass

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self._closed.set()
        self._drop()


# EL PROGRAMA PRINCIPAL, per ordre:
#   1. llegeix el port, la velocitat i els números dels motors;
#   2. obre la connexió (xarxa o cable);
#   3. prepara una taula amb l'últim estat de cada motor;
#   4. engega dos fils que treballen alhora: un escolta els motors i l'altre l'aplicació;
#   5. mentrestant, envia l'estat a l'aplicació 25 cops per segon.
def main() -> None:
    args = sys.argv[1:]
    if len(args) < 3:
        _write_msg({"event": "error", "msg": "ús: -m src.hardware._daemon PORT BAUD ID1 [ID2 ...]"})
        sys.exit(2)

    port = args[0]
    try:
        baud = int(args[1])
    except ValueError:
        _write_msg({"event": "error", "msg": f"baud incorrecte: {args[1]}"})
        sys.exit(2)
    try:
        motor_ids = [int(x, 0) for x in args[2:]]
    except ValueError:
        _write_msg({"event": "error", "msg": f"IDs incorrectes: {args[2:]}"})
        sys.exit(2)
    _log(f"obrint {port} @ {baud} per motors {motor_ids}")

    try:
        if port.startswith("tcp://"):
            ser = _TcpLink(port, timeout=0.02, write_timeout=0.5)
        else:
            ser = serial.Serial(
                port=port,
                baudrate=baud,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=0.02,
                write_timeout=0.5,
                rtscts=False,
                xonxoff=False,
            )
    except Exception as e:
        _write_msg({"event": "error", "msg": f"No s'ha pogut obrir {port} @ {baud}: {e}"})
        sys.exit(1)
    _log("port obert")

    statuses = {
        mid: {
            "id": mid,
            "pos": 0,
            "motor_pos": 0,
            "curr": 0,
            "vel": 0,
            "last_b1": 0.0,
            "last_b2": 0.0,
        }
        for mid in motor_ids
    }
    status_lock = threading.Lock()
    stop_flag = threading.Event()
    counters = {"bytes_read": 0, "packets_parsed": 0, "bytes_skipped": 0, "write_errors": 0}

    # Apunta a la taula el que ha dit un motor. Hi ha dos tipus de resposta:
    #   - corrent i velocitat (s'apunta l'hora a last_b1);
    #   - posició (s'apunta l'hora a last_b2).
    # Les hores serveixen per saber si les dades són recents o velles.
    def _update_status(motor_id: int, fb_type: int, payload: bytes) -> None:
        if motor_id not in statuses:
            return
        now = time.monotonic()
        with status_lock:
            s = statuses[motor_id]
            if fb_type == FeedbackType.VOLT_PWM_CUR_VEL:
                _, _, s["curr"], s["vel"] = struct.unpack('>hhhh', payload)
                s["last_b1"] = now
            elif fb_type == FeedbackType.POSITIONS:
                s["motor_pos"], s["pos"] = struct.unpack('>ii', payload)
                s["last_b2"] = now

    # FIL 1, escolta els motors. Els bytes arriben a trossos, així que es van acumulant fins
    # que hi ha un paquet sencer (13 bytes que comencen per 88 05 06). El que no encaixa es
    # llença, i si s'acumula massa, només es guarda el final.
    def reader_thread() -> None:
        buf = bytearray()
        while not stop_flag.is_set():
            try:
                chunk = ser.read(ser.in_waiting or 1)
                if chunk:
                    counters["bytes_read"] += len(chunk)
                    buf.extend(chunk)

                i = 0
                n = len(buf)
                while i + PACKET_SIZE <= n:
                    if buf[i] == HEADER and buf[i + 1] == 0x05 and buf[i + 2] == 0x06:
                        motor_id = buf[i + 3]
                        fb_type = buf[i + 4]
                        payload = bytes(buf[i + 5 : i + 13])
                        _update_status(motor_id, fb_type, payload)
                        counters["packets_parsed"] += 1
                        i += PACKET_SIZE
                    else:
                        counters["bytes_skipped"] += 1
                        i += 1

                if i > 0:
                    del buf[:i]
                if len(buf) > 4096:
                    del buf[: -PACKET_SIZE * 4]

            except serial.SerialException as e:
                _log(f"error sèrie: {e}")
                time.sleep(0.1)
            except Exception as e:
                _log(f"reader: {e}")
                time.sleep(0.05)

    # Fa una ordre de l'aplicació: canviar de mode, anar a unes posicions, reset (motors
    # lliures), parar, enviar bytes tal qual o ping. Si només ve un valor, val per a tots els
    # motors. Respon «ack» (fet) o «error». Retorna False només si l'ordre és parar.
    def execute(cmd: dict) -> bool:
        c = cmd.get("cmd")
        try:
            if c == "select_mode":
                mode = getattr(Mode, cmd["mode"])
                fb1 = int(cmd.get("fb1", 10))
                fb2 = int(cmd.get("fb2", 10))
                fb3 = int(cmd.get("fb3", 20))
                for mid in motor_ids:
                    ser.write(encode_mode_selection(mid, mode, fb1, fb2, fb3))

            elif c in POSITION_COMMANDS:
                cur, vel, pos = (
                    v * len(motor_ids) if len(v) == 1 else v
                    for v in (cmd["current"], cmd["velocity"], cmd["positions"])
                )
                for mid, ci, vi, pi in zip(motor_ids, cur, vel, pos):
                    ser.write(encode_position(mid, int(ci), int(vi), int(pi), POSITION_COMMANDS[c]))

            elif c == "reset":
                for mid in motor_ids:
                    ser.write(encode_reset(mid))

            elif c == "stop":
                stop_flag.set()
                _write_msg({"event": "ack", "for": "stop"})
                return False

            elif c == "raw_bytes":
                raw = bytes(int(b) & 0xFF for b in cmd["bytes"])
                ser.write(raw)

            elif c == "ping":
                pass

            else:
                _write_msg({"event": "error", "msg": f"cmd desconeguda: {c}"})
                return True

            ser.flush()
            _write_msg({"event": "ack", "for": c})
            return True

        except serial.SerialTimeoutException as e:
            counters["write_errors"] += 1
            _write_msg({"event": "error", "msg": f"write timeout a {c!r}: {e}"})
            return True
        except Exception as e:
            counters["write_errors"] += 1
            _write_msg({"event": "error", "msg": f"cmd {c!r}: {e}"})
            return True

    # FIL 2, escolta l'aplicació: llegeix cada línia JSON i l'executa.
    def cmd_reader_thread() -> None:
        try:
            for line in sys.stdin:
                if stop_flag.is_set():
                    break
                line = line.strip()
                if not line:
                    continue
                try:
                    cmd = json.loads(line)
                except Exception as e:
                    _write_msg({"event": "error", "msg": f"JSON incorrecte: {e}: {line[:120]!r}"})
                    continue
                if not execute(cmd):
                    break
        except Exception as e:
            _write_msg({"event": "error", "msg": f"cmd reader crashed: {e}"})
        finally:
            stop_flag.set()

    reader = threading.Thread(target=reader_thread, daemon=True, name="serial-reader")
    reader.start()

    cmd_thread = threading.Thread(target=cmd_reader_thread, daemon=True, name="cmd-reader")
    cmd_thread.start()

    _write_msg({"event": "ready", "motors": motor_ids, "port": port, "baud": baud})
    _log("ready")

    # BUCLE FINAL: 25 cops per segon envia a l'aplicació l'estat de tots els motors, i cada
    # 5 s escriu a la consola un resum (bytes llegits, paquets bons, bytes llençats, errors).
    period = 1.0 / 25.0
    next_diag = time.monotonic() + 5.0

    while not stop_flag.is_set():
        with status_lock:
            payload = [dict(statuses[mid]) for mid in motor_ids]
        _write_msg({"event": "status", "t": time.monotonic(), "motors": payload})

        now = time.monotonic()
        if now >= next_diag:
            _log(
                f"diag: bytes_read={counters['bytes_read']} "
                f"packets_parsed={counters['packets_parsed']} "
                f"bytes_skipped={counters['bytes_skipped']} "
                f"write_errors={counters['write_errors']}"
            )
            next_diag = now + 5.0

        time.sleep(period)

    try:
        ser.close()
    except Exception:
        pass
    _write_msg({"event": "closed"})


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        _write_msg({"event": "closed"})
    except Exception as e:
        _write_msg({"event": "error", "msg": f"fatal: {e}", "trace": traceback.format_exc()})
        sys.exit(1)
