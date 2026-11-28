# Lectura del mando al Mac. El mando envia, per l'Arduino, una línia de text amb els
# valors dels seus 6 encoders; aquest servei les llegeix (pel Ventuno per TCP, port
# 5001, o directament per un port sèrie), les converteix en graus i mil·límetres i emet
# un senyal amb cada lectura perquè la resta de l'app l'aprofiti. Només hi ha un servei
# per a tot el programa (get_mando_service). Si el mando no hi és, no passa res: l'app
# continua i el servei va reintentant.

import re
import time
import math
import socket
import threading

from qtpy import QtCore

try:
    import serial

    _HAS_SERIAL = True
except ImportError:
    _HAS_SERIAL = False


# Conversions. Els encoders donen 600 polsos per volta i es compten els dos flancs del
# canal A, per tant són 1200 compts per volta. Les rotacions es converteixen a graus
# (360 dividit per 1200) i els desplaçaments a mm segons el diàmetre de la corró (35 mm)
# pel qual passa el cordill: perímetre dividit per 1200.
PULSOS_PER_VOLTA = 1200.0
DIAMETRE_CORRO_MM = 35.0
CONV_GRAUS = 360.0 / PULSOS_PER_VOLTA
CONV_MM = (math.pi * DIAMETRE_CORRO_MM) / PULSOS_PER_VOLTA


# Ordre dels encoders. L'Arduino envia E1 a E6, però la posició física al mando no
# coincideix amb l'ordre dels eixos; aquesta tupla dona, per a cada eix, quin encoder
# és.
ORDRE_E_A_POLS = (1, 5, 3, 4, 0, 2)

# Mateix mecanisme que per als motors: primer el nom del Ventuno (ventunoq.local) amb
# 1,5 s, i si no respon, l'Ethernet directe (10.42.0.2) i el WiFi (192.168.1.140) amb
# 3 s. Si es perd, es torna a provar cada segon.
TCP_FALLBACK_HOSTS = ["tcp://10.42.0.2:5001", "tcp://192.168.1.140:5001"]
TCP_PRIMARY_TIMEOUT_S = 1.5
TCP_FALLBACK_TIMEOUT_S = 3.0
TCP_RETRY_S = 1.0
TCP_LINK_NAMES = {"ventunoq.local": "nom", "10.42.0.2": "Ethernet", "192.168.1.140": "WiFi"}


# Separa 'tcp://IP:PORT' en adreça i port (el 5001 per defecte).
def _parse_tcp_url(url):
    host, _, port = url[len("tcp://") :].partition(":")
    return host, int(port or 5001)


# Fa que una connexió TCP es comporti com un port sèrie (in_waiting, read, close),
# perquè la resta del codi no vegi la diferència. El sòcol no bloqueja: in_waiting
# llegeix el que hi hagi i l'acumula. Si el Ventuno tanca la connexió, s'aixeca un
# error.
class _TcpSource:
    def __init__(self, sock):
        self._sock = sock
        self._sock.setblocking(False)
        self._pending = b""
        self._closed = False

    @property
    def in_waiting(self):
        if self._closed:
            raise OSError("connexió tancada")
        try:
            data = self._sock.recv(65536)
        except (BlockingIOError, InterruptedError):
            return len(self._pending)
        if not data:
            self._closed = True
            raise OSError("el Ventuno ha tancat la connexió del mando")
        self._pending += data
        return len(self._pending)

    def read(self, n):
        out, self._pending = self._pending[:n], self._pending[n:]
        return out

    def close(self):
        self._closed = True
        try:
            self._sock.close()
        except OSError:
            pass


# Prova les adreces per ordre i es queda amb la primera que respon. Si cap respon, dona
# un error amb el detall de cada una.
def _connect_tcp(url):
    candidates = [(_parse_tcp_url(url), TCP_PRIMARY_TIMEOUT_S)]
    for fb in TCP_FALLBACK_HOSTS:
        addr = _parse_tcp_url(fb)
        if all(addr != a for a, _ in candidates):
            candidates.append((addr, TCP_FALLBACK_TIMEOUT_S))
    errors = []
    for i, (addr, timeout) in enumerate(candidates):
        try:
            sock = None
            for intent in range(3):
                try:
                    sock = socket.create_connection(addr, timeout=timeout)
                    break
                except socket.gaierror:
                    # Cerca del nom que falla de tant en tant: es torna a provar.
                    if intent == 2:
                        raise
                    time.sleep(0.3)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            name = TCP_LINK_NAMES.get(addr[0], addr[0])
            via = "connectat per" if i == 0 else "fallback a"
            print(f"[MandoService] {via} {name} ({addr[0]}:{addr[1]})")
            return _TcpSource(sock)
        except OSError as e:
            errors.append(f"{addr[0]}:{addr[1]} ({e})")
    raise OSError("cap adreça respon: " + ", ".join(errors))


# Expressió regular que reconeix el format "E1: 123  E2: -45 ...".
_RE_ENCODER = re.compile(r"E([1-6])\s*:\s*(?:[^|]*?p=)?(-?\d+)")


# Converteix una línia en 6 valors, o None si no es pot. Reconeix el format de l'Arduino
# actual (E1: ... E6) i el que tenia abans (valors separats per '|'). Els valors dels
# encoders es reordenen amb ORDRE_E_A_POLS.
def parse_mando_line(line):
    if not line:
        return None
    trobats = _RE_ENCODER.findall(line)
    if trobats:
        e = {int(n): int(v) for n, v in trobats}
        if len(e) < 6:
            return None
        e_list = [e[i] for i in range(1, 7)]
        return [e_list[i] for i in ORDRE_E_A_POLS]
    if "|" in line:
        parts = [p for p in line.split("|") if ":" in p]
        if len(parts) < 6:
            return None
        try:
            return [int(p.split(":")[1].strip()) for p in parts[:6]]
        except ValueError:
            return None
    return None


# El servei. Emet 'reading' amb cada lectura nova i 'connection_ok' quan canvia l'estat
# de la connexió. Un temporitzador crida _poll cada 50 ms.
class MandoService(QtCore.QObject):
    reading = QtCore.Signal(dict)
    connection_ok = QtCore.Signal(bool)

    def __init__(self, port="tcp://ventunoq.local:5001", baud=115200, poll_ms=50, parent=None):
        super().__init__(parent)
        self.port = port
        self.baud = baud
        self.poll_ms = poll_ms

        self._serial = None
        self._connected = False
        self._buf = b""
        self._connecting = False
        self._tcp_result = None
        self._next_retry = 0.0
        self._stopped = False
        self._last_error = None
        self.last_reading = None
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._poll)

    # Si el port és TCP, engega el temporitzador i connecta en un fil a part per no
    # bloquejar la finestra. Si és un port sèrie, l'obre directament.
    def start(self):
        self._stopped = False
        if self._is_tcp():
            self._timer.start(self.poll_ms)
            self._connect_async()
            return True

        if not _HAS_SERIAL:
            print("[MandoService] pyserial no disponible — mode simulació")
            self.connection_ok.emit(False)
            return False

        try:
            self._serial = serial.Serial(self.port, self.baud, timeout=0)
            self._connected = True
            self.connection_ok.emit(True)
            self._timer.start(self.poll_ms)
            print(f"[MandoService] Connectat a {self.port} @ {self.baud}")
            return True
        except Exception as e:
            print(f"[MandoService] No es pot obrir {self.port}: {e}")
            self._connected = False
            self.connection_ok.emit(False)
            return False

    def _is_tcp(self):
        return str(self.port).startswith("tcp://")

    # Connecta en un fil a part i deixa el resultat perquè _check_tcp el recolli.
    def _connect_async(self):
        if self._connecting:
            return
        self._connecting = True
        self._next_retry = time.monotonic() + TCP_RETRY_S

        def worker():
            try:
                self._tcp_result = _connect_tcp(self.port)
            except OSError as e:
                self._tcp_result = e
            self._connecting = False

        threading.Thread(target=worker, daemon=True).start()

    # Mira el resultat de la connexió en curs. Si ha anat bé, es guarda i es comunica;
    # si ha fallat, s'avisa (un sol cop per error) i es torna a provar al cap d'un
    # segon.
    def _check_tcp(self):
        result, self._tcp_result = self._tcp_result, None
        if isinstance(result, _TcpSource):
            if self._stopped:
                result.close()
                return
            self._serial = result
            self._buf = b""
            self._connected = True
            self.connection_ok.emit(True)
        elif isinstance(result, OSError):
            if self._last_error != str(result):
                print(f"[MandoService] No es pot connectar a {self.port}: {result}")
                self._last_error = str(result)
            self.connection_ok.emit(False)
        if (
            self._serial is None
            and not self._connecting
            and not self._stopped
            and time.monotonic() >= self._next_retry
        ):
            self._connect_async()

    # Atura el temporitzador i tanca la connexió.
    def stop(self):
        self._stopped = True
        self._timer.stop()
        if self._serial:
            try:
                self._serial.close()
            except Exception:
                pass
        self._serial = None
        self._connected = False
        self._buf = b""

    def is_connected(self):
        return self._connected

    # Cada 50 ms: si no hi ha connexió TCP, intenta reconnectar. Si hi ha dades, les
    # afegeix al buffer, talla per línies i mira, des de l'última, quina és vàlida. Amb
    # els 6 valors ordenats calcula tres girs en radians (X, Y i Z; el de Y amb el signe
    # canviat, a partir dels tres primers valors) i tres desplaçaments en mm (dels
    # valors de les posicions 4, 3 i 5 de la llista, comptant des de zero), guarda la
    # lectura i emet el senyal. Si hi ha un error de lectura, marca la connexió com a
    # perduda.
    def _poll(self):
        if self._is_tcp():
            self._check_tcp()

        try:
            if not self._serial or self._serial.in_waiting == 0:
                return
            self._buf += self._serial.read(self._serial.in_waiting)
            if b"\n" not in self._buf:
                return
            *lines, self._buf = self._buf.split(b"\n")

            pols = None
            for raw in reversed(lines):
                pols = parse_mando_line(raw.decode("utf-8", errors="ignore").strip())
                if pols is not None:
                    break
            if pols is None:
                return

            rad_x = math.radians(pols[0] * CONV_GRAUS)
            rad_y = math.radians(-pols[1] * CONV_GRAUS)
            rad_z = math.radians(pols[2] * CONV_GRAUS)
            raw_x = pols[4] * CONV_MM
            raw_y = pols[3] * CONV_MM
            raw_z = pols[5] * CONV_MM

            self.last_reading = {
                "pols": pols,
                "rad_x": rad_x,
                "rad_y": rad_y,
                "rad_z": rad_z,
                "raw_x": raw_x,
                "raw_y": raw_y,
                "raw_z": raw_z,
                "timestamp": time.time(),
            }
            self.reading.emit(self.last_reading)
        except Exception as e:
            if self._connected:
                print(f"[MandoService] Error de lectura: {e}")
                self._connected = False
                self.connection_ok.emit(False)
            if self._is_tcp() and self._serial is not None:
                self._serial.close()
                self._serial = None
                self._next_retry = time.monotonic() + TCP_RETRY_S


_INSTANCE = None


# Retorna l'únic servei de mando del programa, creant-lo la primera vegada.
def get_mando_service(port="tcp://ventunoq.local:5001", baud=115200):
    global _INSTANCE
    if _INSTANCE is None:
        _INSTANCE = MandoService(port=port, baud=baud)
    return _INSTANCE
