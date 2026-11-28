# Pont del mando al Ventuno. El mando és un Arduino connectat per USB al Ventuno; aquest
# programa llegeix el que envia pel port sèrie i ho reenvia, byte a byte, a
# tots els dispositius connectats per TCP (port 5001), que és com el llegeix l'app del Mac
# (mando_service.py). Només llegeix: no envia res al mando. S'arrenca sol amb el servei
# mando-bridge.service.

import argparse
import glob
import os
import select
import socket
import sys
import termios
import time

# Velocitats de port sèrie. El mando va a 115200.
BAUDS = {9600: termios.B9600, 57600: termios.B57600, 115200: termios.B115200}


# Escriu un missatge amb l'etiqueta del programa.
def log(msg):
    print(f"[mando_bridge] {msg}", flush=True)


# Busca el mando a /dev/serial/by-id: agafa el primer dispositiu que porti 'arduino' al
# nom i descarta els que porten 'stmicro' (que és el convertidor CAN dels motors, que
# també és un USB).
def find_mando():
    for path in sorted(glob.glob("/dev/serial/by-id/*")):
        name = os.path.basename(path).lower()
        if "arduino" in name and "stmicro" not in name:
            return path
    return None


# Obre el port sèrie en mode cru: sense eco, sense conversions i només lectura, i buida
# el que hi hagués pendent.
def open_serial(port, baud):
    fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = attrs[5] = BAUDS[baud]
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


# Arguments: port (si no es dona, es detecta), velocitat i port TCP (per defecte 5001).
# Obre el servidor TCP i va en bucle.
def main():
    ap = argparse.ArgumentParser(description="Pont mando USB-sèrie -> TCP")
    ap.add_argument("--port", default=None, help="port sèrie del mando (per defecte, autodetecció)")
    ap.add_argument("--baud", type=int, default=115200, choices=sorted(BAUDS))
    ap.add_argument("--tcp-port", type=int, default=5001)
    args = ap.parse_args()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", args.tcp_port))
    server.listen(4)
    server.setblocking(False)
    log(f"escoltant a TCP {args.tcp_port}")

    # Bucle principal amb select: espera, com a màxim mig segon, activitat al servidor
    # (un client nou), al port sèrie (dades del mando) o en algun client. Si el port
    # sèrie no està obert, intenta obrir-lo cada segon; així, si el mando es desendolla
    # i es torna a endollar, es recupera sol.
    clients = []
    fd = None
    port = None
    next_try = 0.0

    while True:
        if fd is None and time.monotonic() >= next_try:
            port = args.port or find_mando()
            if port is None:
                log("no trobo el mando a /dev/serial/by-id; ho torno a provar")
            # Activitat d'un client: només serveix per detectar que s'ha desconnectat.
            else:
                try:
                    fd = open_serial(port, args.baud)
                    log(f"mando obert a {port} @ {args.baud}")
                except OSError as e:
                    log(f"no es pot obrir {port}: {e}")
                    fd = None
            next_try = time.monotonic() + 1.0

        watch = [server] + clients + ([fd] if fd is not None else [])
        ready, _, _ = select.select(watch, [], [], 0.5)

        for r in ready:
            # Un client nou: s'accepta i es guarda.
            if r is server:
                conn, addr = server.accept()
                conn.setblocking(False)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                clients.append(conn)
                log(f"client connectat {addr[0]}:{addr[1]}")
            # Dades del mando: es llegeixen i s'envien a tots els clients. Si es llegeix
            # zero bytes o hi ha error, es tanca el port i es torna a intentar més tard.
            elif r is fd:
                try:
                    data = os.read(fd, 4096)
                except OSError as e:
                    data = b""
                    log(f"error de lectura a {port}: {e}")
                if not data:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
                    fd = None
                    log("mando desconnectat; reintento cada segon")
                    continue
                for c in list(clients):
                    try:
                        c.sendall(data)
                    except OSError:
                        clients.remove(c)
                        c.close()
                        log("client desconnectat")
            else:
                try:
                    if not r.recv(4096):
                        raise OSError
                except (BlockingIOError, InterruptedError):
                    pass
                except OSError:
                    clients.remove(r)
                    r.close()
                    log("client desconnectat")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
