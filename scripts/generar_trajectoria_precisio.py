# Script que genera la trajectòria del test de precisió (data/trajectoria.json) que
# després es reprodueix amb la barra de trajectòria. Per a un punt de mesura fix
# (--punt, en mm), el robot s'hi apropa amb el capçal en línia recta per un eix (x o y,
# amb --sentit) amb diferents inclinacions de l'eina (de -40 a +40 graus, en passos de
# 2,5). Per a cada inclinació s'avalua si és possible, amb la cinemàtica inversa,
# arribar a quatre posicions: una de segura (lluny i a dalt), una d'aproximació (13,5 mm
# abans del punt), una d'assentament (2 mm abans) i la del punt de mesura. També es
# comprova que cap tram col·lisioni ni passi del punt. Només es fa servir J1 a J5; el J6
# queda fixat en --j6. Si no hi ha cap inclinació possible, no es desa res. La
# trajectòria queda ordenada alternant inclinacions (primer la més centrada) i amb una
# pausa de 3 s al punt de mesura. Abans de desar, copia la trajectòria anterior a
# trajectoria_anterior.json. Al final mostra una taula amb la punta i la desviació
# lateral de cada mesura. S'executa des de la terminal; no forma part de l'app.

import os
import sys
import json
import shutil
import argparse
import numpy as np
from scipy.optimize import least_squares

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from src.model.urdf_loader import load_urdf
from src.collision.collision_loader import load_collisions
from src.model.capcal_manager import CapcalManager
from src.kinematics.forward import forward_kinematics
from src.collision.checker import check_collisions_with_margin

# Límits de J1 a J5, el marge de seguretat de col·lisió (5 mm) i quants punts es
# comproven en cada tram.
JOINT_LOWER = np.array([-np.pi / 2, -np.pi / 6, -np.pi / 2.2, -np.pi / 2, -np.pi / 2])
JOINT_UPPER = np.array([np.pi / 2, np.pi / 2, np.pi / 2, np.pi / 2, np.pi / 6])
SAFETY_MARGIN = 0.005
PATH_SAMPLES = 80

TRAJ_PATH = os.path.join(ROOT, "data", "trajectoria.json")
AXES = {"x": 0, "y": 1}


# Cinemàtica del robot per a aquest script: carrega el model, les col·lisions i el
# capçal, i prepara 31 llavors per a la cinemàtica inversa (una a zero i 30 aleatòries
# però sempre les mateixes).
class Kin:
    def __init__(self):
        self.robot = load_urdf(os.path.join(ROOT, "config", "cobot.urdf"))
        self.prims = load_collisions(os.path.join(ROOT, "config", "collision_geometry.yaml"))
        cm = CapcalManager(
            yaml_path=os.path.join(ROOT, "config", "capcals.yaml"),
            config_root=os.path.join(ROOT, "config"),
        )
        cm.apply_to(self.robot, self.prims)
        self.capcal = cm.active_nom
        rng = np.random.default_rng(0)
        self.seeds = [np.zeros(5)] + [rng.uniform(JOINT_LOWER, JOINT_UPPER) for _ in range(30)]

    # T de la punta.
    def tcp(self, q):
        return forward_kinematics(self.robot, q)["tcp_link"]

    # Diu si una postura col·lisiona.
    def collides(self, q):
        return check_collisions_with_margin(self.robot, q, self.prims, margin=SAFETY_MARGIN)[0]

    # Cinemàtica inversa per mínims quadrats (least_squares): busca els angles de J1 a
    # J5 perquè la punta sigui a la posició p (error en mm) i l'eix X de l'eina apunti a
    # la direcció demanada. Prova primer amb la llavor preferida i després amb les
    # altres. Només accepta una solució si l'error és minúscul (0,01 mm i 0,0001
    # d'orientació) i no col·lisiona.
    def ik(self, p, axis, j6, prefer=None):
        def f(q5):
            T = self.tcp(np.r_[q5, j6])
            return np.r_[(T[:3, 3] - p) * 1000.0, (T[:3, 0] - axis) * 100.0]

        seeds = ([prefer] if prefer is not None else []) + self.seeds
        for s in seeds:
            r = least_squares(f, s, bounds=(JOINT_LOWER, JOINT_UPPER))
            q = np.r_[r.x, j6]
            T = self.tcp(q)
            if (
                np.linalg.norm(T[:3, 3] - p) < 1e-5
                and np.linalg.norm(T[:3, 0] - axis) < 1e-4
                and not self.collides(q)
            ):
                return q
        return None

    # Comprova un tram entre dues postures: cap punt col·lisiona i la punta no passa del
    # pla del punt de mesura.
    def segment_ok(self, qa, qb, limit_axis, limit_value, sign):
        for t in np.linspace(0.0, 1.0, PATH_SAMPLES):
            q = qa + (qb - qa) * t
            if self.collides(q):
                return False
            if sign * (self.tcp(q)[limit_axis, 3] - limit_value) > 1e-6:
                return False
        return True

    # Quant s'aparta la punta de la recta entre dues postures (desviació lateral
    # màxima).
    def lateral_dev(self, qa, qb):
        pa, pb = self.tcp(qa)[:3, 3], self.tcp(qb)[:3, 3]
        u = (pb - pa) / np.linalg.norm(pb - pa)
        worst = 0.0
        for t in np.linspace(0.0, 1.0, PATH_SAMPLES):
            v = self.tcp(qa + (qb - qa) * t)[:3, 3] - pa
            worst = max(worst, np.linalg.norm(v - np.dot(v, u) * u))
        return worst


# Direcció de l'eix de l'eina segons l'inclinació demanada: cap avall, inclinat en el
# pla de l'eix d'aproximació.
def tool_axis(gauge_axis, tilt):
    c, s = np.cos(tilt), np.sin(tilt)
    if gauge_axis == "y":
        return np.array([s, 0.0, -c])
    return np.array([0.0, -s, -c])


# Ordena les inclinacions: primer la més propera a zero, després alterna una de baixa i
# una d'alta, i acaba tornant a la central.
def interleave(tilts):
    mid = min(tilts, key=abs)
    rest = sorted(t for t in tilts if t != mid)
    half = (len(rest) + 1) // 2
    low, high = rest[:half], rest[half:]
    order = [mid]
    for i in range(half):
        order.append(low[i])
        if i < len(high):
            order.append(high[i])
    return order + [mid]


# Llegeix els paràmetres, prova cada inclinació, ordena, construeix la llista de punts i
# pauses (cinc punts per inclinació: segur, aproximació, assentament, mesura i
# aproximació), revisa les transicions entre inclinacions, copia la trajectòria
# anterior, desa la nova i imprimeix el resum.
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--punt", default="133.399,51.925,41.510")
    ap.add_argument("--eix", choices=list(AXES), default="y")
    ap.add_argument("--sentit", choices=["+", "-"], default="+")
    ap.add_argument("--aproximacio", type=float, default=13.5)
    ap.add_argument("--assentament", type=float, default=2.0)
    ap.add_argument("--retirada", type=float, default=25.0)
    ap.add_argument("--alçada", type=float, default=15.0)
    ap.add_argument("--pas", type=float, default=2.5)
    ap.add_argument("--max-inclinacio", type=float, default=40.0)
    ap.add_argument("--pausa", type=float, default=3.0)
    ap.add_argument("--j6", type=float, default=20.6)
    ap.add_argument("--velocitat", type=int, choices=[25, 50, 100], default=25)
    ap.add_argument("--desar-anterior", default="trajectoria_anterior.json")
    args = ap.parse_args()

    kin = Kin()
    P = np.array([float(v) for v in args.punt.split(",")]) / 1000.0
    ax = AXES[args.eix]
    sign = 1.0 if args.sentit == "+" else -1.0
    j6 = np.radians(args.j6)

    def off(d_axis_mm, dz_mm=0.0):
        p = P.copy()
        p[ax] -= sign * d_axis_mm / 1000.0
        p[2] += dz_mm / 1000.0
        return p

    p_settle = off(args.assentament)
    p_approach = off(args.aproximacio)
    p_safe = off(args.retirada, args.alçada)
    limit_value = P[ax]

    print(
        f"[precisio] capçal {kin.capcal} · punt {np.round(P * 1000, 3)} mm · "
        f"entrada {args.sentit}{args.eix.upper()}"
    )

    candidates = np.arange(-args.max_inclinacio, args.max_inclinacio + 1e-9, args.pas)
    poses = {}
    for deg in candidates:
        a = tool_axis(args.eix, np.radians(deg))
        q_meas = kin.ik(P, a, j6)
        if q_meas is None:
            continue
        q_settle = kin.ik(p_settle, a, j6, prefer=q_meas[:5])
        q_app = kin.ik(p_approach, a, j6, prefer=q_meas[:5])
        q_safe = kin.ik(p_safe, a, j6, prefer=q_meas[:5])
        if q_settle is None or q_app is None or q_safe is None:
            continue
        if not (
            kin.segment_ok(q_safe, q_app, ax, off(args.aproximacio)[ax], sign)
            and kin.segment_ok(q_app, q_settle, ax, p_settle[ax], sign)
            and kin.segment_ok(q_settle, q_meas, ax, limit_value, sign)
        ):
            continue
        poses[round(float(deg), 3)] = (q_safe, q_app, q_settle, q_meas)

    if not poses:
        print("[precisio] cap orientació possible en aquest punt")
        return 1

    tilts = sorted(poses)
    print(
        f"[precisio] inclinacions possibles: {tilts[0]:+g}° … {tilts[-1]:+g}° "
        f"({len(tilts)} orientacions)"
    )

    order = interleave(tilts)
    points, waits, labels = [], [], []
    for deg in order:
        q_safe, q_app, q_settle, q_meas = poses[deg]
        points += [q_safe, q_app, q_settle, q_meas, q_app]
        waits += [0.0, 0.0, 0.4, args.pausa, 0.0]
        labels.append(deg)
    points.append(poses[order[-1]][0])
    waits.append(0.0)

    safe_ids = {id(poses[d][0]) for d in poses}
    for qa, qb in zip(points[:-1], points[1:]):
        lim = p_approach[ax] if id(qa) in safe_ids and id(qb) in safe_ids else limit_value
        if not kin.segment_ok(qa, qb, ax, lim, sign):
            print("[precisio] una transició xoca o passa el punt de mesura: no es desa")
            return 1

    if os.path.exists(TRAJ_PATH) and args.desar_anterior:
        dest = os.path.join(os.path.dirname(TRAJ_PATH), args.desar_anterior)
        shutil.copy(TRAJ_PATH, dest)
        print(f"[precisio] trajectòria anterior desada a {dest}")

    with open(TRAJ_PATH, "w", encoding="utf-8") as f:
        json.dump(
            {
                "points": [q.tolist() for q in points],
                "waits": waits,
                "speed_pct": args.velocitat,
                "loop": False,
            },
            f,
            indent=2,
        )

    print(f"[precisio] {len(points)} punts desats a {TRAJ_PATH}")
    print(
        f"{'mesura':>7} {'punt':>5} {'incl.':>7}   {'punta (mm)':>26}   "
        f"{'desv. últims mm':>15}   q1..q5 (°)"
    )
    for k, deg in enumerate(labels):
        q_safe, q_app, q_settle, q_meas = poses[deg]
        tip = kin.tcp(q_meas)[:3, 3] * 1000.0
        dev = kin.lateral_dev(q_settle, q_meas) * 1000.0
        print(
            f"{k + 1:>7} {'P' + str(5 * k + 4):>5} {deg:>+6.1f}°   "
            f"{np.array2string(np.round(tip, 3), precision=3):>26}   {dev:>12.4f} mm   "
            f"{np.round(np.degrees(q_meas[:5]), 1).tolist()}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
