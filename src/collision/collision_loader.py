# Llegeix de config/collision_geometry.yaml les formes simples (caixes, cilindres,
# esferes) que representen el cos del robot per detectar col·lisions. Són formes de la
# llibreria FCL; es fan servir aquestes i no els dibuixos 3D perquè són molt més ràpides
# de comprovar.

import yaml
import numpy as np
import fcl

from dataclasses import dataclass
from src.math.transforms import axis_angle_to_R


# Una forma de col·lisió: de quina peça és, l'objecte FCL i on queda respecte a la peça.
@dataclass
class Primitive:
    link: str
    fcl_object: object
    T_local: np.ndarray


# Llegeix el YAML i retorna un diccionari amb les formes agrupades per peça.
def load_collisions(yaml_path):
    with open(yaml_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    prims_by_link = {}

    for entry in data["primitives"]:
        link = entry["link"]
        prim = _convert_to_primitive(entry)
        prims_by_link.setdefault(link, []).append(prim)

    return prims_by_link


# Converteix una entrada del YAML en una forma FCL. La caixa porta la mida, el centre i
# una rotació; el cilindre es defineix pels dos extrems de l'eix i el radi; l'esfera,
# pel centre i el radi.
def _convert_to_primitive(entry):
    t = entry["type"]
    link = entry["link"]

    if t == "box":
        size = entry["size"]
        center = np.array(entry["center"], dtype=float)
        rpy = np.array(entry.get("rpy", [0.0, 0.0, 0.0]), dtype=float)

        fcl_obj = fcl.Box(size[0], size[1], size[2])
        T = _make_T_from_rpy(center, rpy)
        return Primitive(link=link, fcl_object=fcl_obj, T_local=T)

    if t == "cylinder":
        p0 = np.array(entry["p0"], dtype=float)
        p1 = np.array(entry["p1"], dtype=float)
        radius = float(entry["radius"])
        length = float(np.linalg.norm(p1 - p0))
        center = (p0 + p1) / 2

        R = _rotation_z_to_direction(p1 - p0)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = center

        fcl_obj = fcl.Cylinder(radius, length)
        return Primitive(link=link, fcl_object=fcl_obj, T_local=T)

    if t == "sphere":
        center = np.array(entry["center"], dtype=float)
        radius = float(entry["radius"])

        fcl_obj = fcl.Sphere(radius)
        T = np.eye(4)
        T[:3, 3] = center
        return Primitive(link=link, fcl_object=fcl_obj, T_local=T)

    raise ValueError(f"Tipus no registrat: {t}")


def _make_T_from_rpy(xyz, rpy):
    from src.math.transforms import rpy_to_R, make_T

    R = rpy_to_R(rpy)
    return make_T(R, xyz)


# El cilindre de FCL està orientat al llarg de Z. Aquesta funció calcula la rotació que
# porta Z cap a la direcció que va d'un extrem a l'altre del cilindre.
def _rotation_z_to_direction(direction):
    d = np.asarray(direction, dtype=float)
    n = np.linalg.norm(d)
    if n < 1e-12:
        return np.eye(3)
    d = d / n

    z = np.array([0.0, 0.0, 1.0])
    dot = np.dot(z, d)

    if dot > 0.9999:
        return np.eye(3)
    if dot < -0.9999:
        return np.diag([1.0, -1.0, -1.0])

    axis = np.cross(z, d)
    axis /= np.linalg.norm(axis)
    angle = np.arccos(dot)

    return axis_angle_to_R(axis, angle)
