# Gestió dels capçals. Cada capçal es defineix a config/capcals.yaml amb el seu dibuix 3D,
# on queda la punta (TCP) i les formes de col·lisió. Canviar de capçal consisteix a
# substituir la peça 'capcal' del robot i moure l'articulació 'tcp_joint'.

import yaml
import numpy as np

from src.model.urdf_loader import Link
from src.collision.collision_loader import _convert_to_primitive


# Un capçal: llegeix del YAML el nom, el dibuix, la rotació visual, el color, el
# desplaçament del TCP i les col·lisions.
class Capcal:

    def __init__(self, data):
        self.nom = data["nom"]
        self.mesh = data["mesh"]
        self.visual_rpy = np.array(data.get("visual_rpy", [0.0, 0.0, 0.0]))
        self.color = data.get("color", "#8e8e93")
        self.tcp_offset = np.array(data.get("tcp_offset", [0.0, 0.0, 0.0]))
        self.collisions = data.get("collisions", [])

    def __repr__(self):
        return f"Capcal({self.nom}, tcp={self.tcp_offset[0]*1000:.1f}mm)"


# Llegeix tots els capçals del YAML.
class CapcalManager:

    def __init__(self, yaml_path, config_root):
        self.yaml_path = yaml_path
        self.config_root = config_root

        with open(yaml_path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        self.capcals = {c["nom"]: Capcal(c) for c in data["capcals"]}
        if not self.capcals:
            raise ValueError(f"El fitxer {yaml_path} no defineix cap capçal.")

        default_nom = data.get("default")
        if default_nom is None or default_nom not in self.capcals:
            default_nom = next(iter(self.capcals))
        self.active_nom = default_nom

    @property
    def active(self):
        return self.capcals[self.active_nom]

    def noms(self):
        return list(self.capcals.keys())

    def set_active(self, nom):
        if nom not in self.capcals:
            raise KeyError(f"Capçal '{nom}' no existeix. Disponibles: {self.noms()}")
        self.active_nom = nom

    # Aplica el capçal actiu al robot: canvia la peça 'capcal' pel seu dibuix, mou
    # 'tcp_joint' al TCP del capçal i canvia les formes de col·lisió d'aquesta peça.
    # Necessita que el URDF tingui el link 'capcal' i el joint 'tcp_joint'.
    def apply_to(self, robot, prims_by_link):

        cap = self.active

        if "capcal" not in robot.links:
            raise KeyError("El URDF no té cap link anomenat 'capcal'. ")

        robot.links["capcal"] = Link(
            name="capcal", mesh=cap.mesh, visual_xyz=np.zeros(3), visual_rpy=cap.visual_rpy
        )

        if "tcp_joint" not in robot.joints:
            raise KeyError("El URDF no té cap joint anomenat 'tcp_joint'. ")

        tcp_j = robot.joints["tcp_joint"]
        new_xyz = tuple(float(v) for v in cap.tcp_offset)
        robot.joints["tcp_joint"] = _replace_xyz(tcp_j, new_xyz)

        new_prims = []
        for entry in cap.collisions:
            entry_with_link = dict(entry)
            entry_with_link["link"] = "capcal"
            new_prims.append(_convert_to_primitive(entry_with_link))

        prims_by_link["capcal"] = new_prims

        return robot, prims_by_link


def _replace_xyz(joint, new_xyz):
    from dataclasses import replace

    return replace(joint, xyz=new_xyz)
