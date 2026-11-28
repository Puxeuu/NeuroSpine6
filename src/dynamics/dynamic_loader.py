# Prepara les dades que necessita el càlcul de gravetat: masses, centres de massa,
# constants de parell dels motors, fricció i vector de gravetat. Tot ve del URDF carregat
# per urdf_loader.

import numpy as np
from dataclasses import dataclass
from typing import Dict


# LinkParams (una peça amb massa), MotorDynamics (motor de cada
# articulació) i DynamicParams (tot junt).
@dataclass
class LinkParams:
    name: str
    mass: float
    com: np.ndarray


@dataclass
class MotorDynamics:
    joint_name: str
    kt: float


@dataclass
class DynamicParams:
    gravity: np.ndarray
    links: Dict[str, LinkParams]
    motors: Dict[str, MotorDynamics]
    friction: Dict[str, float]


# Construeix DynamicParams a partir d'un Robot. Les peces sense massa es deixen fora.
def build_dynamic_params(robot) -> DynamicParams:

    links = {}
    for link_name, link in robot.links.items():
        if link.inertial is None:
            continue
        links[link_name] = LinkParams(
            name=link_name, mass=link.inertial.mass, com=link.inertial.com
        )

    motors = {}
    for joint_name, motor_spec in robot.motors.items():
        motors[joint_name] = MotorDynamics(joint_name=joint_name, kt=motor_spec.kt)

    friction = dict(robot.friction)

    gravity = np.asarray(robot.gravity, dtype=float)

    return DynamicParams(gravity=gravity, links=links, motors=motors, friction=friction)


# Drecera: carrega el URDF i en treu els paràmetres directament.
def load_dynamic_params(urdf_path: str) -> DynamicParams:

    from src.model.urdf_loader import load_urdf

    robot = load_urdf(urdf_path)
    return build_dynamic_params(robot)
