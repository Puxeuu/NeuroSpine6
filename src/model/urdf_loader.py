# Lectura del fitxer URDF del robot (config/cobot.urdf, i el del mando) i conversió a
# objectes de Python. El URDF és un XML amb les peces (links), les articulacions
# (joints) i les seves mides, límits i masses. A més de les etiquetes estàndard, aquest
# URDF té tres etiquetes pròpies: motor (constant de parell), friction (fricció de cada
# articulació) i gravity.

from dataclasses import dataclass, field
from typing import Optional, Dict
import xml.etree.ElementTree as ET
import numpy as np


# Les classes següents són simples contenidors de dades. InertialParams guarda la massa
# i el centre de massa d'una peça; Link és una peça amb el seu dibuix 3D; Joint és una
# articulació amb la peça pare i la filla, on està muntada i el seu eix; MotorSpec és el
# motor d'una articulació (la seva constant de parell); Robot ho agrupa tot.
@dataclass
class InertialParams:
    mass: float = 0.0
    com: np.ndarray = None

    def __post_init__(self):
        if self.com is None:
            self.com = np.zeros(3)


@dataclass
class Link:
    name: str
    mesh: Optional[str] = None
    visual_xyz: np.ndarray = None
    visual_rpy: np.ndarray = None
    inertial: Optional[InertialParams] = None

    def __post_init__(self):
        if self.visual_xyz is None:
            self.visual_xyz = np.zeros(3)
        if self.visual_rpy is None:
            self.visual_rpy = np.zeros(3)


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    type: str
    xyz: tuple
    rpy: tuple
    axis: tuple


@dataclass
class MotorSpec:
    joint_name: str
    kt: float = 0.0


@dataclass
class Robot:
    name: str
    links: dict
    joints: dict
    motors: Dict[str, MotorSpec] = field(default_factory=dict)
    friction: Dict[str, float] = field(default_factory=dict)
    gravity: np.ndarray = None

    def __post_init__(self):
        if self.gravity is None:
            self.gravity = np.array([0.0, 0.0, -9.81])


# Llegeix la massa i el centre de massa d'una peça. Si la peça no té massa, retorna None.
def _parse_inertial(xml_link):
    inertial = xml_link.find("inertial")
    if inertial is None:
        return None

    mass_tag = inertial.find("mass")
    mass = float(mass_tag.attrib["value"]) if mass_tag is not None else 0.0

    com = np.zeros(3)
    origin = inertial.find("origin")
    if origin is not None and "xyz" in origin.attrib:
        com = np.array(list(map(float, origin.attrib["xyz"].split())))

    if mass == 0.0:
        return None

    return InertialParams(mass=mass, com=com)


# Primer es llegeixen les peces (amb el fitxer del dibuix i la seva posició visual),
# després les articulacions (posició i orientació de muntatge i eix) i, per
# últim, les etiquetes pròpies: motors, fricció i gravetat. Si una articulació no indica
# eix, se suposa Z.
def load_urdf(filename):
    tree = ET.parse(filename)
    root = tree.getroot()

    robot = Robot(name=root.attrib["name"], links={}, joints={})

    for xml_link in root.findall("link"):
        name = xml_link.attrib["name"]
        mesh = None
        visual_xyz = np.zeros(3)
        visual_rpy = np.zeros(3)

        visual = xml_link.find("visual")
        if visual is not None:

            geometry = visual.find("geometry")
            if geometry is not None:
                mesh_tag = geometry.find("mesh")
                if mesh_tag is not None:
                    mesh = mesh_tag.attrib["filename"]

            origin = visual.find("origin")
            if origin is not None:
                if "xyz" in origin.attrib:
                    visual_xyz = np.array(list(map(float, origin.attrib["xyz"].split())))
                if "rpy" in origin.attrib:
                    visual_rpy = np.array(list(map(float, origin.attrib["rpy"].split())))

        inertial = _parse_inertial(xml_link)

        robot.links[name] = Link(
            name=name, mesh=mesh, visual_xyz=visual_xyz, visual_rpy=visual_rpy, inertial=inertial
        )

    for xml_joint in root.findall("joint"):

        origin = xml_joint.find("origin")
        if origin is not None:
            xyz = tuple(map(float, origin.attrib["xyz"].split()))
            rpy = tuple(map(float, origin.attrib["rpy"].split()))
        else:
            xyz = (0.0, 0.0, 0.0)
            rpy = (0.0, 0.0, 0.0)

        axis = (0.0, 0.0, 1.0)
        axis_tag = xml_joint.find("axis")
        if axis_tag is not None:
            axis = tuple(map(float, axis_tag.attrib["xyz"].split()))

        joint = Joint(
            name=xml_joint.attrib["name"],
            parent=xml_joint.find("parent").attrib["link"],
            child=xml_joint.find("child").attrib["link"],
            type=xml_joint.attrib["type"],
            xyz=xyz,
            rpy=rpy,
            axis=axis,
        )
        robot.joints[joint.name] = joint

    for xml_motor in root.findall("motor"):
        joint_name = xml_motor.attrib["joint"]
        robot.motors[joint_name] = MotorSpec(
            joint_name=joint_name, kt=float(xml_motor.attrib.get("kt", 0.0))
        )

    for xml_fric in root.findall("friction"):
        joint_name = xml_fric.attrib["joint"]
        robot.friction[joint_name] = float(xml_fric.attrib.get("torque_Nm", 0.0))

    gravity_tag = root.find("gravity")
    if gravity_tag is not None and "xyz" in gravity_tag.attrib:
        robot.gravity = np.array(list(map(float, gravity_tag.attrib["xyz"].split())))

    return robot
