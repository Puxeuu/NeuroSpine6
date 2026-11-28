# Lectura de config/motor_config.yaml: la velocitat del port sèrie i, per a cada motor, el
# seu número, el sentit, el zero i el corrent i la velocitat per defecte.

import yaml
from dataclasses import dataclass
from typing import List


# La configuració d'un motor. direction és 1 o -1 segons si el motor gira en el mateix
# sentit que l'articulació. zero_offset_counts és el valor de l'encoder quan
# l'articulació és a zero. current_limit_mA és el límit que es mostra al gràfic de
# corrents, i els valors per defecte de corrent (mA) i velocitat (compts) es fan servir en
# enviar ordres de posició.
@dataclass
class JointMotorConfig:
    joint_name: str
    motor_id: int
    gear_ratio: float
    encoder_counts_per_rev: int
    direction: int
    zero_offset_counts: int
    current_limit_mA: int
    default_velocity_counts: int
    default_current_mA: int


@dataclass
class MotorConfig:
    baudrate: int
    joints: List[JointMotorConfig]

    @property
    def motor_ids(self) -> List[int]:
        return [j.motor_id for j in self.joints]


# Llegeix el YAML i crea un objecte per cada motor.
def load_motor_config(yaml_path: str) -> MotorConfig:
    with open(yaml_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)

    joints = [JointMotorConfig(**j) for j in data["joints"]]
    return MotorConfig(baudrate=data["baudrate"], joints=joints)
