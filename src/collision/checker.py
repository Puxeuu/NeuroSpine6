# Detecció d'autocol·lisions del braç: mira si algun tros del robot s'acosta massa a un
# altre.

import fcl
from src.kinematics.forward import forward_kinematics

# Parelles de peces veïnes. Es toquen sempre perquè són unides per una articulació, així
# que no es compten com a col·lisió.
ADJACENT_PAIRS = {
    ("world", "base_link"),
    ("base_link", "arm1"),
    ("arm1", "arm2"),
    ("arm2", "arm3"),
    ("arm3", "arm4"),
    ("arm4", "arm5"),
    ("arm5", "capcal"),
    ("capcal", "tcp_link"),
}


# Calcula amb la cinemàtica directa on queda cada peça, col·loca les seves formes al món
# i, per a cada parella que no sigui de la mateixa peça ni veïna, calcula la distància
# amb FCL. Si és inferior al marge (5 mm per defecte), es compta com a col·lisió.
# Retorna si n'hi ha i quines parelles.
def check_collisions_with_margin(robot, q, prims_by_link, margin=0.005):

    poses = forward_kinematics(robot, q)

    world_objects = []
    for link_name, link_prims in prims_by_link.items():
        if link_name not in poses:
            continue
        T_link = poses[link_name]
        for p in link_prims:
            T_world = T_link @ p.T_local
            tf = fcl.Transform(T_world[:3, :3], T_world[:3, 3])
            obj = fcl.CollisionObject(p.fcl_object, tf)
            world_objects.append((link_name, obj))

    violations = []
    n = len(world_objects)
    dist_request = fcl.DistanceRequest()

    for i in range(n):
        link_i, obj_i = world_objects[i]
        for j in range(i + 1, n):
            link_j, obj_j = world_objects[j]

            if link_i == link_j:
                continue
            if (link_i, link_j) in ADJACENT_PAIRS or (link_j, link_i) in ADJACENT_PAIRS:
                continue

            dist_result = fcl.DistanceResult()
            dist = fcl.distance(obj_i, obj_j, dist_request, dist_result)

            if dist < margin:
                violations.append((link_i, link_j))

    return len(violations) > 0, violations
