# Funcions per carregar i canviar els capçals (les eines de la punta: bola, punxó,
# broca) al visor. Estan en un fitxer a part perquè el visor només n'ha de cridar dues.
# La definició de cada capçal és a config/capcals.yaml i la lògica de canvi de URDF és a
# src/model/capcal_manager.py.

import os

from src.model.capcal_manager import CapcalManager
from src.math.transforms import Rx, Ry, Rz, make_T
from src.kinematics.forward import forward_kinematics


# En arrencar el visor: carrega els capçals del YAML i aplica l'actiu al robot i a les
# formes de col·lisió.
def capcal_manager_init(viewer):
    ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    viewer.capcal_manager = CapcalManager(
        yaml_path=os.path.join(ROOT, "config", "capcals.yaml"),
        config_root=os.path.join(ROOT, "config"),
    )
    viewer.capcal_manager.apply_to(viewer.robot, viewer.prims)

    print(f"[capcals] Carregats: {viewer.capcal_manager.noms()}")
    print(f"[capcals] Actiu:     {viewer.capcal_manager.active_nom}")


# Canvia de capçal: aplica el nou al model, treu el dibuix 3D de l'anterior, carrega
# l'STL del nou (amb el seu color i posició visual), refà les posicions del robot, posa
# l'objectiu a la punta nova (que està en un altre lloc) i mou la triada de la punta.
def set_capcal(viewer, nom):
    import pyvista as pv

    ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    viewer.capcal_manager.set_active(nom)
    viewer.capcal_manager.apply_to(viewer.robot, viewer.prims)
    cap = viewer.capcal_manager.active

    if "capcal" in viewer.stl_actors:
        viewer.plotter.remove_actor(viewer.stl_actors["capcal"])

    link = viewer.robot.links["capcal"]
    mesh_path = os.path.join(ROOT, "config", link.mesh)

    if not os.path.exists(mesh_path):
        print(f"[capcals] AVÍS: no trobo el STL {mesh_path}")
        return

    mesh = pv.read(mesh_path)
    R_vis = Rz(link.visual_rpy[2]) @ Ry(link.visual_rpy[1]) @ Rx(link.visual_rpy[0])
    T_vis = make_T(R_vis, link.visual_xyz)
    mesh.transform(T_vis, inplace=True)

    actor = viewer.plotter.add_mesh(
        mesh,
        color=cap.color,
        smooth_shading=False,
        specular=0.4,
        specular_power=10,
        ambient=0.25,
        diffuse=0.75,
    )
    actor.user_matrix = viewer.poses["capcal"]
    viewer.stl_actors["capcal"] = actor

    viewer.poses = forward_kinematics(viewer.robot, viewer.q)

    if hasattr(viewer, "sync_target_to_current"):
        try:
            viewer.sync_target_to_current()
        except Exception as e:
            print(f"[capcals] error sync target: {e}")

    for actor_ in viewer.tip_actors:
        actor_.user_matrix = viewer.poses["tcp_link"]

    viewer.plotter.update()
    print(f"[capcals] Actiu ara: {cap.nom} (TCP a {cap.tcp_offset[0]*1000:.1f} mm)")
