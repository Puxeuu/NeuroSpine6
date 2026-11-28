# Pantalla de Registre: serveix per dir al programa on és cada vèrtebra real respecte al
# robot, per vèrtebra. Té quatre fases, que es veuen a dalt: (1) Marcar: es clica sobre
# la malla 3D de la vèrtebra (almenys 6 punts, MIN_POINTS); (2) Palpar: es toca cada
# punt real de la vèrtebra amb la punta del robot i es prem Captura, que desa la posició
# de la punta en mm; (3) Calcular: amb Kabsch i ICP (registration/kabsch.py) es calcula
# la transformació del model al robot, es mostra l'error RMSE i es valora; amb el botó
# Aplicar s'envia a la pantalla del robot; (4) Verificar: es marquen sobre el model unes
# marques de control (C1, C2...) que no han intervingut en el càlcul, es toquen amb la
# punta i es mesura l'error real, que es desa a un CSV. Cada vèrtebra té el seu propi
# registre, que es desa automàticament a registres.json de la carpeta del pacient. Els
# fitxers de les vèrtebres (Vertebra_T11.stl, Vertebra_T12_L1.stl, Vertebra_L2.stl)
# es diuen com es mostren a la pantalla: T11, T12 · L1 (fusionades) i L2.

import os
import csv
import numpy as np

import pyvista as pv
from pyvistaqt import QtInteractor
import vtk

from qtpy import QtWidgets, QtCore
from qtpy.QtCore import Qt

from ..theme import (
    C_BG_WINDOW,
    C_PANEL,
    C_PANEL_ALT,
    C_BORDER,
    C_BORDER_STRONG,
    C_TEXT,
    C_TEXT_DIM,
    C_TEXT_MUTED,
)
from ..registration.state import RegistrationState, MIN_POINTS, MultiVertebraRegistry

_HERE = os.path.dirname(os.path.abspath(__file__))
_PROJECT_ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))

# Els fitxers de vèrtebra són a la carpeta vertebres_meshes del pacient i es diuen
# Vertebra_<codi>.stl. NOM_VERTEBRA dona el nom que es veu a la pantalla per a cada codi.
VERTEBRA_PREFIX = "Vertebra_"
VERTEBRA_SUFFIX = ".stl"
NOM_VERTEBRA = {"T11": "T11", "T12_L1": "T12 · L1", "L2": "L2"}


# Nom que es mostra d'una vèrtebra.
def nom_vertebra(code):
    return NOM_VERTEBRA.get(code, code)


vtk.vtkObject.GlobalWarningDisplayOff()
os.environ["VTK_SILENCE_GET_WINDOW_INFO_ERRORS"] = "1"


# Colors dels punts segons l'estat (pendent, capturat, actiu i de control), noms de les
# quatre fases, text de la valoració i columnes del CSV de verificació.
FONT_MONO = "Menlo, 'SF Mono', monospace"
C_BONE = (200, 200, 204)
COLOR_PENDENT = "#3a3a3c"
COLOR_CAPTURAT = "#8e8e93"
COLOR_ACTIU = "#ffffff"
COLOR_CONTROL = "#1c1c1e"

PHASE_NAMES = ("Marcar", "Palpar", "Calcular", "Verificar")
VERDICT_TEXT = {
    "safe": "Excel·lent",
    "warn": "Acceptable",
    "danger": "Insuficient, cal repetir-lo",
    "muted": "",
}

VERIFICATION_CSV = "verificacio_registre.csv"
VERIFICATION_HEADER = [
    "data_hora",
    "vertebra",
    "registre",
    "n_punts",
    "rmse_kabsch_mm",
    "rmse_icp_mm",
    "marca",
    "x_model_mm",
    "y_model_mm",
    "z_model_mm",
    "x_previst_mm",
    "y_previst_mm",
    "z_previst_mm",
    "x_tcp_mm",
    "y_tcp_mm",
    "z_tcp_mm",
    "dx_mm",
    "dy_mm",
    "dz_mm",
    "error_mm",
]


# Full d'estil propi d'aquesta pantalla.
def _local_stylesheet():
    return f"""
        QWidget {{ font-size: 12px; background-color: transparent; }}
        QDialog {{ background-color: {C_PANEL}; }}
        QLabel {{ background: transparent; border: none; color: {C_TEXT}; }}
        QLabel#Title {{ font-size: 13px; font-weight: 600; }}
        QLabel#Big {{ font-size: 20px; font-weight: 600; }}
        QLabel#Dim {{ color: {C_TEXT_DIM}; font-size: 11px; }}
        QLabel#Muted {{ color: {C_TEXT_MUTED}; font-size: 11px; }}
        QLabel#Mono {{ font-family: {FONT_MONO}; font-size: 12px; }}
        QLabel#MonoDim {{ font-family: {FONT_MONO}; font-size: 11px; color: {C_TEXT_DIM}; }}
        QLabel#Metric {{ font-size: 30px; font-weight: 300; }}
        QLabel#Step {{ color: {C_TEXT_MUTED}; font-size: 12px; padding: 0 6px; }}
        QLabel#StepOn {{ color: {C_TEXT}; font-size: 12px; font-weight: 600; padding: 0 6px; }}

        QFrame#Side {{
            background-color: {C_PANEL};
            border: none;
            border-radius: 10px;
        }}
        QFrame#View {{
            background-color: {C_BG_WINDOW};
            border: 1px solid {C_BORDER};
            border-radius: 10px;
        }}
        QFrame#Rule {{ background-color: {C_BORDER}; border: none; }}

        QPushButton {{
            background-color: transparent;
            color: {C_TEXT};
            border: 1px solid {C_BORDER_STRONG};
            border-radius: 6px;
            padding: 5px 12px;
            font-size: 12px;
            font-weight: 400;
        }}
        QPushButton:hover    {{ background-color: {C_PANEL_ALT}; border: 1px solid {C_BORDER_STRONG}; }}
        QPushButton:pressed  {{ background-color: {C_BORDER_STRONG}; }}
        QPushButton:disabled {{ color: {C_TEXT_MUTED}; border: 1px solid {C_BORDER}; background-color: transparent; }}
        QPushButton#Primary {{
            background-color: #f5f5f7;
            color: #000000;
            border: none;
            font-weight: 600;
            padding: 8px 14px;
        }}
        QPushButton#Primary:hover    {{ background-color: #ffffff; }}
        QPushButton#Primary:pressed  {{ background-color: #d1d1d6; }}
        QPushButton#Primary:disabled {{ background-color: {C_BORDER_STRONG}; color: {C_TEXT_MUTED}; }}

        QComboBox {{
            background-color: transparent;
            color: {C_TEXT};
            border: 1px solid {C_BORDER_STRONG};
            border-radius: 6px;
            padding: 4px 10px;
            font-size: 12px;
        }}
        QComboBox:hover {{ border: 1px solid #5a5a5e; }}
        QComboBox::drop-down {{ border: none; }}
        QComboBox QAbstractItemView {{
            background-color: {C_PANEL_ALT};
            border: 1px solid {C_BORDER_STRONG};
            selection-background-color: {C_BORDER_STRONG};
            selection-color: {C_TEXT};
            color: {C_TEXT};
        }}

        QListWidget {{
            background-color: transparent;
            border: none;
            padding: 0;
            font-family: {FONT_MONO};
            font-size: 11px;
        }}
        QListWidget::item {{
            color: {C_TEXT_DIM};
            padding: 6px 8px;
            border: none;
            border-radius: 5px;
        }}
        QListWidget::item:hover    {{ background-color: #202022; }}
        QListWidget::item:selected {{ background-color: {C_PANEL_ALT}; color: {C_TEXT}; border: none; }}
    """


# Crea una etiqueta amb un estil donat pel nom.
def _label(text, name=None, wrap=False, align=None):
    lbl = QtWidgets.QLabel(text)
    if name:
        lbl.setObjectName(name)
    if wrap:
        lbl.setWordWrap(True)
    if align is not None:
        lbl.setAlignment(align)
    return lbl


# Activa la selecció de punts sobre la superfície de la malla; callback rep el punt clicat.
def _enable_picking(plotter, callback):
    plotter.enable_point_picking(
        callback=callback,
        picker="cell",
        show_message=False,
        show_point=False,
        left_clicking=False,
        tolerance=0.01,
        font_size=12,
    )


# Treu un actor d'un visor; si ja no hi és, no passa res.
def _rm(plotter, actor):
    try:
        plotter.remove_actor(actor)
    except Exception:
        pass


# Treu de l'escena tots els actors d'aquests diccionaris i els buida.
def _clear(plotter, *dicts):
    for d in dicts:
        for actor in list(d.values()):
            _rm(plotter, actor)
        d.clear()


# Línia separadora.
def _rule():
    r = QtWidgets.QFrame()
    r.setObjectName("Rule")
    r.setFixedHeight(1)
    return r


# Format de tres coordenades en mm.
def _fmt_xyz(v):
    return f"{v[0]:7.1f} {v[1]:7.1f} {v[2]:7.1f}"


# Emet registrationUpdated quan el registre s'aplica al robot.
class RegistrationWorkspace(QtWidgets.QWidget):
    registrationUpdated = QtCore.Signal(bool)

    # Llegeix els registres ja desats, descobreix les vèrtebres de la carpeta, tria la
    # vèrtebra inicial, carrega la seva malla i munta les quatre fases. Un temporitzador
    # de 200 ms actualitza la posició de la punta mentre es palpa o es verifica.
    def __init__(self, pacient_dir=None, robot_workspace=None, parent=None):
        super().__init__(parent)
        self.pacient_dir = pacient_dir
        self.robot_workspace = robot_workspace

        self.vertebres = {}
        self.registry = MultiVertebraRegistry(self._registry_json_path())
        self.registry.load()
        self.state = None

        self.current_phase = 1
        self.active_idx = None

        self.vertebra_mesh = None
        self._landmark_actors = {}
        self._landmark_label_actors = {}
        self._vertebra_actor = None

        self.setObjectName("RegistrationWorkspace")
        self.setAttribute(Qt.WA_StyledBackground, True)
        self.setStyleSheet(
            f"QWidget#RegistrationWorkspace {{ background-color: {C_BG_WINDOW}; }}"
            + _local_stylesheet()
        )

        self._discover_vertebres()
        initial_code = self._initial_vertebra_code()
        if initial_code is not None:
            self.state = self.registry.select(initial_code)
            self._load_active_vertebra()
        else:
            self.state = RegistrationState()

        self._build_ui()
        self._redraw_all_landmarks()
        self._show_phase(1)

        self._tcp_timer = QtCore.QTimer(self)
        self._tcp_timer.timeout.connect(self._refresh_tcp_display)
        self._tcp_timer.start(200)

    # Carpeta de les vèrtebres del pacient.
    def _vertebres_dir(self):
        if not self.pacient_dir:
            return None
        return os.path.join(self.pacient_dir, "vertebres_meshes")

    # Fitxer on es desen els registres del pacient.
    def _registry_json_path(self):
        if not self.pacient_dir:
            return None
        return os.path.join(self.pacient_dir, "registres.json")

    # Llista els fitxers Vertebra_*.stl i en treu el codi.
    def _discover_vertebres(self):
        self.vertebres = {}
        folder = self._vertebres_dir()
        if not folder or not os.path.isdir(folder):
            print(f"[registration] carpeta de vèrtebres no trobada: {folder}")
            return
        for fname in sorted(os.listdir(folder)):
            if not fname.startswith(VERTEBRA_PREFIX):
                continue
            if not fname.lower().endswith(VERTEBRA_SUFFIX):
                continue
            code = fname[len(VERTEBRA_PREFIX) : -len(VERTEBRA_SUFFIX)]
            if not code:
                continue
            self.vertebres[code] = os.path.join(folder, fname)
        print(f"[registration] vèrtebres descobertes: {list(self.vertebres.keys())}")

    # Vèrtebra amb què s'obre la pantalla: l'última activa, o si no, la primera per
    # ordre alfabètic.
    def _initial_vertebra_code(self):
        active = self.registry.active_name()
        if active and active in self.vertebres:
            return active
        if self.vertebres:
            return sorted(self.vertebres.keys())[0]
        return None

    # Carrega la malla STL de la vèrtebra activa, neteja i la triangula.
    def _load_active_vertebra(self):
        name = self.registry.active_name()
        self.vertebra_mesh = None
        if name is None or name not in self.vertebres:
            return
        stl_path = self.vertebres[name]
        try:
            mesh = pv.read(stl_path).clean().triangulate()
            self.vertebra_mesh = mesh
            print(
                f"[registration] Vèrtebra '{name}' carregada: "
                f"{mesh.n_points} vèrtexs, {mesh.n_cells} triangles"
            )
        except Exception as e:
            print(f"[registration] Error carregant STL {stl_path}: {e}")

    # Munta la barra de dalt i les quatre fases en una pila.
    def _build_ui(self):
        outer = QtWidgets.QVBoxLayout(self)
        outer.setContentsMargins(16, 12, 16, 16)
        outer.setSpacing(12)

        outer.addWidget(self._build_top_bar())

        self.stack = QtWidgets.QStackedWidget()
        self.stack.addWidget(self._build_phase1())
        self.stack.addWidget(self._build_phase2())
        self.stack.addWidget(self._build_phase3())
        self.stack.addWidget(self._build_phase4())
        outer.addWidget(self.stack, 1)

    # Barra de dalt: selector de vèrtebra, quantes estan registrades, les quatre fases,
    # Desa, Reinicia, Anterior i Següent.
    def _build_top_bar(self):
        bar = QtWidgets.QWidget()
        bar.setFixedHeight(36)
        h = QtWidgets.QHBoxLayout(bar)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(8)

        self.vertebra_combo = QtWidgets.QComboBox()
        self.vertebra_combo.setMinimumWidth(180)
        self._refresh_vertebra_combo()
        self.vertebra_combo.currentIndexChanged.connect(self._on_vertebra_selected)
        h.addWidget(self.vertebra_combo)

        self.vertebra_status_lbl = _label("", "Dim")
        h.addWidget(self.vertebra_status_lbl)

        h.addStretch(1)

        self.phase_pills = []
        for i, name in enumerate(PHASE_NAMES):
            step = _label(f"{i + 1}  {name}", "Step")
            h.addWidget(step)
            self.phase_pills.append(step)

        h.addStretch(1)

        self.btn_save_all = QtWidgets.QPushButton("Desa")
        self.btn_save_all.clicked.connect(self._on_save_registry)
        h.addWidget(self.btn_save_all)

        self.btn_reset_current = QtWidgets.QPushButton("Reinicia")
        self.btn_reset_current.clicked.connect(self._on_reset_current_vertebra)
        h.addWidget(self.btn_reset_current)

        h.addSpacing(12)

        self.btn_prev = QtWidgets.QPushButton("Anterior")
        self.btn_next = QtWidgets.QPushButton("Següent")
        self.btn_next.setObjectName("Primary")
        self.btn_prev.clicked.connect(self._on_prev_phase)
        self.btn_next.clicked.connect(self._on_next_phase)
        h.addWidget(self.btn_prev)
        h.addWidget(self.btn_next)

        self._refresh_vertebra_status_label()
        return bar

    # Omple el selector amb les vèrtebres ordenades de dalt a baix, i amb 'registrada' o
    # 'en curs' segons l'estat.
    def _refresh_vertebra_combo(self):
        self.vertebra_combo.blockSignals(True)
        self.vertebra_combo.clear()
        if not self.vertebres:
            self.vertebra_combo.addItem("Cap vèrtebra")
            self.vertebra_combo.setEnabled(False)
        else:
            self.vertebra_combo.setEnabled(True)
            active = self.registry.active_name()
            for i, code in enumerate(
                sorted(
                    self.vertebres.keys(),
                    key=lambda c: (list(NOM_VERTEBRA).index(c) if c in NOM_VERTEBRA else 99, c),
                )
            ):
                status = self._vertebra_status_text(code)
                self.vertebra_combo.addItem(
                    f"{nom_vertebra(code)}   {status}" if status else nom_vertebra(code), code
                )
                if code == active:
                    self.vertebra_combo.setCurrentIndex(i)
        self.vertebra_combo.blockSignals(False)

    # Estat d'una vèrtebra: registrada si té transformació, en curs si té punts, o buit.
    def _vertebra_status_text(self, code):
        if code not in self.registry:
            return ""
        st = self.registry[code]
        if st.has_valid_matrix():
            return "registrada"
        if st.n_landmarks() > 0 or st.n_captured() > 0:
            return "en curs"
        return ""

    # Mostra quantes vèrtebres estan registrades del total.
    def _refresh_vertebra_status_label(self):
        total = len(self.vertebres)
        done = len(
            [
                c
                for c in self.vertebres
                if c in self.registry and self.registry[c].has_valid_matrix()
            ]
        )
        if total == 0:
            self.vertebra_status_lbl.setText("")
        else:
            self.vertebra_status_lbl.setText(f"{done} de {total} registrades")

    # Canvi de vèrtebra: es tria el seu estat, es carrega la malla, es refan les escenes
    # i es torna a la fase 1.
    def _on_vertebra_selected(self, idx):
        code = self.vertebra_combo.itemData(idx)
        if not code:
            return
        if code == self.registry.active_name():
            return
        self.state = self.registry.select(code)
        self._load_active_vertebra()
        self.active_idx = None
        self._rebuild_vertebra_scene()
        self._show_phase(1)
        self._refresh_vertebra_status_label()

    # Refà l'escena de la fase 1 (i les de la 2 i la 4) amb la vèrtebra i els punts
    # actuals.
    def _rebuild_vertebra_scene(self):
        _clear(self.plotter, self._landmark_actors, self._landmark_label_actors)
        if self._vertebra_actor is not None:
            _rm(self.plotter, self._vertebra_actor)
            self._vertebra_actor = None
        try:
            self.plotter.disable_picking()
        except Exception:
            pass
        self._setup_3d_scene()
        if self.state is not None:
            for idx in range(self.state.n_landmarks()):
                self._draw_landmark_3d(idx)
        try:
            self.plotter.render()
        except Exception:
            pass

        if hasattr(self, "plotter_p2"):
            self._rebuild_p2_scene()
        if hasattr(self, "plotter_p4"):
            self._rebuild_p4_scene()

    # Refà l'escena de la fase 2.
    def _rebuild_p2_scene(self):
        if not hasattr(self, "plotter_p2"):
            return
        if self._p2_actors.get("vertebra") is not None:
            _rm(self.plotter_p2, self._p2_actors["vertebra"])
            self._p2_actors["vertebra"] = None
        _clear(self.plotter_p2, self._p2_actors["landmarks"], self._p2_actors["labels"])
        try:
            self.plotter_p2.remove_all_lights()
        except Exception:
            pass
        self._setup_p2_scene()
        if self.state is not None and self.state.n_landmarks() > 0:
            self._p2_redraw_landmarks()
        try:
            self.plotter_p2.render()
        except Exception:
            pass

    # Botó Desa: escriu els registres de totes les vèrtebres.
    def _on_save_registry(self):
        try:
            path = self.registry.save()
            QtWidgets.QMessageBox.information(
                self, "Desat", f"{len(self.registry.names())} registres desats a\n{path}"
            )
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Error", f"No s'ha pogut desar: {e}")

    # Botó Reinicia: després de confirmar-ho, esborra els punts, les captures i el
    # registre de la vèrtebra actual.
    def _on_reset_current_vertebra(self):
        if self.state is None:
            return
        name = self.registry.active_name()
        reply = QtWidgets.QMessageBox.question(
            self,
            "Reiniciar",
            f"Vols esborrar els punts, les captures i el registre de {nom_vertebra(name)}?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
        )
        if reply != QtWidgets.QMessageBox.Yes:
            return
        self.registry._states[name] = RegistrationState()
        self.state = self.registry._states[name]
        self.active_idx = None
        self._rebuild_vertebra_scene()
        self._show_phase(1)
        self._refresh_vertebra_combo()
        self._refresh_vertebra_status_label()

    # Panell lateral d'una fase.
    def _make_side(self, width):
        side = QtWidgets.QFrame()
        side.setObjectName("Side")
        side.setFixedWidth(width)
        v = QtWidgets.QVBoxLayout(side)
        v.setContentsMargins(16, 16, 16, 16)
        v.setSpacing(10)
        return side, v

    # Visor 3D d'una fase.
    def _make_view(self):
        frame = QtWidgets.QFrame()
        frame.setObjectName("View")
        v = QtWidgets.QVBoxLayout(frame)
        v.setContentsMargins(1, 1, 1, 1)
        v.setSpacing(0)
        plotter = QtInteractor(frame)
        plotter.set_background(C_BG_WINDOW)
        v.addWidget(plotter.interactor, 1)
        return frame, plotter

    # Capçalera d'una llista, amb el comptador.
    def _list_header(self, layout, title):
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        row.addWidget(_label(title, "Title"))
        row.addStretch(1)
        count = _label("", "Dim")
        row.addWidget(count)
        layout.addLayout(row)
        return count

    # Fase 1: llista de punts i visor 3D on es clica la vèrtebra.
    def _build_phase1(self):
        wrap = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(wrap)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(12)

        left, lv = self._make_side(260)

        self.p1_progress = self._list_header(lv, "Punts")

        lv.addWidget(_label("Clica la vèrtebra per afegir punts.", "Dim", wrap=True))

        self.p1_list = QtWidgets.QListWidget()
        self.p1_list.itemSelectionChanged.connect(self._p1_on_list_selection)
        lv.addWidget(self.p1_list, 1)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        self.p1_btn_delete = QtWidgets.QPushButton("Esborra")
        self.p1_btn_delete.clicked.connect(self._p1_on_delete)
        row.addWidget(self.p1_btn_delete)
        self.p1_btn_reset = QtWidgets.QPushButton("Esborra-ho tot")
        self.p1_btn_reset.clicked.connect(self._p1_on_reset)
        row.addWidget(self.p1_btn_reset)
        lv.addLayout(row)

        h.addWidget(left)

        center, self.plotter = self._make_view()
        h.addWidget(center, 1)

        self._setup_3d_scene()

        return wrap

    # Dibuixa la malla de la vèrtebra en gris, amb una llum que segueix la càmera.
    def _add_bone(self, plotter, pickable):
        plotter.add_light(pv.Light(light_type="headlight", color="white", intensity=0.55))
        actor = plotter.add_mesh(
            self.vertebra_mesh,
            color=C_BONE,
            opacity=1.0,
            smooth_shading=True,
            specular=0.0,
            specular_power=1,
            ambient=0.6,
            diffuse=0.5,
            show_edges=False,
            pickable=pickable,
        )
        plotter.reset_camera()
        return actor

    # Etiqueta de text enganxada a un punt 3D.
    def _add_label(self, plotter, point, text, name):
        return plotter.add_point_labels(
            np.array([point]),
            [text],
            font_size=11,
            point_size=1,
            show_points=False,
            text_color="#ffffff",
            shape=None,
            shadow=True,
            always_visible=True,
            name=name,
        )

    # Prepara la fase 1: llums, la vèrtebra, i la selecció de punts sobre la superfície.
    def _setup_3d_scene(self):
        if self.vertebra_mesh is None:
            self.plotter.add_text(
                "Cap vèrtebra carregada", position="upper_edge", font_size=11, color="#8e8e93"
            )
            return

        try:
            self.plotter.remove_all_lights()
        except Exception:
            pass

        self._vertebra_actor = self._add_bone(self.plotter, pickable=True)

        _enable_picking(self.plotter, self._on_surface_click)

    # Clic sobre la malla: afegeix un punt (a mm del model), l'activa, el dibuixa i
    # actualitza la llista.
    def _on_surface_click(self, point):
        if point is None:
            return

        x, y, z = float(point[0]), float(point[1]), float(point[2])
        idx = self.state.add_virtual_landmark(x, y, z)
        self.active_idx = idx

        self._draw_landmark_3d(idx)
        self._p1_refresh_list()
        self._update_next_button()
        self.plotter.render()

    # Dibuixa un punt com a esfera i etiqueta, amb el color segons l'estat (activ,
    # capturat o pendent).
    def _draw_landmark_3d(self, idx):
        if idx >= len(self.state.landmarks):
            return
        lm = self.state.landmarks[idx]

        if idx in self._landmark_actors:
            _rm(self.plotter, self._landmark_actors[idx])
        if idx in self._landmark_label_actors:
            _rm(self.plotter, self._landmark_label_actors[idx])

        if idx == self.active_idx:
            color = COLOR_ACTIU
            radius_scale = 1.4
        elif lm.is_captured:
            color = COLOR_CAPTURAT
            radius_scale = 1.0
        else:
            color = COLOR_PENDENT
            radius_scale = 1.0

        radius_mm = 1.2 * radius_scale
        sphere = pv.Sphere(radius=radius_mm, center=lm.virtual)
        actor = self.plotter.add_mesh(
            sphere,
            color=color,
            opacity=1.0,
            smooth_shading=True,
            specular=0.2,
            name=f"lm_sphere_{idx}",
            pickable=False,
        )
        self._landmark_actors[idx] = actor
        self._landmark_label_actors[idx] = self._add_label(
            self.plotter, lm.virtual, lm.name, f"lm_label_{idx}"
        )

    # Torna a dibuixar tots els punts.
    def _redraw_all_landmarks(self):
        _clear(self.plotter, self._landmark_actors, self._landmark_label_actors)

        for idx in range(len(self.state.landmarks)):
            self._draw_landmark_3d(idx)

        self.plotter.render()

    # Actualitza la llista de punts i el comptador (n de 6 mentre falten).
    def _p1_refresh_list(self):
        self.p1_list.blockSignals(True)
        self.p1_list.clear()
        for lm in self.state.landmarks:
            item = QtWidgets.QListWidgetItem(f"{lm.name:<4}{_fmt_xyz(lm.virtual)}")
            self.p1_list.addItem(item)
            if lm.idx == self.active_idx:
                self.p1_list.setCurrentItem(item)
        self.p1_list.blockSignals(False)

        n = self.state.n_landmarks()
        self.p1_progress.setText(f"{n} de {MIN_POINTS}" if n < MIN_POINTS else f"{n}")
        self.p1_btn_delete.setEnabled(n > 0)
        self.p1_btn_reset.setEnabled(n > 0)

    # Canvi del punt actiu.
    def _p1_on_list_selection(self):
        row = self.p1_list.currentRow()
        if row < 0 or row >= len(self.state.landmarks):
            return
        self.active_idx = self.state.landmarks[row].idx
        self._redraw_all_landmarks()

    # Esborra el punt seleccionat.
    def _p1_on_delete(self):
        row = self.p1_list.currentRow()
        if row < 0:
            return
        self.state.remove_landmark(row)
        n = self.state.n_landmarks()
        if n == 0:
            self.active_idx = None
        else:
            self.active_idx = min(row, n - 1)
        self._redraw_all_landmarks()
        self._p1_refresh_list()
        self._update_next_button()

    # Esborra tots els punts, preguntant abans.
    def _p1_on_reset(self):
        resp = QtWidgets.QMessageBox.question(
            self,
            "Esborrar",
            "Vols esborrar tots els punts?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
        )
        if resp != QtWidgets.QMessageBox.Yes:
            return
        self.state.clear_all_landmarks()
        self.active_idx = None
        self._redraw_all_landmarks()
        self._p1_refresh_list()
        self._update_next_button()

    # Fase 2: llista de punts amb la seva captura, quadres amb les coordenades del punt
    # al model, la de la punta actual i la capturada, i el botó Captura.
    def _build_phase2(self):
        wrap = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(wrap)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(12)

        left, lv = self._make_side(260)

        self.p2_progress = self._list_header(lv, "Captures")

        self.p2_list = QtWidgets.QListWidget()
        self.p2_list.itemSelectionChanged.connect(self._p2_on_list_selection)
        lv.addWidget(self.p2_list, 1)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(6)
        self.p2_btn_undo = QtWidgets.QPushButton("Desfés")
        self.p2_btn_undo.clicked.connect(self._p2_on_undo)
        row.addWidget(self.p2_btn_undo)
        self.p2_btn_clear = QtWidgets.QPushButton("Esborra-ho tot")
        self.p2_btn_clear.clicked.connect(self._p2_on_clear_all)
        row.addWidget(self.p2_btn_clear)
        lv.addLayout(row)

        h.addWidget(left)

        center_v, self.plotter_p2 = self._make_view()
        h.addWidget(center_v, 1)

        right, rv = self._make_side(280)
        rv.setSpacing(14)

        self.p2_active_title = _label("", "Big")
        rv.addWidget(self.p2_active_title)

        self.p2_tac_box = self._make_coord_box("Model")
        rv.addWidget(self.p2_tac_box["frame"])

        self.p2_tcp_box = self._make_coord_box("Punta")
        rv.addWidget(self.p2_tcp_box["frame"])

        self.p2_cap_box = self._make_coord_box("Capturat")
        rv.addWidget(self.p2_cap_box["frame"])

        rv.addStretch(1)

        self.p2_robot_status = _label("", "Muted", align=Qt.AlignCenter)
        rv.addWidget(self.p2_robot_status)

        self.p2_btn_capture = QtWidgets.QPushButton("Captura")
        self.p2_btn_capture.setObjectName("Primary")
        self.p2_btn_capture.setFixedHeight(40)
        self.p2_btn_capture.clicked.connect(self._p2_on_capture)
        rv.addWidget(self.p2_btn_capture)

        h.addWidget(right)

        self._p2_actors = {"vertebra": None, "landmarks": {}, "labels": {}}
        self._setup_p2_scene()

        return wrap

    # Escena de la fase 2.
    def _setup_p2_scene(self):
        if self.vertebra_mesh is None:
            return

        try:
            self.plotter_p2.remove_all_lights()
        except Exception:
            pass
        self._p2_actors["vertebra"] = self._add_bone(self.plotter_p2, pickable=False)

    # Dibuixa els punts i les captures de la fase 2.
    def _p2_redraw_landmarks(self):
        if self.vertebra_mesh is None:
            return

        _clear(self.plotter_p2, self._p2_actors["landmarks"], self._p2_actors["labels"])

        for lm in self.state.landmarks:
            if lm.idx == self.active_idx:
                color = COLOR_ACTIU
                radius_mm = 2.4
            elif lm.is_captured:
                color = COLOR_CAPTURAT
                radius_mm = 1.8
            else:
                color = COLOR_PENDENT
                radius_mm = 1.8

            sphere = pv.Sphere(radius=radius_mm, center=lm.virtual)
            actor = self.plotter_p2.add_mesh(
                sphere,
                color=color,
                opacity=1.0,
                smooth_shading=True,
                specular=0.2,
                name=f"p2_lm_{lm.idx}",
                pickable=False,
            )
            self._p2_actors["landmarks"][lm.idx] = actor
            self._p2_actors["labels"][lm.idx] = self._add_label(
                self.plotter_p2, lm.virtual, lm.name, f"p2_lb_{lm.idx}"
            )

        self.plotter_p2.render()

    # Quadre amb tres coordenades.
    def _make_coord_box(self, title):
        frame = QtWidgets.QWidget()
        l = QtWidgets.QVBoxLayout(frame)
        l.setContentsMargins(0, 0, 0, 0)
        l.setSpacing(2)

        cap = _label(title, "Dim")
        l.addWidget(cap)

        val = _label("—", "Mono")
        l.addWidget(val)

        return {"frame": frame, "value": val, "title": cap}

    # Escriu coordenades a un quadre.
    def _set_coord_box(self, box, coords_mm, dim=False):
        if coords_mm is None:
            box["value"].setText("—")
        else:
            box["value"].setText(_fmt_xyz(coords_mm) + "  mm")
        box["value"].setObjectName("MonoDim" if dim else "Mono")
        box["value"].style().unpolish(box["value"])
        box["value"].style().polish(box["value"])

    # Actualitza la fase 2: la llista (amb la posició capturada o un guió), el
    # comptador, el punt actiu, i activa Captura només si el robot és connectat.
    def _p2_refresh(self):
        self.p2_list.blockSignals(True)
        self.p2_list.clear()
        for lm in self.state.landmarks:
            if lm.is_captured:
                text = f"{lm.name:<4}{_fmt_xyz(lm.robot)}"
            else:
                text = f"{lm.name:<4}{'—':>7}"
            item = QtWidgets.QListWidgetItem(text)
            self.p2_list.addItem(item)
            if lm.idx == self.active_idx:
                self.p2_list.setCurrentItem(item)
        self.p2_list.blockSignals(False)

        n_cap = self.state.n_captured()
        n_tot = self.state.n_landmarks()
        self.p2_progress.setText(f"{n_cap} de {n_tot}")
        self.p2_btn_clear.setEnabled(n_cap > 0)

        if self.active_idx is not None and self.active_idx < len(self.state.landmarks):
            lm = self.state.landmarks[self.active_idx]
            self.p2_active_title.setText(lm.name)
            self._set_coord_box(self.p2_tac_box, lm.virtual, dim=True)
            self._set_coord_box(self.p2_cap_box, lm.robot, dim=not lm.is_captured)
            self.p2_btn_undo.setEnabled(lm.is_captured)
        else:
            self.p2_active_title.setText("—")
            self._set_coord_box(self.p2_tac_box, None)
            self._set_coord_box(self.p2_cap_box, None)
            self.p2_btn_undo.setEnabled(False)

        connected = self._robot_connected()
        self.p2_robot_status.setText("" if connected else "Robot desconnectat")
        self.p2_btn_capture.setEnabled(connected and self.active_idx is not None)

        if hasattr(self, "plotter_p2"):
            self._p2_redraw_landmarks()

        self._update_next_button()

    # Canvi del punt actiu a la fase 2.
    def _p2_on_list_selection(self):
        row = self.p2_list.currentRow()
        if 0 <= row < len(self.state.landmarks):
            self.active_idx = row
            self._p2_refresh()

    # Captura: llegeix la posició de la punta (mm) i la desa com a posició robot del
    # punt actiu; després passa al següent punt sense capturar.
    def _p2_on_capture(self):
        if self.active_idx is None:
            return
        tcp = self._read_robot_tcp_mm()
        if tcp is None:
            QtWidgets.QMessageBox.warning(
                self, "Captura", "No es pot llegir la posició de la punta."
            )
            return
        self.state.set_capture(self.active_idx, tcp)

        n = len(self.state.landmarks)
        for i in range(n):
            j = (self.active_idx + 1 + i) % n
            if not self.state.landmarks[j].is_captured:
                self.active_idx = j
                break

        self._p2_refresh()

    # Desfà la captura del punt actiu.
    def _p2_on_undo(self):
        if self.active_idx is None:
            return
        self.state.clear_capture(self.active_idx)
        self._p2_refresh()

    # Esborra totes les captures, mantenint els punts del model.
    def _p2_on_clear_all(self):
        if self.state.n_captured() == 0:
            return
        resp = QtWidgets.QMessageBox.question(
            self,
            "Esborrar",
            "Vols esborrar totes les captures? Els punts del model es mantenen.",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
        )
        if resp != QtWidgets.QMessageBox.Yes:
            return
        self.state.clear_all_captures()
        self.active_idx = self.state.landmarks[0].idx if self.state.landmarks else None
        self._p2_refresh()

    # Cada 200 ms, a les fases 2 i 4, mostra la posició actual de la punta.
    def _refresh_tcp_display(self):
        if self.current_phase == 2:
            tcp = self._read_robot_tcp_mm()
            self._set_coord_box(self.p2_tcp_box, tcp, dim=(tcp is None))
        elif self.current_phase == 4:
            tcp = self._read_robot_tcp_mm()
            self._set_coord_box(self.p4_tcp_box, tcp, dim=(tcp is None))

    # Posició de la punta del robot en mm, llegida del visor de la pantalla del robot.
    def _read_robot_tcp_mm(self):
        if self.robot_workspace is None:
            return None
        viewer = None
        if hasattr(self.robot_workspace, "get_viewer"):
            viewer = self.robot_workspace.get_viewer()
        if viewer is None:
            return None
        try:
            poses = getattr(viewer, "poses", None)
            if poses is None or "tcp_link" not in poses:
                return None
            tcp_m = poses["tcp_link"][:3, 3]
            return tuple(float(v) * 1000.0 for v in tcp_m)
        except Exception as e:
            print(f"[registration] Error llegint TCP: {e}")
            return None

    # Diu si el robot és connectat.
    def _robot_connected(self):
        if self.robot_workspace is None:
            return False
        if hasattr(self.robot_workspace, "is_robot_connected"):
            return self.robot_workspace.is_robot_connected()
        return False

    # Fase 3: botons Calcula i Aplica, els quadres de l'error de Kabsch i d'ICP, la
    # valoració i la taula amb l'error de cada punt.
    def _build_phase3(self):
        wrap = QtWidgets.QWidget()
        outer = QtWidgets.QHBoxLayout(wrap)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.addStretch(1)

        center = QtWidgets.QFrame()
        center.setObjectName("Side")
        center.setFixedWidth(560)
        cv = QtWidgets.QVBoxLayout(center)
        cv.setContentsMargins(28, 28, 28, 28)
        cv.setSpacing(18)

        rmse_row = QtWidgets.QHBoxLayout()
        rmse_row.setSpacing(40)

        self.p3_kabsch_box = self._make_rmse_box("Kabsch")
        rmse_row.addWidget(self.p3_kabsch_box["frame"])

        self.p3_icp_box = self._make_rmse_box("ICP")
        rmse_row.addWidget(self.p3_icp_box["frame"])
        rmse_row.addStretch(1)
        cv.addLayout(rmse_row)

        self.p3_verdict = _label("", "Dim")
        cv.addWidget(self.p3_verdict)

        cv.addWidget(_rule())

        self.p3_details = _label("", "MonoDim")
        self.p3_details.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        cv.addWidget(self.p3_details, 1)

        btn_row = QtWidgets.QHBoxLayout()
        btn_row.setSpacing(8)
        btn_row.addStretch(1)

        self.p3_btn_compute = QtWidgets.QPushButton("Calcula")
        self.p3_btn_compute.setFixedHeight(36)
        self.p3_btn_compute.clicked.connect(self._p3_on_compute)
        btn_row.addWidget(self.p3_btn_compute)

        self.p3_btn_apply = QtWidgets.QPushButton("Aplica al robot")
        self.p3_btn_apply.setObjectName("Primary")
        self.p3_btn_apply.setFixedHeight(36)
        self.p3_btn_apply.setEnabled(False)
        self.p3_btn_apply.clicked.connect(self._p3_on_apply)
        btn_row.addWidget(self.p3_btn_apply)
        cv.addLayout(btn_row)

        outer.addWidget(center)
        outer.addStretch(1)
        return wrap

    # Quadre d'un error en mm.
    def _make_rmse_box(self, title, subtitle=""):
        frame = QtWidgets.QWidget()
        l = QtWidgets.QVBoxLayout(frame)
        l.setSpacing(2)
        l.setContentsMargins(0, 0, 0, 0)

        cap = _label(title, "Dim")
        l.addWidget(cap)

        val = _label("—", "Metric")
        l.addWidget(val)

        sub = _label(subtitle, "Muted")
        sub.setVisible(bool(subtitle))
        l.addWidget(sub)

        return {"frame": frame, "value": val, "title": cap, "subtitle": sub}

    # Mostra un valor d'error.
    def _set_rmse_value(self, box, value_mm):
        if value_mm is None:
            box["value"].setText("—")
        else:
            box["value"].setText(f"{value_mm:.2f} mm")

    # Actualitza la fase 3: els dos errors, la valoració (excel·lent, acceptable o
    # insuficient), la taula de detall (RMSE, mitjana, màxim i error per punt), i activa
    # Aplica només si la valoració no és insuficient.
    def _p3_refresh(self):
        can = self.state.can_compute()
        self.p3_btn_compute.setEnabled(can)

        if self.state.stats_kabsch is None:
            self._set_rmse_value(self.p3_kabsch_box, None)
            self._set_rmse_value(self.p3_icp_box, None)
            n = self.state.n_captured()
            self.p3_verdict.setText("" if can else f"Calen 3 captures ({n})")
            self.p3_details.setText("")
            self.p3_btn_apply.setEnabled(False)
            return

        self._set_rmse_value(self.p3_kabsch_box, self.state.stats_kabsch["rmse"])

        _verdict, tone = self.state.verdict()

        stats_i = self.state.stats_icp
        self._set_rmse_value(self.p3_icp_box, None if stats_i is None else stats_i["rmse"])

        self.p3_verdict.setText(VERDICT_TEXT.get(tone, ""))

        stats_k = self.state.stats_kabsch

        lines = [f"{'':8}{'RMSE':>8}{'mitjana':>9}{'màxim':>8}"]
        lines.append(
            f"{'Kabsch':8}{stats_k['rmse']:8.2f}{stats_k['mean']:9.2f}{stats_k['max']:8.2f}"
        )
        if stats_i is not None:
            lines.append(
                f"{'ICP':8}{stats_i['rmse']:8.2f}{stats_i['mean']:9.2f}{stats_i['max']:8.2f}"
            )
            lines.append("")
            ids, _, _ = self.state.captured_pairs()
            for pid, err in zip(ids, stats_i["per_point"]):
                name = self.state.landmarks[pid].name
                lines.append(f"{name:8}{err:8.2f}")

        self.p3_details.setText("\n".join(lines))

        self.p3_btn_apply.setEnabled(tone != "danger")

    # Calcula el registre amb la malla de la vèrtebra (Kabsch + ICP), mostra el resultat
    # i desa automàticament.
    def _p3_on_compute(self):
        try:
            self.state.compute(vertebra_polydata=self.vertebra_mesh)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Registre", f"Error: {e}")
            import traceback

            traceback.print_exc()
            return
        self._p3_refresh()
        self._update_next_button()
        self._save_registry_quietly()
        self._refresh_vertebra_combo()
        self._refresh_vertebra_status_label()

    # Aplica el registre: recull totes les vèrtebres que ja tenen transformació (llegint
    # la malla de les que no són l'activa) i els cargols de la planificació (o del disc
    # si la planificació és tancada), i ho envia a la pantalla del robot. Després emet
    # registrationUpdated.
    def _p3_on_apply(self):
        if self.state.T is None:
            return
        if self.robot_workspace is None or not hasattr(
            self.robot_workspace, "load_registered_scene"
        ):
            QtWidgets.QMessageBox.information(
                self, "Aplicar", "Registre calculat, però el robot no el pot carregar."
            )
            return

        screws = self._get_screws_from_planning()

        vertebres_multi = {}
        valid_codes = self.registry.names_with_valid_T()
        for code in valid_codes:
            st = self.registry[code]
            if code == self.registry.active_name() and self.vertebra_mesh is not None:
                mesh = self.vertebra_mesh
            else:
                stl_path = self.vertebres.get(code)
                if not stl_path or not os.path.exists(stl_path):
                    print(f"[registration] STL de '{code}' no trobat, es salta")
                    continue
                try:
                    mesh = pv.read(stl_path).clean().triangulate()
                except Exception as e:
                    print(f"[registration] error carregant {stl_path}: {e}")
                    continue
            vertebres_multi[code] = {"mesh": mesh, "T": st.T}

        if not vertebres_multi:
            QtWidgets.QMessageBox.warning(self, "Aplicar", "Cap vèrtebra té un registre vàlid.")
            return

        try:
            self.robot_workspace.load_registered_scene(
                vertebra_mesh=None, screws=screws, T_ct_to_robot=None, vertebres=vertebres_multi
            )
            best = self.state.best_stats()
            QtWidgets.QMessageBox.information(
                self,
                "Aplicat",
                f"{len(vertebres_multi)} vèrtebres aplicades al robot "
                f"(RMSE {best['rmse']:.2f} mm).",
            )
            self.registrationUpdated.emit(True)
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Error", f"No s'ha pogut aplicar: {e}")
            import traceback

            traceback.print_exc()

    # Fase 4: llista de marques de control, el quadre del model i de la punta, el botó
    # Verifica, el resultat i el resum.
    def _build_phase4(self):
        wrap = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(wrap)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(12)

        left, lv = self._make_side(260)

        self.p4_count = self._list_header(lv, "Control")

        lv.addWidget(_label("Clica la vèrtebra per afegir marques.", "Dim", wrap=True))

        self.p4_list = QtWidgets.QListWidget()
        self.p4_list.itemSelectionChanged.connect(self._p4_on_list_selection)
        lv.addWidget(self.p4_list, 1)

        self.p4_btn_delete = QtWidgets.QPushButton("Esborra")
        self.p4_btn_delete.clicked.connect(self._p4_on_delete)
        lv.addWidget(self.p4_btn_delete)

        h.addWidget(left)

        center, self.plotter_p4 = self._make_view()
        h.addWidget(center, 1)

        right, rv = self._make_side(280)
        rv.setSpacing(14)

        self.p4_active_title = _label("", "Big")
        rv.addWidget(self.p4_active_title)

        self.p4_model_box = self._make_coord_box("Model")
        rv.addWidget(self.p4_model_box["frame"])

        self.p4_tcp_box = self._make_coord_box("Punta")
        rv.addWidget(self.p4_tcp_box["frame"])

        rv.addWidget(_rule())

        self.p4_result = self._make_rmse_box("Error")
        rv.addWidget(self.p4_result["frame"])

        self.p4_summary = _label("", "MonoDim")
        rv.addWidget(self.p4_summary)

        rv.addStretch(1)

        self.p4_robot_status = _label("", "Muted", align=Qt.AlignCenter)
        rv.addWidget(self.p4_robot_status)

        self.p4_btn_verify = QtWidgets.QPushButton("Verifica")
        self.p4_btn_verify.setObjectName("Primary")
        self.p4_btn_verify.setFixedHeight(40)
        self.p4_btn_verify.clicked.connect(self._p4_on_verify)
        rv.addWidget(self.p4_btn_verify)

        h.addWidget(right)

        self.p4_active = None
        self._p4_actors = {"vertebra": None, "targets": {}, "labels": {}, "landmarks": {}}
        self._setup_p4_scene()

        return wrap

    # Escena de la fase 4: vèrtebra amb selecció de punts.
    def _setup_p4_scene(self):
        if self.vertebra_mesh is None:
            return
        try:
            self.plotter_p4.remove_all_lights()
        except Exception:
            pass
        self._p4_actors["vertebra"] = self._add_bone(self.plotter_p4, pickable=True)
        _enable_picking(self.plotter_p4, self._p4_on_surface_click)

    # Refà l'escena de la fase 4.
    def _rebuild_p4_scene(self):
        _clear(self.plotter_p4, *(self._p4_actors[d] for d in ("targets", "labels", "landmarks")))
        if self._p4_actors.get("vertebra") is not None:
            _rm(self.plotter_p4, self._p4_actors["vertebra"])
            self._p4_actors["vertebra"] = None
        try:
            self.plotter_p4.disable_picking()
        except Exception:
            pass
        self.p4_active = None
        self._setup_p4_scene()
        self._p4_redraw()

    # Dibuixa els punts del registre (esferes translúcides) i les marques de control.
    def _p4_redraw(self):
        if self.vertebra_mesh is None:
            return
        _clear(self.plotter_p4, *(self._p4_actors[d] for d in ("targets", "labels", "landmarks")))

        for lm in self.state.landmarks:
            sphere = pv.Sphere(radius=0.9, center=lm.virtual)
            self._p4_actors["landmarks"][lm.idx] = self.plotter_p4.add_mesh(
                sphere,
                color=COLOR_CAPTURAT,
                opacity=0.5,
                smooth_shading=True,
                name=f"p4_lm_{lm.idx}",
                pickable=False,
            )

        for i, t in enumerate(self.state.targets):
            active = i == self.p4_active
            sphere = pv.Sphere(radius=2.4 if active else 1.8, center=t)
            self._p4_actors["targets"][i] = self.plotter_p4.add_mesh(
                sphere,
                color=COLOR_ACTIU if active else COLOR_CONTROL,
                opacity=1.0,
                smooth_shading=True,
                specular=0.2,
                name=f"p4_t_{i}",
                pickable=False,
            )
            self._p4_actors["labels"][i] = self._add_label(
                self.plotter_p4, t, self.state.target_name(i), f"p4_tl_{i}"
            )
        self.plotter_p4.render()

    # Clic: afegeix una marca de control i desa.
    def _p4_on_surface_click(self, point):
        if point is None or self.current_phase != 4:
            return
        self.p4_active = self.state.add_target(float(point[0]), float(point[1]), float(point[2]))
        self._save_registry_quietly()
        self._p4_refresh()

    # Canvi de marca activa.
    def _p4_on_list_selection(self):
        row = self.p4_list.currentRow()
        if 0 <= row < len(self.state.targets):
            self.p4_active = row
            self._p4_refresh()

    # Esborra una marca de control.
    def _p4_on_delete(self):
        if self.p4_active is None:
            return
        self.state.remove_target(self.p4_active)
        n = len(self.state.targets)
        self.p4_active = None if n == 0 else min(self.p4_active, n - 1)
        self._save_registry_quietly()
        self._p4_refresh()

    # Verifica: llegeix la punta, calcula l'error (veure
    # RegistrationState.verify_target), l'afegeix al CSV, desa i mostra el resultat.
    # Passa a la marca següent.
    def _p4_on_verify(self):
        if self.p4_active is None:
            return
        tcp = self._read_robot_tcp_mm()
        if tcp is None:
            QtWidgets.QMessageBox.warning(
                self, "Verificar", "No es pot llegir la posició de la punta."
            )
            return
        try:
            record = self.state.verify_target(self.p4_active, tcp)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Verificar", f"Error: {e}")
            return
        self._append_verification_csv(record)
        self._save_registry_quietly()

        self._set_rmse_value(self.p4_result, record["error"])
        self.p4_result["subtitle"].setText(record["target"])
        self.p4_result["subtitle"].setVisible(True)

        n = len(self.state.targets)
        if n > 1:
            self.p4_active = (self.p4_active + 1) % n
        self._p4_refresh(keep_result=True)

    # Actualitza la fase 4: la llista amb l'error de cada marca, el resum (mitjana,
    # màxim i RMS) i els botons. L'error només es mostra després de verificar.
    def _p4_refresh(self, keep_result=False):
        rows = self.state.verifications_current()
        errors = {v["target"]: v["error"] for v in rows}

        self.p4_list.blockSignals(True)
        self.p4_list.clear()
        for i, t in enumerate(self.state.targets):
            name = self.state.target_name(i)
            err = errors.get(name)
            text = f"{name:<4}{err:7.2f} mm" if err is not None else f"{name:<4}{'—':>7}"
            item = QtWidgets.QListWidgetItem(text)
            self.p4_list.addItem(item)
            if i == self.p4_active:
                self.p4_list.setCurrentItem(item)
        self.p4_list.blockSignals(False)

        n_t = len(self.state.targets)
        self.p4_count.setText(f"{len(errors)} de {n_t}" if n_t else "")

        if self.p4_active is not None and self.p4_active < n_t:
            self.p4_active_title.setText(self.state.target_name(self.p4_active))
            self._set_coord_box(self.p4_model_box, self.state.targets[self.p4_active], dim=True)
        else:
            self.p4_active_title.setText("—")
            self._set_coord_box(self.p4_model_box, None)

        if not keep_result:
            self._set_rmse_value(self.p4_result, None)
            self.p4_result["subtitle"].setText("")
            self.p4_result["subtitle"].setVisible(False)

        if not self.state.has_valid_matrix():
            self.p4_summary.setText("Primer calcula el registre.")
        elif not rows:
            self.p4_summary.setText("")
        else:
            errs = np.array([v["error"] for v in rows])
            lines = [f"{'mitjana':8}{errs.mean():6.2f} mm", f"{'màxim':8}{errs.max():6.2f} mm"]
            if len(errs) > 1:
                lines.append(f"{'RMS':8}{np.sqrt((errs ** 2).mean()):6.2f} mm")
            self.p4_summary.setText("\n".join(lines))

        connected = self._robot_connected()
        self.p4_robot_status.setText("" if connected else "Robot desconnectat")
        self.p4_btn_verify.setEnabled(
            connected and self.p4_active is not None and self.state.has_valid_matrix()
        )
        self.p4_btn_delete.setEnabled(self.p4_active is not None)

        if hasattr(self, "plotter_p4"):
            self._p4_redraw()

    # Camí del CSV de verificacions del pacient.
    def _verification_csv_path(self):
        if not self.pacient_dir:
            return None
        return os.path.join(self.pacient_dir, VERIFICATION_CSV)

    # Afegeix una fila al CSV (separador punt i coma, decimals amb coma, amb capçalera
    # la primera vegada).
    def _append_verification_csv(self, record):
        path = self._verification_csv_path()
        if path is None:
            return

        def num(v):
            return "" if v is None else f"{v:.3f}".replace(".", ",")

        row = [
            record["time"],
            nom_vertebra(self.registry.active_name()) if self.registry.active_name() else "",
            record["registre"] or "",
            record["n_points"] or "",
            num(record["kabsch_rmse"]),
            num(record["icp_rmse"]),
            record["target"],
            *[num(v) for v in record["virtual"]],
            *[num(v) for v in record["predicted"]],
            *[num(v) for v in record["tcp"]],
            *[num(v) for v in record["delta"]],
            num(record["error"]),
        ]
        new = not os.path.exists(path)
        try:
            with open(path, "a", newline="", encoding="utf-8-sig" if new else "utf-8") as f:
                w = csv.writer(f, delimiter=";")
                if new:
                    w.writerow(VERIFICATION_HEADER)
                w.writerow(row)
        except Exception as e:
            print(f"[registration] no s'ha pogut escriure {path}: {e}")

    # Desa els registres sense missatges.
    def _save_registry_quietly(self):
        try:
            if self.registry.json_path:
                self.registry.save()
        except Exception as e:
            print(f"[registration] autosave failed: {e}")

    # Cargols que fa servir el robot: els demana a la pantalla de planificació i, si
    # està tancada, els llegeix del fitxer.
    def _get_screws_from_planning(self):
        main = self.window()
        planning_ws = None
        if hasattr(main, "_workspaces"):
            planning_ws = main._workspaces.get("planning")
        if planning_ws is not None:
            pw = getattr(planning_ws, "widget", None) or planning_ws
            if hasattr(pw, "robot_screws"):
                return pw.robot_screws()
        from ..cargols_store import load_cargols, cargols_path

        if not self.pacient_dir:
            return []
        from ..cargols_store import robot_cargols

        saved = robot_cargols(load_cargols(cargols_path(self.pacient_dir)))
        if saved:
            print(f"[registration] {len(saved)} cargols llegits de disc (Planning tancat)")
        return saved

    # Canvia de fase: marca la fase a la barra de dalt, actualitza els botons i la
    # pantalla.
    def _show_phase(self, phase):
        self.current_phase = phase
        self.stack.setCurrentIndex(phase - 1)

        for i, pill in enumerate(self.phase_pills):
            pill.setObjectName("StepOn" if i + 1 == phase else "Step")
            pill.style().unpolish(pill)
            pill.style().polish(pill)

        self._update_prev_next_buttons()

        if phase == 1:
            self._p1_refresh_list()
        elif phase == 2:
            if self.state.landmarks:
                for lm in self.state.landmarks:
                    if not lm.is_captured:
                        self.active_idx = lm.idx
                        break
                else:
                    self.active_idx = self.state.landmarks[0].idx
            self._p2_refresh()
        elif phase == 3:
            self._p3_refresh()
        elif phase == 4:
            self._p4_refresh()

    # Activa o desactiva Anterior i Següent.
    def _update_prev_next_buttons(self):
        self.btn_prev.setEnabled(self.current_phase > 1)
        self._update_next_button()

    # El botó Següent només està actiu si es compleix el que demana la fase: 6 punts a
    # la 1, 3 captures a la 2 i una transformació calculada a la 3.
    def _update_next_button(self):
        phase = self.current_phase
        self.btn_next.setEnabled(
            (phase == 1 and self.state.n_landmarks() >= MIN_POINTS)
            or (phase == 2 and self.state.n_captured() >= 3)
            or (phase == 3 and bool(self.state.has_valid_matrix()))
        )

    # Fase anterior.
    def _on_prev_phase(self):
        if self.current_phase > 1:
            self._show_phase(self.current_phase - 1)

    # Fase següent.
    def _on_next_phase(self):
        if self.current_phase < 4:
            self._show_phase(self.current_phase + 1)

    # En tancar: atura el temporitzador i tanca els visors 3D.
    def cleanup(self):
        try:
            self._tcp_timer.stop()
        except Exception:
            pass
        for attr in ("plotter", "plotter_p2", "plotter_p4"):
            try:
                if hasattr(self, attr):
                    getattr(self, attr).close()
            except Exception:
                pass
