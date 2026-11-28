# Pantalla del Robot. Envolta el visor (viewer_cobot.py) i hi afegeix tot el que no és
# el control bàsic: la selecció de mode (FK, IK6, IK5, Mando, Hand-guide), els panells,
# la barra de trajectòria, el gràfic de corrents, les vèrtebres i els cargols
# registrats, el bloqueig a l'eix del cargol, l'avanç de la broca amb el mando, el
# control de la broca (J6) i el hand-guide. El visor és el que té el bucle de 100 Hz que
# mou el robot; aquesta classe li diu què ha de fer (canviant-li l'objectiu, activant
# modes) i vigila la seguretat. Flux d'ús, de baix a dalt: es carrega l'escena
# registrada (load_registered_scene), es tria un cargol, es prem Approach (en IK6), es
# passa a IK5, s'activa el bloqueig a l'eix, es baixa amb el lliscador o el mando, i es
# fa girar la broca. La broca s'atura sola en arribar a la profunditat planificada.

import os
import sys
import time
import importlib.util
import numpy as np

from qtpy import QtWidgets, QtCore, QtGui

from ..theme import (
    C_PANEL,
    C_PANEL_ALT,
    C_BORDER,
    C_BORDER_STRONG,
    C_TEXT,
    C_TEXT_DIM,
    C_TEXT_MUTED,
    C_ACCENT,
    C_ON_ACCENT,
    CARGOL_COLORS,
    SIZE_SM,
    FONT_MONO,
)
from ..modes.mode_selector import ModeSelector
from ..modes.modes_config import allow_broca
from ..modes.coordinator import hide_redundant_widgets, enter_idle, MODE_ENTER
from ..panels.context_panel import ContextPanel
from ..panels.action_bar import ActionBar
from ..panels.trajectory_bar import TrajectoryBar
from .j6_control import J6ControlPanel
from ..panels.screw_panel import ScrewPanel
from ..cargols_store import cargol_nom, CODI_VERTEBRA
from ..ui import error_widget
from ..panels.currents_panel import CurrentsPanel
from ..modes.j6_drill import J6Drill, ensure_j6_position_hold

from src.hardware.handguide_controller import HandGuideController
from src.dynamics.dynamic_loader import load_dynamic_params
from src.control.axis_feed import AxisFeed
from src.planning.screw_geometry import screw_mesh
from src.math.transforms import Rz, axis_angle_to_R
from src.kinematics.jacobian import compute_jacobian
from src.control.dls_solver import dls

# Constants. SAFETY_HZ és la freqüència del vigilant de seguretat. L'eix només es
# bloqueja si la punta és a un màxim d'1 mm i 2 graus de l'eix. FINAL_DEPTH_TOL_MM és la
# distància a l'objectiu a partir de la qual la broca s'atura (0,05 mm). Els paràmetres
# FEED_* són els de l'avanç amb el mando: salt màxim de lectura acceptat (15 mm), guany
# (0,5), pes del filtre (0,5), velocitat màxima (3 mm/s) i quant pot anar la profunditat
# ordenada per davant de la real (1 mm). HANDGUIDE_HZ és la freqüència del bucle de
# hand-guide.
SAFETY_HZ = 50
AXIS_LOCK_MAX_LATERAL_MM = 1.0
AXIS_LOCK_MAX_ANGLE_DEG = 2.0
FINAL_DEPTH_TOL_MM = 0.05
FEED_JUMP_M = 0.015
FEED_GAIN = 0.5
FEED_ALPHA = 0.5
FEED_MAX_MM_S = 3.0
FEED_MAX_LEAD_M = 0.001

HANDGUIDE_HZ = 50

CONTEXT_PANEL_HEIGHT = 663
SCREW_PANEL_HEIGHT = 260


# Clau d'identificació d'una llista de cargols: serveix per saber si han canviat a la
# planificació.
def _screws_key(screws):
    keys = ("p0", "p1", "z", "z_p0", "z_p1", "diam")
    return repr([tuple((k, str(cg.get(k))) for k in keys) for cg in (screws or [])])


# Importa scripts/viewer_cobot.py amb importlib (no és un paquet). Només es carrega una
# vegada.
def _load_viewer_cobot():
    root = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    )
    path = os.path.join(root, "scripts", "viewer_cobot.py")

    if "viewer_cobot" in sys.modules:
        return sys.modules["viewer_cobot"]

    spec = importlib.util.spec_from_file_location("viewer_cobot", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules["viewer_cobot"] = module
    spec.loader.exec_module(module)
    return module


# La pantalla.
class RobotWorkspace(QtWidgets.QWidget):
    # Crea l'estat (mode actual, cargols, broca, avanç amb el mando, temporitzadors) i
    # munta la pantalla: a l'esquerra, el selector de modes, la barra de trajectòria, el
    # 3D (que és el visor) amb el gràfic de corrents per sota i la barra d'accions; a la
    # dreta, el panell del mode i la llista de cargols. Crea l'objecte de la broca
    # (J6Drill) i substitueix el botó STOP per l'aturada d'emergència completa. Entra al
    # mode inicial.
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)

        self._inner = None
        self._j6_panel = None
        self._j6_container = None
        self._context_panel = None
        self._mode_selector = None
        self._traj_bar = None
        self._current_mode = "ik6"
        self._reg_screws_m = []
        self._active_screw_idx = None
        self._vector_actors = []

        self._drill = None

        self._hg_controller = None

        self._hg_timer = QtCore.QTimer(self)
        self._hg_timer.timeout.connect(self._hg_tick)

        self._axis_feed = AxisFeed(
            gain=FEED_GAIN, alpha=FEED_ALPHA, max_speed_m_s=FEED_MAX_MM_S / 1000.0
        )
        self._feed_last_t = None
        self._slider_goal_mm = None
        self._slider_goal_t = 0.0
        self._mando_pols = None
        self._mando_svc_feed = None
        self._safety_timer = QtCore.QTimer(self)
        self._safety_timer.timeout.connect(self._safety_tick)
        self._safety_timer.start(int(1000 / SAFETY_HZ))

        root_layout = QtWidgets.QHBoxLayout(self)
        root_layout.setContentsMargins(10, 10, 10, 10)
        root_layout.setSpacing(10)

        try:
            mod = _load_viewer_cobot()
            self._inner = mod.ViewerDLSPro()
            self._inner.setWindowFlags(QtCore.Qt.Widget)

            central = self._inner.centralWidget()
            if central is None:
                raise RuntimeError("ViewerDLSPro no té centralWidget")

            hide_redundant_widgets(self._inner)

            left_col = QtWidgets.QWidget()
            lc = QtWidgets.QVBoxLayout(left_col)
            lc.setContentsMargins(0, 0, 0, 0)
            lc.setSpacing(8)

            self._mode_selector = ModeSelector(initial_mode=self._current_mode)
            self._mode_selector.modeChanged.connect(self._on_mode_changed)
            lc.addWidget(self._mode_selector)

            self._traj_bar = TrajectoryBar(self._inner)
            lc.addWidget(self._traj_bar)

            self._view_split = QtWidgets.QSplitter(QtCore.Qt.Vertical)
            self._view_split.setChildrenCollapsible(False)
            self._view_split.setHandleWidth(8)
            self._view_split.setStyleSheet(f"""
                QSplitter::handle {{ background: transparent; }}
                QSplitter::handle:hover {{ background: {C_BORDER}; border-radius: 3px; }}
            """)
            self._view_split.addWidget(central)

            self._currents_panel = CurrentsPanel(self._inner)
            self._currents_panel.hide()
            self._view_split.addWidget(self._currents_panel)
            self._view_split.setStretchFactor(0, 1)
            self._view_split.setStretchFactor(1, 0)
            lc.addWidget(self._view_split, 1)

            self._action_bar = ActionBar(self._inner)
            self._action_bar.currentsToggled.connect(self._on_currents_toggled)
            lc.addWidget(self._action_bar)

            root_layout.addWidget(left_col, 1)

            right = QtWidgets.QWidget()
            right.setFixedWidth(340)
            right_layout = QtWidgets.QVBoxLayout(right)
            right_layout.setContentsMargins(0, 0, 0, 0)
            right_layout.setSpacing(10)

            self._context_panel = ContextPanel(self._inner)
            self._context_panel.setFixedHeight(CONTEXT_PANEL_HEIGHT)
            right_layout.addWidget(self._context_panel)

            self._screw_panel = ScrewPanel()
            self._screw_panel.setFixedHeight(SCREW_PANEL_HEIGHT)
            self._screw_panel.showVectorRequested.connect(self._on_show_vector)
            self._screw_panel.goApproachRequested.connect(self._on_go_approach)
            self._screw_panel.selectionChanged.connect(self._on_screw_selection)
            self._screw_panel.trajectoryDepthChanged.connect(self._on_trajectory_depth)
            right_layout.addWidget(self._screw_panel)

            right_layout.addStretch(1)

            root_layout.addWidget(right)

            j6_container = QtWidgets.QFrame()
            j6_container.setStyleSheet(f"""
                QFrame {{
                    background-color: {C_PANEL};
                    border: 1px solid {C_BORDER};
                    border-radius: 12px;
                }}
            """)
            j6_container.setMinimumHeight(220)

            j6_layout = QtWidgets.QVBoxLayout(j6_container)
            j6_layout.setContentsMargins(14, 12, 14, 12)
            j6_layout.setSpacing(6)

            self._j6_panel = J6ControlPanel(j6_container)
            self._j6_panel.torqueRequested.connect(self._on_j6_torque)
            self._j6_panel.stopRequested.connect(self._on_j6_stop)
            j6_layout.addWidget(self._j6_panel)

            self._drill = J6Drill(
                self._inner, setpoint_fn=lambda: self._j6_panel.slider_tor.value(), parent=self
            )

            self._action_bar.btn_stop.clicked.disconnect()
            self._action_bar.btn_stop.clicked.connect(self.emergency_stop)

            self._j6_container = j6_container

            self._install_broca_in_ik5_panel()
            self._install_axis_controls()
            self._install_shortcuts()

            self._activate_mode(self._current_mode, first_time=True)

        except Exception as e:
            root_layout.addWidget(error_widget("Robot", e))

    # Posa el panell de la broca dins del panell del mode IK5.
    def _install_broca_in_ik5_panel(self):
        ik5_panel = self._context_panel._panels.get("ik5")
        if ik5_panel is None:
            print("[layout] no s'ha trobat IK5Panel al context_panel")
            return
        if self._insert_in_ik5(self._j6_container):
            print("[layout] broca instal·lada dins del IK5Panel")

    # Posa un widget al panell del mode IK5, abans de l'últim espai elàstic. Retorna fals
    # si el panell no té disposició.
    def _insert_in_ik5(self, widget):
        ik5_panel = self._context_panel._panels.get("ik5")
        layout = ik5_panel.layout() if ik5_panel is not None else None
        if layout is None:
            return False
        insert_at = layout.count()
        for i in range(layout.count() - 1, -1, -1):
            item = layout.itemAt(i)
            if item and item.spacerItem() is not None:
                insert_at = i
                break
        layout.insertWidget(insert_at, widget)
        return True

    # Posa dins del panell d'IK5 el quadre 'Eix del cargol', amb el botó Mando i l'estat
    # (profunditat respecte a l'entrada i longitud del cargol, o 'fora de l'eix').
    # Engega un temporitzador de 100 ms que el manté al dia.
    def _install_axis_controls(self):
        ik5_panel = self._context_panel._panels.get("ik5")
        layout = ik5_panel.layout() if ik5_panel is not None else None
        if layout is None:
            return
        box = QtWidgets.QFrame()
        box.setObjectName("AxisBox")
        box.setStyleSheet(f"""
            QFrame#AxisBox {{ background-color: {C_PANEL}; border: 1px solid {C_BORDER}; border-radius: 12px; }}
            QLabel {{ background: transparent; border: none; }}
            QPushButton {{
                background-color: {C_PANEL_ALT}; color: {C_TEXT_DIM}; border: 1px solid {C_BORDER_STRONG};
                border-radius: 6px; font-size: {SIZE_SM}px; font-weight: 600; min-height: 32px;
            }}
            QPushButton:hover    {{ color: {C_TEXT}; }}
            QPushButton:checked  {{ background-color: {C_ACCENT}; color: {C_ON_ACCENT}; border: none; }}
            QPushButton:disabled {{ color: {C_TEXT_MUTED}; border: 1px solid {C_BORDER}; }}
        """)
        v = QtWidgets.QVBoxLayout(box)
        v.setContentsMargins(18, 14, 18, 14)
        v.setSpacing(8)
        row = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("Eix del cargol")
        title.setStyleSheet(f"color: {C_TEXT}; font-size: {SIZE_SM + 1}px; font-weight: 600;")
        row.addWidget(title)
        row.addStretch()
        self._axis_status = QtWidgets.QLabel("—")
        self._axis_status.setStyleSheet(
            f"color: {C_TEXT_DIM}; font-size: {SIZE_SM}px; font-family: {FONT_MONO};"
        )
        row.addWidget(self._axis_status)
        v.addLayout(row)
        buttons = QtWidgets.QHBoxLayout()
        buttons.setSpacing(6)
        self._btn_feed = QtWidgets.QPushButton("Mando")
        self._btn_feed.setCheckable(True)
        self._btn_feed.setCursor(QtCore.Qt.PointingHandCursor)
        self._btn_feed.clicked.connect(self._on_feed_button)
        buttons.addWidget(self._btn_feed)
        v.addLayout(buttons)
        self._insert_in_ik5(box)
        self._axis_timer = QtCore.QTimer(self)
        self._axis_timer.timeout.connect(self._refresh_axis_controls)
        self._axis_timer.start(100)

    # Botó Mando del quadre: si s'activa i l'eix no és bloquejat, intenta bloquejar-lo
    # (si la broca no hi és, avisa); després activa l'avanç. Si es desactiva, l'atura.
    def _on_feed_button(self, on):
        if on:
            if not self.axis_locked() and not self.engage_axis_lock():
                QtWidgets.QMessageBox.information(
                    self,
                    "Mando",
                    "La broca ha de ser a l'eix del cargol: fes Approach i baixa amb el slider.",
                )
            else:
                ok, msg = self.start_mando_feed()
                if not ok:
                    QtWidgets.QMessageBox.information(self, "Mando", msg)
        else:
            self.stop_mando_feed()
        self._refresh_axis_controls()

    # Diu si el robot ja no es mou cap a un objectiu (ni Home ni approach).
    def _robot_settled(self):
        viewer = self._inner
        return (
            viewer is not None
            and getattr(viewer, "_homing_goal", None) is None
            and not getattr(viewer, "_slow_until_reached", False)
        )

    # Distància (m) de l'approach a l'entrada del cargol, al llarg de l'eix.
    @staticmethod
    def _entry_m(sc):
        return float(
            np.dot(np.asarray(sc["p0_m"]) - np.asarray(sc["p_approach_m"]), sc["axis_unit"])
        )

    # Cada 100 ms: calcula si la punta és a l'eix del cargol seleccionat i, si ho és, a
    # IK5 i quiet, bloqueja l'eix sol. Posa al lliscador d'avanç la profunditat real (10
    # vegades per segon) i la seva màxima, desactiva el lliscador mentre el mando mana,
    # i escriu l'estat al quadre.
    def _refresh_axis_controls(self):
        if not hasattr(self, "_btn_feed"):
            return
        sc = self.active_screw()
        viewer = self._inner
        on_axis, s = False, 0.0
        if sc is not None and viewer is not None:
            _, s, lat, ang = self._axis_metrics(sc)
            on_axis = lat * 1000.0 <= AXIS_LOCK_MAX_LATERAL_MM and ang <= AXIS_LOCK_MAX_ANGLE_DEG
            s_max_mm = (self._entry_m(sc) + float(sc["length_m"])) * 1000.0
            if self._screw_panel is not None:
                self._screw_panel.set_depth_max(s_max_mm)
        if (
            self._current_mode == "ik5"
            and sc is not None
            and on_axis
            and not self.axis_locked()
            and self._robot_settled()
        ):
            self.engage_axis_lock()
        locked = self.axis_locked()
        feed = self.mando_feed_active()
        if self._btn_feed.isChecked() != feed:
            self._btn_feed.setChecked(feed)
        self._btn_feed.setEnabled(self._current_mode == "ik5" and sc is not None)
        if feed:
            self._slider_goal_mm = None
        elif self._slider_goal_mm is not None and (
            abs(s * 1000.0 - self._slider_goal_mm) < 0.05
            or time.monotonic() - self._slider_goal_t > 20.0
        ):
            self._slider_goal_mm = None
        if self._screw_panel is not None:
            self._screw_panel.set_depth_enabled(not feed)
            if on_axis and self._slider_goal_mm is None:
                self._screw_panel.set_depth_mm(s * 1000.0)
        if locked or on_axis:
            entry = self._entry_m(sc) * 1000.0
            text, col = f"{s * 1000.0 - entry:+.1f} / {sc['length_m'] * 1000.0:.0f} mm", C_TEXT
        elif sc is None:
            text, col = "—", C_TEXT_MUTED
        else:
            text, col = "fora de l'eix", C_TEXT_DIM
        self._axis_status.setText(text)
        self._axis_status.setStyleSheet(
            f"color: {col}; font-size: {SIZE_SM}px; font-family: {FONT_MONO};"
        )

    # Tecles: 1 a 5 canvien de mode, I mostra o amaga els corrents i P guarda un punt de
    # la trajectòria.
    def _install_shortcuts(self):
        for i, m_id in enumerate(["fk", "ik6", "ik5", "mando", "handguide"], start=1):
            sc = QtWidgets.QShortcut(QtGui.QKeySequence(str(i)), self)
            sc.activated.connect(lambda mid=m_id: self._mode_selector.set_mode(mid))
        sc_i = QtWidgets.QShortcut(QtGui.QKeySequence("I"), self)
        sc_i.activated.connect(self._action_bar.btn_currents.toggle)
        sc_p = QtWidgets.QShortcut(QtGui.QKeySequence("P"), self)
        sc_p.activated.connect(self._traj_bar.add_point)

    # Mostra o amaga el gràfic de corrents i li fa lloc.
    def _on_currents_toggled(self, on):
        self._currents_panel.setVisible(on)
        if on:
            total = sum(self._view_split.sizes())
            h = min(380, max(300, int(total * 0.42)))
            self._view_split.setSizes([max(total - h, 1), h])

    # Retorna el visor.
    def get_viewer(self):
        return self._inner

    # Diu si els motors estan connectats.
    def is_robot_connected(self):
        mc = getattr(self._inner, "motor_controller", None)
        return mc is not None and mc.is_connected

    # El selector de modes avisa d'un canvi.
    def _on_mode_changed(self, mode_id):
        self._activate_mode(mode_id)

    # Canvi de mode. Passos: es para la trajectòria i qualsevol moviment lent; es para
    # el panell de la broca; si la broca estava armada, es desarma (però si es torna a
    # entrar a IK5 des d'IK5, s'acaba de manera síncrona amb finish_now); es para el
    # hand-guide; es posa el visor en repòs (enter_idle); si els motors són connectats,
    # es posen en mode posició on són i el mirall s'activa sol (transició suau, sense
    # salts); es crida l'entrada del mode (coordinator.py). A hand-guide es posa en
    # marxa el controlador; a IK5 s'arma la broca i es bloqueja l'eix si la punta ja hi
    # és; al mando, si no hi ha mando, s'avisa i es torna al mode anterior. Al final
    # s'ensenya el panell del mode.
    def _activate_mode(self, mode_id, first_time=False):
        old = self._current_mode
        print(f"[mode] {old} → {mode_id}")

        if self._traj_bar is not None:
            self._traj_bar.stop()

        if self._inner is not None and hasattr(self._inner, "cancel_motion"):
            self._inner.cancel_motion()

        if self._j6_panel is not None and self._j6_panel.is_running():
            self._j6_panel.set_stopped()
        if self._drill is not None:
            if old == "ik5" and mode_id == "ik5":
                self._drill.finish_now()
            else:
                self._drill.disarm()
        if self._hg_controller is not None:
            self._stop_handguide_native()

        if not first_time:
            try:
                enter_idle(self._inner)
            except Exception as e:
                print(f"[mode] error a enter_idle: {e}")

        print("[mode] transició suau, sense reset")
        if mode_id in ("fk", "ik6", "ik5", "mando") and self.is_robot_connected():
            mc = getattr(self._inner, "motor_controller", None)
            if mode_id != "ik5":
                ensure_j6_position_hold(self._inner)
            if mc is not None:
                try:
                    mc.enable_position_control_at(self._inner.q)
                except Exception as e:
                    print(f"[mode] error re-activant POSITION_MODE: {e}")
            if not self._safe_is_mirror_on():
                self._safe_set_mirror(True)
                print("[mode] mirror activat automàticament (transició suau)")

        self._current_mode = mode_id

        if mode_id == "handguide":
            enter_fn = MODE_ENTER.get("handguide")
            if enter_fn is not None:
                try:
                    enter_fn(self._inner)
                except Exception as e:
                    print(f"[mode] error entrant a handguide: {e}")

            ok = self._start_handguide_native()
            if not ok:
                self._current_mode = old
                if self._mode_selector is not None:
                    self._mode_selector.set_mode(old)
                return
        else:
            enter_fn = MODE_ENTER.get(mode_id)
            if enter_fn is not None:
                try:
                    enter_fn(self._inner)
                except Exception as e:
                    print(f"[mode] error entrant a {mode_id}: {e}")

        if mode_id == "ik5" and self._drill is not None:
            try:
                self._drill.arm()
            except Exception as e:
                print(f"[mode] error armant la broca: {e}")

        if mode_id == "mando":
            mando_ok = bool(getattr(self._inner, "mando_active", False))
            if not mando_ok:
                QtWidgets.QMessageBox.warning(self, "Mando", "Mando no connectat.")
                self._current_mode = old
                if self._mode_selector is not None:
                    self._mode_selector.set_mode(old)
                return

        if self._context_panel is not None:
            self._context_panel.set_mode(mode_id)

        self._sync_j6_availability()

        self._apply_trajectory_slider_visibility()

        if self._traj_bar is not None:
            self._traj_bar.set_mode(mode_id)

        if mode_id == "ik5":
            self.engage_axis_lock()
        else:
            self.stop_mando_feed()
            self.release_axis_lock()

    # El panell de la broca només està habilitat al mode que ho permet (IK5).
    def _sync_j6_availability(self):
        can_use = allow_broca(self._current_mode)
        if self._j6_panel:
            self._j6_panel.setEnabled(can_use)

    # El panell de la broca demana un corrent: si ja gira, es canvia el corrent; si no,
    # s'engega (només en el mode que ho permet i amb robot connectat).
    def _on_j6_torque(self, current_mA):
        if self._drill is not None and self._drill.state == J6Drill.RUNNING:
            self._drill.set_current(current_mA)
            return

        if not allow_broca(self._current_mode):
            self._j6_panel.set_stopped()
            return

        if not self.is_robot_connected():
            QtWidgets.QMessageBox.warning(self, "Robot", "Robot no connectat.")
            self._j6_panel.set_stopped()
            return

        if self._drill is None or not self._drill.start(current_mA):
            print("[J6] no s'ha pogut engegar la broca (cal el daemon real)")
            self._j6_panel.set_stopped()

    # Stop de la broca.
    def _on_j6_stop(self):
        if self._drill is not None:
            self._drill.stop()

    # Aturada d'emergència: atura l'avanç del mando, la trajectòria, el panell de la
    # broca i la broca (abort), i demana al visor que ho aturi tot i faci RESET als
    # motors.
    def emergency_stop(self):
        print("[STOP] aturada de tots els motors")
        self.stop_mando_feed()
        if self._traj_bar is not None:
            self._traj_bar.stop()
        if self._j6_panel is not None:
            self._j6_panel.set_stopped()
        if self._drill is not None:
            self._drill.abort()
        if self._inner is not None and hasattr(self._inner, "_on_stop"):
            try:
                self._inner._on_stop()
            except Exception as e:
                print(f"[STOP] error: {e}")

    # Diu si el mirall és actiu.
    def _safe_is_mirror_on(self):
        return bool(getattr(self._inner, "mirror_active", False))

    # Activa o desactiva el mirall com si es premés el botó.
    def _safe_set_mirror(self, on):
        try:
            btn = getattr(self._inner, "btn_mirror", None)
            if btn is None:
                return
            if btn.isChecked() != on:
                btn.setChecked(on)
                if hasattr(self._inner, "_on_mirror_toggle"):
                    self._inner._on_mirror_toggle()
        except Exception as e:
            print(f"[mirror] {e}")

    # Arrenca el hand-guide: marca el visor com a hand-guide actiu i apaga el mirall (si
    # no, el bucle enviaria posicions i anul·laria el corrent), carrega els paràmetres
    # dinàmics del URDF, crea el HandGuideController i l'engega. Si falla qualsevol pas,
    # desfà el que ha fet. Per últim, engega el temporitzador a 50 Hz que crida el
    # controlador.
    def _start_handguide_native(self):
        if not self.is_robot_connected():
            QtWidgets.QMessageBox.warning(self, "Hand-guide", "Robot no connectat.")
            return False

        self._inner._handguide_active = True

        self._safe_set_mirror(False)

        deadline = time.monotonic() + 0.2
        while self._safe_is_mirror_on() and time.monotonic() < deadline:
            QtWidgets.QApplication.processEvents()
            time.sleep(0.01)
        if self._safe_is_mirror_on():
            print("[handguide] ATENCIÓ: mirror no s'ha apagat!")
        else:
            print("[handguide] mirror apagat correctament")

        try:
            root = os.path.dirname(
                os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            )
            dyn_path = os.path.join(root, "config", "cobot.urdf")
            dyn_params = load_dynamic_params(dyn_path)
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Hand-guide", str(e))
            self._inner._handguide_active = False
            return False

        def _on_q(q_rad):
            try:
                self._inner.q[:] = q_rad
            except Exception as e:
                print(f"[handguide] on_q_updated: {e}")

        def _on_limit(j_idx):
            print(f"[handguide] límit assolit a j{j_idx+1}, atura't")

        def _on_error(msg):
            print(f"[handguide] error: {msg}")

        try:
            self._hg_controller = HandGuideController(
                motor_controller=self._inner.motor_controller,
                dyn_params=dyn_params,
                robot=self._inner.robot,
                on_q_updated=_on_q,
                on_limit_hit=_on_limit,
                on_error=_on_error,
            )
            self._hg_controller.start()
        except Exception as e:
            QtWidgets.QMessageBox.warning(self, "Hand-guide", str(e))
            self._hg_controller = None
            self._inner._handguide_active = False
            return False

        if not self._hg_controller.is_active():
            QtWidgets.QMessageBox.warning(self, "Hand-guide", "No s'ha pogut activar.")
            self._hg_controller = None
            self._inner._handguide_active = False
            return False

        mirror_ok = not self._safe_is_mirror_on()
        viewer_mode = getattr(self._inner, "mode", "?")
        print("[handguide] estats abans d'arrencar timer:")
        print(f"    mirror off:   {mirror_ok}")
        print(f"    viewer.mode:  {viewer_mode}")
        print(f"    motors conn:  {self.is_robot_connected()}")

        self._hg_timer.start(int(1000 / HANDGUIDE_HZ))
        print(f"[handguide] mode natiu actiu ({HANDGUIDE_HZ} Hz)")
        return True

    # Atura el hand-guide: temporitzador i controlador, i després fa RESET i posa els
    # motors en mode posició a la posició actual perquè el robot es quedi on és.
    def _stop_handguide_native(self):
        if self._hg_timer.isActive():
            self._hg_timer.stop()

        if self._hg_controller is not None:
            try:
                self._hg_controller.stop()
            except Exception as e:
                print(f"[handguide] error a stop(): {e}")
            self._hg_controller = None

        if self._inner is not None:
            self._inner._handguide_active = False

        if self._inner is None:
            return
        mc = getattr(self._inner, "motor_controller", None)
        if mc is None or not mc.is_connected:
            return

        try:
            mc.bus.reset_all()
            time.sleep(0.15)

            q_actual = self._inner.q.copy()
            mc.enable_position_control_at(q_actual)
            time.sleep(0.1)

            for _ in range(3):
                try:
                    mc.send_q(q_actual)
                    time.sleep(0.03)
                except Exception as e:
                    print(f"[handguide] error send_q: {e}")
                    break

            print("[handguide] motors reset+POSITION_MODE+send_q OK")

        except Exception as e:
            print(f"[handguide] error reconfigurant: {e}")

    # Un pas del hand-guide (50 cops per segon). Si hi ha error, l'atura.
    def _hg_tick(self):
        if self._hg_controller is None:
            return
        try:
            self._hg_controller.step()
        except Exception as e:
            print(f"[handguide] tick error: {e}")
            self._stop_handguide_native()

    # Dibuixa l'escena registrada. Per cada vèrtebra amb transformació vàlida, passa els
    # punts de la malla de coordenades del TAC (mm) a coordenades del robot (m) i la
    # dibuixa. Per cada cargol, calcula l'entrada, la punta, l'eix unitari i el punt
    # d'approach (1 cm abans de l'entrada, sobre l'eix), amb la transformació de la seva
    # pròpia vèrtebra, i el dibuixa i el desa per al panell de cargols. Si el cargol no
    # té la seva vèrtebra registrada, no es mostra.
    def load_registered_scene(self, vertebra_mesh, screws, T_ct_to_robot, vertebres=None):
        if self._inner is None:
            return

        plotter = getattr(self._inner, "plotter", None)
        if plotter is None:
            print("[robot] load_registered_scene: viewer sense plotter")
            return

        self._remove_registered_scene()
        self._reg_actors = []

        if vertebres is None:
            if vertebra_mesh is None or T_ct_to_robot is None:
                vertebres_dict = {}
            else:
                vertebres_dict = {
                    "default": {
                        "mesh": vertebra_mesh,
                        "T": np.asarray(T_ct_to_robot, dtype=np.float64),
                    }
                }
        else:
            vertebres_dict = {
                k: {"mesh": v["mesh"], "T": np.asarray(v["T"], dtype=np.float64)}
                for k, v in vertebres.items()
                if v.get("mesh") is not None and v.get("T") is not None
            }

        if not vertebres_dict:
            print("[robot] load_registered_scene: cap vèrtebra amb T vàlida")
            return
        self._scene_vertebres = vertebres_dict
        self._scene_screws_key = _screws_key(screws)

        # Retorna una funció que converteix punts del TAC (mm) a coordenades del robot
        # (m) amb una transformació T.
        def make_transformer(T):
            R = T[:3, :3]
            t_mm = T[:3, 3]

            def ct_mm_to_robot_m(pts_ct_mm):
                pts = np.asarray(pts_ct_mm, dtype=np.float64)
                single = pts.ndim == 1
                if single:
                    pts = pts[None, :]
                pts_robot_mm = (R @ pts.T).T + t_mm
                pts_robot_m = pts_robot_mm * 0.001
                return pts_robot_m[0] if single else pts_robot_m

            return ct_mm_to_robot_m

        vertebra_info = {}
        for code, data in vertebres_dict.items():
            mesh = data["mesh"]
            T = data["T"]
            xform = make_transformer(T)
            try:
                pts_ct = np.asarray(mesh.points, dtype=np.float64)
                centroid = pts_ct.mean(axis=0)
                pts_robot = xform(pts_ct)
                mesh_r = mesh.copy()
                mesh_r.points = pts_robot
                actor_name = f"reg_vertebra_{code}"
                plotter.add_mesh(
                    mesh_r,
                    color=(200, 200, 204),
                    opacity=1.0,
                    smooth_shading=True,
                    specular=0.0,
                    specular_power=1,
                    ambient=0.65,
                    diffuse=0.45,
                    name=actor_name,
                )
                self._reg_actors.append(actor_name)
                vertebra_info[code] = {"T": T, "centroid_ct": centroid, "xform": xform}
            except Exception as e:
                print(f"[robot] Error afegint vèrtebra '{code}': {e}")

        # Tria quina transformació es fa servir per a un cargol: la de la vèrtebra del
        # seu nivell (CODI_VERTEBRA). Si el cargol no té nivell, la de l'única vèrtebra,
        # o la de la més propera.
        def pick_vertebra_for_screw(p0_ct, cg=None):
            niv = cg.get("nivell") if cg else None
            if niv:
                own = vertebra_info.get(CODI_VERTEBRA.get(niv))
                return (own["xform"], own) if own else (None, None)
            if len(vertebra_info) == 1:
                only = next(iter(vertebra_info.values()))
                return only["xform"], only
            best = None
            best_d = float("inf")
            for info in vertebra_info.values():
                d = float(np.linalg.norm(np.asarray(p0_ct) - info["centroid_ct"]))
                if d < best_d:
                    best_d = d
                    best = info
            return best["xform"], best

        # L'approach és 1 cm abans de l'entrada del cargol, sobre l'eix.
        APPROACH_OFFSET_M = 0.01
        self._reg_screws_m = []
        if screws:
            for i, cg in enumerate(screws):
                try:
                    p0_mm_ct, p1_mm_ct = self._screw_endpoints_mm(cg)
                    if p0_mm_ct is None:
                        continue
                    xform, _info = pick_vertebra_for_screw(p0_mm_ct, cg)
                    if xform is None:
                        print(
                            f"[robot] cargol {cargol_nom(cg)} sense la seva vèrtebra registrada: no es mostra"
                        )
                        continue
                    p0_m = np.asarray(xform(np.array(p0_mm_ct)), dtype=np.float64)
                    p1_m = np.asarray(xform(np.array(p1_mm_ct)), dtype=np.float64)
                    axis = p1_m - p0_m
                    L = float(np.linalg.norm(axis))
                    if L < 1e-6:
                        continue
                    axis_unit = axis / L
                    diam_mm = float(cg.get("diam", 5.5))
                    tube = screw_mesh(p0_m, p1_m, diam_mm, scale=0.001)
                    color = CARGOL_COLORS[i % len(CARGOL_COLORS)]
                    name = f"reg_screw_{i}"
                    plotter.add_mesh(
                        tube,
                        color=color,
                        name=name,
                        smooth_shading=True,
                        specular=0.4,
                        specular_power=15,
                        ambient=0.25,
                        diffuse=0.75,
                    )
                    self._reg_actors.append(name)
                    p_approach_m = p0_m - APPROACH_OFFSET_M * axis_unit
                    self._reg_screws_m.append(
                        {
                            "idx": i,
                            "name": cargol_nom(cg) or f"Cargol {i + 1}",
                            "p0_m": p0_m,
                            "p1_m": p1_m,
                            "axis_unit": axis_unit,
                            "length_m": L,
                            "diam_m": diam_mm * 0.001,
                            "color": color,
                            "p_approach_m": p_approach_m,
                        }
                    )
                except Exception as e:
                    print(f"[robot] Error preparant cargol {i}: {e}")

        if hasattr(self, "_screw_panel") and self._screw_panel is not None:
            self._screw_panel.set_screws(self._reg_screws_m)

        self.select_screw(None)

        plotter.render()
        print(
            f"[robot] Escena registrada: vèrtebres={list(vertebra_info.keys())}, "
            f"cargols={len(self._reg_screws_m)}"
        )

    # Torna a llegir els cargols del planificador (només els que fa servir el robot) i,
    # si han canviat, torna a dibuixar l'escena amb les vèrtebres que ja hi havia. No ho
    # fa mentre la broca gira.
    def refresh_screws_from_planning(self):
        vert = getattr(self, "_scene_vertebres", None)
        if not vert:
            return
        pw = self._planning_widget()
        if pw is None or not hasattr(pw, "cargols"):
            return
        screws = pw.robot_screws() if hasattr(pw, "robot_screws") else list(pw.cargols)
        if _screws_key(screws) == getattr(self, "_scene_screws_key", None):
            return
        if self._drill is not None and self._drill.spinning:
            print(
                "[robot] cargols canviats a la planificació: no s'actualitzen amb la broca en marxa"
            )
            return
        print("[robot] cargols canviats a la planificació: s'actualitzen")
        self.load_registered_scene(None, screws, None, vertebres=vert)

    # Busca la pantalla de planificació dins de la finestra principal.
    def _planning_widget(self):
        main = self.window()
        ws = (
            getattr(main, "_workspaces", {}).get("planning")
            if hasattr(main, "_workspaces")
            else None
        )
        if ws is None:
            return None
        return getattr(ws, "widget", None) or ws

    # Passa l'entrada i la punta d'un cargol d'índexs del TAC a mil·límetres, amb
    # l'espaiat i l'origen del TAC de la planificació.
    def _screw_endpoints_mm(self, cg):
        pw = self._planning_widget()
        if pw is None or not hasattr(pw, "spacing") or not hasattr(pw, "origin"):
            if "p0_mm" in cg and "p1_mm" in cg:
                return tuple(cg["p0_mm"]), tuple(cg["p1_mm"])
            print("[robot] no puc trobar spacing/origin del CT")
            return None, None

        spacing = pw.spacing
        origin = pw.origin

        try:
            p0 = cg["p0"]
            p1 = cg["p1"]
            z0 = cg.get("z_p0", cg.get("z", 0))
            z1 = cg.get("z_p1", cg.get("z", 0))
            p0_mm = (
                origin[0] + p0[0] * spacing[0],
                origin[1] + p0[1] * spacing[1],
                origin[2] + z0 * spacing[2],
            )
            p1_mm = (
                origin[0] + p1[0] * spacing[0],
                origin[1] + p1[1] * spacing[1],
                origin[2] + z1 * spacing[2],
            )
            return p0_mm, p1_mm
        except (KeyError, IndexError, TypeError) as e:
            print(f"[robot] estructura de cargol inesperada: {e}")
            return None, None

    # La llista avisa que s'ha triat un cargol.
    def _on_screw_selection(self, idx):
        self.select_screw(idx)

    # Canvia el cargol actiu. En canviar, s'atura l'avanç del mando i s'allibera l'eix.
    def select_screw(self, idx):
        if idx is None or idx < 0 or idx >= len(self._reg_screws_m):
            new_idx = None
        else:
            new_idx = idx
        if new_idx != self._active_screw_idx:
            self.stop_mando_feed()
            self.release_axis_lock()
        self._active_screw_idx = new_idx

    # El cargol triat, o None.
    def active_screw(self):
        i = self._active_screw_idx
        if i is None or not (0 <= i < len(self._reg_screws_m)):
            return None
        return self._reg_screws_m[i]

    # On és la punta respecte de l'eix d'un cargol: la profunditat al llarg de l'eix des
    # de l'approach (s), la distància lateral a l'eix i l'angle entre l'eix X de l'eina
    # i l'eix del cargol.
    def _axis_metrics(self, screw):
        viewer = self._inner
        T = viewer._tcp_of(viewer.q)
        d = np.asarray(screw["axis_unit"], dtype=float)
        p_app = np.asarray(screw["p_approach_m"], dtype=float)
        rel = T[:3, 3] - p_app
        s = float(np.dot(rel, d))
        lat = float(np.linalg.norm(rel - s * d))
        ang = float(np.degrees(np.arccos(np.clip(np.dot(T[:3, 0], d), -1.0, 1.0))))
        return T, s, lat, ang

    # Bloqueja la punta a l'eix: només si la distància lateral és d'1 mm o menys i
    # l'angle de 2 graus o menys. Calcula la rotació de la punta alineada exactament amb
    # l'eix, i dona al visor un 'axis_constraint' amb el punt de referència
    # (l'approach), la direcció, la rotació i el recorregut permès, de zero fins a la
    # longitud del cargol (més el que hi ha des de l'approach fins a l'entrada).
    def engage_axis_lock(self):
        viewer = self._inner
        sc = self.active_screw()
        if viewer is None or sc is None:
            return False
        T, s, lat, ang = self._axis_metrics(sc)
        if lat * 1000.0 > AXIS_LOCK_MAX_LATERAL_MM or ang > AXIS_LOCK_MAX_ANGLE_DEG:
            print(
                f"[eix] no es bloqueja: el TCP no és a l'eix "
                f"({lat * 1000:.2f} mm, {ang:.2f}°). Fes ① Approach primer."
            )
            return False
        d = np.asarray(sc["axis_unit"], dtype=float)
        x = T[:3, 0]
        R = T[:3, :3]
        c = float(np.clip(np.dot(x, d), -1.0, 1.0))
        if c < 0.999999:
            axis = np.cross(x, d)
            axis /= np.linalg.norm(axis)
            R = axis_angle_to_R(axis, float(np.arccos(c))) @ R
        p_app = np.asarray(sc["p_approach_m"], dtype=float)
        s_max = float(np.dot(np.asarray(sc["p0_m"]) - p_app, d)) + float(sc["length_m"])
        viewer.axis_constraint = {"p_ref": p_app, "axis": d, "R": R, "s_min": 0.0, "s_max": s_max}
        T_new = viewer.T_target.copy()
        T_new[:3, 3] = p_app + float(np.clip(s, 0.0, s_max)) * d
        T_new[:3, :3] = R
        viewer.T_target = T_new
        viewer.T_ref_pos = T_new[:3, 3].copy()
        viewer.R_target_initial = R.copy()
        print(f"[eix] bloquejat a l'eix de {sc['name']} · recorregut 0–{s_max * 1000:.1f} mm")
        return True

    # Allibera l'eix.
    def release_axis_lock(self):
        viewer = self._inner
        if viewer is not None and getattr(viewer, "axis_constraint", None) is not None:
            viewer.axis_constraint = None
            print("[eix] alliberat")

    # Diu si l'eix és bloquejat.
    def axis_locked(self):
        viewer = self._inner
        return viewer is not None and getattr(viewer, "axis_constraint", None) is not None

    # Profunditat actual de la punta sobre l'eix.
    def current_axis_depth_mm(self):
        sc = self.active_screw()
        if sc is None or self._inner is None:
            return None
        _, s, _, _ = self._axis_metrics(sc)
        return s * 1000.0

    # Profunditat (m) de la punta sobre l'eix bloquejat ac, des del punt de referència.
    def _axis_depth_m(self, ac):
        viewer = self._inner
        return float(np.dot(viewer._tcp_of(viewer.q)[:3, 3] - ac["p_ref"], ac["axis"]))

    # Posa l'objectiu a una profunditat dins del recorregut permès.
    def _set_axis_depth_m(self, s_m):
        viewer = self._inner
        ac = getattr(viewer, "axis_constraint", None)
        if ac is None:
            return
        s_m = float(np.clip(s_m, ac["s_min"], ac["s_max"]))
        T_new = viewer.T_target.copy()
        T_new[:3, 3] = ac["p_ref"] + s_m * ac["axis"]
        T_new[:3, :3] = ac["R"]
        viewer.T_target = T_new
        viewer.T_ref_pos = T_new[:3, 3].copy()
        viewer.target_xyz = np.array([0.0, 0.0, 0.0])
        viewer.show_target()

    # El servei del mando compartit.
    def _mando_service(self):
        try:
            from ..mando_service import get_mando_service

            return get_mando_service()
        except Exception:
            return None

    # Desa l'última lectura del mando per a l'avanç.
    def _on_mando_feed_reading(self, data):
        pols = data.get("pols")
        if pols is not None and len(pols) >= 6:
            self._mando_pols = list(pols[:6])

    # Posició del mando en metres, a partir dels tres encoders de translació i girada
    # pel gir de l'escena (180 graus).
    def _mando_vec_m(self):
        viewer = self._inner
        pols = self._mando_pols
        if viewer is None or pols is None:
            return None
        conv_m = (np.pi * viewer.mando_diametre_corro_mm) / viewer.mando_pulsos_per_volta
        v = np.array([pols[3], pols[2], pols[1]], dtype=float) * conv_m * 0.001
        return Rz(np.deg2rad(viewer.mando_yaw_deg)) @ v

    # Activa l'avanç amb el mando: cal l'eix bloquejat i el mando connectat. Espera una
    # lectura (fins a mig segon), agafa-la com a zero (així no hi ha salts) i engega
    # l'AxisFeed des de la profunditat actual.
    def start_mando_feed(self):
        if not self.axis_locked():
            return False, "Cal estar en mode broca (IK5) amb l'eix bloquejat."
        svc = self._mando_service()
        if svc is None or not svc.is_connected():
            return False, "El mando no està connectat."
        if self._mando_svc_feed is None:
            svc.reading.connect(self._on_mando_feed_reading)
            self._mando_svc_feed = svc
        last = getattr(svc, "last_reading", None)
        if self._mando_pols is None and last:
            self._on_mando_feed_reading(last)
        t0 = time.monotonic()
        while self._mando_pols is None and time.monotonic() - t0 < 0.5:
            QtWidgets.QApplication.processEvents()
            time.sleep(0.02)
        vec = self._mando_vec_m()
        if vec is None:
            return False, "No arriben lectures del mando."
        depth = self.current_axis_depth_mm()
        ac = self._inner.axis_constraint
        s_now = self._axis_depth_m(ac)
        self._axis_feed.start(vec, s_now)
        self._feed_last_vec = vec.copy()
        self._feed_last_t = time.monotonic()
        print(
            f"[mando-eix] actiu · profunditat {depth:.2f} mm · escala "
            f"{self._axis_feed.gain} · màx {self._axis_feed.max_speed_m_s * 1000:.1f} mm/s"
        )
        return True, ""

    # Atura l'avanç: deixa la punta on és, desconnecta del mando i neteja l'estat.
    def stop_mando_feed(self, reason=None):
        if self._axis_feed.active:
            self._axis_feed.stop()
            self._hold_axis_position()
            print(f"[mando-eix] aturat{f' · {reason}' if reason else ''}")
        self._feed_last_vec = None
        if self._mando_svc_feed is not None:
            try:
                self._mando_svc_feed.reading.disconnect(self._on_mando_feed_reading)
            except Exception:
                pass
            self._mando_svc_feed = None
        self._mando_pols = None

    # Fixa l'objectiu a la profunditat actual.
    def _hold_axis_position(self):
        viewer = self._inner
        ac = getattr(viewer, "axis_constraint", None) if viewer is not None else None
        if ac is None:
            return
        s_now = self._axis_depth_m(ac)
        self._set_axis_depth_m(s_now)
        ac.pop("s_cmd", None)
        ac.pop("s_goal", None)

    # Diu si l'avanç amb el mando està actiu.
    def mando_feed_active(self):
        return self._axis_feed.active

    # Atura la broca, amb el motiu al registre.
    def _stop_drill_for(self, reason):
        drill = self._drill
        if drill is None or drill.state != J6Drill.RUNNING:
            return
        print(f"[broca] aturada: {reason}")
        if self._j6_panel is not None:
            self._j6_panel.set_stopped()
        drill.stop()

    # Cada 20 ms. Si l'avanç amb el mando és actiu: l'atura si no hi ha eix, si no som a
    # IK5, si el mando es perd o si la lectura fa un salt de més de 15 mm (encoders que
    # fallen); si no, calcula la profunditat ordenada amb l'AxisFeed i la posa a
    # l'objectiu. A part, si la punta arriba a la profunditat final planificada (amb
    # 0,05 mm de tolerància), atura la broca.
    def _safety_tick(self):
        viewer = self._inner
        if viewer is None:
            return
        if self._axis_feed.active:
            ac = getattr(viewer, "axis_constraint", None)
            vec = self._mando_vec_m()
            svc = self._mando_svc_feed
            last = getattr(self, "_feed_last_vec", None)
            if ac is None or self._current_mode != "ik5":
                self.stop_mando_feed("sense eix")
            elif vec is None or svc is None or not svc.is_connected():
                self.stop_mando_feed("mando perdut")
            elif last is not None and float(np.linalg.norm(vec - last)) > FEED_JUMP_M:
                self.stop_mando_feed("lectura del mando no fiable")
            else:
                self._feed_last_vec = vec.copy()
                now = time.monotonic()
                dt = now - (self._feed_last_t or now)
                self._feed_last_t = now
                s_act = self._axis_depth_m(ac)
                s_cmd = self._axis_feed.step(
                    vec,
                    ac["axis"],
                    dt,
                    ac["s_min"],
                    ac["s_max"],
                    s_actual=s_act,
                    max_lead_m=FEED_MAX_LEAD_M,
                )
                self._set_axis_depth_m(s_cmd)

        ac = getattr(viewer, "axis_constraint", None)
        if ac is not None:
            s_now = self._axis_depth_m(ac)
            if s_now * 1000.0 >= ac["s_max"] * 1000.0 - FINAL_DEPTH_TOL_MM:
                self._stop_drill_for("profunditat final assolida")

    # Botó Vector: dibuixa l'eix del cargol amb una fletxa, i el punt i la fletxa
    # d'approach en blanc.
    def _on_show_vector(self, idx):
        import pyvista as pv

        if idx < 0 or idx >= len(self._reg_screws_m):
            return
        cg = self._reg_screws_m[idx]
        plotter = getattr(self._inner, "plotter", None)
        if plotter is None:
            return

        self._clear_vector_actors()

        p0 = cg["p0_m"]
        p1 = cg["p1_m"]
        p_app = cg["p_approach_m"]
        color = cg["color"]

        axis_arrow = pv.Arrow(
            start=p0,
            direction=p1 - p0,
            scale=float(cg["length_m"]),
            tip_length=0.15,
            tip_radius=0.006,
            shaft_radius=0.003,
        )
        plotter.add_mesh(
            axis_arrow, color=color, opacity=0.9, name="reg_vector_axis", lighting=False
        )
        app_arrow = pv.Arrow(
            start=p_app,
            direction=p0 - p_app,
            scale=0.03,
            tip_length=0.20,
            tip_radius=0.004,
            shaft_radius=0.0015,
        )
        plotter.add_mesh(
            app_arrow, color="#ffffff", opacity=0.8, name="reg_vector_approach", lighting=False
        )
        sphere = pv.Sphere(radius=0.004, center=p_app)
        plotter.add_mesh(
            sphere,
            color="#ffffff",
            opacity=0.95,
            name="reg_vector_sphere",
            smooth_shading=True,
            specular=0.4,
        )
        self._vector_actors += ["reg_vector_axis", "reg_vector_approach", "reg_vector_sphere"]

        plotter.render()
        print(
            f"[robot] Vector mostrat: {cg['name']} · "
            f"approach a {p_app[0]*1000:+.1f}, "
            f"{p_app[1]*1000:+.1f}, {p_app[2]*1000:+.1f} mm"
        )

    # Botó Approach (només a IK6): calcula la rotació que porta l'eix X de l'eina cap a
    # l'eix del cargol, posa l'objectiu a l'approach amb aquesta orientació, resol la
    # cinemàtica inversa (_solve_ik) i, si hi ha solució, ordena un moviment lent (a la
    # velocitat de Home) cap a aquests angles. Si no hi ha solució exacta, s'hi apropa
    # amb la IK normal del visor.
    def _on_go_approach(self, idx):
        if idx < 0 or idx >= len(self._reg_screws_m):
            return
        cg = self._reg_screws_m[idx]
        viewer = self._inner
        if viewer is None:
            return

        if self._current_mode != "ik6":
            QtWidgets.QMessageBox.information(self, "Approach", "Cal el mode IK6.")
            return

        x_new = cg["axis_unit"]
        R_current = viewer.poses["tcp_link"][:3, :3]
        x_current = R_current[:, 0]

        cos_theta = float(np.clip(np.dot(x_current, x_new), -1.0, 1.0))
        if cos_theta > 0.9999:
            R_align = np.eye(3)
        elif cos_theta < -0.9999:
            axis = R_current[:, 1]
            if abs(np.dot(axis, x_new)) > 0.9:
                axis = R_current[:, 2]
            R_align = axis_angle_to_R(axis, np.pi)
        else:
            rot_axis = np.cross(x_current, x_new)
            rot_axis /= np.linalg.norm(rot_axis)
            theta = np.arccos(cos_theta)
            R_align = axis_angle_to_R(rot_axis, theta)

        R_new = R_align @ R_current

        T_new = np.eye(4)
        T_new[:3, :3] = R_new
        T_new[:3, 3] = cg["p_approach_m"]

        viewer.T_target = T_new
        viewer.T_ref_pos = T_new[:3, 3].copy()
        viewer.R_target_initial = R_new.copy()
        viewer.target_xyz = np.array([0.0, 0.0, 0.0])
        viewer.target_rpy = np.array([0.0, 0.0, 0.0])
        viewer.e_smoothed = np.zeros(6)

        viewer.show_target()

        if hasattr(viewer, "_sync_all_sliders"):
            viewer._sync_all_sliders(recenter=True)

        q_goal = self._solve_ik(T_new)
        if q_goal is not None:
            viewer._slow_until_reached = False
            viewer._homing_speed = _load_viewer_cobot().HOME_JOINT_SPEED
            viewer._homing_goal = q_goal
        else:
            print("[approach] IK sense solució exacta, aproximació per IK")
            viewer._homing_goal = None
            viewer._slow_until_reached = True

        print(
            f"[approach] {'a velocitat de Home' if q_goal is not None else 'per IK'} cap a {cg['name']}: "
            f"{cg['p_approach_m'][0]*1000:+.1f}, "
            f"{cg['p_approach_m'][1]*1000:+.1f}, "
            f"{cg['p_approach_m'][2]*1000:+.1f} mm"
        )

    # Lliscador d'avanç: posa l'objectiu a l'approach més la profunditat sobre l'eix,
    # sense canviar l'orientació.
    def _on_trajectory_depth(self, idx, depth_mm):
        if idx < 0 or idx >= len(self._reg_screws_m):
            return
        if self._current_mode not in ("ik5", "ik6"):
            return
        viewer = self._inner
        if viewer is None:
            return

        cg = self._reg_screws_m[idx]
        axis_unit = cg["axis_unit"]
        p_approach = cg["p_approach_m"]
        depth_m = depth_mm * 0.001
        self._slider_goal_mm = float(depth_mm)
        self._slider_goal_t = time.monotonic()

        p_target_new = p_approach + depth_m * axis_unit

        T_new = viewer.T_target.copy()
        T_new[:3, 3] = p_target_new

        viewer.T_target = T_new
        viewer.T_ref_pos = T_new[:3, 3].copy()
        viewer.target_xyz = np.array([0.0, 0.0, 0.0])

        viewer.show_target()

        if hasattr(viewer, "_sync_all_sliders"):
            viewer._sync_all_sliders(recenter=True)

        if depth_mm % 5 == 0:
            print(
                f"[trajectory] {cg['name']} avanç {depth_mm} mm → "
                f"({p_target_new[0]*1000:+.1f}, {p_target_new[1]*1000:+.1f}, "
                f"{p_target_new[2]*1000:+.1f}) mm"
            )

    # El lliscador només es veu a IK6 i IK5.
    def _apply_trajectory_slider_visibility(self):
        if not hasattr(self, "_screw_panel") or self._screw_panel is None:
            return
        visible = self._current_mode in ("ik5", "ik6")
        self._screw_panel.set_trajectory_slider_visible(visible)

    # Cinemàtica inversa per a l'approach. Prova vuit llavors (la postura actual, zero i
    # sis d'aleatòries, sempre les mateixes) i itera amb DLS fins a 500 vegades per cada
    # una. Accepta una solució si la posició és a menys d'0,1 mm, l'eix X apunta bé i la
    # postura és vàlida (límits i col·lisions); d'entre les vàlides, es queda amb la més
    # propera a la posició actual.
    def _solve_ik(self, T_goal, iters=500):
        viewer = self._inner
        lo, hi = viewer._joint_limits()
        p_goal, x_goal = T_goal[:3, 3], T_goal[:3, 0]
        rng = np.random.default_rng(0)
        seeds = [viewer.q.copy(), np.zeros(6)] + [rng.uniform(lo, hi) for _ in range(6)]
        best = None
        for q in seeds:
            q = np.clip(q.copy(), lo, hi)
            for _ in range(iters):
                T = viewer._tcp_of(q)
                e = np.concatenate([p_goal - T[:3, 3], np.cross(T[:3, 0], x_goal)])
                if (
                    np.linalg.norm(e[:3]) < 1e-4
                    and np.linalg.norm(e[3:]) < 1e-3
                    and np.dot(T[:3, 0], x_goal) > 0
                ):
                    ok, _ = viewer._check_q_valid(q)
                    if ok:
                        d = float(np.max(np.abs(q - viewer.q)))
                        if best is None or d < best[0]:
                            best = (d, q.copy())
                    break
                q = np.clip(q + dls(compute_jacobian(viewer.robot, q), e, 0.02), lo, hi)
        if best is None:
            print("[approach] cap postura vàlida: límits d'articulació o col·lisió a l'objectiu")
            return None
        return best[1]

    # Treu de l'escena els actors amb aquests noms (els que ja no hi són s'ignoren).
    @staticmethod
    def _remove_actors(plotter, names):
        for name in names:
            try:
                plotter.remove_actor(name)
            except Exception:
                pass

    # Esborra el que ha dibuixat el botó Vector.
    def _clear_vector_actors(self):
        plotter = getattr(self._inner, "plotter", None)
        if plotter is None:
            return
        self._remove_actors(plotter, self._vector_actors)
        self._vector_actors = []
        plotter.render()

    # Esborra les vèrtebres i els cargols de l'escena, i els deixa a zero.
    def _remove_registered_scene(self):
        if self._inner is None:
            return
        plotter = getattr(self._inner, "plotter", None)
        if plotter is None:
            return
        self._remove_actors(plotter, getattr(self, "_reg_actors", []))
        self._reg_actors = []
        self._clear_vector_actors()
        self._reg_screws_m = []
        self._active_screw_idx = None
        self.stop_mando_feed()
        self.release_axis_lock()
        if hasattr(self, "_screw_panel") and self._screw_panel is not None:
            self._screw_panel.set_screws([])

    # En tancar: atura temporitzadors, l'avanç, la trajectòria i la broca, el hand-
    # guide; fa RESET de tots els motors (queden lliures), tanca la connexió amb el
    # Ventuno i tanca el visor.
    def cleanup(self):
        self._safety_timer.stop()
        if hasattr(self, "_axis_timer"):
            self._axis_timer.stop()
        self.stop_mando_feed()
        if self._traj_bar is not None:
            self._traj_bar.cleanup()
        if self._drill is not None:
            self._drill.abort()
        if getattr(self, "_currents_panel", None) is not None:
            self._currents_panel.stop()
        if self._hg_timer.isActive():
            self._hg_timer.stop()

        if self._hg_controller is not None:
            try:
                self._hg_controller.stop()
            except Exception as e:
                print(f"[cleanup] error aturant hand-guide: {e}")
            self._hg_controller = None

        if self._inner is not None:
            mc = getattr(self._inner, "motor_controller", None)
            if mc is not None and mc.is_connected:
                try:
                    mc.bus.reset_all()
                    time.sleep(0.15)
                    print("[cleanup] motors en RESET (blau)")
                except Exception as e:
                    print(f"[cleanup] error reset bus: {e}")
                try:
                    mc.disconnect()
                    print("[cleanup] daemon dels motors tancat")
                except Exception as e:
                    print(f"[cleanup] error disconnect: {e}")

        if self._inner is not None:
            try:
                self._inner.close()
            except Exception:
                pass
