# El visor del robot: és el cor del programa. Té el model del robot (carregat del URDF),
# l'objectiu de la punta (T_target), els lliscadors, l'escena 3D i, sobretot, el bucle
# de control de 100 Hz (_teleop_step) que apropa cada 10 ms el robot a l'objectiu. També
# porta la connexió amb els motors (a través de MotorController), la gestió del mando,
# el Home i el control de la col·lisió. Quan s'usa dins de l'app, la finestra és la de
# dins de la pantalla del robot (workspaces/robot.py), que n'amaga els botons propis i
# els substitueix pels seus; els botons d'aquí continuen existint i es premen per sota.
# Idea de fons: qualsevol cosa que l'usuari faci (moure un lliscador, l'approach, el
# mando) només canvia l'objectiu, i el bucle és qui mou el robot, comprovant límits i
# col·lisions abans d'acceptar cada pas.

import sys, os
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

import numpy as np
import pyvista as pv
from pyvistaqt import QtInteractor
from qtpy import QtWidgets, QtCore, QtGui
from qtpy.QtCore import Qt

from src.model.urdf_loader import load_urdf
from src.kinematics.forward import forward_kinematics
from src.kinematics.jacobian import compute_jacobian
from src.kinematics.manipulability import yoshikawa_position, adaptive_damping
from src.control.pose_error import pose_error
from src.control.dls_solver import dls
from src.collision.collision_loader import load_collisions
from src.collision.checker import check_collisions_with_margin
from src.math.transforms import Rx, Ry, Rz, make_T, axis_angle_to_R
from src.hardware.motor_config import load_motor_config
from src.hardware.motor_controller import MotorController
from scripts.viewer_capcals_patch import capcal_manager_init, set_capcal as _set_capcal

# Colors del visor, en gris i blanc; el vermell només per a les peces en col·lisió.
COLORS = {
    'bg_window': '#000000',
    'panel': '#1c1c1e',
    'panel_border': '#2c2c2e',
    'accent_q': '#8e8e93',
    'accent_x': '#8e8e93',
    'accent_warn': '#8e8e93',
    'accent_err': '#ff453a',
    'text': '#ffffff',
    'button_bg': '#2c2c2e',
    'button_hover': '#3a3a3c',
    'bg_3d': '#1c1c1e',
    'robot_color': '#8e8e93',
    'target_reached_tint': '#a0a0a5',
}


# Límits de les sis articulacions (radians). El del J6 es mou amb un centre, perquè la
# broca pot fer moltes voltes.
JOINT_LOWER = np.array([-np.pi / 2, -np.pi / 6, -np.pi / 2.2, -np.pi / 2, -np.pi / 2, -np.pi])
JOINT_UPPER = np.array([np.pi / 2, np.pi / 2, np.pi / 2, np.pi / 2, np.pi / 6, np.pi])


# Paràmetres del bucle de control. CONTROL_DT és el període (10 ms, 100 Hz). KP_POS i
# KP_ORI multipliquen l'error de posició i d'orientació. MAX_JOINT_SPEED és la velocitat
# màxima de cada articulació (60 graus per segon). Home i approach van a 20 graus per
# segon.
CONTROL_DT = 0.01
KP_POS = 5.0                            # Quant corro segons el que em falta
KP_ORI = 3.0
MAX_JOINT_SPEED = np.deg2rad(60)

HOME_SPEED_DEG_S = 20
APPROACH_SPEED_DEG_S = 20

HOME_JOINT_SPEED = np.deg2rad(HOME_SPEED_DEG_S)
APPROACH_JOINT_SPEED = np.deg2rad(APPROACH_SPEED_DEG_S)

# Amortiment del DLS: oscil·la entre un mínim (0,005) i un màxim (0,3), i el llindar de
# manipulabilitat per sota del qual comença a pujar.
LAMBDA_MIN = 0.005
LAMBDA_MAX = 0.3
W_THRESHOLD = 0.003

# Pes del filtre exponencial que suavitza l'error abans de resoldre (0,15: com més baix,
# més suau i més lent).
ERROR_SMOOTH_ALPHA = 0.15

# Tolerància per donar l'objectiu com a assolit: 1 mm de posició i 0,01 rad
# d'orientació.
TOL_POS = 0.001
TOL_ORI = 0.01

# Marge de seguretat de les col·lisions: 5 mm.
SAFETY_MARGIN = 0.005

# Quan l'eix del cargol està bloquejat, la punta avança com a màxim a 3 mm/s i la
# profunditat ordenada no pot anar més d'1 mm per davant de la real.
AXIS_MAX_SPEED = 0.003
AXIS_MAX_LEAD = 0.001

# Recorregut dels lliscadors de la punta: 20 cm en posició i 60 graus en orientació, i
# els multiplicadors per passar a enters.
XYZ_RANGE = 0.20
RPY_RANGE = np.pi / 3
XYZ_MULT = 4000
RPY_MULT = 4000


# Fila d'un lliscador amb el seu nom a l'esquerra i el valor a la dreta, a la fila row de la
# graella. Retorna el lliscador i l'etiqueta del valor.
def _slider_row(grid, row, name, lo, hi, object_name=None):
    name_lbl = QtWidgets.QLabel(name)
    name_lbl.setFixedWidth(28)
    name_lbl.setStyleSheet("font-weight: 600; color: #aeaeb2;")

    slider = QtWidgets.QSlider(Qt.Horizontal)
    if object_name:
        slider.setObjectName(object_name)
    slider.setMinimum(lo)
    slider.setMaximum(hi)
    slider.setValue(0)

    val_lbl = QtWidgets.QLabel("0.000")
    val_lbl.setFixedWidth(60)
    val_lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
    val_lbl.setStyleSheet("font-family: Menlo, monospace; color: #aeaeb2;")

    grid.addWidget(name_lbl, row, 0)
    grid.addWidget(slider, row, 1)
    grid.addWidget(val_lbl, row, 2)
    return slider, val_lbl


# Classe del visor.
class ViewerDLSPro(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()

        # Estat del mando: si està actiu, l'última lectura, el servei compartit, els
        # guanys (0,28) i el filtre (mando_ema_alpha), els límits de velocitat de la punta (3
        # cm/s i 25 graus/s) i el zero (lectura i posició de la punta en el moment de
        # fixar-lo).
        self.mando_active = False
        self.mando_raw = [0, 0, 0, 0, 0, 0]
        self._mando_svc = None

        self.mando_gain_xyz = 0.28
        self.mando_gain_rpy = 0.28
        self.mando_ema_alpha = 0.25
        self.mando_comp_filt = None
        self.mando_max_lin_speed = 0.03
        self.mando_max_ang_speed = np.deg2rad(25)
        self.mando_cmd_pose = None
        self.mando_last_tick = None

        self.mando_zero_raw = None
        self.mando_zero_tcp = None

        # Càrrega del robot: el model (URDF), les formes de col·lisió, el capçal actiu i
        # la configuració dels motors. El port del robot ve de les preferències. El
        # controlador de motors es crea però no es connecta.
        self.robot = load_urdf(os.path.join(ROOT, "config", "cobot.urdf"))
        self.prims = load_collisions(os.path.join(ROOT, "config", "collision_geometry.yaml"))
        capcal_manager_init(self)
        self.motor_config = load_motor_config(os.path.join(ROOT, "config", "motor_config.yaml"))

        from scripts.neurospine_app.preferences import load_preferences, DEFAULT_PREFS

        try:
            robot_port = load_preferences().get("robot_port", DEFAULT_PREFS["robot_port"])
        except Exception as e:
            print(f"[motors] no s'han pogut llegir les preferències: {e}")
            robot_port = DEFAULT_PREFS["robot_port"]
        print(f"[motors] port del robot: {robot_port}")
        self.motor_controller = MotorController(self.motor_config, port=robot_port)
        self.mirror_active = False

        # El mando també es dibuixa com un robot (7 articulacions), col·locat amb un
        # desplaçament i un gir de 180 graus. Les constants de conversió dels encoders
        # venen de mando_service.
        self.mando_robot = load_urdf(os.path.join(ROOT, "config", "mando6dof.urdf"))
        self.mando_offset = np.array([0.17, -0.2, 0.0])
        self.mando_yaw_deg = 180.0
        self.mando_actors = {}
        from neurospine_app.mando_service import PULSOS_PER_VOLTA, DIAMETRE_CORRO_MM

        self.mando_pulsos_per_volta = PULSOS_PER_VOLTA
        self.mando_diametre_corro_mm = DIAMETRE_CORRO_MM

        # Estat inicial: angles a zero, posició de la punta calculada i objectiu igual a
        # la punta. target_xyz i target_rpy són els desplaçaments sobre la posició de
        # referència que marquen els lliscadors.
        self.q = np.zeros(6)
        self.poses = forward_kinematics(self.robot, self.q)

        self.T_ref_pos = self.poses["tcp_link"][:3, 3].copy()
        self.R_target_initial = self.poses["tcp_link"][:3, :3].copy()

        self.T_target = self.poses["tcp_link"].copy()
        self.target_xyz = np.array([0.0, 0.0, 0.0])
        self.target_rpy = np.array([0.0, 0.0, 0.0])

        # Error suavitzat i les peces en col·lisió.
        self.e_smoothed = np.zeros(6)
        self.blocked_violating = set()

        self._updating_sliders = False

        # Mode del visor (FK, IK o MANDO) i banderes d'estat: hand-guide actiu, angle
        # forçat del J6 en IK5, centre del J6, objectiu del Home, velocitat del moviment
        # lent, l'eix bloquejat (si n'hi ha) i el marc de referència dels lliscadors
        # (món o TCP).
        self.mode = "IK"

        self._handguide_active = False

        self._j6_ik_override = None

        self._j6_center = 0.0

        self._homing_goal = None
        self._slow_until_reached = False
        self._homing_speed = HOME_JOINT_SPEED

        self.axis_constraint = None

        self.ik_frame = "world"
        self._tcp_rebase_timer = QtCore.QTimer(self)
        self._tcp_rebase_timer.setSingleShot(True)
        self._tcp_rebase_timer.timeout.connect(self._rebase_tcp_frame)

        self.setWindowTitle("Cobot OS — DLS Pro Edition")
        self.resize(1700, 950)
        self._apply_style()
        self._build_ui()
        self._setup_3d_scene()
        self._update_mode_ui()

        # Engega el bucle de control cada 10 ms.
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self._teleop_step)
        self.timer.start(int(CONTROL_DT * 1000))

    # Dibuixa l'objectiu a T_target.
    def show_target(self):
        for actor in self.target_actors:
            actor.user_matrix = self.T_target

    # Fa de T el nou objectiu i la nova referència dels lliscadors, que tornen a zero.
    def _retarget(self, T):
        self.T_target = T.copy()
        self.T_ref_pos = T[:3, 3].copy()
        self.R_target_initial = T[:3, :3].copy()
        self.target_xyz = np.zeros(3)
        self.target_rpy = np.zeros(3)

    # Posa l'objectiu a la punta actual (i els lliscadors a zero), perquè no hi hagi
    # salts en canviar de mode o després d'un moviment.
    def sync_target_to_current(self):
        self.poses = forward_kinematics(self.robot, self.q)
        self._retarget(self.poses["tcp_link"])
        self.e_smoothed = np.zeros(6)
        self.show_target()
        self._sync_all_sliders(recenter=True)

    # Full d'estil del visor.
    def _apply_style(self):
        self.setStyleSheet(f"""
            QMainWindow {{ background-color: {COLORS['bg_window']}; }}
            QWidget#CentralWidget {{ background-color: {COLORS['bg_window']}; }}
            QWidget {{ color: {COLORS['text']};
                       font-family: 'Helvetica Neue', Helvetica, Arial, sans-serif;
                       font-size: 13px; }}

            QFrame#ApplePanel {{
                background-color: {COLORS['panel']};
                border-radius: 16px;
                border: 1px solid {COLORS['panel_border']};
            }}
            QLabel, QSlider, QCheckBox {{ background-color: transparent; }}

            QPushButton {{
                background-color: {COLORS['button_bg']};
                border: 1px solid #3a3a3c;
                border-radius: 8px;
                padding: 10px 14px;
                font-weight: 600;
                font-size: 13px;
            }}
            QPushButton:hover {{ background-color: {COLORS['button_hover']}; }}
            QPushButton:pressed {{ background-color: #505055; }}
            QPushButton:checked {{
                background-color: {COLORS['accent_q']};
                border: 1px solid {COLORS['accent_q']};
            }}

            QTextEdit {{
                background-color: #121214;
                border: 1px solid {COLORS['panel_border']};
                border-radius: 12px;
                font-family: 'SF Mono', Consolas, monospace;
                font-size: 12px;
                padding: 12px;
                color: #e5e5ea;
            }}

            QSlider::groove:horizontal {{ background: #3a3a3c; height: 4px; border-radius: 2px; }}
            QSlider::sub-page:horizontal {{ background: {COLORS['accent_q']}; border-radius: 3px; }}
            QSlider::handle:horizontal {{ background: #ffffff; border: none;
                                           width: 14px; height: 14px;
                                           margin: -4px 0; border-radius: 7px; }}
            QSlider#CartSlider::sub-page:horizontal {{ background: {COLORS['accent_x']}; }}

            QCheckBox {{ spacing: 8px; }}
            QCheckBox::indicator {{ width: 18px; height: 18px;
                                     border-radius: 4px; border: 1px solid #8e8e93; }}
            QCheckBox::indicator:checked {{ background-color: {COLORS['accent_q']}; border: none; }}

            QLabel {{ font-weight: 500; letter-spacing: 0.3px; }}
            QLabel#Title {{ font-size: 14px; font-weight: 700; color: #ffffff;
                            margin-bottom: 8px; text-transform: uppercase;
                            letter-spacing: 1px; }}

            QSlider {{ background-color: transparent; }}
        """)

    # Munta la finestra: a l'esquerra, el 3D amb dos panells de lliscadors a sota; a la
    # dreta, els botons (mode, home, connectar, mirall, mando, parada) i les opcions de
    # col·lisions i objectiu.
    def _build_ui(self):
        central = QtWidgets.QWidget()
        central.setObjectName("CentralWidget")
        self.setCentralWidget(central)
        main = QtWidgets.QHBoxLayout(central)
        main.setContentsMargins(15, 15, 15, 15)
        main.setSpacing(15)

        left = QtWidgets.QVBoxLayout()
        left.setSpacing(15)

        self.view_container = QtWidgets.QFrame()
        self.view_container.setObjectName("ApplePanel")
        vc_layout = QtWidgets.QVBoxLayout(self.view_container)
        vc_layout.setContentsMargins(0, 0, 0, 0)

        self.plotter = QtInteractor(
            self.view_container,
            multi_samples=0,
            line_smoothing=False,
            point_smoothing=False,
            polygon_smoothing=False,
        )
        vc_layout.addWidget(self.plotter.interactor)
        left.addWidget(self.view_container, stretch=7)

        bottom = QtWidgets.QHBoxLayout()
        bottom.setSpacing(15)
        bottom.addWidget(self._create_joints_panel(), 1)
        bottom.addWidget(self._create_cart_panel(), 1)
        left.addLayout(bottom, stretch=0)

        main.addLayout(left, stretch=7)

        right = QtWidgets.QVBoxLayout()
        right.setSpacing(15)

        top = QtWidgets.QFrame()
        top.setObjectName("ApplePanel")
        top_layout = QtWidgets.QHBoxLayout(top)
        top_layout.setContentsMargins(15, 15, 15, 15)
        top_layout.setSpacing(15)

        btns = QtWidgets.QVBoxLayout()
        btns.setSpacing(10)

        self.btn_mode = QtWidgets.QPushButton("Mode: IK")
        self.btn_mode.setStyleSheet(
            f"background-color: {COLORS['accent_x']}; color: white; font-weight: bold;"
        )
        self.btn_mode.clicked.connect(self._on_mode_toggle)
        btns.addWidget(self.btn_mode)

        self.btn_zero = QtWidgets.QPushButton("Move to zero")
        self.btn_zero.clicked.connect(self._on_move_to_zero)
        btns.addWidget(self.btn_zero)

        self.btn_connect = QtWidgets.QPushButton("Connect motors (SIM)")
        self.btn_connect.setCheckable(True)
        self.btn_connect.clicked.connect(self._on_connect_motors)
        btns.addWidget(self.btn_connect)

        self.btn_mirror = QtWidgets.QPushButton("Mirror OFF")
        self.btn_mirror.setCheckable(True)
        self.btn_mirror.setEnabled(False)
        self.btn_mirror.clicked.connect(self._on_mirror_toggle)
        btns.addWidget(self.btn_mirror)

        self.btn_mando = QtWidgets.QPushButton("Mando 6DOF: OFF")
        self.btn_mando.setCheckable(True)
        self.btn_mando.clicked.connect(self._on_mando_toggle)
        btns.addWidget(self.btn_mando)

        self.btn_mando_control = QtWidgets.QPushButton("Mando Control: OFF")
        self.btn_mando_control.setCheckable(True)
        self.btn_mando_control.setEnabled(False)
        self.btn_mando_control.clicked.connect(self._on_mando_control_toggle)
        btns.addWidget(self.btn_mando_control)

        self.btn_mando_zero = QtWidgets.QPushButton("Set Mando Zero")
        self.btn_mando_zero.setEnabled(False)
        self.btn_mando_zero.clicked.connect(self._on_mando_set_zero)
        btns.addWidget(self.btn_mando_zero)

        self.btn_stop = QtWidgets.QPushButton("STOP")
        self.btn_stop.setStyleSheet(
            f"background-color: {COLORS['accent_err']}; color: white; border: none; font-weight: bold;"
        )
        self.btn_stop.clicked.connect(self._on_stop)
        btns.addWidget(self.btn_stop)

        btns.addStretch()
        top_layout.addLayout(btns, stretch=4)
        right.addWidget(top, stretch=8)

        options = QtWidgets.QFrame()
        options.setObjectName("ApplePanel")
        opt = QtWidgets.QVBoxLayout(options)
        opt.setContentsMargins(20, 15, 20, 15)
        title = QtWidgets.QLabel("OPTIONS")
        title.setObjectName("Title")
        opt.addWidget(title)

        opt_row = QtWidgets.QHBoxLayout()
        self.chk_collisions = QtWidgets.QCheckBox("Collision detection")
        self.chk_collisions.setChecked(True)
        opt_row.addWidget(self.chk_collisions)
        self.chk_target = QtWidgets.QCheckBox("Show target")
        self.chk_target.setChecked(True)
        self.chk_target.toggled.connect(self._on_target_visibility)
        opt_row.addWidget(self.chk_target)
        opt_row.addStretch()
        opt.addLayout(opt_row)
        right.addWidget(options, stretch=2)

        self._create_overlay_buttons()
        main.addLayout(right, stretch=0)

    # Panell de sis lliscadors, un per articulació, amb els seus límits.
    def _create_joints_panel(self):
        self.joints_panel = QtWidgets.QFrame()
        self.joints_panel.setObjectName("ApplePanel")
        layout = QtWidgets.QVBoxLayout(self.joints_panel)
        layout.setContentsMargins(20, 15, 20, 15)

        grid = QtWidgets.QGridLayout()
        grid.setVerticalSpacing(10)
        grid.setHorizontalSpacing(15)

        self.joint_sliders = []
        self.joint_labels = []

        for i in range(6):
            slider, val_lbl = _slider_row(
                grid, i, f"J{i + 1}", int(JOINT_LOWER[i] * 1000), int(JOINT_UPPER[i] * 1000)
            )
            self.joint_sliders.append(slider)
            self.joint_labels.append(val_lbl)
            slider.valueChanged.connect(lambda v, idx=i: self._on_joint_slide(idx, v))

        layout.addLayout(grid)
        layout.addStretch()
        return self.joints_panel

    # Panell de sis lliscadors de la punta: x, y, z (±20 cm) i roll, pitch, yaw (±60
    # graus).
    def _create_cart_panel(self):
        self.cart_panel = QtWidgets.QFrame()
        self.cart_panel.setObjectName("ApplePanel")
        layout = QtWidgets.QVBoxLayout(self.cart_panel)
        layout.setContentsMargins(20, 15, 20, 15)

        grid = QtWidgets.QGridLayout()
        grid.setVerticalSpacing(10)
        grid.setHorizontalSpacing(15)

        self.xyz_sliders = []
        self.xyz_labels = []
        self.rpy_sliders = []
        self.rpy_labels = []

        for i in range(3):
            slider, val_lbl = _slider_row(
                grid,
                i,
                "XYZ"[i],
                int(-XYZ_RANGE * XYZ_MULT),
                int(XYZ_RANGE * XYZ_MULT),
                "CartSlider",
            )
            self.xyz_sliders.append(slider)
            self.xyz_labels.append(val_lbl)
            slider.sliderReleased.connect(self._schedule_tcp_rebase)
            slider.valueChanged.connect(lambda v, idx=i: self._on_xyz_slide(idx, v))

        for i in range(3):
            slider, val_lbl = _slider_row(
                grid,
                i + 3,
                "RPY"[i],
                int(-RPY_RANGE * RPY_MULT),
                int(RPY_RANGE * RPY_MULT),
                "CartSlider",
            )
            self.rpy_sliders.append(slider)
            self.rpy_labels.append(val_lbl)
            slider.sliderReleased.connect(self._schedule_tcp_rebase)
            slider.valueChanged.connect(lambda v, idx=i: self._on_rpy_slide(idx, v))

        layout.addLayout(grid)
        layout.addStretch()
        return self.cart_panel

    # Botons flotants sobre el 3D per canviar de càmera (isomètrica, planta, davant,
    # esquerra, dreta).
    def _create_overlay_buttons(self):
        self.view_bar = QtWidgets.QFrame(self.view_container)
        self.view_bar.setStyleSheet("""
            QFrame {
                background-color: #1c1c1e;
                border: 1px solid #3a3a3c;
                border-radius: 8px;
            }
        """)
        vb_layout = QtWidgets.QVBoxLayout(self.view_bar)
        vb_layout.setContentsMargins(4, 4, 4, 4)
        vb_layout.setSpacing(2)

        btn_style = """
            QPushButton {
                background-color: transparent;
                color: #aeaeb2;
                border: none;
                border-radius: 5px;
                padding: 6px 4px;
                font-weight: 600;
                font-size: 10px;
                min-width: 44px;
                max-width: 44px;
                min-height: 26px;
                max-height: 26px;
                letter-spacing: 0.5px;
            }
            QPushButton:hover {
                background-color: rgba(255, 255, 255, 0.06);
                color: #ffffff;
            }
            QPushButton:checked {
                background-color: rgba(255, 255, 255, 0.12);
                color: #ffffff;
            }
        """

        self._view_group = QtWidgets.QButtonGroup(self)
        self._view_group.setExclusive(True)

        specs = [
            ("Iso", "iso"),
            ("Dalt", "top"),
            ("Davant", "front"),
            ("Esq.", "left"),
            ("Dreta", "right"),
        ]

        self._view_buttons = {}
        for label, tag in specs:
            btn = QtWidgets.QPushButton(label, self.view_bar)
            btn.setCheckable(True)
            btn.setCursor(QtCore.Qt.PointingHandCursor)
            btn.setStyleSheet(btn_style)
            btn.clicked.connect(lambda _checked, t=tag: self._set_camera(t))
            self._view_group.addButton(btn)
            vb_layout.addWidget(btn)
            self._view_buttons[tag] = btn

        self._view_buttons["iso"].setChecked(True)
        self.view_bar.adjustSize()
        self._mask_view_bar()
        self.view_container.installEventFilter(self)
        self._position_view_bar()

    # Dona la forma arrodonida a la barra de càmeres.
    def _mask_view_bar(self):
        path = QtGui.QPainterPath()
        path.addRoundedRect(QtCore.QRectF(self.view_bar.rect()), 8, 8)
        self.view_bar.setMask(QtGui.QRegion(path.toFillPolygon().toPolygon()))

    # Reposiciona la barra de càmeres.
    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._position_view_bar()

    # Quan es mostra la finestra, es torna a col·locar la barra de càmeres.
    def showEvent(self, event):
        super().showEvent(event)
        QtCore.QTimer.singleShot(0, self._position_view_bar)

    # Col·loca la barra de càmeres a la cantonada de dalt a l'esquerra del 3D, amb un marge de 12 píxels.
    def _position_view_bar(self):
        if not hasattr(self, "view_bar") or self.view_bar is None:
            return
        margin = 12
        self.view_bar.adjustSize()
        self._mask_view_bar()
        self.view_bar.move(margin, margin)
        self.view_bar.raise_()

    # Reposiciona la barra de càmeres quan canvia la mida del 3D.
    def eventFilter(self, obj, event):
        if obj is getattr(self, "view_container", None) and event.type() in (
            QtCore.QEvent.Resize,
            QtCore.QEvent.Show,
        ):
            self._position_view_bar()
        return super().eventFilter(obj, event)

    # Prepara l'escena 3D: llums, terra, i una peça per cada part del robot amb el seu
    # dibuix STL (col·locada amb la seva posició visual), i les dues triades d'eixos (la
    # de la punta i la de l'objectiu, que és translúcida).
    def _setup_3d_scene(self):
        self.plotter.set_background(COLORS['bg_3d'])

        self.plotter.add_light(
            pv.Light(position=(3, 3, 4), focal_point=(0, 0, 0.5), color='white', intensity=0.6)
        )
        self.plotter.add_light(
            pv.Light(position=(-3, -1, 2), focal_point=(0, 0, 0.5), color='white', intensity=0.4)
        )
        self.plotter.add_light(pv.Light(light_type='headlight', intensity=0.15))

        floor = pv.Plane(
            center=(0, 0, -0.001),
            direction=(0, 0, 1),
            i_size=3.0,
            j_size=3.0,
            i_resolution=25,
            j_resolution=25,
        )
        self.plotter.add_mesh(floor, color='#2c2c2e', style='wireframe', line_width=1, opacity=0.2)
        slab = pv.Plane(center=(0, 0, -0.005), direction=(0, 0, 1), i_size=3.0, j_size=3.0)
        self.plotter.add_mesh(slab, color='#0e0e10', opacity=0.9, lighting=False)

        self.stl_actors = {}
        for link_name, link in self.robot.links.items():
            if not link.mesh:
                continue
            mesh_path = os.path.join(ROOT, "config", link.mesh)
            mesh = pv.read(mesh_path)

            R_vis = Rz(link.visual_rpy[2]) @ Ry(link.visual_rpy[1]) @ Rx(link.visual_rpy[0])
            T_vis = make_T(R_vis, link.visual_xyz)
            mesh.transform(T_vis, inplace=True)

            actor = self.plotter.add_mesh(
                mesh,
                color=COLORS['robot_color'],
                smooth_shading=False,
                specular=0.4,
                specular_power=10,
                ambient=0.25,
                diffuse=0.75,
            )
            actor.user_matrix = self.poses[link_name]
            self.stl_actors[link_name] = actor

        self.tip_actors = self._make_triad(scale=0.08, ghost=False)
        self.target_actors = self._make_triad(scale=0.07, ghost=True)
        self._update_triads()

        self._set_camera('iso')

    # Tres fletxes per mostrar els eixos d'un punt.
    def _make_triad(self, scale=0.07, ghost=False):
        colors = ['#ffffff', '#8e8e93', '#48484a']
        opacity = 0.3 if ghost else 0.9
        actors = []
        R_home = forward_kinematics(self.robot, np.zeros(6))["tcp_link"][:3, :3]
        directions = [tuple(R_home.T[:, i]) for i in range(3)]
        for i, c in enumerate(colors):
            arrow = pv.Arrow(
                start=(0, 0, 0),
                direction=directions[i],
                tip_length=0.25,
                shaft_radius=0.02,
                scale=scale,
            )
            actors.append(self.plotter.add_mesh(arrow, color=c, opacity=opacity, lighting=False))
        return actors

    # Mou les triades a la punta i a l'objectiu.
    def _update_triads(self):
        T_ee = self.poses["tcp_link"]
        for actor in self.tip_actors:
            actor.user_matrix = T_ee
        self.show_target()

    # Posa la càmera en una de les vistes predefinides.
    def _set_camera(self, mode):
        focal = (0.0, 0.0, 0.15)
        views = {
            'iso': {'eye': (0.85, 0.85, 0.95), 'up': (0.0, 0.0, 1.0)},
            'top': {'eye': (0.0, 0.0, 1.25), 'up': (1.0, 0.0, 0.0)},
            'front': {'eye': (1.05, 0.0, 0.45), 'up': (0.0, 0.0, 1.0)},
            'left': {'eye': (0.0, 1.05, 0.45), 'up': (0.0, 0.0, 1.0)},
            'right': {'eye': (0.0, -1.05, 0.45), 'up': (0.0, 0.0, 1.0)},
        }

        v = views.get(mode)
        if v is None:
            return

        self.plotter.camera_position = [v['eye'], focal, v['up']]
        self.plotter.render()

        if hasattr(self, "_view_buttons") and mode in self._view_buttons:
            btn = self._view_buttons[mode]
            if not btn.isChecked():
                btn.setChecked(True)

    # Canvia entre FK i IK (botó del visor; l'app fa servir el coordinador de modes).
    def _on_mode_toggle(self):
        if self.mode == "IK":
            self.mode = "FK"
        else:
            self.mode = "IK"
            self.sync_target_to_current()

        self.e_smoothed = np.zeros(6)
        self._update_mode_ui()

    # Activa els lliscadors que toquen segons el mode i mostra o amaga l'objectiu.
    def _update_mode_ui(self):
        if self.mode == "IK":
            for s in self.joint_sliders:
                s.setEnabled(False)
            for s in self.xyz_sliders + self.rpy_sliders:
                s.setEnabled(True)
            self.btn_mode.setText("Mode: IK")
            self.btn_mode.setStyleSheet(
                f"background-color: {COLORS['accent_x']}; color: white; font-weight: bold;"
            )
        elif self.mode == "FK":
            for s in self.joint_sliders:
                s.setEnabled(True)
            for s in self.xyz_sliders + self.rpy_sliders:
                s.setEnabled(False)
            self.btn_mode.setText("Mode: FK")
            self.btn_mode.setStyleSheet(
                f"background-color: {COLORS['accent_q']}; color: white; font-weight: bold;"
            )
        else:
            for s in self.joint_sliders:
                s.setEnabled(False)
            for s in self.xyz_sliders + self.rpy_sliders:
                s.setEnabled(False)
            self.btn_mode.setText("Mode: MANDO")
            self.btn_mode.setStyleSheet(
                f"background-color: {COLORS['accent_warn']}; color: white; font-weight: bold;"
            )

        target_visible = (self.mode == "IK") and self.chk_target.isChecked()
        for actor in self.target_actors:
            actor.SetVisibility(target_visible)

    # Límits actuals de les articulacions (el del J6 depèn del seu centre).
    def _joint_limits(self):
        lower, upper = JOINT_LOWER.copy(), JOINT_UPPER.copy()
        lower[5] = self._j6_center - np.pi
        upper[5] = self._j6_center + np.pi
        return lower, upper

    # Recentra el rang del J6 al voltant d'un angle (després d'haver fet servir la
    # broca).
    def set_j6_center(self, center):
        self._j6_center = float(center)
        slider = self.joint_sliders[5]
        self._updating_sliders = True
        slider.setMinimum(int(round((self._j6_center - np.pi) * 1000)))
        slider.setMaximum(int(round((self._j6_center + np.pi) * 1000)))
        slider.setValue(int(self.q[5] * 1000))
        self._updating_sliders = False

    # Canvia de capçal (veure viewer_capcals_patch.py).
    def set_capcal(self, nom):
        if nom != self.capcal_manager.active_nom:
            _set_capcal(self, nom)

    # Cancel·la el moviment lent en curs (Home o approach).
    def cancel_motion(self):
        self._homing_goal = None
        self._slow_until_reached = False

    # Diu si un conjunt d'angles és vàlid: dins dels límits i sense col·lisió (si la
    # detecció està activada). Retorna també les peces que col·lisionen.
    def _check_q_valid(self, q_test):
        q_clipped = np.clip(q_test, *self._joint_limits())
        if not np.allclose(q_clipped, q_test):
            return False, set()

        if self.chk_collisions.isChecked():
            has_violation, pairs = check_collisions_with_margin(
                self.robot, q_test, self.prims, margin=SAFETY_MARGIN
            )
            if has_violation:
                return False, {link for pair in pairs for link in pair}

        return True, set()

    # Posa tots els lliscadors i etiquetes als valors actuals, sense disparar els seus
    # senyals.
    def _sync_all_sliders(self, recenter=True):
        self._updating_sliders = True

        for i, slider in enumerate(self.joint_sliders):
            slider.setValue(int(self.q[i] * 1000))
            self.joint_labels[i].setText(f"{self.q[i]:.3f}")

        for i, slider in enumerate(self.xyz_sliders):
            if recenter:
                slider.setMinimum(int(-XYZ_RANGE * XYZ_MULT))
                slider.setMaximum(int(XYZ_RANGE * XYZ_MULT))
            slider.setValue(int(self.target_xyz[i] * XYZ_MULT))
            self.xyz_labels[i].setText(f"{self.target_xyz[i]:.3f}")

        for i, slider in enumerate(self.rpy_sliders):
            if recenter:
                slider.setMinimum(int(-RPY_RANGE * RPY_MULT))
                slider.setMaximum(int(RPY_RANGE * RPY_MULT))
            slider.setValue(int(self.target_rpy[i] * RPY_MULT))
            self.rpy_labels[i].setText(f"{self.target_rpy[i]:.3f}")

        self._updating_sliders = False

    # Home: comprova que la posició de zero és vàlida i, si ho és, ordena un moviment
    # lent cap a ella a 20 graus per segon. Si hi ha un eix bloquejat, l'allibera. A
    # IK5, el J6 es deixa com és.
    def _on_move_to_zero(self):
        q_zero = np.zeros(6)
        if getattr(self, "_ik5dof", False):
            q_zero[5] = self.q[5]
        is_valid, violating = self._check_q_valid(q_zero)
        if not is_valid:
            self.blocked_violating = violating
            return

        self.blocked_violating = set()
        self._slow_until_reached = False
        if getattr(self, "axis_constraint", None) is not None:
            self.axis_constraint = None
            print("[eix] alliberat per anar a Home")
        self._homing_speed = HOME_JOINT_SPEED
        self._homing_goal = q_zero
        print(f"[home] cap a q = 0 a ≤{HOME_SPEED_DEG_S}°/s per joint")

    # Un pas del moviment lent (Home, approach o trajectòria): apropa cada articulació a
    # l'objectiu, la de més recorregut a la velocitat màxima i les altres proporcionals,
    # perquè arribin alhora. Comprova la col·lisió i, si n'hi ha, atura el moviment.
    # Retorna si hi ha moviment en curs.
    def _homing_step(self):
        if self._homing_goal is None:
            return False
        ik5 = getattr(self, "_ik5dof", False)
        if ik5:
            self._homing_goal[5] = self.q[5]
        delta = self._homing_goal - self.q
        big = float(np.max(np.abs(delta)))
        step = self._homing_speed * CONTROL_DT
        done = big <= step
        q_try = self._homing_goal.copy() if done else self.q + delta * (step / big)
        q_final, status, violating = self._try_q_collisions(self.q, q_try)
        if status == "blocked":
            print("[home] aturat: col·lisió")
            self.blocked_violating = violating
            done = True
        else:
            self.q[:] = q_final

        q_m = self.q.copy()
        if ik5 and self._j6_ik_override is not None:
            q_m[5] = self._j6_ik_override
        self._retarget(forward_kinematics(self.robot, q_m)["tcp_link"])
        self.e_smoothed = np.zeros(6)
        self.show_target()

        self._updating_sliders = True
        for i in range(6):
            self.joint_sliders[i].setValue(int(self.q[i] * 1000))
            self.joint_labels[i].setText(f"{self.q[i]:.3f}")
        self._updating_sliders = False

        if done:
            self._homing_goal = None
            self._sync_all_sliders(recenter=True)
            print("[home] fet")
        return True

    # STOP: desactiva el mirall, cancel·la el moviment, fa RESET de tots els motors i
    # deixa l'objectiu a la punta actual.
    def _on_stop(self):
        self.mirror_active = False
        self.cancel_motion()

        if self.motor_controller.is_connected:
            try:
                self.motor_controller.bus.reset_all()
                time.sleep(0.15)
            except Exception as e:
                print(f"[STOP] Error al reset del bus: {e}")

        self.btn_connect.setChecked(False)
        self.btn_mirror.setText("Mirror OFF")
        self.btn_mirror.setChecked(False)
        self.btn_mirror.setStyleSheet("")

        self.sync_target_to_current()

        print("[STOP] motors en RESET (blau). Cliqueu un mode per reactivar-los.")

    # Mostra o amaga l'objectiu (només en mode IK).
    def _on_target_visibility(self, checked):
        visible = checked and (self.mode == "IK")
        for actor in self.target_actors:
            actor.SetVisibility(visible)

    # Connectar motors. La primera vegada: obre la connexió, llegeix la posició real
    # dels motors i l'adopta, activa l'arrencada lenta, passa els motors a mode posició
    # a la posició actual i envia la posició. Si ja hi havia connexió i s'ha tornat a
    # marcar, fa RESET i repeteix el procés. Si es desmarca, fa RESET i deixa els motors
    # lliures.
    def _on_connect_motors(self):
        if not self.motor_controller.is_connected:
            try:
                self.motor_controller.connect()
                self._adopt_recent_feedback()
                self.motor_controller.start_slow()
                self.motor_controller.enable_position_control_at(self.q)
                time.sleep(0.1)
                try:
                    self.motor_controller.send_q(self.q)
                except Exception as e:
                    print(f"[connect] error send_q inicial: {e}")

                self.btn_connect.setChecked(True)
                self.btn_mirror.setEnabled(True)
                print("[connect] motors connectats i activats")
            except Exception as e:
                print(f"[connect] Error connectant: {e}")
                self.btn_connect.setChecked(False)
            return

        if self.btn_connect.isChecked():
            try:
                self.motor_controller.bus.reset_all()
                time.sleep(0.3)
                self._adopt_recent_feedback()
                self.motor_controller.start_slow()
                self.motor_controller.enable_position_control_at(self.q)
                time.sleep(0.1)
                for _ in range(3):
                    try:
                        self.motor_controller.send_q(self.q)
                        time.sleep(0.03)
                    except Exception as e:
                        print(f"[connect] error send_q: {e}")
                        break
                self.btn_mirror.setEnabled(True)
                print("[connect] motors reactivats (RESET → POSITION_MODE)")
            except Exception as e:
                print(f"[connect] error reactivant: {e}")
                self.btn_connect.setChecked(False)
            return

        if self.mirror_active:
            self.mirror_active = False
            self.btn_mirror.setText("Mirror OFF")
            self.btn_mirror.setChecked(False)
            self.btn_mirror.setStyleSheet("")

        try:
            self.motor_controller.bus.reset_all()
            time.sleep(0.1)
        except Exception as e:
            print(f"[connect] error reset: {e}")

        self.btn_mirror.setEnabled(False)
        print("[connect] motors en RESET (blau)")

    # Llegeix la posició real dels motors i la fa servir com a posició del model (així
    # el 3D i el robot real coincideixen).
    def _adopt_recent_feedback(self):
        try:
            q_real = self.motor_controller.recent_q()
        except Exception:
            q_real = None
        if q_real is None:
            return
        self.adopt_measured_q(q_real)
        print(f"[connect] posició real dels motors: q = {np.round(np.degrees(self.q), 1)}°")

    # Adopta uns angles mesurats: refà el model, l'objectiu, el mando i els lliscadors.
    def adopt_measured_q(self, q):
        self.q = np.asarray(q, dtype=float).copy()
        self._homing_goal = None
        self._slow_until_reached = False
        self.poses = forward_kinematics(self.robot, self.q)
        self._retarget(self.poses["tcp_link"])
        self.mando_cmd_pose = None
        self.mando_comp_filt = None
        self.mando_last_tick = None
        if getattr(self, "axis_constraint", None) is not None:
            for k in ("s_cmd", "s_goal", "written"):
                self.axis_constraint.pop(k, None)
        for link_name, actor in self.stl_actors.items():
            actor.user_matrix = self.poses[link_name]
        self._update_triads()
        self._sync_all_sliders(recenter=True)

    # Mirall: quan està ON, el bucle envia cada angle als motors; si no, el robot només
    # es mou a la pantalla.
    def _on_mirror_toggle(self):
        self.mirror_active = self.btn_mirror.isChecked()
        if self.mirror_active:
            self.btn_mirror.setText("Mirror ON")
            self.btn_mirror.setStyleSheet(
                f"background-color: {COLORS['accent_x']}; color: white; font-weight: bold;"
            )
        else:
            self.btn_mirror.setText("Mirror OFF")
            self.btn_mirror.setStyleSheet("")

    # Lliscador d'una articulació (mode FK). El pas es limita a la velocitat màxima i
    # només s'accepta si l'angle és vàlid; si no ho és, el lliscador torna enrere.
    def _on_joint_slide(self, idx, int_val):
        if self._updating_sliders or self.mode != "FK":
            return

        val = int_val / 1000.0

        max_delta = MAX_JOINT_SPEED * CONTROL_DT
        delta = val - self.q[idx]
        if abs(delta) > max_delta:
            val = self.q[idx] + np.sign(delta) * max_delta

        q_test = self.q.copy()
        q_test[idx] = val

        is_valid, violating = self._check_q_valid(q_test)

        if is_valid:
            self.q = q_test
            self.blocked_violating = set()
            self.joint_labels[idx].setText(f"{val:.3f}")

            self._updating_sliders = True
            self.joint_sliders[idx].setValue(int(val * 1000))
            self._updating_sliders = False
        else:
            self.blocked_violating = violating
            self._updating_sliders = True
            self.joint_sliders[idx].setValue(int(self.q[idx] * 1000))
            self.joint_labels[idx].setText(f"{self.q[idx]:.3f}")
            self._updating_sliders = False

    # Lliscador de posició de la punta (mode IK): actualitza l'objectiu.
    def _on_xyz_slide(self, idx, int_val):
        if self._updating_sliders or self.mode != "IK":
            return
        val = int_val / XYZ_MULT
        self.target_xyz[idx] = val
        self.xyz_labels[idx].setText(f"{val:.3f}")
        self._rebuild_target()
        self._schedule_tcp_rebase()

    # Lliscador d'orientació de la punta (mode IK).
    def _on_rpy_slide(self, idx, int_val):
        if self._updating_sliders or self.mode != "IK":
            return
        val = int_val / RPY_MULT
        self.target_rpy[idx] = val
        self.rpy_labels[idx].setText(f"{val:.3f}")
        self._rebuild_target()
        self._schedule_tcp_rebase()

    # Calcula l'objectiu a partir dels lliscadors: la posició de referència més el
    # desplaçament, i la rotació de referència girada pels tres angles. Si el marc és
    # TCP, els eixos dels lliscadors són els de la punta, no els del món.
    def _rebuild_target(self):
        if not hasattr(self, "T_ref_pos"):
            self.T_ref_pos = self.T_target[:3, 3].copy()

        R_delta = Rz(self.target_rpy[2]) @ Ry(self.target_rpy[1]) @ Rx(self.target_rpy[0])

        if self.ik_frame == "tcp":
            R_jog = self._tcp_jog_axes(self.R_target_initial)
            pos_final = self.T_ref_pos + R_jog @ self.target_xyz
            R_final = R_jog @ R_delta @ R_jog.T @ self.R_target_initial
        else:
            pos_final = self.T_ref_pos + self.target_xyz
            R_final = R_delta @ self.R_target_initial

        self.T_target = make_T(R_final, pos_final)
        self.show_target()

    # Orientació dels eixos dels lliscadors quan el marc és el de la punta.
    def _tcp_jog_axes(self, R_tcp):
        R_home = forward_kinematics(self.robot, np.zeros(6))["tcp_link"][:3, :3]
        return R_tcp @ R_home.T

    # Pren l'objectiu actual com a nova referència i posa els lliscadors a zero, perquè
    # tornin a tenir tot el recorregut.
    def _rebase_target_reference(self):
        self._retarget(self.T_target)
        self._sync_all_sliders(recenter=True)

    # Diu si l'usuari té algun lliscador de la punta premut.
    def _cart_slider_held(self):
        return any(s.isSliderDown() for s in self.xyz_sliders + self.rpy_sliders)

    # Amb el marc TCP, programa una nova referència 250 ms després de deixar anar el
    # lliscador.
    def _schedule_tcp_rebase(self):
        if self.ik_frame != "tcp" or self._cart_slider_held():
            return
        self._tcp_rebase_timer.start(250)

    # Fa la nova referència si hi ha cap desplaçament pendent.
    def _rebase_tcp_frame(self):
        if self.ik_frame != "tcp" or self.mode != "IK" or self._cart_slider_held():
            return
        if not (np.any(self.target_xyz) or np.any(self.target_rpy)):
            return
        self._rebase_target_reference()

    # Canvia entre el marc del món i el de la punta.
    def set_ik_frame(self, frame):
        if frame not in ("world", "tcp") or frame == self.ik_frame:
            return
        self._tcp_rebase_timer.stop()
        self._rebase_target_reference()
        self.ik_frame = frame
        print(f"[ik] marc de referència: {'TCP' if frame == 'tcp' else 'WORLD'}")

    # T de la punta per a uns angles. A IK5 es fa servir l'angle forçat del J6, perquè
    # la broca no es mogui en el càlcul.
    def _tcp_of(self, q):
        q_m = np.asarray(q, dtype=float).copy()
        if getattr(self, "_ik5dof", False) and self._j6_ik_override is not None:
            q_m[5] = self._j6_ik_override
        return forward_kinematics(self.robot, q_m)["tcp_link"]

    # Quan l'eix del cargol està bloquejat, projecta l'objectiu a la recta: només es pot
    # canviar la profunditat. La profunditat ordenada s'apropa a la desitjada a 3 mm/s
    # com a màxim i no passa de l'1 mm per davant de la real. La rotació de l'objectiu
    # es manté fixa.
    def _apply_axis_constraint(self):
        ac = self.axis_constraint
        if ac is None:
            return
        p_ref = ac["p_ref"]
        d = ac["axis"]
        p_t = self.T_target[:3, 3]
        last = ac.get("written")
        if last is None or float(np.linalg.norm(p_t - last)) > 1e-9:
            ac["s_goal"] = float(np.clip(np.dot(p_t - p_ref, d), ac["s_min"], ac["s_max"]))
        if "s_cmd" not in ac:
            ac["s_cmd"] = float(
                np.clip(np.dot(self._tcp_of(self.q)[:3, 3] - p_ref, d), ac["s_min"], ac["s_max"])
            )
        step = AXIS_MAX_SPEED * CONTROL_DT
        ac["s_cmd"] += float(np.clip(ac.get("s_goal", ac["s_cmd"]) - ac["s_cmd"], -step, step))
        s_act = float(np.dot(self._tcp_of(self.q)[:3, 3] - p_ref, d))
        ac["s_cmd"] = float(np.clip(ac["s_cmd"], s_act - AXIS_MAX_LEAD, s_act + AXIS_MAX_LEAD))
        T = self.T_target.copy()
        T[:3, 3] = p_ref + ac["s_cmd"] * d
        T[:3, :3] = ac["R"]
        ac["written"] = T[:3, 3].copy()
        self.T_target = T
        self.show_target()

    # Prova un pas: retalla als límits i, si hi ha col·lisió, prova amb la meitat, el
    # quart i el vuitè del pas. Si encara hi ha col·lisió, torna als angles actuals i
    # diu quines peces col·lisionen.
    def _try_q_collisions(self, q_current, q_new):
        q_clipped = np.clip(q_new, *self._joint_limits())

        if self.chk_collisions.isChecked():
            has_violation, pairs = check_collisions_with_margin(
                self.robot, q_clipped, self.prims, margin=SAFETY_MARGIN
            )
            if not has_violation:
                return q_clipped, "ok", set()

            for scale in [0.5, 0.25, 0.125]:
                q_partial = q_current + (q_clipped - q_current) * scale
                q_partial = np.clip(q_partial, *self._joint_limits())
                has_violation_p, _ = check_collisions_with_margin(
                    self.robot, q_partial, self.prims, margin=SAFETY_MARGIN
                )
                if not has_violation_p:
                    return q_partial, "ok", set()

            return q_current, "blocked", {link for pair in pairs for link in pair}
        else:
            return q_clipped, "ok", set()

    # El bucle de 100 Hz. Passos: (1) si el hand-guide és actiu, només es mira la
    # posició i no es mou res; (2) si hi ha un Home en curs, es fa un pas; amb el mando,
    # es calcula l'objectiu; amb l'eix bloquejat, es projecta; (3) cinemàtica directa
    # per saber on és la punta; (4) error entre la punta i l'objectiu; (5) jacobià; (6)
    # amb IK5 es treu la columna del J6 i es descarta el gir al voltant de l'eix de la
    # broca (es projecta l'error i el jacobià perpendicularment a aquest eix); (7)
    # l'error es multiplica pels guanys i es filtra; (8) amortiment segons la
    # manipulabilitat i resolució DLS; (9) velocitats limitades; (10) prova de
    # col·lisió; (11) es dibuixa; (12) si el mirall està actiu, s'envia als motors.
    def _teleop_step(self):
        if getattr(self, "_handguide_active", False):
            self.poses = forward_kinematics(self.robot, self.q)
            T_actual_passive = self.poses["tcp_link"]
            self.T_target = T_actual_passive.copy()
            self.T_ref_pos = T_actual_passive[:3, 3].copy()
            self.R_target_initial = T_actual_passive[:3, :3].copy()
            for link_name, actor in self.stl_actors.items():
                actor.user_matrix = self.poses[link_name]
            for actor in self.tip_actors:
                actor.user_matrix = self.poses["tcp_link"]
            return

        # Pas del moviment lent, i el mando i l'eix si no n'hi ha.
        homing = self._homing_step()
        if self.mode == "MANDO" and not homing:
            self._mando_apply_to_target()

        if not homing:
            self._apply_axis_constraint()

        ik5 = getattr(self, "_ik5dof", False)
        q_model = self.q.copy()
        if ik5 and self._j6_ik_override is not None:
            q_model[5] = self._j6_ik_override

        self.poses = forward_kinematics(self.robot, q_model)
        T_actual = self.poses["tcp_link"]

        if self.mode == "FK":
            self._retarget(T_actual)
            self.show_target()

        # Error i jacobià. A IK5 el J6 no es fa servir per apropar la punta: se'n treu
        # la columna del jacobià i, com que gira al voltant de l'eix de la broca, es
        # descarta de l'error i del jacobià la part que correspondria a girar al voltant
        # d'aquest eix.
        e_raw = pose_error(T_actual, self.T_target)

        J = compute_jacobian(self.robot, q_model)

        J_ik = J
        if ik5:
            J_ik = J[:, :5].copy()
            axis = J[3:6, 5]
            n_axis = np.linalg.norm(axis)
            if n_axis > 1e-9:
                a = axis / n_axis
                P = np.eye(3) - np.outer(a, a)
                e_raw[3:] = P @ e_raw[3:]
                J_ik[3:6, :] = P @ J_ik[3:6, :]

        # Guanys de l'error, filtre exponencial, i comprovació de si s'ha arribat.
        e_raw[:3] *= KP_POS
        e_raw[3:] *= KP_ORI

        self.e_smoothed = self.e_smoothed + ERROR_SMOOTH_ALPHA * (e_raw - self.e_smoothed)

        err_pos = np.linalg.norm(e_raw[:3]) / KP_POS
        err_ori = np.linalg.norm(e_raw[3:]) / KP_ORI
        target_reached = (err_pos < TOL_POS) and (err_ori < TOL_ORI)

        # Manipulabilitat, amortiment i resolució del DLS. Si l'approach és en curs, la
        # velocitat es limita als 20 graus per segon i, quan s'arriba, s'acaba.
        w = yoshikawa_position(J)
        lam = adaptive_damping(w, LAMBDA_MIN, LAMBDA_MAX, W_THRESHOLD)

        if ik5:
            q_dot = np.zeros(6)
            q_dot[:5] = dls(J_ik, self.e_smoothed, lam)
        else:
            q_dot = dls(J, self.e_smoothed, lam)
        if self._slow_until_reached:
            peak = float(np.max(np.abs(q_dot)))
            if peak > APPROACH_JOINT_SPEED:
                q_dot = q_dot * (APPROACH_JOINT_SPEED / peak)
            elif target_reached:
                self._slow_until_reached = False
                print("[approach] arribat")
        q_dot = np.clip(q_dot, -MAX_JOINT_SPEED, MAX_JOINT_SPEED)

        # Integra la velocitat durant 10 ms i prova el pas amb col·lisions. Si està
        # bloquejat, les peces implicades es pinten de vermell.
        q_new = self.q + q_dot * CONTROL_DT
        q_final, status, violating = self._try_q_collisions(self.q, q_new)
        self.q[:] = q_final

        if status == "blocked":
            display_violating = violating
        elif self.blocked_violating:
            display_violating = self.blocked_violating
            status = "blocked"
        else:
            display_violating = set()

        if self.mode == "IK":
            self._updating_sliders = True
            for i in range(6):
                self.joint_sliders[i].setValue(int(self.q[i] * 1000))
                self.joint_labels[i].setText(f"{self.q[i]:.3f}")
            self._updating_sliders = False

        self.poses = forward_kinematics(self.robot, self.q)
        for link_name, actor in self.stl_actors.items():
            actor.user_matrix = self.poses[link_name]
        for actor in self.tip_actors:
            actor.user_matrix = self.poses["tcp_link"]

        if status == "blocked":
            for link_name, actor in self.stl_actors.items():
                if link_name in display_violating:
                    actor.prop.color = COLORS['accent_err']
        elif target_reached:
            for actor in self.stl_actors.values():
                actor.prop.color = COLORS['target_reached_tint']
        else:
            for actor in self.stl_actors.values():
                actor.prop.color = COLORS['robot_color']

        if status == "ok":
            self.blocked_violating = set()

        # Si el mirall és actiu i hi ha motors connectats, s'envien els angles al robot
        # real. Si falla, es desactiva el mirall.
        if self.mirror_active and self.motor_controller.is_connected:
            try:
                self.motor_controller.send_q(self.q)
            except Exception as e:
                print(f"Error enviant q: {e}")
                self.mirror_active = False
                self.btn_mirror.setText("Mirror OFF")
                self.btn_mirror.setChecked(False)

        # Posa el mando 3D en la posició que toca.
        if self.mando_active:
            self._mando_update_poses()

    # Botó del mando: connecta o desconnecta.
    def _on_mando_toggle(self):
        if not self.mando_active:
            self._mando_connect()
        else:
            self._mando_disconnect()

    # Es posa a escoltar el servei del mando (mando_service.py), que ja està connectat,
    # i carrega el seu dibuix.
    def _mando_connect(self):
        try:
            from neurospine_app.mando_service import get_mando_service

            svc = get_mando_service()
        except Exception:
            svc = None

        if svc is not None and svc.is_connected():
            self._mando_svc = svc
            try:
                svc.reading.connect(self._on_mando_service_reading)
            except Exception as e:
                print(f"[viewer_cobot] connect signal mando: {e}")
            self.mando_active = True
            self._mando_load_scene()
            self.btn_mando.setText("Mando 6DOF: ON")
            self.btn_mando.setStyleSheet(
                f"background-color: {COLORS['accent_x']}; color: white; font-weight: bold;"
            )
            self.btn_mando_zero.setEnabled(True)
            self.btn_mando_control.setEnabled(True)
            print("[viewer_cobot] Mando connectat via MandoService (compartit)")
            return

        self.btn_mando.setChecked(False)
        print("[mando] no connectat")

    # Desa l'última lectura dels sis encoders.
    def _on_mando_service_reading(self, data):
        try:
            pols = data.get("pols")
            if pols is not None and len(pols) >= 6:
                self.mando_raw = list(pols[:6])
        except Exception as e:
            print(f"[viewer_cobot] parse mando service: {e}")

    # Deixa d'escoltar, treu el dibuix i, si el mode era MANDO, torna a IK.
    def _mando_disconnect(self):
        self.mando_active = False

        svc = getattr(self, "_mando_svc", None)
        if svc is not None:
            try:
                svc.reading.disconnect(self._on_mando_service_reading)
            except Exception:
                pass
            self._mando_svc = None

        self._mando_unload_scene()

        self.btn_mando.setText("Mando 6DOF: OFF")
        self.btn_mando.setStyleSheet("")
        print("Mando desconnectat")

        self.btn_mando_zero.setEnabled(False)
        self.btn_mando_control.setEnabled(False)
        self.mando_zero_raw = None
        self.mando_zero_tcp = None
        self.mando_raw = [0, 0, 0, 0, 0, 0]

        if self.mode == "MANDO":
            self.mode = "IK"
            self.btn_mando_control.setText("Mando Control: OFF")
            self.btn_mando_control.setStyleSheet("")
            self.btn_mando_control.setChecked(False)
            self._update_mode_ui()

    # Carrega els dibuixos del mando a l'escena.
    def _mando_load_scene(self):
        if self.mando_actors:
            return

        q_init = np.zeros(7)
        poses = forward_kinematics(self.mando_robot, q_init)

        T_offset = self._mando_get_offset_matrix()

        for link_name, link in self.mando_robot.links.items():
            if not link.mesh:
                continue
            mesh_path = os.path.join(ROOT, "config", link.mesh)
            try:
                mesh = pv.read(mesh_path)
            except Exception as e:
                print(f"No s'ha pogut carregar {mesh_path}: {e}")
                continue

            actor = self.plotter.add_mesh(
                mesh,
                color=COLORS['robot_color'],
                smooth_shading=False,
                specular=0.4,
                specular_power=10,
                ambient=0.25,
                diffuse=0.75,
                name=f"mando_{link_name}",
            )
            actor.user_matrix = T_offset @ poses[link_name]
            self.mando_actors[link_name] = actor

        self.plotter.render()

    # Treu els dibuixos del mando.
    def _mando_unload_scene(self):
        for name in list(self.mando_actors.keys()):
            try:
                self.plotter.remove_actor(f"mando_{name}")
            except Exception:
                pass
        self.mando_actors.clear()
        self.plotter.render()

    # Posició i gir del mando a l'escena.
    def _mando_get_offset_matrix(self):
        yaw_rad = np.deg2rad(self.mando_yaw_deg)
        T_offset = np.eye(4)
        T_offset[:3, :3] = Rz(yaw_rad)
        T_offset[:3, 3] = self.mando_offset
        return T_offset

    # Mou el dibuix del mando segons els encoders (només per veure'l): els girs i els
    # desplaçaments es converteixen en angles i distàncies amb les constants de
    # conversió, i s'apliquen a les articulacions del model del mando.
    def _mando_update_poses(self):
        if not self.mando_actors:
            return

        conv_g = 360.0 / self.mando_pulsos_per_volta
        conv_m = (np.pi * self.mando_diametre_corro_mm) / self.mando_pulsos_per_volta

        zero = self.mando_zero_raw if self.mando_zero_raw is not None else [0] * 6
        raw = [self.mando_raw[i] - zero[i] for i in range(6)]

        rx_deg, ry_deg, rz_deg = raw[4] * conv_g, -raw[0] * conv_g, raw[5] * conv_g
        x_mm, y_mm, z_mm = raw[3] * conv_m, raw[2] * conv_m, -raw[1] * conv_m

        j1 = float(np.clip(-0.0175 + z_mm / 1000.0, -0.0175, 0.0175))
        j2 = -j1
        j3 = float(np.clip(x_mm / 1000.0, -0.0276, 0.0276))
        j4 = float(np.clip(y_mm / 1000.0, -0.0276, 0.0276))
        j5 = float(np.deg2rad(rz_deg))
        j6 = float(np.deg2rad(ry_deg))
        j7 = float(np.deg2rad(rx_deg))

        q_mando = np.array([j1, j2, j3, j4, j5, j6, j7])

        poses = forward_kinematics(self.mando_robot, q_mando)
        T_offset = self._mando_get_offset_matrix()

        for link_name, actor in self.mando_actors.items():
            T = poses.get(link_name)
            if T is None:
                continue
            actor.user_matrix = T_offset @ T

    # Espera fins a mig segon una lectura del mando.
    def _mando_fresh_raw(self, timeout_s=0.5):
        svc = getattr(self, "_mando_svc", None)
        if svc is None:
            return None
        t0 = time.monotonic()
        while svc.last_reading is None and time.monotonic() - t0 < timeout_s:
            QtWidgets.QApplication.processEvents()
            time.sleep(0.01)
        pols = (svc.last_reading or {}).get("pols")
        if pols is None or len(pols) < 6:
            return None
        self.mando_raw = list(pols[:6])
        return self.mando_raw

    # Fixa el zero: es guarda la lectura actual del mando i la posició actual de la
    # punta. A partir d'aquí tot moviment és relatiu a això.
    def _on_mando_set_zero(self):
        if self._mando_fresh_raw() is None:
            self.mando_zero_raw = None
            self.mando_zero_tcp = None
            print("[mando] zero: no arriben lectures")
            return
        self.poses = forward_kinematics(self.robot, self.q)
        self.T_target = self.poses["tcp_link"].copy()
        self.mando_zero_raw = list(self.mando_raw)
        self.mando_zero_tcp = self.poses["tcp_link"].copy()

        self.mando_comp_filt = None
        self.mando_cmd_pose = None
        self.mando_last_tick = None

        print("Set Zero:")
        print(f"  Mando raw: {self.mando_zero_raw}")
        print(f"  TCP pos:   {self.mando_zero_tcp[:3, 3] * 1000} mm")

    # Activa o desactiva el control per mando. Cal haver fixat el zero abans.
    def _on_mando_control_toggle(self):
        if self.btn_mando_control.isChecked():
            if self.mando_zero_raw is None or self.mando_zero_tcp is None:
                print("Primer fes Set Mando Zero!")
                self.btn_mando_control.setChecked(False)
                return

            self.mode = "MANDO"
            self.mando_comp_filt = None
            self.mando_cmd_pose = None
            self.mando_last_tick = None

            self.btn_mando_control.setText("Mando Control: ON")
            self.btn_mando_control.setStyleSheet(
                f"background-color: {COLORS['accent_warn']}; color: white; font-weight: bold;"
            )
            print("MANDO CONTROL ACTIVAT")
        else:
            self.mode = "IK"
            self.btn_mando_control.setText("Mando Control: OFF")
            self.btn_mando_control.setStyleSheet("")
            print("MANDO CONTROL DESACTIVAT")

        self._update_mode_ui()

    # Calcula l'objectiu a partir del mando: resta el zero, converteix els encoders en
    # graus i mil·límetres (els girs dels encoders 0, 4 i 5 i els desplaçaments dels 3,
    # 2 i 1), aplica un filtre exponencial (0,25), el guany (0,28), el gir de 180 graus
    # del mando i, finalment, limita la velocitat de l'objectiu (3 cm/s i 25 graus/s)
    # perquè no faci salts.
    def _mando_apply_to_target(self):
        if self.mando_zero_raw is None or self.mando_zero_tcp is None:
            return

        delta = [self.mando_raw[i] - self.mando_zero_raw[i] for i in range(6)]

        conv_g = 360.0 / self.mando_pulsos_per_volta
        conv_m = (np.pi * self.mando_diametre_corro_mm) / self.mando_pulsos_per_volta

        rx_deg, ry_deg, rz_deg = delta[0] * conv_g, delta[4] * conv_g, delta[5] * conv_g
        x_mm, y_mm, z_mm = delta[3] * conv_m, delta[2] * conv_m, delta[1] * conv_m

        yaw_rad = np.deg2rad(self.mando_yaw_deg)
        R_yaw = Rz(yaw_rad)

        comps_raw = np.array(
            [
                np.deg2rad(rx_deg),
                np.deg2rad(ry_deg),
                np.deg2rad(rz_deg),
                x_mm / 1000.0,
                y_mm / 1000.0,
                z_mm / 1000.0,
            ]
        )

        if self.mando_comp_filt is None:
            self.mando_comp_filt = comps_raw.copy()
        else:
            a = self.mando_ema_alpha
            self.mando_comp_filt = a * comps_raw + (1.0 - a) * self.mando_comp_filt

        rx, ry, rz = self.mando_comp_filt[:3] * self.mando_gain_rpy
        dx, dy, dz = self.mando_comp_filt[3:] * self.mando_gain_xyz

        delta_trans = R_yaw @ np.array([dx, dy, dz])
        R_delta = R_yaw @ (Rz(rz) @ Ry(ry) @ Rx(rx)) @ R_yaw.T

        T_goal = self.mando_zero_tcp.copy()
        T_goal[:3, 3] += delta_trans
        T_goal[:3, :3] = R_delta @ self.mando_zero_tcp[:3, :3]

        now = time.monotonic()
        if self.mando_last_tick is None or self.mando_cmd_pose is None:
            self.mando_cmd_pose = T_goal.copy()
        else:
            dt = max(now - self.mando_last_tick, 1e-3)
            max_lin = self.mando_max_lin_speed * dt
            max_ang = self.mando_max_ang_speed * dt

            d = T_goal[:3, 3] - self.mando_cmd_pose[:3, 3]
            d_norm = float(np.linalg.norm(d))
            if d_norm > max_lin:
                self.mando_cmd_pose[:3, 3] += d * (max_lin / d_norm)
            else:
                self.mando_cmd_pose[:3, 3] = T_goal[:3, 3]

            R_err = T_goal[:3, :3] @ self.mando_cmd_pose[:3, :3].T
            cos_angle = np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)
            angle_err = np.arccos(cos_angle)
            if angle_err > max_ang and angle_err > 1e-6:
                axis = np.array(
                    [
                        R_err[2, 1] - R_err[1, 2],
                        R_err[0, 2] - R_err[2, 0],
                        R_err[1, 0] - R_err[0, 1],
                    ]
                ) / (2 * np.sin(angle_err))
                R_step = axis_angle_to_R(axis, max_ang)
                self.mando_cmd_pose[:3, :3] = R_step @ self.mando_cmd_pose[:3, :3]
            else:
                self.mando_cmd_pose[:3, :3] = T_goal[:3, :3]

        self.mando_last_tick = now

        self.T_target = self.mando_cmd_pose.copy()
