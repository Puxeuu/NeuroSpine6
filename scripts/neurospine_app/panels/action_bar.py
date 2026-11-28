# Barra de botons de sota el 3D de la pantalla del robot: Connectar, Mirror, Home, STOP,
# Col·lisions, Target, Intensitats i el selector de capçal (Bola, Punxó, Broca). Els
# botons no fan la feina: premen els botons equivalents del visor (viewer_cobot.py), que
# està amagat i fa de comandament a distància, i cada 400 ms es llegeix l'estat del
# visor per mantenir els botons iguals (per exemple, Connectar passa a Desconnectar).

from qtpy import QtWidgets, QtCore
from qtpy.QtCore import Qt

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
    C_DANGER,
    SIZE_SM,
)

# Estils dels botons: el normal, el vermell de STOP i el dels botons del selector de
# capçal.
BUTTON_STYLE = f"""
    QPushButton {{
        background-color: {C_PANEL_ALT}; color: {C_TEXT_DIM};
        border: 1px solid {C_BORDER_STRONG}; border-radius: 7px;
        padding: 0 12px; font-size: {SIZE_SM}px; font-weight: 500;
    }}
    QPushButton:hover    {{ background-color: {C_BORDER}; color: {C_TEXT}; }}
    QPushButton:pressed  {{ background-color: {C_BORDER_STRONG}; color: {C_TEXT}; }}
    QPushButton:checked  {{ background-color: {C_ACCENT}; color: {C_ON_ACCENT}; border: 1px solid {C_ACCENT}; }}
    QPushButton:disabled {{ background-color: {C_PANEL_ALT}; color: {C_TEXT_MUTED}; border: 1px solid {C_BORDER}; }}
"""

STOP_STYLE = f"""
    QPushButton {{
        background-color: {C_DANGER}; color: white; border: none; border-radius: 7px;
        padding: 0 16px; font-size: {SIZE_SM}px; font-weight: 700;
    }}
    QPushButton:hover   {{ background-color: #ff5a50; }}
    QPushButton:pressed {{ background-color: #d63a30; }}
"""

SEGMENT_STYLE = f"""
    QPushButton {{
        background-color: transparent; color: {C_TEXT_MUTED}; border: none;
        border-radius: 5px; padding: 0 10px; font-size: {SIZE_SM}px; font-weight: 500;
    }}
    QPushButton:hover   {{ color: {C_TEXT}; }}
    QPushButton:checked {{ background-color: {C_BORDER_STRONG}; color: {C_TEXT}; }}
"""

# Capçals disponibles: identificador i nom que es veu.
CAPCALS = (("bola", "Bola"), ("punxo", "Punxó"), ("broca", "Broca"))


# Crea un botó amb l'estil comú.
def _button(text, checkable=False, style=BUTTON_STYLE):
    b = QtWidgets.QPushButton(text)
    b.setCursor(Qt.PointingHandCursor)
    b.setCheckable(checkable)
    b.setFixedHeight(34)
    b.setMinimumWidth(84)
    b.setStyleSheet(style)
    return b


# Al constructor es munten els botons. El botó Mirror només s'activa un cop connectat.
# El botó d'intensitats emet un senyal per mostrar o amagar el gràfic.
class ActionBar(QtWidgets.QFrame):
    currentsToggled = QtCore.Signal(bool)

    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        self.setObjectName("ActionBar")
        self.setFixedHeight(52)
        self.setStyleSheet(f"""
            QFrame#ActionBar {{
                background-color: {C_PANEL}; border: 1px solid {C_BORDER}; border-radius: 10px;
            }}
        """)

        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(8, 8, 8, 8)
        h.setSpacing(6)

        self.btn_connect = _button("Connectar")
        self.btn_connect.clicked.connect(self._on_connect)
        h.addWidget(self.btn_connect)

        self.btn_mirror = _button("Mirror", checkable=True)
        self.btn_mirror.setEnabled(False)
        self.btn_mirror.clicked.connect(self._on_mirror)
        h.addWidget(self.btn_mirror)

        self.btn_home = _button("Home")
        self.btn_home.clicked.connect(self._on_home)
        h.addWidget(self.btn_home)

        self.btn_stop = _button("STOP", style=STOP_STYLE)
        self.btn_stop.clicked.connect(self._on_stop)
        h.addWidget(self.btn_stop)

        h.addStretch()

        self.btn_collisions = _button("Col·lisions", checkable=True)
        self.btn_collisions.clicked.connect(self._on_toggle_collisions)
        h.addWidget(self.btn_collisions)

        self.btn_target = _button("Target", checkable=True)
        self.btn_target.clicked.connect(self._on_toggle_target)
        h.addWidget(self.btn_target)

        self.btn_currents = _button("Intensitats", checkable=True)
        self.btn_currents.toggled.connect(self.currentsToggled.emit)
        h.addWidget(self.btn_currents)

        seg = QtWidgets.QFrame()
        seg.setObjectName("CapcalSeg")
        seg.setFixedHeight(34)
        seg.setStyleSheet(f"""
            QFrame#CapcalSeg {{
                background-color: {C_PANEL_ALT}; border: 1px solid {C_BORDER_STRONG}; border-radius: 7px;
            }}
        """)
        sl = QtWidgets.QHBoxLayout(seg)
        sl.setContentsMargins(3, 3, 3, 3)
        sl.setSpacing(2)
        group = QtWidgets.QButtonGroup(self)
        group.setExclusive(True)
        self.capcal_buttons = {}
        manager = getattr(viewer, "capcal_manager", None)
        active = getattr(manager, "active_nom", "bola")
        for cap_id, label in CAPCALS:
            b = QtWidgets.QPushButton(label)
            b.setCheckable(True)
            b.setFixedHeight(26)
            b.setCursor(Qt.PointingHandCursor)
            b.setStyleSheet(SEGMENT_STYLE)
            b.setChecked(cap_id == active)
            b.clicked.connect(lambda _c, cid=cap_id: self._on_capcal(cid))
            group.addButton(b)
            sl.addWidget(b)
            self.capcal_buttons[cap_id] = b
        h.addWidget(seg)

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._refresh_state)
        self._timer.start(400)
        self._refresh_state()

    # Canvia de capçal al visor.
    def _on_capcal(self, cap_id):
        fn = getattr(self.viewer, "set_capcal", None)
        if fn is not None:
            fn(cap_id)

    # Connectar o desconnectar els motors.
    def _on_connect(self):
        button = getattr(self.viewer, "btn_connect", None)
        if button is None:
            return
        button.setChecked(not button.isChecked())
        self.viewer._on_connect_motors()

    # Mirror: que el robot real copiï el virtual (només si està connectat).
    def _on_mirror(self):
        button = getattr(self.viewer, "btn_mirror", None)
        if button is None or not button.isEnabled():
            return
        button.setChecked(not button.isChecked())
        self.viewer._on_mirror_toggle()

    # Home: porta el robot a la posició de repòs.
    def _on_home(self):
        self.viewer._on_move_to_zero()

    # STOP: atura el moviment.
    def _on_stop(self):
        self.viewer._on_stop()

    # Mostra o amaga les formes de col·lisió.
    def _on_toggle_collisions(self):
        chk = getattr(self.viewer, "chk_collisions", None)
        if chk is not None:
            chk.setChecked(self.btn_collisions.isChecked())

    # Mostra o amaga l'objectiu (Target).
    def _on_toggle_target(self):
        chk = getattr(self.viewer, "chk_target", None)
        if chk is None:
            return
        value = self.btn_target.isChecked()
        chk.setChecked(value)
        self.viewer._on_target_visibility(value)

    # Sincronitza l'estat dels botons amb el del visor.
    def _refresh_state(self):
        v = self.viewer
        connect = getattr(v, "btn_connect", None)
        if connect is not None:
            connected = connect.isChecked()
            self.btn_connect.setText("Desconnectar" if connected else "Connectar")
            self.btn_mirror.setEnabled(connected)
        mirror = getattr(v, "btn_mirror", None)
        if mirror is not None:
            self.btn_mirror.setChecked(mirror.isChecked())
        chk = getattr(v, "chk_collisions", None)
        if chk is not None:
            self.btn_collisions.setChecked(chk.isChecked())
        chk = getattr(v, "chk_target", None)
        if chk is not None:
            self.btn_target.setChecked(chk.isChecked())
