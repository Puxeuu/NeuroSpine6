# Columna de la dreta de la pantalla del robot, que canvia segons el mode. Hi ha un
# panell per mode: FK (només els lliscadors d'articulacions), IK6 i IK5 (lliscadors de
# la punta, i a IK6 també els d'articulacions), Mando (només diu si està connectat) i
# Hand-guide (articulacions, només lectura). Els lliscadors no són d'aquest fitxer: els
# crea el visor (viewer_cobot.py) i aquí només es 'pengen' al panell que toca, i es
# posen en només lectura quan no són els que manen. A més, cada 100 ms s'actualitzen els
# lliscadors que no manen perquè mostrin el valor real.

import numpy as np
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
    SIZE_SM,
)


# Títol d'una secció del panell.
def _section_title(text):
    lbl = QtWidgets.QLabel(text)
    lbl.setStyleSheet(
        f"background: transparent; border: none; "
        f"color: {C_TEXT}; font-size: {SIZE_SM + 1}px; font-weight: 600;"
    )
    return lbl


# Interruptor de dues opcions, Món i TCP, que decideix en quins eixos es mouen els
# lliscadors de la punta: els del món o els de la punta de l'eina.
class FrameToggle(QtWidgets.QFrame):
    frameChanged = QtCore.Signal(str)

    OPTIONS = (("world", "Món"), ("tcp", "TCP"))

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("FrameToggle")
        self.setFixedHeight(24)
        self.setStyleSheet(f"""
            QFrame#FrameToggle {{
                background-color: {C_PANEL_ALT};
                border: 1px solid {C_BORDER_STRONG};
                border-radius: 6px;
            }}
            QPushButton {{
                background-color: transparent;
                color: {C_TEXT_MUTED};
                border: none;
                border-radius: 4px;
                padding: 0 9px;
                font-size: 10px;
                font-weight: 500;
            }}
            QPushButton:hover   {{ color: {C_TEXT}; }}
            QPushButton:checked {{ background-color: {C_BORDER_STRONG}; color: {C_TEXT}; }}
        """)

        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(2, 2, 2, 2)
        h.setSpacing(2)

        self._group = QtWidgets.QButtonGroup(self)
        self._group.setExclusive(True)
        self._buttons = {}
        for key, text in self.OPTIONS:
            b = QtWidgets.QPushButton(text)
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            b.setFixedHeight(18)
            b.clicked.connect(lambda _c, k=key: self.frameChanged.emit(k))
            self._group.addButton(b)
            h.addWidget(b)
            self._buttons[key] = b
        self.set_frame("world")

    def set_frame(self, frame):
        b = self._buttons.get(frame)
        if b is not None and not b.isChecked():
            b.setChecked(True)


# Fila amb un títol i, a la dreta, l'interruptor.
def _title_with_toggle(text, toggle):
    row = QtWidgets.QHBoxLayout()
    row.setContentsMargins(0, 0, 0, 0)
    row.setSpacing(8)
    row.addWidget(_section_title(text))
    row.addStretch(1)
    row.addWidget(toggle)
    return row


# Un espai buit del panell on es pengen els lliscadors del visor.
def _slot():
    slot = QtWidgets.QVBoxLayout()
    slot.setContentsMargins(0, 0, 0, 0)
    return slot


# Panell de FK: un espai per als lliscadors d'articulacions.
class FKPanel(QtWidgets.QWidget):
    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)
        v.addWidget(_section_title("Articulacions"))
        self._slot_joints = _slot()
        v.addLayout(self._slot_joints)
        v.addStretch()


# Panell d'IK6: lliscadors de la punta (amb l'interruptor de marc) i, a sota, els
# d'articulacions.
class IK6Panel(QtWidgets.QWidget):
    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)
        self.frame_toggle = FrameToggle()
        v.addLayout(_title_with_toggle("Punta", self.frame_toggle))
        self._slot_cart = _slot()
        v.addLayout(self._slot_cart)
        v.addSpacing(6)
        v.addWidget(_section_title("Articulacions"))
        self._slot_joints = _slot()
        v.addLayout(self._slot_joints)
        v.addStretch()


# Panell d'IK5: només els de la punta, perquè el J6 queda per a la broca. Aquí també
# s'hi posen el panell de la broca i el de l'eix (ho fa workspaces/robot.py).
class IK5Panel(QtWidgets.QWidget):
    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)
        self.frame_toggle = FrameToggle()
        v.addLayout(_title_with_toggle("Punta", self.frame_toggle))
        self._slot_cart = _slot()
        v.addLayout(self._slot_cart)
        v.addSpacing(4)
        self._slot_joints = None


# Panell del mando: mostra Connectat o Desconnectat, que es refresca cada 200 ms.
class MandoPanel(QtWidgets.QWidget):
    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(12)
        v.addWidget(_section_title("Mando"))
        self.lbl_connection = QtWidgets.QLabel("")
        v.addWidget(self.lbl_connection)
        v.addStretch()
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._refresh_state)
        self._timer.start(200)
        self._refresh_state()

    def _refresh_state(self):
        connected = bool(getattr(self.viewer, "mando_active", False))
        self.lbl_connection.setText("Connectat" if connected else "Desconnectat")
        self.lbl_connection.setStyleSheet(
            f"background: transparent; color: {C_TEXT if connected else C_TEXT_DIM}; "
            f"font-size: {SIZE_SM}px;"
        )


# Panell de hand-guide: els lliscadors d'articulacions, que mostren la posició real
# mentre es mou el braç.
class HandguidePanel(QtWidgets.QWidget):
    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(10)
        v.addWidget(_section_title("Articulacions"))
        self._slot_joints = _slot()
        v.addLayout(self._slot_joints)
        v.addStretch()


# El contenidor. Crea els cinc panells dins d'una pila, connecta els interruptors de
# marc i engega el temporitzador que refresca els lliscadors.
class ContextPanel(QtWidgets.QFrame):
    WIDTH = 340

    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer
        self._current_mode = None
        self.setFixedWidth(self.WIDTH)
        self.setStyleSheet(f"""
            ContextPanel {{
                background-color: {C_PANEL};
                border: 1px solid {C_BORDER};
                border-radius: 12px;
            }}
        """)

        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(14, 14, 14, 14)
        v.setSpacing(0)

        self.stack = QtWidgets.QStackedWidget()
        v.addWidget(self.stack)

        self._panels = {
            "fk": FKPanel(viewer),
            "ik6": IK6Panel(viewer),
            "ik5": IK5Panel(viewer),
            "mando": MandoPanel(viewer),
            "handguide": HandguidePanel(viewer),
        }
        for name, panel in self._panels.items():
            self.stack.addWidget(panel)

        for key in ("ik6", "ik5"):
            self._panels[key].frame_toggle.frameChanged.connect(self._on_frame_changed)
        self._sync_frame_toggles(getattr(viewer, "ik_frame", "world"))

        self._sync_timer = QtCore.QTimer(self)
        self._sync_timer.timeout.connect(self._sync_readonly_sliders)
        self._sync_timer.start(100)

    # Quan es canvia l'interruptor Món o TCP, ho comunica al visor.
    def _on_frame_changed(self, frame):
        fn = getattr(self.viewer, "set_ik_frame", None)
        if fn is not None:
            try:
                fn(frame)
            except Exception as e:
                print(f"[context_panel] marc IK: {e}")
        self._sync_frame_toggles(getattr(self.viewer, "ik_frame", frame))

    # Posa els dos interruptors (IK6 i IK5) iguals.
    def _sync_frame_toggles(self, frame):
        for key in ("ik6", "ik5"):
            self._panels[key].frame_toggle.set_frame(frame)

    # Mostra el panell del mode. Pengen els lliscadors d'articulacions i de la punta del
    # visor al panell, i els posa en només lectura quan no són els que manen: les
    # articulacions en tots els modes llevat de FK, i la punta només a FK.
    def set_mode(self, mode_id):
        p = self._panels.get(mode_id)
        if p is None:
            return

        self._current_mode = mode_id

        joints = getattr(self.viewer, "joints_panel", None)
        cart = getattr(self.viewer, "cart_panel", None)

        if mode_id in ("fk", "ik6", "ik5", "handguide"):
            slot_joints = getattr(p, "_slot_joints", None)
            slot_cart = getattr(p, "_slot_cart", None)

            if joints is not None and slot_joints is not None:
                self._insert_into_slot(joints, slot_joints)
                self._set_read_only(joints, mode_id != "fk")
            elif joints is not None and mode_id == "ik5":
                joints.setVisible(False)
                joints.setParent(None)

            if cart is not None and slot_cart is not None:
                self._insert_into_slot(cart, slot_cart)
                self._set_read_only(cart, mode_id == "fk")
            elif cart is not None and mode_id == "handguide":
                cart.setParent(None)
        else:
            for w in (joints, cart):
                if w is not None:
                    w.setParent(None)

        self.stack.setCurrentWidget(p)

    # Posa un giny dins d'un espai del panell, traient el que hi hagués.
    def _insert_into_slot(self, widget, slot_layout):
        if widget.parent() is slot_layout.parentWidget():
            widget.setVisible(True)
            return

        while slot_layout.count() > 0:
            item = slot_layout.takeAt(0)
            w = item.widget()
            if w is not None:
                w.setParent(None)
        slot_layout.addWidget(widget)
        widget.setVisible(True)

    # Bloqueja o desbloqueja els lliscadors i els camps numèrics d'un grup. En només
    # lectura es veuen una mica més apagats.
    def _set_read_only(self, widget, read_only):
        try:
            for w in widget.findChildren(QtWidgets.QSlider):
                w.setEnabled(not read_only)
            for w in widget.findChildren(QtWidgets.QDoubleSpinBox):
                w.setReadOnly(read_only)
                w.setButtonSymbols(
                    QtWidgets.QAbstractSpinBox.NoButtons
                    if read_only
                    else QtWidgets.QAbstractSpinBox.UpDownArrows
                )
            for w in widget.findChildren(QtWidgets.QSpinBox):
                w.setReadOnly(read_only)
                w.setButtonSymbols(
                    QtWidgets.QAbstractSpinBox.NoButtons
                    if read_only
                    else QtWidgets.QAbstractSpinBox.UpDownArrows
                )

            if read_only:
                effect = QtWidgets.QGraphicsOpacityEffect(widget)
                effect.setOpacity(0.55)
                widget.setGraphicsEffect(effect)
            else:
                widget.setGraphicsEffect(None)
        except Exception as e:
            print(f"[context_panel] read-only: {e}")

    # Cada 100 ms: a FK actualitza els lliscadors de la punta amb la posició real de la
    # punta, i als altres modes els d'articulacions amb els angles actuals.
    def _sync_readonly_sliders(self):
        if self._current_mode is None:
            return

        if self._current_mode == "fk":
            self._update_cart_sliders_from_current_tcp()

        elif self._current_mode in ("ik6", "ik5", "handguide"):
            self._update_joint_sliders_from_current_q()

    # Llegeix la posició i la rotació de la punta, la converteix en x, y, z i roll,
    # pitch, yaw, i mou els lliscadors sense disparar els seus senyals (blockSignals)
    # perquè no es torni a ordenar res. Si cal, amplia el rang del lliscador.
    def _update_cart_sliders_from_current_tcp(self):
        viewer = self.viewer

        poses = getattr(viewer, "poses", None)
        if poses is None or "tcp_link" not in poses:
            return

        try:
            T = poses["tcp_link"]
            xyz = T[:3, 3]

            R = T[:3, :3]
            rpy = self._rot_to_rpy(R)

            xyz_sliders = getattr(viewer, "xyz_sliders", None) or []
            xyz_labels = getattr(viewer, "xyz_labels", None) or []
            rpy_sliders = getattr(viewer, "rpy_sliders", None) or []
            rpy_labels = getattr(viewer, "rpy_labels", None) or []

            for i, slider in enumerate(xyz_sliders):
                if i >= 3:
                    break
                val = float(xyz[i])
                slider.blockSignals(True)
                v_int = int(val * 1000)
                if v_int < slider.minimum() or v_int > slider.maximum():
                    slider.setMinimum(min(slider.minimum(), v_int - 100000))
                    slider.setMaximum(max(slider.maximum(), v_int + 100000))
                slider.setValue(v_int)
                slider.blockSignals(False)
                if i < len(xyz_labels):
                    xyz_labels[i].setText(f"{val:.3f}")

            for i, slider in enumerate(rpy_sliders):
                if i >= 3:
                    break
                val = float(rpy[i])
                slider.blockSignals(True)
                v_int = int(val * 1000)
                if v_int < slider.minimum() or v_int > slider.maximum():
                    slider.setMinimum(min(slider.minimum(), v_int - 10000))
                    slider.setMaximum(max(slider.maximum(), v_int + 10000))
                slider.setValue(v_int)
                slider.blockSignals(False)
                if i < len(rpy_labels):
                    rpy_labels[i].setText(f"{val:.3f}")

        except Exception:
            pass

    # Posa als lliscadors els angles actuals de les articulacions, sense disparar
    # senyals.
    def _update_joint_sliders_from_current_q(self):
        viewer = self.viewer

        q = getattr(viewer, "q", None)
        joint_sliders = getattr(viewer, "joint_sliders", None) or []
        joint_labels = getattr(viewer, "joint_labels", None) or []

        if q is None:
            return

        try:
            for i, slider in enumerate(joint_sliders):
                if i >= len(q):
                    break
                v_int = int(q[i] * 1000)
                slider.blockSignals(True)
                slider.setValue(v_int)
                slider.blockSignals(False)
                if i < len(joint_labels):
                    joint_labels[i].setText(f"{q[i]:.3f}")
        except Exception:
            pass

    # Converteix una rotació en roll, pitch i yaw. Si el pitch és gairebé 90 graus (cas
    # singular), el yaw es fixa a zero i tot el gir es posa al roll.
    @staticmethod
    def _rot_to_rpy(R):
        sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
        singular = sy < 1e-6

        if not singular:
            roll = np.arctan2(R[2, 1], R[2, 2])
            pitch = np.arctan2(-R[2, 0], sy)
            yaw = np.arctan2(R[1, 0], R[0, 0])
        else:
            roll = np.arctan2(-R[1, 2], R[1, 1])
            pitch = np.arctan2(-R[2, 0], sy)
            yaw = 0.0
        return np.array([roll, pitch, yaw])
