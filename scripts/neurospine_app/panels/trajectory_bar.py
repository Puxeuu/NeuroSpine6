# Barra de trajectòria, sota el 3D de la pantalla del robot. Serveix per guardar
# posicions del braç (punts, amb la tecla P o el botó '+ Punt') i reproduir-les en
# ordre, amb una pausa opcional a cada punt, tres velocitats (25, 50 i 100 % de 30 graus
# per segon) i un bucle. Cada punt és el vector de sis angles q en el moment de guardar-
# lo. Els punts es desen sols a data/trajectoria.json. La reproducció no mou el robot
# directament: ordena al visor un moviment lent cap al punt (el mateix mecanisme que
# Home, _homing_goal) i espera que hi arribi. Només funciona als modes FK, IK6 i IK5. Si
# el robot real està connectat i el mirall activat, mou el robot real; si no, només el
# virtual (a la barra s'indica ROBOT o SIM).

import os
import json
import time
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
    SIZE_XS,
    SIZE_SM,
    FONT_MONO,
)

from src.kinematics.forward import forward_kinematics

# Constants: modes on es pot reproduir, velocitats, velocitat base, pausa mínima entre
# punts, pauses predefinides i màxima, tolerància per considerar que s'ha arribat (0,01
# rad), freqüència del bucle de comprovació (20 ms) i mostres de la línia dibuixada.
PLAYABLE_MODES = ("fk", "ik6", "ik5")
SPEEDS_PCT = (25, 50, 100)
BASE_SPEED_DEG_S = 30
DEFAULT_SPEED = 50
DWELL_S = 0.4
WAIT_PRESETS_S = (0.0, 1.0, 2.0, 3.0, 5.0)
WAIT_MAX_S = 60.0
REACH_TOL_RAD = 0.01
TICK_MS = 20
PATH_SAMPLES = 24
FLASH_MS = 1800

# Els tres estats de la barra.
IDLE, PLAYING, PAUSED = "idle", "playing", "paused"

C_INK = "#f5f5f7"
C_PATH = "#8e8e93"
C_POINT = "#c7c7cc"
C_POINT_ON = "#ffffff"


# Camí del fitxer de trajectòria.
def _traj_path():
    root = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    )
    return os.path.join(root, "data", "trajectoria.json")


# Estils dels botons, els segments, les etiquetes dels punts (chips).
def _button_style(primary=False):
    if primary:
        return f"""
            QPushButton {{
                background-color: {C_INK};
                color: #000000;
                border: 1px solid {C_INK};
                border-radius: 7px;
                padding: 0 14px;
                font-size: {SIZE_XS}px;
                font-weight: 600;
                
            }}
            QPushButton:hover   {{ background-color: #ffffff; border: 1px solid #ffffff; }}
            QPushButton:pressed {{ background-color: #d1d1d6; border: 1px solid #d1d1d6; }}
            QPushButton:disabled {{
                background-color: {C_PANEL_ALT};
                color: {C_TEXT_MUTED};
                border: 1px solid {C_BORDER};
            }}
        """
    return f"""
        QPushButton {{
            background-color: {C_PANEL_ALT};
            color: {C_TEXT_DIM};
            border: 1px solid {C_BORDER_STRONG};
            border-radius: 7px;
            padding: 0 11px;
            font-size: {SIZE_XS}px;
            font-weight: 700;
            
        }}
        QPushButton:hover   {{ background-color: {C_BORDER}; color: {C_TEXT}; }}
        QPushButton:pressed {{ background-color: {C_BORDER_STRONG}; color: {C_TEXT}; }}
        QPushButton:checked {{
            background-color: {C_BORDER_STRONG};
            color: {C_TEXT};
            border: 1px solid #5a5d62;
        }}
        QPushButton:disabled {{
            background-color: {C_PANEL_ALT};
            color: {C_TEXT_MUTED};
            border: 1px solid {C_BORDER};
        }}
    """


_ICON_BUTTON = "QPushButton { font-size: 15px; padding: 0; }"


def _fmt_wait(seconds):
    return f"{seconds:g}s" if seconds > 0 else "0s"


def _segment_style():
    return f"""
        QPushButton {{
            background-color: transparent;
            color: {C_TEXT_MUTED};
            border: none;
            border-radius: 5px;
            padding: 0 7px;
            font-size: {SIZE_XS}px;
            font-weight: 700;
            font-family: {FONT_MONO};
        }}
        QPushButton:hover   {{ color: {C_TEXT}; }}
        QPushButton:checked {{
            background-color: {C_BORDER_STRONG};
            color: {C_TEXT};
        }}
    """


def _chip_style(state):
    if state == "active":
        bg, fg, border = C_INK, "#000000", C_INK
    elif state == "done":
        bg, fg, border = C_BORDER_STRONG, C_TEXT, "#5a5d62"
    else:
        bg, fg, border = "transparent", C_TEXT_DIM, C_BORDER_STRONG
    return f"""
        QPushButton {{
            background-color: {bg};
            color: {fg};
            border: 1px solid {border};
            border-radius: 13px;
            padding: 0 9px;
            font-size: {SIZE_XS}px;
            font-weight: 700;
            font-family: {FONT_MONO};
        }}
        QPushButton:hover {{ border: 1px solid {C_TEXT_DIM}; color: {C_TEXT if state != "active" else "#000000"}; }}
    """


# Guarda la llista de punts, les pauses de cada punt, l'estat de la reproducció i el
# cursor. Al constructor es munta la barra, es carrega el fitxer i es dibuixa la
# trajectòria al 3D.
class TrajectoryBar(QtWidgets.QFrame):
    HEIGHT = 52
    BTN_H = 34

    def __init__(self, viewer, parent=None):
        super().__init__(parent)
        self.viewer = viewer

        self._points = []
        self._waits = []
        self._state = IDLE
        self._mode = None
        self._queue = []
        self._single = False
        self._pos = 0
        self._goal = None
        self._dwell_until = None
        self._active_idx = None
        self._done_idx = set()
        self._loop = False
        self._speed_pct = DEFAULT_SPEED
        self._flash_text = None
        self._flash_until = 0.0
        self._actor_names = []
        self._chips = []
        self._base_speed = float(np.deg2rad(BASE_SPEED_DEG_S))

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._tick)

        self.setObjectName("TrajectoryBar")
        self.setFixedHeight(self.HEIGHT)
        self.setStyleSheet(f"""
            QFrame#TrajectoryBar {{
                background-color: {C_PANEL};
                border: 1px solid {C_BORDER};
                border-radius: 10px;
            }}
        """)

        self._build_ui()
        self._load()
        self._rebuild_chips()
        self._redraw_scene()
        self._refresh_controls()

    # Munta la fila: títol, botó de punt, etiquetes dels punts, estat, velocitat, bucle,
    # Play, Stop i Esborrar.
    def _build_ui(self):
        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(14, 8, 8, 8)
        h.setSpacing(6)

        title = QtWidgets.QLabel("Trajectòria")
        title.setStyleSheet(
            f"background: transparent; border: none; color: {C_TEXT}; "
            f"font-size: {SIZE_SM + 1}px; font-weight: 600;"
        )
        h.addWidget(title)
        h.addSpacing(6)

        self.btn_add = self._make_button("+  Punt")
        self.btn_add.clicked.connect(self.add_point)
        h.addWidget(self.btn_add)

        h.addWidget(self._separator())

        self._chips_area = QtWidgets.QScrollArea()
        self._chips_area.setWidgetResizable(True)
        self._chips_area.setFrameShape(QtWidgets.QFrame.NoFrame)
        self._chips_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self._chips_area.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self._chips_area.setStyleSheet("QScrollArea { background: transparent; border: none; }")
        self._chips_area.setFixedHeight(self.BTN_H)

        chips_host = QtWidgets.QWidget()
        self._chips_layout = QtWidgets.QHBoxLayout(chips_host)
        self._chips_layout.setContentsMargins(0, 0, 0, 0)
        self._chips_layout.setSpacing(5)

        self._empty_hint = QtWidgets.QLabel("")
        self._empty_hint.setStyleSheet(
            f"background: transparent; border: none; color: {C_TEXT_MUTED}; "
            f"font-size: {SIZE_XS}px; "
        )
        self._chips_layout.addWidget(self._empty_hint)
        self._chips_layout.addStretch(1)
        self._chips_area.setWidget(chips_host)
        h.addWidget(self._chips_area, 1)

        self.lbl_status = QtWidgets.QLabel("")
        self.lbl_status.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.lbl_status.setMinimumWidth(150)
        self.lbl_status.setStyleSheet(
            f"background: transparent; border: none; color: {C_TEXT_DIM}; "
            f"font-size: {SIZE_XS}px; font-family: {FONT_MONO}; "
        )
        h.addWidget(self.lbl_status)

        h.addWidget(self._separator())

        seg = QtWidgets.QFrame()
        seg.setObjectName("SpeedSeg")
        seg.setFixedHeight(self.BTN_H)
        seg.setStyleSheet(f"""
            QFrame#SpeedSeg {{
                background-color: {C_PANEL_ALT};
                border: 1px solid {C_BORDER_STRONG};
                border-radius: 7px;
            }}
        """)
        sl = QtWidgets.QHBoxLayout(seg)
        sl.setContentsMargins(3, 3, 3, 3)
        sl.setSpacing(2)
        self._speed_group = QtWidgets.QButtonGroup(self)
        self._speed_group.setExclusive(True)
        self._speed_buttons = {}
        for pct in SPEEDS_PCT:
            b = QtWidgets.QPushButton(f"{pct}%")
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            b.setFixedHeight(self.BTN_H - 8)
            b.setStyleSheet(_segment_style())
            b.clicked.connect(lambda _c, p=pct: self._set_speed(p))
            self._speed_group.addButton(b)
            sl.addWidget(b)
            self._speed_buttons[pct] = b
        h.addWidget(seg)

        self.btn_loop = self._make_button("↻")
        self.btn_loop.setCheckable(True)
        self.btn_loop.setFixedWidth(38)
        self.btn_loop.setStyleSheet(_button_style() + _ICON_BUTTON)
        self.btn_loop.toggled.connect(self._on_loop_toggled)
        h.addWidget(self.btn_loop)

        h.addWidget(self._separator())

        self.btn_play = self._make_button("▶  Play", primary=True)
        self.btn_play.setMinimumWidth(92)
        self.btn_play.clicked.connect(self._on_play)
        h.addWidget(self.btn_play)

        self.btn_stop = self._make_button("■")
        self.btn_stop.setFixedWidth(38)
        self.btn_stop.setStyleSheet(_button_style() + _ICON_BUTTON)
        self.btn_stop.clicked.connect(self.stop)
        h.addWidget(self.btn_stop)

        self.btn_clear = self._make_button("Esborrar")
        self.btn_clear.clicked.connect(self._on_clear)
        h.addWidget(self.btn_clear)

    def _make_button(self, text, primary=False):
        b = QtWidgets.QPushButton(text)
        b.setCursor(Qt.PointingHandCursor)
        b.setFixedHeight(self.BTN_H)
        b.setStyleSheet(_button_style(primary))
        return b

    def _separator(self):
        s = QtWidgets.QFrame()
        s.setFixedSize(1, 22)
        s.setStyleSheet(f"background-color: {C_BORDER_STRONG}; border: none;")
        return s

    # La pantalla del robot avisa del mode actual, que decideix si es pot reproduir.
    def set_mode(self, mode_id):
        self._mode = mode_id
        self._refresh_controls()

    # Desa la posició actual (q del visor) com a punt nou.
    def add_point(self):
        if self._state == PLAYING:
            return
        q = np.array(self.viewer.q, dtype=np.float64).copy()
        self._points.append(q)
        self._waits.append(0.0)
        print(
            f"[trajectòria] P{len(self._points)} guardat · q = "
            f"{np.round(np.degrees(q), 1).tolist()}°"
        )
        self._points_changed()
        self._flash(f"P{len(self._points)} guardat")
        QtCore.QTimer.singleShot(0, self._scroll_chips_to_end)

    def _scroll_chips_to_end(self):
        bar = self._chips_area.horizontalScrollBar()
        bar.setValue(bar.maximum())

    # Substitueix un punt per la posició actual.
    def _replace_point(self, idx):
        if self._state == PLAYING or not (0 <= idx < len(self._points)):
            return
        self._points[idx] = np.array(self.viewer.q, dtype=np.float64).copy()
        print(f"[trajectòria] P{idx + 1} actualitzat")
        self._points_changed()
        self._flash(f"P{idx + 1} actualitzat")

    # Esborra un punt (només si no s'està reproduint).
    def _delete_point(self, idx):
        if self._state != IDLE or not (0 <= idx < len(self._points)):
            return
        del self._points[idx]
        del self._waits[idx]
        print(f"[trajectòria] P{idx + 1} esborrat")
        self._points_changed()
        self._flash(f"P{idx + 1} esborrat")

    # Esborra tots els punts, preguntant abans.
    def _on_clear(self):
        if not self._points:
            return
        r = QtWidgets.QMessageBox.question(
            self,
            "Trajectòria",
            f"Vols esborrar els {len(self._points)} punts de la trajectòria?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No,
        )
        if r != QtWidgets.QMessageBox.Yes:
            return
        self.stop()
        self._points = []
        self._waits = []
        print("[trajectòria] tots els punts esborrats")
        self._points_changed()

    # Posa una pausa a un punt (entre 0 i 60 s).
    def _set_wait(self, idx, seconds):
        if not (0 <= idx < len(self._points)):
            return
        self._waits[idx] = float(min(max(seconds, 0.0), WAIT_MAX_S))
        print(f"[trajectòria] P{idx + 1} pausa = {self._waits[idx]:g} s")
        self._wait_changed()
        self._flash(f"P{idx + 1} · pausa {_fmt_wait(self._waits[idx])}")

    # Posa la mateixa pausa a tots els punts.
    def _set_wait_all(self, seconds):
        if not self._points:
            return
        s = float(min(max(seconds, 0.0), WAIT_MAX_S))
        self._waits = [s] * len(self._points)
        print(f"[trajectòria] pausa de {s:g} s a tots els punts")
        self._wait_changed()
        self._flash(f"Tots · pausa {_fmt_wait(s)}")

    def _ask_wait(self, idx):
        value, ok = QtWidgets.QInputDialog.getDouble(
            self, "Pausa", f"Segons d'espera a P{idx + 1}:", self._waits[idx], 0.0, WAIT_MAX_S, 1
        )
        if ok:
            self._set_wait(idx, value)

    def _wait_changed(self):
        self._refresh_chip_labels()
        self._redraw_scene()
        self._save()

    # Quan canvien els punts: refà les etiquetes, el dibuix i desa el fitxer.
    def _points_changed(self):
        self._done_idx = set()
        self._rebuild_chips()
        self._redraw_scene()
        self._save()
        self._refresh_controls()

    # Canvia la velocitat; si ja es mou, s'aplica a l'instant.
    def _set_speed(self, pct):
        self._speed_pct = int(pct)
        if self._state == PLAYING and self.viewer._homing_goal is not None:
            self.viewer._homing_speed = self._current_speed()
        self._save()

    def _current_speed(self):
        return self._base_speed * self._speed_pct / 100.0

    def _on_loop_toggled(self, on):
        self._loop = bool(on)
        self._redraw_scene()
        self._save()

    # Es pot reproduir si hi ha punts, el mode ho permet i el hand-guide no és actiu.
    def _can_play(self):
        if not self._points:
            return False
        if self._mode not in PLAYABLE_MODES:
            return False
        if getattr(self.viewer, "_handguide_active", False):
            return False
        return True

    # Play és també Pausa i Continuar segons l'estat. En començar, es posa en cua tots
    # els punts.
    def _on_play(self):
        if self._state == PLAYING:
            self.pause()
            return
        if not self._can_play():
            return
        if self._state == PAUSED:
            self._state = PLAYING
            print(f"[trajectòria] continua cap a P{self._queue[self._pos] + 1}")
            self._start_segment()
            self._timer.start(TICK_MS)
            self._refresh_controls()
            return
        self._run(list(range(len(self._points))))

    # Anar a un sol punt (clic a la seva etiqueta).
    def _go_to_point(self, idx):
        if self._state == PLAYING or not (0 <= idx < len(self._points)):
            return
        if not self._can_play():
            self._flash("Canvia a FK, IK6 o IK5")
            return
        self._run([idx], single=True)

    # Comença una reproducció. Abans comprova que tots els punts són vàlids (dins dels
    # límits i sense col·lisions); si algun no ho és, no comença.
    def _run(self, queue, single=False):
        for i in queue:
            ok = self._is_point_valid(self._points[i])
            if not ok:
                self._flash(f"P{i + 1} fora de límits / xoc")
                print(
                    f"[trajectòria] P{i + 1} no és vàlid " f"(límits o col·lisió): no es reprodueix"
                )
                return
        self._queue = list(queue)
        self._single = single
        self._pos = 0
        self._done_idx = set()
        self._state = PLAYING
        mirror = self._moves_real_robot()
        print(
            f"[trajectòria] PLAY · {len(queue)} punt(s) · {self._speed_pct}% · "
            f"{'bucle · ' if self._loop and not single else ''}"
            f"{'ROBOT REAL' if mirror else 'simulació'}"
        )
        self._start_segment()
        self._timer.start(TICK_MS)
        self._refresh_controls()

    # Comprova un punt amb el visor. A IK5 es fa servir la posició actual del J6, perquè
    # la broca no es controla.
    def _is_point_valid(self, q):
        q_test = np.array(q, dtype=np.float64).copy()
        if getattr(self.viewer, "_ik5dof", False):
            q_test[5] = self.viewer.q[5]
        check = getattr(self.viewer, "_check_q_valid", None)
        if check is None:
            return True
        try:
            ok, _violating = check(q_test)
            return bool(ok)
        except Exception as e:
            print(f"[trajectòria] error validant punt: {e}")
            return False

    # Comença el moviment cap al punt actual de la cua, posant-lo com a objectiu del
    # moviment lent del visor.
    def _start_segment(self):
        idx = self._queue[self._pos]
        goal = self._points[idx].copy()
        v = self.viewer
        v.cancel_motion()
        v.blocked_violating = set()
        v._homing_speed = self._current_speed()
        v._homing_goal = goal.copy()
        self._goal = goal
        self._dwell_until = None
        self._active_idx = idx
        self._refresh_chip_styles()
        self._redraw_scene()
        self._refresh_status()

    # Diu si s'ha arribat al punt: totes les articulacions a menys de 0,01 rad (a IK5,
    # sense el J6).
    def _reached(self):
        if self._goal is None:
            return False
        delta = np.abs(np.asarray(self.viewer.q, dtype=np.float64) - self._goal)
        if getattr(self.viewer, "_ik5dof", False):
            delta[5] = 0.0
        return float(np.max(delta)) <= REACH_TOL_RAD

    # Cada 20 ms: si s'espera una pausa, mira si s'ha acabat; si el visor encara es mou,
    # no fa res; si s'ha arribat, marca el punt com a fet i o bé acaba o passa a la
    # pausa mínima (0,4 s o la del punt); si el moviment s'ha aturat sense arribar
    # (col·lisió), acaba amb un avís.
    def _tick(self):
        if self._state != PLAYING:
            return
        v = self.viewer

        if self._dwell_until is not None:
            if time.monotonic() < self._dwell_until:
                if self._waits[self._queue[self._pos]] > 0:
                    self._refresh_status()
                return
            self._dwell_until = None
            self._advance()
            return

        if v._homing_goal is not None:
            return

        if self._reached():
            idx = self._queue[self._pos]
            self._done_idx.add(idx)
            last = self._pos >= len(self._queue) - 1
            if last and (self._single or not self._loop):
                self._finish(f"P{idx + 1} assolit" if self._single else "Trajectòria completada")
                return
            self._dwell_until = time.monotonic() + max(DWELL_S, self._waits[idx])
            self._refresh_status()
            return

        blocked = bool(getattr(v, "blocked_violating", None))
        self._finish("Aturat: col·lisió" if blocked else "Aturat")

    # Passa al punt següent, tornant al primer si hi ha bucle.
    def _advance(self):
        self._pos += 1
        if self._pos >= len(self._queue):
            self._pos = 0
            self._done_idx = set()
        self._start_segment()

    # Pausa: atura el moviment i recorda on era.
    def pause(self):
        if self._state != PLAYING:
            return
        self.viewer.cancel_motion()
        self._timer.stop()
        self._state = PAUSED
        self._dwell_until = None
        print("[trajectòria] pausa")
        self._refresh_controls()

    # Atura del tot i deixa la barra en repòs.
    def stop(self):
        if self._state == IDLE:
            return
        try:
            self.viewer.cancel_motion()
        except Exception:
            pass
        self._finish("Aturat")

    # Tanca una reproducció: atura el temporitzador, esborra l'estat, restaura la
    # velocitat base i mostra el missatge.
    def _finish(self, message):
        self._timer.stop()
        self._state = IDLE
        self._goal = None
        self._dwell_until = None
        self._active_idx = None
        self._queue = []
        self._pos = 0
        try:
            self.viewer._homing_speed = self._base_speed
        except Exception:
            pass
        print(f"[trajectòria] {message}")
        self._refresh_chip_styles()
        self._redraw_scene()
        self._flash(message)
        self._refresh_controls()

    # Diu si la reproducció mouria el robot real: motors connectats i mirall activat.
    def _moves_real_robot(self):
        mc = getattr(self.viewer, "motor_controller", None)
        try:
            connected = bool(mc is not None and mc.is_connected)
        except Exception:
            connected = False
        return connected and bool(getattr(self.viewer, "mirror_active", False))

    # Refà les etiquetes dels punts. Un clic hi va, un clic dret obre el menú.
    def _rebuild_chips(self):
        for chip in self._chips:
            self._chips_layout.removeWidget(chip)
            chip.deleteLater()
        self._chips = []

        self._empty_hint.setVisible(not self._points)
        insert_at = self._chips_layout.count() - 1
        for i in range(len(self._points)):
            chip = QtWidgets.QPushButton(self._chip_label(i))
            chip.setCursor(Qt.PointingHandCursor)
            chip.setFixedHeight(26)
            chip.setMinimumWidth(40)
            chip.setContextMenuPolicy(Qt.CustomContextMenu)
            chip.clicked.connect(lambda _c, idx=i: self._go_to_point(idx))
            chip.customContextMenuRequested.connect(
                lambda pos, idx=i, c=chip: self._chip_menu(idx, c.mapToGlobal(pos))
            )
            self._chips_layout.insertWidget(insert_at + i, chip)
            self._chips.append(chip)
        self._refresh_chip_styles()

    def _chip_label(self, i):
        w = self._waits[i]
        return f"P{i + 1} · {_fmt_wait(w)}" if w > 0 else f"P{i + 1}"

    def _refresh_chip_labels(self):
        for i, chip in enumerate(self._chips):
            chip.setText(self._chip_label(i))

    def _refresh_chip_styles(self):
        for i, chip in enumerate(self._chips):
            if i == self._active_idx:
                state = "active"
            elif i in self._done_idx:
                state = "done"
            else:
                state = "idle"
            chip.setStyleSheet(_chip_style(state))
        if self._active_idx is not None and self._active_idx < len(self._chips):
            self._chips_area.ensureWidgetVisible(self._chips[self._active_idx], 40, 0)

    # Menú d'un punt: anar-hi, actualitzar-lo amb la posició actual, posar-li pausa
    # (predefinida o a mida), posar la mateixa pausa a tots, o esborrar-lo.
    def _chip_menu(self, idx, global_pos):
        menu = QtWidgets.QMenu(self)
        menu.setStyleSheet(f"""
            QMenu {{
                background-color: {C_PANEL_ALT};
                border: 1px solid {C_BORDER_STRONG};
                border-radius: 8px;
                padding: 4px;
            }}
            QMenu::item {{
                color: {C_TEXT};
                padding: 6px 18px;
                border-radius: 5px;
                font-size: {SIZE_XS}px;
                font-weight: 600;
            }}
            QMenu::item:selected  {{ background-color: {C_BORDER_STRONG}; }}
            QMenu::item:disabled  {{ color: {C_TEXT_MUTED}; }}
            QMenu::separator {{ height: 1px; background: {C_BORDER_STRONG}; margin: 4px 6px; }}
        """)
        act_go = menu.addAction(f"Anar a P{idx + 1}")
        act_replace = menu.addAction("Actualitzar amb la posició actual")
        menu.addSeparator()
        current = self._waits[idx]
        wait_menu = menu.addMenu(f"Pausa en aquest punt  ({_fmt_wait(current)})")
        wait_menu.setStyleSheet(menu.styleSheet())
        wait_actions = {}
        for sec in WAIT_PRESETS_S:
            a = wait_menu.addAction("Sense pausa" if sec == 0 else _fmt_wait(sec))
            a.setCheckable(True)
            a.setChecked(abs(current - sec) < 1e-6)
            wait_actions[a] = sec
        wait_menu.addSeparator()
        act_wait_custom = wait_menu.addAction("Altres…")
        act_wait_all = menu.addAction(f"Posar {_fmt_wait(current)} de pausa a tots els punts")
        menu.addSeparator()
        act_delete = menu.addAction("Esborrar punt")
        busy = self._state != IDLE
        act_go.setEnabled(not busy)
        act_replace.setEnabled(not busy)
        act_delete.setEnabled(not busy)
        chosen = menu.exec_(global_pos)
        if chosen in wait_actions:
            self._set_wait(idx, wait_actions[chosen])
        elif chosen is act_wait_custom:
            self._ask_wait(idx)
        elif chosen is act_wait_all:
            self._set_wait_all(current)
        elif chosen is act_go:
            self._go_to_point(idx)
        elif chosen is act_replace:
            self._replace_point(idx)
        elif chosen is act_delete:
            self._delete_point(idx)

    # Activa o desactiva els botons segons l'estat.
    def _refresh_controls(self):
        playing = self._state == PLAYING
        paused = self._state == PAUSED
        can = self._can_play()

        if playing:
            self.btn_play.setText("❚❚  Pausa")
            self.btn_play.setEnabled(True)
        elif paused:
            self.btn_play.setText("▶  Continuar")
            self.btn_play.setEnabled(can)
        else:
            self.btn_play.setText("▶  Play")
            self.btn_play.setEnabled(can)

        self.btn_stop.setEnabled(self._state != IDLE)
        self.btn_add.setEnabled(not playing)
        self.btn_clear.setEnabled(bool(self._points) and not playing)

        self._speed_buttons[self._speed_pct].setChecked(True)
        self.btn_loop.blockSignals(True)
        self.btn_loop.setChecked(self._loop)
        self.btn_loop.blockSignals(False)

        self._refresh_status()

    # Mostra un missatge breu (1,8 s) a la barra.
    def _flash(self, text):
        self._flash_text = text
        self._flash_until = time.monotonic() + FLASH_MS / 1000.0
        self._refresh_status()
        QtCore.QTimer.singleShot(FLASH_MS + 50, self._refresh_status)

    # Text de l'estat: durant la reproducció, quin punt, quant falta de la pausa i ROBOT
    # o SIM; si no, el missatge breu o el nombre de punts.
    def _refresh_status(self):
        if self._state == PLAYING and self._queue:
            idx = self._queue[self._pos]
            where = "ROBOT" if self._moves_real_robot() else "SIM"
            left = self._dwell_until - time.monotonic() if self._dwell_until is not None else 0.0
            if left > 0 and self._waits[idx] > 0:
                text = f"⏸ P{idx + 1}  ·  {left:.1f} s  ·  {where}"
            elif self._single:
                text = f"→ P{idx + 1}  ·  {where}"
            else:
                text = (
                    f"→ P{idx + 1}  ·  {self._pos + 1}/{len(self._queue)}"
                    f"{'  ↻' if self._loop else ''}  ·  {where}"
                )
            color = C_TEXT
        elif self._state == PAUSED and self._queue:
            text = f"En pausa  ·  P{self._queue[self._pos] + 1}"
            color = C_TEXT
        elif self._flash_text and time.monotonic() < self._flash_until:
            text = self._flash_text
            color = C_TEXT
        else:
            n = len(self._points)
            text = "" if n == 0 else f"{n} punt{'s' if n != 1 else ''}"
            color = C_TEXT_DIM
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet(
            f"background: transparent; border: none; color: {color}; "
            f"font-size: {SIZE_XS}px; font-family: {FONT_MONO}; "
        )

    # Dibuixa al 3D els punts (esferes, la del punt actiu més grossa), les seves
    # etiquetes i la línia que els uneix, calculada interpolant els angles i fent la
    # cinemàtica directa per veure on passa la punta. Si hi ha bucle, hi afegeix el tram
    # de l'últim al primer.
    def _redraw_scene(self):
        plotter = getattr(self.viewer, "plotter", None)
        robot = getattr(self.viewer, "robot", None)
        if plotter is None or robot is None:
            return

        try:
            import pyvista as pv
        except Exception:
            return

        for name in self._actor_names:
            try:
                plotter.remove_actor(name)
            except Exception:
                pass
        self._actor_names = []

        if not self._points:
            plotter.render()
            return

        try:
            tcp = np.array([forward_kinematics(robot, q)["tcp_link"][:3, 3] for q in self._points])

            pairs = list(zip(self._points[:-1], self._points[1:]))
            if self._loop and len(self._points) > 2:
                pairs.append((self._points[-1], self._points[0]))

            path = []
            for qa, qb in pairs:
                for t in np.linspace(0.0, 1.0, PATH_SAMPLES):
                    q = qa + (qb - qa) * t
                    path.append(forward_kinematics(robot, q)["tcp_link"][:3, 3])

            if len(path) >= 2:
                line = pv.lines_from_points(np.array(path))
                plotter.add_mesh(
                    line, color=C_PATH, line_width=2, opacity=0.75, lighting=False, name="traj_path"
                )
                self._actor_names.append("traj_path")

            for i, p in enumerate(tcp):
                active = i == self._active_idx
                sphere = pv.Sphere(
                    radius=0.0075 if active else 0.0045,
                    center=p,
                    theta_resolution=24,
                    phi_resolution=24,
                )
                name = f"traj_pt_{i}"
                plotter.add_mesh(
                    sphere,
                    color=C_POINT_ON if active else C_POINT,
                    opacity=1.0 if active else 0.9,
                    smooth_shading=True,
                    specular=0.3,
                    specular_power=12,
                    ambient=0.35,
                    diffuse=0.7,
                    name=name,
                )
                self._actor_names.append(name)

            try:
                plotter.add_point_labels(
                    tcp + np.array([0.0, 0.0, 0.014]),
                    [self._chip_label(i) for i in range(len(tcp))],
                    font_size=11,
                    text_color="#e5e5ea",
                    bold=True,
                    shape=None,
                    show_points=False,
                    always_visible=True,
                    name="traj_labels",
                )
                self._actor_names.append("traj_labels")
            except Exception as e:
                print(f"[trajectòria] etiquetes: {e}")

            plotter.render()
        except Exception as e:
            print(f"[trajectòria] error dibuixant: {e}")

    # Llegeix data/trajectoria.json: punts (sis números finits), pauses, velocitat i
    # bucle. Descarta el que no és vàlid.
    def _load(self):
        path = _traj_path()
        if not os.path.exists(path):
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            pts, waits = [], []
            raw_waits = data.get("waits", [])
            for i, q in enumerate(data.get("points", [])):
                arr = np.array(q, dtype=np.float64)
                if arr.shape == (6,) and np.all(np.isfinite(arr)):
                    pts.append(arr)
                    try:
                        w = float(raw_waits[i])
                    except (IndexError, TypeError, ValueError):
                        w = 0.0
                    waits.append(min(max(w, 0.0), WAIT_MAX_S) if np.isfinite(w) else 0.0)
            self._points = pts
            self._waits = waits
            speed = int(data.get("speed_pct", DEFAULT_SPEED))
            self._speed_pct = speed if speed in SPEEDS_PCT else DEFAULT_SPEED
            self._loop = bool(data.get("loop", False))
            print(f"[trajectòria] {len(pts)} punt(s) carregats de {path}")
        except Exception as e:
            print(f"[trajectòria] error llegint {path}: {e}")

    # Desa punts, pauses, velocitat i bucle en un JSON.
    def _save(self):
        path = _traj_path()
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as f:
                json.dump(
                    {
                        "points": [q.tolist() for q in self._points],
                        "waits": list(self._waits),
                        "speed_pct": self._speed_pct,
                        "loop": self._loop,
                    },
                    f,
                    indent=2,
                )
        except Exception as e:
            print(f"[trajectòria] error desant {path}: {e}")

    # En tancar, atura el temporitzador.
    def cleanup(self):
        self._timer.stop()
        self._state = IDLE
