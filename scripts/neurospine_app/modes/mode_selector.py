# Les cinc targetes de mode que hi ha a dalt de la pantalla del robot. Cada targeta
# mostra el nom del mode i la seva tecla. En clicar-ne una, el selector emet un senyal
# amb l'identificador del mode i la pantalla del robot fa el canvi.

from qtpy import QtWidgets
from qtpy.QtCore import Qt, Signal

from ..theme import (
    C_PANEL,
    C_BORDER,
    C_BORDER_STRONG,
    C_TEXT,
    C_TEXT_DIM,
    C_TEXT_MUTED,
    SIZE_SM,
    FONT_MONO,
)
from .modes_config import MODES, get_mode


# Una targeta. Canvia de color si està activa o si el cursor hi és a sobre, i en fer-hi
# clic emet el seu identificador.
class ModeCard(QtWidgets.QFrame):
    clicked = Signal(str)

    HEIGHT = 40

    def __init__(self, mode_dict, parent=None):
        super().__init__(parent)
        self.mode = mode_dict
        self._active = False
        self._hover = False
        self.setFixedHeight(self.HEIGHT)
        self.setCursor(Qt.PointingHandCursor)
        self.setAttribute(Qt.WA_Hover, True)

        main = QtWidgets.QHBoxLayout(self)
        main.setContentsMargins(12, 0, 12, 0)
        main.setSpacing(8)
        main.setAlignment(Qt.AlignCenter)

        self.name_label = QtWidgets.QLabel(self.mode["name"])
        main.addWidget(self.name_label)

        hk = QtWidgets.QLabel(self.mode["hotkey"])
        hk.setAlignment(Qt.AlignCenter)
        hk.setFixedSize(16, 16)
        hk.setStyleSheet(
            f"background: transparent; border: 1px solid {C_BORDER_STRONG}; "
            f"border-radius: 3px; color: {C_TEXT_MUTED}; "
            f"font-size: 9px; font-family: {FONT_MONO};"
        )
        main.addWidget(hk)

        self._refresh_style()

    def set_active(self, active):
        if self._active != active:
            self._active = active
            self._refresh_style()

    def _refresh_style(self):
        if self._active:
            bg, col, weight = "rgba(255,255,255,0.10)", C_TEXT, 600
        else:
            bg = "rgba(255,255,255,0.03)" if self._hover else "transparent"
            col, weight = (C_TEXT if self._hover else C_TEXT_DIM), 500
        self.setStyleSheet(
            f"ModeCard {{ background-color: {bg}; border: none; border-radius: 6px; }}"
        )
        self.name_label.setStyleSheet(
            f"background: transparent; border: none; color: {col}; "
            f"font-size: {SIZE_SM + 1}px; font-weight: {weight};"
        )

    def enterEvent(self, e):
        self._hover = True
        self._refresh_style()
        super().enterEvent(e)

    def leaveEvent(self, e):
        self._hover = False
        self._refresh_style()
        super().leaveEvent(e)

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton:
            self.clicked.emit(self.mode["id"])
        super().mousePressEvent(e)


# El conjunt de targetes. Només una està activa. set_mode canvia la targeta activa i, si
# no és silenciós, avisa del canvi.
class ModeSelector(QtWidgets.QFrame):
    modeChanged = Signal(str)

    HEIGHT = 50

    def __init__(self, initial_mode="ik6", parent=None):
        super().__init__(parent)
        self.setFixedHeight(self.HEIGHT)
        self.setStyleSheet(f"""
            ModeSelector {{
                background-color: {C_PANEL};
                border: 1px solid {C_BORDER};
                border-radius: 10px;
            }}
        """)

        self._current = initial_mode
        self._cards = {}

        h = QtWidgets.QHBoxLayout(self)
        h.setContentsMargins(5, 5, 5, 5)
        h.setSpacing(4)
        for mode in MODES:
            card = ModeCard(mode)
            card.clicked.connect(self._on_card_clicked)
            self._cards[mode["id"]] = card
            h.addWidget(card, 1)

        self.set_mode(initial_mode, silent=True)

    def _on_card_clicked(self, mode_id):
        if mode_id != self._current:
            self.set_mode(mode_id)

    def set_mode(self, mode_id, silent=False):
        if not get_mode(mode_id):
            return
        self._current = mode_id
        for mid, card in self._cards.items():
            card.set_active(mid == mode_id)
        if not silent:
            self.modeChanged.emit(mode_id)
