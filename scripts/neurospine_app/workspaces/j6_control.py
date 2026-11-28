# Panell de la broca (motor J6), dins del panell del mode IK5. Té un lliscador de
# corrent (de -5000 a +5000 mA) i els botons Start i Stop. Aquest fitxer només gestiona
# la interfície i emet senyals: torqueRequested amb el corrent demanat i stopRequested.
# Qui fa girar el motor de debò és J6Drill (modes/j6_drill.py).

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
    SIZE_SM,
    FONT_MONO,
)

# Corrent màxim del lliscador.
MAX_CURRENT_MA = 5000


# El panell. Mentre la broca està en marxa, cada canvi del lliscador torna a enviar el
# corrent demanat; amb la broca aturada, el lliscador no té efecte.
class J6ControlPanel(QtWidgets.QFrame):
    torqueRequested = QtCore.Signal(int)
    stopRequested = QtCore.Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.running = False
        self.setObjectName("J6ControlPanel")
        self.setFixedWidth(280)
        self.setStyleSheet(f"""
            QFrame#J6ControlPanel {{
                background-color: {C_PANEL}; border: 1px solid {C_BORDER}; border-radius: 12px;
            }}
            QLabel {{ background: transparent; border: none; }}
            QPushButton {{
                background-color: {C_PANEL_ALT}; color: {C_TEXT_DIM};
                border: 1px solid {C_BORDER_STRONG}; border-radius: 6px;
                font-size: {SIZE_SM}px; font-weight: 600;
            }}
            QPushButton:hover    {{ background-color: {C_BORDER}; color: {C_TEXT}; }}
            QPushButton:disabled {{ color: {C_TEXT_MUTED}; border: 1px solid {C_BORDER}; }}
            QPushButton#Start:enabled {{ background-color: {C_ACCENT}; color: {C_ON_ACCENT}; border: none; }}
        """)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(10)

        row = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("Broca")
        title.setStyleSheet(f"color: {C_TEXT}; font-size: {SIZE_SM + 1}px; font-weight: 600;")
        row.addWidget(title)
        row.addStretch()
        self.tor_value = QtWidgets.QLabel("0 mA")
        self.tor_value.setStyleSheet(f"color: {C_TEXT}; font-size: 18px; font-family: {FONT_MONO};")
        row.addWidget(self.tor_value)
        layout.addLayout(row)

        self.slider_tor = QtWidgets.QSlider(Qt.Horizontal)
        self.slider_tor.setRange(-MAX_CURRENT_MA, MAX_CURRENT_MA)
        self.slider_tor.setValue(0)
        self.slider_tor.valueChanged.connect(self._on_tor_slider)
        layout.addWidget(self.slider_tor)

        buttons = QtWidgets.QHBoxLayout()
        buttons.setSpacing(6)
        self.btn_start = QtWidgets.QPushButton("Start")
        self.btn_start.setObjectName("Start")
        self.btn_stop = QtWidgets.QPushButton("Stop")
        for b in (self.btn_start, self.btn_stop):
            b.setMinimumHeight(34)
            b.setCursor(Qt.PointingHandCursor)
            buttons.addWidget(b)
        self.btn_start.clicked.connect(self._on_start)
        self.btn_stop.clicked.connect(self._on_stop)
        self.btn_stop.setEnabled(False)
        layout.addLayout(buttons)

    # Mostra el valor i, si està en marxa, l'envia.
    def _on_tor_slider(self, value):
        self.tor_value.setText(f"{value:+d} mA" if value else "0 mA")
        if self.running:
            self.torqueRequested.emit(value)

    # Start: marca en marxa, canvia l'estat dels botons i envia el corrent del
    # lliscador.
    def _on_start(self):
        self.running = True
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.torqueRequested.emit(self.slider_tor.value())

    # Stop: torna a l'estat aturat i emet el senyal.
    def _on_stop(self):
        self.set_stopped()
        self.stopRequested.emit()

    # Deixa el panell com aturat, amb el lliscador a zero. No emet cap senyal, perquè
    # altres parts del programa ho cridin quan han aturat la broca per un altre motiu.
    def set_stopped(self):
        self.running = False
        self.btn_start.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self.slider_tor.blockSignals(True)
        self.slider_tor.setValue(0)
        self.slider_tor.blockSignals(False)
        self.tor_value.setText("0 mA")

    # Diu si la broca està en marxa.
    def is_running(self):
        return self.running
