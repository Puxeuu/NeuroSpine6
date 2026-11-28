# Barra de dalt de la finestra: nom de l'app, nom de la pantalla activa, pacient, tres
# indicadors d'estat (Mando, Robot i Registre, que s'il·luminen en blanc quan estan
# actius) i el botó d'aturada d'emergència. El botó només emet un senyal (emergencyStop)
# que recull la finestra principal; l'aturada real la fa la pantalla del robot.

from qtpy import QtWidgets, QtCore

from .theme import (
    C_BG_HEADER,
    C_BORDER,
    C_TEXT,
    C_TEXT_DIM,
    C_TEXT_MUTED,
    C_DANGER,
    SIZE_SM,
    SIZE_BASE,
    FONT_MONO,
    style_pill,
)


# Alçada fixa de 52 píxels. Al constructor es munta la fila d'elements, i els indicadors
# es posen inicialment com a apagats.
class Header(QtWidgets.QFrame):
    HEIGHT = 52
    emergencyStop = QtCore.Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("Header")
        self.setFixedHeight(self.HEIGHT)
        self.setStyleSheet(f"""
            QFrame#Header {{
                background-color: {C_BG_HEADER};
                border: none;
                border-bottom: 1px solid {C_BORDER};
            }}
            QLabel {{ background: transparent; border: none; }}
        """)

        layout = QtWidgets.QHBoxLayout(self)
        layout.setContentsMargins(20, 0, 12, 0)
        layout.setSpacing(14)

        app_name = QtWidgets.QLabel("NeuroSpine")
        app_name.setStyleSheet(f"color: {C_TEXT}; font-size: {SIZE_BASE}px; font-weight: 600;")
        layout.addWidget(app_name)

        self.workspace_label = QtWidgets.QLabel("")
        self.workspace_label.setStyleSheet(
            f"color: {C_TEXT_DIM}; font-size: {SIZE_SM}px; "
            f"padding-left: 12px; border-left: 1px solid {C_BORDER};"
        )
        layout.addWidget(self.workspace_label)

        layout.addStretch()

        self.patient_label = QtWidgets.QLabel("")
        self.patient_label.setStyleSheet(
            f"color: {C_TEXT_DIM}; font-size: {SIZE_SM}px; font-family: {FONT_MONO};"
        )
        layout.addWidget(self.patient_label)

        self.status_mando = QtWidgets.QLabel("Mando")
        self.status_robot = QtWidgets.QLabel("Robot")
        self.status_reg = QtWidgets.QLabel("Registre")
        for w in (self.status_mando, self.status_robot, self.status_reg):
            w.setFixedHeight(24)
            w.setAlignment(QtCore.Qt.AlignCenter)
            layout.addWidget(w)

        self.set_mando_status(False)
        self.set_robot_status(False)
        self.set_registration_status(False)

        self.btn_estop = QtWidgets.QPushButton("E-STOP")
        self.btn_estop.setFixedHeight(34)
        self.btn_estop.setCursor(QtCore.Qt.PointingHandCursor)
        self.btn_estop.setStyleSheet(f"""
            QPushButton {{
                background-color: {C_DANGER}; color: white; border: none;
                border-radius: 7px; padding: 0 18px;
                font-size: {SIZE_SM}px; font-weight: 700;
            }}
            QPushButton:hover   {{ background-color: #ff5a50; }}
            QPushButton:pressed {{ background-color: #d63a30; }}
        """)
        self.btn_estop.clicked.connect(self.emergencyStop.emit)
        layout.addSpacing(6)
        layout.addWidget(self.btn_estop)

    # Mostra el nom de la pantalla activa.
    def set_workspace_name(self, name):
        self.workspace_label.setText(name)

    # Mostra l'identificador del pacient.
    def set_patient(self, patient_id):
        self.patient_label.setText(f"Pacient {patient_id}")

    # Pinta un indicador: text clar i fons suau si està actiu, i text gris sense fons si
    # no.
    def _pill(self, label, on):
        label.setStyleSheet(
            style_pill(C_TEXT if on else C_TEXT_MUTED, bg_alpha=0.10 if on else 0.0)
        )

    # Indicador del mando.
    def set_mando_status(self, connected):
        self._pill(self.status_mando, connected)

    # Indicador del robot.
    def set_robot_status(self, connected):
        self._pill(self.status_robot, connected)

    # Indicador del registre: encès quan el registre s'ha aplicat a la pantalla del
    # robot.
    def set_registration_status(self, ok):
        self._pill(self.status_reg, ok)
