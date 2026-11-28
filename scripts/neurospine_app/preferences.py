# Preferències de l'usuari: el pacient actiu i els ports del robot i del mando. Es
# guarden a data/preferences.json. Si el fitxer no existeix, o li falta alguna clau,
# s'utilitzen els valors per defecte. Els canvis només s'apliquen en tornar a arrencar el
# programa.

import os
import json

from qtpy import QtWidgets
from qtpy.QtCore import Qt

from .theme import C_TEXT_DIM, C_ACCENT, C_ON_ACCENT, SIZE_SM

# Valors per defecte: el robot i el mando es troben a través del Ventuno pel seu nom
# (ventunoq.local, que no depèn de la IP), ports 5000 i 5001, i el pacient és el 839201.
DEFAULT_PREFS = {
    "mando_port": "tcp://ventunoq.local:5001",
    "mando_baudrate": 115200,
    "robot_port": "tcp://ventunoq.local:5000",
    "pacient_id": "839201",
}


# Camí del fitxer de preferències, dins de la carpeta data del projecte.
def _prefs_path():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    return os.path.join(root, "data", "preferences.json")


# Llegeix el fitxer i el fusiona amb els valors per defecte. Si no es pot llegir, usa
# els valors per defecte.
def load_preferences():
    path = _prefs_path()
    if not os.path.exists(path):
        return dict(DEFAULT_PREFS)

    try:
        with open(path, "r", encoding="utf-8") as f:
            saved = json.load(f)
        prefs = dict(DEFAULT_PREFS)
        prefs.update(saved)
        return prefs
    except Exception as e:
        print(f"[prefs] Error llegint {path}: {e}")
        return dict(DEFAULT_PREFS)


# Desa les preferències en format JSON.
def save_preferences(prefs):
    path = _prefs_path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    try:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(prefs, f, indent=2, ensure_ascii=False)
    except Exception as e:
        print(f"[prefs] Error guardant {path}: {e}")


# Diàleg d'ajustos, amb quatre camps: pacient, port del robot, port del mando i
# velocitat del mando.
class PreferencesDialog(QtWidgets.QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Ajustos")
        self.setMinimumWidth(460)
        self.prefs = load_preferences()

        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(24, 22, 24, 20)
        v.setSpacing(14)

        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(Qt.AlignLeft)
        form.setHorizontalSpacing(20)
        form.setVerticalSpacing(10)

        self.edit_pacient = QtWidgets.QLineEdit(str(self.prefs["pacient_id"]))
        form.addRow(self._label("Pacient"), self.edit_pacient)

        self.edit_robot_port = QtWidgets.QLineEdit(str(self.prefs["robot_port"]))
        form.addRow(self._label("Robot"), self.edit_robot_port)

        self.edit_mando_port = QtWidgets.QLineEdit(str(self.prefs["mando_port"]))
        form.addRow(self._label("Mando"), self.edit_mando_port)

        self.spin_mando_baud = QtWidgets.QSpinBox()
        self.spin_mando_baud.setRange(9600, 921600)
        self.spin_mando_baud.setSingleStep(9600)
        self.spin_mando_baud.setValue(int(self.prefs["mando_baudrate"]))
        form.addRow(self._label("Baud mando"), self.spin_mando_baud)

        v.addLayout(form)
        v.addStretch()

        buttons = QtWidgets.QHBoxLayout()
        buttons.addStretch()
        self.btn_cancel = QtWidgets.QPushButton("Cancel·lar")
        self.btn_cancel.clicked.connect(self.reject)
        buttons.addWidget(self.btn_cancel)
        self.btn_save = QtWidgets.QPushButton("Desar")
        self.btn_save.setStyleSheet(
            f"QPushButton {{ background-color: {C_ACCENT}; color: {C_ON_ACCENT}; border: none; }}"
        )
        self.btn_save.clicked.connect(self._on_save)
        buttons.addWidget(self.btn_save)
        v.addLayout(buttons)

    def _label(self, text):
        lbl = QtWidgets.QLabel(text)
        lbl.setStyleSheet(f"color: {C_TEXT_DIM}; font-size: {SIZE_SM}px;")
        return lbl

    # Desa els valors dels camps i avisa que cal reiniciar l'app.
    def _on_save(self):
        self.prefs["mando_port"] = self.edit_mando_port.text().strip()
        self.prefs["mando_baudrate"] = int(self.spin_mando_baud.value())
        self.prefs["robot_port"] = self.edit_robot_port.text().strip()
        self.prefs["pacient_id"] = self.edit_pacient.text().strip()
        self.prefs.pop("auto_connect_mando", None)
        save_preferences(self.prefs)
        QtWidgets.QMessageBox.information(self, "Ajustos", "Desat. Reinicia l'app per aplicar-ho.")
        self.accept()
