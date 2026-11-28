# Finestra principal. Té tres parts: la capçalera a dalt (pacient, estat del mando, del
# robot i del registre, i el botó d'aturada d'emergència), la barra lateral a l'esquerra
# (Planificació, Robot, Registre i Ajustos) i, al mig, les pantalles. Les pantalles es
# creen només quan s'obren per primera vegada, perquè la de planificació triga uns 20
# segons a carregar el TAC. A l'inici s'obre la del robot.

import os

from qtpy import QtWidgets, QtCore

from .theme import C_TEXT, C_TEXT_DIM, C_DANGER, SIZE_BASE, global_stylesheet
from .header import Header
from .sidebar import Sidebar
from .mando_service import get_mando_service
from .preferences import load_preferences, PreferencesDialog

# Noms de les pantalles tal com es veuen.
WORKSPACE_TITLES = {"planning": "Planificació", "robot": "Robot", "registration": "Registre"}


# Al constructor: es llegeixen les preferències, es defineix la carpeta del pacient
# (data/pacients/<id>), es crea el servei del mando amb el port de les preferències i
# s'engega (si no troba el mando, no passa res), es munten capçalera, barra lateral i
# pila de pantalles, s'obre la del robot i s'engega un temporitzador d'un segon que
# actualitza els indicadors d'estat.
class NeuroSpineMainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("NeuroSpine")
        self.showMaximized()
        self.setStyleSheet(global_stylesheet())

        self.prefs = load_preferences()

        _this_dir = os.path.dirname(os.path.abspath(__file__))
        _root = os.path.dirname(os.path.dirname(_this_dir))
        self._pacient_id = self.prefs.get("pacient_id", "839201")
        self._pacient_dir = os.path.join(_root, "data", "pacients", self._pacient_id)

        self.mando_service = get_mando_service(
            port=self.prefs.get("mando_port", "tcp://ventunoq.local:5001"),
            baud=int(self.prefs.get("mando_baudrate", 115200)),
        )
        self.mando_service.connection_ok.connect(self._on_mando_status)

        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        self.header = Header()
        self.header.emergencyStop.connect(self._on_estop)
        self.header.set_patient(self._pacient_id)
        root.addWidget(self.header)

        body = QtWidgets.QWidget()
        bl = QtWidgets.QHBoxLayout(body)
        bl.setContentsMargins(0, 0, 0, 0)
        bl.setSpacing(0)

        self.sidebar = Sidebar()
        self.sidebar.workspaceRequested.connect(self._switch_workspace)
        self.sidebar.settingsRequested.connect(self._open_settings)
        bl.addWidget(self.sidebar)

        self.stack = QtWidgets.QStackedWidget()
        bl.addWidget(self.stack, 1)

        root.addWidget(body, 1)

        self._workspaces = {}

        self.mando_service.start()

        self._switch_workspace("robot")

        self._refresh_status_indicators()
        self._status_timer = QtCore.QTimer(self)
        self._status_timer.timeout.connect(self._refresh_status_indicators)
        self._status_timer.start(1000)

    # Mostra una pantalla; si encara no existeix, la crea. En entrar al robot, li demana
    # que torni a llegir els cargols del planificador, perquè si s'han canviat apareguin
    # actualitzats.
    def _switch_workspace(self, name):
        if name not in self._workspaces:
            self._workspaces[name] = self._create_workspace(name)
            if self._workspaces[name] is not None:
                self.stack.addWidget(self._workspaces[name])

        w = self._workspaces.get(name)
        if w is not None:
            self.stack.setCurrentWidget(w)
            if name == "robot" and hasattr(w, "refresh_screws_from_planning"):
                w.refresh_screws_from_planning()

        self.header.set_workspace_name(WORKSPACE_TITLES.get(name, name))
        self.sidebar.set_active(name)

    # Crea una pantalla. Mentre es construeix, mostra una pantalla de càrrega amb el seu
    # nom. El registre rep el camí del pacient i la pantalla del robot, perquè quan
    # s'aplica el registre ho enviï allà. Si hi ha un error en crear-la, es mostra una
    # pantalla d'error en lloc de tancar el programa.
    def _create_workspace(self, name):
        loading = self._make_loading_screen(name)
        self.stack.addWidget(loading)
        self.stack.setCurrentWidget(loading)
        QtWidgets.QApplication.processEvents()

        try:
            if name == "planning":
                from .workspaces.planning import PlanningWorkspace

                w = PlanningWorkspace()
            elif name == "robot":
                from .workspaces.robot import RobotWorkspace

                w = RobotWorkspace()
            elif name == "registration":
                from .workspaces.registration import RegistrationWorkspace

                w = RegistrationWorkspace(
                    pacient_dir=self._pacient_dir, robot_workspace=self._workspaces.get("robot")
                )
                w.registrationUpdated.connect(self._on_registration_updated)
            else:
                w = None
        except Exception as e:
            print(f"[main_window] Error creant workspace '{name}': {e}")
            import traceback

            traceback.print_exc()
            w = self._make_error_screen(name, str(e))

        self.stack.removeWidget(loading)
        loading.deleteLater()
        return w

    # Pantalla de càrrega: només el nom de la pantalla en gris.
    def _make_loading_screen(self, name):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setAlignment(QtCore.Qt.AlignCenter)
        v.setSpacing(20)

        lbl = QtWidgets.QLabel(WORKSPACE_TITLES.get(name, name))
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet(f"color: {C_TEXT_DIM}; font-size: {SIZE_BASE}px;")
        v.addWidget(lbl)
        return w

    # Pantalla d'error: un avís, el nom de la pantalla i el missatge.
    def _make_error_screen(self, name, msg):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setAlignment(QtCore.Qt.AlignCenter)
        v.setSpacing(16)

        icon = QtWidgets.QLabel("⚠")
        icon.setAlignment(QtCore.Qt.AlignCenter)
        icon.setStyleSheet(f"color: {C_DANGER}; font-size: 48px;")
        v.addWidget(icon)

        lbl = QtWidgets.QLabel(WORKSPACE_TITLES.get(name, name))
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet(f"color: {C_TEXT}; font-size: 15px; font-weight: 600;")
        v.addWidget(lbl)

        err = QtWidgets.QLabel(msg)
        err.setAlignment(QtCore.Qt.AlignCenter)
        err.setWordWrap(True)
        err.setStyleSheet(
            f"color: {C_TEXT_DIM}; font-size: 11px; padding: 20px; font-family: monospace;"
        )
        v.addWidget(err)
        return w

    # Quan el servei del mando canvia d'estat, s'actualitza l'indicador.
    def _on_mando_status(self, connected):
        self.header.set_mando_status(connected)

    # Cada segon: comprova si el mando i el robot estan connectats, i si el registre
    # s'ha aplicat a la pantalla del robot (que és quan té escena registrada).
    def _refresh_status_indicators(self):
        self.header.set_mando_status(self.mando_service.is_connected())

        robot_ws = self._workspaces.get("robot")
        if robot_ws is not None and hasattr(robot_ws, "is_robot_connected"):
            self.header.set_robot_status(robot_ws.is_robot_connected())
        else:
            self.header.set_robot_status(False)

        applied = bool(robot_ws is not None and getattr(robot_ws, "_reg_actors", None))
        self.header.set_registration_status(applied)

    # Quan el registre avisa que s'ha aplicat, es posa l'indicador.
    def _on_registration_updated(self, valid):
        self.header.set_registration_status(valid)

    # Obre el diàleg d'ajustos i, en tancar-lo, torna a llegir les preferències. Els
    # canvis de port o de pacient només tenen efecte en tornar a arrencar l'app.
    def _open_settings(self):
        dlg = PreferencesDialog(self)
        dlg.exec_()
        self.prefs = load_preferences()
        self.header.set_patient(self.prefs.get("pacient_id", "?"))

    # Aturada d'emergència des de la capçalera: demana a la pantalla del robot que ho
    # aturi tot (motors en RESET) i mostra un avís recordant que l'aturada de veritat és
    # la física.
    def _on_estop(self):
        robot_ws = self._workspaces.get("robot")
        if robot_ws is not None and hasattr(robot_ws, "emergency_stop"):
            try:
                robot_ws.emergency_stop()
            except Exception as e:
                print(f"[e-stop] Error aturant robot: {e}")

        QtWidgets.QMessageBox.critical(
            self, "E-STOP", "Motors en RESET.\nComprova l'aturada física."
        )

    # En tancar: atura el temporitzador i el mando, i crida cleanup() de cada pantalla
    # oberta. El de la pantalla del robot posa la broca a zero, atura el hand-guide i fa
    # RESET de tots els motors (queden lliures) i tanca la connexió.
    def closeEvent(self, event):
        self._status_timer.stop()
        self.mando_service.stop()

        for name, w in self._workspaces.items():
            if hasattr(w, "cleanup"):
                try:
                    w.cleanup()
                except Exception as e:
                    print(f"[cleanup {name}] {e}")

        event.accept()
