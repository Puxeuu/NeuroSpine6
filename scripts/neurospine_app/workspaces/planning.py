# Pantalla de Planificació: només és una caixa que conté PlanningWidget
# (planning_widget.py), que és on hi ha tot. Si en crear-la hi ha un error, mostra un
# avís en lloc de tancar l'app.

from qtpy import QtWidgets, QtCore

from .planning_widget import PlanningWidget
from ..ui import error_widget


# Crea el planificador i reenvia el seu senyal de canvi de cargols.
class PlanningWorkspace(QtWidgets.QWidget):
    cargolsChanged = QtCore.Signal(list)

    def __init__(self, parent=None):
        super().__init__(parent)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        try:
            self.widget = PlanningWidget()
            self.widget.cargolsChanged.connect(self.cargolsChanged.emit)
            layout.addWidget(self.widget)
        except Exception as e:
            self.widget = None
            layout.addWidget(error_widget("Planificació", e))

    # Passa el tancament al planificador.
    def cleanup(self):
        if self.widget:
            self.widget.cleanup()
