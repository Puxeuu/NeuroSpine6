# Punt d'entrada del programa. S'executa amb 'venv/bin/python neurospine.py'. Opcions:
# --presentacio i --simulacio (robot virtual).
# Aquest fitxer només prepara l'entorn i obre la finestra principal; la resta és a
# scripts/neurospine_app.

import os
import sys

# Afegeix l'arrel del projecte i la carpeta scripts als camins de Python, perquè es
# puguin importar 'src' i 'neurospine_app' des de qualsevol lloc.
_ROOT = os.path.dirname(os.path.abspath(__file__))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

_SCRIPTS = os.path.join(_ROOT, "scripts")
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)


# Funció principal: prepara el programa i l'obre. Fa quatre coses, per ordre:
#
# 1. Llegeix les opcions que s'han escrit en executar-lo (--presentacio i --simulacio).
#
# 2. Amb --presentacio, abans de crear l'aplicació activa QtWebEngine, que és la part
#    de Qt que mostra pàgines web (HTML) dins de la finestra; la presentació de la
#    defensa és una pàgina web. També fa que tots els elements gràfics comparteixin el
#    mateix context d'OpenGL (el que dibuixa el 3D), perquè el visor 3D i la pàgina web
#    puguin conviure a la mateixa finestra. Qt demana que això es faci abans de crear
#    l'aplicació.
#
# 3. Amb --simulacio, canvia la funció que connecta amb els motors (MotorController.
#    connect) per una altra que sempre dona error. Així, quan es prem Connectar, la
#    connexió falla i no es toca cap motor: el robot és només el dibuix de la pantalla
#    i tot el càlcul funciona igual. Sense --simulacio, la connexió és la normal.
#
# 4. Crea l'aplicació i la finestra principal, i la mostra. Amb --presentacio, a més,
#    arrenca la presentació uns instants després d'obrir la finestra.
def main():
    presentacio = "--presentacio" in sys.argv
    simulacio = "--simulacio" in sys.argv
    from qtpy import QtWidgets, QtCore

    if presentacio:
        QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
        import importlib

        importlib.import_module("PyQt5.QtWebEngineWidgets")
    if simulacio:
        import src.hardware.motor_controller as mc

        def _sense_motors(self):
            raise RuntimeError("simulació: motors desactivats")

        mc.MotorController.connect = _sense_motors
    from neurospine_app.main_window import NeuroSpineMainWindow

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle(
        "Fusion"
    )  # Aplicar un estil igual. Sense això, a Windows els botons tenen un aspecte diferent del de Linux i Mac.
    import locale

    locale.setlocale(
        locale.LC_NUMERIC, "C"
    )  # Obliga a utilitzar el punt com a separador decimal, no la coma.

    win = NeuroSpineMainWindow()
    win.show()

    if presentacio:
        from neurospine_app.presentation import Presentation

        deck = os.path.join(_ROOT, "ALTRES ARXIUS", "06_Presentacio_NeuroSpine6", "index.html")
        win._presentation = Presentation(win, deck, simulation=simulacio)
        QtCore.QTimer.singleShot(
            800, win._presentation.start
        )  # Esperem 0.8 segons abans de començar la presentació, per donar temps a que es carregui la finestra.

    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
