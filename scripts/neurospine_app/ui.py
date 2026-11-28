# Peces d'interfície que fan servir diverses pantalles.

from qtpy import QtWidgets, QtCore

from .theme import C_TEXT_DIM, C_WARN


# Pantalla d'error d'una secció: un avís, el nom de la secció i el tipus d'error amb el
# missatge. Es mostra en lloc de la secció si no s'ha pogut crear.
def error_widget(title, exc):
    w = QtWidgets.QWidget()
    v = QtWidgets.QVBoxLayout(w)
    v.setAlignment(QtCore.Qt.AlignCenter)
    v.setSpacing(16)
    for text, style, wrap in (
        ("⚠", f"color: {C_WARN}; font-size: 48px;", False),
        (title, "color: white; font-size: 15px; font-weight: 600;", False),
        (
            f"{type(exc).__name__}: {exc}",
            f"color: {C_TEXT_DIM}; font-size: 12px; padding: 20px;",
            True,
        ),
    ):
        lbl = QtWidgets.QLabel(text)
        lbl.setAlignment(QtCore.Qt.AlignCenter)
        lbl.setStyleSheet(style)
        lbl.setWordWrap(wrap)
        v.addWidget(lbl)
    return w
