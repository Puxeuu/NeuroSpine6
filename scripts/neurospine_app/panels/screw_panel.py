# Panell dels cargols de la pantalla del robot. Mostra la llista de cargols registrats
# (nom, diàmetre i longitud), els botons Vector (dibuixa l'eix del cargol) i Approach
# (porta el robot a 1 cm de l'entrada, alineat), i un lliscador d'avanç que només es veu
# als modes IK6 i IK5 quan hi ha un cargol seleccionat: marca la profunditat al llarg de
# l'eix, de 0 a 60 mm en passos de 0,2 mm. El panell només emet senyals; qui actua és la
# pantalla del robot (workspaces/robot.py).

from qtpy import QtWidgets, QtCore

from ..theme import (
    C_PANEL,
    C_BORDER,
    C_TEXT,
    C_TEXT_DIM,
    C_TEXT_MUTED,
    C_ACCENT,
    C_ON_ACCENT,
    SIZE_SM,
)

# Recorregut màxim del lliscador i pas, i quants passos hi ha per mil·límetre.
TRAJECTORY_MAX_MM = 60
TRAJECTORY_STEP_MM = 0.2
_STEPS_PER_MM = round(1.0 / TRAJECTORY_STEP_MM)


# Els quatre senyals són: mostrar vector, anar a l'approach, canviar de cargol
# seleccionat, i canviar la profunditat. Al constructor es munten la llista, els botons
# i el lliscador.
class ScrewPanel(QtWidgets.QFrame):
    showVectorRequested = QtCore.Signal(int)
    goApproachRequested = QtCore.Signal(int)
    selectionChanged = QtCore.Signal(int)
    trajectoryDepthChanged = QtCore.Signal(int, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setObjectName("ScrewPanel")
        self.setStyleSheet(f"""
            QFrame#ScrewPanel {{
                background-color: {C_PANEL};
                border: 1px solid {C_BORDER};
                border-radius: 12px;
            }}
            QLabel {{ background: transparent; border: none; }}
        """)

        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(8)

        title = QtWidgets.QLabel("Cargols")
        title.setStyleSheet(f"color: {C_TEXT}; font-size: {SIZE_SM + 1}px; font-weight: 600;")
        v.addWidget(title)

        self.list_widget = QtWidgets.QListWidget()
        self.list_widget.itemSelectionChanged.connect(self._on_selection)
        v.addWidget(self.list_widget, 1)

        btn_row = QtWidgets.QVBoxLayout()
        btn_row.setSpacing(6)

        self.btn_show = QtWidgets.QPushButton("Vector")
        self.btn_show.clicked.connect(self._on_show)
        btn_row.addWidget(self.btn_show)

        self.btn_go = QtWidgets.QPushButton("Approach")
        self.btn_go.setStyleSheet(f"""
            QPushButton {{
                background-color: {C_ACCENT}; color: {C_ON_ACCENT};
                font-weight: 600; border: none; border-radius: 6px; padding: 8px;
            }}
            QPushButton:hover {{ background-color: #ffffff; }}
            QPushButton:disabled {{ background-color: #3a3a3c; color: {C_TEXT_MUTED}; }}
        """)
        self.btn_go.clicked.connect(self._on_go)
        btn_row.addWidget(self.btn_go)

        v.addLayout(btn_row)

        self.depth_label = QtWidgets.QLabel("Avanç 0.0 mm")
        self.depth_label.setStyleSheet(f"color: {C_TEXT_DIM}; font-size: {SIZE_SM}px;")

        self.depth_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.depth_slider.setMinimum(0)
        self.depth_slider.setMaximum(TRAJECTORY_MAX_MM * _STEPS_PER_MM)
        self.depth_slider.setValue(0)
        self.depth_slider.setSingleStep(1)
        self.depth_slider.setPageStep(_STEPS_PER_MM)
        self.depth_slider.setTickInterval(10 * _STEPS_PER_MM)
        self.depth_slider.setTickPosition(QtWidgets.QSlider.TicksBelow)
        self.depth_slider.valueChanged.connect(self._on_depth_changed)

        v.addWidget(self.depth_label)
        v.addWidget(self.depth_slider)

        self.depth_label.hide()
        self.depth_slider.hide()
        self._trajectory_visible_wanted = False

        self._screws = []
        self._update_buttons()

    # Omple la llista amb els cargols (en el format que prepara la pantalla del robot,
    # en metres) i els mostra com 'nom Ødiàmetre x longitud mm'.
    def set_screws(self, screws):
        self._screws = list(screws) if screws else []
        self.list_widget.clear()
        for cg in self._screws:
            L_mm = cg["length_m"] * 1000.0
            D_mm = cg["diam_m"] * 1000.0
            text = f"{cg['name']}   Ø{D_mm:.1f} × {L_mm:.0f} mm"
            item = QtWidgets.QListWidgetItem(text)
            self.list_widget.addItem(item)
        self._update_buttons()

    # En canviar de cargol, es posa el lliscador a zero i s'avisa.
    def _on_selection(self):
        idx = self.list_widget.currentRow()
        self._reset_depth_slider()
        self.selectionChanged.emit(idx)
        self._update_buttons()
        self._apply_trajectory_visibility()

    # Botó Vector.
    def _on_show(self):
        idx = self.list_widget.currentRow()
        if idx >= 0:
            self.showVectorRequested.emit(idx)

    # Botó Approach: també es posa el lliscador a zero perquè l'approach és el punt zero
    # de l'avanç.
    def _on_go(self):
        idx = self.list_widget.currentRow()
        if idx >= 0:
            self._reset_depth_slider()
            self.goApproachRequested.emit(idx)

    # Quan es mou el lliscador, es converteix en mm i s'avisa amb el cargol i la
    # profunditat.
    def _on_depth_changed(self, value):
        mm = value / _STEPS_PER_MM
        self.depth_label.setText(f"Avanç {mm:.1f} mm")
        idx = self.list_widget.currentRow()
        if idx >= 0:
            self.trajectoryDepthChanged.emit(idx, float(mm))

    # Posa el lliscador a zero sense emetre senyals.
    def _reset_depth_slider(self):
        self.depth_slider.blockSignals(True)
        self.depth_slider.setValue(0)
        self.depth_slider.blockSignals(False)
        self.depth_label.setText("Avanç 0.0 mm")

    # Mostra o amaga el lliscador (segons el mode).
    def set_trajectory_slider_visible(self, visible: bool):
        self._trajectory_visible_wanted = bool(visible)
        self._apply_trajectory_visibility()

    # Mou el lliscador a la profunditat real (la pantalla del robot ho fa 10 cops per
    # segon) sense emetre senyals, i només si l'usuari no l'està arrossegant.
    def set_depth_mm(self, mm):
        if self.depth_slider.isSliderDown():
            return
        value = int(round(max(0.0, mm) * _STEPS_PER_MM))
        value = min(value, self.depth_slider.maximum())
        if value != self.depth_slider.value():
            self.depth_slider.blockSignals(True)
            self.depth_slider.setValue(value)
            self.depth_slider.blockSignals(False)
        self.depth_label.setText(f"Avanç {value / _STEPS_PER_MM:.1f} mm")

    # Fixa la profunditat màxima, que és la longitud del cargol.
    def set_depth_max(self, mm):
        value = int(round(mm * _STEPS_PER_MM))
        if value != self.depth_slider.maximum():
            self.depth_slider.blockSignals(True)
            self.depth_slider.setMaximum(value)
            self.depth_slider.blockSignals(False)

    # Activa o desactiva el lliscador (per exemple, amb el mando el lliscador queda
    # bloquejat).
    def set_depth_enabled(self, enabled):
        if self.depth_slider.isEnabled() != enabled:
            self.depth_slider.setEnabled(enabled)

    # El lliscador només es veu si el mode ho demana i hi ha un cargol seleccionat.
    def _apply_trajectory_visibility(self):
        has_sel = self.list_widget.currentRow() >= 0
        show = self._trajectory_visible_wanted and has_sel
        self.depth_label.setVisible(show)
        self.depth_slider.setVisible(show)

    # Els botons Vector i Approach només estan actius si hi ha un cargol seleccionat.
    def _update_buttons(self):
        has_sel = self.list_widget.currentRow() >= 0
        self.btn_show.setEnabled(has_sel)
        self.btn_go.setEnabled(has_sel)
