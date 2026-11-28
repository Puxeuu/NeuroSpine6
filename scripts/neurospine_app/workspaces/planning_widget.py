# Pantalla de Planificació. Mostra el TAC del pacient en tres talls (axial, sagital i
# coronal), un visor 3D, i la llista de cargols. Es dibuixa un cargol amb dos clics
# sobre el tall axial (entrada i punta) i s'hi poden fer servir diàmetres estàndard. A
# cada tall es veu el tall exacte del cargol, es pot veure la densitat de l'os (HU) i un
# mapa d'os, inclinar els talls, comparar amb el pla optimitzat de la barra cervical i
# veure els límits de l'os. Els cargols es desen sols a cargols.json en coordenades del
# TAC (índexs de vòxel); cada cargol porta dos plans: 'ref' (el del cirurgià) i, als
# cervicals, 'opt' (l'optimitzat de src/planning/rod_alignment.py). El fitxer té cinc
# classes: CTViewport (un tall), DensityProfile (el gràfic de densitat), RodProfile (els
# gràfics de la barra), ObliqueVolume (el TAC girat) i PlanningWidget (la pantalla). El
# TAC és un volum ordenat [z][y][x] amb la mida del vòxel (spacing) i l'origen (origin);
# passar d'índexs a mil·límetres és origen + índex per mida de vòxel, i això es fa en
# moltes funcions petites.

import os
import numpy as np
from scipy.ndimage import map_coordinates

from qtpy import QtWidgets, QtCore, QtGui
from qtpy.QtGui import QColor
from qtpy.QtCore import Qt

from ..cargols_store import load_cargols, save_cargols, ordena_cargols
from src.math.transforms import axis_angle_to_R
from src.planning.screw_geometry import screw_section, screw_mesh
from ..preferences import load_preferences

import SimpleITK as sitk
import pyvista as pv
from pyvistaqt import QtInteractor
import pyqtgraph as pg

import vtk

from ..theme import (
    C_BG_WINDOW,
    C_BORDER,
    C_BORDER_STRONG,
    C_TEXT,
    C_TEXT_DIM,
    C_TEXT_MUTED,
    CARGOL_COLORS,
    SIZE_XS,
    SIZE_LG,
    FONT_MONO,
)

vtk.vtkObject.GlobalWarningDisplayOff()
os.environ["VTK_SILENCE_GET_WINDOW_INFO_ERRORS"] = "1"

pg.setConfigOption("background", C_BG_WINDOW)
pg.setConfigOption("foreground", C_TEXT_DIM)
pg.setConfigOption("useOpenGL", False)
pg.setConfigOption("imageAxisOrder", "row-major")


# Camins dels fitxers del pacient: el TAC (escoliosis.nrrd), la medul·la
# (medula_rectificada.stl) i els cargols (cargols.json), dins de data/pacients/<id>.
PACIENT_ID = str(load_preferences().get("pacient_id", "839201"))
_HERE = os.path.dirname(os.path.abspath(__file__))
_APP_DIR = os.path.dirname(_HERE)
_SCRIPTS = os.path.dirname(_APP_DIR)
_ROOT = os.path.dirname(_SCRIPTS)
_PACIENT_DIR = os.path.join(_ROOT, "data", "pacients", PACIENT_ID)

TAC_PATH = os.path.join(_PACIENT_DIR, "escoliosis.nrrd")
MEDULA_PATH = os.path.join(_PACIENT_DIR, "medula_rectificada.stl")
CARGOLS_PATH = os.path.join(_PACIENT_DIR, "cargols.json")

# Diàmetres de cargol que es poden triar (mm).
DIAMETRES_STD = [3.0, 3.5, 4.0, 4.5, 5.5, 6.5, 7.5]
# Dades que es copien d'un pla a l'altre (entrada, punta, capa i diàmetre).
SNAP_KEYS = ("p0", "p1", "z", "z_p0", "z_p1", "diam")


# Vector unitari que va del punt a al punt b.
def _unit(a, b):
    d = np.asarray(b, float) - np.asarray(a, float)
    return d / np.linalg.norm(d)


# Títol d'una secció dels panells laterals; tots menys el primer porten un marge a dalt.
def _title(text, first=False):
    t = QtWidgets.QLabel(text)
    t.setObjectName("SectionTitle")
    if not first:
        t.setStyleSheet("margin-top: 8px;")
    return t


# Botó de text, opcionalment marcable, marcat o desactivat.
def _btn(text, checkable=False, checked=False, enabled=True):
    b = QtWidgets.QPushButton(text)
    b.setCheckable(checkable)
    b.setChecked(checked)
    b.setEnabled(enabled)
    return b


# Fila de botons exclusius (només n'hi ha un de marcat). El grup viu mentre visqui el pare.
def _segment(parent, *buttons):
    row = QtWidgets.QHBoxLayout()
    group = QtWidgets.QButtonGroup(parent)
    for b in buttons:
        group.addButton(b)
        row.addWidget(b)
    return row


# Estil dels quadres de número (Axial, Sagital, Coronal): botons blancs amb la fletxa
# negra.
def _spin_style():
    import tempfile

    d = tempfile.gettempdir()
    paths = {}
    for name, up in (("up", True), ("down", False)):
        pm = QtGui.QPixmap(48, 48)
        pm.fill(Qt.transparent)
        qp = QtGui.QPainter(pm)
        qp.setRenderHint(QtGui.QPainter.Antialiasing)
        qp.setBrush(QColor("#1c1c1e"))
        qp.setPen(Qt.NoPen)
        pts = [(8, 32), (40, 32), (24, 12)] if up else [(8, 16), (40, 16), (24, 36)]
        qp.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(x, y) for x, y in pts]))
        qp.end()
        f = os.path.join(d, f"neurospine_spin_{name}.png")
        pm.save(f)
        paths[name] = f.replace("\\", "/")
    return (
        "QSpinBox { background-color: #2c2c2e; color: #f5f5f7; border: 1px solid #48484a; border-radius: 6px; "
        "padding: 5px 40px 5px 8px; }"
        "QSpinBox::up-button { subcontrol-origin: border; subcontrol-position: top right; width: 34px; "
        "background-color: #f2f2f5; border-top-right-radius: 6px; border-left: 1px solid #c7c7cc; "
        "border-bottom: 1px solid #c7c7cc; }"
        "QSpinBox::down-button { subcontrol-origin: border; subcontrol-position: bottom right; width: 34px; "
        "background-color: #f2f2f5; border-bottom-right-radius: 6px; border-left: 1px solid #c7c7cc; }"
        "QSpinBox::up-button:hover, QSpinBox::down-button:hover { background-color: #ffffff; }"
        "QSpinBox::up-button:pressed, QSpinBox::down-button:pressed { background-color: #c7c7cc; }"
        f"QSpinBox::up-arrow {{ image: url({paths['up']}); width: 18px; height: 18px; }}"
        f"QSpinBox::down-arrow {{ image: url({paths['down']}); width: 18px; height: 18px; }}"
    )


# Noms especials que es mostren per a alguns nivells (C2 es mostra com a 'C2 àxis').
NIVELLS = {"C2": "C2 àxis"}


# Paleta de grisos amb què es pinta el TAC: negre per a poca densitat i blanc per a
# molta.
def make_bone_lut():
    n = 256
    lut = np.zeros((n, 4), dtype=np.uint8)
    for i in range(n):
        v = i / (n - 1)
        r = int(255 * v)
        g = int(255 * v)
        b = int(255 * min(1.0, v * 1.05))
        lut[i] = (r, g, b, 255)
    return lut


BONE_LUT = make_bone_lut()


# Una de les tres finestres de tall. Només dibuixa i avisa dels clics; no decideix res.
class CTViewport(pg.GraphicsLayoutWidget):
    wheelScrolled = QtCore.Signal(int)
    clickedInView = QtCore.Signal(float, float, int)
    mouseMovedInView = QtCore.Signal(float, float)

    # Prepara la finestra negra amb la imatge del TAC i les capes que s'hi poden posar
    # al damunt (mapa d'os, límits), les línies de creuament i la línia vermella de la
    # medul·la.
    def __init__(self, name, invert_y=False, parent=None):
        super().__init__(parent)
        self.name = name

        self.setBackground("#000000")
        self.vb = self.addViewBox(row=0, col=0, lockAspect=True, invertY=invert_y)
        self.vb.setMenuEnabled(False)
        self.vb.setMouseEnabled(x=True, y=True)

        self.image_item = pg.ImageItem()
        self.image_item.setLookupTable(BONE_LUT)
        self.image_item.setLevels([0, 1500])
        self.vb.addItem(self.image_item)

        self.density_item = pg.ImageItem()
        self.density_item.setZValue(5)
        self.density_item.setVisible(False)
        self.vb.addItem(self.density_item)

        self.limits_item = pg.ImageItem()
        self.limits_item.setZValue(4)
        self.limits_item.setVisible(False)
        self.vb.addItem(self.limits_item)

        pen = pg.mkPen(color=(200, 200, 205, 180), width=1, style=Qt.DashLine)
        self.hline = pg.InfiniteLine(angle=0, pen=pen, movable=False)
        self.vline = pg.InfiniteLine(angle=90, pen=pen, movable=False)
        self.vb.addItem(self.hline)
        self.vb.addItem(self.vline)

        self.medula_curve = pg.PlotCurveItem(
            pen=pg.mkPen(color=(240, 100, 100, 220), width=1.8), connect="pairs"
        )
        self.vb.addItem(self.medula_curve)

        self.screw_items = {}

        self.preview_p0 = pg.ScatterPlotItem(
            pen=pg.mkPen(color=(255, 255, 255), width=2),
            brush=pg.mkBrush(color=(255, 255, 255, 200)),
            size=12,
            symbol="o",
        )
        self.preview_line = pg.PlotDataItem(
            pen=pg.mkPen(color=(255, 255, 255, 220), width=2, style=Qt.DashLine)
        )
        self.vb.addItem(self.preview_p0)
        self.vb.addItem(self.preview_line)

        self.scene().sigMouseClicked.connect(self._on_scene_click)
        self.scene().sigMouseMoved.connect(self._on_scene_moved)

    # Posa un puntet blanc on s'ha fet el primer clic en crear un cargol.
    def show_preview_p0(self, x, y):
        self.preview_p0.setData(x=[x], y=[y])

    # Dibuixa una línia discontínua del primer clic fins al ratolí.
    def show_preview_line(self, x0, y0, x1, y1):
        self.preview_line.setData(x=[x0, x1], y=[y0, y1])

    # Esborra el puntet i la línia.
    def clear_preview(self):
        self.preview_p0.clear()
        self.preview_line.clear()

    # Canvia la imatge del tall.
    def set_image(self, arr_2d):
        self.image_item.setImage(arr_2d, autoLevels=False)

    # Posa la capa del Mapa d'os (blanc i vermell) damunt del tall.
    def set_density(self, rgba_2d):
        if rgba_2d is None:
            self.density_item.setVisible(False)
        else:
            self.density_item.setImage(rgba_2d, autoLevels=False)
            self.density_item.setVisible(True)

    # Treu la capa del Mapa d'os.
    def clear_density(self):
        self.density_item.setVisible(False)

    # Posa la capa de Veure límits.
    def set_limits(self, rgba_2d):
        if rgba_2d is None:
            self.limits_item.setVisible(False)
        else:
            self.limits_item.setImage(rgba_2d, autoLevels=False)
            self.limits_item.setVisible(True)

    # Treu la capa de límits.
    def clear_limits(self):
        self.limits_item.setVisible(False)

    # Mou les dues línies de creuament.
    def set_crosshair(self, x, y):
        self.vline.setValue(x)
        self.hline.setValue(y)

    # Dibuixa la línia vermella de la medul·la.
    def set_medula(self, xs, ys):
        if xs is None or len(xs) == 0:
            self.medula_curve.setData(x=[], y=[])
        else:
            self.medula_curve.setData(x=xs, y=ys)

    # L'esborra.
    def clear_medula(self):
        self.medula_curve.setData(x=[], y=[])

    # Esborra del tall tot el que pertany a un cargol.
    def _clear_screw_items(self, idx):
        if idx not in self.screw_items:
            return
        for it in self.screw_items[idx]["items"]:
            try:
                self.vb.removeItem(it)
            except Exception:
                pass
        del self.screw_items[idx]

    # Dibuixa el tall d'un cargol: contorn, nucli, rosca, i marques d'entrada (cercle) i
    # de punta (triangle).
    def set_screw_section(self, idx, outer, core, threads, markers, color, selected=False):
        self._clear_screw_items(idx)
        items = []

        border_col = QColor("white") if selected else QColor(color).darker(180)
        border_pen = QtGui.QPen(border_col, 1.2 if selected else 0.9)
        border_pen.setCosmetic(True)
        fill = QColor(color)
        fill.setAlpha(200 if selected else 140)
        core_fill = QColor(color).darker(150)
        core_fill.setAlpha(230 if selected else 170)
        no_pen = QtGui.QPen(QColor(0, 0, 0, 0), 0)

        for polys, brush, pen in ((outer, fill, border_pen), (core, core_fill, no_pen)):
            for P in polys:
                poly = QtGui.QPolygonF([QtCore.QPointF(float(x), float(y)) for x, y in P])
                it = QtWidgets.QGraphicsPolygonItem(poly)
                it.setBrush(QtGui.QBrush(brush))
                it.setPen(pen)
                it.setZValue(10)
                self.vb.addItem(it)
                items.append(it)

        if threads:
            thread_col = QColor(color).darker(190)
            thread_col.setAlpha(200)
            thread_pen = QtGui.QPen(thread_col, 0.7)
            thread_pen.setCosmetic(True)
            xs = [float(v) for seg in threads for v in (seg[0][0], seg[1][0])]
            ys = [float(v) for seg in threads for v in (seg[0][1], seg[1][1])]
            it = pg.PlotCurveItem(x=xs, y=ys, pen=thread_pen, connect="pairs")
            it.setZValue(11)
            self.vb.addItem(it)
            items.append(it)

        if markers:
            it = pg.ScatterPlotItem(
                x=[m[0] for m in markers],
                y=[m[1] for m in markers],
                symbol=[m[2] for m in markers],
                size=[11 if m[2] == "o" else 9 for m in markers],
                pen=pg.mkPen(QColor("white") if selected else QColor(color).darker(180), width=1.5),
                brush=pg.mkBrush(color),
            )
            it.setZValue(12)
            self.vb.addItem(it)
            items.append(it)

        self.screw_items[idx] = {"items": items, "kind": "section"}

    # Esborra un cargol d'aquest tall.
    def remove_screw(self, idx):
        self._clear_screw_items(idx)

    # Esborra tots els cargols d'aquest tall.
    def clear_screws(self):
        for idx in list(self.screw_items.keys()):
            self._clear_screw_items(idx)

    # Roda = canvia de tall. Ctrl + roda = zoom.
    def wheelEvent(self, event):
        mods = event.modifiers() if hasattr(event, "modifiers") else Qt.NoModifier
        if mods & Qt.ControlModifier:
            super().wheelEvent(event)
        else:
            delta = 1 if event.angleDelta().y() > 0 else -1
            self.wheelScrolled.emit(delta)
            event.accept()

    # Passa un clic de pantalla a coordenades d'imatge i avisa el planificador.
    def _on_scene_click(self, ev):
        if not self.vb.sceneBoundingRect().contains(ev.scenePos()):
            return
        view_pos = self.vb.mapSceneToView(ev.scenePos())
        button = 1 if ev.button() == Qt.LeftButton else 2 if ev.button() == Qt.RightButton else 3
        self.clickedInView.emit(view_pos.x(), view_pos.y(), button)

    # El mateix, amb el moviment del ratolí.
    def _on_scene_moved(self, scene_pos):
        if not self.vb.sceneBoundingRect().contains(scene_pos):
            return
        view_pos = self.vb.mapSceneToView(scene_pos)
        self.mouseMovedInView.emit(view_pos.x(), view_pos.y())


# El gràfic petit de densitat del panell de la dreta.
class DensityProfile(QtWidgets.QWidget):
    HU_TOP = 600.0

    # Prepara el quadre de 118 px d'alçada.
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedHeight(118)
        self.res = None

    # Guarda les dades que s'han de dibuixar.
    def set_result(self, res):
        self.res = res
        self.update()

    # Dibuixa la corba de HU de l'entrada a la punta, amb dues línies discontínues a 110
    # i 160 HU, que són els límits de la bibliografia: sota 110 és os probablement
    # osteoporòtic.
    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(self.rect(), QtGui.QColor("#0e0e10"))
        f = QtGui.QFont(self.font())
        f.setPixelSize(SIZE_XS - 1)
        p.setFont(f)
        r = QtCore.QRectF(30, 8, w - 38, h - 26)
        if self.res is None:
            p.setPen(QtGui.QColor(C_TEXT_MUTED))
            p.drawText(self.rect(), Qt.AlignCenter, "—")
            p.end()
            return
        from src.planning.screw_analysis import HU_LOW, HU_OK

        t, hu = self.res["profile"]
        L = max(self.res["length_mm"], 1.0)
        X = lambda mm: r.left() + mm / L * r.width()
        Y = lambda v: r.bottom() - min(max(v, 0.0), self.HU_TOP) / self.HU_TOP * r.height()

        for thr, dy in ((HU_LOW, 6), (HU_OK, -6)):
            p.setPen(QtGui.QPen(QtGui.QColor(C_TEXT_MUTED), 1, Qt.DashLine))
            p.drawLine(QtCore.QPointF(r.left(), Y(thr)), QtCore.QPointF(r.right(), Y(thr)))
            p.setPen(QtGui.QColor(C_TEXT_MUTED))
            p.drawText(
                QtCore.QRectF(0, Y(thr) + dy - 7, 27, 14),
                Qt.AlignRight | Qt.AlignVCenter,
                f"{thr:.0f}",
            )
        p.drawText(
            QtCore.QRectF(0, r.top() - 1, 27, 14),
            Qt.AlignRight | Qt.AlignVCenter,
            f"{self.HU_TOP:.0f}",
        )
        p.setPen(QtGui.QPen(QtGui.QColor(C_BORDER_STRONG), 1))
        p.drawLine(r.bottomLeft(), r.bottomRight())
        path = QtGui.QPainterPath()
        for i, (tt, vv) in enumerate(zip(t, hu)):
            pt = QtCore.QPointF(X(tt), Y(vv))
            path.moveTo(pt) if i == 0 else path.lineTo(pt)
        p.setPen(QtGui.QPen(QtGui.QColor(C_TEXT), 1.4))
        p.drawPath(path)
        p.setPen(QtGui.QColor(C_TEXT_MUTED))
        p.drawText(QtCore.QRectF(r.left(), r.bottom() + 2, 60, 14), Qt.AlignLeft, "entrada")
        p.drawText(
            QtCore.QRectF(r.right() - 80, r.bottom() + 2, 80, 14),
            Qt.AlignRight,
            f"punta · {L:.0f} mm",
        )
        p.drawText(QtCore.QRectF(r.left() + 4, r.top(), 60, 14), Qt.AlignLeft, "HU")
        p.end()


# Els quatre gràfics de la barra (vista posterior i lateral, costat D i E).
class RodProfile(QtWidgets.QWidget):
    clicked = QtCore.Signal()

    # Prepara el quadre i l'escala (la finestra gran la fa més gran).
    def __init__(self, parent=None, scale=1.0):
        super().__init__(parent)
        self.setMinimumHeight(440)
        self.data = None
        self.e = 1.0
        self.k = scale
        self.mode = "both"

    # Un clic al gràfic emet un avís (el planificador n'obre la versió gran).
    def mousePressEvent(self, ev):
        if self.data:
            self.clicked.emit()

    # Tria què es veu: només el pla del cirurgià, només l'optimitzat, o tots dos.
    def set_mode(self, mode):
        self.mode = mode
        self.update()

    # Rep les dades dels caps abans i després.
    def set_data(self, data):
        self.data = data
        self.setVisible(data is not None)
        self.update()

    # 0 = abans, 1 = després; serveix per animar la línia turquesa.
    def set_progress(self, e):
        self.e = e
        self.update()

    # Per a cada barra i cada vista, resta la recta entre el primer i l'últim cap i
    # dibuixa quant se n'aparta cada cap: línia gris (abans) i turquesa (després).
    def paintEvent(self, ev):
        if not self.data:
            return
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        W, H = self.width(), self.height()
        f = QtGui.QFont(self.font())
        f.setPixelSize(int((SIZE_XS - 1) * self.k))
        p.setFont(f)
        sides = [k for k in ("E", "D") if k in self.data]
        cw = W / len(sides)
        for k, side in enumerate(sides):
            d = self.data[side]
            p.setPen(QtGui.QPen(QColor(C_TEXT)))
            p.drawText(
                QtCore.QRectF(k * cw + 10, 0, cw - 16, 18),
                Qt.AlignLeft | Qt.AlignVCenter,
                f"Barra {side}",
            )
        rows = (("", "vista posterior"), ("lat_", "vista lateral"))

        # Resta a cada cap la recta que va del primer al darrer: el que queda és quant
        # s'aparta de la línia recta.
        def detrend(P):
            z0, z1 = P[0, 1], P[-1, 1]
            t = (P[:, 1] - z0) / (z1 - z0) if abs(z1 - z0) > 1e-6 else np.zeros(len(P))
            return P[:, 0] - (P[0, 0] + t * (P[-1, 0] - P[0, 0]))

        rh = (H - 22) / len(rows)
        for r, (pref, title) in enumerate(rows):
            top, bot = 22 + r * rh + 10, 22 + (r + 1) * rh - 24
            dev = {
                sd: (
                    detrend(self.data[sd][pref + "before"]),
                    detrend(self.data[sd][pref + "after"]),
                )
                for sd in sides
            }
            half = max(3.0, max(np.abs(np.r_[b_, a_]).max() for b_, a_ in dev.values()) * 1.15)
            for k, side in enumerate(sides):
                d = self.data[side]
                x0, x1 = k * cw + 10, (k + 1) * cw - 6
                cx = (x0 + x1) / 2
                db, da = dev[side]
                dc = db + (da - db) * self.e
                n = len(db)
                sx = lambda v: cx + v / half * (x1 - x0) / 2
                sy = lambda i: top + i / max(n - 1, 1) * (bot - top)
                p.fillRect(
                    QtCore.QRectF(x0, top - 6, x1 - x0, bot - top + 12), QColor(255, 255, 255, 8)
                )
                p.setPen(QtGui.QPen(QColor(255, 255, 255, 110), 1, Qt.DashLine))
                p.drawLine(QtCore.QPointF(cx, top - 6), QtCore.QPointF(cx, bot + 6))
                lines = []
                if self.mode in ("both", "before"):
                    lines.append((db, QColor(150, 150, 155), 2.0 * self.k))
                if self.mode in ("both", "after"):
                    lines.append((dc, QColor(CARGOL_COLORS[0]), 3.0 * self.k))
                for vals, col, w_ in lines:
                    path = QtGui.QPainterPath(QtCore.QPointF(sx(vals[0]), sy(0)))
                    for i in range(1, n):
                        path.lineTo(QtCore.QPointF(sx(vals[i]), sy(i)))
                    p.setBrush(Qt.NoBrush)
                    p.setPen(QtGui.QPen(col, w_))
                    p.drawPath(path)
                    p.setPen(Qt.NoPen)
                    p.setBrush(col)
                    for i in range(n):
                        p.drawEllipse(
                            QtCore.QPointF(sx(vals[i]), sy(i)), 3.5 * self.k, 3.5 * self.k
                        )
                p.setPen(QtGui.QPen(QColor(C_TEXT_MUTED)))
                vb, va = d["pos" if pref == "" else "lat"]
                vc = vb + (va - vb) * self.e
                p.drawText(
                    QtCore.QRectF(x0, bot + 6, x1 - x0, 16 * self.k),
                    Qt.AlignLeft,
                    f"{title[6:]}  {vb:.1f} → {vc:.1f} mm".replace(".", ","),
                )
                p.setPen(QtGui.QPen(QColor(C_TEXT_DIM), 1.5))
                L1 = (x1 - x0) / 2 / half
                p.drawLine(
                    QtCore.QPointF(x1 - L1 - 4, top + 12 * self.k),
                    QtCore.QPointF(x1 - 4, top + 12 * self.k),
                )
                p.drawText(
                    QtCore.QRectF(
                        x1 - L1 - 44 * self.k, top + 4 * self.k, 36 * self.k, 16 * self.k
                    ),
                    Qt.AlignRight,
                    "1 mm",
                )
        p.end()


# El TAC girat: el volum original vist amb una graella inclinada. No es copia res: cada
# tall es calcula en el moment.
class ObliqueVolume:

    # Guarda el TAC, el gir, el centre i la mida de la graella girada.
    def __init__(
        self, vol, spacing, origin, R, pivot, gorg, step, shape, threshold=None, flip=False
    ):
        self.vol, self.sp, self.org = vol, np.asarray(spacing, float), np.asarray(origin, float)
        self.R, self.c, self.gorg, self.st = (
            np.asarray(R, float),
            np.asarray(pivot, float),
            np.asarray(gorg, float),
            step,
        )
        self.shape = tuple(shape)
        self.threshold, self.flip = threshold, flip

    # Per a cada píxel de la rodanxa girada calcula on cau al TAC original i n'agafa el
    # valor (interpolant).
    def _sample(self, ix, iy, iz):
        loc = self.gorg + np.stack([ix, iy, iz], -1) * self.st
        w = self.c + loc @ self.R.T
        q = (w - self.org) / self.sp
        out = map_coordinates(
            self.vol,
            [q[..., 2], q[..., 1], q[..., 0]],
            order=1,
            cval=-1024.0,
            mode="constant",
            prefilter=False,
        ).astype(np.int16)
        if self.threshold is not None:
            out[out < self.threshold] = 0
        return out

    # Fa que una rodanxa es pugui demanar com si fos una taula: vol[capa], vol[:, :,
    # columna]...
    def __getitem__(self, key):
        Z, Y, X = self.shape
        if isinstance(key, (int, np.integer)):
            k = Z - 1 - key if self.flip else key
            yy, xx = np.mgrid[0:Y, 0:X]
            return self._sample(xx, yy, np.full_like(xx, k))
        a, b, c = key
        zs = np.arange(Z)[::-1] if self.flip else np.arange(Z)
        if isinstance(c, (int, np.integer)):
            zz, yy = np.meshgrid(zs, np.arange(Y), indexing="ij")
            return self._sample(np.full_like(zz, c), yy, zz)
        zz, xx = np.meshgrid(zs, np.arange(X), indexing="ij")
        return self._sample(xx, np.full_like(zz, b), zz)


# La pantalla sencera. Les funcions estan agrupades per tema.
class PlanningWidget(QtWidgets.QWidget):
    cargolsChanged = QtCore.Signal(list)

    # Ho prepara tot en ordre: llegeix el TAC i la medul·la, crea la pantalla, carrega
    # els cargols de disc i dibuixa els tres talls.
    def __init__(self, parent=None):
        super().__init__(parent)

        self.cargols = []
        self.current = None
        self.creating = False
        self.selected_idx = None
        self.edit_point = "p0"
        self.show_medula = False
        self.show_porosity = False
        self.show_limits = False
        self.limits_3d = True
        self._limits_actor = None
        self.view_set = "ref"
        self.is_3d_loaded = False
        self.current_diam = 5.5

        self._medula_cache = {"ax": {}, "sag": {}, "cor": {}}

        self._load_medical_data()
        self._set_ct_grid()
        self.iz, self.ix, self.iy = self.Z // 2, self.X // 2, self.Y // 2

        self._build_ui()
        self._load_cargols_from_disk()
        self.cargolsChanged.connect(lambda _c: self._save_cargols())
        self.cargolsChanged.connect(lambda _c: self._relabel())

        self._apply_aspect()
        self._redraw_all()

        self._medula_pending_axes = set()
        self._medula_timer = QtCore.QTimer(self)
        self._medula_timer.setSingleShot(True)
        self._medula_timer.timeout.connect(self._flush_medula_pending)

        self._nudge_timer = QtCore.QTimer(self)
        self._nudge_timer.setSingleShot(True)
        self._nudge_timer.timeout.connect(self._flush_nudge_pending)

    # Passa un extrem d'un cargol d'índexs del TAC a mil·límetres.
    def _cargol_mm(self, cg, which):
        x, y = cg[which]
        z = cg.get(f"z_{which}", cg.get("z", 0))
        return [
            float(self.origin[0] + x * self.spacing[0]),
            float(self.origin[1] + y * self.spacing[1]),
            float(self.origin[2] + z * self.spacing[2]),
        ]

    # Fa una còpia de la posició d'un cargol (entrada, punta, capa, diàmetre).
    def _snap(self, cg):
        out = {}
        for k in SNAP_KEYS:
            if k in cg:
                out[k] = [float(v) for v in cg[k]] if k in ("p0", "p1") else cg[k]
        return out

    # Posa una còpia guardada al cargol.
    def _apply_snap(self, cg, snap):
        for k in SNAP_KEYS:
            if k in snap:
                cg[k] = tuple(snap[k]) if k in ("p0", "p1") else snap[k]

    # Abans de canviar de pla, desa el que es veu dins del pla actual. Els cargols sense
    # pla optimitzat (toràcics i lumbars) sempre es desen al del cirurgià.
    def _commit_set(self):
        for cg in self.cargols:
            if self.view_set == "opt" and "opt" in cg:
                cg["opt"] = self._snap(cg)
            else:
                cg["ref"] = self._snap(cg)

    # Activa o desactiva Optimitzat i Veure comparació segons si hi ha pla optimitzat.
    def _sync_set_buttons(self):
        if not hasattr(self, "btn_set_ref"):
            return
        has_opt = any("opt" in cg for cg in self.cargols)
        self.btn_set_opt.setEnabled(has_opt)
        self.btn_cmp.setEnabled(has_opt)
        for b, on_ in (
            (self.btn_set_ref, self.view_set == "ref"),
            (self.btn_set_opt, self.view_set == "opt"),
        ):
            b.blockSignals(True)
            b.setChecked(on_)
            b.blockSignals(False)

    # Canvia entre Cirurgià i Optimitzat i redibuixa tot (talls, 3D, llista, límits).
    def _set_view_set(self, which):
        if which == "opt" and not any("opt" in cg for cg in self.cargols):
            which = "ref"
        if which == self.view_set:
            self._sync_set_buttons()
            return
        self._discard_rod()
        self._commit_set()
        self.view_set = which
        for cg in self.cargols:
            self._apply_snap(cg, cg.get(which) or cg["ref"])
        self._sync_set_buttons()
        for i in range(len(self.cargols)):
            self._update_3d_screw(i)
        if self.is_3d_loaded:
            self.plotter.update()
        self._relabel()
        self._refresh_screws_all_views()
        self._update_telemetry()
        self._analyze_selected()
        for name in ("ax", "sag", "cor"):
            self._update_limits(name)

    # Escriu cargols.json. La posició principal és sempre la del cirurgià; l'optimitzada
    # va a "opt".
    def _save_cargols(self):
        self._commit_set()
        out = []
        for cg in self.cargols:
            base = {**cg, **cg["ref"]}
            d = {
                k: base[k]
                for k in (
                    "p0",
                    "p1",
                    "z",
                    "z_p0",
                    "z_p1",
                    "color",
                    "diam",
                    "nivell",
                    "costat",
                    "barra",
                    "bloquejat",
                    "ref",
                    "opt",
                )
                if k in base
            }
            d["p0"] = [float(v) for v in base["p0"]]
            d["p1"] = [float(v) for v in base["p1"]]
            d["p0_mm"] = self._cargol_mm(base, "p0")
            d["p1_mm"] = self._cargol_mm(base, "p1")
            out.append(d)
        try:
            save_cargols(CARGOLS_PATH, PACIENT_ID, out)
        except Exception as e:
            print(f"[planning] error desant els cargols: {e}")

    # Llegeix cargols.json, els ordena (cervicals primer), crea "ref" si falta i comença
    # amb el pla del cirurgià.
    def _load_cargols_from_disk(self):
        loaded = load_cargols(CARGOLS_PATH)
        saved = ordena_cargols(loaded)
        reordered = [id(a) for a in saved] != [id(b) for b in loaded]
        for i, cg in enumerate(saved):
            cg["color"] = CARGOL_COLORS[i % len(CARGOL_COLORS)]
            if "ref" not in cg:
                cg["ref"] = self._snap(cg)
            self._apply_snap(cg, cg["ref"])
            self.cargols.append(cg)
            self._add_list_item(len(self.cargols) - 1, cg)
        if saved:
            print(f"[planning] {len(saved)} cargols recuperats de {CARGOLS_PATH}")
            self._relabel()
            self._sync_set_buttons()
            if reordered:
                self._save_cargols()

    # Llegeix el TAC (.nrrd) i la medul·la (.stl). Fa dues còpies del TAC: l'original i
    # una de només os (tot el que està sota 200 HU = 0).
    def _load_medical_data(self):
        img = sitk.ReadImage(TAC_PATH)
        self.vol_original = sitk.GetArrayFromImage(img)
        self.vol = np.copy(self.vol_original)
        self.vol[self.vol < 200] = 0
        self.vol_flipped = np.flip(self.vol, axis=0)

        self.vol_orig_flipped = np.flip(self.vol_original, axis=0)

        self.spacing = img.GetSpacing()
        self.origin = img.GetOrigin()
        self.Z, self.Y, self.X = self.vol.shape

        self.medula = pv.read(MEDULA_PATH).clean().triangulate()
        self.medula.rotate_z(180, inplace=True)

        try:
            reduced = self.medula.decimate(0.98)
            if reduced.n_points > 50:
                self._medula_fast = reduced
                print(
                    f"[medula] decimada per slices: "
                    f"{self.medula.n_points} → {reduced.n_points} punts"
                )
            else:
                self._medula_fast = self.medula
        except Exception as e:
            self._medula_fast = self.medula
            print(f"[medula] error decimant: {e}")

    # Posa la graella normal: el TAC dret, sense gir.
    def _set_ct_grid(self):
        self.vert_view = False
        self.gR = np.eye(3)
        self.gc = np.zeros(3)
        self.gsp = np.asarray(self.spacing, float)
        self.gorg = np.asarray(self.origin, float)
        self.gvol, self.gvol_f = self.vol, self.vol_flipped
        self.gvo, self.gvo_f = self.vol_original, self.vol_orig_flipped
        self.gZ, self.gY, self.gX = self.Z, self.Y, self.X
        self._gmed = self._medula_fast
        self._grid_changed()

    # Perquè les imatges no surtin aixafades: ajusta la proporció amb els mm reals de
    # cada eix.
    def _apply_aspect(self):
        if not hasattr(self, "view_ax"):
            return
        sp = self.gsp
        for view, (ax_x, ax_y) in (
            (self.view_ax, (0, 1)),
            (self.view_sag, (1, 2)),
            (self.view_cor, (0, 2)),
        ):
            view.vb.setAspectLocked(True, ratio=float(sp[ax_x] / sp[ax_y]))

    # Quan la graella canvia, buida les memòries i ajusta els límits dels quadres de
    # número.
    def _grid_changed(self):
        self._apply_aspect()
        self._medula_cache = {"ax": {}, "sag": {}, "cor": {}}
        self.__dict__.pop("_bone_map_cache", None)
        self._gmed_center = self._gmed.center
        if hasattr(self, "spin_iz"):
            for spin, n in (
                (self.spin_iz, self.gZ),
                (self.spin_ix, self.gX),
                (self.spin_iy, self.gY),
            ):
                spin.blockSignals(True)
                spin.setRange(1, n)
                spin.blockSignals(False)

    # De graella (índexs) a mil·límetres.
    def grid_to_world(self, idx):
        idx = np.asarray(idx, float)
        return self.gc + self.gR @ (self.gorg + idx * self.gsp)

    # De mil·límetres a graella.
    def world_to_grid(self, w):
        return (self.gR.T @ (np.asarray(w, float) - self.gc) - self.gorg) / self.gsp

    # De mil·límetres a índexs del TAC original.
    def world_to_ct(self, w):
        return (np.asarray(w, float) - np.asarray(self.origin)) / np.asarray(self.spacing)

    # Troba el centre de la medul·la a una alçada; serveix per saber a quin costat de la
    # columna és un cargol.
    def _canal_xy(self, zw, half=1.5):
        P = np.asarray(self.medula.points)
        sel = np.abs(P[:, 2] - zw) < half
        if sel.sum() < 20:
            sel = np.abs(P[:, 2] - zw) < 4 * half
        return P[sel, :2].mean(0) if sel.any() else None

    # Construeix la graella girada i els quatre ObliqueVolume: l'engranatge del botó
    # Inclinat.
    def _set_oblique(self, R, pivot, step=0.6):
        sp, org = np.asarray(self.spacing, float), np.asarray(self.origin, float)
        R = np.asarray(R, float)
        ext = org + (np.array([self.X, self.Y, self.Z]) - 1) * sp
        corners = np.array(
            [
                [x, y, z]
                for x in (org[0], ext[0])
                for y in (org[1], ext[1])
                for z in (org[2], ext[2])
            ]
        )
        loc = (corners - pivot) @ R
        lo, hi = loc.min(0), loc.max(0)
        dims = np.ceil((hi - lo) / step).astype(int) + 1
        self.gR, self.gc = R, np.asarray(pivot, float)
        self.gsp = np.full(3, step)
        self.gorg = lo
        self.gX, self.gY, self.gZ = int(dims[0]), int(dims[1]), int(dims[2])
        args = (self.vol_original, sp, org, R, self.gc, lo, step, (self.gZ, self.gY, self.gX))
        self.gvo = ObliqueVolume(*args)
        self.gvo_f = ObliqueVolume(*args, flip=True)
        self.gvol = ObliqueVolume(*args, threshold=200)
        self.gvol_f = ObliqueVolume(*args, threshold=200, flip=True)
        med = self._medula_fast.copy()
        med.points = (np.asarray(med.points) - self.gc) @ self.gR
        self._gmed = med
        self.vert_view = True
        self._grid_changed()

    # Botons TAC i Inclinat: passa d'una graella a l'altra conservant el punt.
    def set_vertebra_view(self, on):
        if not on and not self.vert_view:
            return
        here = self.grid_to_world([self.ix, self.iy, self.iz])
        old = self._view_anchor()
        if on:
            self._set_oblique(self.gR if self.vert_view else np.eye(3), here)
            g = np.round(self.world_to_grid(here)).astype(int)
            self.ix, self.iy, self.iz = int(g[0]), int(g[1]), int(g[2])
        else:
            self._set_ct_grid()
            k = np.clip(
                np.round(self.world_to_ct(here)).astype(int),
                0,
                [self.X - 1, self.Y - 1, self.Z - 1],
            )
            self.ix, self.iy, self.iz = int(k[0]), int(k[1]), int(k[2])
        self._sync_mode_buttons()
        self._redraw_all()
        self._keep_views(old)

    # Posa el botó TAC o Inclinat com a premut segons el cas.
    def _sync_mode_buttons(self):
        if hasattr(self, "btn_vert"):
            for b, on_ in ((self.btn_vert, self.vert_view), (self.btn_ct, not self.vert_view)):
                b.blockSignals(True)
                b.setChecked(on_)
                b.blockSignals(False)

    # Els botons − i + de Rot. axial/sagital/coronal: gira la graella 1° per clic.
    def _rotate_vertebra(self, axis, deg):
        a = np.radians(deg)
        c_, s_ = np.cos(a), np.sin(a)
        if axis == 0:
            M = np.array([[1, 0, 0], [0, c_, -s_], [0, s_, c_]])
        elif axis == 1:
            M = np.array([[c_, 0, s_], [0, 1, 0], [-s_, 0, c_]])
        else:
            M = np.array([[c_, -s_, 0], [s_, c_, 0], [0, 0, 1]])
        here = self.grid_to_world([self.ix, self.iy, self.iz])
        old = self._view_anchor()
        self._set_oblique(self.gR @ M, here)
        g = np.round(self.world_to_grid(here)).astype(int)
        self.ix, self.iy, self.iz = int(g[0]), int(g[1]), int(g[2])
        self._sync_mode_buttons()
        self._redraw_all()
        self._keep_views(old)

    # Diu quins eixos mostra cada vista.
    def _views_axes(self):
        return ((self.view_ax, (0, 1)), (self.view_sag, (1, 2)), (self.view_cor, (0, 2)))

    # On és el punt de creuament a cada vista.
    def _cross_px(self, ax_x, ax_y):
        idx = (self.ix, self.iy, self.iz)
        f = lambda a: idx[a] if a < 2 else self.gZ - 1 - idx[2]
        return f(ax_x), f(ax_y)

    # Recorda el zoom i la posició de les vistes.
    def _view_anchor(self):
        out = []
        for view, (ax_x, ax_y) in self._views_axes():
            (x0, x1), (y0, y1) = view.vb.viewRange()
            cx, cy = self._cross_px(ax_x, ax_y)
            out.append(
                (
                    (cx - x0) / (x1 - x0),
                    (cy - y0) / (y1 - y0),
                    (x1 - x0) * self.gsp[ax_x],
                    (y1 - y0) * self.gsp[ax_y],
                )
            )
        return out

    # Els recupera després d'un canvi de graella.
    def _keep_views(self, old):
        for (view, (ax_x, ax_y)), (fx, fy, wmm, hmm) in zip(self._views_axes(), old):
            cx, cy = self._cross_px(ax_x, ax_y)
            w, h = wmm / self.gsp[ax_x], hmm / self.gsp[ax_y]
            view.vb.setRange(
                xRange=(cx - fx * w, cx + (1 - fx) * w),
                yRange=(cy - fy * h, cy + (1 - fy) * h),
                padding=0,
            )

    # Mou les línies de creuament.
    def _update_crosshairs(self):
        self.view_ax.set_crosshair(self.ix, self.iy)
        self.view_sag.set_crosshair(self.iy, self.gZ - 1 - self.iz)
        self.view_cor.set_crosshair(self.ix, self.gZ - 1 - self.iz)

    # Redibuixa els tres talls, els cargols i els quadres de número.
    def _redraw_all(self):
        for n in ("ax", "sag", "cor"):
            self._update_view(n)
        self._refresh_screws_all_views()
        self._sync_spinboxes()

    # Eixos de cada tall (0 = X, 1 = Y, 2 = Z): el perpendicular al tall, l'horitzontal i el
    # vertical. Als talls sagital i coronal el vertical (Z) va de baix a dalt.
    SLICE_AXES = {"ax": (2, 0, 1), "sag": (0, 1, 2), "cor": (1, 0, 2)}

    # Talla el model 3D de la medul·la amb el pla del tall i en treu el contorn; ho
    # guarda perquè no s'hagi de repetir.
    def _compute_medula_slice(self, axis, idx):
        cache = self._medula_cache[axis]
        if idx in cache:
            return cache[idx]
        k, h, v = self.SLICE_AXES[axis]
        normal = [0, 0, 0]
        normal[k] = 1
        origin = list(self._gmed_center)
        origin[k] = self.gorg[k] + idx * self.gsp[k]
        try:
            sec = self._gmed.slice(normal=tuple(normal), origin=tuple(origin))
            result = self._segments_from_slice(sec, h, v)
        except Exception:
            result = None
        cache[idx] = result
        return result

    # Passa el contorn del tall a coordenades de la vista (h i v són els eixos horitzontal
    # i vertical).
    def _segments_from_slice(self, sec, h, v):
        if sec.n_points == 0 or sec.lines is None or len(sec.lines) == 0:
            return None
        pts = sec.points
        xs = (pts[:, h] - self.gorg[h]) / self.gsp[h]
        ys = (pts[:, v] - self.gorg[v]) / self.gsp[v]
        if v == 2:
            ys = self.gZ - 1 - ys
        dims = (self.gX, self.gY, self.gZ)
        return self._pairs_from_lines(sec.lines, xs, ys, dims[h], dims[v])

    # Converteix les línies del tall en parelles de punts que es poden dibuixar,
    # descartant els que cauen fora de la imatge.
    @staticmethod
    def _pairs_from_lines(lines, xs_all, ys_all, max_x, max_y):
        try:
            lines = np.asarray(lines, dtype=np.int64)
        except Exception:
            return None

        xs_out = []
        ys_out = []

        i = 0
        L = len(lines)
        while i < L:
            n = int(lines[i])
            i += 1
            if n < 2 or i + n > L:
                i += n
                continue
            idxs = lines[i : i + n]
            i += n

            for k in range(n - 1):
                a, b = int(idxs[k]), int(idxs[k + 1])
                ax, ay = xs_all[a], ys_all[a]
                bx, by = xs_all[b], ys_all[b]
                if 0 <= ax < max_x and 0 <= ay < max_y and 0 <= bx < max_x and 0 <= by < max_y:
                    xs_out.append(ax)
                    xs_out.append(bx)
                    ys_out.append(ay)
                    ys_out.append(by)

        if not xs_out:
            return None
        return (np.asarray(xs_out, dtype=np.float32), np.asarray(ys_out, dtype=np.float32))

    # Passats 150 ms sense canvis, calcula la medul·la dels talls pendents (perquè el
    # programa no vagi lent).
    def _flush_medula_pending(self):
        if not self.show_medula:
            self._medula_pending_axes.clear()
            return
        for axis in list(self._medula_pending_axes):
            view = self.views[axis]
            idx = {"ax": self.iz, "sag": self.ix, "cor": self.iy}[axis]
            result = self._compute_medula_slice(axis, idx)
            if result is None:
                view.clear_medula()
            else:
                view.set_medula(result[0], result[1])
        self._medula_pending_axes.clear()

    # Posa les tres columnes: botons a l'esquerra (amb barra de desplaçament), els
    # quatre quadres al mig, el panell dret.
    def _build_ui(self):
        main_layout = QtWidgets.QHBoxLayout(self)
        main_layout.setContentsMargins(12, 12, 12, 12)
        main_layout.setSpacing(12)

        left = self._build_left_panel()
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(left)
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(left.width() + 8)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.viewport().setAutoFillBackground(False)
        main_layout.addWidget(scroll)
        main_layout.addWidget(self._build_viewports(), 1)
        main_layout.addWidget(self._build_right_panel())

    # Crea tots els botons de l'esquerra, per seccions: Cargol (Nou cargol, diàmetre),
    # Vista (Model 3D, Medul·la, Raigs X, Mapa d'os), Orientació (TAC/Inclinat i
    # rotacions), Talls (tres números), Ajust (Entrada/Punta i fletxes) i Barra
    # (Cirurgià/Optimitzat, comparació, límits, bloquejar, alinear). Al final connecta
    # cada botó a la seva funció.
    def _build_left_panel(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("Panel")
        panel.setFixedWidth(260)
        v = QtWidgets.QVBoxLayout(panel)
        v.setContentsMargins(16, 16, 16, 16)
        v.setSpacing(12)
        v.setAlignment(Qt.AlignTop)

        v.addWidget(_title("Cargol", first=True))
        self.btn_new = _btn("Nou cargol", checkable=True)
        self._btn_new_style_idle = """
            QPushButton {
                background-color: #2c2c2e;
                color: white;
                border: 1px solid #3a3a3c;
                border-radius: 8px;
                padding: 10px 14px;
                font-weight: 500;
            }
            QPushButton:hover { background-color: #3a3a3c; }
        """
        self._btn_new_style_active = """
            QPushButton {
                background-color: #ffffff;
                color: #000000;
                border: 2px solid #ffffff;
                border-radius: 8px;
                padding: 9px 13px;
                font-weight: 600;
            }
        """
        self.btn_new.setStyleSheet(self._btn_new_style_idle)
        v.addWidget(self.btn_new)

        diam_row = QtWidgets.QHBoxLayout()
        diam_row.addWidget(QtWidgets.QLabel("Ø"))
        self.combo_diam = QtWidgets.QComboBox()
        for d in DIAMETRES_STD:
            self.combo_diam.addItem(f"{d} mm")
        self.combo_diam.setCurrentIndex(DIAMETRES_STD.index(5.5))
        diam_row.addWidget(self.combo_diam, 1)
        v.addLayout(diam_row)

        v.addWidget(_title("Vista"))
        self.btn_load_3d = _btn("Model 3D")
        self.btn_medula = _btn("Medul·la", checkable=True)
        self.btn_xray = _btn("Raigs X", checkable=True, enabled=False)
        self.btn_porosity = _btn("Mapa d'os", checkable=True)
        for b in (self.btn_load_3d, self.btn_medula, self.btn_xray, self.btn_porosity):
            v.addWidget(b)

        v.addWidget(_title("Orientació"))
        self.btn_ct = _btn("TAC", checkable=True, checked=True)
        self.btn_vert = _btn("Inclinat", checkable=True)
        v.addLayout(_segment(self, self.btn_ct, self.btn_vert))
        self._vert_rot_btns = []

        for label, axis in (("Rot. axial", 2), ("Rot. sagital", 0), ("Rot. coronal", 1)):
            row = QtWidgets.QHBoxLayout()
            lbl = QtWidgets.QLabel(label)
            lbl.setFixedWidth(90)
            row.addWidget(lbl)
            for sign, txt in ((-1, "−"), (1, "+")):
                b = QtWidgets.QPushButton(txt)
                b.setFixedHeight(28)
                b.setAutoRepeat(True)
                b.setAutoRepeatDelay(350)
                b.setAutoRepeatInterval(160)
                b.clicked.connect(
                    lambda _=False, a=axis, sg=sign: self._rotate_vertebra(a, 1.0 * sg)
                )
                row.addWidget(b, 1)
                self._vert_rot_btns.append(b)
            v.addLayout(row)
        self.btn_vert.clicked.connect(lambda: self.set_vertebra_view(True))
        self.btn_ct.clicked.connect(lambda: self.set_vertebra_view(False))

        v.addWidget(_title("Talls"))
        for label, attr, maxval, slot in (
            ("Axial", "spin_iz", self.Z, self._on_spin_iz),
            ("Sagital", "spin_ix", self.X, self._on_spin_ix),
            ("Coronal", "spin_iy", self.Y, self._on_spin_iy),
        ):
            row = QtWidgets.QHBoxLayout()
            lbl = QtWidgets.QLabel(label)
            lbl.setFixedWidth(90)
            row.addWidget(lbl)
            spin = QtWidgets.QSpinBox()
            spin.setRange(1, maxval)
            spin.setValue(1)
            spin.setSingleStep(1)
            spin.setKeyboardTracking(False)
            spin.setMinimumHeight(40)
            spin.setStyleSheet(_spin_style())
            row.addWidget(spin, 1)
            v.addLayout(row)
            setattr(self, attr, spin)
            spin.valueChanged.connect(slot)

        v.addWidget(_title("Ajust"))
        self.btn_p0 = _btn("Entrada", checkable=True, checked=True)
        self.btn_p1 = _btn("Punta", checkable=True)
        v.addLayout(_segment(self, self.btn_p0, self.btn_p1))
        self.btn_p0.clicked.connect(lambda: self._set_edit("p0"))
        self.btn_p1.clicked.connect(lambda: self._set_edit("p1"))

        dpad = QtWidgets.QGridLayout()
        dpad.setSpacing(4)
        for name, text, cell, delta in (
            ("up", "↑", (0, 1), (0, -1, 0)),
            ("lt", "←", (1, 0), (-1, 0, 0)),
            ("rt", "→", (1, 2), (1, 0, 0)),
            ("dn", "↓", (2, 1), (0, 1, 0)),
            ("z_up", "+Z", (0, 3), (0, 0, 1)),
            ("z_dn", "-Z", (2, 3), (0, 0, -1)),
        ):
            b = _btn(text)
            b.setFixedHeight(32)
            b.clicked.connect(lambda _=False, d=delta: self._nudge(*d))
            dpad.addWidget(b, *cell)
            setattr(self, f"btn_{name}", b)
        v.addLayout(dpad)

        v.addWidget(_title("Barra"))
        has_opt = any("opt" in cg for cg in self.cargols)
        self.btn_set_ref = _btn("Cirurgià", checkable=True, checked=True)
        self.btn_set_opt = _btn("Optimitzat", checkable=True, enabled=has_opt)
        v.addLayout(_segment(self, self.btn_set_ref, self.btn_set_opt))
        self.btn_set_ref.clicked.connect(lambda: self._set_view_set("ref"))
        self.btn_set_opt.clicked.connect(lambda: self._set_view_set("opt"))
        self.btn_cmp = _btn("Veure comparació", checkable=True, enabled=has_opt)
        self.btn_cmp.clicked.connect(self._refresh_cmp)
        self.btn_limits = _btn("Veure límits", checkable=True)
        self.btn_limits.clicked.connect(self._toggle_limits)
        self.btn_lock = _btn("Bloquejar cargol", checkable=True, enabled=False)
        self.btn_lock.clicked.connect(self._toggle_lock)
        self.btn_rod = _btn("Alinear barra")
        self.btn_rod.clicked.connect(self._propose_rod)
        for b in (self.btn_cmp, self.btn_limits, self.btn_lock, self.btn_rod):
            v.addWidget(b)
        rod_row = QtWidgets.QHBoxLayout()
        self.btn_rod_ok = _btn("Acceptar")
        self.btn_rod_ok.clicked.connect(self._accept_rod)
        self.btn_rod_no = _btn("Descartar")
        self.btn_rod_no.clicked.connect(self._discard_rod)
        rod_row.addWidget(self.btn_rod_ok)
        rod_row.addWidget(self.btn_rod_no)
        v.addLayout(rod_row)
        self.lbl_rod = QtWidgets.QLabel("")
        self.lbl_rod.setWordWrap(True)
        self.lbl_rod.setStyleSheet(
            f"color: {C_TEXT}; font-family: {FONT_MONO}; font-size: {SIZE_XS}px; "
            f"background: transparent;"
        )
        v.addWidget(self.lbl_rod)
        for w in (self.btn_rod_ok, self.btn_rod_no, self.lbl_rod):
            w.setVisible(False)
        self._rod_prop = None
        self._rod_actors = []

        v.addStretch()

        self.btn_load_3d.clicked.connect(self._generate_3d)
        self.btn_new.clicked.connect(self._new_cargol)
        self.btn_medula.clicked.connect(self._toggle_medula)
        self.btn_xray.clicked.connect(self._toggle_xray)
        self.btn_porosity.clicked.connect(self._toggle_porosity)
        self.combo_diam.currentIndexChanged.connect(self._change_diameter)

        return panel

    # Crea els tres talls i el 3D (PyVista) i els connecta a la roda i al clic.
    def _build_viewports(self):
        container = QtWidgets.QWidget()
        grid = QtWidgets.QGridLayout(container)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(12)

        self.view_ax = CTViewport("ax", invert_y=True)
        self.view_sag = CTViewport("sag", invert_y=True)
        self.view_cor = CTViewport("cor", invert_y=True)

        self.views = {"ax": self.view_ax, "sag": self.view_sag, "cor": self.view_cor}
        for name, view in self.views.items():
            view.wheelScrolled.connect(lambda d, n=name: self._on_scroll(n, d))
            view.clickedInView.connect(lambda x, y, b, n=name: self._on_click(n, x, y, b))

        self.view_ax.mouseMovedInView.connect(self._on_preview_motion)

        self.plotter = QtInteractor(container)
        self.plotter.set_background("#000000")

        grid.addWidget(self._wrap_view(self.view_ax, "Axial"), 0, 0)
        grid.addWidget(self._wrap_view(self.view_sag, "Sagital"), 0, 1)
        grid.addWidget(self._wrap_view(self.view_cor, "Coronal"), 1, 0)
        grid.addWidget(self._wrap_view(self.plotter, "3D", is_plotter=True), 1, 1)

        return container

    # Posa el marc negre arrodonit i el títol (Axial, Sagital...) a cada quadre.
    def _wrap_view(self, widget, title, is_plotter=False):
        w = QtWidgets.QFrame()
        w.setStyleSheet(f"""
            QFrame {{
                background-color: #000000;
                border: 1px solid {C_BORDER};
                border-radius: 10px;
            }}
        """)
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(10, 8, 10, 10)
        v.setSpacing(6)

        header_layout = QtWidgets.QHBoxLayout()
        lbl = QtWidgets.QLabel(title)
        lbl.setStyleSheet(
            f"color: {C_TEXT_DIM}; background: transparent; border: none; "
            f"font-size: {SIZE_XS + 1}px;"
        )
        header_layout.addWidget(lbl)
        header_layout.addStretch()

        if not is_plotter:
            widget.header_label = lbl

        v.addLayout(header_layout)
        v.addWidget(widget, 1)
        return w

    # Columna dreta: Longitud, llista de cargols, Eliminar i la targeta inferior.
    def _build_right_panel(self):
        panel = QtWidgets.QFrame()
        panel.setObjectName("Panel")
        panel.setFixedWidth(280)
        v = QtWidgets.QVBoxLayout(panel)
        v.setContentsMargins(16, 16, 16, 16)
        v.setSpacing(12)

        self.lbl_len = self._hud_block("Longitud", "—", "mm")
        v.addWidget(self.lbl_len["w"])

        v.addWidget(_title("Planificats"))

        self.list_widget = QtWidgets.QListWidget()
        self.list_widget.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.list_widget.itemSelectionChanged.connect(self._select_from_list)
        v.addWidget(self.list_widget, 1)

        self.btn_delete = QtWidgets.QPushButton("Eliminar")
        self.btn_delete.setEnabled(False)
        self.btn_delete.clicked.connect(self._delete_cargol)
        v.addWidget(self.btn_delete)
        sc_del = QtWidgets.QShortcut(
            QtGui.QKeySequence(QtGui.QKeySequence.Delete), self.list_widget
        )
        sc_del.activated.connect(self._delete_cargol)

        v.addWidget(self._build_anchor_card())

        return panel

    # La targeta de baix: hi cap la gràfica de Densitat o, quan toca, la de la Barra.
    def _build_anchor_card(self):
        card = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(card)
        v.setContentsMargins(0, 6, 0, 0)
        v.setSpacing(6)

        head = QtWidgets.QHBoxLayout()
        self.lbl_dens_title = _title("Densitat", first=True)
        head.addWidget(self.lbl_dens_title, 1)
        self.lbl_hu = QtWidgets.QLabel("—")
        self.lbl_hu.setStyleSheet(
            f"color: {C_TEXT}; font-family: {FONT_MONO}; font-size: {SIZE_XS}px; "
            f"font-weight: 700; background: transparent;"
        )
        head.addWidget(self.lbl_hu)
        v.addLayout(head)

        self.density_profile = DensityProfile()
        v.addWidget(self.density_profile)
        self.rod_profile = RodProfile()
        self.rod_profile.clicked.connect(self._open_big_chart)
        self.rod_profile.setCursor(Qt.PointingHandCursor)
        self.rod_profile.setVisible(False)
        v.addWidget(self.rod_profile)

        self._anchor_sampler = None
        self._show_analysis(None)
        return card

    # Crea el número gran de "Longitud".
    def _hud_block(self, title, value, unit):
        w = QtWidgets.QWidget()
        l = QtWidgets.QVBoxLayout(w)
        l.setContentsMargins(0, 4, 0, 4)
        l.setSpacing(4)

        cap = QtWidgets.QLabel(title)
        cap.setStyleSheet(
            f"color: {C_TEXT_DIM}; background: transparent; " f"font-size: {SIZE_XS + 1}px;"
        )
        val = QtWidgets.QLabel(f"{value} {unit}")
        val.setStyleSheet(
            f"color: {C_TEXT}; background: transparent; "
            f"font-size: {SIZE_LG}px; font-weight: 700; font-family: {FONT_MONO};"
        )
        l.addWidget(cap)
        l.addWidget(val)
        return {"w": w, "val": val, "unit": unit}

    # Hi posa un valor (i el color del cargol).
    def _set_hud_value(self, block, value, color=None):
        if isinstance(value, str):
            text = f"{value} {block['unit']}"
        else:
            text = f"{value:.2f} {block['unit']}"
        block["val"].setText(text)
        if color:
            block["val"].setStyleSheet(
                f"color: {color}; background: transparent; "
                f"font-size: {SIZE_LG}px; font-weight: 700; "
                f"font-family: {FONT_MONO};"
            )

    # Calcula i posa la capa del Mapa d'os (screw_analysis.bone_map_rgba): blanc = hi
    # cap el cargol amb 0,5 mm d'os al voltant; vermell = os porós (< 180 HU).
    def _update_porosity(self, name):
        view = self.views[name]
        if not self.show_porosity:
            view.clear_density()
            return
        from src.planning.screw_analysis import bone_map_rgba

        sp = self.gsp
        if name == "ax":
            key, hu, samp = self.iz, self.gvo[self.iz], (sp[1], sp[0])
        elif name == "sag":
            key, hu, samp = self.ix, self.gvo_f[:, :, self.ix], (sp[2], sp[1])
        else:
            key, hu, samp = self.iy, self.gvo_f[:, self.iy, :], (sp[2], sp[0])
        cache = self.__dict__.setdefault("_bone_map_cache", {})
        k = (name, key, self.current_diam)
        if k not in cache:
            if len(cache) > 60:
                cache.clear()
            cache[k] = bone_map_rgba(hu, samp, self.current_diam)
        view.set_density(cache[k])

    # Prepara una vegada el camp d'os d'una regió (BoneField) i el recorda.
    def _bone_field(self, lo, hi):
        key = tuple(np.round(np.r_[lo, hi], 0))
        cache = self.__dict__.setdefault("_field_cache", {})
        if key not in cache:
            from src.planning import rod_alignment as RA

            cache.clear()
            cache[key] = RA.BoneField(self.vol_original, self.spacing, self.origin, lo, hi)
        return cache[key]

    # La caixa que envolta els cargols cervicals, amb 25 mm de marge.
    def _cervical_box(self):
        g = self.screw_groups()
        pts = []
        for i, cg in enumerate(self.cargols):
            if g[i][0] == "Cervical":
                pts += list(self._screw_mm({**cg, **cg.get("ref", {})}))
        if len(pts) < 2:
            return None
        P = np.array(pts)
        return P.min(0) - 25, P.max(0) + 25

    # El diàmetre per calcular la zona segura: el del cargol seleccionat o la mitjana
    # dels cervicals.
    def _limits_diam(self):
        sel = self.selected_idx
        if sel is not None and 0 <= sel < len(self.cargols):
            return float(self.cargols[sel]["diam"])
        g = self.screw_groups()
        d = [float(cg["diam"]) for i, cg in enumerate(self.cargols) if g[i][0] == "Cervical"]
        return float(np.median(d)) if d else self.current_diam

    # Construeix les bosses 3D: al voltant de cada cargol cervical, la part d'os on
    # l'eix podria passar (a menys de 7 mm del cargol).
    def _limits_mesh(self):
        box = self._cervical_box()
        if box is None:
            return None
        field = self._bone_field(*box)
        diam = self._limits_diam()
        g = self.screw_groups()
        segs = []
        for i, cg in enumerate(self.cargols):
            if g[i][0] == "Cervical":
                p0, p1 = self._screw_mm({**cg, **cg["ref"]})
                segs.append(tuple(np.round(np.r_[p0, p1], 1)))
        key = (tuple(np.round(np.r_[box[0], box[1]], 0)), round(diam, 2), tuple(segs))
        cache = self.__dict__.setdefault("_limits_mesh_cache", {})
        if key in cache:
            return cache[key]
        from src.planning.rod_alignment import MARGIN_MM

        level = diam / 2.0 + MARGIN_MM
        sp, org = field.sp, field.org
        nz, ny, nx = field.edt.shape
        parts = []
        for sg in segs:
            a_, b_ = np.array(sg[:3]), np.array(sg[3:])
            d_ = (b_ - a_) / np.linalg.norm(b_ - a_)
            a2, b2 = a_ - d_ * 5.0, b_ + d_ * 3.0
            R = 7.0
            lo = np.minimum(a2, b2) - R - sp
            hi = np.maximum(a2, b2) + R + sp
            i0 = np.maximum(np.floor((lo - org) / sp).astype(int), 0)
            i1 = np.minimum(np.ceil((hi - org) / sp).astype(int) + 1, [nx, ny, nz])
            sub = field.edt[i0[2] : i1[2], i0[1] : i1[1], i0[0] : i1[0]]
            zz, yy, xx = np.meshgrid(
                org[2] + (np.arange(i0[2], i1[2])) * sp[2],
                org[1] + (np.arange(i0[1], i1[1])) * sp[1],
                org[0] + (np.arange(i0[0], i1[0])) * sp[0],
                indexing="ij",
            )
            P = np.stack([xx, yy, zz], -1)
            t = np.clip(((P - a2) @ (b2 - a2)) / np.dot(b2 - a2, b2 - a2), 0, 1)
            dist = np.linalg.norm(P - (a2 + t[..., None] * (b2 - a2)), axis=-1)
            val = np.where(dist <= R, sub, 0.0).astype(np.float32)
            val = np.pad(val, 1, constant_values=0.0)
            grid = pv.ImageData(
                dimensions=(val.shape[2], val.shape[1], val.shape[0]),
                spacing=tuple(sp),
                origin=(
                    org[0] + (i0[0] - 1) * sp[0],
                    org[1] + (i0[1] - 1) * sp[1],
                    org[2] + (i0[2] - 1) * sp[2],
                ),
            )
            grid.point_data["d"] = val.ravel(order="C")
            m = grid.contour([level])
            if m.n_points:
                parts.append(m.smooth_taubin(n_iter=25, pass_band=0.1))
        mesh = parts[0].merge(parts[1:]) if len(parts) > 1 else (parts[0] if parts else None)
        cache.clear()
        cache[key] = mesh
        return mesh

    # Les posa o les treu al 3D.
    def _limits_3d(self):
        if not self.is_3d_loaded:
            return
        if self._limits_actor is not None:
            try:
                self.plotter.remove_actor(self._limits_actor)
            except Exception:
                pass
            self._limits_actor = None
        if self.show_limits and self.limits_3d:
            m = self._limits_mesh()
            if m is not None and m.n_points:
                self._limits_actor = self.plotter.add_mesh(
                    m,
                    color="#a8f4ff",
                    opacity=0.38,
                    smooth_shading=True,
                    specular=0.6,
                    specular_power=40,
                    ambient=0.5,
                    name="limits3d",
                )
        self.plotter.update()

    # Calcula la capa 2D dels límits per a un tall.
    def _limits_rgba(self, name):
        box = self._cervical_box()
        if box is None:
            return None
        field = self._bone_field(*box)
        diam = self._limits_diam()
        idx_now = {"ax": self.iz, "sag": self.ix, "cor": self.iy}[name]
        key = (
            name,
            idx_now,
            round(diam, 2),
            self.vert_view,
            tuple(np.round(self.gR.ravel(), 3)),
            tuple(np.round(self.gc, 1)),
            self.gX,
            self.gY,
            self.gZ,
        )
        cache = self.__dict__.setdefault("_limits_cache", {})
        if key in cache:
            return cache[key]
        if len(cache) > 60:
            cache.clear()
        gx, gy, gz = self.gX, self.gY, self.gZ
        if name == "ax":
            rr, cc = np.mgrid[0:gy, 0:gx]
            idx = np.stack([cc, rr, np.full_like(cc, self.iz)], -1)
        elif name == "sag":
            rr, cc = np.mgrid[0:gz, 0:gy]
            idx = np.stack([np.full_like(cc, self.ix), cc, gz - 1 - rr], -1)
        else:
            rr, cc = np.mgrid[0:gz, 0:gx]
            idx = np.stack([cc, np.full_like(cc, self.iy), gz - 1 - rr], -1)
        pts = (self.gorg + idx.reshape(-1, 3) * self.gsp) @ self.gR.T + self.gc
        lo = field.org
        hi = field.org + np.array(field.hu.shape[::-1]) * field.sp
        inside = np.all((pts >= lo) & (pts <= hi), axis=1)
        D = np.zeros(len(pts), np.float32)
        if inside.any():
            D[inside] = field.dist(pts[inside])
        D = D.reshape(idx.shape[:2])
        from src.planning.rod_alignment import MARGIN_MM

        safe = diam / 2.0 + MARGIN_MM
        rgba = np.zeros(D.shape + (4,), np.uint8)
        rgba[(D > 0) & (D < 0.6)] = (235, 235, 240, 235)
        rgba[D >= safe] = (24, 200, 220, 48)
        rgba[(D > 0) & (np.abs(D - safe) < 0.3)] = (24, 200, 220, 240)
        cache[key] = rgba
        return rgba

    # Posa o treu aquesta capa.
    def _update_limits(self, name):
        view = self.views[name]
        if not self.show_limits:
            view.clear_limits()
            return
        view.set_limits(self._limits_rgba(name))

    # Botó Veure límits.
    def _toggle_limits(self):
        self.show_limits = self.btn_limits.isChecked()
        if self.show_limits:
            self.btn_limits.setText("…")
            QtWidgets.QApplication.processEvents()
        for name in ("ax", "sag", "cor"):
            self._update_limits(name)
        self._limits_3d()
        self.btn_limits.setText("Veure límits")

    # Botó Mapa d'os.
    def _toggle_porosity(self):
        self.show_porosity = self.btn_porosity.isChecked()
        for name in ("ax", "sag", "cor"):
            self._update_porosity(name)

    # Redibuixa un tall: imatge, creuament, títol, medul·la, mapa d'os i límits.
    def _update_view(self, name):
        zf = self.gZ - 1 - self.iz
        if name == "ax":
            img, cross, title, i, n = (
                self.gvol[self.iz],
                (self.ix, self.iy),
                "Axial",
                self.iz,
                self.gZ,
            )
        elif name == "sag":
            img, cross, title, i, n = (
                self.gvol_f[:, :, self.ix],
                (self.iy, zf),
                "Sagital",
                self.ix,
                self.gX,
            )
        else:
            img, cross, title, i, n = (
                self.gvol_f[:, self.iy, :],
                (self.ix, zf),
                "Coronal",
                self.iy,
                self.gY,
            )
        view = self.views[name]
        view.set_image(img)
        view.set_crosshair(*cross)
        view.header_label.setText(f"{title}{self._vtag()}   {i+1}/{n}")
        self._update_medula(name)
        self._update_porosity(name)
        self._update_limits(name)

    # Afegeix "· inclinat 49°" al títol quan estàs en Inclinat.
    def _vtag(self):
        if not self.vert_view:
            return ""
        z = self.gR[:, 2]
        tilt = np.degrees(np.arccos(np.clip(z[2], -1, 1)))
        return f" · inclinat {tilt:.0f}°"

    # Posa la medul·la al tall si ja la té calculada, o programa el càlcul.
    def _update_medula(self, name):
        view = self.views[name]

        if not self.show_medula:
            view.clear_medula()
            return

        idx = {"ax": self.iz, "sag": self.ix, "cor": self.iy}[name]

        if idx in self._medula_cache[name]:
            cached = self._medula_cache[name][idx]
            if cached is None:
                view.clear_medula()
            else:
                view.set_medula(cached[0], cached[1])
            return

        view.clear_medula()
        self._medula_pending_axes.add(name)
        self._medula_timer.start(150)

    # Esborra i redibuixa tots els cargols als tres talls (i els cargols de la
    # proposta).
    def _refresh_screws_all_views(self):
        self.view_ax.clear_screws()
        self.view_sag.clear_screws()
        self.view_cor.clear_screws()
        for i, cg in enumerate(self.cargols):
            self._draw_screw(i, cg)
        self._draw_rod_ghosts()

    # El camí invers: de mm a format de cargol.
    def _mm_to_cg(self, p0, p1, diam, color):
        sp, org = np.asarray(self.spacing), np.asarray(self.origin)
        a = (np.asarray(p0, float) - org) / sp
        b = (np.asarray(p1, float) - org) / sp
        return {
            "p0": (float(a[0]), float(a[1])),
            "p1": (float(b[0]), float(b[1])),
            "z": int(round(a[2])),
            "z_p0": float(a[2]),
            "z_p1": float(b[2]),
            "diam": diam,
            "color": color,
        }

    # Els cargols del robot: els que són per sota de −300 mm (toràcics i lumbars).
    def robot_screws(self):
        from ..cargols_store import CERVICAL_Z_MM

        return [cg for cg in self.cargols if self._screw_mm(cg)[0][2] < CERVICAL_Z_MM]

    # Prepara els punts dels caps abans i després per als gràfics.
    def _rod_profile_data(self, prop=None):
        from src.planning.rod_alignment import head

        prop = prop or self._rod_prop
        sides, full = {}, {}
        for it, r in zip(prop["items"], prop["res"]):
            sides.setdefault(it["side"].split()[-1], []).append((it, r))
            full[it["side"].split()[-1]] = it["side"]
        out = {}
        for side, lst in sides.items():
            lst.sort(key=lambda x: -np.asarray(x[0]["p0"])[2])
            if len(lst) < 2:
                continue
            res = {}
            for key, get in (("before", lambda x: x[0]), ("after", lambda x: x[1])):
                H = np.array([head(get(x)["p0"], _unit(get(x)["p0"], get(x)["p1"])) for x in lst])
                res[key] = np.c_[-H[:, 0], H[:, 2]]
                res["lat_" + key] = np.c_[H[:, 1], H[:, 2]]
            res["rod"] = (
                prop["before"]["rod"].get(full[side], 0.0),
                prop["after"]["rod"].get(full[side], 0.0),
            )
            res["pos"] = (
                prop["before"]["pos"].get(full[side], 0.0),
                prop["after"]["pos"].get(full[side], 0.0),
            )
            res["lat"] = (
                prop["before"]["lat"].get(full[side], 0.0),
                prop["after"]["lat"].get(full[side], 0.0),
            )
            out[side] = res
        return out or None

    # Diu de cada cargol si és Cervical o Escoliosi i de quin costat (D/E).
    def screw_groups(self):
        info = []
        for i, cg in enumerate(self.cargols):
            p0, p1 = self._screw_mm(cg)
            if cg.get("costat") in ("D", "E"):
                side = cg["costat"]
            elif abs(p1[0] - p0[0]) > 2.0:
                side = "D" if p1[0] > p0[0] else "E"
            else:
                c = self._canal_xy(p0[2])
                side = "E" if c is not None and p0[0] > c[0] else "D"
            info.append((i, p0[2], side))
        order = sorted(info, key=lambda t: -t[1])
        seg, segs = 0, {}
        for k, (i, z, side) in enumerate(order):
            if k and order[k - 1][1] - z > 60.0:
                seg += 1
            segs[i] = seg
        names = {}
        for g in set(segs.values()):
            zs = [z for i, z, _ in info if segs[i] == g]
            names[g] = "Cervical" if np.mean(zs) > -300.0 else "Escoliosi"
        out = {}
        for i, z, side in info:
            niv = self.cargols[i].get("nivell")
            name = (
                ("Cervical" if str(niv).startswith("C") else "Escoliosi") if niv else names[segs[i]]
            )
            out[i] = (name, side)
        return out

    # Botó Bloquejar cargol: l'optimitzador no el pot moure.
    def _toggle_lock(self):
        i = self.selected_idx
        if i is None:
            return
        self.cargols[i]["bloquejat"] = self.btn_lock.isChecked()
        self._relabel()
        self.cargolsChanged.emit(self.cargols)

    # Refà el text de tota la llista.
    def _relabel(self):
        g = self.screw_groups()
        self.list_widget.blockSignals(True)
        for i, cg in enumerate(self.cargols):
            it = self.list_widget.item(i)
            if it is not None:
                it.setText(self._cargol_label(i, cg, g.get(i)))
        self.list_widget.blockSignals(False)

    # Agrupa i ordena els cargols per costat i alçada.
    def _rod_by_side(self, items):
        out = {}
        for it in items:
            out.setdefault(it["side"], []).append(it)
        return {k: sorted(v, key=lambda it: -np.asarray(it["p0"])[2]) for k, v in out.items()}

    # Botó Alinear barra (vegeu A.4).
    def _propose_rod(self):
        from src.planning import rod_alignment as RA

        self._discard_rod()
        self._set_view_set("ref")
        groups = self.screw_groups()
        count = {}
        for i, gs in groups.items():
            count[gs] = count.get(gs, 0) + 1
        idx = [
            i
            for i in range(len(self.cargols))
            if groups[i][0] == "Cervical" and count.get(groups[i], 0) >= 2
        ]
        if len(idx) < 2:
            self.lbl_rod.setText("Calen almenys dos cargols cervicals al mateix costat")
            self.lbl_rod.setVisible(True)
            return
        self.btn_rod.setText("…")
        self.btn_rod.setEnabled(False)
        QtWidgets.QApplication.processEvents()
        try:
            items = []
            for i in idx:
                cg = self.cargols[i]
                ref = {**cg, **cg["ref"]}
                p0, p1 = self._screw_mm(ref)
                items.append(
                    {
                        "p0": p0,
                        "p1": p1,
                        "diam": float(ref.get("diam", 4.5)),
                        "side": f"{groups[i][0]} {groups[i][1]}",
                        "locked": bool(cg.get("bloquejat")),
                    }
                )
            key = tuple(
                np.round(
                    np.r_[
                        np.ravel([it["p0"] for it in items]),
                        np.ravel([it["p1"] for it in items]),
                        [it["diam"] for it in items],
                    ],
                    2,
                )
            )
            cache = self.__dict__.setdefault("_rod_cache", {})
            if key in cache:
                before, res, after = cache[key]
            else:
                P = np.array([it["p0"] for it in items] + [it["p1"] for it in items])
                field = self._bone_field(P.min(0) - 25, P.max(0) + 25)
                before = RA.summarize(field, self._rod_by_side(items))
                res = RA.propose_rod(field, items)
                after_items = [dict(it, p0=r["p0"], p1=r["p1"]) for it, r in zip(items, res)]
                after = RA.summarize(field, self._rod_by_side(after_items))
                cache[key] = (before, res, after)
        finally:
            self.btn_rod.setText("Alinear barra")
            self.btn_rod.setEnabled(True)
        self._rod_prop = {"idx": idx, "items": items, "res": res, "before": before, "after": after}
        self.density_profile.setVisible(False)
        self.lbl_dens_title.setText("Barra · abans i proposta")
        self.lbl_hu.setVisible(False)
        self.rod_profile.set_data(self._rod_profile_data())
        self.rod_profile.set_progress(1.0)
        self.lbl_rod.setText(self._rod_text(before, after))
        for w in (self.btn_rod_ok, self.btn_rod_no, self.lbl_rod):
            w.setVisible(True)
        self._refresh_screws_all_views()
        self._draw_rod_ghosts_3d()
        print("[barra] " + self._rod_text(before, after).replace("\n", " · "))

    # El text amb els números (posterior, lateral, porositat, marge).
    @staticmethod
    def _rod_text(b, a):
        f = lambda x: f"{x:.1f}".replace(".", ",")
        lines = []
        for k in sorted(b["rod"]):
            lines.append(f"{k}  posterior {f(b['pos'][k])} → {f(a['pos'][k])} mm")
            lines.append(f"{' ' * len(k)}  lateral {f(b['lat'][k])} → {f(a['lat'][k])} mm")
        lines.append(f"Os porós  {f(np.mean(b['porous']))} → {f(np.mean(a['porous']))} %")
        lines.append(f"Marge mínim  {f(min(b['margin']))} → {f(min(a['margin']))} mm")
        return "\n".join(lines)

    # Els cargols proposats en format cargol.
    def _rod_ghost_cgs(self):
        if not self._rod_prop:
            return []
        return [
            self._mm_to_cg(r["p0"], r["p1"], it["diam"], "#ffffff")
            for it, r in zip(self._rod_prop["items"], self._rod_prop["res"])
        ]

    # Els dibuixa en blanc als talls.
    def _draw_rod_ghosts(self):
        for k, g in enumerate(self._rod_ghost_cgs()):
            self._draw_screw(1000 + k, g)

    # Els dibuixa translúcids al 3D.
    def _draw_rod_ghosts_3d(self):
        self._clear_rod_actors()
        if not (self.is_3d_loaded and self._rod_prop):
            return
        for it, r in zip(self._rod_prop["items"], self._rod_prop["res"]):
            solid = screw_mesh(np.asarray(r["p0"]), np.asarray(r["p1"]), it["diam"])
            if solid is not None:
                self._rod_actors.append(
                    self.plotter.add_mesh(
                        solid,
                        color="white",
                        opacity=0.55,
                        smooth_shading=True,
                        name=f"rodp_{len(self._rod_actors)}",
                    )
                )
        self.plotter.update()

    # El centre de la zona (per posar la càmera 3D de la demo).
    def rod_center(self):
        if not self._rod_prop:
            return None
        P = np.array(
            [it["p0"] for it in self._rod_prop["items"]] + [r["p0"] for r in self._rod_prop["res"]]
        )
        return P.mean(0)

    # L'animació 3D: els cargols llisquen a la proposta, amb la línia dels caps.
    def animate_rod(self, duration=3.0, hold=1.2):
        from src.planning.rod_alignment import head

        if not (self.is_3d_loaded and self._rod_prop):
            return
        self._clear_rod_actors()
        prop = self._rod_prop
        items, res = prop["items"], prop["res"]
        if getattr(self, "actor_medula_3d", None) is not None:
            self.actor_medula_3d.SetVisibility(False)
        self._rod_hidden = []
        for i in prop["idx"]:
            a = self.cargols[i].get("actor")
            if a is not None and a.GetVisibility():
                a.SetVisibility(False)
                self._rod_hidden.append(a)
        moving = []
        for k, (it, r) in enumerate(zip(items, res)):
            p0, p1 = np.asarray(it["p0"], float), np.asarray(it["p1"], float)
            solid = screw_mesh(p0, p1, it["diam"])
            if solid is None:
                continue
            a = self.plotter.add_mesh(
                solid, color="#18c8dc", smooth_shading=True, specular=0.4, name=f"rodp_{k}"
            )
            self._rod_actors.append(a)
            d0 = (p1 - p0) / np.linalg.norm(p1 - p0)
            d1 = np.asarray(r["p1"], float) - np.asarray(r["p0"], float)
            d1 /= np.linalg.norm(d1)
            moving.append((a, p0, np.asarray(r["p0"], float), d0, d1))
        sides = {}
        for it, r in zip(items, res):
            sides.setdefault(it["side"], []).append((it, r))
        lines = []
        for side, lst in sides.items():
            lst.sort(key=lambda x: -np.asarray(x[0]["p0"])[2])
            hb = np.array([head(x[0]["p0"], _unit(x[0]["p0"], x[0]["p1"])) for x in lst])
            ha = np.array([head(x[1]["p0"], _unit(x[1]["p0"], x[1]["p1"])) for x in lst])
            if len(hb) < 2:
                continue
            self._rod_actors.append(
                self.plotter.add_mesh(
                    pv.lines_from_points(hb.copy()),
                    color="#8e8e93",
                    line_width=3,
                    opacity=0.8,
                    name=f"rodg_{side}",
                )
            )
            path = pv.lines_from_points(hb)
            dots = pv.PolyData(hb.copy())
            self._rod_actors.append(
                self.plotter.add_mesh(
                    path,
                    color="white",
                    line_width=5,
                    render_lines_as_tubes=True,
                    name=f"rodl_{side}",
                )
            )
            self._rod_actors.append(
                self.plotter.add_mesh(
                    dots,
                    color="white",
                    point_size=16,
                    render_points_as_spheres=True,
                    name=f"rodh_{side}",
                )
            )
            lines.append((hb, ha, path, dots))
        b_, a_ = prop["before"], prop["after"]
        f = lambda x: f"{x:.1f}".replace(".", ",")

        # Pas de l'animació de la proposta de la barra: col·loca els caps entre la
        # posició inicial (e=0) i la proposada (e=1), i en dibuixa els números.
        def update(e):
            for hb, ha, path, dots in lines:
                H = hb + (ha - hb) * e
                path.points = H
                dots.points = H
            txt = (
                "   ".join(
                    f"Barra {k.split()[-1]}  {f(b_['rod'][k] + (a_['rod'][k] - b_['rod'][k]) * e)} mm"
                    for k in sorted(b_["rod"])
                )
                + "\nblanc: proposta · gris: pla inicial"
            )
            self.plotter.add_text(
                txt, position="lower_left", font_size=13, color="white", name="rod_txt"
            )

        # Rotació que porta la direcció a cap a la direcció b, aplicada només fins a una
        # fracció t del camí.
        def rot(a, b, t):
            v = np.cross(a, b)
            s_, c_ = np.linalg.norm(v), float(np.dot(a, b))
            if s_ < 1e-9:
                return np.eye(3)
            ang = np.arctan2(s_, c_) * t
            return axis_angle_to_R(v / s_, ang)

        update(0.0)
        self.rod_profile.set_progress(0.0)
        self.plotter.update()
        t0 = [None]
        timer = QtCore.QTimer(self)

        # Cada pas de l'animació: segons el temps, calcula e (de 0 a 1, amb arrencada i
        # frenada suaus), mou cada cargol, i dibuixa.
        def tick():
            import time as _t

            if t0[0] is None:
                t0[0] = _t.monotonic()
            u = (_t.monotonic() - t0[0] - hold) / duration
            e = 0.0 if u <= 0 else (1.0 if u >= 1 else 0.5 - 0.5 * np.cos(np.pi * u))
            for a, p0, q0, d0, d1 in moving:
                R = rot(d0, d1, e)
                M = np.eye(4)
                M[:3, :3] = R
                M[:3, 3] = p0 + (q0 - p0) * e - R @ p0
                a.user_matrix = M
            update(e)
            self.rod_profile.set_progress(e)
            self.plotter.render()
            if u >= 1:
                timer.stop()

        timer.timeout.connect(tick)
        timer.start(30)
        self._rod_timer = timer

    # Esborra els elements de l'animació.
    def _clear_rod_actors(self):
        tm = getattr(self, "_rod_timer", None)
        if tm is not None:
            tm.stop()
        for a in getattr(self, "_rod_hidden", []):
            try:
                a.SetVisibility(True)
            except Exception:
                pass
        self._rod_hidden = []
        if getattr(self, "actor_medula_3d", None) is not None:
            self.actor_medula_3d.SetVisibility(self.show_medula)
        try:
            self.plotter.remove_actor("rod_txt")
        except Exception:
            pass
        for a in self._rod_actors:
            try:
                self.plotter.remove_actor(a)
            except Exception:
                pass
        self._rod_actors = []

    # Esborra els cargols de proposta.
    def _clear_rod_ghosts(self):
        n = len(self._rod_prop["items"]) if self._rod_prop else 0
        for view in (self.view_ax, self.view_sag, self.view_cor):
            for k in range(n):
                view.remove_screw(1000 + k)
        self._clear_rod_actors()

    # Descartar: esborra la proposta i torna la pantalla normal.
    def _discard_rod(self):
        self.rod_profile.set_data(None)
        self.density_profile.setVisible(True)
        self.lbl_dens_title.setText("Densitat")
        self.lbl_hu.setVisible(True)
        if self._rod_prop:
            self._clear_rod_ghosts()
        self._rod_prop = None
        for w in (self.btn_rod_ok, self.btn_rod_no):
            w.setVisible(False)
        self.lbl_rod.setVisible(False)
        if self.is_3d_loaded:
            self.plotter.update()
        self._refresh_cmp()

    # Prepara la comparació del pla del cirurgià amb l'optimitzat.
    def _cmp_data(self):
        from src.planning import rod_alignment as RA

        idx = [i for i, cg in enumerate(self.cargols) if "opt" in cg]
        if len(idx) < 3:
            return None
        groups = self.screw_groups()
        items, res = [], []
        for i in idx:
            cg = self.cargols[i]
            ref, opt = {**cg, **cg["ref"]}, {**cg, **cg["opt"]}
            p0, p1 = self._screw_mm(ref)
            q0, q1 = self._screw_mm(opt)
            items.append(
                {
                    "p0": p0,
                    "p1": p1,
                    "diam": float(ref.get("diam", 4.5)),
                    "side": f"{groups[i][0]} {groups[i][1]}",
                    "locked": bool(cg.get("bloquejat")),
                }
            )
            res.append({"p0": q0, "p1": q1})
        key = repr(
            [
                (
                    np.round(it["p0"], 2).tolist(),
                    np.round(it["p1"], 2).tolist(),
                    np.round(r["p0"], 2).tolist(),
                    np.round(r["p1"], 2).tolist(),
                )
                for it, r in zip(items, res)
            ]
        )
        cache = self.__dict__.setdefault("_cmp_cache", {})
        if key not in cache:
            cache.clear()
            P = np.array([it["p0"] for it in items] + [it["p1"] for it in items])
            field = self._bone_field(P.min(0) - 25, P.max(0) + 25)
            before = RA.summarize(field, self._rod_by_side(items))
            after = RA.summarize(
                field,
                self._rod_by_side([dict(it, p0=r["p0"], p1=r["p1"]) for it, r in zip(items, res)]),
            )
            cache[key] = {"idx": idx, "items": items, "res": res, "before": before, "after": after}
        return cache[key]

    # Mostra o amaga el gràfic de comparació.
    def _refresh_cmp(self):
        if self._rod_prop is not None:
            return
        data = self._cmp_data() if self.btn_cmp.isChecked() else None
        prof = self._rod_profile_data(data) if data else None
        if prof is None:
            self.rod_profile.set_data(None)
            self.density_profile.setVisible(True)
            self.lbl_dens_title.setText("Densitat")
            self.lbl_hu.setVisible(True)
            self.lbl_rod.setVisible(False)
            return
        self.density_profile.setVisible(False)
        self.lbl_dens_title.setText("Barra · cirurgià i optimitzat")
        self.lbl_hu.setVisible(False)
        self.rod_profile.set_data(prof)
        self.rod_profile.set_progress(1.0)
        self.lbl_rod.setText(self._rod_text(data["before"], data["after"]))
        self.lbl_rod.setVisible(True)

    # Obre el gràfic en una finestra gran.
    def _open_big_chart(self):
        data = self.rod_profile.data
        if not data:
            return
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("Comparació de la barra")
        lay = QtWidgets.QVBoxLayout(dlg)
        row = QtWidgets.QHBoxLayout()
        big = RodProfile(scale=1.7)
        big.setMinimumSize(1000, 1000)
        big.set_data(data)
        big.set_progress(self.rod_profile.e)
        grp = QtWidgets.QButtonGroup(dlg)
        grp.setExclusive(True)
        btns = {}
        for label, mode in (("Cirurgià", "before"), ("Optimitzat", "after"), ("Tots dos", "both")):
            b = QtWidgets.QPushButton(label)
            b.setCheckable(True)
            b.setChecked(mode == "both")
            b.clicked.connect(lambda _=False, m=mode: big.set_mode(m))
            grp.addButton(b)
            btns[mode] = b
            row.addWidget(b)

        # El clic al gràfic gran canvia entre els tres modes: tots dos, només el
        # d'abans, només el de després.
        def cycle():
            nxt = {"both": "before", "before": "after", "after": "both"}[big.mode]
            big.set_mode(nxt)
            btns[nxt].setChecked(True)

        big.clicked.connect(cycle)
        lay.addLayout(row)
        lay.addWidget(big, 1)
        dlg.resize(1100, 1150)
        dlg.exec_()

    # Acceptar: desa la proposta com a pla "opt" i passa a veure'l.
    def _accept_rod(self):
        prop = self._rod_prop
        if not prop:
            return
        for i, it, r in zip(prop["idx"], prop["items"], prop["res"]):
            cg = self.cargols[i]
            if it["locked"]:
                cg["opt"] = dict(cg["ref"])
                continue
            new = self._mm_to_cg(r["p0"], r["p1"], it["diam"], cg["color"])
            cg["opt"] = {
                "p0": [float(v) for v in new["p0"]],
                "p1": [float(v) for v in new["p1"]],
                "z": new["z"],
                "z_p0": new["z_p0"],
                "z_p1": new["z_p1"],
                "diam": it["diam"],
            }
        self._discard_rod()
        self._set_view_set("opt")
        self._save_cargols()
        self.cargolsChanged.emit(self.cargols)
        self.btn_cmp.setChecked(True)
        self._refresh_cmp()
        print("[barra] proposta acceptada")

    # Dibuixa un cargol als tres talls: el talla amb el pla de cada tall (screw_section)
    # i el passa a coordenades de la imatge.
    def _draw_screw(self, idx, cg):
        w0, w1 = self._screw_mm(cg)
        p0_mm = self.world_to_grid(w0) * self.gsp
        p1_mm = self.world_to_grid(w1) * self.gsp
        diam = cg.get("diam", 5.5)
        selected = idx == self.selected_idx
        for view, axis, slice_idx, view_axes in (
            (self.view_ax, 2, self.iz, ("x", "y")),
            (self.view_sag, 0, self.ix, ("y", "z_flip")),
            (self.view_cor, 1, self.iy, ("x", "z_flip")),
        ):
            plane = slice_idx * self.gsp[axis]
            sec = screw_section(p0_mm, p1_mm, diam, np.eye(3)[axis], plane)
            if sec is None:
                view.remove_screw(idx)
                continue
            to_view = lambda pts: [self._map_3d_to_view(p, view_axes) for p in pts]
            tol = self.gsp[axis] / 2.0
            markers = [
                (*self._map_3d_to_view(p, view_axes), sym)
                for p, sym in ((p0_mm, "o"), (p1_mm, "t"))
                if abs(p[axis] - plane) <= tol
            ]
            view.set_screw_section(
                idx,
                [to_view(P) for P in sec["outer"]],
                [to_view(P) for P in sec["core"]],
                [to_view(seg) for seg in sec["threads"]],
                markers,
                cg["color"],
                selected,
            )

    # Passa un punt 3D a un punt de la imatge de cada vista.
    def _map_3d_to_view(self, pt_mm, view_axes):
        # Converteix una coordenada del punt 3D (x, y o z) a l'eix d'imatge
        # corresponent; la z es capgira perquè la imatge va de dalt a baix.
        def _one(coord_name, pt_mm):
            if coord_name == "x":
                return pt_mm[0] / self.gsp[0]
            elif coord_name == "y":
                return pt_mm[1] / self.gsp[1]
            elif coord_name == "z_flip":
                z_px = pt_mm[2] / self.gsp[2]
                return self.gZ - 1 - z_px
            return 0.0

        return (_one(view_axes[0], pt_mm), _one(view_axes[1], pt_mm))

    # Mou la línia discontínua mentre crees.
    def _on_preview_motion(self, x, y):
        if not self.creating or not self.current:
            return
        if len(self.current["pts"]) != 1:
            return
        p0 = self.current["pts"][0]
        self.view_ax.show_preview_line(p0[0], p0[1], x, y)

    # Quan escrius un número al quadre Axial.
    def _on_spin_iz(self, val):
        new_iz = int(np.clip(val - 1, 0, self.gZ - 1))
        if new_iz == self.iz:
            return
        self.iz = new_iz
        self._update_view("ax")
        self._update_view("sag")
        self._update_view("cor")
        self._refresh_screws_all_views()
        if self.selected_idx is not None:
            self._update_telemetry()

    # El mateix, Sagital.
    def _on_spin_ix(self, val):
        new_ix = int(np.clip(val - 1, 0, self.gX - 1))
        if new_ix == self.ix:
            return
        self.ix = new_ix
        self._update_view("sag")
        self._update_crosshairs()
        self._refresh_screws_all_views()

    # El mateix, Coronal.
    def _on_spin_iy(self, val):
        new_iy = int(np.clip(val - 1, 0, self.gY - 1))
        if new_iy == self.iy:
            return
        self.iy = new_iy
        self._update_view("cor")
        self._update_crosshairs()
        self._refresh_screws_all_views()

    # Posa els números dels quadres segons els talls actuals.
    def _sync_spinboxes(self):
        for spin, val in [
            (self.spin_iz, self.iz + 1),
            (self.spin_ix, self.ix + 1),
            (self.spin_iy, self.iy + 1),
        ]:
            spin.blockSignals(True)
            spin.setValue(val)
            spin.blockSignals(False)

    # Roda del ratolí: canvia de tall.
    def _on_scroll(self, view_name, delta):
        prev_iz = self.iz
        if view_name == "ax":
            self.iz = int(np.clip(self.iz + delta, 0, self.gZ - 1))
            self._update_view("ax")
            self._update_view("sag")
            self._update_view("cor")
        elif view_name == "sag":
            self.ix = int(np.clip(self.ix + delta, 0, self.gX - 1))
            self._update_view("sag")
            self._update_crosshairs()
        elif view_name == "cor":
            self.iy = int(np.clip(self.iy + delta, 0, self.gY - 1))
            self._update_view("cor")
            self._update_crosshairs()

        self._refresh_screws_all_views()
        self._sync_spinboxes()

        if self.iz != prev_iz and self.selected_idx is not None:
            self._update_telemetry()

    # Clic: si crees un cargol, guarda el punt; si no, mou el creuament.
    def _on_click(self, view_name, x, y, button):
        if button == 2:
            return

        if self.creating:
            if view_name != "ax":
                return
            if len(self.current["pts"]) < 2:
                self.current["pts"].append((x, y))
                if len(self.current["pts"]) == 2:
                    self._finish_cargol()
                else:
                    self.view_ax.show_preview_p0(x, y)
            return

        if view_name == "ax":
            self.ix = int(np.clip(x, 0, self.gX - 1))
            self.iy = int(np.clip(y, 0, self.gY - 1))
        elif view_name == "sag":
            self.iy = int(np.clip(x, 0, self.gY - 1))
            self.iz = self.gZ - 1 - int(np.clip(y, 0, self.gZ - 1))
        elif view_name == "cor":
            self.ix = int(np.clip(x, 0, self.gX - 1))
            self.iz = self.gZ - 1 - int(np.clip(y, 0, self.gZ - 1))

        self.list_widget.clearSelection()
        self.selected_idx = None
        self._redraw_all()

    # Botó Model 3D: crea la superfície de l'os (a partir de 250 HU), afegeix la
    # medul·la i els cargols, i posa la càmera.
    def _generate_3d(self):
        if self.is_3d_loaded:
            return
        self.btn_load_3d.setText("…")
        self.btn_load_3d.setEnabled(False)
        QtWidgets.QApplication.processEvents()

        step = 2
        vol3d = self.vol[::step, ::step, ::step]
        spac3d = (self.spacing[0] * step, self.spacing[1] * step, self.spacing[2] * step)
        grid_pd = pv.ImageData(dimensions=vol3d.shape[::-1], spacing=spac3d, origin=self.origin)
        grid_pd.point_data["values"] = vol3d.flatten(order="C")

        self.bone_3d = grid_pd.contour([250]).connectivity("largest").smooth(n_iter=6)

        self.actor_bone_3d = self.plotter.add_mesh(
            self.bone_3d,
            color=(225, 225, 228),
            opacity=1.0,
            smooth_shading=True,
            specular=0.20,
            specular_power=12,
            ambient=0.32,
            diffuse=0.75,
            show_edges=False,
            name="bone_3d",
        )
        self._bone_opacity_solid = 1.0
        self._bone_opacity_xray = 0.25

        self.medula_3d = self.medula
        self.actor_medula_3d = self.plotter.add_mesh(
            self.medula_3d,
            color=(230, 90, 90),
            opacity=0.75,
            smooth_shading=True,
            ambient=0.30,
            diffuse=0.70,
            name="medula_3d",
        )
        self.actor_medula_3d.SetVisibility(self.show_medula)

        self.is_3d_loaded = True
        self.btn_xray.setEnabled(True)

        for i in range(len(self.cargols)):
            self.cargols[i]["actor"] = None
            self._update_3d_screw(i)

        cx, cy, cz = self.bone_3d.center
        self.plotter.camera.position = (cx, cy - 300, cz)
        self.plotter.camera.focal_point = (cx, cy, cz)
        self.plotter.camera.up = (0, 0, 1)
        self.plotter.reset_camera_clipping_range()
        self.plotter.update()

        self.btn_load_3d.setText("Model 3D")

    # Crea o actualitza el cargol al 3D.
    def _update_3d_screw(self, idx):
        if not self.is_3d_loaded:
            return
        cg = self.cargols[idx]
        if cg.get("actor"):
            try:
                self.plotter.remove_actor(cg["actor"])
            except Exception:
                pass
        p0_mm, p1_mm = self._screw_mm(cg)
        solid = screw_mesh(p0_mm, p1_mm, cg["diam"])
        if solid is None:
            return
        cg["actor"] = self.plotter.add_mesh(
            solid,
            color=cg["color"],
            name=f"cg_{idx}",
            smooth_shading=True,
            specular=0.4,
            specular_power=15,
            ambient=0.25,
            diffuse=0.75,
        )
        self.plotter.update()

    # Botó Medul·la: la mostra o l'amaga als talls i al 3D.
    def _toggle_medula(self):
        self.show_medula = self.btn_medula.isChecked()

        if self.is_3d_loaded and hasattr(self, "actor_medula_3d"):
            self.actor_medula_3d.SetVisibility(self.show_medula)
            self.plotter.update()

        if not self.show_medula:
            self._medula_pending_axes.clear()
            self._medula_timer.stop()

        for name, view in self.views.items():
            if not self.show_medula:
                view.clear_medula()
            else:
                self._update_medula(name)
            view.repaint()

    # Botó Raigs X: fa l'os transparent.
    def _toggle_xray(self):
        if not self.is_3d_loaded or not hasattr(self, "actor_bone_3d"):
            return
        xray_on = self.btn_xray.isChecked()
        opacity = self._bone_opacity_xray if xray_on else self._bone_opacity_solid
        try:
            prop = self.actor_bone_3d.GetProperty()
            prop.SetOpacity(opacity)
            prop.Modified()
            self.actor_bone_3d.Modified()

            self.plotter.render()
        except Exception as e:
            print(f"[xray] error: {e}")

    # Canvia el diàmetre del cargol seleccionat.
    def _change_diameter(self):
        self.current_diam = float(self.combo_diam.currentText().replace(" mm", ""))
        for name in ("ax", "sag", "cor"):
            self._update_porosity(name)
        if self.selected_idx is not None:
            self.cargols[self.selected_idx]["diam"] = self.current_diam
            self._save_cargols()
            self._update_3d_screw(self.selected_idx)
            self._update_telemetry()
            self._draw_screw(self.selected_idx, self.cargols[self.selected_idx])
            item = self.list_widget.item(self.selected_idx)
            if item is not None:
                item.setText(self._cargol_label(self.selected_idx, self.cargols[self.selected_idx]))
            self._analyze_selected()
            for name in ("ax", "sag", "cor"):
                self._update_limits(name)

    # Botó Nou cargol: comença el mode creació.
    def _new_cargol(self):
        if self.creating:
            self._cancel_creation()
            return
        self.creating = True
        self.selected_idx = None
        self.list_widget.clearSelection()
        color = CARGOL_COLORS[len(self.cargols) % len(CARGOL_COLORS)]
        self.current = {"pts": [], "z": self.iz, "color": color}
        self.btn_new.setChecked(True)
        self.btn_new.setStyleSheet(self._btn_new_style_active)
        self.btn_new.setText("Cancel·lar")

    # Cancel·la la creació.
    def _cancel_creation(self):
        self.creating = False
        self.current = None
        self.view_ax.clear_preview()
        self.btn_new.setChecked(False)
        self.btn_new.setStyleSheet(self._btn_new_style_idle)
        self.btn_new.setText("Nou cargol")

    # Amb dos clics fets crea el cargol, el posa a la llista i el desa.
    def _finish_cargol(self):
        if self.creating and self.current and len(self.current["pts"]) == 2:
            z = self.current["z"]
            (ax_, ay_), (bx_, by_) = self.current["pts"]
            if self.vert_view:
                a = self.world_to_ct(self.grid_to_world([ax_, ay_, z]))
                b = self.world_to_ct(self.grid_to_world([bx_, by_, z]))
                pa, pb, za, zb = (
                    (float(a[0]), float(a[1])),
                    (float(b[0]), float(b[1])),
                    float(a[2]),
                    float(b[2]),
                )
            else:
                pa, pb, za, zb = (ax_, ay_), (bx_, by_), z, z
            cg = {
                "p0": pa,
                "p1": pb,
                "z": int(round(za)),
                "z_p0": za,
                "z_p1": zb,
                "color": self.current["color"],
                "actor": None,
                "diam": self.current_diam,
            }
            self.cargols.append(cg)
            self._add_list_item(len(self.cargols) - 1, cg)
            self._draw_screw(len(self.cargols) - 1, cg)
            self._update_3d_screw(len(self.cargols) - 1)
            self.cargolsChanged.emit(self.cargols)
        self._cancel_creation()

    # Afegeix el cargol cg (número i) a la llista, amb el seu color.
    def _add_list_item(self, i, cg):
        item = QtWidgets.QListWidgetItem(self._cargol_label(i, cg))
        item.setForeground(QColor(cg["color"]))
        self.list_widget.addItem(item)

    # El text de la llista: "Cargol 3   C2 àxis D   Ø3.0" (amb ● si està bloquejat).
    def _cargol_label(self, i, cg, group=None):
        niv = cg.get("nivell")
        if niv:
            g = f"   {NIVELLS.get(niv, niv)} {cg.get('costat', '')}".rstrip()
        else:
            g = f"   {group[0][:3]} {group[1]}" if group else ""
        lock = "  ●" if cg.get("bloquejat") else ""
        return f"Cargol {i + 1}{g}   Ø{cg['diam']:.1f}{lock}"

    # Eliminar: demana confirmació, l'esborra i refà la llista.
    def _delete_cargol(self):
        idx = self.selected_idx
        if idx is None or not (0 <= idx < len(self.cargols)):
            return
        ans = QtWidgets.QMessageBox.question(
            self,
            "Eliminar",
            f"Cargol {idx + 1}?",
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No,
        )
        if ans != QtWidgets.QMessageBox.Yes:
            return

        if self.is_3d_loaded:
            for cg in self.cargols:
                if cg.get("actor") is not None:
                    try:
                        self.plotter.remove_actor(cg["actor"])
                    except Exception:
                        pass
                    cg["actor"] = None
        del self.cargols[idx]
        self.selected_idx = None

        self.list_widget.blockSignals(True)
        self.list_widget.clear()
        for i, cg in enumerate(self.cargols):
            self._add_list_item(i, cg)
        self.list_widget.blockSignals(False)

        for i in range(len(self.cargols)):
            self._update_3d_screw(i)
        if self.is_3d_loaded:
            self.plotter.update()
        self._refresh_screws_all_views()
        self.btn_delete.setEnabled(False)
        self._show_analysis(None)
        self.cargolsChanged.emit(self.cargols)
        print(f"[planning] Cargol {idx + 1} eliminat · en queden {len(self.cargols)}")

    # El mateix per als dos extrems (entrada i punta) d'un cargol.
    def _screw_mm(self, cg):
        sp, org = np.asarray(self.spacing), np.asarray(self.origin)
        p0 = org + np.array([cg["p0"][0], cg["p0"][1], cg["z_p0"]]) * sp
        p1 = org + np.array([cg["p1"][0], cg["p1"][1], cg["z_p1"]]) * sp
        return p0, p1

    # Mesura la densitat del cargol seleccionat.
    def _analyze_selected(self):
        if self.selected_idx is None or not (0 <= self.selected_idx < len(self.cargols)):
            self._show_analysis(None)
            return None
        from src.planning.screw_analysis import CTSampler, screw_density

        if self._anchor_sampler is None:
            self._anchor_sampler = CTSampler(self.vol_original, self.spacing, self.origin)
        cg = self.cargols[self.selected_idx]
        p0, p1 = self._screw_mm(cg)
        try:
            res = screw_density(self._anchor_sampler, p0, p1, float(cg.get("diam", 5.5)))
        except Exception as e:
            print(f"[densitat] error: {e}")
            res = None
        self._show_analysis(res)
        return res

    # Mostra el resultat a la gràfica i en HU.
    def _show_analysis(self, res):
        self.density_profile.set_result(res)
        self.lbl_hu.setText("—" if res is None else f"{res['anchor_hu']:.0f} HU")

    # Quan es clica un cargol de la llista.
    def _select_from_list(self):
        idx = self.list_widget.currentRow()
        if idx < 0:
            self.btn_delete.setEnabled(False)
            self._show_analysis(None)
        if idx >= 0:
            self.btn_delete.setEnabled(True)
            self.btn_lock.setEnabled(True)
            self.btn_lock.setChecked(bool(self.cargols[idx].get("bloquejat")))
            self.selected_idx = idx
            if self.vert_view:
                g = self.world_to_grid(self._screw_mm(self.cargols[idx])[0])
                if np.all(g >= 0) and np.all(g < [self.gX, self.gY, self.gZ]):
                    self.ix, self.iy, self.iz = (int(round(v)) for v in g)
            else:
                self.iz = int(round(self.cargols[idx]["z"]))
            try:
                self.combo_diam.setCurrentIndex(DIAMETRES_STD.index(self.cargols[idx]["diam"]))
            except ValueError:
                pass
            self._update_telemetry()
            self._redraw_all()
            self._analyze_selected()

    # Entrada o Punta: quin extrem mouen les fletxes.
    def _set_edit(self, p):
        self.edit_point = p

    # Les fletxes: mouen 1 píxel o 1 tall; amb Inclinat, en la direcció girada.
    def _nudge(self, dx, dy, dz):
        if self.selected_idx is None:
            return
        cg = self.cargols[self.selected_idx]
        pt = self.edit_point
        if self.vert_view:
            w = np.asarray(self.origin) + np.array(
                [cg[pt][0], cg[pt][1], cg[f"z_{pt}"]]
            ) * np.asarray(self.spacing)
            w = w + self.gR @ (np.array([dx, dy, dz], float) * self.gsp)
            k = self.world_to_ct(w)
            cg[pt] = (float(k[0]), float(k[1]))
            cg[f"z_{pt}"] = float(k[2])
            if pt == "p0":
                cg["z"] = int(round(k[2]))
            self._draw_screw(self.selected_idx, cg)
            self._nudge_timer.start(300)
            return
        if dx != 0 or dy != 0:
            x, y = cg[pt]
            cg[pt] = (x + dx, y + dy)
        if dz != 0:
            cg[f"z_{pt}"] = int(np.clip(cg[f"z_{pt}"] + dz, 0, self.Z - 1))
        self._draw_screw(self.selected_idx, cg)
        self._nudge_timer.start(300)

    # 0,3 s després de l'última fletxa: desa, i actualitza el 3D i la densitat.
    def _flush_nudge_pending(self):
        if self.selected_idx is None:
            return
        self._save_cargols()
        self._update_3d_screw(self.selected_idx)
        self._update_telemetry()
        self._analyze_selected()

    # Calcula la longitud del cargol i la mostra al número gran.
    def _update_telemetry(self):
        if self.selected_idx is None:
            self._set_hud_value(self.lbl_len, "—")
            return
        cg = self.cargols[self.selected_idx]
        p0_mm, p1_mm = self._screw_mm(cg)
        self._set_hud_value(self.lbl_len, float(np.linalg.norm(p1_mm - p0_mm)), color=cg["color"])

    # En tancar, tanca el 3D.
    def cleanup(self):
        try:
            self.plotter.close()
        except Exception:
            pass
