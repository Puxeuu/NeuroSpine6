# Mode presentació per a la defensa. S'arrenca amb 'venv/bin/python neurospine.py
# --presentacio' (amb --simulacio, tot amb el robot virtual). Sobre l'app apareix una
# presentació en HTML i, entre diapositives, el programa fa de debò els passos de la
# demostració: obre pantalles, fa clic als botons, mou la càmera i mou el robot.
# L'usuari només avança amb el comandament; la presentació no és un vídeo, sinó l'app en
# directe.

import os
import sys
import time
import json
import contextlib

import numpy as np
from qtpy import QtWidgets, QtCore

from .theme import FONT_MONO


# Durant la presentació, els diàlegs d'avís i de pregunta (QMessageBox) es neutralitzen:
# contestarien sols i no han d'aturar la demostració.
@contextlib.contextmanager
def _silent_dialogs():
    box = QtWidgets.QMessageBox
    saved = {n: getattr(box, n) for n in ("information", "warning", "critical", "question")}
    for n in saved:
        setattr(box, n, staticmethod(lambda *a, **k: box.Ok))
    try:
        yield
    finally:
        for n, f in saved.items():
            setattr(box, n, f)


# Finestra transparent, sense vora, que es posa damunt de l'app i mostra la presentació
# en HTML (ALTRES ARXIUS/06_Presentacio_NeuroSpine6/index.html) amb un navegador integrat
# (QtWebEngine). Va en una finestra a part perquè els visors 3D (VTK) es dibuixen per
# sobre de qualsevol cosa que hi hagi a la mateixa finestra. S'hi envien ordres de
# JavaScript (js) per canviar de diapositiva.
class _Overlay(QtWidgets.QWidget):
    def __init__(self, parent, deck_path):
        super().__init__(parent, QtCore.Qt.Tool | QtCore.Qt.FramelessWindowHint)
        from PyQt5 import QtWebEngineWidgets

        self.setAttribute(QtCore.Qt.WA_TranslucentBackground)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.view = QtWebEngineWidgets.QWebEngineView(self)
        self.view.page().setBackgroundColor(QtCore.Qt.transparent)
        lay.addWidget(self.view)
        self.ready = False
        self._pending = []
        self.view.loadFinished.connect(self._on_loaded)
        url = QtCore.QUrl.fromLocalFile(deck_path)
        url.setQuery("embed")
        self.view.load(url)

    def _on_loaded(self, ok):
        self.ready = True
        for code in self._pending:
            self.view.page().runJavaScript(code)
        self._pending = []

    def js(self, code):
        if self.ready:
            self.view.page().runJavaScript(code)
        else:
            self._pending.append(code)


# Finestra flotant transparent, sense vora ni focus, amb una etiqueta (lbl) a dins. És la
# base dels dos rètols.
class _Float(QtWidgets.QWidget):
    def __init__(self, parent):
        super().__init__(
            parent,
            QtCore.Qt.Tool | QtCore.Qt.FramelessWindowHint | QtCore.Qt.WindowDoesNotAcceptFocus,
        )
        self.setAttribute(QtCore.Qt.WA_TranslucentBackground)
        self.setAttribute(QtCore.Qt.WA_ShowWithoutActivating)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.lbl = QtWidgets.QLabel()
        lay.addWidget(self.lbl)


# Rètol petit a baix a l'esquerra amb el número de pas, què farà el següent clic i si es
# mou el robot.
class _Hud(_Float):
    def __init__(self, parent):
        super().__init__(parent)
        self.lbl.setStyleSheet(
            f"background: rgba(20,20,22,0.88); color: #d1d1d6; border: 1px solid rgba(255,255,255,0.14);"
            f"border-radius: 10px; padding: 9px 14px; font-family: {FONT_MONO}; font-size: 12px;"
        )

    def say(self, html):
        self.lbl.setText(html)
        self.adjustSize()


# Panell de notes per assajar (tecla N), a dalt a l'esquerra: títol i punts clau del pas
# actual.
class _Notes(_Float):
    def __init__(self, parent):
        super().__init__(parent)
        self.lbl.setWordWrap(True)
        self.lbl.setFixedWidth(430)
        self.lbl.setStyleSheet(
            "background: rgba(12,12,14,0.9); color: #d1d1d6; border: 1px solid rgba(255,255,255,0.16);"
            "border-radius: 12px; padding: 14px 18px; font-size: 14px;"
        )

    def say(self, lines):
        title, points = lines[0], lines[1:]
        html = f"<b style='color:#f5f5f7;font-size:16px'>{title}</b>"
        html += "".join(f"<div style='margin-top:6px'>• {p}</div>" for p in points)
        self.lbl.setText(html)
        self.adjustSize()


# Rètol de dalt de cada pas de l'app (títol i subtítol) que apareix i desapareix
# suaument.
class _Caption(_Float):
    def __init__(self, parent):
        super().__init__(parent)
        self.lbl.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl.setStyleSheet(
            "background: rgba(12,12,14,0.86); color: #f5f5f7; border: 1px solid rgba(255,255,255,0.16);"
            "border-radius: 16px; padding: 14px 30px;"
        )
        self.fx = QtWidgets.QGraphicsOpacityEffect(self.lbl)
        self.lbl.setGraphicsEffect(self.fx)
        self.anim = QtCore.QPropertyAnimation(self.fx, b"opacity", self)
        self.hide_timer = QtCore.QTimer(self)
        self.hide_timer.setSingleShot(True)
        self.hide_timer.timeout.connect(lambda: self._fade(0.0))

    def _fade(self, to):
        self.anim.stop()
        self.anim.setDuration(600)
        self.anim.setStartValue(self.fx.opacity())
        self.anim.setEndValue(to)
        self.anim.start()

    def say(self, title, sub, secs=9.0):
        self.lbl.setText(
            f"<div style='font-size:26px;font-weight:700;letter-spacing:-0.5px'>{title}</div>"
            + (
                f"<div style='font-size:16px;color:#a1a1a6;margin-top:4px'>{sub}</div>"
                if sub
                else ""
            )
        )
        self.adjustSize()
        self.fx.setOpacity(0.0)
        self._fade(1.0)
        self.hide_timer.start(int(secs * 1000))


# Notes per assajar (tecla N): els punts clau de cada pas, sense text per llegir. Les
# claus són l'id de la diapositiva o el nom del pas de l'app (la primera línia és el
# títol).
NOTES = {
    "intro": ["Títol i fil conductor", "Fil conductor (explica-ho en una frase al principi): primer el problema, després per què ho he fet jo, la solució en tres idees, com està fet (cervell, motors i controlador), una demostració en tres passos (planificar, registrar, perforar), què en pensen els especialistes, els resultats i les conclusions.", "Digues: NeuroSpine6 és un robot que ajuda un cirurgià a col·locar cargols a la columna amb molta precisió.", "TFG d'Enginyeria Biomèdica, UdG · Tutor: Dr. Josep Forest"],
    "origen": ["D'on surt la idea", "Digues: sempre m'han fascinat les màquines i els mecanismes, i feia anys que tenia la idea difusa de fer un robot.", "Enginyeria Biomèdica em va donar el per a què: a la medul·la l'error no té marxa enrere.", "Feina a Ressonància Girona (Clínica Girona i Clínica Bofill): cargols desfixats reals. Al quiròfan, amb els robots Mako i Da Vinci, vaig veure que la robòtica quirúrgica funciona, però és tancada i molt cara.", "Per això vaig decidir construir-lo des de zero: només així s'entén de veritat (no per competir amb Medtronic o Zimmer).", "Mako i Da Vinci: robots quirúrgics comercials."],
    "problem": ["Motivació i abast", "Digues: els cargols pediculars són els que fixen la columna; el pedicle (el pont d'os on s'enrosquen) fa menys de 4 mm al tòrax, així que no hi ha marge.", "Xifres: 6–31 % de cargols fora del pedicle a mà alçada · un robot comercial costa 1–1,5 M€ · cap sistema mostra la densitat de l'os on anirà el cargol.", "Què he fet: maquinari i disseny propis · actuadors (motors) comercials, integrats per mi · programari propi, amb IA com a eina (~30 %, annex G) · validació pròpia.", "Pedicle: pont d'os que uneix el cos de la vèrtebra amb l'arc posterior. TAC: escàner de raigs X que dona una imatge 3D de l'os. HU: escala de densitat del TAC (com més baixa, os més fluix)."],
    "proposal": ["Proposta", "Digues: tres idees. 1) Accessible: el disseny i la fabricació són propis. 2) Densitat òssia: mostro la densitat just on mossegarà la rosca del cargol. 3) Criteri humà: el cirurgià guia i el robot només manté la línia.", "Cargol pedicular: s'enrosca pel pedicle per fixar la columna."],
    "arch": ["Arquitectura", "Digues: l'ordre de la cadena és Mac (el cervell: calcula i mostra) → Ventuno Q (una placa que tradueix les ordres) → USB-CAN (el cable que parla amb els motors) → 6 actuadors (motors amb reductor).", "El programa calcula a 100 Hz (100 cops per segon) i envia una posició cada 10 ms.", "Reducció 101:1: el motor fa 101 voltes per cada volta de l'eix. Dona força i precisió, però fa el braç difícil de moure a mà.", "Aturada d'emergència: bolet → contactor (interruptor de potència) → talla els 24 V. No depèn del programari.", "CAN: bus de comunicació industrial de dos fils, robust al soroll."],
    "mando": ["Controlador mestre (mando)", "Digues: és un comandament amb 6 sensors; jo el moc amb la mà i el braç del robot copia el moviment.", "Encoder: sensor que compta quant ha girat un eix. 1200 comptes per volta → 0,092 mm per compte.", "Seguretat: filtre del tremolor de la mà, escalatge (el braç es mou menys que la mà) i límit de velocitat (30 mm/s)."],
    "capcals": ["Capçals", "Digues: són les tres eines que es posen a la punta del braç: bola (42,4 mm), punxó (71,0 mm) i broca (51,6 mm).", "TCP: el punt de l'eina que el robot controla; el programa s'adapta a la mida de cada eina."],
    "live": ["Demostració en directe: tres passos", "Digues: ara es veu l'aplicació real, seguint l'ordre d'una operació.", "1 Planificar: marco on anirà el cargol sobre el TAC. 2 Registrar: dic al robot on és la vèrtebra real. 3 Perforar: el cirurgià guia i el robot manté l'eix.", "Cada clic del comandament fa un pas."],
    "kabsch": ["Registre · Kabsch (3D)", "Digues primer què és el registre: el robot no sap on és la vèrtebra del pacient. El TAC té la seva pròpia vèrtebra virtual, en les seves coordenades. El registre és dir al robot «la vèrtebra del TAC és aquí».", "Com: marco 6 punts a la vèrtebra del TAC i toco els mateixos 6 punts amb la punta del robot. Cada punt té la seva parella (blanc: robot; gris: TAC).", "Pas 1, centrar: es troba el centre de cada grup de punts i es porta el TAC fins que els dos centres coincideixen.", "Pas 2, girar: es busca el gir que fa mínima la distància entre parelles (càlcul SVD). Només es mou i es gira; la vèrtebra no es deforma.", "Final: el número de l'esquerra baixa de més de 100 mm a 0,73 mm (RMSE: l'error típic entre parelles). Les barres estan ampliades ×20.", "Dades reals: vèrtebra T11 d'aquest registre."],
    "icp": ["Registre · ICP (3D)", "Digues: Kabsch només fa servir 6 punts marcats a mà. ICP aprofita una cosa més: els punts que toco han d'estar sobre l'os.", "Cada punt busca el punt més proper de la superfície; es descarta el que queda més lluny (pot ser un error en tocar) i es torna a calcular el moviment. Es repeteix 14 voltes.", "El canvi és de dècimes de mil·límetre: per això hi ha una lupa (×64). Es veu un punt (blanc) separat de la superfície i com es tanca la distància.", "Final: la distància mitjana dels punts a la superfície és de 0,17 mm (a l'inici, 0,27 mm).", "Compte: 0,73 mm (Kabsch) és la distància entre parelles de punts; 0,17 mm (ICP) és la distància a la superfície. Són dues mesures diferents."],
    "clinica": ["Validació clínica", "Digues: vaig validar la idea amb especialistes.", "Hospital Clínic: vaig observar dues pròtesis de genoll amb robot (ROSA i CORI), amb el Dr. Balaguer.", "Dr. Becerra (cirurgià de columna, Hospital Santa Caterina): un robot té més sentit en escoliosi (columna torçada) i cervicals; va valorar la densitat òssia.", "Radiòleg: TAC i no ressonància; la porositat de l'os importa.", "Idea: el cirurgià actua, el robot dona la precisió."],
    "seguiment": ["Seguiment del pacient", "Digues: durant l'operació el pacient respira i la vèrtebra es mou 1,96 ± 1,32 mm de mitjana (memòria).", "Els sistemes comercials segueixen l'os en temps real amb marcadors òptics (boletes reflectores que una càmera d'infrarojos vigila).", "NeuroSpine6 registra una sola vegada. És el que falta per completar el registre (treball futur)."],
    "results": ["Resultats", "Repetibilitat 0,015 mm: si el braç torna al mateix punt, varia només 0,015 mm (10 retorns).", "Postura 0,58 mm (pitjor cas) · eix &lt; 0,01 mm (simulació).", "Registre 1,67 ± 0,78 mm en 12 punts de control (1,32 sense el C3). Aquesta és la precisió real: mesurada en punts que no s'han fet servir per registrar.", "Missatge: el braç no és el factor limitant; ho és el registre. Marge clínic: 1–2 mm."],
    "conclusions": ["Conclusions", "Assolit: braç de 6 eixos, controlador mestre, firmware i comunicacions, cinemàtica i col·lisions, aturada d'emergència.", "Assolit: planificació amb densitat òssia, mode cobot, perforació guiada (sobre model imprès), validació en model 3D, validació clínica, estudi de mercat.", "Parcial: el registre, perquè falta el seguiment en temps real amb marcadors òptics (IR).", "Límits (a dir en veu alta): model imprès, un sol pacient i TAC, registre manual, llindars de densitat sense validar amb pacients."],
    "finale": ["Gràcies", "«Precisió robòtica, criteri humà.»"],
    "Planificació · cargol i 3D": ["Planificació", "Digues: abans d'operar es planifica on anirà cada cargol, sobre el TAC del pacient (una imatge 3D de l'os).", "Un cargol es defineix amb dos clics: l'entrada i la punta."],
    "Pla axial": ["Pla axial", "Digues: és el tall horitzontal del cos (com tallar-lo en rodanxes). Aquí es planifica el cargol."],
    "Pla sagital": ["Pla sagital", "Digues: és el tall de costat. Tall exacte: cada pla mostra només el que travessa el cargol."],
    "Pla coronal": ["Pla coronal", "Digues: és el tall de front. És el mateix cargol, vist des d'un altre costat."],
    "Mapa d'os": ["Mapa d'os", "Blanc: el cargol hi cap amb 0,5 mm d'os al voltant · vermell: os porós (&lt; 180 HU).", "Densitat: HU just on mossega la rosca, amb dos cercles (75 % i 95 % del radi), 24 punts per cercle, cada 0,5 mm.", "Llindar de Pickhardt: per sota de 110 HU, l'os és probablement osteoporòtic (fràgil)."],
    "Medul·la": ["Medul·la", "Digues: la medul·la és el cordó de nervis dins la columna. El programa la mostra en 2D i en 3D perquè el cargol no hi arribi."],
    "3D en primer pla": ["Cargol en 3D", "Digues: el cargol té cap, cos roscat i punta; així el cirurgià el veu tal com és."],
    "Talls inclinats · vèrtebra recta": ["Talls inclinats", "Digues: en una escoliosi (columna torçada) les vèrtebres estan girades respecte del TAC. Es gira el pla fins que la vèrtebra queda recta en els tres talls (aquí, L1, 49°)."],
    "Límits · on pot passar el cargol": ["Límits", "Digues: són zones de seguretat. Turquesa: per on pot passar l'eix del cargol · blanc: l'os."],
    "Barra · alineació dels cargols": ["Alineació per a la varilla", "Digues: la varilla uneix els cargols. El programa proposa moure'ls una mica perquè els caps quedin alineats i la varilla encaixi.", "El cirurgià accepta o descarta la proposta. Resultat de la memòria: −91 % de desalineació a la dreta, −85 % a l'esquerra."],
    "Registre · punts": ["Registre", "Digues: el robot no sap on és la vèrtebra real. Marco punts a la vèrtebra del TAC i els toco amb el robot; el programa en treu la correspondència.", "Ara es veu a l'aplicació; a la següent diapositiva, en 3D."],
    "Registre · resultat": ["Resultat del registre", "L'aplicació mostra 0,73 mm (Kabsch: distància entre parelles) i 0,17 mm (ICP: distància a la superfície).", "Cap dels dos és la precisió real: els dos s'han mesurat sobre els mateixos punts.", "Precisió real: 1,67 ± 0,78 mm en punts de control. RMSE: l'error típic (arrel de la mitjana dels quadrats)."],
    "Aplicar el registre al robot": ["Aplicar al robot", "Digues: amb el registre fet, la vèrtebra i el cargol passen al sistema de coordenades del robot. Ara el robot sap on són."],
    "Connectar els motors": ["Connexió", "Digues: connecto els motors. Es llegeix la posició real de cada eix i es mou a 20°/s (lent i segur)."],
    "FK · cada articulació, una a una": ["Cinemàtica directa (FK)", "Digues: la cinemàtica directa respon «si els motors estan en aquests angles, on queda la punta?». Ho calcula el programa a partir de la geometria del braç.", "Es veu movent una articulació (un eix) cada cop."],
    "IK6 · marc Món": ["Cinemàtica inversa (IK6) · marc món", "Digues: la inversa és la pregunta contrària: «vull la punta aquí, quins angles ha de tenir cada motor?». No té fórmula directa: el programa s'hi acosta a petits passos, 100 cops per segon.", "IK6: els 6 eixos col·laboren per posar la punta (posició i orientació). Marc món: els moviments són respecte de la base del robot."],
    "IK6 · marc TCP": ["Cinemàtica inversa · marc eina", "Digues: ara els moviments són respecte de l'eina (per exemple, «endavant» vol dir cap a on mira la broca)."],
    "Col·lisions · el robot s'atura sol": ["Col·lisions", "Digues: el programa vigila que cap tros del braç s'acosti massa a un altre. Amb 5 mm de marge, el robot s'atura sol i les peces es pinten de vermell."],
    "Hand-guide · mou el braç amb la mà": ["Hand-guide (guiat a mà)", "Digues: amb la reducció 101:1, moure el braç a mà és gairebé impossible. El robot calcula el seu propi pes i el compensa; així es pot guiar amb la mà com si no pesés.", "Corrent: la força de cada motor. El gràfic mostra el corrent de cada motor."],
    "Mode Mando · el braç copia el mando": ["Mode mando", "Digues: teleoperació: moc el controlador mestre amb la mà i el braç del robot copia el moviment, amb filtre i límit de velocitat."],
    "IK6 · cargol i vector": ["Trajectòria", "Digues: es calcula la línia del cargol planificat (el seu vector) i es posa la punta alineada amb ella."],
    "Approach": ["Approach (aproximació)", "Digues: el robot va sol fins a 1 cm de l'entrada del cargol, alineat amb l'eix, a 20°/s."],
    "IK5 · eix bloquejat": ["IK5 · eix bloquejat", "Digues: a IK5 es bloqueja l'eix del cargol. A partir d'aquí la broca només pot avançar o retrocedir per aquesta recta, no pot sortir-se'n."],
    "Slider fins a l'entrada": ["Apropament", "Digues: amb el lliscador (un control a la pantalla) s'apropa la broca fins a l'entrada de l'os, pel mateix eix."],
    "Broca J6 · 630 mA": ["Broca (J6)", "Digues: J6 és el sisè eix, el que gira la broca. Es controla pel corrent (630 mA), que és la força del motor."],
    "Mando ON · perfores tu": ["Perforació guiada", "Digues: avanço jo amb el mando, com ho faria el cirurgià, i el robot només manté la direcció.", "Seguretat: el moviment del mando es multiplica per 0,5, ≤ 3 mm/s, sempre per l'eix del cargol i amb un límit d'1 mm per davant de la broca."],
    "Mando OFF · broca aturada": ["Aturada", "Digues: sense el mando, la broca s'atura. No es mou si no la guia el cirurgià."],
    "Retirada pel mateix eix": ["Retirada", "Digues: la broca surt pel mateix camí per on ha entrat."],
    "Home": ["Home", "Digues: el braç torna a la posició inicial a 20°/s."],
    "Motors en repòs · el braç queda sense força": ["Repòs", "Digues: es posen els motors en RESET: el braç queda sense força i es pot moure a mà sense risc."],
}


# Corba suau de 0 a 1 (mitja cosinus) per als moviments d'anada.
def _smooth(f):
    return 0.5 - 0.5 * np.cos(np.pi * f)


# Controlador de la presentació. La presentació és una llista de passos (_script): els
# que són diapositives (es veuen a l'overlay HTML) i els que fan alguna cosa a l'app
# (a_*: canviar de pantalla, fer clics als botons, moure el robot, moure la càmera). Amb
# el comandament (AvPàg, RePàg, fletxes, espai) es va endavant o enrere; amb un número i
# Enter se salta a un pas; Esc fa pausa; S salta l'animació; R repeteix el pas; F activa
# el mode ràpid; H amaga el rètol d'avall; C amaga els títols. Amb --simulacio no es
# connecten els motors i es poden accelerar els moviments. Amb robot real, els passos
# que mouen el robot no es poden saltar.
class Presentation(QtCore.QObject):
    NEXT_KEYS = {
        QtCore.Qt.Key_PageDown,
        QtCore.Qt.Key_Right,
        QtCore.Qt.Key_Down,
        QtCore.Qt.Key_Space,
    }
    PREV_KEYS = {
        QtCore.Qt.Key_PageUp,
        QtCore.Qt.Key_Left,
        QtCore.Qt.Key_Up,
        QtCore.Qt.Key_Backspace,
    }

    def __init__(self, win, deck_path, simulation=False):
        super().__init__(win)
        self.win = win
        self.sim = simulation
        self.deck_path = deck_path
        self.overlay = None
        self.hud = None
        self.paused = False
        self.hud_on = True
        self.notes = None
        self.notes_on = False
        self.i = -1
        self._anim = None
        self._anim_finish = None
        self._focus = None
        self._anim_skip = False
        self._done = set()
        self._goto = ""
        self._goto_t = 0.0
        self.fast = False
        self._quick = None
        self._pending = False
        self._axis_saved = None
        self._wait = None
        self._wait_t = 0.0
        self._failed = None
        self._ambient = None
        self.caption = None
        self.cap_on = True
        self.steps = self._script()

    # Llista dels passos, en ordre. Cada pas d'app té un nom, la funció que
    # l'executa, el títol i subtítol que es mostra, si mou el robot (motion), una funció
    # que diu si encara s'està acabant (wait), si ha de conservar la càmera del pas
    # anterior (keep) i si és una demo que es pot saltar en mode ràpid (demo).
    def _script(self):
        S = lambda sid: {"kind": "slide", "id": sid}

        def A(label, fn, cap=None, motion=False, wait=None, keep=False, demo=False):
            return {
                "kind": "app",
                "label": label,
                "fn": fn,
                "cap": cap,
                "motion": motion,
                "wait": wait,
                "keep": keep,
                "demo": demo,
            }

        moving = self._motion_busy
        anim = lambda: self._anim is not None
        return [
            S("intro"),
            S("origen"),
            S("problem"),
            S("proposal"),
            S("arch"),
            S("mando"),
            S("capcals"),
            S("live"),
            A(
                "Planificació · cargol i 3D",
                self.a_planning,
                ("Planificació", "Cas real d'escoliosi"),
            ),
            A(
                "Pla axial",
                self.a_sweep_ax,
                ("Pla axial", "On es planifica el cargol"),
                wait=anim,
                keep=True,
            ),
            A(
                "Pla sagital",
                self.a_sweep_sag,
                ("Pla sagital", "Tall exacte del cargol"),
                wait=anim,
                keep=True,
            ),
            A(
                "Pla coronal",
                self.a_sweep_cor,
                ("Pla coronal", "Tall exacte del cargol"),
                wait=anim,
                keep=True,
            ),
            A(
                "Mapa d'os",
                self.a_bonemap,
                ("Mapa d'os", "Blanc: hi cap · Vermell: os porós < 180 HU"),
                keep=True,
            ),
            A("Medul·la", self.a_medula, ("Medul·la", "En 2D i en 3D"), keep=True),
            A("3D en primer pla", self.a_closeup, ("Cargol", "Cap · cos roscat · punta")),
            A(
                "Talls inclinats · vèrtebra recta",
                self.a_tilt,
                ("Talls inclinats", "La vèrtebra recta, encara que la columna no ho sigui"),
                wait=anim,
            ),
            A(
                "Límits · on pot passar el cargol",
                self.a_limits,
                ("Límits de seguretat", "Blanc: l'os · Turquesa: per on pot passar l'eix"),
                wait=anim,
            ),
            A(
                "Barra · alineació dels cargols",
                self.a_rod,
                ("Alineació per a la barra", "Proposta · el cirurgià decideix"),
            ),
            A(
                "Registre · punts",
                self.a_registration,
                ("Registre", "Dir al robot on és la vèrtebra real"),
            ),
            S("kabsch"),
            S("icp"),
            A("Registre · resultat", self.a_reg_calc, ("Kabsch + ICP", "Error dels punts")),
            A(
                "Aplicar el registre al robot",
                self.a_apply,
                ("Escena registrada", "Vèrtebra i cargol al marc del robot"),
            ),
            A(
                "Connectar els motors",
                self.a_connect,
                ("Connexió", "Posició real · 20°/s"),
                motion=True,
                wait=moving,
            ),
            A(
                "FK · cada articulació, una a una",
                self.a_fk,
                ("Cinemàtica directa (FK)", "Angles dels motors → on queda la punta"),
                motion=True,
                wait=anim,
                demo=True,
            ),
            A(
                "IK6 · marc Món",
                self.a_ik6_world,
                ("Cinemàtica inversa (IK6)", "Dic on vull la punta i el programa troba els angles"),
                motion=True,
                wait=anim,
                demo=True,
            ),
            A(
                "IK6 · marc TCP",
                self.a_ik6_tcp,
                ("Cinemàtica inversa · eina", "Els moviments són respecte de l'eina"),
                motion=True,
                wait=anim,
                demo=True,
            ),
            A(
                "Col·lisions · el robot s'atura sol",
                self.a_collisions,
                ("Col·lisions", "Marge de 5 mm · s'atura en detectar-la"),
                motion=True,
                wait=anim,
                demo=True,
            ),
            A(
                "Hand-guide · mou el braç amb la mà",
                self.a_handguide,
                ("Guiat a mà (hand-guide)", "El braç compensa el seu pes i es mou amb la mà"),
                motion=True,
            ),
            A(
                "Mode Mando · el braç copia el mando",
                self.a_mando_mode,
                ("Mode mando", "El braç copia el controlador mestre"),
                motion=True,
            ),
            A(
                "IK6 · cargol i vector",
                self.a_ik6,
                ("Trajectòria", "La línia del cargol planificat"),
                motion=True,
                wait=moving,
            ),
            A(
                "Approach",
                self.a_approach,
                ("Aproximació (approach)", "Fins a 1 cm de l'entrada · 20°/s"),
                motion=True,
                wait=moving,
            ),
            A("IK5 · eix bloquejat", self.a_ik5, ("IK5 · eix bloquejat", "La broca només avança o retrocedeix pel cargol")),
            A(
                "Slider fins a l'entrada",
                self.a_slider_entry,
                ("Apropament", "Fins a l'entrada de l'os"),
                motion=True,
                wait=moving,
            ),
            A("Broca J6 · 630 mA", self.a_drill_on, ("Broca", "J6 · 630 mA")),
            A(
                "Mando ON · perfores tu",
                self.a_mando_on,
                ("Perforació guiada", "El mando fa avançar la broca · ≤ 3 mm/s · pel mateix eix"),
                motion=True,
            ),
            A("Mando OFF · broca aturada", self.a_mando_off, ("Aturada", ""), keep=True),
            A(
                "Retirada pel mateix eix",
                self.a_retract,
                ("Retirada", "Pel mateix eix"),
                motion=True,
                wait=moving,
            ),
            A("Home", self.a_home, ("Home", "20°/s"), motion=True, wait=moving),
            A(
                "Motors en repòs · el braç queda sense força",
                self.a_rest,
                ("Repòs", "Motors en RESET"),
            ),
            S("clinica"),
            S("seguiment"),
            S("results"),
            S("conclusions"),
            S("finale"),
        ]

    # Comprova que existeix la presentació, prepara les pantalles, crea l'overlay, el
    # rètol i els títols, comença a escoltar les tecles i engega un temporitzador de 100
    # ms.
    def start(self):
        if not os.path.exists(self.deck_path):
            QtWidgets.QMessageBox.warning(
                self.win, "Presentació", f"No es troba la presentació:\n{self.deck_path}"
            )
            return
        self._prewarm()
        self.overlay = _Overlay(self.win, self.deck_path)
        self.hud = _Hud(self.win)
        self.caption = _Caption(self.win)
        self.notes = _Notes(self.win)
        self.win.installEventFilter(self)
        QtWidgets.QApplication.instance().installEventFilter(self)
        self._sync_geometry()
        self.overlay.show()
        self.overlay.raise_()
        self.i = 0
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(100)
        self._refresh_hud()
        print("[presentacio] llesta" + (" (simulació: motors desactivats)" if self.sim else ""))

    # Espera uns segons però deixant que la interfície es continuï actualitzant.
    def _pump(self, s):
        t = time.monotonic() + s
        while time.monotonic() < t:
            QtWidgets.QApplication.processEvents()
            time.sleep(0.01)

    # Abans de començar, es visiten les pantalles de planificació, registre i robot
    # perquè es creïn, i a la planificació es genera el 3D i es prova la proposta de la
    # barra (que després es descarta). Així la presentació no es queda esperant.
    def _prewarm(self):
        for name in ("planning", "registration", "robot"):
            try:
                self.win._switch_workspace(name)
                self._pump(0.5)
                if name == "planning":
                    pw = self._pw()
                    if hasattr(pw, "is_3d_loaded") and not pw.is_3d_loaded:
                        pw._generate_3d()
                    try:
                        pw._propose_rod()
                        pw._discard_rod()
                    except Exception as e:
                        print(f"[presentacio] barra: {e}")
            except Exception as e:
                print(f"[presentacio] no s'ha pogut preparar '{name}': {e}")
        if not hasattr(self._pw(), "cargols"):
            print(
                "[presentacio] AVÍS: la Planificació no s'ha carregat (mira l'error a la pantalla Planificació)"
            )

    # Accés a la pantalla de planificació i a la de registre (el seu contingut, si en té).
    def _pw(self):
        ws = self.win._workspaces.get("planning")
        return getattr(ws, "widget", None) or ws

    def _rg(self):
        ws = self.win._workspaces.get("registration")
        return getattr(ws, "widget", None) or ws

    # Vista de la càmera de la pantalla de registre (3D de la vèrtebra) en aquest moment:
    # direcció des d'on es mira, vertical, distància (m), obertura, lloc i mida de la vista
    # dins la finestra (fraccions), i punt que mira (mm). La presentació la fa servir perquè
    # el 3D de Kabsch comenci amb la vèrtebra igual que a l'app i la transició sigui contínua.
    def _app_view(self):
        rg = self._rg()
        pl = rg.plotter
        cam = pl.renderer.GetActiveCamera()
        pos = np.array(cam.GetPosition(), dtype=float)
        foc = np.array(cam.GetFocalPoint(), dtype=float)
        up = np.array(cam.GetViewUp(), dtype=float)
        d = pos - foc
        dist = float(np.linalg.norm(d))
        w = pl.interactor
        tl = w.mapTo(self.win, QtCore.QPoint(0, 0))
        W, H = float(self.win.width()), float(self.win.height())
        return {
            "d": (d / dist).tolist(),
            "up": (up / np.linalg.norm(up)).tolist(),
            "dist": dist / 1000.0,
            "fov": float(cam.GetViewAngle()),
            "vx": (tl.x() + w.width() / 2.0) / W,
            "vy": (tl.y() + w.height() / 2.0) / H,
            "hv": w.height() / H,
            "focal": foc.tolist(),
        }

    # Accés a la pantalla del robot.
    def _rw(self):
        return self.win._workspaces.get("robot")

    # Accés al visor del robot.
    def _viewer(self):
        rw = self._rw()
        return rw.get_viewer() if rw is not None else None

    # Col·loca l'overlay, el rètol i els títols damunt de la finestra de l'app segons la
    # seva posició i mida actuals.
    def _sync_geometry(self):
        g = self.win.geometry()
        if self.overlay is not None:
            self.overlay.setGeometry(g)
        if self.hud is not None:
            self.hud.adjustSize()
            self.hud.move(g.x() + 18, g.y() + g.height() - self.hud.height() - 18)
        if self.notes is not None:
            self.notes.adjustSize()
            self.notes.move(g.x() + 18, g.y() + 70)
        if self.caption is not None:
            self.caption.adjustSize()
            self.caption.move(
                g.x() + (g.width() - self.caption.width()) // 2,
                g.y() + g.height() - self.caption.height() - 92,
            )

    # Intercepta les tecles de tota l'app: números més Enter per saltar a un pas, Esc
    # per fer pausa, fletxes, AvPàg, espai i retrocés per anar endavant o enrere, S, R,
    # F, H, N i C. També segueix els moviments de la finestra.
    def eventFilter(self, obj, ev):
        t = ev.type()
        if obj is self.win and t in (
            QtCore.QEvent.Move,
            QtCore.QEvent.Resize,
            QtCore.QEvent.WindowStateChange,
        ):
            QtCore.QTimer.singleShot(0, self._sync_geometry)
            return False
        if (
            t == QtCore.QEvent.ShortcutOverride
            and not self.paused
            and (
                QtCore.Qt.Key_0 <= ev.key() <= QtCore.Qt.Key_9
                or (self._goto and ev.key() in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter))
            )
        ):
            ev.accept()
            return True
        if t == QtCore.QEvent.KeyPress and not ev.isAutoRepeat():
            k = ev.key()
            if not self.paused and QtCore.Qt.Key_0 <= k <= QtCore.Qt.Key_9:
                if time.monotonic() - self._goto_t > 4.0:
                    self._goto = ""
                self._goto = (self._goto + chr(k))[-3:]
                self._goto_t = time.monotonic()
                self._refresh_hud(f"anar al pas {self._goto} · Enter per saltar-hi")
                return True
            if not self.paused and self._goto and k in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
                n, self._goto = int(self._goto), ""
                self.goto(n)
                return True
            if k == QtCore.Qt.Key_Escape and self._goto:
                self._goto = ""
                self._refresh_hud()
                return True
            if k == QtCore.Qt.Key_Escape:
                self.paused = not self.paused
                self._refresh_hud()
                return True
            if self.paused:
                return False
            if k in self.NEXT_KEYS:
                if ev.modifiers() & QtCore.Qt.ShiftModifier:
                    self._skip()
                    self.next(quick=True)
                else:
                    self.next()
                return True
            if k == QtCore.Qt.Key_S:
                self._skip()
                return True
            if k == QtCore.Qt.Key_R:
                self.repeat()
                return True
            if k == QtCore.Qt.Key_F:
                self._set_fast(not self.fast)
                return True
            if k in self.PREV_KEYS:
                self.prev()
                return True
            if k == QtCore.Qt.Key_H:
                self.hud_on = not self.hud_on
                self._refresh_hud()
                return True
            if k == QtCore.Qt.Key_N:
                self.notes_on = not self.notes_on
                self._refresh_notes()
                return True
            if k == QtCore.Qt.Key_C:
                self.cap_on = not self.cap_on
                if not self.cap_on and self.caption is not None:
                    self.caption.hide()
                return True
        return False

    # Diu si hi ha un pas encara en curs.
    def _busy(self):
        return self._wait is not None

    # El mòdul viewer_cobot, carregat per la pantalla del robot.
    def _vmod(self):
        return sys.modules.get("viewer_cobot")

    # Mode ràpid: només en simulació, accelera l'avanç per l'eix.
    def _set_fast(self, on):
        self.fast = on
        mod = self._vmod()
        if self.sim and mod is not None:
            if on and self._axis_saved is None:
                self._axis_saved = (mod.AXIS_MAX_SPEED, mod.AXIS_MAX_LEAD)
                mod.AXIS_MAX_SPEED, mod.AXIS_MAX_LEAD = 0.02, 0.01
            elif not on and self._axis_saved is not None:
                mod.AXIS_MAX_SPEED, mod.AXIS_MAX_LEAD = self._axis_saved
                self._axis_saved = None
        print(f"[presentacio] mode ràpid {'ON' if on else 'OFF'}")
        self._refresh_hud()

    # En simulació, accelera els moviments lents (Home, approach, lliscador) perquè la
    # demostració no esperi.
    def _boost(self, hard=False):
        v, mod = self._viewer(), self._vmod()
        if not self.sim or v is None or mod is None:
            return
        if getattr(v, "_homing_goal", None) is not None:
            v._homing_speed = max(
                getattr(v, "_homing_speed", 0.0), mod.HOME_JOINT_SPEED * (40.0 if hard else 8.0)
            )
        if (
            hard
            and getattr(self._rw(), "_slider_goal_mm", None) is not None
            and self._axis_saved is None
        ):
            saved = (mod.AXIS_MAX_SPEED, mod.AXIS_MAX_LEAD)
            mod.AXIS_MAX_SPEED, mod.AXIS_MAX_LEAD = 0.05, 0.02

            def restore():
                if self._axis_saved is None:
                    mod.AXIS_MAX_SPEED, mod.AXIS_MAX_LEAD = saved

            QtCore.QTimer.singleShot(2500, restore)

    # Acaba l'animació en curs. Amb el robot real, els moviments no es poden saltar.
    def _skip(self):
        step = self.steps[self.i] if 0 <= self.i < len(self.steps) else None
        if step is not None and step["kind"] == "app" and step["motion"] and not self.sim:
            self._refresh_hud("amb el robot real els moviments no es poden saltar")
            return
        for _ in range(8):
            f = self._anim_finish
            if f is None:
                break
            try:
                with _silent_dialogs():
                    f()
            except Exception as e:
                print(f"[presentacio] no s'ha pogut acabar l'animació: {e}")
                self._anim_finish = None
                self._anim = None
        self._boost(hard=True)
        self._refresh_hud()

    # Pas següent. Si encara es fa un pas, primer s'acaba; si és una diapositiva, la
    # mostra; si no, l'executa.
    def next(self, quick=False):
        if self.i + 1 >= len(self.steps):
            return
        quick = quick or self.fast
        if self.i + 1 >= len(self.steps):
            return
        if self._busy():
            cur = self.steps[self.i]
            if cur["kind"] == "app" and cur["motion"] and not self.sim:
                if self._anim_finish is not None and getattr(self, "_anim_skip", False):
                    self._anim_finish()
                    self._refresh_hud("tornant a la posició inicial · torna a prémer quan acabi")
                else:
                    self._refresh_hud("esperant que el robot acabi el moviment")
                return
            self._skip()
            try:
                still = self._wait()
            except Exception:
                still = False
            if still:
                self._pending = True
                self._refresh_hud("acabant el pas actual…")
                return
            self._wait = None
        nxt = self.steps[self.i + 1]
        if nxt["kind"] == "app" and self._failed == self.i + 1:
            self._failed = None
            self.i += 1
            self._done.add(self.i)
            print(f"[presentacio] pas saltat: {nxt['label']}")
            self._refresh_hud("pas saltat")
            return
        if nxt["kind"] == "slide":
            self._show_slide(nxt["id"])
            self.i += 1
        else:
            self._run_app_step(self.i + 1, quick)
        self._refresh_hud()

    # Repeteix el pas actual.
    def repeat(self):
        if 0 <= self.i < len(self.steps):
            print(f"[presentacio] repeteix el pas {self.i + 1}")
            self.goto(self.i + 1)

    # Salta a un pas qualsevol.
    def goto(self, n):
        idx = max(0, min(len(self.steps) - 1, n - 1))
        cur = self.steps[self.i] if 0 <= self.i < len(self.steps) else None
        if (
            self._busy()
            and cur is not None
            and cur["kind"] == "app"
            and cur["motion"]
            and not self.sim
        ):
            self._refresh_hud("espera que el robot acabi el moviment")
            return
        self._skip()
        self._wait = None
        self._pending = False
        self._failed = None
        st = self.steps[idx]
        if st["kind"] == "slide":
            self.i = idx
            self._show_slide(st["id"])
            self._refresh_hud()
        else:
            self.i = idx - 1
            self._done.discard(idx)
            self._run_app_step(idx)
            self._refresh_hud()
        print(f"[presentacio] salt al pas {idx + 1}: {st.get('id') or st.get('label')}")

    # Pas anterior; amb el robot real se salten els passos que mouen el robot.
    def prev(self):
        if self.i <= 0:
            return
        cur = self.steps[self.i]
        if self._busy() and cur["kind"] == "app" and cur["motion"] and not self.sim:
            self._refresh_hud("espera que el robot acabi el moviment per tornar enrere")
            return
        j = self.i - 1
        while j > 0 and self.steps[j]["kind"] == "app" and self.steps[j]["motion"] and not self.sim:
            j -= 1
        self._pending = False
        self.goto(j + 1)

    # Abans de cada pas, deixa la planificació neta: atura animacions, torna a la vista
    # normal (sense límits, ni vista inclinada), esborra la proposta de la barra.
    def _clean_planning(self):
        a = self._anim
        if a is not None and self._anim_finish is None:
            try:
                a.stop()
            except Exception:
                pass
            self._anim = None
        tm = getattr(self, "_tilt_timer", None)
        if tm is not None:
            tm.stop()
            self._tilt_timer = None
            if self._anim is tm:
                self._anim = None
                self._anim_finish = None
        self._focus = None
        try:
            pw = self._pw()
            if pw is not None and getattr(pw, "show_limits", False):
                pw.limits_3d = True
                pw.btn_limits.click()
            elif pw is not None:
                pw.limits_3d = True
            if pw is not None and getattr(pw, "vert_view", False):
                pw.set_vertebra_view(False)
            if pw is not None and getattr(pw, "_rod_prop", None) is not None:
                pw._discard_rod()
            elif pw is not None and getattr(pw, "_rod_actors", None):
                pw._clear_rod_actors()
        except Exception as e:
            print(f"[presentacio] neteja planificació: {e}")

    # Mostra una diapositiva de l'HTML: amaga els títols, atura la càmera animada i
    # envia l'ordre a la presentació.
    def _show_slide(self, sid):
        ov = self.overlay
        self._clean_planning()
        self._stop_ambient()
        if self.caption is not None:
            self.caption.hide()
        if not ov.isVisible():
            if sid == "kabsch":
                try:
                    ov.js(f"NS.setView({json.dumps(self._app_view())});")
                except Exception as e:
                    print(f"[presentacio] vista de l'app no disponible: {e}")
            ov.js(f"NS.go('{sid}'); NS.fadeOut(true);")
            self._sync_geometry()
            ov.show()
            ov.raise_()
            QtCore.QTimer.singleShot(60, lambda: ov.js("NS.fadeIn();"))
        else:
            ov.js(f"NS.go('{sid}');")

    # Executa un pas de l'app. Si l'overlay és visible, es fa un esvaïment, s'amaga i
    # després s'executa. Si el pas falla, es marca i el següent clic el salta. Si té
    # títol, el mostra.
    def _run_app_step(self, idx, quick=False):
        step = self.steps[idx]
        ov = self.overlay

        def run():
            self._clean_planning()
            self._vertebra_alpha(1.0)
            if not step.get("keep"):
                self._stop_ambient()
            try:
                if quick and step.get("demo"):
                    print(f"[presentacio] ràpid: demo saltada ({step['label']})")
                else:
                    with _silent_dialogs():
                        step["fn"]()
            except Exception as e:
                print(f"[presentacio] error a '{step['label']}': {e}")
                self._failed = idx
                self._refresh_hud(f"error: {e} · torna a prémer per saltar-lo")
                return
            self._failed = None
            self.i = idx
            self._done.add(idx)
            if step.get("cap") and self.cap_on and self.caption is not None:
                self.caption.say(*step["cap"])
                self._sync_geometry()
                self.caption.show()
                self.caption.raise_()
            if step["wait"] is not None:
                self._wait = step["wait"]
                self._wait_t = time.monotonic()
            self._refresh_hud()
            self._quick = idx if quick else None
            if quick:
                QtCore.QTimer.singleShot(350, self._skip)

        if ov.isVisible():
            ov.js("NS.fadeOut();")
            QtCore.QTimer.singleShot(
                300 if quick else 950, lambda: (ov.hide(), self.win.activateWindow(), run())
            )
        else:
            run()

    # Cada 100 ms: accelera si cal, mira si el pas ha acabat i, si l'usuari ja ha
    # demanat el següent mentre s'acabava, el llança.
    def _tick(self):
        if self.fast:
            self._boost()
        if self._quick is not None and self._quick == self.i and self._anim_finish is not None:
            self._skip()
        if self._wait is not None:
            try:
                still = self._wait()
            except Exception:
                still = False
            if not still or time.monotonic() - self._wait_t > 60:
                self._wait = None
                if self._pending:
                    self._pending = False
                    QtCore.QTimer.singleShot(0, self.next)
            elif self._pending:
                self._boost(hard=True)
            self._refresh_hud()

    # Actualitza el rètol: número de pas, què vindrà, si mou el robot, pausa, simulació
    # i mode ràpid.
    def _refresh_hud(self, msg=None):
        self._refresh_notes()
        if self.hud is None:
            return
        if not self.hud_on:
            self.hud.hide()
            return
        n = len(self.steps)
        nxt = self.steps[self.i + 1] if self.i + 1 < n else None
        if nxt is None:
            what = "final"
        elif nxt["kind"] == "slide":
            what = "diapositiva"
        else:
            what = nxt["label"] + (
                "  <span style='color:#f5f5f7'>● mou el robot</span>" if nxt["motion"] else ""
            )
        state = (
            "<span style='color:#f5f5f7'>PAUSA · Esc per continuar</span>"
            if self.paused
            else ("<span style='color:#a1a1a6'>en curs…</span>" if self._busy() else "")
        )
        sim = ("  <span style='color:#8e8e93'>[simulació]</span>" if self.sim else "") + (
            "  <span style='color:#f5f5f7'>[ràpid]</span>" if self.fast else ""
        )
        extra = f"<br><span style='color:#f5f5f7'>{msg}</span>" if msg else ""
        self.hud.say(
            f"<b style='color:#f5f5f7'>{self.i + 1}/{n}</b>  següent: {what}  {state}{sim}{extra}"
        )
        self._sync_geometry()
        self.hud.show()
        self.hud.raise_()
        if (
            self.caption is not None
            and self.caption.isVisible()
            and self.caption.hide_timer.isActive()
        ):
            self.caption.raise_()

    # Mostra o amaga el panell de notes (tecla N) amb els punts del pas actual.
    def _refresh_notes(self):
        if self.notes is None:
            return
        st = self.steps[self.i] if 0 <= self.i < len(self.steps) else None
        key = None if st is None else (st["id"] if st["kind"] == "slide" else st["label"])
        lines = NOTES.get(key)
        if not self.notes_on or not lines:
            self.notes.hide()
            return
        self.notes.say(lines)
        self._sync_geometry()
        self.notes.show()
        self.notes.raise_()

    # Diu si el robot encara es mou (Home, approach o lliscador).
    def _motion_busy(self):
        v, rw = self._viewer(), self._rw()
        if v is None:
            return False
        return (
            getattr(v, "_homing_goal", None) is not None
            or getattr(v, "_slow_until_reached", False)
            or getattr(rw, "_slider_goal_mm", None) is not None
        )

    # Atura el moviment de càmera del pas anterior.
    def _stop_ambient(self):
        if self._ambient is not None:
            self._ambient.stop()
            self._ambient = None

    # Corba d'entrada i sortida suaus (de 0 a 1).
    @staticmethod
    def _ease(x):
        x = min(1.0, max(0.0, x))
        return x * x * (3.0 - 2.0 * x)

    # Posició de la càmera donat un punt focal, una distància i dos angles.
    @staticmethod
    def _sph(foc, dist, az, el):
        az, el = np.radians(az), np.radians(el)
        return np.asarray(foc, dtype=float) + dist * np.array(
            [np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)]
        )

    # Els dos angles (azimut i elevació) d'una direcció.
    @staticmethod
    def _angles(d):
        d = np.asarray(d, dtype=float)
        d = d / max(np.linalg.norm(d), 1e-9)
        return float(np.degrees(np.arctan2(d[1], d[0]))), float(
            np.degrees(np.arcsin(np.clip(d[2], -1, 1)))
        )

    # Mou la càmera d'un visor seguint una funció del temps (una posició i un punt on
    # mirar), amb una aproximació suau. S'executa a 33 Hz fins que es cridi un altre
    # pas.
    def _shot(self, plotter, fn, rate=1.7):
        self._stop_ambient()
        pos = plotter.camera_position
        cam = [np.asarray(pos[0], dtype=float), np.asarray(pos[1], dtype=float)]
        t0 = time.monotonic()
        last = [t0]
        timer = QtCore.QTimer(self)

        def tick():
            now = time.monotonic()
            dt = min(0.1, now - last[0])
            last[0] = now
            try:
                eye, foc = fn(now - t0)
            except Exception:
                return
            k = 1.0 - np.exp(-dt * rate)
            cam[0] += (np.asarray(eye, dtype=float) - cam[0]) * k
            cam[1] += (np.asarray(foc, dtype=float) - cam[1]) * k
            try:
                plotter.camera_position = [tuple(cam[0]), tuple(cam[1]), (0.0, 0.0, 1.0)]
                plotter.render()
            except Exception:
                timer.stop()

        timer.timeout.connect(tick)
        timer.start(30)
        self._ambient = timer

    # Quin cargol es fa servir de demostració: el toràcic o lumbar més baix.
    @staticmethod
    def _demo_idx(pw):
        from .cargols_store import CERVICAL_Z_MM

        rob = [i for i, cg in enumerate(pw.cargols) if pw._screw_mm(cg)[0][2] < CERVICAL_Z_MM]
        if not rob:
            raise RuntimeError("no hi ha cap cargol toràcic o lumbar")
        return min(rob, key=lambda i: pw._screw_mm(pw.cargols[i])[0][2])

    # La fila d'aquest cargol a la llista del robot.
    def _demo_row(self, rw):
        from .cargols_store import cargol_nom

        pw = self._pw()
        nom = cargol_nom(pw.cargols[self._demo_idx(pw)])
        for k, s in enumerate(getattr(rw, "_reg_screws_m", None) or []):
            if nom and s.get("name") == nom:
                return k
        return 0

    # Centre del cargol de la demo, en índexs del TAC.
    def _screw_center(self, pw):
        cg = pw.cargols[self._focus if self._focus is not None else self._demo_idx(pw)]
        mx = (cg["p0"][0] + cg["p1"][0]) / 2
        my = (cg["p0"][1] + cg["p1"][1]) / 2
        return cg, mx, my, int(cg["z_p0"])

    # El mateix en mil·límetres.
    def _screw_world(self, pw):
        cg, mx, my, z = self._screw_center(pw)
        return pw.origin + np.array([mx * pw.spacing[0], my * pw.spacing[1], z * pw.spacing[2]])

    # Fa zoom als tres talls al voltant del cargol.
    def _zoom(self, pw):
        cg, mx, my, z = self._screw_center(pw)
        zf = pw.Z - 1 - z
        pw.view_ax.vb.setRange(xRange=(mx - 85, mx + 85), yRange=(my - 75, my + 75), padding=0)
        pw.view_sag.vb.setRange(xRange=(my - 75, my + 75), yRange=(zf - 75, zf + 75), padding=0)
        pw.view_cor.vb.setRange(xRange=(mx - 85, mx + 85), yRange=(zf - 75, zf + 75), padding=0)

    # Geometria de la càmera per mirar el cargol de la demo.
    def _plan_geom(self):
        pw = self._pw()
        cg = pw.cargols[self._demo_idx(pw)]
        sp = np.asarray(pw.spacing, dtype=float)
        a = pw.origin + np.array([cg["p0"][0], cg["p0"][1], cg["z_p0"]]) * sp
        b = pw.origin + np.array([cg["p1"][0], cg["p1"][1], cg["z_p1"]]) * sp
        u = (b - a) / max(np.linalg.norm(b - a), 1e-6)
        lat = np.cross(u, [0.0, 0.0, 1.0])
        lat /= max(np.linalg.norm(lat), 1e-6)
        az, el = self._angles(-0.8 * u + 0.45 * lat + 0.4 * np.array([0.0, 0.0, 1.0]))
        return pw, 0.5 * (a + b), az, el

    # Plans de càmera del 3D de la planificació: establir, medul·la o primer pla.
    def _plan_shot(self, kind):
        pw = self._pw()
        if not getattr(pw, "is_3d_loaded", False):
            return
        pw, pm, az0, el0 = self._plan_geom()
        E, S = self._ease, self._sph
        if kind == "establish":
            fn = lambda t: (
                S(
                    pm,
                    340 - 165 * E(t / 7.0),
                    az0 + 28 * np.sin(2 * np.pi * t / 20),
                    el0 + 6 * np.sin(2 * np.pi * t / 27),
                ),
                pm,
            )
        elif kind == "medula":
            fn = lambda t: (S(pm, 165, az0 + 40 + 6.0 * t, 52), pm)
        else:
            fn = lambda t: (
                S(
                    pm,
                    175 - 85 * E(t / 5.0),
                    az0 + 45 * np.sin(2 * np.pi * t / 16),
                    el0 - 4 + 8 * np.sin(2 * np.pi * t / 23),
                ),
                pm,
            )
        self._shot(pw.plotter, fn, rate=1.4)

    TILT_CENTER = (-15.4, -90.8, -501.1)
    TILT_R = ((0.664, 0.3455, -0.6631), (-0.2619, 0.9381, 0.2265), (0.7003, 0.0232, 0.7134))

    # Amaga la medul·la si és visible.
    def _medula_off(self, pw):
        if pw.show_medula:
            pw.btn_medula.click()

    # Pas: talls inclinats. Posa els talls sobre una vèrtebra torta, i després fa girar
    # la graella fins que la vèrtebra es vegi recta (rotació interpolada amb una corba
    # suau).
    def a_tilt(self):
        from scipy.spatial.transform import Rotation

        self.win._switch_workspace("planning")
        pw = self._pw()
        self._medula_off(pw)
        pw.set_vertebra_view(False)
        c = np.asarray(self.TILT_CENTER, float)
        k = np.round(pw.world_to_ct(c)).astype(int)
        pw.ix, pw.iy, pw.iz = int(k[0]), int(k[1]), int(k[2])
        pw._redraw_all()
        for view, (ax_x, ax_y) in pw._views_axes():
            cx, cy = pw._cross_px(ax_x, ax_y)
            w, h = 80.0 / pw.gsp[ax_x], 80.0 / pw.gsp[ax_y]
            view.vb.setRange(
                xRange=(cx - w / 2, cx + w / 2), yRange=(cy - h / 2, cy + h / 2), padding=0
            )
        self._pump(0.05)
        anchor = pw._view_anchor()
        rv = Rotation.from_matrix(np.asarray(self.TILT_R, float)).as_rotvec()
        total = float(np.degrees(np.linalg.norm(rv)))
        for st in self.steps:
            if st.get("fn") == self.a_tilt:
                st["cap"] = (
                    "Talls inclinats",
                    f"La vèrtebra recta, encara que la columna no ho sigui · {total:.0f}°",
                )
        hold, dur = 1.6, 4.5
        t0 = time.monotonic()

        def show(e):
            R = Rotation.from_rotvec(rv * e).as_matrix()
            pw._set_oblique(R, c)
            g = np.round(pw.world_to_grid(c)).astype(int)
            pw.ix, pw.iy, pw.iz = int(g[0]), int(g[1]), int(g[2])
            pw._sync_mode_buttons()
            pw._redraw_all()
            pw._keep_views(anchor)

        def finish():
            timer.stop()
            self._tilt_timer = None
            show(1.0)
            self._clear_anim()

        def tick():
            u = (time.monotonic() - t0 - hold) / dur
            if u <= 0:
                return
            if u >= 1:
                finish()
                return
            show(0.5 - 0.5 * np.cos(np.pi * u))

        timer = self._play(60, tick, finish)
        self._tilt_timer = timer

    # Pas: planificació. Obre la pantalla, tria el cargol de la demo, col·loca els talls
    # i el 3D, fa zoom i posa la càmera.
    def a_planning(self):
        self.win._switch_workspace("planning")
        pw = self._pw()
        pw.set_vertebra_view(False)
        if not getattr(pw, "cargols", None):
            raise RuntimeError("la Planificació no té cap cargol")
        self._focus_on(pw, self._demo_idx(pw))
        if pw.is_3d_loaded:
            pw._update_3d_screw(0)
            if not pw.btn_xray.isChecked():
                pw.btn_xray.click()
        self._plan_shot("establish")

    # Animació dels talls: recorre capes (o columnes o files) al voltant del cargol,
    # avançant i tornant.
    def _sweep(self, axis, half, ms):
        pw = self._pw()
        cg, mx, my, z = self._screw_center(pw)
        if axis == "ax":
            mid, lo_, hi_ = z, z - half, z + half
        elif axis == "sag":
            a, b = sorted([cg["p0"][0], cg["p1"][0]])
            mid, lo_, hi_ = int(round(mx)), int(a) - 6, int(b) + 6
        else:
            a, b = sorted([cg["p0"][1], cg["p1"][1]])
            mid, lo_, hi_ = int(round(my)), int(a) - 6, int(b) + 6
        hold = int(1400 / ms)
        frames = (
            [mid] * hold
            + list(range(mid, hi_ + 1))
            + [hi_] * (hold // 2)
            + list(range(hi_, lo_ - 1, -1))
            + [lo_] * (hold // 2)
            + list(range(lo_, mid + 1))
            + [mid] * hold
        )
        state = {"k": 0}

        def finish():
            state["k"] = len(frames) - 1
            step()
            self._stop_anim(timer)

        def step():
            if state["k"] >= len(frames):
                self._stop_anim(timer)
                return
            setattr(pw, {"ax": "iz", "sag": "ix", "cor": "iy"}[axis], frames[state["k"]])
            self._refresh_slices(pw)
            state["k"] += 1

        timer = self._play(ms, step, finish)

    # Pas: recorre el tall axial.
    def a_sweep_ax(self):
        self._sweep("ax", 14, 200)

    # Pas: recorre el tall sagital.
    def a_sweep_sag(self):
        self._sweep("sag", 0, 230)

    # Pas: recorre el tall coronal.
    def a_sweep_cor(self):
        self._sweep("cor", 0, 120)

    # Pas: activa el mapa d'os.
    def a_bonemap(self):
        pw = self._pw()
        if not pw.show_porosity:
            pw.btn_porosity.click()
        self._zoom(pw)

    # Pas: mostra la medul·la.
    def a_medula(self):
        pw = self._pw()
        if not pw.show_medula:
            pw.btn_medula.click()
        self._zoom(pw)
        self._plan_shot("medula")

    # Cargol cervical per a les demos: C5 D, o C4 D, o el primer cervical.
    @staticmethod
    def _cerv_idx(pw):
        for niv, side in (("C5", "D"), ("C4", "D")):
            for i, cg in enumerate(pw.cargols):
                if cg.get("nivell") == niv and cg.get("costat") == side:
                    return i
        for i, cg in enumerate(pw.cargols):
            if str(cg.get("nivell", "")).startswith("C"):
                return i
        raise RuntimeError("no hi ha cap cargol cervical")

    # Redibuixa els tres talls amb els números nous i torna a fer zoom al cargol.
    def _refresh_slices(self, pw):
        pw._sync_spinboxes()
        for n in ("ax", "sag", "cor"):
            pw._update_view(n)
        pw._refresh_screws_all_views()
        self._zoom(pw)

    # Posa el focus als tres talls en un cargol.
    def _focus_on(self, pw, idx):
        self._focus = idx
        pw.list_widget.setCurrentRow(idx)
        cg, mx, my, z = self._screw_center(pw)
        pw.iz, pw.ix, pw.iy = z, int(round(mx)), int(round(my))
        self._refresh_slices(pw)

    # Pas: límits. Va als talls i al 3D, activa Veure límits i recorre talls al
    # voltant d'un cargol cervical mentre la càmera orbita.
    def a_limits(self):
        self.win._switch_workspace("planning")
        pw = self._pw()
        self._medula_off(pw)
        pw.set_vertebra_view(False)
        if pw.view_set != "ref":
            pw._set_view_set("ref")
        self._pump(0.2)
        if not pw.is_3d_loaded:
            pw._generate_3d()
        if not pw.btn_xray.isChecked():
            pw.btn_xray.click()
        self._focus_on(pw, self._cerv_idx(pw))
        pw._limits_mesh()
        cg, mx, my, z = self._screw_center(pw)
        mx, my = int(round(mx)), int(round(my))
        ms = 170
        hold = int(1500 / ms)
        ax = (
            list(range(z, z + 22, 3))
            + list(range(z + 21, z - 22, -3))
            + list(range(z - 21, z + 1, 3))
        )
        sg = (
            list(range(mx, mx + 13, 2))
            + list(range(mx + 12, mx - 13, -2))
            + list(range(mx - 12, mx + 1, 2))
        )
        frames = (
            [("ax", z)] * hold
            + [("on", 0)]
            + [("ax", z)] * 3
            + [("ax", v) for v in ax]
            + [("sag", v) for v in sg]
            + [("ax", z)] * (hold - 2)
        )
        c = np.asarray(self._screw_world(pw), dtype=float)
        self._shot(
            pw.plotter,
            lambda t: (
                self._sph(
                    c,
                    150 - 35 * self._ease(t / 10.0),
                    90 + 38 * np.sin(t * 0.42),
                    16 + 10 * np.sin(t * 0.3),
                ),
                c,
            ),
            rate=1.4,
        )
        state = {"k": 0}

        def ensure_on():
            if not pw.btn_limits.isChecked():
                pw.btn_limits.click()

        def apply(kind, val):
            if kind == "on":
                ensure_on()
                return
            setattr(pw, "iz" if kind == "ax" else "ix", val)
            self._refresh_slices(pw)

        def finish():
            timer.stop()
            ensure_on()
            apply("ax", z)
            apply("sag", mx)
            self._clear_anim()

        def step():
            if state["k"] >= len(frames):
                self._stop_anim(timer)
                return
            apply(*frames[state["k"]])
            state["k"] += 1

        timer = self._play(ms, step, finish)

    # Pas: alineació de la barra. Proposa l'alineació, calcula els percentatges de
    # millora per al títol i anima el pas de la posició inicial a la proposada.
    def a_rod(self):
        pw = self._pw()
        self._medula_off(pw)
        self.win._switch_workspace("planning")
        self._pump(0.2)
        if not pw.is_3d_loaded:
            pw._generate_3d()
        if not pw.btn_xray.isChecked():
            pw.btn_xray.click()
        self._focus_on(pw, self._cerv_idx(pw))
        pw.limits_3d = False
        if not pw.btn_limits.isChecked():
            pw.btn_limits.click()
        pw._propose_rod()
        prop = pw._rod_prop
        if not prop:
            raise RuntimeError("no hi ha cargols de barra planificats")
        b, a = prop["before"], prop["after"]
        pct = " / ".join(
            f"−{100 * (1 - a['rod'][k] / b['rod'][k]):.0f} %"
            for k in sorted(b["rod"])
            if b["rod"][k] > 0
        )
        f = lambda x: f"{x:.1f}".replace(".", ",")
        sub = (
            f"Desalineació {pct} · os porós {f(np.mean(b['porous']))} → {f(np.mean(a['porous']))} %"
        )
        for st in self.steps:
            if st.get("fn") == self.a_rod:
                st["cap"] = ("Alineació per a la barra", sub)
        c = pw.rod_center()
        self._shot(
            pw.plotter,
            lambda t: (
                self._sph(c, 165 - 25 * self._ease(t / 8), 90 + 10 * np.sin(t * 0.2), 10),
                c,
            ),
            rate=1.4,
        )
        pw.animate_rod(4.0, 2.5)

    # Pas: primer pla del cargol en 3D.
    def a_closeup(self):
        self._plan_shot("closeup")

    # Vèrtebra registrada més propera al cargol de la demo.
    def _screw_vertebra(self, rg):
        pw = self._pw()
        p0 = (
            pw._screw_mm(pw.cargols[self._demo_idx(pw)])[0]
            if getattr(pw, "cargols", None)
            else None
        )
        valid = list(rg.registry.names_with_valid_T())
        if not valid:
            raise RuntimeError("no hi ha cap vèrtebra registrada")
        if p0 is None:
            return valid[0]
        import pyvista as pv

        best, dbest = valid[0], 1e18
        for code in valid:
            path = rg.vertebres.get(code)
            if not path or not os.path.exists(path):
                continue
            c = np.asarray(pv.read(path).center)
            d = float(np.linalg.norm(c - np.asarray(p0)))
            if d < dbest:
                best, dbest = code, d
        return best

    # Pas: registre. Va a la pantalla de registre, tria la vèrtebra i mostra els punts
    # mentre la càmera gira.
    def a_registration(self):
        self._stop_ambient()
        self.win._switch_workspace("registration")
        rg = self._rg()
        code = self._screw_vertebra(rg)
        for i in range(rg.vertebra_combo.count()):
            if rg.vertebra_combo.itemData(i) == code:
                if rg.vertebra_combo.currentIndex() != i:
                    rg.vertebra_combo.setCurrentIndex(i)
                break
        rg._show_phase(1)
        self._pump(0.3)
        mesh = getattr(rg, "vertebra_mesh", None)
        if mesh is not None:
            c = np.asarray(mesh.center, dtype=float)
            size = float(
                np.linalg.norm(np.asarray(mesh.bounds[1::2]) - np.asarray(mesh.bounds[0::2]))
            )
            pts = np.array([lm.virtual for lm in getattr(rg.state, "landmarks", [])], dtype=float)
            d = (pts.mean(axis=0) - c) if len(pts) else np.array([0.0, -1.0, 0.4])
            az0, el0 = self._angles(d)
            el0 = float(np.clip(el0, 12.0, 55.0))
            E, S = self._ease, self._sph
            fn = lambda t: (
                S(
                    c,
                    size * (2.7 - 1.15 * E(t / 5.5)),
                    az0 + 32 * np.sin(2 * np.pi * t / 14),
                    el0 + 8 * np.sin(2 * np.pi * t / 19),
                ),
                c,
            )
            self._shot(rg.plotter, fn, rate=1.5)

    # Pas: resultat del registre (fase 3).
    def a_reg_calc(self):
        self._stop_ambient()
        self._rg()._show_phase(3)

    # Pas: aplica el registre al robot (el mateix que el botó Aplica) i hi va.
    def a_apply(self):
        self._stop_ambient()
        rg = self._rg()
        rg._p3_on_apply()
        self.win._switch_workspace("robot")
        rw = self._rw()
        if not getattr(rw, "_reg_screws_m", None):
            raise RuntimeError("el registre no s'ha aplicat")
        self._robot_shot("establish")

    # Geometria del cargol per a la càmera del robot.
    def _rgeo(self):
        rw, v = self._rw(), self._viewer()
        sc = rw.active_screw() or (
            rw._reg_screws_m[self._demo_row(rw)] if getattr(rw, "_reg_screws_m", None) else None
        )
        p0 = np.asarray(sc["p0_m"], dtype=float) if sc is not None else np.array([0.12, 0.0, 0.06])
        base = np.array([0.0, 0.0, 0.17])
        ap = float(np.degrees(np.arctan2(p0[1], p0[0])))
        au = ap
        return v, p0, base, ap, au

    # Posició actual de la punta.
    def _tcp(self):
        v = self._viewer()
        return v._tcp_of(v.q)[:3, 3].copy()

    # Plans de càmera de la pantalla del robot (establir, grua, articulació, món, eina,
    # col·lisió, davant, teleoperació, panoràmica, seguir, empènyer, macro, broca,
    # òrbita, retirada, home i repòs).
    def _robot_shot(self, kind):
        v, p0, base, ap, au = self._rgeo()
        E, S, sn = self._ease, self._sph, np.sin
        tcp = self._tcp

        def out(off):
            q = tcp()
            return float(np.degrees(np.arctan2(q[1], q[0]))) + off

        mid = 0.5 * (base + p0)
        sc = self._rw().active_screw()
        mid_s = 0.5 * (sc["p0_m"] + sc["p1_m"]) if sc else p0
        side = np.cross(sc["axis_unit"], [0.0, 0.0, 1.0]) if sc else np.array([0.0, 1.0, 0.0])
        if np.dot(side, p0 - base) < 0:
            side = -side
        az_s = self._angles(side)[0]
        shots = {
            "establish": (
                lambda t: (
                    S(mid, 1.45 - 0.6 * E(t / 7), ap - 80 + 22 * E(t / 10), 34 - 10 * E(t / 8)),
                    mid,
                ),
                1.2,
            ),
            "crane": (
                lambda t: (S(base, 0.82, ap - 35 - 30 * E(t / 12), 8 + 36 * E(t / 9)), base),
                1.3,
            ),
            "joint": (
                lambda t: (
                    S(self._fk_focus(), 0.42, ap - 105 + 3.0 * t, 16 + 6 * sn(t / 3)),
                    self._fk_focus(),
                ),
                1.6,
            ),
            "world": (
                lambda t: (S(tcp(), 0.5, out(-38 + 22 * sn(2 * np.pi * t / 22)), 24), tcp()),
                1.6,
            ),
            "tool": (
                lambda t: (S(tcp(), 0.34, out(20 + 6 * sn(t / 3)), 34 + 5 * sn(t / 2.5)), tcp()),
                1.6,
            ),
            "collide": (
                lambda t: (
                    S(
                        np.array([0.0, 0.0, 0.2]),
                        0.68 - 0.12 * E(t / 4),
                        ap + 150 + 14 * sn(t / 3),
                        6,
                    ),
                    np.array([0.0, 0.0, 0.2]),
                ),
                1.5,
            ),
            "front": (lambda t: (S(base, 0.95, ap - 8 + 1.5 * t, 12), base), 1.3),
            "teleop": (
                lambda t: (
                    S(0.5 * (tcp() + base), 0.72, ap + 38 - 1.2 * t, 30),
                    0.5 * (tcp() + base),
                ),
                1.5,
            ),
            "pan": (
                lambda t: (
                    S(base + (p0 - base) * E(t / 5), 0.72 - 0.16 * E(t / 5), ap - 55, 26),
                    base + (p0 - base) * E(t / 5),
                ),
                1.4,
            ),
            "follow": (lambda t: (S(tcp(), 0.46, out(25 + 8 * sn(t / 4)), 28), tcp()), 1.7),
            "push": (lambda t: (S(p0, 0.26 - 0.1 * E(t / 4), ap + 25, 24), p0), 1.4),
            "macro": (lambda t: (S(p0, 0.13, ap - 20 + 8 * sn(t / 3), 12), p0), 1.6),
            "drill": (lambda t: (S(mid_s, 0.2 - 0.03 * E(t / 3), az_s + 6 * sn(t / 3), 18), mid_s), 1.6),
            "orbit": (
                lambda t: (
                    S(
                        mid_s,
                        0.2,
                        az_s + 25 * sn(2 * np.pi * t / 18),
                        18 + 5 * sn(2 * np.pi * t / 25),
                    ),
                    mid_s,
                ),
                1.4,
            ),
            "pullback": (lambda t: (S(tcp(), 0.16 + 0.3 * E(t / 5), out(-15), 26), tcp()), 1.5),
            "home": (
                lambda t: (
                    S(base, 0.5 + 0.22 * E(t / 6), ap - 50 + 15 * E(t / 6), 15 + 20 * E(t / 6)),
                    base,
                ),
                1.3,
            ),
            "rest": (
                lambda t: (
                    S(base, 0.72 + 0.2 * E(t / 10), ap - 35 + 2.0 * t, 35 - 10 * E(t / 10)),
                    base,
                ),
                1.0,
            ),
        }
        fn, rate = shots[kind]
        self._shot(v.plotter, fn, rate=rate)

    # On mira la càmera durant la demo de FK.
    def _fk_focus(self):
        v = self._viewer()
        P = getattr(v, "poses", {}) or {}
        T = P.get(getattr(self, "_fk_link", "arm2"))
        return T[:3, 3].copy() if T is not None else np.array([0.0, 0.0, 0.2])

    # Pas: connecta els motors (en simulació, no).
    def a_connect(self):
        rw, v = self._rw(), self._viewer()
        self._robot_shot("crane")
        if self.sim:
            print("[presentacio] simulació: el robot és virtual, no es connecta")
            return
        if rw.is_robot_connected():
            return
        v.btn_connect.setChecked(True)
        v._on_connect_motors()
        if not rw.is_robot_connected():
            raise RuntimeError("no s'ha pogut connectar el robot")

    # Canvia de mode a la pantalla del robot.
    def _set_mode(self, mode):
        rw = self._rw()
        rw._mode_selector.set_mode(mode)
        self._pump(0.3)
        if rw._current_mode != mode:
            raise RuntimeError(f"no s'ha pogut entrar al mode {mode}")

    # Engega una animació: un temporitzador que crida step cada ms mil·lisegons. finish
    # l'acaba de cop (és el que fa saltar-la).
    def _play(self, ms, step, finish):
        timer = QtCore.QTimer(self)
        timer.timeout.connect(step)
        self._anim, self._anim_finish = timer, finish
        timer.start(ms)
        return timer

    # Atura l'animació en curs i la deixa de recordar.
    def _stop_anim(self, timer):
        timer.stop()
        self._clear_anim()

    def _clear_anim(self):
        self._anim = self._anim_finish = None

    # Executor de seqüències: una llista de parts (durada, funció de 0 a 1) que
    # s'executen una darrere l'altra a 30 Hz. Admet una funció final (done) i una per
    # saltar (skip).
    def _run_seq(self, seq, apply, done=None, skip=None):
        state = {"k": 0, "t0": time.monotonic()}

        def finish():
            self._stop_anim(timer)
            if skip is not None:
                skip()
                return
            while state["k"] < len(seq):
                seq[state["k"]][1](1.0)
                state["k"] += 1
            if done is not None:
                done()

        def step():
            if state["k"] >= len(seq):
                self._stop_anim(timer)
                if done is not None:
                    done()
                return
            dur, fn = seq[state["k"]]
            t = time.monotonic() - state["t0"]
            if t >= dur:
                fn(1.0)
                state["k"] += 1
                state["t0"] = time.monotonic()
            else:
                fn(t / dur)

        timer = self._play(33, step, finish)
        self._anim_skip = skip is not None

    # Tornar els lliscadors a una postura inicial.
    def _return_to(self, q0, dur=0.8, done=None):
        v = self._viewer()
        start = v.q.copy()

        def back(f):
            e = _smooth(f)
            for j in range(len(q0)):
                if abs(start[j] - q0[j]) > 1e-4:
                    v.joint_sliders[j].setValue(int((start[j] + (q0[j] - start[j]) * e) * 1000))

        self._run_seq([(dur, back)], None, done=done)
        if not self.sim:
            self._anim_finish = None

    # Torna els lliscadors de la punta a zero.
    def _sliders_home(self, done=None, dur=0.8):
        v = self._viewer()
        sls = [sl for sl in list(v.xyz_sliders) + list(v.rpy_sliders) if sl.value() != 0]
        start = [sl.value() for sl in sls]

        def back(f):
            e = _smooth(f)
            for sl, a in zip(sls, start):
                if not sl.isSliderDown():
                    sl.setSliderDown(True)
                sl.setValue(int(a * (1.0 - e)))
            if f >= 1.0:
                for sl in sls:
                    sl.setValue(0)
                    sl.setSliderDown(False)

        def fin():
            if done is not None:
                done()

        self._run_seq([(dur, back), (0.3, lambda f: None)], None, done=fin)
        if not self.sim:
            self._anim_finish = None

    # Comprova que la trajectòria entre dues postures no té col·lisions.
    def _path_ok(self, q0, q1, n=8):
        v = self._viewer()
        for f in np.linspace(0.0, 1.0, n):
            if not v._check_q_valid(q0 + (q1 - q0) * f)[0]:
                return False
        return True

    # Pas: FK. Mou cada articulació, una a una, uns 9 graus en un sentit lliure i la
    # torna.
    def a_fk(self):
        self._set_mode("fk")
        v = self._viewer()
        self._fk_link = "arm1"
        self._robot_shot("joint")
        q0 = v.q.copy()
        amp = np.radians(9.0)
        seq = []
        for j in range(5):
            tg = {}

            def prep(f, j=j, tg=tg):
                self._fk_link = f"arm{j + 1}"
                if "b" in tg:
                    return
                tg["b"] = None
                for sgn in (1.0, -1.0):
                    q1 = q0.copy()
                    q1[j] += sgn * amp
                    if self._path_ok(q0, q1):
                        tg["b"] = q1[j]
                        break
                if tg["b"] is None:
                    print(f"[presentacio] FK: J{j + 1} no es mou (no hi ha cap sentit lliure)")

            def go(f, j=j, tg=tg):
                if tg.get("b") is not None:
                    a, b = q0[j], tg["b"]
                    v.joint_sliders[j].setValue(int((a + (b - a) * _smooth(f)) * 1000))

            def back(f, j=j, tg=tg):
                if tg.get("b") is not None:
                    a, b = tg["b"], q0[j]
                    v.joint_sliders[j].setValue(int((a + (b - a) * _smooth(f)) * 1000))

            seq += [
                (0.9, prep),
                (1.6, go),
                (0.4, lambda f: None),
                (1.6, back),
                (0.3, lambda f: None),
            ]
        self._run_seq(seq, None, skip=lambda: self._return_to(q0))

    # Pas: col·lisions. Busca quina articulació provoca una col·lisió amb el mínim gir,
    # la mou fins que hi hagi col·lisió i torna enrere. Amb el robot real connectat i el
    # mirall actiu, el robot real la segueix i s'atura on el visor detecta la col·lisió.
    def a_collisions(self):
        self._set_mode("fk")
        v = self._viewer()
        self._robot_shot("collide")
        q0 = v.q.copy()
        lo, hi = v._joint_limits()
        best = None
        for j in (2, 1, 3, 4, 0):
            if best is not None and best[2] <= 60:
                break
            for sgn in (1.0, -1.0):
                for deg in range(5, 125, 5):
                    q = q0.copy()
                    q[j] += sgn * np.radians(deg)
                    if q[j] < lo[j] or q[j] > hi[j]:
                        break
                    ok, viol = v._check_q_valid(q)
                    if not ok:
                        if viol and (best is None or deg < best[2]):
                            best = (j, sgn, deg)
                        break
        if best is None:
            raise RuntimeError("des d'aquesta postura no hi ha cap col·lisió a l'abast")
        j, sgn, deg = best
        far = q0[j] + sgn * np.radians(deg + 12)
        dur = (deg + 12) / 18.0

        def go(f):
            v.joint_sliders[j].setValue(int((q0[j] + (far - q0[j]) * _smooth(f)) * 1000))

        def back(f):
            cur = v.q[j]
            v.joint_sliders[j].setValue(int((cur + (q0[j] - cur) * f) * 1000))

        def restore():
            v.q[:] = q0
            v.blocked_violating = set()
            v._sync_all_sliders(recenter=False)
            print(f"[presentacio] col·lisions: J{j + 1} tornat a la posició inicial")

        print(
            f"[presentacio] col·lisions: J{j + 1} cap a {np.degrees(far):.0f}° (xoc previst a {deg}°)"
        )

        def skip():
            self._return_to(q0, 0.6, done=restore)

        self._run_seq(
            [(dur, go), (1.8, lambda f: None), (dur, back), (0.5, lambda f: None)],
            None,
            done=restore,
            skip=skip,
        )

    # Dels moviments candidats (options), el primer que el robot pot fer sense col·lisions:
    # build(T, opció) dona la pose desitjada de la punta, i no pot allunyar-se més de
    # limit_deg de la postura actual en cap articulació. Retorna la opció, o None.
    def _first_free(self, options, build, limit_deg, **path_kw):
        rw, v = self._rw(), self._viewer()
        T = v._tcp_of(v.q)
        for opt in options:
            qg = rw._solve_ik(build(T, opt))
            if qg is None or float(np.max(np.abs(qg - v.q))) > np.radians(limit_deg):
                continue
            if self._path_ok(v.q.copy(), qg, **path_kw):
                return opt
        return None

    # Troba un sentit lliure de col·lisions per a un desplaçament de la punta.
    def _xyz_safe(self, axis, dist, frame):
        v = self._viewer()
        R = v._tcp_jog_axes(v._tcp_of(v.q)[:3, :3]) if frame == "tcp" else np.eye(3)

        def build(T, d):
            Tg = T.copy()
            Tg[:3, 3] = T[:3, 3] + R[:, axis] * d
            return Tg

        return self._first_free((dist, -dist), build, 25)

    # Anima un lliscador per cada moviment (axis, valor): primer comprova que hi ha un
    # sentit lliure (safe), després l'hi porta i el torna a zero. times són les durades de
    # l'anada, la pausa, la tornada i la pausa final.
    def _slider_seq(self, moves, sliders, mult, safe, what, times, done=None, shot=None):
        go_t, hold_t, back_t, end_t = times
        seq = []
        for axis, value in moves:
            sl = sliders[axis]
            tg = {}

            def prep(f, axis=axis, value=value, tg=tg):
                if "d" not in tg:
                    tg["d"] = safe(axis, value)
                    if tg["d"] is None:
                        print(f"[presentacio] IK6: {what(axis)} (no hi ha cap sentit lliure)")
                    elif shot is not None:
                        shot(axis)

            def go(f, sl=sl, tg=tg):
                if tg.get("d") is None:
                    return
                if not sl.isSliderDown():
                    sl.setSliderDown(True)
                sl.setValue(int(tg["d"] * _smooth(f) * mult))

            def back(f, sl=sl, tg=tg):
                if tg.get("d") is None:
                    return
                sl.setValue(int(tg["d"] * (0.5 + 0.5 * np.cos(np.pi * f)) * mult))
                if f >= 1.0:
                    sl.setValue(0)
                    sl.setSliderDown(False)

            wait = lambda f: None
            seq += [(0.05, prep), (go_t, go), (hold_t, wait), (back_t, back), (end_t, wait)]
        self._run_seq(seq, None, done=done, skip=lambda: self._sliders_home())

    # Anima els lliscadors de posició X, Y i Z.
    def _xyz_seq(self, moves, frame="world", done=None):
        from viewer_cobot import XYZ_MULT

        v = self._viewer()
        self._slider_seq(
            moves,
            v.xyz_sliders,
            XYZ_MULT,
            lambda axis, dist: self._xyz_safe(axis, dist, frame),
            lambda axis: f"eix {'XYZ'[axis]} no es mou",
            (2.4, 0.6, 2.4, 0.8),
            done,
            shot=lambda axis: self._motion_shot(axis, frame),
        )

    # Càmera que segueix la punta i la mira de costat, perpendicular a la direcció del
    # moviment, perquè es vegi bé què es mou (el vertical, des del davant del robot).
    def _motion_shot(self, axis, frame):
        v = self._viewer()
        tcp = self._tcp
        R = v._tcp_jog_axes(v._tcp_of(v.q)[:3, :3]) if frame == "tcp" else np.eye(3)
        out = tcp()[:2]
        out = np.append(out / max(np.linalg.norm(out), 1e-6), 0.0)
        side = np.cross([0.0, 0.0, 1.0], R[:, axis])
        if np.linalg.norm(side) < 0.3:
            side = out
        side = side / np.linalg.norm(side)
        if np.dot(side, out) < 0:
            side = -side
        eye = side * np.cos(np.radians(10)) + np.array([0.0, 0.0, np.sin(np.radians(10))])
        self._shot(v.plotter, lambda t: (tcp() + 0.55 * eye, tcp()), rate=1.6)

    # Troba una inclinació lliure per a l'eina.
    def _tilt_safe(self, pitch, yaw):
        from viewer_cobot import Ry, Rz

        def build(T, opt):
            Tg = T.copy()
            Tg[:3, :3] = Rz(opt[1]) @ Ry(opt[0]) @ T[:3, :3]
            return Tg

        options = [(sp * pitch, sy * yaw) for sp, sy in ((1, 1), (-1, 1), (1, -1), (-1, -1))]
        return self._first_free(options, build, 45, n=12)

    # Canvia el marc (món o TCP).
    def _set_frame(self, frame):
        rw = self._rw()
        cp = getattr(rw, "_context_panel", None)
        if cp is not None:
            cp._on_frame_changed(frame)
        else:
            self._viewer().set_ik_frame(frame)

    # Troba un sentit lliure per a una rotació.
    def _rpy_safe(self, axis, ang):
        from viewer_cobot import Rx, Ry, Rz

        rot = (Rx, Ry, Rz)[axis]

        def build(T, a):
            Tg = T.copy()
            Tg[:3, :3] = rot(a) @ T[:3, :3]
            return Tg

        return self._first_free((ang, -ang), build, 40, n=10)

    # Anima els lliscadors de rotació.
    def _rpy_seq(self, moves, done=None):
        from viewer_cobot import RPY_MULT

        v = self._viewer()
        self._slider_seq(
            moves,
            v.rpy_sliders,
            RPY_MULT,
            self._rpy_safe,
            lambda axis: f"rotació {'RPY'[axis]} no es fa",
            (2.2, 0.5, 2.2, 0.6),
            done,
        )

    # Pas: IK6 al marc món (primer es mou, després es gira).
    def a_ik6_world(self):
        self._set_mode("ik6")
        self._set_frame("world")
        self._robot_shot("world")
        self._xyz_seq(
            [(0, 0.025), (1, 0.025), (2, 0.025)],
            "world",
            done=lambda: self._rpy_seq(
                [(0, np.radians(15)), (1, np.radians(15)), (2, np.radians(18))]
            ),
        )

    # Pas: IK6 al marc TCP, amb l'eina primer inclinada.
    def a_ik6_tcp(self):
        from viewer_cobot import RPY_MULT

        v = self._viewer()
        self._set_frame("world")
        self._robot_shot("tool")
        tilt = self._tilt_safe(np.radians(22), np.radians(25))
        moves = [(0, 0.02), (1, 0.02), (2, 0.025)]
        if tilt is None:
            print("[presentacio] IK6 TCP: no hi ha cap inclinació lliure; es mou sense inclinar")
            self._set_frame("tcp")
            self._xyz_seq(moves, "tcp")
            return
        pitch, yaw = tilt
        sp, sy = v.rpy_sliders[1], v.rpy_sliders[2]

        def tilt_go(f):
            for sl in (sp, sy):
                if not sl.isSliderDown():
                    sl.setSliderDown(True)
            e = _smooth(f)
            sp.setValue(int(pitch * e * RPY_MULT))
            sy.setValue(int(yaw * e * RPY_MULT))

        def then_tcp():
            for sl in (sp, sy):
                sl.setSliderDown(False)
            self._set_frame("tcp")
            self._xyz_seq(moves, "tcp")

        print(
            f"[presentacio] IK6 TCP: eina inclinada {np.degrees(pitch):.0f}° / {np.degrees(yaw):.0f}° abans de moure en TCP"
        )

        def tilt_skip():
            for sl in (sp, sy):
                sl.setSliderDown(False)
            self._set_frame("tcp")

        self._run_seq([(2.6, tilt_go), (1.0, lambda f: None)], None, done=then_tcp, skip=tilt_skip)

    # Torna al marc món.
    def _ik6_restore(self):
        if getattr(self._viewer(), "ik_frame", "world") != "world":
            self._set_frame("world")

    # Mostra o amaga el gràfic de corrents de la barra d'accions.
    def _currents(self, on):
        ab = getattr(self._rw(), "_action_bar", None)
        if ab is not None and ab.btn_currents.isChecked() != on:
            ab.btn_currents.setChecked(on)

    # Pas: hand-guide, amb el gràfic de corrents obert.
    def a_handguide(self):
        if self.sim:
            print("[presentacio] simulació: el Hand-guide necessita els motors reals")
        self._ik6_restore()
        self._set_mode("handguide")
        self._robot_shot("front")
        self._currents(True)

    # Pas: mode mando.
    def a_mando_mode(self):
        self._currents(False)
        if self._rw()._current_mode == "handguide":
            self._set_mode("ik6")
            self._pump(0.5)
        self._set_mode("mando")
        self._robot_shot("teleop")

    # Pas: IK6 amb el cargol i el vector.
    def a_ik6(self):
        rw = self._rw()
        self._currents(False)
        self._ik6_restore()
        if rw._current_mode != "ik6":
            self._set_mode("ik6")
        sp = rw._screw_panel
        sp.list_widget.setCurrentRow(self._demo_row(rw))
        sp.btn_show.click()
        self._robot_shot("pan")

    # Pas: approach.
    def a_approach(self):
        rw = self._rw()
        if rw._current_mode != "ik6":
            self._set_mode("ik6")
        rw._screw_panel.btn_go.click()
        self._robot_shot("follow")

    # Pas: IK5, amb l'eix bloquejat.
    def a_ik5(self):
        self._set_mode("ik5")
        try:
            self._rw()._clear_vector_actors()
            self._viewer().plotter.render()
        except Exception:
            pass
        self._robot_shot("push")

    # Pas: el lliscador baixa fins a l'entrada del cargol.
    def a_slider_entry(self):
        rw = self._rw()
        sc = rw.active_screw()
        if sc is None:
            raise RuntimeError("no hi ha cap cargol actiu")
        entry = (
            float(np.dot(np.asarray(sc["p0_m"]) - np.asarray(sc["p_approach_m"]), sc["axis_unit"]))
            * 1000.0
        )
        rw._screw_panel.depth_slider.setValue(int(round(entry * 5)))
        self._robot_shot("macro")

    # Fa translúcida (a < 1) o opaca (a = 1) la vèrtebra de l'escena del robot, perquè es
    # vegi el cargol i la broca per dins de l'os.
    def _vertebra_alpha(self, a):
        rw, v = self._rw(), self._viewer()
        if v is None:
            return
        plotter = v.plotter
        for name in getattr(rw, "_reg_actors", []):
            if name.startswith("reg_vertebra"):
                actor = plotter.renderer.actors.get(name)
                if actor is not None:
                    actor.GetProperty().SetOpacity(a)

    # Pas: broca a 630 mA (en simulació només es posa el valor).
    def a_drill_on(self):
        self._vertebra_alpha(0.3)
        rw = self._rw()
        panel = rw._j6_panel
        if panel is None:
            raise RuntimeError("no hi ha panell de broca")
        if self.sim:
            panel.slider_tor.blockSignals(True)
            panel.slider_tor.setValue(630)
            panel.slider_tor.blockSignals(False)
            panel.tor_value.setText("+630 mA")
            print("[presentacio] simulació: la broca és virtual")
            self._robot_shot("drill")
            return
        panel.slider_tor.setValue(630)
        panel._on_start()
        self._pump(0.4)
        drill = getattr(rw, "_drill", None)
        if drill is None or not drill.spinning:
            panel.set_stopped()
            raise RuntimeError("la broca no s'ha engegat (IK5 i robot connectat?)")
        self._robot_shot("drill")

    # Atura la broca.
    def _drill_off(self):
        rw = self._rw()
        panel = rw._j6_panel
        drill = getattr(rw, "_drill", None)
        if drill is not None and drill.spinning:
            drill.stop()
        if panel is not None:
            panel.set_stopped()

    # Atura l'avanç per l'eix amb el mando i la broca.
    def _stop_feed(self):
        rw = self._rw()
        if rw.mando_feed_active():
            rw.stop_mando_feed()
            rw._refresh_axis_controls()
        self._drill_off()

    # Pas: avanç per l'eix amb el mando.
    def a_mando_on(self):
        self._vertebra_alpha(0.3)
        rw = self._rw()
        if rw.mando_feed_active():
            return
        if not rw.axis_locked() and not rw.engage_axis_lock():
            raise RuntimeError("la broca no és a l'eix del cargol")
        ok, msg = rw.start_mando_feed()
        rw._refresh_axis_controls()
        if not ok:
            raise RuntimeError(msg)
        self._robot_shot("orbit")

    # Pas: atura el mando i la broca.
    def a_mando_off(self):
        self._vertebra_alpha(0.3)
        self._stop_feed()

    # Pas: retirada pel mateix eix.
    def a_retract(self):
        self._vertebra_alpha(0.3)
        self._stop_feed()
        rw = self._rw()
        rw._screw_panel.set_depth_enabled(True)
        rw._screw_panel.depth_slider.setValue(0)
        self._robot_shot("pullback")

    # Pas: Home.
    def a_home(self):
        self._drill_off()
        self._robot_shot("home")
        self._viewer()._on_move_to_zero()

    # Pas: motors en repòs (RESET, el braç queda sense força).
    def a_rest(self):
        rw, v = self._rw(), self._viewer()
        self._drill_off()
        self._robot_shot("rest")
        if self.sim or not rw.is_robot_connected():
            print("[presentacio] motors en repòs (simulació)")
            return
        v.btn_connect.setChecked(False)
        v._on_connect_motors()
        print("[presentacio] motors en RESET (blau)")
