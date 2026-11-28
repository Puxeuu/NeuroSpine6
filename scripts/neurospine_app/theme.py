# Colors, mides de lletra i estils de tota l'aplicació. La interfície és en blanc, negre
# i grisos; el vermell (C_DANGER) només s'usa per al que és de seguretat (aturades,
# col·lisions, medul·la, os porós). L'excepció són els cargols, que porten un color
# propi (CARGOL_COLORS) per destacar sobre l'os gris. Un sol lloc per canviar l'aspecte
# de tot.

# Colors de fons de la finestra, la capçalera i la barra lateral.
C_BG_WINDOW = "#0b0c10"
C_BG_HEADER = "#141416"
C_BG_SIDEBAR = "#141416"

# Colors dels panells i les vores, de més fosc a més clar.
C_PANEL = "#1c1c1e"
C_PANEL_ALT = "#242426"
C_BORDER = "#2c2c2e"
C_BORDER_STRONG = "#3a3a3c"

# Colors del text: normal, atenuat i molt atenuat.
C_TEXT = "#ffffff"
C_TEXT_DIM = "#8e8e93"
C_TEXT_MUTED = "#636366"

# Color d'accent (blanc) i el del text que va a sobre.
C_ACCENT = "#f5f5f7"
C_ON_ACCENT = "#000000"

# Estats: advertència i perill.
C_WARN = "#aeaeb2"
C_DANGER = "#ff453a"

# Colors dels cargols (ara només n'hi ha un, turquesa).
CARGOL_COLORS = ["#18c8dc"]


# Tipus de lletra i mides.
FONT_FAMILY = "'Helvetica Neue', Helvetica, Arial, sans-serif"
FONT_MONO = "Menlo, 'SF Mono', monospace"

SIZE_XS = 10
SIZE_SM = 11
SIZE_BASE = 13
SIZE_LG = 15


# Full d'estil general de tota l'app (en format de Qt): defineix com es veuen els
# panells, títols, botons, desplegables, llistes, caselles, lliscadors, camps de text i
# barres de desplaçament.
def global_stylesheet():
    return f"""
        QMainWindow {{ background-color: {C_BG_WINDOW}; }}
        QWidget {{
            color: {C_TEXT};
            font-family: {FONT_FAMILY};
            font-size: {SIZE_BASE}px;
            background-color: transparent;
        }}
        QDialog, QMessageBox {{ background-color: {C_PANEL}; }}
        QToolTip {{ background-color: {C_PANEL_ALT}; color: {C_TEXT}; border: 1px solid {C_BORDER_STRONG}; }}

        QFrame#Panel {{
            background-color: {C_PANEL};
            border: 1px solid {C_BORDER};
            border-radius: 12px;
        }}

        QLabel#SectionTitle {{
            color: {C_TEXT};
            font-size: {SIZE_SM}px;
            font-weight: 600;
            padding-bottom: 6px;
            border: none;
            border-bottom: 1px solid {C_BORDER};
            margin-bottom: 4px;
            background: transparent;
        }}

        QPushButton {{
            background-color: {C_PANEL_ALT};
            color: {C_TEXT};
            border: 1px solid {C_BORDER_STRONG};
            border-radius: 8px;
            padding: 8px 14px;
            font-weight: 500;
            font-size: {SIZE_BASE}px;
        }}
        QPushButton:hover {{
            background-color: {C_BORDER_STRONG};
            border: 1px solid #48484a;
        }}
        QPushButton:pressed  {{ background-color: #48484a; }}
        QPushButton:disabled {{ color: {C_TEXT_MUTED}; background-color: #1a1a1c; }}
        QPushButton:checked  {{
            background-color: {C_ACCENT};
            color: {C_ON_ACCENT};
            border: 1px solid {C_ACCENT};
        }}

        QComboBox {{
            background-color: {C_PANEL_ALT};
            color: {C_TEXT};
            border: 1px solid {C_BORDER_STRONG};
            border-radius: 6px;
            padding: 6px 10px;
            font-size: {SIZE_BASE}px;
        }}
        QComboBox:hover     {{ border: 1px solid #5a5a5e; }}
        QComboBox::drop-down {{ border: none; }}
        QComboBox QAbstractItemView {{
            background-color: {C_PANEL_ALT};
            border: 1px solid {C_BORDER_STRONG};
            selection-background-color: {C_BORDER_STRONG};
            selection-color: {C_TEXT};
            color: {C_TEXT};
            padding: 4px;
        }}

        QListWidget {{
            background-color: transparent;
            border: none;
            padding: 0;
            font-size: {SIZE_SM}px;
        }}
        QListWidget::item {{
            color: {C_TEXT_DIM};
            padding: 7px 8px;
            border: none;
            border-radius: 5px;
        }}
        QListWidget::item:hover    {{ background-color: #202022; }}
        QListWidget::item:selected {{
            background-color: {C_PANEL_ALT};
            color: {C_TEXT};
            border: none;
        }}

        QCheckBox {{ spacing: 8px; }}
        QCheckBox::indicator {{
            width: 16px; height: 16px;
            border-radius: 4px;
            border: 1px solid {C_TEXT_DIM};
            background-color: {C_PANEL_ALT};
        }}
        QCheckBox::indicator:checked {{
            background-color: {C_ACCENT};
            border: 1px solid {C_ACCENT};
        }}

        QSlider::groove:horizontal {{
            background: {C_BORDER_STRONG};
            height: 4px;
            border-radius: 2px;
        }}
        QSlider::sub-page:horizontal {{
            background: #8e8e93;
            border-radius: 2px;
        }}
        QSlider::handle:horizontal {{
            background: #ffffff;
            border: none;
            width: 12px; height: 12px;
            margin: -4px 0;
            border-radius: 6px;
        }}
        QSlider::handle:horizontal:disabled {{ background: {C_TEXT_MUTED}; }}
        QSlider::sub-page:horizontal:disabled {{ background: {C_BORDER_STRONG}; }}

        QLineEdit, QSpinBox, QDoubleSpinBox {{
            background-color: {C_PANEL_ALT};
            border: 1px solid {C_BORDER_STRONG};
            border-radius: 6px;
            padding: 5px 8px;
        }}
        QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {{ border: 1px solid {C_TEXT_DIM}; }}

        QScrollBar:vertical {{ background: transparent; width: 6px; }}
        QScrollBar::handle:vertical {{ background: rgba(255,255,255,0.15); border-radius: 3px; }}
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
    """


# Estil de les petites etiquetes arrodonides de la capçalera (Mando, Robot, Registre):
# color del text i un fons i una vora del mateix color amb transparència.
def style_pill(color_hex, bg_alpha=0.12, border_alpha=0.3):
    r, g, b = _hex_to_rgb(color_hex)
    return (
        f"color: {color_hex}; "
        f"background: rgba({r},{g},{b},{bg_alpha}); "
        f"border: 1px solid rgba({r},{g},{b},{border_alpha}); "
        f"border-radius: 4px; padding: 3px 10px; "
        f"font-size: {SIZE_XS}px; font-weight: 600;"
    )


# Converteix un color '#rrggbb' en tres números.
def _hex_to_rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i : i + 2], 16) for i in (0, 2, 4))
