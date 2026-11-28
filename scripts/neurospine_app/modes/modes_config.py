# Llista dels cinc modes de control del robot: FK (un lliscador per angle), IK6 (la
# punta amb els sis motors), IK5 (la punta amb J1 a J5 i el J6 lliure per a la broca),
# Mando i Hand-guide. Cada mode té un identificador, un nom, una tecla (1 a 5) i si
# permet fer servir la broca. Només IK5 la permet.

# La llista, en l'ordre en què surten a la barra.
MODES = [
    {"id": "fk", "name": "FK", "allow_broca": False, "hotkey": "1"},
    {"id": "ik6", "name": "IK6", "allow_broca": False, "hotkey": "2"},
    {"id": "ik5", "name": "IK5", "allow_broca": True, "hotkey": "3"},
    {"id": "mando", "name": "Mando", "allow_broca": False, "hotkey": "4"},
    {"id": "handguide", "name": "Hand-guide", "allow_broca": False, "hotkey": "5"},
]


# Busca un mode pel seu identificador.
def get_mode(mode_id):
    for m in MODES:
        if m["id"] == mode_id:
            return m
    return None


# Diu si en aquest mode es pot fer girar la broca.
def allow_broca(mode_id):
    m = get_mode(mode_id)
    return bool(m and m["allow_broca"])
