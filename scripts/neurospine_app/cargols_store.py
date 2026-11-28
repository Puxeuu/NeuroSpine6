# Lectura i escriptura dels cargols planificats a data/pacients/<id>/cargols.json. Cada
# cargol té una entrada (p0) i una punta (p1) en coordenades del TAC (índexs), un
# diàmetre, el nivell (C2 a L2) i el costat (D o E), i dos plans: 'ref' (el del
# cirurgià, que no es modifica mai amb l'optimització) i, als cervicals, 'opt'
# (l'optimitzat). Aquest fitxer només sap llegir, ordenar i desar; no sap res de la
# pantalla.

import os
import json

# Nom del fitxer i claus que es guarden de cada cargol (la resta de dades, com els
# dibuixos, no es desa).
FILENAME = "cargols.json"

_KEYS = (
    "p0",
    "p1",
    "z",
    "z_p0",
    "z_p1",
    "color",
    "diam",
    "p0_mm",
    "p1_mm",
    "nivell",
    "costat",
    "barra",
    "bloquejat",
    "ref",
    "opt",
)


# Camí del fitxer d'un pacient.
def cargols_path(pacient_dir):
    return os.path.join(pacient_dir, FILENAME)


# Llegeix el fitxer i retorna els cargols, quedant-se només amb les claus conegudes. Si
# no existeix o no es pot llegir, retorna una llista buida.
def load_cargols(path):
    if not path or not os.path.exists(path):
        return []
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
    except Exception as e:
        print(f"[cargols] no s'ha pogut llegir {path}: {e}")
        return []
    out = []
    for d in data.get("cargols", []):
        cg = {k: d[k] for k in _KEYS if k in d}
        cg["p0"] = tuple(cg["p0"])
        cg["p1"] = tuple(cg["p1"])
        cg["actor"] = None
        out.append(cg)
    return out


# Alçada (z en mm) per sota de la qual un cargol es considera toràcic o lumbar. Per
# sobre són cervicals, i el robot no els fa servir.
CERVICAL_Z_MM = -300.0

# Ordre de les vèrtebres de dalt a baix: C1 a C7, T1 a T12 i L1 a L5.
_ORDRE_NIVELL = {f"C{i}": i for i in range(1, 8)}
_ORDRE_NIVELL.update({f"T{i}": 10 + i for i in range(1, 13)})
_ORDRE_NIVELL.update({f"L{i}": 30 + i for i in range(1, 6)})


# Quin fitxer de vèrtebra registrada correspon a cada nivell (T11, T12_L1 i L2). T12 i
# L1 comparteixen vèrtebra perquè estan fusionades al volum.
CODI_VERTEBRA = {"T11": "T11", "T12": "T12_L1", "L1": "T12_L1", "L2": "L2"}


# Clau d'ordenació d'un cargol: primer el nivell, i a cada nivell el dret abans que
# l'esquerre.
def ordre_cargol(cg):
    return (_ORDRE_NIVELL.get(cg.get("nivell"), 99), 0 if cg.get("costat") == "D" else 1)


# Llista de cargols ordenada de dalt a baix.
def ordena_cargols(cargols):
    return sorted(cargols, key=ordre_cargol)


# Nom curt que es mostra (per exemple 'L2 D'), o None si no té nivell i costat.
def cargol_nom(cg):
    return f"{cg['nivell']} {cg['costat']}" if cg.get("nivell") and cg.get("costat") else None


# Els cargols que fa servir el robot: els que són per sota de la zona cervical.
def robot_cargols(cargols):
    return [cg for cg in cargols if "p0_mm" not in cg or cg["p0_mm"][2] < CERVICAL_Z_MM]


# Desa el fitxer escrivint primer un temporal i substituint-lo després, perquè si el
# programa falla a mitges no quedi un fitxer trencat.
def save_cargols(path, pacient_id, cargols):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(
            {"pacient": pacient_id, "marc": "TAC LPS (mm)", "cargols": cargols},
            f,
            indent=2,
            ensure_ascii=False,
        )
    os.replace(tmp, path)
