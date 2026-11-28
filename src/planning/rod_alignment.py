# POSAR ELS CARGOLS EN FILERA PERQUÈ LA BARRA HI PASSI
#
# La barra uneix els caps dels cargols d'un costat. Es prova de posar cada cargol una mica
# diferent, es puntua cada manera i es proposa la millor combinació. El cirurgià accepta o
# descarta. Només sap d'os: NO coneix la medul·la ni les artèries.
#
# 1. COM SAP ON ÉS L'OS (BoneField). Directament del TAC amb les HU. 
#      a) se suavitza una mica per treure soroll;
#      b) més de 150 HU = os; menys = no os;
#      c) s'esborren taquetes soltes i es tanquen forats petits (menys de 8 mm²);
#      d) per a cada punt d'os es mesura a quants mm té la vora (mapa de distàncies).
#
# 2. VARIANTS (candidates): unes 10.000 per cargol. Entrada moguda fins a 3 mm (de mm en
#    mm), inclinació fins a 10° (de 2,5° en 2,5°) i profunditat de -3 a +3 mm.
#
# 3. FILTRE: fora si l'entrada queda enfonsada més d'1 mm o a més de 3 mm fora de l'os.
#    La llargada s'ajusta perquè quedi radi + 0,5 mm d'os al voltant (fit_lengths); si
#    cal escurçar-lo per sota de 12 mm o del 70 % de l'original, fora. Si l'original ja
#    tenia menys marge o pitjor entrada, es tolera igual que ell. De les que deixen el cap al
#    mateix lloc (0,5 mm), només es guarda la que menys canvia.
#
# 4. PUNTS DE PENALITZACIÓ (screw_options, bend_terms). Menys és millor:
#      cap fora de la filera (vist de darrere i de costat) ... (mm)² x 1
#      falta d'os al voltant (menys de 0,5 mm de marge) ...... (mm que falten)² x 25
#      os porós (menys de 180 HU) al voltant ................. (% del cargol) x 0,05
#      moure l'entrada / inclinar / canviar profunditat ...... mm² x 0,01 / graus² x 0,001
#                                                              / mm² x 0,002
#    Exemples: 1 mm fora de filera = 1 punt; moure l'entrada 2 mm = 0,04 punts.
#    El cap (per on passa la barra) és 6 mm enrere de l'entrada. «Fora de filera» es mira
#    de tres en tres: quant s'aparta el del mig de la recta dels dos veïns.
#
# 5. TRIAR (_solve): una variant per cargol amb el mínim de punts entre tots. Provar totes
#    les combinacions és impossible (10.000 elevat al nombre de cargols), així que primer
#    es fa programació dinàmica amb menys variants (avança cargol a cargol recordant el
#    millor camí) i després es repassa cada cargol amb totes, amb els veïns quiets.
#    És una solució molt bona, però no està demostrat que sigui la millor possible.
#
# 6. RESULTAT (propose_rod, summarize): nova entrada i punta de cada cargol i les mesures
#    d'abans i després. L'original sempre és una opció; un cargol bloquejat no es mou.
#    Els pesos (PARAMS) es van triar provant 24 combinacions.

import numpy as np
from scipy import ndimage as ndi
from scipy.ndimage import map_coordinates

from src.planning.screw_analysis import perpendicular_frame as frame

# Constants. HU_BONE és el llindar d'os; HU_POROUS el d'os porós; MARGIN_MM el marge
# d'os que ha de quedar al voltant del cargol; HOLE_MM2 la superfície màxima dels forats
# que es consideren soroll i es tanquen; HEAD_MM els mil·límetres que es compta enrere
# de l'entrada, on queda el cap del cargol (la barra passa pels caps).
HU_BONE = 150.0
HU_POROUS = 180.0
MARGIN_MM = 0.5
HOLE_MM2 = 8.0
HEAD_MM = 6.0
# Paràmetres de l'optimització. Els tres primers són els marges de variació permesos:
# desplaçament de l'entrada (mm), inclinació (graus) i profunditat (mm). Els pesos (w_*)
# són el preu de cada cosa: w_pos i w_lat penalitzen el desalineament dels caps en cada
# vista, w_porous l'os porós i w_shift, w_tilt, w_depth i w_length el fet de separar-se
# de la posició original. Aquests valors es van triar provant 24 combinacions de pesos i
# quedant-se amb un dels que menys mou els cargols.
PARAMS = {
    "shift_mm": 3.0,
    "tilt_deg": 10.0,
    "depth_mm": 3.0,
    "w_pos": 1.0,
    "w_lat": 1.0,
    "w_porous": 0.05,
    "w_shift": 0.01,
    "w_tilt": 0.001,
    "w_depth": 0.002,
    "w_length": 0.0,
}
# Rangs d'acceptació: com a màxim quant pot quedar enfonsat el cap respecte a la
# superfície (SINK_MM) o sortit (PROUD_MM), longitud mínima i la seva fracció respecte a
# l'original (MIN_LEN_MM, MIN_LEN_FRAC), allargament màxim (EXTRA_LEN_MM) i la mida de
# les cel·les amb què es redueix el nombre de variants (CELL_MM i FINE_MM).
SINK_MM = 1.0
PROUD_MM = 3.0
MIN_LEN_MM = 12.0
MIN_LEN_FRAC = 0.7
EXTRA_LEN_MM = 4.0
CELL_MM = 1.5
FINE_MM = 0.5


# Mapa de l'os d'una regió. S'escull un tros del TAC entre dos punts, se suavitza i es
# marca com a os el que supera 150 HU; s'hi treu soroll, es tanquen els forats petits i
# es calcula, per a cada vòxel, la distància fins a la vora de l'os (transformada de
# distància, EDT). Amb això es pot saber en qualsevol punt quant lluny de la vora és:
# més de zero vol dir dins de l'os.
class BoneField:

    def __init__(self, vol_zyx, spacing_xyz, origin_xyz, lo_mm, hi_mm):
        sp = np.asarray(spacing_xyz, float)
        org = np.asarray(origin_xyz, float)
        i0 = np.maximum(np.floor((np.asarray(lo_mm) - org) / sp).astype(int), 0)
        i1 = np.minimum(
            np.ceil((np.asarray(hi_mm) - org) / sp).astype(int) + 1, np.array(vol_zyx.shape[::-1])
        )
        self.sp = sp
        self.org = org + i0 * sp
        self.hu = vol_zyx[i0[2] : i1[2], i0[1] : i1[1], i0[0] : i1[0]].astype(np.float32)
        sm = ndi.gaussian_filter(self.hu, 1.0)
        bone = ndi.binary_opening(sm >= HU_BONE, iterations=1)
        bone = ndi.binary_closing(bone, iterations=2)
        px = sp[0] * sp[1]
        for k in range(bone.shape[0]):
            holes = ndi.binary_fill_holes(bone[k]) & ~bone[k]
            lab, n = ndi.label(holes)
            if n:
                area = ndi.sum(holes, lab, range(1, n + 1)) * px
                bone[k] |= np.isin(lab, 1 + np.where(area < HOLE_MM2)[0])
        self.bone = bone
        self.edt = ndi.distance_transform_edt(bone, sampling=(sp[2], sp[1], sp[0])).astype(
            np.float32
        )

    # Converteix punts en mil·límetres a índexs del volum retallat.
    def _idx(self, pts):
        q = (np.asarray(pts, float).reshape(-1, 3) - self.org) / self.sp
        return [q[:, 2], q[:, 1], q[:, 0]]

    # Distància a la vora de l'os en uns punts, interpolant.
    def dist(self, pts):
        return map_coordinates(self.edt, self._idx(pts), order=1, mode="constant", cval=0.0)

    # HU del TAC en uns punts, interpolant.
    def sample_hu(self, pts):
        return map_coordinates(self.hu, self._idx(pts), order=1, mode="nearest")


# Mesura com queda un conjunt de cargols candidats. Per a cada un, recorre l'eix cada
# 0,5 mm, troba on entra a l'os i, en el tram del nucli (de 3 mm després de l'entrada
# fins a 1,5 mm abans de la punta), la mínima distància a la vora de l'os (fit). El
# marge és fit menys el radi del cargol. També mesura el percentatge de mostres per sota
# de 180 HU en dos anells al voltant (75 % i 95 % del radi), que és el percentatge de
# porositat, i la HU mitjana.
def evaluate(field, entries, dirs, length, diam, step=0.5, n_theta=12):
    entries = np.asarray(entries, float).reshape(-1, 3)
    dirs = np.asarray(dirs, float).reshape(-1, 3)
    n = len(entries)
    Ls = np.broadcast_to(np.asarray(length, float), (n,))
    t = np.arange(0.0, Ls.max() + 1e-9, step)
    axis = entries[:, None, :] + t[None, :, None] * dirs[:, None, :]
    dist = field.dist(axis).reshape(n, len(t))
    inb = dist > 0.3
    t_in = np.where(inb.any(axis=1), t[np.argmax(inb, axis=1)], Ls)
    core = (t[None, :] >= t_in[:, None] + 3.0) & (t[None, :] <= Ls[:, None] - 1.5)
    fit = np.where(core.any(axis=1), np.where(core, dist, np.inf).min(axis=1), 0.0)
    R = diam / 2.0
    th = np.linspace(0, 2 * np.pi, n_theta, endpoint=False)
    hu_all = []
    for i in range(n):
        u, v = frame(dirs[i])
        ring = np.cos(th)[:, None] * u + np.sin(th)[:, None] * v
        sel = (t >= t_in[i] + 2.0) & (t <= Ls[i])
        pts = (
            axis[i][sel][:, None, None, :]
            + np.array([0.75 * R, 0.95 * R])[None, :, None, None] * ring[None, None, :, :]
        )
        hu_all.append(field.sample_hu(pts))
    porous = np.array([(h < HU_POROUS).mean() * 100.0 if h.size else 100.0 for h in hu_all])
    hu = np.array([h.mean() if h.size else 0.0 for h in hu_all])
    return {"fit": fit, "margin": fit - R, "porous": porous, "hu": hu}


# Gira la direcció d dos angles petits, a cap a u i b cap a v.
def rotate(d, u, v, a, b):
    d2 = d + np.tan(a)[:, None] * u + np.tan(b)[:, None] * v
    return d2 / np.linalg.norm(d2, axis=1, keepdims=True)


# Genera totes les variants d'un cargol: entrades desplaçades en un cercle (de pas 1
# mm), inclinacions en un cercle (de pas 2,5 graus) i profunditats (de pas 1 mm) al
# llarg de la nova direcció. Són unes 10.000 variants per cargol. Retorna les entrades,
# les direccions, i el valor de cada desplaçament, inclinació i profunditat.
def candidates(p0, p1, shift_mm, tilt_deg, depth_mm, s_step=1.0, a_step=2.5, d_step=1.0):
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    L = float(np.linalg.norm(p1 - p0))
    d = (p1 - p0) / L
    u, v = frame(d)
    s = np.arange(-shift_mm, shift_mm + 1e-9, s_step)
    su, sv = np.meshgrid(s, s)
    keep = su**2 + sv**2 <= shift_mm**2 + 1e-9
    su, sv = su[keep], sv[keep]
    a = np.radians(np.arange(-tilt_deg, tilt_deg + 1e-9, a_step))
    aa, bb = np.meshgrid(a, a)
    keep = np.hypot(aa, bb) <= np.radians(tilt_deg) + 1e-9
    aa, bb = aa[keep], bb[keep]
    ks = np.arange(-depth_mm, depth_mm + 1e-9, d_step)
    S, A, K = len(su), len(aa), len(ks)
    base = p0[None] + su[:, None] * u + sv[:, None] * v
    dirs = rotate(np.repeat(d[None], A, 0), u, v, aa, bb)
    E = np.repeat(base, A, axis=0)
    D = np.tile(dirs, (S, 1))
    shift = np.repeat(np.hypot(su, sv), A)
    tilt = np.degrees(np.tile(np.hypot(aa, bb), S))
    kk = np.repeat(ks, S * A)
    E = np.tile(E, (K, 1)) + kk[:, None] * np.tile(D, (K, 1))
    D = np.tile(D, (K, 1))
    return E, D, np.tile(shift, K), np.tile(tilt, K), kk, L


# Posició del cap del cargol: 6 mm enrere de l'entrada, en la direcció contrària a la
# del cargol.
def head(entry, d):
    return np.asarray(entry) - HEAD_MM * np.asarray(d)


# Calcula com queda l'entrada respecte a la superfície de l'os: positiu si la superfície
# és endavant (el cargol comença a l'aire) i negatiu si l'entrada ja és dins. Serveix
# per descartar variants amb l'entrada massa enfonsada o massa lluny de l'os.
def seat_offset(field, E, D):
    t = np.arange(-10.0, 10.01, 0.5)
    pts = E[:, None, :] + t[None, :, None] * D[:, None, :]
    inb = field.dist(pts).reshape(len(E), len(t)) > 0.3
    i0 = int(np.argmin(np.abs(t)))
    out = np.full(len(E), np.inf)
    inside = inb[:, i0]
    fwd = inb[:, i0:]
    hit = fwd.any(axis=1)
    out[hit] = t[i0:][np.argmax(fwd, axis=1)][hit]
    back = ~inb[:, : i0 + 1][:, ::-1]
    has = back.any(axis=1)
    sink = -t[: i0 + 1][::-1][np.argmax(back, axis=1)]
    out[inside] = np.where(has[inside], -sink[inside], -10.0)
    return out


# Per a cada variant, tria la llargada més gran que mantingui el marge d'os des de 3 mm
# després de l'entrada, sense passar de la llargada desitjada ni de la màxima. Marca com
# a invàlides les que no arriben a la llargada mínima.
def fit_lengths(field, E, D, L_target, L_min, L_max, thr):
    t = np.arange(0.0, L_max + 1e-9, 0.5)
    dist = field.dist(E[:, None, :] + t[None, :, None] * D[:, None, :]).reshape(len(E), len(t))
    inb = dist > 0.3
    t_in = np.where(inb.any(axis=1), t[np.argmax(inb, axis=1)], L_max)
    run = np.minimum.accumulate(np.where(t[None, :] >= t_in[:, None] + 3.0, dist, np.inf), axis=1)
    ok = run >= thr
    last = len(t) - 1 - np.argmax(ok[:, ::-1], axis=1)
    L_safe = np.where(ok.any(axis=1), t[last] + 1.5, 0.0)
    L = np.minimum(L_target, np.minimum(L_safe, L_max))
    return L, L >= L_min


# Fa la llista de variants d'un cargol amb el seu cost. La primera sempre és la posició
# original. Si el cargol està bloquejat, només es dona l'original. Si no, es generen les
# variants, es descarten les que tenen l'entrada fora de rang o que no tenen prou os, es
# redueix el nombre quedant-se amb la de menys canvi per cada cel·la de 0,5 mm del cap,
# i es calcula el cost: la penalització per separar-se de l'original, més el percentatge
# de porositat pel seu pes, més una penalització gran (25 per marge al quadrat) si el
# marge d'os baixa de 0,5 mm.
def screw_options(field, s, params=None):
    P = {**PARAMS, **(params or {})}
    p0, p1 = np.asarray(s["p0"], float), np.asarray(s["p1"], float)
    L0 = float(np.linalg.norm(p1 - p0))
    d0 = (p1 - p0) / L0
    R = s["diam"] / 2.0
    base = evaluate(field, [p0], [d0], L0, s["diam"])
    base_fit = float(base["fit"][0])
    base_seat = float(seat_offset(field, p0[None], d0[None])[0])
    keep0 = {
        "entry": p0[None],
        "dir": d0[None],
        "L": np.array([L0]),
        "shift": np.zeros(1),
        "tilt": np.zeros(1),
        "depth": np.zeros(1),
        "porous": base["porous"].copy(),
        "hu": base["hu"].copy(),
        "margin": base["margin"].copy(),
    }
    if s.get("locked"):
        keep0["cost"] = np.zeros(1)
        keep0["head"] = head(keep0["entry"], keep0["dir"])
        return keep0
    E, D, sh, tl, kk, _ = candidates(p0, p1, P["shift_mm"], P["tilt_deg"], P["depth_mm"])
    thr = min(R + MARGIN_MM, base_fit)
    seat = seat_offset(field, E, D)
    L_min = max(MIN_LEN_MM, MIN_LEN_FRAC * L0)
    L_max = L0 + EXTRA_LEN_MM
    good = (seat >= min(base_seat, -SINK_MM)) & (seat <= max(base_seat, PROUD_MM))
    E, D, sh, tl, kk = E[good], D[good], sh[good], tl[good], kk[good]
    L, ok = fit_lengths(field, E, D, L0 - kk, L_min, L_max, thr)
    E, D, sh, tl, kk, L = E[ok], D[ok], sh[ok], tl[ok], kk[ok], L[ok]
    if len(E) == 0:
        keep0["cost"] = np.zeros(1)
        keep0["head"] = head(keep0["entry"], keep0["dir"])
        return keep0
    pre = (
        P["w_shift"] * sh**2
        + P["w_tilt"] * tl**2
        + P["w_depth"] * kk**2
        + P["w_length"] * (L - L0) ** 2
    )
    H = head(E, D)
    cells = np.round(H / FINE_MM).astype(np.int64)
    order = np.argsort(pre)
    _, first = np.unique(cells[order], axis=0, return_index=True)
    pick = order[first]
    E, D, sh, tl, kk, L, pre, H = (
        E[pick],
        D[pick],
        sh[pick],
        tl[pick],
        kk[pick],
        L[pick],
        pre[pick],
        H[pick],
    )
    ev = evaluate(field, E, D, L, s["diam"])
    deficit = np.maximum(0.0, MARGIN_MM - ev["margin"])
    cost = pre + P["w_porous"] * ev["porous"] + 25.0 * deficit**2
    return {
        "entry": np.vstack([p0[None], E]),
        "dir": np.vstack([d0[None], D]),
        "L": np.r_[L0, L],
        "shift": np.r_[0.0, sh],
        "tilt": np.r_[0.0, tl],
        "depth": np.r_[0.0, kk],
        "porous": np.r_[base["porous"], ev["porous"]],
        "hu": np.r_[base["hu"], ev["hu"]],
        "margin": np.r_[base["margin"], ev["margin"]],
        "cost": np.r_[
            P["w_porous"] * base["porous"]
            + 25.0 * max(0.0, MARGIN_MM - float(base["margin"][0])) ** 2,
            cost,
        ],
        "head": np.vstack([head(p0, d0)[None], H]),
    }


# Redueix les variants a una per cel·la de la mida donada segons la posició del cap,
# escollint la de menor cost. Fa que la cerca de la combinació sigui assequible.
def _thin(o, cell):
    cells = np.round(o["head"] / cell).astype(np.int64)
    order = np.argsort(o["cost"])
    _, first = np.unique(cells[order], axis=0, return_index=True)
    return order[first]


# Mesura quant s'aparta el cap H1 de la recta que va de H0 a H2, interpolant per
# l'alçada (z). L'error en x es pesa amb w_pos i el d'y amb w_lat, i es retorna la suma
# de quadrats. Són els costos que fan que els caps quedin en línia.
def bend_terms(H0, H1, H2, w_pos, w_lat):
    t = (H1[..., 2] - H0[..., 2]) / np.where(
        np.abs(H2[..., 2] - H0[..., 2]) < 1e-6, 1e-6, H2[..., 2] - H0[..., 2]
    )
    ex = H1[..., 0] - (H0[..., 0] + t * (H2[..., 0] - H0[..., 0]))
    ey = H1[..., 1] - (H0[..., 1] + t * (H2[..., 1] - H0[..., 1]))
    return w_pos * ex**2 + w_lat * ey**2


# Desalineament de la barra en les dues vistes: l'arrel de la mitjana dels quadrats de
# l'error de cada cap interior respecte la recta dels veïns, en x (vista posterior) i en
# y (vista lateral).
def rod_planes(heads):
    H = np.asarray(heads, float)
    if len(H) < 3:
        return 0.0, 0.0
    t = (H[1:-1, 2] - H[:-2, 2]) / (H[2:, 2] - H[:-2, 2])
    ex = H[1:-1, 0] - (H[:-2, 0] + t * (H[2:, 0] - H[:-2, 0]))
    ey = H[1:-1, 1] - (H[:-2, 1] + t * (H[2:, 1] - H[:-2, 1]))
    return float(np.sqrt(np.mean(ex**2))), float(np.sqrt(np.mean(ey**2)))


# Un sol número amb el desalineament total (la hipotenusa dels dos anteriors).
def rod_irregularity(heads):
    a, b = rod_planes(heads)
    return float(np.hypot(a, b))


# Tria una variant per cargol per minimitzar el cost total (cost de cada variant més els
# termes de desalineament de cada tres caps consecutius). Amb un o dos cargols, es tria
# la de menor cost de cadascun. Amb tres o més, es fa programació dinàmica: es va
# avançant cargol a cargol recordant, per a cada parella de variants consecutives, el
# millor camí fins aquí, i al final es reconstrueix el camí. Després hi ha un repàs
# final (fins a 12 voltes) que torna a optimitzar cada cargol amb els veïns fixats, per
# afinar el resultat perquè abans s'han fet servir cel·les més grosses.
def _solve(opts, P):
    n = len(opts)
    if n == 1:
        return [int(np.argmin(opts[0]["cost"]))]
    if n == 2:
        return [int(np.argmin(o["cost"])) for o in opts]
    subs = [_thin(o, CELL_MM) for o in opts]
    H = [o["head"][k] for o, k in zip(opts, subs)]
    C = [o["cost"][k] for o, k in zip(opts, subs)]
    V = C[0][:, None] + C[1][None, :]
    back = []
    for i in range(2, n):
        T = (
            V[:, :, None]
            + bend_terms(
                H[i - 2][:, None, None, :],
                H[i - 1][None, :, None, :],
                H[i][None, None, :, :],
                P["w_pos"],
                P["w_lat"],
            )
            + C[i][None, None, :]
        )
        arg = np.argmin(T, axis=0)
        V = np.take_along_axis(T, arg[None], axis=0)[0]
        back.append(arg)
    b, c = np.unravel_index(np.argmin(V), V.shape)
    pick = [int(b), int(c)]
    for arg in reversed(back):
        pick.insert(0, int(arg[pick[0], pick[1]]))
    cur = [int(k[p]) for k, p in zip(subs, pick)]
    for _ in range(12):
        changed = False
        for i in range(n):
            o = opts[i]
            tot = o["cost"].copy()
            H_i = o["head"]
            hs = [opts[j]["head"][cur[j]] for j in range(n)]
            if i >= 2:
                tot = tot + bend_terms(
                    hs[i - 2][None], hs[i - 1][None], H_i, P["w_pos"], P["w_lat"]
                )
            if 1 <= i <= n - 2:
                tot = tot + bend_terms(
                    hs[i - 1][None], H_i, hs[i + 1][None], P["w_pos"], P["w_lat"]
                )
            if i <= n - 3:
                tot = tot + bend_terms(
                    H_i, hs[i + 1][None], hs[i + 2][None], P["w_pos"], P["w_lat"]
                )
            k = int(np.argmin(tot))
            if k != cur[i]:
                cur[i] = k
                changed = True
        if not changed:
            break
    return cur


# Optimitza els cargols d'un costat: calcula les variants de cada un, resol la
# combinació i retorna per a cada cargol la nova entrada i punta i les mesures
# (porositat, HU, marge, desplaçament, inclinació, profunditat, llargada).
def optimize_side(field, screws, params=None, progress=None):
    P = {**PARAMS, **(params or {})}
    opts = []
    for j, s in enumerate(screws):
        opts.append(s["_opts"] if s.get("_opts") is not None else screw_options(field, s, P))
        if progress:
            progress(j + 1, len(screws))
    pick = _solve(opts, P)
    out = []
    for o, k in zip(opts, pick):
        e, d = o["entry"][k], o["dir"][k]
        out.append(
            {
                "p0": e,
                "p1": e + d * o["L"][k],
                "porous": float(o["porous"][k]),
                "hu": float(o["hu"][k]),
                "margin": float(o["margin"][k]),
                "shift": float(o["shift"][k]),
                "tilt": float(o["tilt"][k]),
                "depth": float(o["depth"][k]),
                "L": float(o["L"][k]),
            }
        )
    return out


# Mesura una distribució de cargols (per exemple la del cirurgià o la proposada):
# porositat, HU i marge de cada cargol, i el desalineament de la barra per costat. És el
# que dona els números de 'abans' i 'després'.
def summarize(field, screws_by_side):
    rep = {"rod": {}, "pos": {}, "lat": {}, "porous": [], "hu": [], "margin": []}
    for side, ss in screws_by_side.items():
        heads = []
        for s in ss:
            p0, p1 = np.asarray(s["p0"], float), np.asarray(s["p1"], float)
            L = float(np.linalg.norm(p1 - p0))
            d = (p1 - p0) / L
            ev = evaluate(field, [p0], [d], L, s["diam"])
            rep["porous"].append(float(ev["porous"][0]))
            rep["hu"].append(float(ev["hu"][0]))
            rep["margin"].append(float(ev["margin"][0]))
            heads.append(head(p0, d))
        rep["rod"][side] = rod_irregularity(heads)
        rep["pos"][side], rep["lat"][side] = rod_planes(heads)
    return rep


# Punt d'entrada. Agrupa els cargols per costat, els ordena per alçada de dalt a baix i
# optimitza cada costat per separat.
def propose_rod(field, screws, params=None, progress=None):
    sides = {}
    for i, s in enumerate(screws):
        sides.setdefault(s["side"], []).append(i)
    result = [None] * len(screws)
    for side, idx in sides.items():
        idx = sorted(idx, key=lambda i: -np.asarray(screws[i]["p0"])[2])
        res = optimize_side(field, [screws[i] for i in idx], params, progress=progress)
        for i, r in zip(idx, res):
            result[i] = r
    return result
