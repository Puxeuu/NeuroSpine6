# Forma del cargol. Aquí es defineix com és un cargol (cap, cos amb rosca i punta
# cònica) i es calcula (1) el tall exacte que fa un pla del TAC amb aquest sòlid, que és
# el que es dibuixa a les vistes axial, sagital i coronal, i (2) la malla 3D que es
# dibuixa al visor 3D i a la pantalla del robot. El cargol és un sòlid de revolució:
# només cal el perfil (el radi a cada punt de l'eix). Les longituds es mesuren des de
# l'entrada fins a la punta; el cap queda a fora de l'os.

import numpy as np

# Proporcions de la forma, en funció del diàmetre: el cap fa 1,65 vegades el radi
# d'amplada i 1,8 vegades el diàmetre d'alçada; el coll s'estreny en una fracció del
# cap; la punta mesura un diàmetre de llargada (com a màxim el 30 % del cargol) i acaba
# amb un radi del 20 %; el nucli de la rosca és el 70 % del radi; el pas de rosca són
# 2,5 mm. N_SAMPLES i N_CIRCLE són la finesa del càlcul i del dibuix.
HEAD_WIDTH = 1.65
HEAD_HEIGHT = 1.8
NECK_FRAC = 0.25
TIP_LEN = 1.0
TIP_MAX_FRAC = 0.3
TIP_RADIUS = 0.2
CORE = 0.7
PITCH_MM = 2.5
N_SAMPLES = 900
N_CIRCLE = 72


# El perfil del cargol: cinc punts al llarg de l'eix i el radi a cadascun, que
# defineixen el cap, el coll, el cos i la punta. Entre punts es va interpolant.
def screw_profile(length, diam):
    R = diam / 2.0
    H = HEAD_HEIGHT * diam
    T = min(TIP_LEN * diam, TIP_MAX_FRAC * length)
    s = np.array([-H, -NECK_FRAC * H, 0.0, length - T, length])
    r = np.array([HEAD_WIDTH * R, HEAD_WIDTH * R, R, R, TIP_RADIUS * R])
    return s, r


# Retorna una funció que dona el radi a qualsevol punt de l'eix (o -1 si és fora del
# cargol). Amb core=True és el radi del nucli de la rosca i no inclou el cap.
def _radius_fn(length, diam, core):
    s_k, r_k = screw_profile(length, diam)
    lo = 0.0 if core else s_k[0]
    scale = CORE if core else 1.0

    def fn(s):
        s = np.asarray(s, dtype=float)
        r = np.interp(s, s_k, r_k) * scale
        return np.where((s >= lo - 1e-9) & (s <= length + 1e-9), r, -1.0)

    return fn, lo


# Dos vectors que fan la base d'un pla a partir de la seva normal.
def _plane_basis(n):
    ref = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    e1 = np.cross(n, ref)
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


# El càlcul geomètric del tall. El pla és el conjunt de punts amb n·x = c. Si el pla és
# perpendicular a l'eix del cargol, el tall és un cercle. Si no, el tall és una zona al
# llarg de l'eix: es busquen els trams de l'eix on el radi supera la distància al pla, i
# es construeix el contorn amb dos costats. Les vores dels trams es troben amb bisecció
# (40 passos) i els talls poden sortir com a diverses peces separades.
def _sections(p0, u, length, diam, n, c, core):
    rfn, lo = _radius_fn(length, diam, core)
    hi = length
    nu = float(np.dot(n, u))
    nperp = n - nu * u
    k = float(np.linalg.norm(nperp))
    d00 = c - float(np.dot(n, p0))

    if k < 1e-6:
        s_star = d00 / nu
        r = float(rfn(s_star))
        if r <= 0.0:
            return []
        e1, e2 = _plane_basis(n)
        th = np.linspace(0.0, 2.0 * np.pi, N_CIRCLE, endpoint=False)
        ctr = p0 + s_star * u
        return [ctr + r * (np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2)]

    m = nperp / k
    w = np.cross(u, n) / k
    r_max = float(np.max(screw_profile(length, diam)[1])) * (CORE if core else 1.0)

    if abs(nu) > 1e-12:
        a = (d00 - r_max * k) / nu
        b = (d00 + r_max * k) / nu
        a, b = max(min(a, b), lo), min(max(a, b), hi)
    elif abs(d00) <= r_max * k:
        a, b = lo, hi
    else:
        return []
    if b <= a:
        return []

    knots = screw_profile(length, diam)[0]
    ss = np.union1d(np.linspace(a, b, N_SAMPLES), knots[(knots > a) & (knots < b)])

    def f(s):
        return rfn(s) - np.abs(d00 - s * nu) / k

    fv = f(ss)
    ok = fv >= 0.0
    if not ok.any():
        return []

    def edge(s_in, s_out):
        for _ in range(40):
            mid = 0.5 * (s_in + s_out)
            if f(mid) >= 0.0:
                s_in = mid
            else:
                s_out = mid
        return s_in

    polys = []
    idx = np.flatnonzero(ok)
    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
    for run in runs:
        s_run = ss[run]
        i0, i1 = run[0], run[-1]
        if i0 > 0:
            s_run = np.concatenate([[edge(ss[i0], ss[i0 - 1])], s_run])
        if i1 < len(ss) - 1:
            s_run = np.concatenate([s_run, [edge(ss[i1], ss[i1 + 1])]])
        off = (d00 - s_run * nu) / k
        h = np.sqrt(np.clip(rfn(s_run) ** 2 - off**2, 0.0, None))
        ctr = p0[None, :] + s_run[:, None] * u[None, :] + off[:, None] * m[None, :]
        left = ctr + h[:, None] * w[None, :]
        right = ctr - h[:, None] * w[None, :]
        polys.append(np.vstack([left, right[::-1]]))
    return polys


# Retorna el que s'ha de dibuixar en un tall: el contorn exterior, el nucli i les línies
# de rosca (una cada 2,5 mm, només si el pla és prou inclinat respecte a l'eix). Si el
# pla no toca el cargol, retorna None.
def screw_section(p0, p1, diam, normal, offset):
    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    v = p1 - p0
    length = float(np.linalg.norm(v))
    if length < 1e-6:
        return None
    u = v / length
    outer = _sections(p0, u, length, diam, n, offset, core=False)
    if not outer:
        return None
    core = _sections(p0, u, length, diam, n, offset, core=True)

    threads = []
    nu = float(np.dot(n, u))
    nperp = n - nu * u
    k = float(np.linalg.norm(nperp))
    if k > 0.2:
        m = nperp / k
        w = np.cross(u, n) / k
        d00 = offset - float(np.dot(n, p0))
        rfn, _ = _radius_fn(length, diam, core=False)
        s_k, _ = screw_profile(length, diam)
        for s in np.arange(PITCH_MM, s_k[3], PITCH_MM):
            off = (d00 - s * nu) / k
            r = float(rfn(s))
            if r > 0.0 and abs(off) < r:
                h = np.sqrt(r * r - off * off)
                ctr = p0 + s * u + off * m
                threads.append(np.array([ctr + h * w, ctr - h * w]))

    return {"outer": outer, "core": core, "threads": threads}


# Malla 3D: es fan anells de punts al llarg del perfil, es cobreixen amb triangles i es
# tanquen les dues puntes. Després es col·loca amb una transformació que porta l'eix Z
# cap a la direcció del cargol, a la posició de l'entrada. L'escala permet fer-lo més
# gros al visor.
def screw_mesh(p0, p1, diam, scale=1.0, resolution=48):
    import pyvista as pv

    p0 = np.asarray(p0, dtype=float)
    p1 = np.asarray(p1, dtype=float)
    v = p1 - p0
    length = float(np.linalg.norm(v))
    if length < 1e-9:
        return None
    s_k, r_k = screw_profile(length / scale, diam)
    s_k = s_k * scale
    r_k = r_k * scale
    th = np.linspace(0.0, 2.0 * np.pi, resolution, endpoint=False)
    nr, nt = len(s_k), resolution
    ring = np.stack([np.cos(th), np.sin(th)], axis=1)
    rings = np.concatenate(
        [np.column_stack([r * ring, np.full(nt, sk)]) for sk, r in zip(s_k, r_k)]
    )
    pts = np.vstack([rings, [[0.0, 0.0, s_k[0]], [0.0, 0.0, s_k[-1]]]])
    c0, c1 = nr * nt, nr * nt + 1
    faces = []
    for i in range(nr - 1):
        for j in range(nt):
            a0, a1 = i * nt + j, i * nt + (j + 1) % nt
            b0, b1 = a0 + nt, a1 + nt
            faces += [3, a0, a1, b1, 3, a0, b1, b0]
    for j in range(nt):
        faces += [3, c0, (j + 1) % nt, j]
        last = (nr - 1) * nt
        faces += [3, c1, last + j, last + (j + 1) % nt]
    solid = pv.PolyData(pts, np.array(faces)).compute_normals(auto_orient_normals=True)
    z = v / length
    x = np.cross(z, [1.0, 0.0, 0.0] if abs(z[0]) < 0.9 else [0.0, 1.0, 0.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, p0
    return solid.transform(T, inplace=False)
