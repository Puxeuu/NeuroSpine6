# Anàlisi del TAC al voltant d'un cargol: la densitat de l'os on mossegaria la rosca i
# el mapa d'os que es mostra al planificador. Tot són números del TAC (unitats
# Hounsfield, HU), sense dibuixar res. Només és informació per al cirurgià: no decideix
# si un cargol és bo o dolent ni bloqueja res.

import numpy as np
from scipy import ndimage as ndi
from scipy.ndimage import map_coordinates

# Constants. HU_LOW i HU_OK són els valors de referència de densitat de la bibliografia:
# per sota de 110 HU l'os és probablement osteoporòtic i per sobre de 160 HU és poc
# probable. STEP_MM, N_THETA i ENTRY_SKIP_MM defineixen el mostreig del cargol (un punt
# cada 0,5 mm, 24 punts al voltant i els 2 primers mm descartats). HU_BONE és el llindar
# per considerar que un vòxel és os, FIT_MARGIN_MM el marge d'os que ha de quedar al
# voltant del cargol i HU_POROUS el llindar per sota del qual l'os es considera porós.
HU_LOW = 110.0
HU_OK = 160.0

STEP_MM = 0.5
N_THETA = 24
ENTRY_SKIP_MM = 2.0
HU_BONE = 150.0
FIT_MARGIN_MM = 0.5
HU_POROUS = 180.0


# Llegeix el TAC en punts qualssevol. Guarda el volum, la mida del vòxel i l'origen, i
# el mètode hu() converteix punts en mil·límetres a índexs del volum i interpola
# linealment (map_coordinates) entre vòxels veïns.
class CTSampler:

    def __init__(self, vol_zyx, spacing_xyz, origin_xyz):
        self.vol = vol_zyx
        self.sp = np.asarray(spacing_xyz, dtype=float)
        self.org = np.asarray(origin_xyz, dtype=float)

    def hu(self, pts_mm):
        pts = np.asarray(pts_mm, dtype=float).reshape(-1, 3)
        idx = (pts - self.org) / self.sp
        return map_coordinates(
            self.vol, [idx[:, 2], idx[:, 1], idx[:, 0]], order=1, mode="nearest"
        ).astype(float)


# Dona dos vectors perpendiculars entre ells i a la direcció d, que serveixen per
# dibuixar cercles al voltant del cargol. Es tria una referència auxiliar que no sigui
# gairebé paral·lela a d.
def perpendicular_frame(d):
    d = np.asarray(d, dtype=float)
    ref = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(d, ref)
    u /= np.linalg.norm(u)
    v = np.cross(d, u)
    return u, v


# Calcula la densitat on la rosca mossega. Recorre l'eix del cargol cada 0,5 mm i, a
# cada punt, mesura la HU en 24 punts d'un anell al voltant, a dos radis (el 75 % i el
# 95 % del radi del cargol). Retorna el perfil (HU mitjana al llarg del cargol) i la
# mitjana a partir de 2 mm de l'entrada (anchor_hu), que és el valor que es mostra. Si
# el cargol fa menys d'1 mm, no es calcula.
def screw_density(sampler, p0_mm, p1_mm, diam_mm):
    p0 = np.asarray(p0_mm, dtype=float)
    p1 = np.asarray(p1_mm, dtype=float)
    L = float(np.linalg.norm(p1 - p0))
    if L < 1.0:
        return None
    d = (p1 - p0) / L
    u, v = perpendicular_frame(d)
    t = np.arange(0.0, L + 1e-9, STEP_MM)
    theta = np.linspace(0.0, 2.0 * np.pi, N_THETA, endpoint=False)
    ring = np.cos(theta)[:, None] * u[None, :] + np.sin(theta)[:, None] * v[None, :]
    axis = p0[None, :] + t[:, None] * d[None, :]
    R = diam_mm / 2.0
    hu = np.stack(
        [
            sampler.hu(axis[:, None, :] + r * ring[None, :, :]).reshape(len(t), -1)
            for r in (0.75 * R, 0.95 * R)
        ],
        axis=1,
    ).reshape(len(t), -1)
    inside = t >= ENTRY_SKIP_MM
    mean = float(hu[inside].mean()) if inside.any() else float(hu.mean())
    return {"length_mm": L, "profile": (t, hu.mean(axis=1)), "anchor_hu": mean}


# Defineix què és os en un tall: suavitza amb un filtre gaussià, marca com a os el que
# supera 150 HU, treu soroll amb una obertura, elimina les illes massa petites i tanca
# els forats petits.
def bone_mask(hu, spacing_rows_cols):
    sm = ndi.gaussian_filter(hu.astype(np.float32), 1.0)
    bone = ndi.binary_opening(sm >= HU_BONE, iterations=1)
    lab, n = ndi.label(bone)
    if n:
        sizes = ndi.sum(bone, lab, range(1, n + 1))
        vox = float(np.prod(spacing_rows_cols))
        bone = np.isin(
            lab,
            1 + np.where(sizes * vox >= 20.0 * (vox ** (1.0 / bone.ndim)) ** (bone.ndim - 2))[0],
        )
    return ndi.binary_closing(bone, iterations=2), sm


# Dibuixa el mapa d'os d'un tall. Per a cada píxel calcula la distància a la vora de
# l'os (transformada de distància). Els píxels on hi cap el cargol amb el marge d'os
# (radi més 0,5 mm) es pinten de blanc; els que són a més d'1,5 mm de la vora i tenen
# menys de 180 HU, de vermell (os porós).
def bone_map_rgba(hu_slice, spacing_rows_cols, diam_mm):
    bone, sm = bone_mask(hu_slice, spacing_rows_cols)
    dist = ndi.distance_transform_edt(bone, sampling=spacing_rows_cols)
    rgba = np.zeros(hu_slice.shape + (4,), dtype=np.uint8)
    rgba[dist >= diam_mm / 2.0 + FIT_MARGIN_MM] = (255, 255, 255, 95)
    rgba[(dist >= 1.5) & (sm < HU_POROUS)] = (255, 69, 58, 150)
    return rgba
