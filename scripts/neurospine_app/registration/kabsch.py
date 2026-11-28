# Matemàtica del registre: com trobar la transformació que porta els punts de la
# vèrtebra al TAC (model virtual, en mm) als mateixos punts mesurats amb el robot. Dues
# tècniques: Kabsch, que dona la millor transformació rígida (rotació i translació,
# sense escala) entre dos grups de punts que es corresponen un a un, i ICP, que l'afina
# fent servir ja no els punts marcats sinó tota la superfície de la vèrtebra.

import math
import numpy as np

from src.math.transforms import inverse_T


# KABSCH: «com he de girar i desplaçar els punts del TAC perquè caiguin sobre els que he
# tocat amb el robot?». Cal saber quin punt va amb quin (1 amb 1, 2 amb 2...). La peça no
# es deforma ni s'estira: només gira i es desplaça.
#   1. Es busca el centre de cada grup de punts.
#   2. Es posen els dos centres a zero: així ja només falta saber el gir.
#   3. Es resumeix en una taula 3x3 (H) com està orientat un grup respecte de l'altre.
#   4. Una operació d'àlgebra (SVD) treu d'aquesta taula el millor gir (R).
#   5. El desplaçament (t) és el que falta perquè el centre girat caigui sobre l'altre.
# «Millor» vol dir que la suma de les distàncies al quadrat és la més petita possible.
def kabsch(P_src, P_dst):
    P_src = np.asarray(P_src, dtype=np.float64)
    P_dst = np.asarray(P_dst, dtype=np.float64)

    if P_src.shape != P_dst.shape:
        raise ValueError(f"Formes incompatibles: {P_src.shape} vs {P_dst.shape}")
    if P_src.shape[1] != 3:
        raise ValueError(f"Els punts han de ser (N, 3), no {P_src.shape}")
    if P_src.shape[0] < 3:
        raise ValueError(f"Calen ≥ 3 punts, se n'han donat {P_src.shape[0]}")

    # Pas 1: centre (mitjana) de cada grup. src = TAC, dst = robot.
    c_src = P_src.mean(axis=0)
    c_dst = P_dst.mean(axis=0)

    # Pas 2: punts mesurats des del seu centre.
    Q_src = P_src - c_src
    Q_dst = P_dst - c_dst

    # Pas 3: H multiplica les coordenades de cada punt per les de la seva parella i ho suma.
    H = Q_src.T @ Q_dst
    # Pas 4: la SVD parteix H en gir (U), estirament (S) i gir (Vt). L'estirament es llença.
    U, S, Vt = np.linalg.svd(H)

    # Ajuntant els dos girs surt R. Si sortís un mirall (d = -1), D el corregeix.
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    R = Vt.T @ D @ U.T

    # Pas 5: desplaçament.
    t = c_dst - R @ c_src

    # Gir i desplaçament junts en una matriu 4x4.
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


# Aplica una T 4x4 a un punt o a una llista de punts.
def apply_T(T, points):
    T = np.asarray(T, dtype=np.float64)
    points = np.asarray(points, dtype=np.float64)

    single = points.ndim == 1
    if single:
        points = points[None, :]

    N = points.shape[0]
    homog = np.hstack([points, np.ones((N, 1))])
    transformed = (T @ homog.T).T[:, :3]
    return transformed[0] if single else transformed


# Distància entre cada punt transformat i el seu destí.
def residuals(T, P_src, P_dst):
    P_est = apply_T(T, P_src)
    return np.linalg.norm(P_est - np.asarray(P_dst), axis=1)


# Resum de l'error: arrel de la mitjana dels quadrats (RMSE), mitjana, màxim i l'error
# de cada punt.
def fit_quality(T, P_src, P_dst):
    errs = residuals(T, P_src, P_dst)
    return {
        "rmse": float(np.sqrt((errs**2).mean())),
        "mean": float(errs.mean()),
        "max": float(errs.max()),
        "per_point": errs,
    }


# Cercador del punt més proper d'una superfície 3D (la malla STL de la vèrtebra), amb un
# localitzador de cel·les de VTK perquè sigui ràpid.
class SurfaceLocator:
    def __init__(self, polydata):
        import vtk

        self._locator = vtk.vtkCellLocator()
        self._locator.SetDataSet(polydata)
        self._locator.BuildLocator()

        self._closest = [0.0, 0.0, 0.0]
        self._cellId = vtk.reference(0)
        self._subId = vtk.reference(0)
        self._dist2 = vtk.reference(0.0)

    # Punt més proper de la superfície.
    def closest_point(self, pt):
        p = [float(pt[0]), float(pt[1]), float(pt[2])]
        self._locator.FindClosestPoint(p, self._closest, self._cellId, self._subId, self._dist2)
        return np.array(self._closest, dtype=np.float64)

    # Distància a la superfície.
    def distance_to(self, pt):
        p = [float(pt[0]), float(pt[1]), float(pt[2])]
        self._locator.FindClosestPoint(p, self._closest, self._cellId, self._subId, self._dist2)
        return math.sqrt(self._dist2.get())

    # El punt més proper per a cada punt d'una llista.
    def closest_points_batch(self, pts):
        out = np.zeros_like(pts, dtype=np.float64)
        for i, p in enumerate(pts):
            out[i] = self.closest_point(p)
        return out


# ICP: afina el resultat de Kabsch. Kabsch confia que has tocat exactament el punt marcat,
# i amb la mà sempre et desvies una mica. L'ICP només demana que el punt tocat sigui en
# ALGUN lloc de la superfície de la vèrtebra. Es repeteix això:
#   1. Es porten els punts tocats al TAC amb la transformació actual.
#   2. Cada punt busca el punt de la superfície que té més a prop: aquesta és la parella.
#   3. Es descarta el 10 % de parelles més allunyades (segurament mal tocades).
#   4. Amb les parelles que queden es torna a fer Kabsch.
# Com que ara tot està més ben col·locat, les parelles noves són millors. S'acaba quan ja
# gairebé no es mou (menys de 0,005 mm), quan no millora o a les 50 voltes.
def icp_refine(
    P_captured, surface_locator, T_init, max_iterations=50, tolerance_mm=0.01, reject_ratio=None
):
    P_captured = np.asarray(P_captured, dtype=np.float64)
    T = np.asarray(T_init, dtype=np.float64).copy()

    history = []
    prev_mean_shift = None

    for it in range(max_iterations):
        # Pas 1: la inversa fa el camí al revés, del robot al TAC.
        T_inv = inverse_T(T)
        P_in_ct = apply_T(T_inv, P_captured)

        # Pas 2: la parella de cada punt és el punt més proper de la superfície.
        Q_correspondents = surface_locator.closest_points_batch(P_in_ct)

        dists = np.linalg.norm(P_in_ct - Q_correspondents, axis=1)

        # Pas 3: s'ordenen per distància i es queden les parelles bones (el 90 %).
        if reject_ratio is not None and 0 < reject_ratio < 1:
            keep_n = max(3, int(len(dists) * (1.0 - reject_ratio)))
            keep_idx = np.argsort(dists)[:keep_n]
            src_used = Q_correspondents[keep_idx]
            dst_used = P_captured[keep_idx]
        else:
            src_used = Q_correspondents
            dst_used = P_captured

        if len(src_used) < 3:
            break
        # Pas 4: Kabsch amb les parelles noves (superfície del TAC -> punt tocat).
        T_new = kabsch(src_used, dst_used)

        # Quant s'han mogut els punts respecte de la volta anterior?
        P_new = apply_T(T_new, Q_correspondents)
        P_old = apply_T(T, Q_correspondents)
        mean_shift = float(np.linalg.norm(P_new - P_old, axis=1).mean())

        history.append(
            {
                "iter": it,
                "mean_dist_to_surface_mm": float(dists.mean()),
                "rms_dist_to_surface_mm": float(np.sqrt((dists**2).mean())),
                "mean_shift_mm": mean_shift,
            }
        )

        T = T_new

        # Para si gairebé no s'ha mogut o si el moviment ja no canvia.
        if mean_shift < tolerance_mm:
            break
        if prev_mean_shift is not None and abs(prev_mean_shift - mean_shift) < 1e-6:
            break
        prev_mean_shift = mean_shift

    return T, history


# Error final: distància de cada punt palpat a la superfície de la vèrtebra amb la
# transformació trobada.
def surface_fit_quality(P_captured, surface_locator, T):
    P_captured = np.asarray(P_captured, dtype=np.float64)
    T_inv = inverse_T(T)
    P_in_ct = apply_T(T_inv, P_captured)
    dists = np.array([surface_locator.distance_to(p) for p in P_in_ct])
    return {
        "rmse": float(np.sqrt((dists**2).mean())),
        "mean": float(dists.mean()),
        "max": float(dists.max()),
        "per_point": dists,
    }
