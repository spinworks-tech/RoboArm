"""Confronto tra le serie di forme di collisione (manuali, contorni, ...): numeri e immagini.

Per ogni serie in FORME (braccio_hd1910_light.py), sulla stessa griglia di pose:
  - quante pose finiscono nel tavolo o fanno toccare due pezzi, e quanto costa il controllo
  - dove la serie non e' d'accordo con le forme manuali (il riferimento)
  - l'area raggiungibile dalla punta della pinza
  - quanto spazio occupano le forme rispetto ai pezzi veri, corpo per corpo

Immagini in docs/images/collisions/ (in inglese, per il README):
    disagreement.png   pose J2 x J3 colorate secondo chi le rifiuta
    reach.png          punte raggiungibili, vista di lato, per ogni serie
    extra_volume.png   volume in piu' delle forme rispetto ai pezzi, per corpo
    folded_pose.png    il braccio ripiegato con ogni serie disegnata (serve OpenGL: su un
                       server senza schermo usa xvfb-run, oppure --senza-render)

Uso:
    python confronta_collisioni.py
    python confronta_collisioni.py --passo 5 --senza-render     piu' veloce, griglia piu' rada
"""
import argparse
import time
from pathlib import Path

import mujoco
import numpy as np

from braccio_hd1910_light import CARTELLA, FORME, Collisioni

USCITA = CARTELLA.parents[2] / "docs" / "images" / "collisions"
RIFERIMENTO = "manuali"
NOMI = {"manuali": "Hand-made boxes", "contorni": "Part outlines"}
CORPI = {"world": "base", "spalla": "shoulder", "braccio": "upper arm", "avambraccio": "forearm",
         "dito_dx": "right finger", "dito_sx": "left finger"}
J1_GRADI = (0.0, 45.0)        # la base e' quadrata: 0 e 45 gradi sono i due casi estremi
POSA_PIEGATA = (0.0, -115.0, 140.0, 0.0)  # avambraccio e pinza nel tavolo e contro la base
COLORI = {"permessa": "#f1efe8", "rifiutata": "#8c8c8c", "solo_rif": "#2f6db5", "solo_serie": "#c0392b"}


def nome(serie):
    return NOMI.get(serie, serie)


# ------------------------------------------------------------------ pose
class Pose:
    def __init__(self, model):
        self.m, self.d = model, mujoco.MjData(model)
        adr = lambda n: model.jnt_qposadr[model.joint(n).id]
        self.qa = [adr(n) for n in ("J1", "J2", "J3", "J4")]
        self.dita = (adr("dito_dx"), adr("dito_sx"))
        self.tcp = model.site("tcp").id

    def imposta(self, q):
        """q in radianti; solo cinematica e collisioni, niente dinamica."""
        self.d.qpos[:] = 0
        self.d.qpos[self.qa] = q
        self.d.qpos[self.dita[0]], self.d.qpos[self.dita[1]] = 0.005 * q[3], -0.005 * q[3]
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)

    def urti(self):
        """(nel tavolo, pezzi che si toccano) dai contatti dell'ultima imposta()."""
        piano = mujoco.mjtGeom.mjGEOM_PLANE
        tavolo = pezzi = False
        for c in self.d.contact[:self.d.ncon]:
            if c.dist >= 0:
                continue
            if piano in (self.m.geom_type[c.geom[0]], self.m.geom_type[c.geom[1]]):
                tavolo = True
            else:
                pezzi = True
        return tavolo, pezzi


def griglia(model, passo):
    r2 = model.jnt_range[model.joint("J2").id]
    r3 = model.jnt_range[model.joint("J3").id]
    q2 = np.arange(r2[0], r2[1] + 1e-9, np.radians(passo))
    q3 = np.arange(r3[0], r3[1] + 1e-9, np.radians(passo))
    return q2, q3


def esplora(model, serie, q2, q3):
    """Per ogni J1: matrici (J2 x J3) di tavolo, pezzi e posizione della punta."""
    Collisioni(model, serie)
    p = Pose(model)
    ris = {"tavolo": {}, "pezzi": {}, "punta": {}}
    t0 = time.perf_counter()
    for j1 in J1_GRADI:
        tav = np.zeros((len(q2), len(q3)), bool)
        pez = np.zeros_like(tav)
        punta = np.zeros((len(q2), len(q3), 3))
        for i, a in enumerate(q2):
            for k, b in enumerate(q3):
                p.imposta([np.radians(j1), a, b, 0.0])
                tav[i, k], pez[i, k] = p.urti()
                punta[i, k] = p.d.site_xpos[p.tcp]
        ris["tavolo"][j1], ris["pezzi"][j1], ris["punta"][j1] = tav, pez, punta
    n = len(J1_GRADI) * len(q2) * len(q3)
    ris["us_posa"] = (time.perf_counter() - t0) / n * 1e6
    ris["forme"] = len(Collisioni(model, serie).gruppo[serie])
    return ris


# ------------------------------------------------------------------ volumi
def volume_mesh(vert, facce):
    """Volume di una mesh chiusa (teorema della divergenza)."""
    v0, v1, v2 = vert[facce[:, 0]], vert[facce[:, 1]], vert[facce[:, 2]]
    return abs(np.einsum("ij,ij->i", v0, np.cross(v1, v2)).sum()) / 6


def dati_mesh(m, g, involucro):
    mid = m.geom_dataid[g]
    va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    vert = m.mesh_vert[va:va + vn].astype(float)
    ga = m.mesh_graphadr[mid]
    if involucro and ga >= 0:
        nv, nf = m.mesh_graph[ga], m.mesh_graph[ga + 1]
        f0 = ga + 2 + 3 * nv + 3 * nf
        facce = m.mesh_graph[f0:f0 + 3 * nf].reshape(-1, 3)
    else:
        fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        facce = m.mesh_face[fa:fa + fn]
    return vert, facce


def nel_corpo(m, g, p):
    """Punti p (N x 3, sistema del corpo) nel sistema del geom g."""
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.geom_quat[g])
    return (p - m.geom_pos[g]) @ R.reshape(3, 3)


def dentro(m, g, p):
    """Quali punti (sistema del corpo) stanno dentro la forma g: scatola o involucro convesso."""
    q = nel_corpo(m, g, p)
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        return np.all(np.abs(q) <= m.geom_size[g], axis=1)
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        vert, facce = dati_mesh(m, g, involucro=True)
        a, b, c = vert[facce[:, 0]], vert[facce[:, 1]], vert[facce[:, 2]]
        n = np.cross(b - a, c - a)
        off = np.einsum("ij,ij->i", n, a)
        ok = np.ones(len(q), bool)
        for s in range(0, len(n), 256):  # facce dell'involucro a blocchi, per la memoria
            ok &= np.all(q @ n[s:s + 256].T <= off[s:s + 256] + 1e-12, axis=1)
        return ok
    raise ValueError(f"forma {m.geom_type[g]} non gestita: aggiungila in dentro()")


def angoli(m, g):
    """Gli 8 angoli del riquadro di una forma, nel sistema del corpo."""
    if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        vert, _ = dati_mesh(m, g, involucro=False)
        lo, hi = vert.min(0), vert.max(0)
    else:
        lo, hi = -m.geom_size[g], m.geom_size[g]
    box = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, m.geom_quat[g])
    return box @ R.reshape(3, 3).T + m.geom_pos[g]


def volumi(model, passo_mm=0.5):
    """Per corpo: volume dei pezzi veri e volume occupato da ogni serie di forme (unione,
    contata su una griglia di punti), in cm^3."""
    m = model
    visive = [g for g in range(m.ngeom) if m.geom_group[g] == 1 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    forme = {s: Collisioni(m, s).gruppo[s] for s in FORME}
    ris = {}
    for corpo in CORPI:
        b = m.body(corpo).id
        vere = [g for g in visive if m.geom_bodyid[g] == b]
        per_serie = {s: [g for g in gs if m.geom_bodyid[g] == b] for s, gs in forme.items()}
        if not vere or not all(per_serie.values()):
            continue
        vero = sum(volume_mesh(*dati_mesh(m, g, involucro=False)) for g in vere)
        tutti = np.vstack([angoli(m, g) for gs in per_serie.values() for g in gs])
        lo, hi = tutti.min(0), tutti.max(0)
        h = passo_mm / 1000
        assi = [np.arange(lo[i] + h / 2, hi[i], h) for i in range(3)]
        p = np.stack(np.meshgrid(*assi, indexing="ij"), -1).reshape(-1, 3)
        occ = {}
        for s, gs in per_serie.items():
            ok = np.zeros(len(p), bool)
            for g in gs:
                ok |= dentro(m, g, p)
            occ[s] = ok.sum() * h ** 3
        ris[corpo] = {"vero": vero * 1e6, **{s: v * 1e6 for s, v in occ.items()}}
    return ris


# ------------------------------------------------------------------ immagini
def plt_():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def img_disaccordo(ris, q2, q3, file):
    plt = plt_()
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Patch

    altre = [s for s in ris if s != RIFERIMENTO]
    fig, axs = plt.subplots(len(altre), len(J1_GRADI), figsize=(5.2 * len(J1_GRADI), 4.6 * len(altre)),
                            squeeze=False, constrained_layout=True)
    cmap = ListedColormap([COLORI[k] for k in ("permessa", "rifiutata", "solo_rif", "solo_serie")])
    est = [np.degrees(q3[0]), np.degrees(q3[-1]), np.degrees(q2[0]), np.degrees(q2[-1])]
    for r, s in enumerate(altre):
        for c, j1 in enumerate(J1_GRADI):
            rif = ris[RIFERIMENTO]["tavolo"][j1] | ris[RIFERIMENTO]["pezzi"][j1]
            alt = ris[s]["tavolo"][j1] | ris[s]["pezzi"][j1]
            cat = np.where(rif & alt, 1, np.where(rif, 2, np.where(alt, 3, 0)))
            ax = axs[r, c]
            ax.imshow(cat, origin="lower", extent=est, aspect="auto", cmap=cmap, vmin=0, vmax=3,
                      interpolation="nearest")
            ax.set_title(f"J1 = {j1:.0f}°: {(rif & ~alt).sum()} poses only the boxes refuse, "
                         f"{(alt & ~rif).sum()} only the outlines", fontsize=9)
            ax.set_xlabel("J3 elbow [°]")
            ax.set_ylabel("J2 shoulder [°]")
    legenda = [Patch(color=COLORI["permessa"], label="both allow"),
               Patch(color=COLORI["rifiutata"], label="both refuse"),
               Patch(color=COLORI["solo_rif"], label=f"only {nome(RIFERIMENTO).lower()} refuse"),
               Patch(color=COLORI["solo_serie"], label=f"only {', '.join(nome(s).lower() for s in altre)} refuse")]
    fig.legend(handles=legenda, loc="outside lower center", ncol=4, frameon=False)
    fig.suptitle("Which poses each set of collision shapes refuses (table or parts hitting each other), "
                 "gripper centred")
    fig.savefig(file, dpi=110)
    plt.close(fig)


def img_portata(ris, file):
    plt = plt_()
    fig, axs = plt.subplots(1, len(J1_GRADI), figsize=(6.2 * len(J1_GRADI), 5.6), constrained_layout=True)
    colori = {RIFERIMENTO: COLORI["solo_rif"]}
    colori.update({s: COLORI["solo_serie"] for s in ris if s != RIFERIMENTO})
    for ax, j1 in zip(np.atleast_1d(axs), J1_GRADI):
        a = np.radians(j1)
        piano = lambda P: (P[..., 0] * np.cos(a) + P[..., 1] * np.sin(a), P[..., 2])  # lungo il braccio, quota
        x, z = piano(ris[RIFERIMENTO]["punta"][j1] * 1000)
        ax.scatter(x.ravel(), z.ravel(), s=2, color="#d9d6cc", label="every pose (no collisions)")
        rif_ok = ~(ris[RIFERIMENTO]["tavolo"][j1] | ris[RIFERIMENTO]["pezzi"][j1])
        ax.scatter(x[rif_ok], z[rif_ok], s=2, color=colori[RIFERIMENTO], label=f"{nome(RIFERIMENTO)} allow")
        for s in ris:
            if s == RIFERIMENTO:
                continue
            ok = ~(ris[s]["tavolo"][j1] | ris[s]["pezzi"][j1])
            extra = ok & ~rif_ok
            ax.scatter(x[extra], z[extra], s=9, color=colori[s], label=f"only {nome(s).lower()} allow")
        ax.axhline(0, color="0.25", lw=1.2)
        ax.text(ax.get_xlim()[0], 2, " table", va="bottom", fontsize=9, color="0.25")
        ax.set_aspect("equal")
        ax.set_title(f"Gripper tip, seen from the side (J1 = {j1:.0f}°)", fontsize=10)
        ax.set_xlabel("along the arm [mm]")
        ax.set_ylabel("height [mm]")
        ax.legend(loc="upper right", fontsize=8, markerscale=3)
    fig.suptitle("Where the gripper tip can go with each set of collision shapes")
    fig.savefig(file, dpi=110)
    plt.close(fig)


def img_volume(vol, file):
    plt = plt_()
    serie = list(FORME)
    corpi = list(vol)
    fig, ax = plt.subplots(figsize=(9, 4.6), constrained_layout=True)
    w = 0.8 / len(serie)
    colori = {RIFERIMENTO: COLORI["solo_rif"]}
    colori.update({s: COLORI["solo_serie"] for s in serie if s != RIFERIMENTO})
    for k, s in enumerate(serie):
        extra = [100 * (vol[c][s] / vol[c]["vero"] - 1) for c in corpi]
        x = np.arange(len(corpi)) + (k - (len(serie) - 1) / 2) * w
        barre = ax.bar(x, extra, w, color=colori[s], label=nome(s))
        ax.bar_label(barre, fmt="%+.0f%%", fontsize=8, padding=2)
    ax.axhline(0, color="0.3", lw=1)
    ax.set_xticks(np.arange(len(corpi)), [f"{CORPI[c]}\n({vol[c]['vero']:.1f} cm³)" for c in corpi])
    ax.set_ylabel("space taken beyond the real part [%]")
    ax.set_title("How much bigger than the real parts the collision shapes are "
                 "(below 0: the shapes leave part of it uncovered)", fontsize=10)
    ax.legend()
    fig.savefig(file, dpi=110)
    plt.close(fig)


def img_posa(model, file):
    """Il braccio ripiegato, una vista per serie, con le forme attive colorate dai contatti."""
    plt = plt_()
    q = np.radians(POSA_PIEGATA)
    viste = []
    luce = model.vis.headlight
    luce0 = (luce.ambient.copy(), luce.diffuse.copy())
    luce.ambient[:], luce.diffuse[:] = 0.35, 0.55
    with mujoco.Renderer(model, 480, 640) as r:
        cam = mujoco.MjvCamera()
        cam.lookat[:] = (0.0, 0.0, 0.05)
        cam.distance, cam.azimuth, cam.elevation = 0.30, 215, -25
        for s in FORME:
            coll = Collisioni(model, s)
            p = Pose(model)
            p.imposta(q)
            mujoco.mj_forward(model, p.d)  # anche luci e telecamere, che mj_kinematics non calcola
            coll.colora(p.d)
            opt = mujoco.MjvOption()
            opt.geomgroup[:] = 0
            opt.geomgroup[[0, 1, FORME[s]]] = 1
            opt.flags[mujoco.mjtVisFlag.mjVIS_CONVEXHULL] = True
            r.update_scene(p.d, camera=cam, scene_option=opt)
            viste.append((s, r.render().copy()))
            model.geom_rgba[:] = coll.rgba0
    luce.ambient[:], luce.diffuse[:] = luce0
    fig, axs = plt.subplots(1, len(viste), figsize=(5.2 * len(viste), 4.6), constrained_layout=True)
    for ax, (s, img) in zip(np.atleast_1d(axs), viste):
        ax.imshow(img)
        ax.set_title(nome(s), fontsize=11)
        ax.axis("off")
    fig.suptitle(f"Arm folded into the table (J2 {POSA_PIEGATA[1]:.0f}°, J3 {POSA_PIEGATA[2]:.0f}°): "
                 "orange = touches the table, red = touches another part")
    fig.savefig(file, dpi=110)
    plt.close(fig)


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--passo", type=float, default=2.5, help="passo della griglia di J2 e J3 [gradi]")
    ap.add_argument("--senza-render", action="store_true", help="salta folded_pose.png (serve OpenGL)")
    args = ap.parse_args()

    model = mujoco.MjModel.from_xml_path(str(CARTELLA / "braccio_hd1910_light.xml"))
    q2, q3 = griglia(model, args.passo)
    n = len(J1_GRADI) * len(q2) * len(q3)
    print(f"{n} pose: J1 {', '.join(f'{j:.0f}' for j in J1_GRADI)} gradi, J2 e J3 ogni {args.passo} gradi, "
          "pinza al centro\n")
    ris = {s: esplora(model, s, q2, q3) for s in FORME}

    print(f"{'':34s}" + "".join(f"{nome(s):>18s}" for s in ris))
    righe = [("forme", lambda r: r["forme"]),
             ("pose nel tavolo", lambda r: sum(r["tavolo"][j].sum() for j in J1_GRADI)),
             ("pose con pezzi che si toccano", lambda r: sum(r["pezzi"][j].sum() for j in J1_GRADI)),
             ("pose rifiutate", lambda r: sum((r["tavolo"][j] | r["pezzi"][j]).sum() for j in J1_GRADI)),
             ("microsecondi per posa", lambda r: round(r["us_posa"]))]
    for testo, f in righe:
        print(f"{testo:34s}" + "".join(f"{f(r):>18,}" for r in ris.values()))
    rif = ris[RIFERIMENTO]
    for s, r in ris.items():
        if s == RIFERIMENTO:
            continue
        a = sum(((rif["tavolo"][j] | rif["pezzi"][j]) & ~(r["tavolo"][j] | r["pezzi"][j])).sum() for j in J1_GRADI)
        b = sum((~(rif["tavolo"][j] | rif["pezzi"][j]) & (r["tavolo"][j] | r["pezzi"][j])).sum() for j in J1_GRADI)
        print(f"\n{nome(s)}: {a} pose rifiutate solo da {nome(RIFERIMENTO).lower()}, {b} solo da {nome(s).lower()}")

    vol = volumi(model)
    print(f"\n{'volume [cm^3]':18s}{'pezzi veri':>12s}" + "".join(f"{nome(s):>18s}" for s in FORME))
    for c, v in vol.items():
        print(f"{CORPI[c]:18s}{v['vero']:12.2f}" + "".join(f"{v[s]:11.2f} ({100 * (v[s] / v['vero'] - 1):+4.0f}%)" for s in FORME))

    USCITA.mkdir(parents=True, exist_ok=True)
    img_disaccordo(ris, q2, q3, USCITA / "disagreement.png")
    img_portata(ris, USCITA / "reach.png")
    img_volume(vol, USCITA / "extra_volume.png")
    fatte = ["disagreement.png", "reach.png", "extra_volume.png"]
    if not args.senza_render:
        try:
            img_posa(model, USCITA / "folded_pose.png")
            fatte.append("folded_pose.png")
        except Exception as e:  # niente OpenGL (server senza schermo): le altre immagini restano
            print(f"\nfolded_pose.png saltata ({e}); prova con xvfb-run, o usa --senza-render")
    print(f"\nimmagini in {USCITA}: {', '.join(fatte)}")


if __name__ == "__main__":
    main()
