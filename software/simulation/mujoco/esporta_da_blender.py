"""Esporta il braccio da HD1910_light.blend per il modello MuJoCo.

Da eseguire DENTRO Blender (scheda Scripting -> Apri -> Esegui), con hardware/cad/HD1910_light.blend aperto.
Non modifica il file .blend. Scrive accanto a questo script:
    modello_light.json   masse, baricentri, inerzie, assi, corse della pinza, forme di collisione
    meshes/*.stl         una mesh per pezzo, in metri, nel sistema del corpo

Poi `python braccio_hd1910_light.py` rigenera braccio_hd1910_light.xml dal JSON.

Masse: PLA pieno 1240 kg/m^3, viti e rondelle in acciaio 7850 kg/m^3, servo HD1910 21 g
(baricentro e inerzia dalla geometria, scalati a 21 g).

Forme di collisione
-------------------
Ogni oggetto il cui nome finisce con "_collision" e' una forma di collisione del corpo a cui e'
imparentato: l'empty di riferimento del corpo (es. rot_J2 per il braccio) oppure uno dei suoi pezzi
(la base, che non ha empty, usa base_unica_refined). Il tipo si sceglie con la
proprieta' personalizzata "mj_tipo" (box, cylinder, capsule, sphere; default box) e la misura si legge
dalle dimensioni dell'oggetto, con l'asse lungo di cilindri e capsule sull'asse z locale:
    box       mezze dimensioni = dimensioni / 2
    cylinder  raggio = x / 2, mezza lunghezza = z / 2
    capsule   raggio = x / 2, mezza lunghezza del tratto cilindrico = z / 2 - raggio
    sphere    raggio = x / 2
Le forme toccano il piano e quelle degli altri corpi; le esclusioni sono in braccio_hd1910_light.py.

Origine del mondo MuJoCo: sull'asse di J1, all'altezza del tavolo, cioe' sotto il punto piu' basso
della base (le pareti del piedistallo). Gli altri corpi hanno l'origine nel loro empty.
"""
import json
import math
import struct
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector



def cartella_script():
    """Cartella di questo script (aperto nell'editor di testo di Blender o lanciato da file)."""
    for testo in bpy.data.texts:
        if testo.filepath and Path(bpy.path.abspath(testo.filepath)).name == "esporta_da_blender.py":
            return Path(bpy.path.abspath(testo.filepath)).parent
    f = globals().get("__file__")
    if f and Path(f).is_absolute() and Path(f).exists():
        return Path(f).parent
    raise RuntimeError("Apri esporta_da_blender.py dalla cartella del repo nell'editor di testo di Blender")


# base del braccio: il piedistallo in un pezzo per la scheda Waveshare (collezione Base_fissa).
# La piastra piatta J1_base (hardware/print/Base.stl) e' nella collezione Base_piatta e non si esporta.
BASE = "base_unica_refined"

# corpo MuJoCo: (empty di riferimento, pezzi)
CORPI = {
    "base": (None, [BASE, "J1_HD1910_motore"]),
    "spalla": ("rot_J1", ["J2_base", "J2_HD1910_motore", "vite_M2x6"]),
    "braccio": ("rot_J2", ["link_L2.001", "J3_HD1910_motore"]),
    "avambraccio": ("rot_J3", ["link_L2.002", "placca j3", "J4_HD1910_motore", "main frame Right",
                               "vite_M2x6_output_J4.001"]),
    "pignone": ("rot_J4", ["Main gear", "vite_M2x6_output_J4", "rondella_M2_output_J4"]),
    "dito_dx": ("slitta_dx", ["Trapezio.001", "Rack Gear.001", "gripper"]),
    "dito_sx": ("slitta_sx", ["Trapezio.002", "Rack Gear.002", "gripper.001"]),
}
ASSI = {"J1": [0, 0, 1], "J2": [0, -1, 0], "J3": [0, 1, 0], "J4": [0, 0, 1]}
PAD_PINZA = ["gripper", "gripper.001"]      # il carico sta al centro dei due pad
PIGNONE_RAGGIO = 0.005                      # m, modulo 0,5 x 20 denti / 2
DENSITA = {"PLA": 1240.0, "acciaio": 7850.0}
MASSA_MOTORE = 0.021
TIPI_COLLISIONE = ("box", "cylinder", "capsule", "sphere")
# pezzi che contano per massa e inerzia ma senza mesh: le viti M2 filettate pesano 1,8 MB l'una
SENZA_MESH = {"vite_M2x6", "vite_M2x6_output_J4", "vite_M2x6_output_J4.001"}
MM = 0.001                                  # in HD1910_light.blend 1 unita' di Blender = 1 mm


def tipo_pezzo(nome):
    if "HD1910_motore" in nome:
        return "motore"
    if nome.startswith(("vite", "rondella")):
        return "acciaio"
    return "PLA"


def nome_file(corpo, pezzo):
    return f"{corpo}__{pezzo.replace(' ', '_').replace('.', '_')}.stl"


def triangoli(ob, depsgraph, M):
    """Triangoli della mesh valutata (modificatori applicati), trasformati con M, e spigoli aperti."""
    ev = ob.evaluated_get(depsgraph)
    me = ev.to_mesh()
    bm = bmesh.new()
    bm.from_mesh(me)
    aperti = sum(1 for e in bm.edges if len(e.link_faces) != 2)
    bm.free()
    # triangolazione di Blender: gestisce correttamente anche gli n-goni concavi
    me.calc_loop_triangles()
    T = M @ ev.matrix_world
    co = [T @ v.co for v in me.vertices]
    tri = np.array([[tuple(co[i]) for i in lt.vertices] for lt in me.loop_triangles], dtype=float)
    ev.to_mesh_clear()
    return tri, aperti


def proprieta_massa(tri):
    """Volume, baricentro e covarianza del solido chiuso (tetraedri dall'origine)."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))
    V = det.sum() / 6
    G = (det[:, None] * (a + b + c)).sum(0) / 24 / V
    Ccan = np.array([[2, 1, 1], [1, 2, 1], [1, 1, 2]]) / 120.0
    C = np.zeros((3, 3))
    for k in range(len(tri)):
        A = np.stack([a[k], b[k], c[k]], 1)
        C += det[k] * A @ Ccan @ A.T
    return V, G, C


def inerzia_da_covarianza(C, m_su_V, G, V):
    """Tensore d'inerzia attorno al baricentro, per densita' m/V."""
    Cg = C * m_su_V - (m_su_V * V) * np.outer(G, G)
    return np.trace(Cg) * np.eye(3) - Cg


def scrivi_stl(file, tri):
    with open(file, "wb") as fh:
        fh.write(b"esporta_da_blender.py".ljust(80, b"\0"))
        fh.write(struct.pack("<I", len(tri)))
        for t in tri.astype(np.float32):
            n = np.cross(t[1] - t[0], t[2] - t[0])
            n = n / (np.linalg.norm(n) or 1)
            fh.write(struct.pack("<12fH", *n, *t[0], *t[1], *t[2], 0))


def forma(ob, s, M):
    """Forma di collisione MuJoCo da un oggetto Blender, nel sistema del corpo (matrice M)."""
    tipo = str(ob.get("mj_tipo", "box")).lower()
    if tipo not in TIPI_COLLISIONE:
        raise ValueError(f"{ob.name}: mj_tipo '{tipo}' non valido, usa {TIPI_COLLISIONE}")
    loc = sum((ob.matrix_world @ Vector(c) for c in ob.bound_box), Vector()) / 8
    T = M @ Matrix.Translation(loc)
    q = (M.to_3x3() @ ob.matrix_world.to_3x3().normalized()).to_quaternion()
    d = [x * s for x in ob.dimensions]
    if tipo == "box":
        size = [d[0] / 2, d[1] / 2, d[2] / 2]
    elif tipo == "cylinder":
        size = [d[0] / 2, d[2] / 2]
    elif tipo == "capsule":
        size = [d[0] / 2, max(d[2] / 2 - d[0] / 2, 1e-6)]
    else:
        size = [d[0] / 2]
    pos = [x * s for x in T.translation]
    return {"nome": ob.name, "tipo": tipo, "pos": [round(x, 6) for x in pos],
            "quat": [round(x, 6) for x in (q.w, q.x, q.y, q.z)], "size": [round(x, 6) for x in size]}


def origine_base(pezzi, dg):
    """Origine della base, e del mondo MuJoCo: sull'asse di J1 (x = y = 0) all'altezza del tavolo,
    cioe' alla quota del punto piu' basso dei pezzi della base."""
    z = min((o.matrix_world @ Vector(c)).z
            for o in (bpy.data.objects[p].evaluated_get(dg) for p in pezzi) for c in o.bound_box)
    return Matrix.Translation((0.0, 0.0, z))


def esporta(uscita=None):
    uscita = Path(uscita) if uscita else cartella_script()
    s = MM
    dg = bpy.context.evaluated_depsgraph_get()
    cartella_mesh = Path(uscita) / "meshes"
    cartella_mesh.mkdir(parents=True, exist_ok=True)

    bodies = {}
    rif_corpo = {}
    pezzo_corpo = {}
    for corpo, (rif, pezzi) in CORPI.items():
        E = bpy.data.objects[rif].matrix_world if rif else origine_base(pezzi, dg)
        # sistema del corpo: origine nell'empty, assi paralleli a quelli del mondo (braccio eretto)
        M = Matrix.Translation(-E.translation)
        rif_corpo[rif] = (corpo, M)
        for p in pezzi:
            pezzo_corpo[p] = (corpo, M)
        tot_m, tot_mG, parti, dati = 0.0, np.zeros(3), [], []
        for p in pezzi:
            tri, aperti = triangoli(bpy.data.objects[p], dg, M)
            tri_m = tri * s
            V, G, C = proprieta_massa(tri_m)
            t = tipo_pezzo(p)
            m = MASSA_MOTORE if t == "motore" else DENSITA[t] * V
            dati.append((m, G, C, V))
            tot_m += m
            tot_mG += m * G
            f = None if p in SENZA_MESH else nome_file(corpo, p)
            if f:
                scrivi_stl(cartella_mesh / f, tri_m)
            parti.append({"parte": p, "file": f, "massa_g": round(m * 1000, 2),
                          "baricentro_mm": [round(x * 1000, 1) for x in G], "tipo": t, "spigoli_aperti": aperti})
        Gc = tot_mG / tot_m
        I = np.zeros((3, 3))
        for m, G, C, V in dati:
            Ii = inerzia_da_covarianza(C, m / V, G, V)
            r = G - Gc
            I += Ii + m * (r @ r * np.eye(3) - np.outer(r, r))
        bodies[corpo] = {
            "riferimento": rif,
            "origine": [x * s for x in E.translation],
            "massa": round(tot_m, 6),
            "baricentro": [round(x, 6) for x in Gc],
            "inerzia": [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]],
            "parti": parti,
        }

    collisioni = []
    for ob in sorted(bpy.data.objects, key=lambda o: o.name):
        if not ob.name.endswith("_collision"):
            continue
        p = ob.parent
        while p is not None and p.name not in rif_corpo and p.name not in pezzo_corpo:
            p = p.parent
        if p is None:
            raise ValueError(f"{ob.name}: va imparentato all'empty di un corpo ({[r for r in rif_corpo if r]}) "
                             f"o a un suo pezzo (es. {BASE} per la base)")
        corpo, M = rif_corpo[p.name] if p.name in rif_corpo else pezzo_corpo[p.name]
        collisioni.append({"corpo": corpo, **forma(ob, s, M)})

    pad = [bpy.data.objects[n] for n in PAD_PINZA]
    pts = np.array([tuple(o.matrix_world @ Vector(c)) for o in pad for c in o.bound_box])
    carico = ((pts.min(0) + pts.max(0)) / 2 * s).tolist()

    lim = next(c for c in bpy.data.objects["rot_J4"].constraints if c.type == "LIMIT_ROTATION")
    cad = {
        "unita": "SI (m, kg)",
        "sorgente": bpy.data.filepath,
        "bodies": bodies,
        "assi": ASSI,
        "carico_presa": [round(x, 6) for x in carico],
        "pignone_raggio": PIGNONE_RAGGIO,
        "J4_range": [round(lim.min_z, 4), round(lim.max_z, 4)],
        "corsa_dito": round(PIGNONE_RAGGIO * lim.max_z, 6),
        "collisioni": collisioni,
    }
    (Path(uscita) / "modello_light.json").write_text(json.dumps(cad, indent=1, ensure_ascii=False), encoding="utf-8", newline="\n")
    return cad


if __name__ == "__main__":
    cad = esporta()
    print(f"esportati {sum(len(b['parti']) for b in cad['bodies'].values())} pezzi e "
          f"{len(cad['collisioni'])} forme di collisione in {cartella_script()}")
