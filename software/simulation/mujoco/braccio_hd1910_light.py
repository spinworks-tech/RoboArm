"""Braccio 3+1 giunti, versione light (L2 = L3 = 104 mm), servo Feetech HD-1910:
modello MuJoCo costruito dal CAD Blender (HD1910_light.blend) e simulazione.

Il modello viene generato da modello_light.json + meshes/*.stl, esportati da Blender:
  - geometria visiva di ogni pezzo (STL in metri, nel sistema del proprio corpo)
  - massa, baricentro e inerzia di ogni corpo calcolati sulle mesh
    (PLA pieno 1240 kg/m^3, viti in acciaio, motori 21 g ciascuno)

Catena cinematica (configurazione zero = braccio eretto, pinza aperta):
    base (fissa)
    spalla       J1  rotazione attorno a z
    braccio      J2  asse -y (asse dell'horn di J2)   q2 = -90 gradi -> braccio orizzontale verso +x
    avambraccio  J3  asse +y (asse dell'horn di J3)
    pignone      J4  asse +z: pignone m 0,5 z 20 (raggio primitivo 5 mm)
    dito_dx/sx   slitte lungo x accoppiate a J4: x = +/- 0,005 * q4  (0 = posa del CAD, CHIUSA = dita a contatto)
    carico       10 g nel centro delle dita (modificabile con --carico)

Modello del motore (valori di partenza, da identificare):
    u tensione comandata, w velocita' del giunto
    tau = kt * i,   i = (u - kt*w) / R,   |u| <= V,  |i| <= I_max
    kt e R scelti per riprodurre i dati di targa a 6 V: stallo 12 kg*cm (1,18 N*m), 0,111 s/60 gradi.

Uso:
    python braccio_hd1910_light.py                  statica + simulazione, grafico in risultati/
    python braccio_hd1910_light.py --carico 0.02    carico in pinza [kg]
    python braccio_hd1910_light.py --viewer         traiettoria nel viewer MuJoCo
    python braccio_hd1910_light.py --compensa       viewer con compensazione di gravita' in corrente

Collisioni (anche in loop_forze.py):
    --forme manuali|contorni     scatole disegnate a mano in Blender (predefinite) o involucri delle mesh
    --senza-tavolo               il braccio passa attraverso il tavolo
    --senza-autocollisioni       i pezzi si attraversano tra loro
    nel viewer: 7 cambia forme, 8 tavolo, 9 tra i pezzi; arancio = tocca il tavolo, rosso = tocca un pezzo
"""
import argparse
import json
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

CARTELLA = Path(__file__).parent
G = 9.81
GIUNTI = ("J1", "J2", "J3", "J4")


@dataclass
class HD1910:
    """Feetech HD-1910-C001: valori di partenza per l'identificazione."""
    V: float = 6.0                # V di alimentazione
    kt: float = 0.65              # N*m/A  (= costante di forza contro-elettromotrice)
    R: float = 3.3                # ohm    -> stallo kt*V/R = 1,18 N*m, vuoto V/kt = 9,2 rad/s
    I_max: float = 2.0            # A, limite di corrente (da verificare sul servo)
    armature: float = 0.002       # kg*m^2, inerzia del rotore riflessa all'uscita (stima)
    attrito_secco: float = 0.02   # N*m (stima)
    attrito_viscoso: float = 0.005  # N*m*s/rad (stima)
    Kp: float = 30.0              # V/rad, anello di posizione equivalente (stima)
    Kd: float = 0.5               # V*s/rad

    @property
    def stallo(self):
        return self.kt * self.V / self.R

    def coppia_da_tensione(self, u, w):
        u = np.clip(u, -self.V, self.V)
        i = np.clip((u - self.kt * w) / self.R, -self.I_max, self.I_max)
        return self.kt * i, i

    def coppia_da_corrente(self, i_rif, w):
        i_lo = (-self.V - self.kt * w) / self.R
        i_hi = (self.V - self.kt * w) / self.R
        i = np.clip(np.clip(i_rif, -self.I_max, self.I_max), i_lo, i_hi)
        return self.kt * i, i


COLORI = {"motore": "0.20 0.20 0.22 1", "PLA": "0.80 0.55 0.25 1", "acciaio": "0.62 0.63 0.66 1"}
PADRE = {"spalla": "base", "braccio": "spalla", "avambraccio": "braccio", "pignone": "avambraccio",
         "dito_dx": "avambraccio", "dito_sx": "avambraccio"}
# il pignone e la rondella stanno dentro il telaio della pinza e ingranano con le cremagliere:
# come nelle forme manuali, non hanno contorno
SENZA_CONTORNI = {"pignone"}


def f(v):
    return " ".join(f"{x:.6g}" for x in v)


SYSID = CARTELLA / "sysid_params.json"


def attributi_giunti(mot: HD1910, sysid: bool = True) -> dict:
    """Armature, attrito viscoso e secco di ogni giunto: i valori di partenza di HD1910, sostituiti da quelli
    identificati sul braccio vero (sysid_params.json, scritto da sysid_fit.py) se il file c'e'."""
    base = {"armature": mot.armature, "damping": mot.attrito_viscoso, "frictionloss": mot.attrito_secco}
    val = {j: dict(base) for j in GIUNTI}
    if sysid and SYSID.exists():
        from sysid_fit import check_params
        giunti, err = check_params(json.loads(SYSID.read_text(encoding="utf-8")))
        if giunti is None:
            raise SystemExit(f"{SYSID.name}: {err}")
        for j, v in giunti.items():
            val[j].update(v)
    return {j: " ".join(f'{k}="{v[k]:.4g}"' for k in ("armature", "damping", "frictionloss")) for j, v in val.items()}


def mjcf(cad: dict, mot: HD1910, carico: float, sysid: bool = True) -> str:
    B = cad["bodies"]
    ax = cad["assi"]
    r = cad["pignone_raggio"]
    corsa = cad["corsa_dito"]
    lo, hi = cad.get("J4_range", [0.0, corsa / r])
    giunto = attributi_giunti(mot, sysid)

    def origine(n):
        return np.array(B[n]["origine"])

    def mesh_assets():
        righe = []
        for nome, b in B.items():
            for p in b["parti"]:
                if p["file"]:  # i pezzi senza mesh (viti) contano solo nella massa
                    righe.append(f'    <mesh name="{p["file"][:-4]}" file="{p["file"]}"/>')
                    if nome not in SENZA_CONTORNI:
                        # copia per il contorno: solo lei ha l'involucro convesso, cosi' il
                        # viewer disegna l'involucro senza cambiare l'aspetto del pezzo
                        righe.append(f'    <mesh name="{p["file"][:-4]}_contorno" file="{p["file"]}"/>')
        return "\n".join(righe)

    def geoms(n):
        righe = [f'<geom type="mesh" mesh="{p["file"][:-4]}" rgba="{COLORI[p["tipo"]]}"/>'
                 for p in B[n]["parti"] if p["file"]]
        # forme "manuali": disegnate a mano in Blender (oggetti *_collision), vedi esporta_da_blender.py
        righe += [f'<geom name="{c["nome"]}" class="collisione" type="{c["tipo"]}" pos="{f(c["pos"])}" '
                  f'quat="{f(c["quat"])}" size="{f(c["size"])}"/>'
                  for c in cad.get("collisioni", []) if c["corpo"] == n]
        # forme "contorni": l'involucro convesso di ogni mesh, calcolato da MuJoCo
        if n not in SENZA_CONTORNI:
            righe += [f'<geom name="{p["file"][:-4]}_contorno" class="contorno" type="mesh" '
                      f'mesh="{p["file"][:-4]}_contorno"/>'
                      for p in B[n]["parti"] if p["file"]]
        return "\n".join(righe)

    def inertial(n):
        b = B[n]
        return (f'<inertial pos="{f(b["baricentro"])}" mass="{b["massa"]:.6g}" '
                f'fullinertia="{f(b["inerzia"])}"/>')

    def rel(n):
        return origine(n) - origine(PADRE[n])

    pc = np.array(cad["carico_presa"]) - origine("avambraccio")
    return f"""<mujoco model="braccio_hd1910_light">
  <compiler angle="radian" meshdir="meshes" inertiafromgeom="false" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast"/>
  <visual><global azimuth="135" elevation="-15"/><map znear="0.001"/></visual>
  <statistic center="0 0 0.15" extent="0.35"/>
  <default>
    <geom contype="0" conaffinity="0" group="1"/>
    <!-- collisioni: piano contype 1 / conaffinity 0, forme contype 2 / conaffinity 3:
         le forme toccano il piano e si toccano tra loro. MuJoCo esclude gia' le coppie padre-figlio,
         le altre esclusioni sono in <contact> -->
    <default class="collisione">
      <geom contype="2" conaffinity="3" condim="3" group="3" rgba="0.15 0.55 0.85 0.35"/>
    </default>
    <!-- contorni (involucri convessi delle mesh), spenti: contype 4 non corrisponde a nessun
         conaffinity, ma basta perche' MuJoCo calcoli l'involucro. Si accendono con
         imposta_collisioni() (Python) o dal menu del playground -->
    <default class="contorno">
      <geom contype="4" conaffinity="0" condim="3" group="4" rgba="0.15 0.55 0.85 0.35"/>
    </default>
  </default>
  <asset>
    <texture name="griglia" type="2d" builtin="checker" rgb1="0.92 0.92 0.92" rgb2="0.85 0.85 0.85" width="300" height="300"/>
    <material name="piano" texture="griglia" texrepeat="8 8"/>
{mesh_assets()}
  </asset>
  <worldbody>
    <light pos="0.3 -0.6 1.0" dir="-0.3 0.6 -1"/>
    <geom name="piano" type="plane" size="0.4 0.4 0.01" material="piano" group="0" contype="1" conaffinity="0"/>
    {geoms("base")}
    <body name="spalla" pos="{f(rel("spalla"))}">
      {inertial("spalla")}
      <joint name="J1" type="hinge" axis="{f(ax["J1"])}" range="-3.14 3.14" {giunto["J1"]}/>
      {geoms("spalla")}
      <body name="braccio" pos="{f(rel("braccio"))}">
        {inertial("braccio")}
        <joint name="J2" type="hinge" axis="{f(ax["J2"])}" range="-2.1 2.1" {giunto["J2"]}/>
        {geoms("braccio")}
        <body name="avambraccio" pos="{f(rel("avambraccio"))}">
          {inertial("avambraccio")}
          <joint name="J3" type="hinge" axis="{f(ax["J3"])}" range="-2.6 2.6" {giunto["J3"]}/>
          {geoms("avambraccio")}
          <body name="pignone" pos="{f(rel("pignone"))}">
            {inertial("pignone")}
            <joint name="J4" type="hinge" axis="{f(ax["J4"])}" range="{lo:.4f} {hi:.4f}" {giunto["J4"]}/>
            {geoms("pignone")}
          </body>
          <body name="dito_dx" pos="{f(rel("dito_dx"))}">
            {inertial("dito_dx")}
            <joint name="dito_dx" type="slide" axis="1 0 0" range="{r * lo:.6f} {r * hi:.6f}" damping="0.5"/>
            {geoms("dito_dx")}
          </body>
          <body name="dito_sx" pos="{f(rel("dito_sx"))}">
            {inertial("dito_sx")}
            <joint name="dito_sx" type="slide" axis="1 0 0" range="{-r * hi:.6f} {-r * lo:.6f}" damping="0.5"/>
            {geoms("dito_sx")}
          </body>
          <body name="carico" pos="{f(pc)}">
            <inertial pos="0 0 0" mass="{max(carico, 1e-6)}" diaginertia="1e-7 1e-7 1e-7"/>
            <geom type="box" size="0.006 0.006 0.006" rgba="0.75 0.22 0.17 0.6"/>
            <site name="tcp" size="0.002" rgba="0.75 0.22 0.17 1"/>
          </body>
        </body>
      </body>
    </body>
  </worldbody>
  <contact>
    <!-- la spalla gira sopra il servo J1, fissato alla base (il mondo) -->
    <exclude body1="world" body2="spalla"/>
    <!-- le dita si toccano a pinza chiusa: lo gestisce il fine corsa di J4 -->
    <exclude body1="dito_dx" body2="dito_sx"/>
  </contact>
  <equality>
    <!-- cremagliere: la corsa di ogni dito e' raggio primitivo x angolo del pignone -->
    <joint joint1="dito_dx" joint2="J4" polycoef="0 {r} 0 0 0" solref="0.002 1" solimp="0.99 0.999 0.0001"/>
    <joint joint1="dito_sx" joint2="J4" polycoef="0 {-r} 0 0 0" solref="0.002 1" solimp="0.99 0.999 0.0001"/>
  </equality>
  <actuator>
{chr(10).join(f'    <motor name="m_{j}" joint="{j}" ctrllimited="false"/>' for j in GIUNTI)}
  </actuator>
</mujoco>"""


def costruisci(carico=0.010, mot=None, salva=True, sysid=True):
    mot = mot or HD1910()
    cad = json.loads((CARTELLA / "modello_light.json").read_text(encoding="utf-8"))
    xml = mjcf(cad, mot, carico, sysid)
    if salva:
        (CARTELLA / "braccio_hd1910_light.xml").write_text(xml, encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(CARTELLA / "braccio_hd1910_light.xml")) if salva \
        else mujoco.MjModel.from_xml_string(xml)
    return model, cad, mot


# ------------------------------------------------------------------ collisioni
# Due serie di forme, nello stesso modello, ognuna nel suo gruppo di geom:
#   manuali   scatole disegnate a mano in Blender (gruppo 3)
#   contorni  involucro convesso di ogni mesh, calcolato da MuJoCo (gruppo 4)
# Si sceglie la serie e si accendono/spengono il tavolo e le collisioni tra i pezzi cambiando
# contype/conaffinity a runtime, senza ricaricare il modello. Il piano ha contype 1, conaffinity 0;
# le forme attive contype 2 e conaffinity = 1 (tavolo) | 2 (tra i pezzi); quelle spente 0 / 0.
# Due geom si toccano se (contype1 & conaffinity2) o (contype2 & conaffinity1) non e' zero.
FORME = {"manuali": 3, "contorni": 4}
ARANCIO = np.array([0.95, 0.50, 0.10])  # tocca il tavolo
ROSSO = np.array([0.85, 0.10, 0.10])    # tocca un altro pezzo


def opzioni_collisioni(ap):
    ap.add_argument("--forme", choices=FORME, default="manuali",
                    help="forme di collisione: manuali (scatole di Blender) o contorni (involucri delle mesh)")
    ap.add_argument("--senza-tavolo", action="store_true", help="il braccio passa attraverso il tavolo")
    ap.add_argument("--senza-autocollisioni", action="store_true", help="i pezzi si attraversano tra loro")


class Collisioni:
    """Serie di forme e interruttori tavolo / tra i pezzi, piu' i colori dei contatti nel viewer."""

    TASTI = {55: "forme", 56: "tavolo", 57: "se_stesso"}  # tasti 7, 8, 9

    def __init__(self, model, forme="manuali", tavolo=True, se_stesso=True):
        self.m = model
        self.forme, self.tavolo, self.se_stesso = forme, tavolo, se_stesso
        self.rgba0 = model.geom_rgba.copy()
        self.gruppo = {s: [g for g in range(model.ngeom) if model.geom_group[g] == k] for s, k in FORME.items()}
        if not self.gruppo[forme]:
            raise SystemExit(f"il modello non ha forme '{forme}' (gruppo {FORME[forme]}): "
                             "rigenera l'XML con python braccio_hd1910_light.py")
        self.visive = [g for g in range(model.ngeom) if model.geom_group[g] == 1 and model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
        self.cambiato = False
        self.applica()

    @classmethod
    def da_argomenti(cls, model, args):
        return cls(model, args.forme, not args.senza_tavolo, not args.senza_autocollisioni)

    def applica(self):
        ca = (1 if self.tavolo else 0) | (2 if self.se_stesso else 0)
        for serie, geoms in self.gruppo.items():
            attiva = serie == self.forme
            self.m.geom_contype[geoms] = 2 if attiva else 0
            self.m.geom_conaffinity[geoms] = ca if attiva else 0

    def testo(self):
        si = lambda v: "si'" if v else "no"
        return (f"forme: {self.forme}   tavolo: {si(self.tavolo)}   tra i pezzi: {si(self.se_stesso)}",
                "7 cambia forme, 8 tavolo, 9 tra i pezzi")

    def tasto(self, codice):
        """key_callback del viewer: gira nel thread del viewer, quindi segna solo la richiesta."""
        cosa = self.TASTI.get(codice)
        if cosa == "forme":
            serie = list(FORME)
            self.forme = serie[(serie.index(self.forme) + 1) % len(serie)]
        elif cosa == "tavolo":
            self.tavolo = not self.tavolo
        elif cosa == "se_stesso":
            self.se_stesso = not self.se_stesso
        self.cambiato = self.cambiato or cosa is not None

    def colora(self, d):
        """Arancio i pezzi che toccano il tavolo, rosso quelli che toccano un altro pezzo:
        sia le forme di collisione sia i pezzi visibili dello stesso corpo."""
        m = self.m
        m.geom_rgba[:] = self.rgba0
        corpo = {}  # body id -> colore
        for c in d.contact[:d.ncon]:
            g1, g2 = c.geom
            piano = m.geom_type[g1] == mujoco.mjtGeom.mjGEOM_PLANE or m.geom_type[g2] == mujoco.mjtGeom.mjGEOM_PLANE
            for g in (g1, g2):
                if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
                    continue
                m.geom_rgba[g, :3] = ARANCIO if piano else ROSSO
                m.geom_rgba[g, 3] = 0.6
                b = m.geom_bodyid[g]
                if not piano or b not in corpo:
                    corpo[b] = ARANCIO if piano else ROSSO
        for g in self.visive:
            col = corpo.get(m.geom_bodyid[g])
            if col is not None:
                m.geom_rgba[g, :3] = 0.35 * self.rgba0[g, :3] + 0.65 * col

    def nel_viewer(self, v):
        """Da chiamare prima di v.sync(): applica i tasti, colora, scrive lo stato.
        Prende da solo v.lock(); set_texts() resta fuori perche' prende lo stesso lock."""
        cambiato = self.cambiato
        with v.lock():
            if cambiato:
                self.cambiato = False
                self.applica()
                for serie, k in FORME.items():
                    v.opt.geomgroup[k] = serie == self.forme
            self.colora(v.d)
        if cambiato:
            print(self.testo()[0])
            v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, *self.testo()))

    def prepara_viewer(self, v):
        with v.lock():
            v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONVEXHULL] = True    # i contorni come involucri
            v.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
            for serie, k in FORME.items():
                v.opt.geomgroup[k] = serie == self.forme
        v.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, *self.testo()))
        print(self.testo()[0] + "\n" + self.testo()[1] + " (nel viewer)")


# ------------------------------------------------------------------ simulazione
class Simulatore:
    """Modello elettrico dei 4 HD-1910 applicato a ogni passo; coppie in data.ctrl."""

    def __init__(self, model, mot: HD1910):
        self.m, self.mot = model, mot
        self.d = mujoco.MjData(model)
        self.qa = np.array([model.jnt_qposadr[model.joint(j).id] for j in GIUNTI])
        self.va = np.array([model.jnt_dofadr[model.joint(j).id] for j in GIUNTI])

    @property
    def q(self):
        return self.d.qpos[self.qa]

    @property
    def w(self):
        return self.d.qvel[self.va]

    def passo(self, modo, rif):
        """modo 'posizione': rif = q_rif (4,) ; 'corrente': rif = i_rif (4,) [A]."""
        q, w = self.q, self.w
        if modo == "posizione":
            u = self.mot.Kp * (rif - q) - self.mot.Kd * w
            tau, i = self.mot.coppia_da_tensione(u, w)
        else:
            tau, i = self.mot.coppia_da_corrente(rif, w)
        self.d.ctrl[:4] = tau
        mujoco.mj_step(self.m, self.d)
        return tau, i

    def imposta(self, q):
        self.d.qpos[self.qa] = q
        r = 0.005
        self.d.qpos[self.m.jnt_qposadr[self.m.joint("dito_dx").id]] = r * q[3]
        self.d.qpos[self.m.jnt_qposadr[self.m.joint("dito_sx").id]] = -r * q[3]

    def coppia_gravita(self, q):
        """Coppia statica sui giunti J1..J4 per tenere la posa q (dita incluse via J4)."""
        d = mujoco.MjData(self.m)
        old = self.d
        self.d = d
        self.imposta(q)
        self.d = old
        mujoco.mj_forward(self.m, d)
        return d.qfrc_bias[self.va].copy()


def minimum_jerk(q0, q1, T, t):
    s = np.clip(t / T, 0, 1)
    return q0 + (q1 - q0) * (10 * s**3 - 15 * s**4 + 6 * s**5)


# rad di J4 con le dita a contatto (dal CAD: corsa per dito / raggio del pignone)
CHIUSA = json.loads((CARTELLA / "modello_light.json").read_text(encoding="utf-8")).get("J4_range", [0, 1.396])[1]
POSE = {
    "eretto": np.zeros(4),
    "orizzontale": np.array([0.0, -np.pi / 2, 0.0, 0.0]),
}


def traiettoria(t):
    """eretto -> orizzontale (2 s) -> chiude la pinza (1 s) -> fermo -> riapre -> eretto."""
    su, oriz = POSE["eretto"], POSE["orizzontale"]
    chiusa = oriz + np.array([0, 0, 0, CHIUSA])
    if t < 0.5:
        return su
    if t < 2.5:
        return minimum_jerk(su, oriz, 2.0, t - 0.5)
    if t < 3.5:
        return minimum_jerk(oriz, chiusa, 1.0, t - 2.5)
    if t < 5.0:
        return chiusa
    if t < 6.0:
        return minimum_jerk(chiusa, oriz, 1.0, t - 5.0)
    if t < 8.0:
        return minimum_jerk(oriz, su, 2.0, t - 6.0)
    return su


def report_statico(model, cad, mot, carico):
    sim = Simulatore(model, mot)
    print(f"HD-1910 a {mot.V:.0f} V: stallo del modello kt*V/R = {mot.stallo:.3f} N*m, "
          f"vuoto V/kt = {mot.V / mot.kt:.2f} rad/s\n")
    massa = sum(b["massa"] for n, b in cad["bodies"].items() if n != "base") + carico
    print(f"massa mobile (sopra J1) {massa * 1000:.1f} g, carico {carico * 1000:.0f} g")
    print(f"{'posa':13s}{'tau J2 [N*m]':>14s}{'% stallo':>10s}{'tau J3 [N*m]':>14s}{'% stallo':>10s}")
    for nome, q in POSE.items():
        tg = sim.coppia_gravita(q)
        print(f"{nome:13s}{tg[1]:14.4f}{100 * abs(tg[1]) / mot.stallo:9.1f}%{tg[2]:14.4f}"
              f"{100 * abs(tg[2]) / mot.stallo:9.1f}%")


def simula(model, mot, durata=9.0):
    sim = Simulatore(model, mot)
    sim.imposta(POSE["eretto"])
    mujoco.mj_forward(model, sim.d)
    n = int(durata / model.opt.timestep)
    log = {k: np.zeros((n, 4)) for k in ("q", "q_rif", "tau", "i")}
    log["t"] = np.zeros(n)
    log["dita"] = np.zeros((n, 2))
    jdx = model.jnt_qposadr[model.joint("dito_dx").id]
    jsx = model.jnt_qposadr[model.joint("dito_sx").id]
    for k in range(n):
        t = sim.d.time
        q_rif = traiettoria(t)
        tau, i = sim.passo("posizione", q_rif)
        log["t"][k] = t
        log["q"][k], log["q_rif"][k], log["tau"][k], log["i"][k] = sim.q, q_rif, tau, i
        log["dita"][k] = sim.d.qpos[jdx], sim.d.qpos[jsx]
    return log


def grafico(log, mot, carico, file):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True, constrained_layout=True)
    t = log["t"]
    col = {1: "#2f6db5", 2: "#e67e22", 3: "#2e7d32"}
    for j in (1, 2):
        ax[0].plot(t, np.degrees(log["q_rif"][:, j]), color=col[j], ls="--", lw=1)
        ax[0].plot(t, np.degrees(log["q"][:, j]), color=col[j], lw=2, label=f"J{j + 1}")
    ax[0].set_ylabel("angolo [gradi]")
    ax[0].legend(title="tratteggio = riferimento")
    for j in (1, 2, 3):
        ax[1].plot(t, log["tau"][:, j], color=col[j], lw=1.5, label=f"J{j + 1}")
    for y, lab, ls in ((mot.stallo, "stallo", "-"), (mot.stallo / 3, "1/3 stallo", ":")):
        for s in (1, -1):
            ax[1].axhline(s * y, color="0.4", ls=ls, lw=1)
        ax[1].text(t[-1], y, f" {lab}", va="center", fontsize=8, color="0.3")
    ax[1].set_ylabel("coppia motore [N*m]")
    ax[1].legend()
    for j in (1, 2, 3):
        ax[2].plot(t, log["i"][:, j], color=col[j], lw=1.5, label=f"J{j + 1}")
    ax[2].axhline(mot.I_max, color="0.4", lw=1)
    ax[2].set_ylabel("corrente [A]")
    ax[2].legend()
    ax[3].plot(t, log["dita"][:, 0] * 1000, color="#c0392b", lw=1.8, label="dito dx")
    ax[3].plot(t, -log["dita"][:, 1] * 1000, color="#7f8c8d", lw=1.2, ls="--", label="dito sx (segno invertito)")
    ax[3].set_ylabel("corsa dito [mm]")
    ax[3].set_xlabel("tempo [s]")
    ax[3].legend()
    fig.suptitle(f"Braccio light HD-1910 (L2 = L3 = 104 mm), carico {carico * 1000:.0f} g: "
                 "eretto -> orizzontale -> chiude/apre pinza -> eretto")
    fig.savefig(file, dpi=120)


def viewer(model, mot, compensa=False, coll=None):
    import mujoco.viewer

    coll = coll or Collisioni(model)
    sim = Simulatore(model, mot)
    sim.imposta(POSE["eretto"])
    with mujoco.viewer.launch_passive(model, sim.d, key_callback=coll.tasto) as v:
        coll.prepara_viewer(v)
        t0 = time.perf_counter()
        while v.is_running():
            for _ in range(10):
                if compensa:
                    i_rif = sim.coppia_gravita(sim.q) / mot.kt
                    sim.passo("corrente", i_rif)
                else:
                    sim.passo("posizione", traiettoria(sim.d.time % 9.0))
            coll.nel_viewer(v)
            v.sync()
            ritardo = sim.d.time - (time.perf_counter() - t0)
            if ritardo > 0:
                time.sleep(ritardo)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--carico", type=float, default=0.010, help="kg")
    ap.add_argument("--viewer", action="store_true")
    ap.add_argument("--compensa", action="store_true")
    opzioni_collisioni(ap)
    args = ap.parse_args()

    model, cad, mot = costruisci(args.carico)
    coll = Collisioni.da_argomenti(model, args)
    report_statico(model, cad, mot, args.carico)
    if args.viewer or args.compensa:
        viewer(model, mot, compensa=args.compensa, coll=coll)
        return
    log = simula(model, mot)
    err = np.degrees(np.abs(log["q"] - log["q_rif"]))
    print(f"\nsimulazione: errore di inseguimento max J2 {err[:, 1].max():.1f} gradi, "
          f"J3 {err[:, 2].max():.1f} gradi, J4 {err[:, 3].max():.1f} gradi")
    print(f"coppia J2 max {np.abs(log['tau'][:, 1]).max():.3f} N*m "
          f"({100 * np.abs(log['tau'][:, 1]).max() / mot.stallo:.0f}% stallo), "
          f"corrente J2 max {np.abs(log['i'][:, 1]).max():.2f} A")
    fermo = (log["t"] > 4.0) & (log["t"] < 5.0)
    print(f"orizzontale, pinza chiusa: coppia J2 {log['tau'][fermo, 1].mean():.3f} N*m, "
          f"errore statico J2 {np.degrees(np.mean(log['q'][fermo, 1] - log['q_rif'][fermo, 1])):.2f} gradi, "
          f"dita {log['dita'][fermo, 0].mean() * 1000:.2f} / {log['dita'][fermo, 1].mean() * 1000:.2f} mm")
    file = CARTELLA / "risultati" / "braccio_hd1910_light.png"
    file.parent.mkdir(exist_ok=True)
    grafico(log, mot, args.carico, file)
    print(f"\nsalvati: {CARTELLA / 'braccio_hd1910_light.xml'}, {file}")


if __name__ == "__main__":
    main()
