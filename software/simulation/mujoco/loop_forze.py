"""Braccio light HD-1910 in MuJoCo: movimento in loop su cui puoi applicare forze col mouse.

Il robot ripete una sequenza di pose (rotazione della base, braccio avanti, presa, spostamento,
rilascio) con il controllo di posizione dei servo. Nel viewer:
    doppio clic su un pezzo          -> lo selezioni
    Ctrl + tasto destro e trascina   -> applichi una forza
    Ctrl + tasto sinistro e trascina -> applichi una coppia
Nel terminale vedi ogni 0,5 s la forza che stai applicando, coppie e correnti dei motori.

Uso (ambiente sim2real):
    python loop_forze.py                 rigidezza normale
    python loop_forze.py --morbido 0.3   guadagni al 30%: il braccio cede di piu' quando lo spingi
    python loop_forze.py --carico 0.02   carico in pinza [kg]
    python loop_forze.py --lento 2       sequenza 2 volte piu' lenta
    python loop_forze.py --forme contorni --senza-tavolo   collisioni: vedi braccio_hd1910_light.py
Tasti nel viewer: 7 cambia forme di collisione, 8 tavolo si'/no, 9 collisioni tra i pezzi si'/no.
"""
import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

from braccio_hd1910_light import (CHIUSA as C, Collisioni, HD1910, Simulatore, costruisci, minimum_jerk,
                                  opzioni_collisioni)

# C = angolo di J4 con le dita a contatto, letto da modello_light.json
# (q1, q2, q3, q4) in radianti; q2 < 0 porta il braccio verso +x
SEQUENZA = [
    np.array([0.0, 0.0, 0.0, 0.0]),     # eretto
    np.array([0.8, -0.6, -0.9, 0.0]),   # ruota la base e si allunga in avanti
    np.array([0.8, -0.6, -0.9, C]),     # chiude la pinza
    np.array([-0.8, -0.9, -0.5, C]),    # porta "l'oggetto" dall'altra parte
    np.array([-0.8, -0.9, -0.5, 0.0]),  # apre
    np.array([0.0, -1.2, 0.7, 0.0]),    # braccio basso e gomito piegato
    np.array([0.0, -1.57, 0.0, 0.0]),   # orizzontale (coppia massima su J2)
]
T_MOTO, T_PAUSA = 1.5, 0.4


def riferimento(t, lento=1.0):
    tm, tp = T_MOTO * lento, T_PAUSA * lento
    periodo = len(SEQUENZA) * (tm + tp)
    t = t % periodo
    k = int(t // (tm + tp))
    s = t - k * (tm + tp)
    q0, q1 = SEQUENZA[k], SEQUENZA[(k + 1) % len(SEQUENZA)]
    return q0.copy() if s < tp else minimum_jerk(q0, q1, tm, s - tp)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--carico", type=float, default=0.010, help="kg")
    ap.add_argument("--morbido", type=float, default=1.0, help="fattore sui guadagni Kp, Kd (es. 0.3)")
    ap.add_argument("--lento", type=float, default=1.0, help="fattore sui tempi della sequenza")
    opzioni_collisioni(ap)
    args = ap.parse_args()

    mot = HD1910()
    mot.Kp *= args.morbido
    mot.Kd *= args.morbido
    model, cad, mot = costruisci(args.carico, mot)
    coll = Collisioni.da_argomenti(model, args)
    sim = Simulatore(model, mot)
    sim.imposta(SEQUENZA[0])
    mujoco.mj_forward(model, sim.d)
    rig = mot.Kp * mot.kt / mot.R
    print(f"rigidezza equivalente dei giunti: {rig:.1f} N*m/rad ({rig * np.pi / 180:.3f} N*m per grado)")
    print("doppio clic su un pezzo, poi Ctrl + tasto destro (forza) o sinistro (coppia) e trascina\n")

    with mujoco.viewer.launch_passive(model, sim.d, key_callback=coll.tasto) as v:
        coll.prepara_viewer(v)
        t0 = time.perf_counter()
        prossima_stampa = 0.0
        while v.is_running():
            for _ in range(10):
                tau, i = sim.passo("posizione", riferimento(sim.d.time, args.lento))
            coll.nel_viewer(v)
            v.sync()
            if sim.d.time >= prossima_stampa:
                F = sim.d.xfrc_applied[:, :3]
                k = int(np.argmax(np.linalg.norm(F, axis=1)))
                fn = np.linalg.norm(F[k])
                spinta = f"forza {fn:5.2f} N su '{model.body(k).name}'" if fn > 1e-6 else "nessuna forza"
                err = np.degrees(sim.q - riferimento(sim.d.time, args.lento))
                print(f"t={sim.d.time:6.1f} s | {spinta:32s} | tau [N*m] "
                      + " ".join(f"{x:+.3f}" for x in tau)
                      + " | i [A] " + " ".join(f"{x:+.2f}" for x in i)
                      + " | errore [gradi] " + " ".join(f"{x:+.1f}" for x in err))
                prossima_stampa += 0.5
            ritardo = sim.d.time - (time.perf_counter() - t0)
            if ritardo > 0:
                time.sleep(ritardo)


if __name__ == "__main__":
    main()
