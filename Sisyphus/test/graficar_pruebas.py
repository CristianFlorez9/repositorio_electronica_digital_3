"""
@file graficar_pruebas.py
@brief Gráficas de las pruebas de aceptación sobre la plataforma real (telemetría 'tel csv').

Uso:
    python3 test/graficar_pruebas.py escalon pruebas/prueba1_escalon.csv pruebas/fig_escalon.png
    python3 test/graficar_pruebas.py retiro  pruebas/prueba3_retiro.csv  pruebas/fig_retiro.png
    python3 test/graficar_pruebas.py ciclo   pruebas/prueba1_escalon.csv pruebas/fig_ciclo.png

El CSV es la salida de 'tel csv' copiada del monitor serial, sin las marcas de tiempo del
monitor ni las líneas que empiezan con '#'. Las muestras con valida = 0 (la bola perdió
contacto con el panel un instante) se dibujan como puntos grises: el control conserva la
última posición válida.
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def leer(ruta):
    with open(ruta, newline="") as f:
        filas = list(csv.DictReader(l for l in f if l.strip() and not l.startswith("#")))
    t0 = int(filas[0]["t_ms"])
    d = {k: [float(r[k]) for r in filas] for k in filas[0] if k != "t_ms"}
    d["t"] = [(int(r["t_ms"]) - t0) / 1000.0 for r in filas]
    return d


def escalon(d, salida):
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for a, eje in zip(ax[:2], ("x", "y")):
        v = [i for i, q in enumerate(d["valida"]) if q == 1]
        nv = [i for i, q in enumerate(d["valida"]) if q == 0]
        a.plot(d["t"], d["ref_" + eje], "k--", lw=1.2, label="referencia")
        a.plot([d["t"][i] for i in v], [d[eje + "_mm"][i] for i in v], ".-", ms=3, lw=0.8,
               label="posición (válida)")
        a.plot([d["t"][i] for i in nv], [d[eje + "_mm"][i] for i in nv], ".", color="0.6",
               ms=3, label="sin contacto (se retiene)")
        a.set_ylabel(eje + " (mm)")
        a.grid(alpha=0.3)
        a.legend(loc="upper right", fontsize=8)
    ax[2].plot(d["t"], d["ux_deg"], lw=0.8, label="inclinación X")
    ax[2].plot(d["t"], d["uy_deg"], lw=0.8, label="inclinación Y")
    ax[2].set_ylabel("inclinación (°)")
    ax[2].set_xlabel("tiempo (s)")
    ax[2].grid(alpha=0.3)
    ax[2].legend(loc="upper right", fontsize=8)
    fig.suptitle("Escalones de referencia de 40 mm (RNF-01, RNF-02) — plataforma real")
    fig.tight_layout()
    fig.savefig(salida, dpi=130)


def retiro(d, salida):
    ip = d["modo"].index(2)
    ir = next(i for i in range(ip, len(d["modo"])) if d["modo"][i] == 1)
    a0, a1 = d["t"][ip] - 2.0, d["t"][ir] + 3.0
    idx = [i for i, t in enumerate(d["t"]) if a0 <= t <= a1]
    t = [d["t"][i] for i in idx]
    fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    ax[0].step(t, [d["valida"][i] for i in idx], where="post")
    ax[0].set_ylabel("medida válida")
    ax[1].step(t, [d["modo"][i] for i in idx], where="post", color="C3")
    ax[1].set_yticks([1, 2])
    ax[1].set_yticklabels(["RUN", "PAUSE"])
    ax[1].set_ylabel("modo")
    ax[2].plot(t, [d["ux_deg"][i] for i in idx], label="inclinación X")
    ax[2].plot(t, [d["uy_deg"][i] for i in idx], label="inclinación Y")
    ax[2].set_ylabel("inclinación (°)")
    ax[2].set_xlabel("tiempo (s)")
    ax[2].legend(fontsize=8)
    for a in ax:
        a.grid(alpha=0.3)
        a.axvline(d["t"][ip], color="k", ls=":", lw=1)
        a.axvline(d["t"][ir], color="k", ls=":", lw=1)
    fig.suptitle("Retiro y regreso de la bola (RF-05) — plataforma real")
    fig.tight_layout()
    fig.savefig(salida, dpi=130)


def ciclo(d, salida):
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.hist(d["t_ctrl_us"], bins=30)
    ax.axvline(2000, color="r", ls="--", label="límite RNF-03 (2 ms)")
    ax.set_xlabel("duración del ciclo de control (µs, máximo de cada ventana de 50 ms)")
    ax.set_ylabel("ventanas")
    ax.legend()
    ax.grid(alpha=0.3)
    fig.suptitle("Tiempo de ejecución del ciclo de control (RNF-03)")
    fig.tight_layout()
    fig.savefig(salida, dpi=130)


if __name__ == "__main__":
    tipo, entrada, salida = sys.argv[1:4]
    {"escalon": escalon, "retiro": retiro, "ciclo": ciclo}[tipo](leer(entrada), salida)
