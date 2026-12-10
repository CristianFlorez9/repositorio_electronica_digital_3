"""
@file graficar_lazo.py
@brief Grafica la simulación en lazo cerrado (lazo.csv, generado con: test_lazo csv).

Uso:
    ./build-test/test_lazo csv
    python3 test/graficar_lazo.py lazo.csv simulacion_lazo.png

Sirve también para la telemetría real: con 'tel csv' guarde la salida de la terminal en un
archivo y use --real; se grafican x_mm, y_mm, ux_deg, uy_deg y el modo.
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

MODOS = {0: "INIT", 1: "RUN", 2: "PAUSE", 3: "MANUAL"}


def leer(ruta, real):
    t, x, y, ux, uy, modo = [], [], [], [], [], []
    with open(ruta, newline="") as f:
        filas = [l for l in f if l.strip() and not l.startswith("#")]
    if real:
        campos = ["t_ms", "modo", "causa", "valida", "x_mm", "y_mm", "ref_x", "ref_y", "ex",
                  "ey", "ux_deg", "uy_deg", "s1_deg", "s2_deg", "s3_deg", "t_ctrl_us",
                  "t_panel_us", "desbordes"]
        for r in csv.DictReader(filas, fieldnames=campos):
            t.append(float(r["t_ms"]) / 1000.0)
            x.append(float(r["x_mm"])); y.append(float(r["y_mm"]))
            ux.append(float(r["ux_deg"])); uy.append(float(r["uy_deg"]))
            modo.append(int(r["modo"]))
    else:
        for r in csv.DictReader(filas):
            t.append(float(r["t"]))
            x.append(float(r["x_real"])); y.append(float(r["y_real"]))
            ux.append(float(r["ux"])); uy.append(float(r["uy"]))
            modo.append(int(r["modo"]))
    return t, x, y, ux, uy, modo


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    real = "--real" in sys.argv
    entrada = args[0] if args else "lazo.csv"
    salida = args[1] if len(args) > 1 else "simulacion_lazo.png"
    t, x, y, ux, uy, modo = leer(entrada, real)

    fig, ax = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True,
                           gridspec_kw={"height_ratios": [3, 2, 0.6]})
    ax[0].plot(t, x, label="x (mm)", color="#2a6fdb", lw=1.2)
    ax[0].plot(t, y, label="y (mm)", color="#e07b00", lw=1.2)
    ax[0].axhspan(-5, 5, color="0.85", zorder=0, label="±5 mm")
    ax[0].set_ylabel("posición respecto\nal origen (mm)")
    ax[0].legend(loc="upper right", frameon=False, ncol=3)
    ax[0].grid(alpha=0.3)

    ax[1].plot(t, ux, label="θx pedida", color="#2a6fdb", lw=1.0)
    ax[1].plot(t, uy, label="θy pedida", color="#e07b00", lw=1.0)
    ax[1].set_ylabel("inclinación (°)")
    ax[1].legend(loc="upper right", frameon=False, ncol=2)
    ax[1].grid(alpha=0.3)

    ax[2].step(t, modo, where="post", color="0.3", lw=1.0)
    ax[2].set_yticks(list(MODOS.keys()))
    ax[2].set_yticklabels(list(MODOS.values()), fontsize=7)
    ax[2].set_xlabel("tiempo (s)")
    ax[2].set_ylim(-0.5, 3.5)

    fig.suptitle("Sisyphus: " + ("telemetría" if real else "simulación en lazo cerrado"))
    fig.tight_layout()
    fig.savefig(salida, dpi=130)
    print("guardado", salida)


if __name__ == "__main__":
    main()
