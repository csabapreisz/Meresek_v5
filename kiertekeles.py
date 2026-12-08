import csv
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


TENGELYEK = ("x", "y", "z")
SZINEK = ("tab:blue", "tab:orange", "tab:green")


# A mérési CSV kiválasztása a projekt mérési mappájából
def fajl_kivalasztasa():
    from tkinter import Tk, filedialog

    mappa = Path(__file__).resolve().parent / "meresi_adatok"
    ablak = Tk()
    ablak.withdraw()
    try:
        return filedialog.askopenfilename(
            parent=ablak, title="Mentett rezgésmérés megnyitása",
            initialdir=mappa if mappa.is_dir() else mappa.parent,
            filetypes=[("Mérési CSV", "*.csv"), ("Minden fájl", "*.*")]
        )
    finally:
        ablak.destroy()


# A mentett blokkadatok és a három amplitúdóspektrum beolvasása
def meres_beolvasasa(utvonal):
    blokkok, idok, rms, dominans, spektrumok, allapotok = [], [], [], [], [], []
    with open(utvonal, encoding="utf-8-sig", newline="") as fajl:
        olvaso = csv.DictReader(fajl, delimiter=";")
        fejlec = olvaso.fieldnames or []
        rms_mezok = [f"rms_{t}_m_s2" for t in TENGELYEK]
        dominans_mezok = [f"dominans_{t}_hz" for t in TENGELYEK]
        frekvenciak = sorted(int(nev.split("_")[2][:-2]) for nev in fejlec
                             if nev.startswith("amplitudo_x_") and nev.endswith("Hz_m_s2"))
        spektrum_mezok = [[f"amplitudo_{t}_{f}Hz_m_s2" for f in frekvenciak] for t in TENGELYEK]
        szukseges = ["blokk", "blokkkezdet_s"] + rms_mezok + dominans_mezok
        for mezok in spektrum_mezok:
            szukseges.extend(mezok)
        if not frekvenciak or not set(szukseges).issubset(fejlec):
            raise ValueError("A fájlból hiányzik a háromtengelyes mérési fejléc vagy a spektrum.")
        allapot_mezok = [nev for nev in fejlec if "allapot" in nev or "elter" in nev]

        for sor in olvaso:
            try:
                blokk = int(sor["blokk"])
                ido = float(sor["blokkkezdet_s"])
                rms_sor = [float(sor[nev]) for nev in rms_mezok]
                dominans_sor = [float(sor[nev]) for nev in dominans_mezok]
                spektrum = np.array([[sor[nev] for nev in mezok] for mezok in spektrum_mezok],
                                    dtype=np.float32)
                if not (np.isfinite([ido, *rms_sor, *dominans_sor]).all()
                        and np.isfinite(spektrum).all()):
                    raise ValueError("hiányzó vagy nem véges szám")
            except (TypeError, ValueError) as hiba:
                raise ValueError(f"Hibás mérési adat a CSV {olvaso.line_num}. sorában.") from hiba
            blokkok.append(blokk)
            idok.append(ido)
            rms.append(rms_sor)
            dominans.append(dominans_sor)
            spektrumok.append(spektrum)
            allapotok.append(" | ".join(f"{nev.replace('_', ' ')}: {sor[nev]}"
                                        for nev in allapot_mezok if sor[nev]))
    if not idok:
        raise ValueError("A fájlban csak fejléc van, nincs mentett mérési blokk.")
    return blokkok, np.array(idok), np.array(rms), dominans, frekvenciak, spektrumok, allapotok


# Az RMS-idősor és a kiválasztott blokk spektrumainak megjelenítése
def meres_megjelenitese(utvonal):
    blokkok, idok, rms, dominans, frekvenciak, spektrumok, allapotok = meres_beolvasasa(utvonal)
    abra, (attekintes, *spektrum_tengelyek) = plt.subplots(
        4, 1, num="Mentett mérés", figsize=(11, 8), layout="constrained"
    )
    abra.suptitle(Path(utvonal).name)
    for i, t in enumerate(TENGELYEK):
        attekintes.plot(idok, rms[:, i], ".", color=SZINEK[i], label=t.upper())
    attekintes.set(xlabel="Blokk kezdete [s]", ylabel="RMS [m/s²]",
                   title="Kattintás egy adott időpont vizsgálatához, finom léptetés a ←, → billentyűkkel")
    attekintes.legend(ncol=3, loc="upper right")
    attekintes.grid(alpha=0.25)
    jelolo = attekintes.axvline(idok[0], color="0.35", linestyle="--")
    aktualis = 0

    # A kiválasztott blokk kijelölése és a tengelyenkénti spektrumok frissítése
    def blokk_mutatasa(index):
        nonlocal aktualis
        aktualis = index
        jelolo.set_xdata([idok[index], idok[index]])
        felirat = f"{blokkok[index]}. blokk  |  {idok[index]:.3f} s"
        if allapotok[index]:
            felirat += "  |  " + allapotok[index]
        abra.suptitle(f"{Path(utvonal).name}\n{felirat}")
        felso_hatar = max(0.01, float(spektrumok[index].max()) * 1.1)
        for i, tengely in enumerate(spektrum_tengelyek):
            tengely.clear()
            tengely.vlines(frekvenciak, 0, spektrumok[index][i], color=SZINEK[i])
            tengely.set(xlim=(0, max(1, frekvenciak[-1])), ylim=(0, felso_hatar),
                        ylabel=f"{TENGELYEK[i].upper()} [m/s²]")
            tengely.set_title(f"RMS = {rms[index, i]:.3f} m/s²   |   "
                              f"Domináns frekvencia = {dominans[index][i]:g} Hz",
                              loc="left", fontsize=9)
            tengely.grid(alpha=0.25)
        spektrum_tengelyek[-1].set_xlabel("Frekvencia [Hz]")
        abra.canvas.draw_idle()

    # A kattintáshoz legközelebbi mentett blokk kiválasztása
    def kattintas(esemeny):
        if esemeny.inaxes is attekintes and esemeny.button == 1 and esemeny.xdata is not None:
            blokk_mutatasa(int(np.argmin(np.abs(idok - esemeny.xdata))))

    # Léptetés a szomszédos mentett blokkra
    def leptetes(esemeny):
        if esemeny.key == "left" and aktualis > 0:
            blokk_mutatasa(aktualis - 1)
        elif esemeny.key == "right" and aktualis + 1 < len(blokkok):
            blokk_mutatasa(aktualis + 1)

    abra.canvas.mpl_connect("button_press_event", kattintas)
    abra.canvas.mpl_connect("key_press_event", leptetes)
    blokk_mutatasa(0)
    plt.show()


if __name__ == "__main__":
    fajlnev = sys.argv[1] if len(sys.argv) > 1 else fajl_kivalasztasa()
    if fajlnev:
        try:
            meres_megjelenitese(fajlnev)
        except (OSError, ValueError, csv.Error) as hiba:
            sys.exit(f"A mérés megnyitása sikertelen: {hiba}")
