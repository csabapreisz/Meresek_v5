from pathlib import Path
from datetime import datetime

import matplotlib.pyplot as plt
import numpy as np
import serial
import socket
import csv

frekvenciak = [i * 100 for i in range(129)]

allapot_nevek = {"G": "Referenciagyűjtés", "R": "Referenciasávban", "E": "Eltérés"}

abra, tengely = plt.subplots(
    num="Spektrum",
    figsize=(10, 5),
    layout="constrained"
)

vonalak = tengely.vlines(frekvenciak, ymin=0, ymax=0, colors="tab:blue", linewidths=1.7)

tengely.set_xlim(0, frekvenciak[-1])
tengely.set_ylim(0, 2.5)
tengely.set_xlabel("Frekvencia [Hz]")
tengely.set_ylabel("Gyorsulásamplitúdó [m/s²]")

tengely.set_axisbelow(True)
tengely.grid(axis="y", color="0.85", linewidth=0.7)

abra.suptitle("A gyorsulás amplitúdóspektruma", fontsize=15, fontweight="bold")
allapotsor = tengely.set_title("Várakozás az első blokkra", loc="left", fontsize=10)

aktualis_blokk = None
amplitudok = []

with socket.create_connection(("localhost", 5000), timeout=10) as kapcsolat:
    input("Kapcsolódva, a spektrumküldés indításához nyomj Entert.")

    kapcsolat.sendall(b"I") # Indítási parancs küldése a szervernek
    def leallitas_kerese(esemeny):
        if esemeny.key == "escape":
            abra.canvas.mpl_disconnect(billentyu_azonosito)
            kapcsolat.sendall(b"L") # Leállítási parancs küldése a szervernek
            print("Leállítási parancs elküldve.")
    billentyu_azonosito = abra.canvas.mpl_connect("key_press_event", leallitas_kerese)

    mappa = Path(__file__).resolve().parent / "meresi_adatok"
    mappa.mkdir(exist_ok=True)
    fajlnev = datetime.now().strftime("tesztjel_%Y%m%d_%H%M%S_%f.csv")
    utvonal = mappa / fajlnev

    with (
        kapcsolat.makefile("r", encoding="utf-8") as sorok,
        utvonal.open("x", encoding="utf-8", newline="") as fajl,
    ):
        csv_iro = csv.writer(fajl, delimiter=";")

        fejlec = ["blokk", "blokkkezdet_s", "rms_m_s2", "dominans_hz"]
        for frekvencia in frekvenciak:
            fejlec.append(f"amplitudo_{frekvencia}Hz_m_s2")
        fejlec.append("allapot")
        csv_iro.writerow(fejlec)

        print(f"A mérés fájlja: {utvonal}")
        kapcsolat.sendall(b"I")
        plt.show(block=False)
        for sor in sorok:
            if not plt.fignum_exists(abra.number):
                break

            mezok = sor.strip().split(",")
            if len(mezok) == 3 and mezok[0] == "ALLAPOT":
                if int(mezok[1]) == aktualis_blokk:
                    allapot = allapot_nevek.get(mezok[2], "Ismeretlen")
                continue
            if len(mezok) != 4:
                continue

            if mezok[0] == "BLOKK":
                aktualis_blokk = int(mezok[1])
                rms = float(mezok[2])
                dominans_hz = float(mezok[3])
                amplitudok = []
                allapot = "Nincs állapotadat"

            elif mezok[0] == "PONT" and int(mezok[1]) == aktualis_blokk:
                index = int(mezok[2])
                if index != len(amplitudok):
                    aktualis_blokk = None
                    continue

                amplitudok.append(float(mezok[3]))

                if len(amplitudok) == 129:
                    blokkkezdet_s = aktualis_blokk * 256 / 25_600
                    meresi_sor = [aktualis_blokk, blokkkezdet_s, rms, dominans_hz] + amplitudok
                    meresi_sor.append(allapot)
                    csv_iro.writerow(meresi_sor)
                    fajl.flush()
                    szakaszok = []
                    for frekvencia, amplitudo in zip(frekvenciak, amplitudok):
                        szakaszok.append([(frekvencia, 0), (frekvencia, amplitudo)])
                    vonalak.set_segments(szakaszok)
                    allapotsor.set_text(f"{aktualis_blokk}. blokk    |    RMS: {rms:.3f} m/s²    |    "f"Domináns frekvencia: {dominans_hz:.0f} Hz    |    Állapot: {allapot}")
                    abra.canvas.draw_idle()
                    plt.pause(0.02)

plt.close(abra)