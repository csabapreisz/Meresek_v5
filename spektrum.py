from pathlib import Path
from datetime import datetime

import matplotlib.pyplot as plt
import socket
import csv
import struct
from time import monotonic

frekvenciak = [i * 100 for i in range(129)]
pontok_szama = len(frekvenciak)
spektrum_formatum = struct.Struct(f"<{3 * pontok_szama}f")
allapot_nevek = {"G": "Referenciagyűjtés", "R": "Referenciasávban", "E": "Eltérés"}
allapot_nevek.update({
    "GGG": "Referenciagyűjtés",
    "RRR": "Referenciasávban",
    "ERR": "Eltérés: X",
    "RER": "Eltérés: Y",
    "RRE": "Eltérés: Z",
    "EER": "Eltérés: X, Y",
    "ERE": "Eltérés: X, Z",
    "REE": "Eltérés: Y, Z",
    "EEE": "Eltérés: X, Y, Z",
})

abra, tengelyek = plt.subplots(
    3, 1, sharex=True, 
    num="Spektrum", 
    figsize=(10, 7), 
    layout="constrained"
)

vonalak = []
for tengely, nev, szin in zip(tengelyek, ["X", "Y", "Z"], ["tab:blue", "tab:orange", "tab:green"]):
    vonalak.append(tengely.vlines(frekvenciak, 0, 0, colors=szin, linewidths=1.7))
    tengely.set_ylabel(f"{nev} [m/s²]")
    tengely.set_ylim(0, 2.5)
    tengely.set_axisbelow(True)
    tengely.grid(True, color="0.85", linewidth=0.7)

tengelyek[2].set_xlim(0, frekvenciak[-1])
tengelyek[2].set_xlabel("Frekvencia [Hz]")
abra.suptitle("A gyorsulás amplitúdóspektruma")
allapotsor = tengelyek[0].set_title("Várakozás az első blokkra", loc="left", fontsize=10)
aktualis_blokk = None
elozo_teljes_blokk = None

with socket.create_connection(("192.168.4.1", 5000), timeout=10) as kapcsolat:
    input("Kapcsolódva, a spektrumküldés indításához nyomj Entert.")

    def leallitas_kerese(esemeny):  # A mérés leállításának kérése az Esc billentyűvel
        if esemeny.key == "escape":
            abra.canvas.mpl_disconnect(billentyu_azonosito)
            kapcsolat.sendall(b"L") # Leállítási parancs küldése a szervernek
            print("Leállítási parancs elküldve.")
    billentyu_azonosito = abra.canvas.mpl_connect("key_press_event", leallitas_kerese)

    mappa = Path(__file__).resolve().parent / "meresi_adatok"
    mappa.mkdir(exist_ok=True)
    fajlnev = datetime.now().strftime("meres_%Y%m%d_%H%M%S.csv")  # CSV fájl a mérési eredmények utólagos kiértékelhetősége érdekében
    utvonal = mappa / fajlnev

    with (
        kapcsolat.makefile("rb") as sorok,
        utvonal.open("x", encoding="utf-8", newline="") as fajl,
    ):
        csv_iro = csv.writer(fajl, delimiter=";")

        fejlec = ["blokk", "blokkkezdet_s", "rms_x_m_s2", "dominans_x_hz", "rms_y_m_s2", "dominans_y_hz", "rms_z_m_s2", "dominans_z_hz"]
        for nev in ["x", "y", "z"]:
            for frekvencia in frekvenciak:
                fejlec.append(f"amplitudo_{nev}_{frekvencia}Hz_m_s2")
        fejlec.append("allapot")
        csv_iro.writerow(fejlec)

        print(f"A mérés fájlja: {utvonal}")
        kapcsolat.sendall(b"I") # Indítási parancs küldése a szervernek
        plt.show(block=False)
        kovetkezo_rajzolas = 0.0
        for sor in sorok:
            if not plt.fignum_exists(abra.number):
                break

            mezok = sor.decode("ascii").strip().split(",")
            if len(mezok) == 3 and mezok[0] == "ALLAPOT":
                if int(mezok[1]) == aktualis_blokk:
                    allapot = allapot_nevek.get(mezok[2], "Ismeretlen")
                continue

            if mezok[0] == "BLOKK":
                aktualis_blokk = int(mezok[1])
                rms_x = float(mezok[2])
                dominans_x_hz = float(mezok[3])
                rms_y = float(mezok[4])             # Az elküldött adatok kiolvasása
                dominans_y_hz = float(mezok[5])
                rms_z = float(mezok[6])
                dominans_z_hz = float(mezok[7])
                allapot = "Nincs állapotadat"

            elif mezok[0] == "SPEKTRUM":
                adat = sorok.read(spektrum_formatum.size)
                if len(adat) != spektrum_formatum.size:
                    print("A kapcsolat egy spektrum átvitele közben lezárult.")
                    break

                ertekek = spektrum_formatum.unpack(adat)
                amplitudok_x = ertekek[:pontok_szama]
                amplitudok_y = ertekek[pontok_szama:2 * pontok_szama]
                amplitudok_z = ertekek[2 * pontok_szama:]

                if elozo_teljes_blokk is not None:
                    if aktualis_blokk != elozo_teljes_blokk + 10:
                        print(f"Ugrás a teljes blokkok között: "f"{elozo_teljes_blokk} → {aktualis_blokk}")

                elozo_teljes_blokk = aktualis_blokk
                harom_tengely = [amplitudok_x, amplitudok_y, amplitudok_z]
                blokkkezdet_s = aktualis_blokk * 256 / 25600    # A blokk kezdetének kiszámítása a mérés indításához képest
                adatsor = [aktualis_blokk, blokkkezdet_s, rms_x, dominans_x_hz, rms_y, dominans_y_hz, rms_z, dominans_z_hz]

                for amplitudok in harom_tengely:
                    adatsor.extend(amplitudok)

                adatsor.append(allapot)
                csv_iro.writerow(adatsor)
                if monotonic() < kovetkezo_rajzolas:    # A következő blokk fogadása, ha még nem esedékes a rajzolás
                    continue
                legnagyobb = max(max(amplitudok) for amplitudok in harom_tengely)
                felso_hatar = max(0.1, legnagyobb * 1.1)

                for tengely, vonal, amplitudok in zip(tengelyek, vonalak, harom_tengely):
                    szakaszok = []
                    for frekvencia, amplitudo in zip(frekvenciak, amplitudok):
                        szakaszok.append([(frekvencia, 0), (frekvencia, amplitudo)])
                    vonal.set_segments(szakaszok)
                    tengely.set_ylim(0, felso_hatar)

                allapotsor.set_text(f"{aktualis_blokk}. mérési blokk | {allapot}")
                abra.canvas.draw_idle()
                plt.pause(0.001)
                kovetkezo_rajzolas = monotonic() + 0.05

plt.close(abra)