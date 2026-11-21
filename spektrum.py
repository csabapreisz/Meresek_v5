from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial

abra, tengely = plt.subplots()
frekvenciak = np.arange(129)*25600/256

vonal, = tengely.plot(frekvenciak, np.zeros(len(frekvenciak)), ".-")
tengely.set_xlim(0, frekvenciak[-1])
tengely.set_xlabel("Frekvencia [Hz]")
tengely.set_ylim(0, 2.5)
tengely.set_ylabel("Gyorsulásamplitúdó [m/s²]")
tengely.set_title("Várakozás az első mérésre")

plt.show(block=False)

with serial.serial_for_url("rfc2217://localhost:4000", baudrate=115200, timeout=2) as kapcsolat:
        aktualis_blokk = None
        amplitudok = []

        while plt.fignum_exists(abra.number):
            while kapcsolat.in_waiting > 0:
                sor = kapcsolat.readline().decode("utf-8", errors="replace").strip()
                print(repr(sor))
                if not sor.startswith("PONT,"):
                    continue

                mezok = sor.split(",")
                blokk = int(mezok[1])
                index = int(mezok[2])

                if index == 0:
                    aktualis_blokk = blokk
                    amplitudok.clear()

                if blokk != aktualis_blokk or index != len(amplitudok):
                    continue

                amplitudok.append(float(mezok[3]))
                
                if index == 128:
                    print(f"{blokk}. blokk | {len(amplitudok)} pont | "
                    f"400 Hz: {amplitudok[4]:.2f} m/s² | "
                    f"1200 Hz: {amplitudok[12]:.2f} m/s²")
                    vonal.set_ydata(amplitudok)
                    tengely.set_title(f"{blokk}. mérési blokk")
            plt.pause(0.02)
            

            

# fajl = Path(__file__).with_name("spektrum.csv")

# frekvencia_hz, amplitudo = np.loadtxt(
#     fajl, delimiter=",", skiprows=1, unpack=True
# )

# plt.stem(frekvencia_hz, amplitudo)
# plt.xlabel("Frekvencia [Hz]")
# plt.ylabel("Amplitudó [m/s²]")
# plt.title("Spektrum")
# plt.show()