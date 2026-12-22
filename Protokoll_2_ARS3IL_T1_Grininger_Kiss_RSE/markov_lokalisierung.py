# Protokoll 2

import matplotlib.pyplot as plt

N = 10
landmarken = [1, 4, 7]

P_HIT = 0.8
P_FALSE = 0.3


bel = [1.0 / N] * N
verlauf = []


def ausgabe(titel, bel):
    verlauf.append((titel, bel))
    print(titel)
    for i, p in enumerate(bel):
        print(f"  Zelle {i + 1:2d}: {p:.4f}")
    print()


def sense(bel, erkannt):
    neu = []
    for i in range(N):
        zelle = i + 1
        if zelle in landmarken:
            p = P_HIT if erkannt else 1 - P_HIT
        else:
            p = P_FALSE if erkannt else 1 - P_FALSE
        neu.append(bel[i] * p)
    summe = sum(neu)
    return [p / summe for p in neu]


def move(bel, schritte):
    neu = [0.0] * N
    for i in range(N):
        neu[(i + schritte) % N] = bel[i]
    return neu


ausgabe("Start", bel)

bel = sense(bel, True)
ausgabe("1. Landmarke erkannt", bel)

bel = move(bel, 3)
ausgabe("2. 3 Zellen gegen den Uhrzeigersinn", bel)

bel = sense(bel, True)
ausgabe("3. Landmarke erkannt", bel)

bel = move(bel, 4)
ausgabe("4. 4 Zellen gegen den Uhrzeigersinn", bel)

bel = sense(bel, False)
ausgabe("5. Keine Landmarke erkannt", bel)


# Visualisierung: ein Balkendiagramm pro Schritt
zellen = list(range(1, N + 1))
fig, achsen = plt.subplots(2, 3, figsize=(13, 7), sharey=True)

for ax, (titel, werte) in zip(achsen.flat, verlauf):
    for z in landmarken:
        ax.axvspan(z - 0.5, z + 0.5, color="#efefef", zorder=0)
    ax.bar(zellen, werte, width=0.7, color="#257de0", zorder=2)
    i_max = werte.index(max(werte))
    ax.text(i_max + 1, werte[i_max] + 0.01, f"{werte[i_max]:.3f}",
            ha="center", fontsize=9, color="#191919")
    ax.set_title(titel, fontsize=10, loc="left")
    ax.set_xticks(zellen)
    ax.set_ylim(0, 0.5)
    ax.grid(axis="y", color="#e0e0e0", linewidth=0.8, zorder=1)
    for seite in ["top", "right"]:
        ax.spines[seite].set_visible(False)

for ax in achsen[1]:
    ax.set_xlabel("Zelle")
for ax in achsen[:, 0]:
    ax.set_ylabel("Wahrscheinlichkeit")

fig.suptitle("Markov Lokalisierung")
fig.tight_layout()
plt.savefig("markov_lokalisierung.png", dpi=150)
plt.show()
