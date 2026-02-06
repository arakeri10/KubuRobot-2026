from ihm.sequence_caisse import demarrer_sequence

# =========================
# TABLEAUX DE COORDONNÉES
# =========================

# Nids (zones de départ)
NIDS = [
    ("nid_jaune", 50, 0, 198, 155, "yellow"),
    ("nid_bleu",  802, 0, 950, 155, "blue"),
]

# Zones de ramassage
ZONES_RAMASSAGE = [
    ("zone_ramassage_1", 232, 87, 300, 140, "black"),
    ("zone_ramassage_2", 30, 245, 83, 313, "black"),
    ("zone_ramassage_3", 30, 525, 83, 593, "black"),
]


# =========================
# Création des zones
# =========================
def creer_zones(canvas, fenetre):

    # --- NIDS ---
    for nom, x1, y1, x2, y2, couleur in NIDS:
        rect = canvas.create_rectangle(
            x1, y1, x2, y2,
            fill=couleur,
            outline=couleur,
            stipple="gray25"
        )

        canvas.tag_bind(
            rect, "<Button-1>",
            lambda e, n=nom: print(f"{n} sélectionné")
        )

    # --- ZONES DE RAMASSAGE ---
    for nom, x1, y1, x2, y2, couleur in ZONES_RAMASSAGE:
        rect = canvas.create_rectangle(
            x1, y1, x2, y2,
            fill=couleur,
            outline=couleur,
            stipple="gray25"
        )

        canvas.tag_bind(
            rect, "<Button-1>",
            lambda e, n=nom: demarrer_sequence(n, fenetre)
        )
