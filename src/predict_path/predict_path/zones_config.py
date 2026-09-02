# Robot coordinate system
#   X : 0 – 2000 mm  (axe court,  bas → haut dans l'image)
#   Y : 0 – 3000 mm  (axe long,   gauche → droite dans l'image)
#
# Zone format: (name, x_min, y_min, x_max, y_max)   [all values in mm]
#
# FORBIDDEN  → cellule impassable
# RESTRICTED → cellule praticable mais fortement pénalisée (coût ×10)
#
# ROBOT_RADIUS_MM : inflation automatique de chaque zone (centre robot)
# CELL_SIZE_MM    : résolution de la grille (25 mm → grille 80 × 120)

ROBOT_RADIUS_MM: int = 205  # demi-diagonale du robot 330×220 mm → √(165²+110²) ≈ 198 mm
CELL_SIZE_MM: int = 25

# ---------------------------------------------------------------------------
# Zones interdites – VERT sur l'image
# ---------------------------------------------------------------------------
FORBIDDEN_ZONES: list[tuple[str, int, int, int, int]] = [
    # Grande zone verte en haut du terrain
    ("zone_verte", 1550, 600, 2000, 2400),

# --- Zone haute (entre zone verte et bande centrale) ---
    ("bleu_haut_1", 1350, 1150, 1550, 1350),  # carré bleu centre-gauche
    ("bleu_haut_2", 1350, 1650, 1550, 1850),  # carré bleu centre-droit

    # --- Bande centrale (X ≈ 700–950) ---
    ("bleu_bord_gauche", 700, 0, 900, 200),  # gros bleu au bord gauche
    ("bleu_milieu_1", 700, 700, 900, 900),  # bleu
    ("bleu_milieu_2", 700, 1400, 900, 1600),  # bleu

    ("bleu_milieu_3", 700, 2100, 900, 2300),  # bleu
    ("bleu_bord_droit", 700, 2800, 900, 3000),  # gros bleu au bord droit

    # --- Bande basse (X ≈ 50–280) ---
    ("bleu_bas_1", 0, 600, 200, 800),  # bleu
    ("bleu_bas_2", 0, 1400, 200, 1600),  # bleu
    ("bleu_bas_3", 0, 2200, 200, 2400),  # bleu

]

# ---------------------------------------------------------------------------
# Zones restreintes – BLEU / ROUGE / JAUNE sur l'image
# ---------------------------------------------------------------------------
RESTRICTED_ZONES: list[tuple[str, int, int, int, int]] = [

    # --- Bord gauche (Y ≈ 0–200) ---
    ("rouge_gauche_haut", 1100, 100, 1300, 250),  # carré rouge, X élevé
    ("rouge_gauche_bas", 250, 100, 450, 250),  # carré rouge, X moyen

    # --- Bord droit (Y ≈ 2800–3000) ---
    ("jaune_droit_haut", 1100, 2750, 1300, 2900),  # carré jaune, X élevé
    ("jaune_droit_bas", 250, 2750, 445, 2900),  # carré jaune, X moyen

    # --- Bande centrale (X ≈ 700–950) ---
    ("rouge_milieu", 725, 1050, 875, 1250),  # rouge
    ("jaune_milieu", 725, 1750, 875, 1950),  # jaune

    # --- Bande basse (X ≈ 50–280) ---
    ("rouge_bas", 100, 1000, 250, 1200),  # rouge
    ("jaune_bas", 100, 1800, 250, 2000),  # jaune

]
