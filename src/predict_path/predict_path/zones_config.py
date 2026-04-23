# Robot coordinate system
#   X : 0 – 2000 mm  (width,  short axis)
#   Y : 0 – 3000 mm  (length, long  axis)
#
# Zone format: (name, x_min, y_min, x_max, y_max)   [all values in mm]
#
# These zones feed directly into the A* grid builder.
# FORBIDDEN  → cellule impassable (mur, structure fixe, zone réglementaire interdite)
# RESTRICTED → cellule praticable mais fortement pénalisée (coût ×10)
#
# ROBOT_RADIUS_MM : inflation automatique de chaque obstacle autour de son contour
# pour que le centre du robot ne passe jamais à moins de robot_radius des bords.
#
# CELL_SIZE_MM : résolution de la grille (50 mm → grille 40 × 60 = 2 400 cellules).

ROBOT_RADIUS_MM: int = 150
CELL_SIZE_MM: int = 50

# ---------------------------------------------------------------------------
# Zones interdites – impassables
# ---------------------------------------------------------------------------
# Exemples courants à décommenter / adapter :
#   Panneau central :        ("panneau",      900, 1400, 1100, 1600)
#   Structure fixe :         ("structure_1",  300, 800,  500,  1000)
FORBIDDEN_ZONES: list[tuple[str, int, int, int, int]] = [
]

# ---------------------------------------------------------------------------
# Zones restreintes – praticables mais fortement pénalisées
# ---------------------------------------------------------------------------
# Nids de départ : une seule des deux sera réellement l'adversaire selon l'équipe ;
# on les pénalise toutes les deux par défaut pour plus de sécurité.
#   Nid jaune : X [1550, 2000], Y [0,    600]
#   Nid bleu  : X [1550, 2000], Y [2400, 3000]
RESTRICTED_ZONES: list[tuple[str, int, int, int, int]] = [
    ("nid_jaune", 1550, 0,    2000, 600),
    ("nid_bleu",  1550, 2400, 2000, 3000),
]
