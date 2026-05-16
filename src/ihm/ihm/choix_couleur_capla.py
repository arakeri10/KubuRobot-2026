from PIL import Image, ImageTk
import os
from ihm.constants import WIDTH, HEIGHT


CLICK_EVENT = "<Button-1>"
TEAM_YELLOW = "yellow"
TEAM_BLUE = "blue"
CAPLA_COUNT = 4

# Etat UI: équipe sélectionnée + couleurs des capla par zone de ramassage
CURRENT_TEAM = TEAM_YELLOW
CAPLA_COLORS_BY_ZONE = {}
ZONE_COORDS_BY_NAME = {}
PERSISTENT_CAPLA_ITEMS_BY_ZONE = {}
DEPOT_COORDS_BY_NAME = {}
DEPOT_CAPLA_ITEMS_BY_ZONE = {}
DEPOT_CONFIGS_BY_ZONE = {}
ACTIVE_MENU_ITEMS = []
ACTIVE_MENU_CAPLA_ITEMS = []
ACTIVE_MENU_ZONE = None

# =========================
# CONFIGS KAPLA (logique ChoixZones)
# =========================

# Ordre des couleurs des kaplas vu depuis la gauche de la zone
# (zone à droite du robot, perpendiculaire) : 1 = kapla Bleu, 2 = kapla Jaune
ZONE_POSSIBLE = {
    "0": [1, 1, 2, 2],
    "1": [1, 2, 1, 2],
    "2": [2, 1, 1, 2],
    "3": [2, 2, 1, 1],
    "4": [2, 1, 2, 1],
    "5": [1, 2, 2, 1],
    "-1": [3, 3, 3, 3]
}
_NUM_CONFIGS = len(ZONE_POSSIBLE) - 1

# Mapping logique (1/2/3) -> couleurs canvas
_KAPLA_COLOR_MAP = {
    1: TEAM_BLUE,
    2: TEAM_YELLOW,
    3: "gray"
}

# =========================
# TABLEAUX DE COORDONNÉES
# =========================

# Nids (zones de départ)
NIDS = [
    ("nid_jaune", 0, 0, 600/4, 450/4, "yellow"),
    ("nid_bleu",  2400/4, 0, 3000/4, 450/4, "blue"),
]

# Zones de ramassage


#zone 1 : 1300 100 ; 1100 250
#zone 2 : 500 100 ; 300 250
#zone 3 : 250 1000 ; 100 1200
#zone 4 : 870 1050 ; 725 1250
#zone 5 : mirroir grand axe a 2000


ZONES_RAMASSAGE = [
    # zone 1 : 1300 100 ; 1100 250
    ("zone_ramassage_1", 100/4, (2000-1300)/4, 250/4, (2000-1100)/4, "black"),

    # zone 2 : 500 100 ; 300 250
    ("zone_ramassage_2", 100/4, (2000-500)/4, 250/4, (2000-300)/4, "black"),

    # zone 3 : 250 1000 ; 100 1200
    ("zone_ramassage_3", 1000/4, (2000-250)/4, 1200/4, (2000-100)/4, "black"),

    # zone 4 : 870 1050 ; 725 1250
    ("zone_ramassage_4", 1050/4, (2000-870)/4, 1250/4, (2000-725)/4, "black"),

    # ===== Zones miroir (axe Y = 1500, donc y' = 3000 - y) =====
    # miroir zone 1 : 1300 2900 ; 1100 2750
    ("zone_ramassage_5", 2750/4, (2000-1300)/4, 2900/4, (2000-1100)/4, "black"),

    # miroir zone 2 : 500 2900 ; 300 2750
    ("zone_ramassage_6", 2750/4, (2000-500)/4, 2900/4, (2000-300)/4, "black"),

    # miroir zone 3 : 250 2000 ; 100 1800
    ("zone_ramassage_7", 1800/4, (2000-250)/4, 2000/4, (2000-100)/4, "black"),

    # miroir zone 4 : 870 1950 ; 725 1750
    ("zone_ramassage_8", 1750/4, (2000-870)/4, 1950/4, (2000-725)/4, "black"),
]

# Zones de dépôt
# 800 100
# 100 700
# 800 800
# 1450 1250

# miroir pareil (axe Y = 1500)

# 800 1500
# 100 1500


ZONES_DEPOT = [
    # Carrés de 200 de côté autour des centres (x, y) donnés.
    # Transformation utilisée: canvas_x = y/4 ; canvas_y = (2000-x)/4

    # centre : 800 100
    ("zone_depot_1", 0/4, (2000-900)/4, 200/4, (2000-700)/4, "green"),

    # centre : 100 700
    ("zone_depot_2", 600/4, (2000-200)/4, 800/4, (2000-0)/4, "green"),

    # centre : 800 800
    ("zone_depot_3", (800-100)/4, (2000-(800+100))/4, (800+100)/4, (2000-(800-100))/4, "green"),

    # centre : 1450 1250
    ("zone_depot_4", (1250-100)/4, (2000-(1450+100))/4, (1250+100)/4, (2000-(1450-100))/4, "green"),

    # ===== Centres miroir (axe Y = 1500, donc y' = 3000 - y) =====
    # centre miroir : 800 2900
    ("zone_depot_5", (2900-100)/4, (2000-(800+100))/4, (2900+100)/4, (2000-(800-100))/4, "green"),

    # centre miroir : 100 2300
    ("zone_depot_6", (2300-100)/4, (2000-(100+100))/4, (2300+100)/4, (2000-0)/4, "green"),

    # centre miroir : 800 2200
    ("zone_depot_7", (2200-100)/4, (2000-(800+100))/4, (2200+100)/4, (2000-(800-100))/4, "green"),

    # centre miroir : 1450 1750
    ("zone_depot_8", (1750-100)/4, (2000-(1450+100))/4, (1750+100)/4, (2000-(1450-100))/4, "green"),

    # ===== Nouvelles zones =====
    # centre : 800 1500
    ("zone_depot_9", (1500-100)/4, (2000-(800+100))/4, (1500+100)/4, (2000-(800-100))/4, "green"),

    # centre : 100 1500
    ("zone_depot_10", (1500-100)/4, (2000-(100+100))/4, (1500+100)/4, (2000-0)/4, "green"),
]


def _team_from_nid_name(nom_zone):
    return TEAM_BLUE if "bleu" in nom_zone else TEAM_YELLOW


def _toggle_capla_color(couleur):
    return TEAM_BLUE if couleur == TEAM_YELLOW else TEAM_YELLOW


def _set_team(nom_zone):
    global CURRENT_TEAM
    CURRENT_TEAM = _team_from_nid_name(nom_zone)
    print(f"Equipe sélectionnée: {CURRENT_TEAM}")


def retour(canvas, fenetre):
    print("Retour au choix couleur")
    canvas.delete("all")
    from .choix_couleur import choix_couleur
    choix_couleur(canvas, fenetre)


def continuer(canvas, fenetre):
    print("Continuer vers la sélection des capla")
    canvas.delete("all")
    # passer à l'écran suivant en important localement
    from .choix_type_match import choix_type_match
    choix_type_match(canvas, fenetre)

def _zone_orientation(zone_nom):
    # Les 4 zones centrales sont affichées en horizontal.
    # Index concernés: 3, 4, 7, 8
    if zone_nom.endswith("_3") or zone_nom.endswith("_4") or zone_nom.endswith("_7") or zone_nom.endswith("_8"):
        return "horizontal"
    return "vertical"


def _capla_geometry(x1, y1, x2, y2, orientation="vertical"):
    # Normalisation des bornes pour éviter les inversions de coins.
    left = min(x1, x2)
    right = max(x1, x2)
    top = min(y1, y2)
    bottom = max(y1, y2)

    width = right - left
    height = bottom - top

    positions = []
    if orientation == "horizontal":
        side_margin = max(2.0, width * 0.08)
        vertical_margin = max(2.0, height * 0.15)
        gap = max(1.0, width * 0.04)

        usable_width = max(4.0, width - (2 * side_margin) - ((CAPLA_COUNT - 1) * gap))
        capla_width = usable_width / CAPLA_COUNT
        capla_height = max(4.0, height * 0.55)

        capla_y1 = top + vertical_margin
        capla_y2 = min(bottom - vertical_margin, capla_y1 + capla_height)

        for idx in range(CAPLA_COUNT):
            x_start = left + side_margin + idx * (capla_width + gap)
            x_end = x_start + capla_width
            positions.append((x_start, capla_y1, x_end, capla_y2))
    else:
        side_margin = max(2.0, width * 0.12)
        vertical_margin = max(2.0, height * 0.08)
        gap = max(1.0, height * 0.04)

        usable_height = max(4.0, height - (2 * vertical_margin) - ((CAPLA_COUNT - 1) * gap))
        capla_height = usable_height / CAPLA_COUNT
        capla_width = max(4.0, width * 0.45)

        capla_x1 = left + side_margin
        capla_x2 = min(right - side_margin, capla_x1 + capla_width)

        for idx in range(CAPLA_COUNT):
            y_start = top + vertical_margin + idx * (capla_height + gap)
            y_end = y_start + capla_height
            positions.append((capla_x1, y_start, capla_x2, y_end))

    return positions


def _colors_from_config(config_id):
    # Transforme l'id de config en couleurs canvas (logique ChoixZones)
    colors = ZONE_POSSIBLE.get(str(config_id), ZONE_POSSIBLE["-1"])
    return [_KAPLA_COLOR_MAP.get(c, "gray") for c in colors]


def _clear_active_menu(canvas):
    global ACTIVE_MENU_ITEMS, ACTIVE_MENU_CAPLA_ITEMS, ACTIVE_MENU_ZONE
    for item_id in ACTIVE_MENU_ITEMS:
        canvas.delete(item_id)
    for item_id in ACTIVE_MENU_CAPLA_ITEMS:
        canvas.delete(item_id)
    ACTIVE_MENU_ITEMS = []
    ACTIVE_MENU_CAPLA_ITEMS = []
    ACTIVE_MENU_ZONE = None
    # Redessine les zones de clic ramassage au-dessus de tout
    dessiner_zones_click(canvas, None)


def _draw_zone_capla_preview(canvas, zone_nom):
    if zone_nom not in CAPLA_COLORS_BY_ZONE or zone_nom not in ZONE_COORDS_BY_NAME:
        return

    if zone_nom in PERSISTENT_CAPLA_ITEMS_BY_ZONE:
        for item_id in PERSISTENT_CAPLA_ITEMS_BY_ZONE[zone_nom]:
            canvas.delete(item_id)

    x1, y1, x2, y2 = ZONE_COORDS_BY_NAME[zone_nom]
    orientation = _zone_orientation(zone_nom)
    couleurs = CAPLA_COLORS_BY_ZONE[zone_nom]

    item_ids = []
    for idx, (rx1, ry1, rx2, ry2) in enumerate(_capla_geometry(x1, y1, x2, y2, orientation=orientation)):
        item_ids.append(
            canvas.create_rectangle(
                rx1,
                ry1,
                rx2,
                ry2,
                fill=couleurs[idx],
                outline=couleurs[idx]
            )
        )

    PERSISTENT_CAPLA_ITEMS_BY_ZONE[zone_nom] = item_ids


def _draw_depot_zone_capla(canvas, zone_nom):
    if zone_nom not in DEPOT_COORDS_BY_NAME:
        return

    if zone_nom in DEPOT_CAPLA_ITEMS_BY_ZONE:
        for item_id in DEPOT_CAPLA_ITEMS_BY_ZONE[zone_nom]:
            canvas.delete(item_id)

    x1, y1, x2, y2 = DEPOT_COORDS_BY_NAME[zone_nom]
    orientation = _zone_orientation(zone_nom)
    config_id = DEPOT_CONFIGS_BY_ZONE.get(zone_nom, 0)
    couleurs = _colors_from_config(config_id)

    item_ids = []
    for idx, (rx1, ry1, rx2, ry2) in enumerate(
        _capla_geometry(x1, y1, x2, y2, orientation=orientation)
    ):
        item_ids.append(
            canvas.create_rectangle(
                rx1,
                ry1,
                rx2,
                ry2,
                fill=couleurs[idx],
                outline=couleurs[idx]
            )
        )

    DEPOT_CAPLA_ITEMS_BY_ZONE[zone_nom] = item_ids


def _on_capla_click(canvas, zone_nom, capla_index):
    couleurs = CAPLA_COLORS_BY_ZONE[zone_nom]
    couleurs[capla_index] = _toggle_capla_color(couleurs[capla_index])

    for idx, item_id in enumerate(ACTIVE_MENU_CAPLA_ITEMS):
        canvas.itemconfig(item_id, fill=couleurs[idx], outline=couleurs[idx])

    _draw_zone_capla_preview(canvas, zone_nom)


def _show_capla_for_zone(canvas, zone_nom):
    global ACTIVE_MENU_ITEMS, ACTIVE_MENU_CAPLA_ITEMS, ACTIVE_MENU_ZONE
    _clear_active_menu(canvas)

    if zone_nom not in CAPLA_COLORS_BY_ZONE:
        CAPLA_COLORS_BY_ZONE[zone_nom] = [CURRENT_TEAM] * CAPLA_COUNT

    _draw_zone_capla_preview(canvas, zone_nom)

    canvas_width = canvas.winfo_width() or int(canvas["width"])
    canvas_height = canvas.winfo_height() or int(canvas["height"])

    panel_w = min(max(canvas_width * 0.62, 360), canvas_width - 40)
    panel_h = min(max(canvas_height * 0.42, 180), canvas_height - 40)

    panel_x1 = (canvas_width - panel_w) / 2
    panel_y1 = (canvas_height - panel_h) / 2
    panel_x2 = panel_x1 + panel_w
    panel_y2 = panel_y1 + panel_h

    overlay_id = canvas.create_rectangle(
        0,
        0,
        canvas_width,
        canvas_height,
        fill="black",
        outline="",
        stipple="gray25"
    )
    panel_id = canvas.create_rectangle(
        panel_x1,
        panel_y1,
        panel_x2,
        panel_y2,
        fill="#f0f0f0",
        outline="#202020",
        width=2
    )
    title_id = canvas.create_text(
        (panel_x1 + panel_x2) / 2,
        panel_y1 + 24,
        text=f"{zone_nom} - selection des capla",
        fill="#202020"
    )

    ACTIVE_MENU_ITEMS = [overlay_id, panel_id, title_id]
    ACTIVE_MENU_ZONE = zone_nom

    canvas.tag_bind(overlay_id, CLICK_EVENT, lambda e: _clear_active_menu(canvas))
    canvas.tag_bind(panel_id, CLICK_EVENT, lambda e: _clear_active_menu(canvas))
    canvas.tag_bind(title_id, CLICK_EVENT, lambda e: _clear_active_menu(canvas))

    couleurs = CAPLA_COLORS_BY_ZONE[zone_nom]
    orientation = _zone_orientation(zone_nom)
    capla_rect_x1 = panel_x1 + 20
    capla_rect_y1 = panel_y1 + 45
    capla_rect_x2 = panel_x2 - 20
    capla_rect_y2 = panel_y2 - 20

    for idx, (rx1, ry1, rx2, ry2) in enumerate(
        _capla_geometry(
            capla_rect_x1,
            capla_rect_y1,
            capla_rect_x2,
            capla_rect_y2,
            orientation=orientation
        )
    ):
        capla_id = canvas.create_rectangle(
            rx1,
            ry1,
            rx2,
            ry2,
            fill=couleurs[idx],
            outline=couleurs[idx]
        )
        canvas.tag_bind(
            capla_id,
            CLICK_EVENT,
            lambda e, z=zone_nom, i=idx: _on_capla_click(canvas, z, i)
        )
        ACTIVE_MENU_CAPLA_ITEMS.append(capla_id)


def _on_zone_ramassage_click(canvas, zone_nom, fenetre):
    _show_capla_for_zone(canvas, zone_nom)
    #demarrer_sequence(zone_nom, fenetre)


def _on_zone_depot_click(canvas, zone_nom):
    # Même logique que ChoixZones : on fait défiler les configs 0..N-1
    current = DEPOT_CONFIGS_BY_ZONE.get(zone_nom, 0)
    DEPOT_CONFIGS_BY_ZONE[zone_nom] = (current + 1) % _NUM_CONFIGS
    _draw_depot_zone_capla(canvas, zone_nom)

def dessiner_zones_click(canvas, fenetre):
# --- ZONES DE CLICK RAMASSAGE (TRANSPARENTE et AU-DESSUS DE TOUT) ---
    # Créées à la fin pour être au-dessus de tout
    for nom, x1, y1, x2, y2, couleur in ZONES_RAMASSAGE:
        rect = canvas.create_rectangle(
            x1 - MARGE_BORDURE, y1 - MARGE_BORDURE, x2 + MARGE_BORDURE, y2 + MARGE_BORDURE,
            fill="",
            outline="",
            width=0
        )
        canvas.tag_raise(rect)
        canvas.tag_bind(
            rect, CLICK_EVENT, 
            lambda e, n=nom: _on_zone_ramassage_click(canvas, n, fenetre)
        )
# =========================
# Création des zones
# =========================

MARGE_BORDURE = 20
def creer_zones(canvas, fenetre):
    global ZONE_COORDS_BY_NAME
    global DEPOT_COORDS_BY_NAME

    # --- NIDS ---
    for idx, (nom, x1, y1, x2, y2, couleur) in enumerate(NIDS):
        if idx == 0:
            # Nid gauche : rouge, relié à retour()
            rect = canvas.create_rectangle(
                x1, y1, x2, y2,
                fill="red",
                outline="red"
            )
            canvas.tag_bind(
                rect, CLICK_EVENT,
                lambda e: retour(canvas, fenetre)
            )
        else:
            # Nid droit : couleur d'origine, relié à continuer()
            rect = canvas.create_rectangle(
                x1, y1, x2, y2,
                fill="green",
                outline="green"
            )
            canvas.tag_bind(
                rect, CLICK_EVENT,
                lambda e: continuer(canvas, fenetre)
            )
    
    # --- ZONES DE RAMASSAGE ---
    for nom, x1, y1, x2, y2, couleur in ZONES_RAMASSAGE:
        ZONE_COORDS_BY_NAME[nom] = (x1, y1, x2, y2)
        rect = canvas.create_rectangle(
            x1, y1, x2, y2,
            fill=couleur,
            outline=couleur,
            stipple="gray25"
        )
        #redondant tkt, ca marche tres bien
        canvas.tag_bind(
            rect, CLICK_EVENT,
            lambda e, n=nom: _on_zone_ramassage_click(canvas, n, fenetre)
        )



    # --- ZONES DE DEPOT ---
    for nom, x1, y1, x2, y2, couleur in ZONES_DEPOT:
        DEPOT_COORDS_BY_NAME[nom] = (x1, y1, x2, y2)
        rect = canvas.create_rectangle(
            x1, y1, x2, y2,
            fill=couleur,
            outline=couleur,
            stipple="gray25"
        )
        # Clic = cycle de config (logique ChoixZones)
        canvas.tag_bind(
            rect, CLICK_EVENT,
            lambda e, n=nom: _on_zone_depot_click(canvas, n)
        )
        # Remplissage initial selon la config par défaut
        _draw_depot_zone_capla(canvas, nom)


def choix_couleur_capla(canvas,  fenetre):

    image = Image.open(f"{os.getcwd()}/src/ihm/ihm/img/table.png")
    image = image.resize((WIDTH, HEIGHT), Image.LANCZOS)
    photo = ImageTk.PhotoImage(image)

    canvas.create_image(0, 0, anchor="nw", image=photo)
    canvas.image = photo
    creer_zones(canvas, fenetre)