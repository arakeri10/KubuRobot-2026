#!/usr/bin/env python3
"""IHM CDR2026 – Interface robot avec sélection couleur, zones kapla et match."""

import math
import os
import subprocess
import tkinter as tk
from time import sleep

from PIL import Image, ImageTk

# ── Données zones ─────────────────────────────────────────────────────────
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
NUM_ZONES = 8
CAPLA_COUNT = 4

# ── Thème ─────────────────────────────────────────────────────────────────
VERT        = "#4CAF50"
VERT_F      = "#2E7D32"
ROUGE       = "#D32F2F"
BLEU        = "#1565C0"
ORANGE      = "#F57C00"
GRIS        = "#78909C"
NOIR        = "#212121"
FOND        = "#ECEFF1"
BTN_FG      = "white"
BLEU_KAPLA  = "#1565C0"
JAUNE_KAPLA = "#F9A825"
CARD_BG     = "#CFD8DC"
CARD_HOVER  = "#B0BEC5"

F_TITRE  = ("Arial", 17, "bold")
F_BTN    = ("Arial", 13, "bold")
F_BTN_SM = ("Arial", 11)
F_STATUS = ("Arial", 9)
F_LABEL  = ("Arial", 11)
F_XL     = ("Arial", 22, "bold")

# ── ROS2 / Mock automatique ───────────────────────────────────────────────
_HAS_ROS = True
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String, Int8
    from geometry_msgs.msg import Point, Polygon
    from cmd_txt.Command import Command
    _HAS_ROS = True
except ImportError:
    pass

if not _HAS_ROS:
    from types import SimpleNamespace

    rclpy = SimpleNamespace(
        init=lambda args=None: None,
        shutdown=lambda: None,
        ok=lambda: True,
        spin_once=lambda node, timeout_sec=0: None,
    )

    class Node:
        def __init__(self, name=''):
            pass
        def get_logger(self):
            return SimpleNamespace(info=print, warning=print)
        def declare_parameter(self, *a, **kw):
            pass
        def get_parameter(self, n):
            return SimpleNamespace(
                get_parameter_value=lambda: SimpleNamespace(integer_value=0))
        def destroy_node(self):
            pass


# ── Nœud ROS2 ─────────────────────────────────────────────────────────────
class ROS2Data(Node):

    def __init__(self):
        super().__init__('ros2_ihm')
        self.declare_parameter("Starting", -1)
        self.zone = str(self.get_parameter('Starting').get_parameter_value().integer_value)

        if self.zone is None:
            self.zone = "0"
        self.get_logger().info(f"Zone de démarage du robot : {self.zone}")

        self.couleur = 1 if self.zone in ["2", "4", "6"] else 2

        self.ihm_publisher             = self.create_publisher(String, 'ihm_data', 10)
        self.color_publisher           = self.create_publisher(Int8, 'color_data', 10)
        self.zone_data_publisher       = self.create_publisher(String, 'zone_data', 10)
        self.get_zone_publisher        = self.create_publisher(Int8, 'zone', 10)
        self.tirette_publisher         = self.create_publisher(Int8, 'tirette', 10)
        self.update_position_publisher = self.create_publisher(Point, 'update_position', 10)
        self.dynamixel_publisher       = self.create_publisher(String, 'instruction_dynamixel', 10)
        self.request_cam_publisher     = self.create_publisher(Int8, 'request_cam', 10)

        self.odometry_subscriber       = self.create_subscription(Point, 'odometry', self.handle_odometry, 10)
        self.timer_subscriber          = self.create_subscription(Int8, 'timer', self.handle_timer, 10)
        self.tirette_subscriber        = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.ihm_subscriber            = self.create_subscription(String, 'ihm_data', self.handle_ihm_data, 10)
        self.detected_robot_subscriber = self.subscription = self.create_subscription(Polygon, 'detected_robot', self.handle_detected_robot, 10)

        self.match_started             = False
        self.tirette = -2
        self.timer = -1
        self.odometry = Point()
        self.ihm_data = ""
        self.detected_robot = Polygon()

        col = Int8()
        col.data = self.couleur
        data = String()
        data.data = self.zone

        if not os.environ.get('DISPLAY'):
            while self.ihm_data != self.zone:
                self.ihm_publisher.publish(data)
                self.color_publisher.publish(col)
            
        self.get_logger().info(f"Zone de départ selectionnée : {self.ihm_data}") 

    def handle_tirette(self, tirette: Int8):
        self.tirette = tirette.data

    def handle_timer(self, timer: Int8):
        self.timer = timer.data

    def handle_odometry(self, odometry: Point):
        self.odometry = odometry

    def handle_ihm_data(self, msg: String):
        # Traite les données envoyées par les écrans (ex: zone de départ)
        self.ihm_data = msg.data

    def handle_detected_robot(self, msg: Polygon):
        # Traite les données de détection du robot adverse
        self.detected_robot = msg


# ── Application principale ────────────────────────────────────────────────
class IHMApp:

    def __init__(self, root, ros_data=None):
        self.root      = root
        self.ros_data  = ros_data
        self.couleur   = None   # "Bleu" | "Jaune"
        self.type_match = None  # "Libre" | "Strategie"
        self.strategie  = None  # "A" | "B" | "C" | "D"
        self.zone_data  = None  # dernier zone_data envoyé

        # msg = Int8()
        # msg.data = 1
        # self.ros_data.get_logger().info(f"Envoi de la demande de publication de la caméra")
        # self.ros_data.get_logger().info(f"Message envoyé : {msg.data}")
        # self.ros_data.request_cam_publisher.publish(msg)
        # sleep(10)

        self.root.title("CDR2026 - Interface Robot")
        self.root.geometry("1280x720")
        self.root.configure(bg=FOND)

        self._history = []
        self._current = None

        self._build_statusbar()

        self.container = tk.Frame(self.root, bg=FOND)
        self.container.pack(fill=tk.BOTH, expand=True)
        self.container.grid_rowconfigure(0, weight=1)
        self.container.grid_columnconfigure(0, weight=1)

        self.screens = {}
        for Cls in (MenuPrincipal, ChoixCouleur, ChoixZones, ChoixTypeMatch,
                    ChoixStrategies, InitPosition, ExecutionMatch,
                    OptionsLidar, DataDebug):
            frame = Cls(self.container, self)
            frame.grid(row=0, column=0, sticky="nsew")
            self.screens[Cls.__name__] = frame

        if self.ros_data:
            self._ros_tick()

        self.show("MenuPrincipal", push=False)


    # ── Barre de statut ───────────────────────────────────────────────────
    def _build_statusbar(self):
        bar = tk.Frame(self.root, bg=NOIR, height=28)
        bar.pack(fill=tk.X, side=tk.TOP)
        bar.pack_propagate(False)

        tk.Label(bar, text="CDR 2026", bg=NOIR, fg="white",
                 font=("Arial", 10, "bold")).pack(side=tk.LEFT, padx=12)

        self._team_var = tk.StringVar(value="Équipe: --")
        tk.Label(bar, textvariable=self._team_var, bg=NOIR, fg="#FDD835",
                 font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=8)

        self._zone_var = tk.StringVar(value="Zones: --")
        tk.Label(bar, textvariable=self._zone_var, bg=NOIR, fg="#80CBC4",
                 font=("Arial", 9)).pack(side=tk.LEFT, padx=8)

        self._status_vars = {}
        for key in ("Tirette", "Timer", "Pos"):
            var = tk.StringVar(value=f"{key}: --")
            tk.Label(bar, textvariable=var, bg=NOIR, fg="#9E9E9E",
                     font=F_STATUS).pack(side=tk.RIGHT, padx=8)
            self._status_vars[key] = var

    # ── Navigation ────────────────────────────────────────────────────────
    def show(self, name, push=True):
        if push and self._current:
            self._history.append(self._current)
        self._current = name
        self.screens[name].tkraise()
        self.screens[name].on_show()

    def back(self):
        if self._history:
            self.show(self._history.pop(), push=False)

    def set_couleur(self, couleur: str):
        self.couleur = couleur
        self._team_var.set(f"Équipe: {couleur}")

    def set_zone_data(self, data: str):
        self.zone_data = data
        self._zone_var.set(f"Zones: {data}")

    # ── Tick ROS2 (100 ms) ────────────────────────────────────────────────
    def _ros_tick(self):
        #self.ros_data.get_logger().info(f"{self.ros_data.odometry.x}")
        self._status_vars["Tirette"].set(f"Tirette: {self.ros_data.tirette}")
        self._status_vars["Timer"].set(f"Timer: {self.ros_data.timer}s")
        self._status_vars["Pos"].set(f"X:{self.ros_data.odometry.x:.0f} Y:{self.ros_data.odometry.y:.0f} A:{self.ros_data.odometry.z:.0f}°")

        if self._current == "ExecutionMatch":
            self.screens["ExecutionMatch"].refresh()
        elif self._current == "InitPosition":
            self.screens["InitPosition"].check_tirette()

        self.root.after(100, self._ros_tick)
    
    def quitter(self):
        if self.ros_data:
            msg = Int8()
            msg.data = 99
            self.ros_data.tirette_publisher.publish(msg)
            self.ros_data.get_logger().info("Arrêt de l'IHM")
            sleep(0.2)
        self.root.destroy()
        subprocess.run(['pkill', '-f', 'cdr2026_ws'], timeout=3)

# ── Écran de base ─────────────────────────────────────────────────────────
class BaseEcran(tk.Frame):
    
    def __init__(self, parent, app, titre, bg=FOND):
        super().__init__(parent, bg=bg)
        self.app  = app
        self._bg  = bg

        header = tk.Frame(self, bg=bg)
        header.pack(fill=tk.X, padx=20, pady=(12, 4))
        tk.Label(header, text=titre, font=F_TITRE, bg=bg,
                 fg=NOIR, anchor="w").pack(side=tk.LEFT)

        tk.Frame(self, height=2, bg="#B0BEC5").pack(fill=tk.X, padx=20)

        self._footer = tk.Frame(self, bg=bg)
        self._footer.pack(side=tk.BOTTOM, fill=tk.X, padx=20, pady=(0, 10))

        self.body = tk.Frame(self, bg=bg)
        self.body.pack(fill=tk.BOTH, expand=True, padx=20, pady=10)

        self._retour_btn = tk.Button(
            self._footer, text="← Retour", font=F_BTN_SM,
            bg=GRIS, fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
            padx=12, pady=6, command=app.back)
        self._retour_btn.pack(side=tk.LEFT)

        self._extra_footer()

    def _extra_footer(self):
        pass

    def on_show(self):
        pass


# ═══════════════════════════════════════════════════════════════════════════
# 1 – Menu Principal
# ═══════════════════════════════════════════════════════════════════════════
class MenuPrincipal(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Menu Principal")

        wrap = tk.Frame(self.body, bg=FOND)
        wrap.pack(expand=True)

        items = [
            ("Match",                         VERT,         lambda: app.show("ChoixZones")),
            ("Option Lidar",                  VERT,         lambda: app.show("OptionsLidar")),
            ("Initialiser position initiale", VERT,         lambda: app.show("InitPosition")),
            ("Data",                          VERT,         lambda: app.show("DataDebug")),
            ("Quitter",                       ROUGE,        app.quitter),
        ]
        for text, color, cmd in items:
            tk.Button(wrap, text=text, bg=color, fg=BTN_FG,
                      font=F_BTN, relief=tk.FLAT, cursor="hand2",
                      width=34, height=2, command=cmd).pack(pady=5)

    def on_show(self):
        self._retour_btn.pack_forget()


# ═══════════════════════════════════════════════════════════════════════════
# 2 – Choix de la couleur d'équipe
# ═══════════════════════════════════════════════════════════════════════════
class ChoixCouleur(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Choix de l'équipe")

        f = self.body
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        f.rowconfigure(0, weight=1)

        tk.Button(f, text="Bleu", bg=BLEU, fg=BTN_FG, font=F_XL,
                  relief=tk.FLAT, cursor="hand2",
                  command=lambda: self._choisir("Bleu")
                  ).grid(row=0, column=0, sticky="nsew", padx=10, pady=10)

        tk.Button(f, text="Jaune", bg="#F9A825", fg=NOIR, font=F_XL,
                  relief=tk.FLAT, cursor="hand2",
                  command=lambda: self._choisir("Jaune")
                  ).grid(row=0, column=1, sticky="nsew", padx=10, pady=10)

    def _choisir(self, couleur: str):
        self.app.set_couleur(couleur)
        # Envoie la couleur du robot : 1 = Bleu, 2 = Jaune
        color_id = 1 if self.app.couleur == "Bleu" else 2
        msg = Int8()
        msg.data = color_id
        self.app.ros_data.color_publisher.publish(msg)
        self.app.show("ChoixTypeMatch")


# ═══════════════════════════════════════════════════════════════════════════
# 3 – Configuration des zones kapla
# ═══════════════════════════════════════════════════════════════════════════
class ChoixZones(BaseEcran):
    """Table avec zones ramassage interactives pour config kapla."""

    _KAPLA_COLOR = {1: BLEU_KAPLA, 2: JAUNE_KAPLA, 3: "#9E9E9E"}
    _NUM_CONFIGS = len(ZONE_POSSIBLE) - 1

    # _ZONES_RAMASSAGE = [
    #     ("zone_ramassage_8", 100/4, (2000-1300)/4, 250/4, (2000-1100)/4, "black"),
    #     ("zone_ramassage_7", 100/4, (2000-500)/4, 250/4, (2000-300)/4, "black"),
    #     ("zone_ramassage_6", 1000/4, (2000-250)/4, 1200/4, (2000-100)/4, "black"),
    #     ("zone_ramassage_5", 1050/4, (2000-870)/4, 1250/4, (2000-725)/4, "black"),
    #     ("zone_ramassage_1", 2750/4, (2000-1300)/4, 2900/4, (2000-1100)/4, "black"),
    #     ("zone_ramassage_2", 2750/4, (2000-500)/4, 2900/4, (2000-300)/4, "black"),
    #     ("zone_ramassage_3", 1800/4, (2000-250)/4, 2000/4, (2000-100)/4, "black"),
    #     ("zone_ramassage_4", 1750/4, (2000-870)/4, 1950/4, (2000-725)/4, "black"),
    # ]

    _ZONES_RAMASSAGE = [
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

    def __init__(self, parent, app):
        super().__init__(parent, app, "Configuration des zones kapla")
        self._configs = [-1 for _ in range(len(self._ZONES_RAMASSAGE))]
        self._ramassage_colors_by_zone = {}
        self._ramassage_preview_by_zone = {}
        self._ramassage_rects_by_name = {}
        self._ramassage_last_logged = {}
        self._active_menu_items = []
        self._active_menu_capla_items = []
        self._active_menu_zone = None

        self._image = Image.open(
            os.path.join(os.path.dirname(__file__), "img", "table.png"))
        self._image_size = self._image.size
        self._photo = None
        self._image_id = None
        self._scale = 5.0

        self._canvas = tk.Canvas(self.body, bg=FOND, highlightthickness=0)
        self._canvas.pack(expand=True)

        self._legend = tk.Frame(self.body, bg=FOND)
        self._legend.pack(pady=(6, 0))
        tk.Label(self._legend, text="■", fg=BLEU_KAPLA, bg=FOND,
                 font=("Arial", 14)).pack(side=tk.LEFT, padx=(10, 2))
        tk.Label(self._legend, text="Bleu (couleur 1)", bg=FOND,
                 font=F_BTN_SM).pack(side=tk.LEFT, padx=(0, 20))
        tk.Label(self._legend, text="■", fg=JAUNE_KAPLA, bg=FOND,
                 font=("Arial", 14)).pack(side=tk.LEFT, padx=(0, 2))
        tk.Label(self._legend, text="Jaune (couleur 2)", bg=FOND,
                 font=F_BTN_SM).pack(side=tk.LEFT)
        tk.Label(self._legend, text="  ← clic sur une zone ramassage pour choisir les kaplas",
                 bg=FOND, fg=GRIS, font=("Arial", 9)).pack(side=tk.LEFT, padx=20)

        self._render_table()

    def _zone_orientation(self, zone_nom: str) -> str:
        # Les 4 zones centrales sont affichees en horizontal.
        if zone_nom.endswith("_3") or zone_nom.endswith("_4"):
            return "horizontal"
        if zone_nom.endswith("_7") or zone_nom.endswith("_8"):
            return "horizontal"
        return "vertical"

    def _capla_geometry(self, x1, y1, x2, y2, orientation="vertical"):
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

    def _scale_coords(self, x1, y1, x2, y2):
        return (
            x1 * self._scale,
            y1 * self._scale,
            x2 * self._scale,
            y2 * self._scale,
        )

    def _default_kapla_color(self) -> str:
        # Default to the selected team color when available.
        return JAUNE_KAPLA if self.app.couleur == "Jaune" else BLEU_KAPLA

    def _toggle_kapla_color(self, color: str) -> str:
        return BLEU_KAPLA if color == JAUNE_KAPLA else JAUNE_KAPLA

    def _zonepossible_id_from_colors(self, colors) -> str:
        color_ids = []
        for color in colors:
            if color == BLEU_KAPLA:
                color_ids.append(1)
            elif color == JAUNE_KAPLA:
                color_ids.append(2)
            else:
                color_ids.append(3)

        for config_id, values in ZONE_POSSIBLE.items():
            if values == color_ids:
                return config_id
        return "-1"

    def _clear_active_menu(self):
        for item_id in self._active_menu_items:
            self._canvas.delete(item_id)
        for item_id in self._active_menu_capla_items:
            self._canvas.delete(item_id)
        self._active_menu_items = []
        self._active_menu_capla_items = []
        self._active_menu_zone = None

    def _update_configs_from_ramassage(self):
        for idx, (zone_name, *_rest) in enumerate(self._ZONES_RAMASSAGE):
            colors = self._ramassage_colors_by_zone.get(zone_name)
            if not colors:
                continue
            config_id = self._zonepossible_id_from_colors(colors)
            self._configs[idx] = config_id

            if config_id != "-1" and self.app.ros_data:
                zone_id = zone_name.split("_")[-1]
                last_logged = self._ramassage_last_logged.get(zone_name)
                if last_logged != config_id:
                    self._ramassage_last_logged[zone_name] = config_id
                    self.app.ros_data.get_logger().info(
                        f"Zone ramassage {zone_id} remplie, ZONE_POSSIBLE={config_id}"
                    )

    def _draw_ramassage_preview(self, zone_name: str):
        if zone_name not in self._ramassage_colors_by_zone:
            return
        if zone_name not in self._ramassage_rects_by_name:
            return

        if zone_name in self._ramassage_preview_by_zone:
            for item_id in self._ramassage_preview_by_zone[zone_name]:
                self._canvas.delete(item_id)

        _, x1, y1, x2, y2, _ = next(
            z for z in self._ZONES_RAMASSAGE if z[0] == zone_name
        )
        sx1, sy1, sx2, sy2 = self._scale_coords(x1, y1, x2, y2)
        orientation = self._zone_orientation(zone_name)
        colors = self._ramassage_colors_by_zone[zone_name]

        item_ids = []
        for idx, (rx1, ry1, rx2, ry2) in enumerate(
            self._capla_geometry(sx1, sy1, sx2, sy2, orientation=orientation)
        ):
            item_ids.append(
                self._canvas.create_rectangle(
                    rx1,
                    ry1,
                    rx2,
                    ry2,
                    fill=colors[idx],
                    outline=colors[idx]
                )
            )

        self._ramassage_preview_by_zone[zone_name] = item_ids

    def _on_ramassage_capla_click(self, zone_name: str, capla_index: int):
        colors = self._ramassage_colors_by_zone[zone_name]
        original = list(colors)
        colors[capla_index] = self._toggle_kapla_color(colors[capla_index])

        if self._zonepossible_id_from_colors(colors) == "-1":
            swap_done = False
            for offset in range(1, CAPLA_COUNT):
                idx = (capla_index + offset) % CAPLA_COUNT
                candidate = list(colors)
                candidate[idx] = self._toggle_kapla_color(candidate[idx])
                if self._zonepossible_id_from_colors(candidate) != "-1":
                    colors[:] = candidate
                    swap_done = True
                    break

            if not swap_done:
                colors[:] = original

        for idx, item_id in enumerate(self._active_menu_capla_items):
            self._canvas.itemconfig(item_id, fill=colors[idx], outline=colors[idx])

        self._draw_ramassage_preview(zone_name)
        self._update_configs_from_ramassage()

    def _show_ramassage_menu(self, zone_name: str):
        self._clear_active_menu()

        if zone_name not in self._ramassage_colors_by_zone:
            self._ramassage_colors_by_zone[zone_name] = [
                self._default_kapla_color() for _ in range(CAPLA_COUNT)
            ]

        self._update_configs_from_ramassage()

        if self.app.ros_data:
            zone_id = zone_name.split("_")[-1]
            config_id = self._zonepossible_id_from_colors(
                self._ramassage_colors_by_zone[zone_name]
            )
            self.app.ros_data.get_logger().info(
                f"Zone ramassage {zone_id} selectionnee, ZONE_POSSIBLE={config_id}"
            )

        self._draw_ramassage_preview(zone_name)

        canvas_width = self._canvas.winfo_width() or int(self._canvas["width"])
        canvas_height = self._canvas.winfo_height() or int(self._canvas["height"])

        panel_w = min(max(canvas_width * 0.62, 360), canvas_width - 40)
        panel_h = min(max(canvas_height * 0.42, 180), canvas_height - 40)

        panel_x1 = (canvas_width - panel_w) / 2
        panel_y1 = (canvas_height - panel_h) / 2
        panel_x2 = panel_x1 + panel_w
        panel_y2 = panel_y1 + panel_h

        overlay_id = self._canvas.create_rectangle(
            0,
            0,
            canvas_width,
            canvas_height,
            fill="black",
            outline="",
            stipple="gray25"
        )
        panel_id = self._canvas.create_rectangle(
            panel_x1,
            panel_y1,
            panel_x2,
            panel_y2,
            fill="#f0f0f0",
            outline="#202020",
            width=2
        )
        title_id = self._canvas.create_text(
            (panel_x1 + panel_x2) / 2,
            panel_y1 + 24,
            text=f"{zone_name} - selection des kapla",
            fill="#202020"
        )

        self._active_menu_items = [overlay_id, panel_id, title_id]
        self._active_menu_zone = zone_name

        self._canvas.tag_bind(overlay_id, "<Button-1>", lambda e: self._clear_active_menu())
        self._canvas.tag_bind(panel_id, "<Button-1>", lambda e: self._clear_active_menu())
        self._canvas.tag_bind(title_id, "<Button-1>", lambda e: self._clear_active_menu())

        colors = self._ramassage_colors_by_zone[zone_name]
        orientation = self._zone_orientation(zone_name)
        capla_rect_x1 = panel_x1 + 20
        capla_rect_y1 = panel_y1 + 45
        capla_rect_x2 = panel_x2 - 20
        capla_rect_y2 = panel_y2 - 20

        for idx, (rx1, ry1, rx2, ry2) in enumerate(
            self._capla_geometry(
                capla_rect_x1,
                capla_rect_y1,
                capla_rect_x2,
                capla_rect_y2,
                orientation=orientation
            )
        ):
            capla_id = self._canvas.create_rectangle(
                rx1,
                ry1,
                rx2,
                ry2,
                fill=colors[idx],
                outline=colors[idx]
            )
            self._canvas.tag_bind(
                capla_id,
                "<Button-1>",
                lambda e, z=zone_name, i=idx: self._on_ramassage_capla_click(z, i)
            )
            self._active_menu_capla_items.append(capla_id)

    def _render_table(self):
        # L image sert de reference de taille pour les coordonnees.
        self.body.update_idletasks()
        available_w = self.body.winfo_width() or self.app.root.winfo_width()
        available_h = self.body.winfo_height() or self.app.root.winfo_height()
        legend_h = self._legend.winfo_height() or 0

        target_w = int(max(200, available_w * 0.9))
        target_h = int(max(200, (available_h - legend_h) * 0.9))

        img_w, img_h = self._image_size
        self._scale = min(target_w / img_w, target_h / img_h)
        scaled_w = int(img_w * self._scale)
        scaled_h = int(img_h * self._scale)

        resized = self._image.resize((scaled_w, scaled_h), Image.LANCZOS)
        self._canvas.configure(width=scaled_w, height=scaled_h)
        self._photo = ImageTk.PhotoImage(resized)

        if self._image_id is None:
            self._image_id = self._canvas.create_image(0, 0, anchor="nw", image=self._photo)
        else:
            self._canvas.itemconfig(self._image_id, image=self._photo)
        self._canvas.tag_lower(self._image_id)

        if not self._ramassage_rects_by_name:
            for name, x1, y1, x2, y2, color in self._ZONES_RAMASSAGE:
                sx1, sy1, sx2, sy2 = self._scale_coords(x1, y1, x2, y2)
                rect = self._canvas.create_rectangle(
                    sx1, sy1, sx2, sy2,
                    fill=color,
                    outline=color,
                    stipple="gray25"
                )
                self._ramassage_rects_by_name[name] = rect
                self._canvas.tag_bind(
                    rect, "<Button-1>", lambda e, n=name: self._show_ramassage_menu(n)
                )
        else:
            for name, x1, y1, x2, y2, _ in self._ZONES_RAMASSAGE:
                sx1, sy1, sx2, sy2 = self._scale_coords(x1, y1, x2, y2)
                self._canvas.coords(self._ramassage_rects_by_name[name], sx1, sy1, sx2, sy2)

        for zone_name in self._ramassage_colors_by_zone:
            self._draw_ramassage_preview(zone_name)

    def on_show(self):
        # Redessine sur l image existante pour eviter les tailles fausses.
        self.app.root.update_idletasks()
        self._render_table()

    def _extra_footer(self):
        self._send_btn = tk.Button(
            self._footer, text="✓ Confirmer & Envoyer", font=("Arial", 16, "bold"),
            bg="#00838F", fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
            padx=24, pady=10, command=self._confirmer)
        self._send_btn.pack(side=tk.RIGHT)

    def _confirmer(self):
        self._update_configs_from_ramassage()
        data = ":".join(str(c) for c in self._configs)
        if self.app.ros_data:
            msg = String()
            msg.data = data
            self.app.ros_data.zone_data_publisher.publish(msg)
        self.app.set_zone_data(data)
        
        # Feedback visuel
        self._send_btn.configure(bg=VERT, text="✓ Envoyé !")
        self.app.root.after(1200, lambda: self._send_btn.configure(
            bg="#00838F", text="✓ Confirmer & Envoyer"))
        self.app.show("ChoixCouleur")


# ═══════════════════════════════════════════════════════════════════════════
# 4 – Choix du type de match
# ═══════════════════════════════════════════════════════════════════════════
class ChoixTypeMatch(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Type de match")

        f = self.body
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        f.rowconfigure(0, weight=1)

        tk.Button(f, text="Match\nLibre", bg=VERT, fg=BTN_FG, font=F_XL,
                  relief=tk.FLAT, cursor="hand2",
                  command=lambda: self._choisir("Libre")
                  ).grid(row=0, column=0, sticky="nsew", padx=10, pady=10)

        tk.Button(f, text="Match\nStratégie", bg=VERT, fg=BTN_FG, font=F_XL,
                  relief=tk.FLAT, cursor="hand2",
                  command=lambda: self._choisir("Strategie")
                  ).grid(row=0, column=1, sticky="nsew", padx=10, pady=10)

    def _choisir(self, type_match: str):
        self.app.type_match = type_match
        if type_match == "Strategie":
            self.app.show("ChoixStrategies")
        else:
            self.app.show("InitPosition")


# ═══════════════════════════════════════════════════════════════════════════
# 5 – Choix de la stratégie
# ═══════════════════════════════════════════════════════════════════════════
class ChoixStrategies(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Choix de la stratégie")

        self._selected = None

        f = self.body
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        f.rowconfigure(0, weight=1)
        f.rowconfigure(1, weight=1)
        f.rowconfigure(2, weight=1)
        f.rowconfigure(2, weight=1)
        f.rowconfigure(2, weight=1)
        f.rowconfigure(3, weight=1)

        layout = [("1", 0, 0, 1), ("2", 0, 1, 2), ("3", 1, 0, 3), ("4", 1, 1, 4), ("5", 2, 0, 5), ("6", 2, 1, 6)]
        self._btns = {}
        for name, row, col, strategie_id in layout:
            btn = tk.Button(f, text=f"Stratégie {name}",
                            bg=VERT, fg=BTN_FG, font=F_BTN,
                            relief=tk.FLAT, cursor="hand2",
                            command=lambda n=strategie_id: self._select(n))
            btn.grid(row=row, column=col, sticky="nsew", padx=8, pady=8)
            self._btns[strategie_id] = btn

        self._valider_btn = tk.Button(
            f, text="Valider", bg=GRIS, fg=BTN_FG, font=F_BTN,
            relief=tk.FLAT, state=tk.DISABLED, command=self._valider)
        self._valider_btn.grid(row=3, column=0, columnspan=2,
                               sticky="nsew", padx=8, pady=8)

    def _select(self, strategie_id: int):
        self._selected = strategie_id
        for n, btn in self._btns.items():
            btn.configure(bg=VERT_F if n == strategie_id else VERT,
                          relief=tk.SUNKEN if n == strategie_id else tk.FLAT)
        self._valider_btn.configure(bg=VERT, state=tk.NORMAL)

    def _valider(self):
        self.app.strategie = self._selected
        msg = String()
        msg.data = str(self.app.strategie)
        self.app.ros_data.ihm_publisher.publish(msg)
        self.app.show("InitPosition")

    def on_show(self):
        self._selected = None
        for btn in self._btns.values():
            btn.configure(bg=VERT, relief=tk.FLAT)
        self._valider_btn.configure(bg=GRIS, state=tk.DISABLED)


# ═══════════════════════════════════════════════════════════════════════════
# 6 – Initialisation de la position + attente tirette
# ═══════════════════════════════════════════════════════════════════════════
class InitPosition(BaseEcran):
    _SAISIE  = "saisie"
    _ATTENTE = "attente"

    def __init__(self, parent, app):
        super().__init__(parent, app, "Position initiale")
        self._etat = self._SAISIE

        f = self.body
        f.columnconfigure(0, weight=1, minsize=260)
        f.columnconfigure(1, weight=2)
        f.rowconfigure(0, weight=1)

        # ── Panneau gauche ───────────────────────────────────────────────
        left = tk.Frame(f, bg=FOND, relief=tk.RIDGE, bd=1)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 12), pady=4)

        tk.Label(left, text="Paramètres de départ",
                 font=("Arial", 11, "bold"), bg=FOND).pack(pady=(10, 4))
        tk.Frame(left, height=1, bg="#B0BEC5").pack(fill=tk.X, padx=8)

        self._vars = {}
        for label, key, increments in (
                ("X initial (mm)",    "x",     [1, 10, 100, 250]),
                ("Y initial (mm)",    "y",     [1, 10, 100, 250]),
                ("Angle initial (°)", "angle", [1, 15, 30, 45])):
            row_f = tk.Frame(left, bg=FOND)
            row_f.pack(fill=tk.X, padx=12, pady=4)
            tk.Label(row_f, text=label, font=F_BTN_SM,
                     bg=FOND, anchor="w").pack(fill=tk.X)
            var = tk.StringVar(value="0")
            self._vars[key] = var
            tk.Label(row_f, textvariable=var, font=("Arial", 14, "bold"),
                     bg="white", fg=NOIR, relief=tk.SUNKEN, bd=1,
                     anchor="center").pack(fill=tk.X, ipady=4, pady=2)
            neg_row = tk.Frame(row_f, bg=FOND)
            neg_row.pack(fill=tk.X)
            for inc in reversed(increments):
                tk.Button(neg_row, text=f"-{inc}", bg="#455A64", fg=BTN_FG,
                          font=("Arial", 10, "bold"), relief=tk.FLAT,
                          cursor="hand2",
                          command=lambda k=key, d=-inc: self._step(k, d)
                          ).pack(side=tk.LEFT, expand=True, fill=tk.X,
                                 padx=1, pady=1, ipady=5)
            pos_row = tk.Frame(row_f, bg=FOND)
            pos_row.pack(fill=tk.X)
            for inc in increments:
                tk.Button(pos_row, text=f"+{inc}", bg=BLEU, fg=BTN_FG,
                          font=("Arial", 10, "bold"), relief=tk.FLAT,
                          cursor="hand2",
                          command=lambda k=key, d=inc: self._step(k, d)
                          ).pack(side=tk.LEFT, expand=True, fill=tk.X,
                                 padx=1, pady=1, ipady=5)

        tk.Frame(left, height=1, bg="#B0BEC5").pack(fill=tk.X, padx=8, pady=6)

        self._info_var = tk.StringVar(value="")
        tk.Label(left, textvariable=self._info_var, font=F_BTN_SM,
                 bg=FOND, fg="#546E7A", wraplength=190,
                 justify="left").pack(padx=12, pady=4, anchor="w")

        # ── Panneau droit ────────────────────────────────────────────────
        self._right_frame = tk.Frame(f, bg=FOND)
        self._right_frame.grid(row=0, column=1, sticky="nsew", pady=4)
        self._right_frame.rowconfigure(0, weight=1)
        self._right_frame.columnconfigure(0, weight=1)

        self._msg_label = tk.Label(
            self._right_frame,
            text="Tirez la corde\nde départ",
            font=("Arial", 20, "bold"),
            bg=FOND, fg=NOIR, justify="center")
        self._msg_label.grid(row=0, column=0)

    def _step(self, key: str, delta: int):
        try:
            current = int(self._vars[key].get())
        except ValueError:
            current = 0
        current += delta
        if key == "angle":
            if current < -180 or current > 180:
                current = current % 360
                if current > 180:
                    current -= 360
        elif key == "x":
            if current < 0 or current > 2000:
                current = current % 2000
        elif key == "y":
            if current < 0 or current > 3000:
                current = current % 3000
        self._vars[key].set(str(current))

    def _extra_footer(self):
        self._lancer_btn = tk.Button(
            self._footer, text="Lancer", font=F_BTN,
            bg=VERT, fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
            padx=20, pady=6, command=self._lancer)
        self._lancer_btn.pack(side=tk.RIGHT)

        # Bouton temporaire de simulation – masqué jusqu'au clic sur Lancer
        self._sim_btn = tk.Button(
            self._footer, text="⚡ Sim. Tirette", font=F_BTN_SM,
            bg="#6A1B9A", fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
            padx=10, pady=6, command=self._sim_tirette)
        # pack appelé dans _lancer

    def on_show(self):
        self._etat = self._SAISIE
        self._set_bg(FOND, NOIR)
        self._msg_label.configure(text="Tirez la corde\nde départ")
        self._lancer_btn.configure(state=tk.NORMAL, bg=VERT)
        self._sim_btn.pack_forget()

        c = self.app.couleur    or "--"
        t = self.app.type_match or "--"
        z = self.app.zone_data  or "non configuré"
        s = (f"\nStratégie : {self.app.strategie}"
             if self.app.strategie and t == "Strategie" else "")
        self._info_var.set(f"Équipe : {c}\nMatch : {t}{s}\nZones : {z}")

        if self.app.ros_data:
            self.app.ros_data.match_started = False

    def _set_bg(self, bg: str, fg: str):
        self._right_frame.configure(bg=bg)
        self._msg_label.configure(bg=bg, fg=fg)

    def _lancer(self):
        self._etat = self._ATTENTE
        self._set_bg(ORANGE, "white")
        self._msg_label.configure(text="En attente de la\ntirette de départ…")
        self._lancer_btn.configure(state=tk.DISABLED, bg=GRIS)
        self._sim_btn.pack(side=tk.RIGHT, padx=(0, 8))
        if self.app.ros_data:
            msg = Int8()
            msg.data = 0
            self.app.ros_data.tirette_publisher.publish(msg)
            msg = Point()
            msg.x = float(self._vars["x"].get() or 0)
            msg.y = float(self._vars["y"].get() or 0)
            msg.z = float(self._vars["angle"].get() or 0)
            self.app.ros_data.update_position_publisher.publish(msg)

    def _sim_tirette(self):
        if self.app.ros_data:
            msg = Int8()
            msg.data = 1
            self.app.ros_data.tirette_publisher.publish(msg)
            self.app.show("ExecutionMatch")

    def check_tirette(self):
        if self._etat != self._ATTENTE:
            return
        if self.app.ros_data and self.app.ros_data.tirette == 1:
            self.app.show("ExecutionMatch")


# ═══════════════════════════════════════════════════════════════════════════
# 7 – Exécution du match
# ═══════════════════════════════════════════════════════════════════════════
class ExecutionMatch(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Match en cours")

        f = self.body
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=2)
        f.rowconfigure(0, weight=1)
        f.rowconfigure(1, weight=2)
        f.rowconfigure(2, weight=1)

        self._urgence_btn = tk.Button(
            f, text="● ARRÊT\nD'URGENCE",
            bg=ROUGE, fg=BTN_FG, font=("Arial", 12, "bold"),
            relief=tk.RAISED, cursor="hand2", bd=3,
            command=self._arret_urgence)
        self._urgence_btn.grid(row=0, column=0, sticky="nsew", padx=8, pady=6)

        tk.Button(f, text="Afficher déplacement\ndu robot",
                  bg="#5C6BC0", fg=BTN_FG, font=F_BTN,
                  relief=tk.FLAT, cursor="hand2",
                  command=self._afficher_deplacement
                  ).grid(row=0, column=1, sticky="nsew", padx=8, pady=6)

        self._pause_btn = tk.Button(
            f, text="Autorisation\nla pause",
            bg=VERT, fg=BTN_FG, font=("Arial", 18, "bold"),
            relief=tk.FLAT, cursor="hand2",
            command=self._toggle_pause)
        self._pause_btn.grid(row=1, column=0, columnspan=2,
                             sticky="nsew", padx=8, pady=6)

        self._timer_lbl = tk.Label(
            f, text="Timer : --", bg=FOND, fg=NOIR,
            font=("Arial", 14, "bold"), relief=tk.SUNKEN, bd=1)
        self._timer_lbl.grid(row=2, column=0, sticky="nsew", padx=8, pady=6)

        self._odom_lbl = tk.Label(
            f, text="X: --   Y: --   θ: --",
            bg=FOND, fg=NOIR, font=F_BTN_SM,
            relief=tk.SUNKEN, bd=1)
        self._odom_lbl.grid(row=2, column=1, sticky="nsew", padx=8, pady=6)

        self._pause_actif = False

    def _extra_footer(self):
        tk.Button(self._footer, text="Quitter", font=F_BTN_SM,
                  bg=ROUGE, fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
                  padx=14, pady=6, command=self.app.quitter
                  ).pack(side=tk.RIGHT)

    def on_show(self):
        self._pause_actif = False
        self._pause_btn.configure(bg=VERT, text="Autorisation\nla pause")
        self._retour_btn.pack_forget()
        if self.app.ros_data:
            self.app.ros_data.match_started = True

    def _arret_urgence(self):
        if self.app.ros_data:
            # self.app.ros_data.ihm_publisher.publish("STOP")
            # TODO : publier un message d'arrêt d'urgence via topic dédié
            pass

    def _toggle_pause(self):
        self._pause_actif = not self._pause_actif
        if self._pause_actif:
            self._pause_btn.configure(bg=ROUGE, text="Reprendre\nle match")
        else:
            self._pause_btn.configure(bg=VERT, text="Autorisation\nla pause")

    def _afficher_deplacement(self):
        if hasattr(self, '_table_win') and self._table_win.winfo_exists():
            self._table_win.lift()
            return
        self._table_win = TableTerrain(self.app.root, self.app.ros_data, self.app)

    def refresh(self):
        if not self.app.ros_data:
            return
        t    = self.app.ros_data.timer
        odom = self.app.ros_data.odometry
        self._timer_lbl.configure(text=f"Timer : {t} s")
        self._odom_lbl.configure(
            text=f"X: {odom.x:.0f}  Y: {odom.y:.0f}  θ: {odom.z:.1f}°")


# ═══════════════════════════════════════════════════════════════════════════
# 8 – Options Lidar
# ═══════════════════════════════════════════════════════════════════════════
class OptionsLidar(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Options Lidar")

        f = self.body
        tk.Label(f, text="Distance de détection (mm)",
                 font=F_LABEL, bg=FOND, anchor="w"
                 ).pack(fill=tk.X, pady=(12, 2))
        self._dist_scale = tk.Scale(
            f, from_=0, to=3000, orient=tk.HORIZONTAL,
            length=520, bg=FOND, font=F_BTN_SM,
            troughcolor="#CFD8DC", highlightthickness=0)
        self._dist_scale.pack(fill=tk.X, padx=10)

        tk.Frame(f, height=1, bg="#B0BEC5").pack(fill=tk.X, padx=10, pady=14)

        tk.Label(f, text="Angle de couverture (°)",
                 font=F_LABEL, bg=FOND, anchor="w"
                 ).pack(fill=tk.X, pady=(0, 2))
        self._angle_scale = tk.Scale(
            f, from_=0, to=360, orient=tk.HORIZONTAL,
            length=520, bg=FOND, font=F_BTN_SM,
            troughcolor="#CFD8DC", highlightthickness=0)
        self._angle_scale.pack(fill=tk.X, padx=10)

    def _extra_footer(self):
        tk.Button(self._footer, text="Enregistrer", font=F_BTN_SM,
                  bg=VERT, fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
                  padx=14, pady=6, command=self._enregistrer
                  ).pack(side=tk.RIGHT)

    def _enregistrer(self):
        # TODO : publier paramètres lidar via topic dédié
        self.app.back()


# ═══════════════════════════════════════════════════════════════════════════
# 9 – Data / Debug
# ═══════════════════════════════════════════════════════════════════════════
class DataDebug(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Data / Debug")

        f = self.body
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)
        f.rowconfigure(0, weight=1)
        f.rowconfigure(1, weight=1)

        entries = [
            ("Dynamixel deploy", "#1565C0", 0, 0, self._dynamixel_deploy),
            ("Dynamixel repli",  "#1565C0", 0, 1, self._dynamixel_repli),
            ("Moteur 1 data",    "#1565C0", 1, 0, self._moteur),
            ("Camera data",      "#1565C0", 1, 1, lambda: None),
            ("Esc",              GRIS,      2, 0, app.back),
        ]
        for text, color, row, col, cmd in entries:
            tk.Button(f, text=text, bg=color, fg=BTN_FG,
                      font=F_BTN, relief=tk.FLAT, cursor="hand2",
                      command=cmd
                      ).grid(row=row, column=col, sticky="nsew", padx=8, pady=8)

    def _extra_footer(self):
        tk.Button(self._footer, text="Quitter", font=F_BTN_SM,
                  bg=ROUGE, fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
                  padx=14, pady=6, command=self.app.quitter
                  ).pack(side=tk.RIGHT)

    def _dynamixel_deploy(self):
        cmd = Command("D14")
        msg = String()
        msg.data = cmd.encode()
        print(f"Publishing Dynamixel")
        self.app.ros_data.dynamixel_publisher.publish(msg)
        sleep(1)
        cmd = Command("D10")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)
        sleep(1)
        cmd = Command("D6")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)
        sleep(1)
        cmd = Command("D15")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)

    
    def _dynamixel_repli(self):
        cmd = Command("D13")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)
        sleep(1)
        cmd = Command("D9")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)
        sleep(1)
        cmd = Command("D5")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)
        sleep(1)
        cmd = Command("D1")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)


    def _moteur(self):    pass
    
    def _camera(self):
        self.app.ros_data.get_zone_publisher.publish(Int8(data=1))

# ═══════════════════════════════════════════════════════════════════════════
# Fenêtre carte du terrain (déplacement robot)
# ═══════════════════════════════════════════════════════════════════════════
class TableTerrain(tk.Toplevel):
    _FIELD_X = 2000
    _FIELD_Y = 3000
    _SCALE   = 0.18
    _PAD     = 16

    def __init__(self, parent, ros_data, app):
        super().__init__(parent)
        self.ros_data = ros_data
        self.app      = app
        self.title("Table de jeu")
        cw = int(self._FIELD_Y * self._SCALE)
        ch = int(self._FIELD_X * self._SCALE)
        self.geometry(f"{cw + 2*self._PAD}x{ch + 2*self._PAD + 28}")
        self.resizable(False, False)
        self.configure(bg=NOIR)

        self._canvas = tk.Canvas(
            self, width=cw, height=ch, bg="#F5F5F5",
            highlightthickness=2, highlightbackground="#546E7A")
        self._canvas.pack(padx=self._PAD, pady=(self._PAD, 4))

        self._pos_lbl = tk.Label(self, text="", bg=NOIR,
                                 fg="#80CBC4", font=("Arial", 9))
        self._pos_lbl.pack()

        self._draw_static()
        self._update()

    def _to_canvas(self, x_mm: float, y_mm: float):
        return y_mm * self._SCALE, (self._FIELD_X - x_mm) * self._SCALE

    def _draw_static(self):
        s  = self._SCALE
        FX = self._FIELD_X
        FY = self._FIELD_Y
        cw = FY * s
        ch = FX * s

        for y_g in range(0, FY + 1, 500):
            cx = y_g * s
            self._canvas.create_line(cx, 0, cx, ch, fill="#DDDDDD", width=1)
            self._canvas.create_text(cx + 2, ch - 2, text=str(y_g),
                fill="#AAAAAA", font=("Arial", 6), anchor="se")
        for x_g in range(0, FX + 1, 500):
            cy = (FX - x_g) * s
            self._canvas.create_line(0, cy, cw, cy, fill="#DDDDDD", width=1)
            if x_g > 0:
                self._canvas.create_text(2, cy - 2, text=str(x_g),
                    fill="#AAAAAA", font=("Arial", 6), anchor="sw")

        try:
            from predict_path.zones_config import FORBIDDEN_ZONES, RESTRICTED_ZONES
            for _, x1, y1, x2, y2 in RESTRICTED_ZONES:
                self._canvas.create_rectangle(
                    y1*s, (FX-x2)*s, y2*s, (FX-x1)*s,
                    fill="#FFE082", outline="#E65100", width=1)
            for _, x1, y1, x2, y2 in FORBIDDEN_ZONES:
                self._canvas.create_rectangle(
                    y1*s, (FX-x2)*s, y2*s, (FX-x1)*s,
                    fill="#EF9A9A", outline="#C62828", width=1)
        except ImportError:
            pass

        self._canvas.create_rectangle(0, 0, cw, ch, outline="#546E7A", width=2)

    def _update(self):
        if not self.winfo_exists():
            return
        self._canvas.delete("robot")
        odom        = self.ros_data.odometry
        x, y, theta = odom.x, odom.y, odom.z
        cx, cy      = self._to_canvas(x, y)
        r           = 8
        color       = "#F9A825" if self.app.couleur == "Jaune" else "#1565C0"

        self._canvas.create_oval(cx - r, cy - r, cx + r, cy + r,
            fill=color, outline="white", width=2, tags="robot")
        adx =  math.sin(theta) * 22
        ady = -math.cos(theta) * 22
        self._canvas.create_line(cx, cy, cx + adx, cy + ady,
            fill="white", width=2, arrow=tk.LAST, tags="robot")

        self._pos_lbl.configure(
            text=f"X: {x:.0f} mm   Y: {y:.0f} mm   θ: {math.degrees(theta):.1f}°")
        self.after(200, self._update)


# ═══════════════════════════════════════════════════════════════════════════
# Simulateur ROS2 (mode standalone uniquement)
# ═══════════════════════════════════════════════════════════════════════════
class Simulateur(tk.Toplevel):
    def __init__(self, parent, ros_data):
        super().__init__(parent)
        self.ros_data = ros_data
        self.title("Simulateur ROS2")
        self.geometry("300x320")
        self.resizable(False, False)
        self.configure(bg="#263238")
        self.protocol("WM_DELETE_WINDOW", parent.destroy)

        parent.update_idletasks()
        x = parent.winfo_x() + parent.winfo_width() + 10
        self.geometry(f"+{x}+{parent.winfo_y()}")

        self._build()
        self._auto_timer()

    def _lbl(self, text: str):
        return tk.Label(self, text=text, bg="#263238", fg="#B0BEC5",
                        font=("Arial", 9))

    def _build(self):
        tk.Label(self, text="Simulateur ROS2", bg="#263238", fg="white",
                 font=("Arial", 11, "bold")).pack(pady=(10, 6))
        tk.Frame(self, height=1, bg="#546E7A").pack(fill=tk.X, padx=12)

        # Tirette
        f1 = tk.Frame(self, bg="#263238")
        f1.pack(fill=tk.X, padx=16, pady=(10, 4))
        self._lbl("Tirette").pack(in_=f1, side=tk.LEFT)
        self._tir_var = tk.StringVar(value="État : -1")
        tk.Label(f1, textvariable=self._tir_var, bg="#263238",
                 fg="#80CBC4", font=("Arial", 9, "bold")).pack(side=tk.RIGHT)

        f1b = tk.Frame(self, bg="#263238")
        f1b.pack(fill=tk.X, padx=16, pady=(0, 8))
        tk.Button(f1b, text="Tirer (→ 1)", bg="#00695C", fg="white",
                  font=("Arial", 9), relief=tk.FLAT, cursor="hand2",
                  command=self._tirer).pack(side=tk.LEFT, padx=(0, 6))
        tk.Button(f1b, text="Remettre (→ -1)", bg="#546E7A", fg="white",
                  font=("Arial", 9), relief=tk.FLAT, cursor="hand2",
                  command=self._reset_tirette).pack(side=tk.LEFT)

        # Odométrie
        tk.Frame(self, height=1, bg="#546E7A").pack(fill=tk.X, padx=12)
        tk.Label(self, text="Odométrie (mm)", bg="#263238", fg="#B0BEC5",
                 font=("Arial", 9, "bold")).pack(pady=(8, 2))

        for axis, attr in (("X", "x"), ("Y", "y")):
            row = tk.Frame(self, bg="#263238")
            row.pack(fill=tk.X, padx=16, pady=2)
            tk.Label(row, text=f"{axis} :", width=4, bg="#263238",
                     fg="#B0BEC5", font=("Arial", 9), anchor="w").pack(side=tk.LEFT)
            tk.Scale(row, from_=-1500, to=1500, orient=tk.HORIZONTAL,
                     length=200, bg="#263238", fg="#80CBC4",
                     highlightthickness=0, troughcolor="#37474F",
                     font=("Arial", 8),
                     command=lambda v, a=attr: setattr(
                         self.ros_data.odometry, a, float(v))
                     ).pack(side=tk.LEFT)

        # Timer
        tk.Frame(self, height=1, bg="#546E7A").pack(fill=tk.X, padx=12, pady=(8, 0))
        f3 = tk.Frame(self, bg="#263238")
        f3.pack(fill=tk.X, padx=16, pady=6)
        self._lbl("Timer (s) :").pack(in_=f3, side=tk.LEFT)
        self._timer_var = tk.StringVar(value="0 s")
        tk.Label(f3, textvariable=self._timer_var, bg="#263238",
                 fg="#80CBC4", font=("Arial", 9, "bold")).pack(side=tk.RIGHT)

        self._auto_var = tk.BooleanVar(value=True)
        tk.Checkbutton(self, text="Incrémenter auto (1 s)",
                       variable=self._auto_var, bg="#263238", fg="#B0BEC5",
                       selectcolor="#37474F", activebackground="#263238",
                       font=("Arial", 9)).pack(anchor="w", padx=16)

    def _tirer(self):
        msg = Int8()
        msg.data = 1
        self.ros_data.tirette_publisher.publish(msg)
        self._tir_var.set("État : 1  ✓")

    def _reset_tirette(self):
        msg = Int8()
        msg.data = -1
        self.ros_data.tirette_publisher.publish(msg)
        self._tir_var.set("État : -1")

    def _auto_timer(self):
        if self._auto_var.get() and self.ros_data.match_started:
            t = self.ros_data.timer
            # self.ros_data.timer = t
            self._timer_var.set(f"{t} s")
        self.after(1000, self._auto_timer)


# ═══════════════════════════════════════════════════════════════════════════
# Point d'entrée
# ═══════════════════════════════════════════════════════════════════════════
def main(args=None):
    if _HAS_ROS:
        rclpy.init(args=args)
        if os.environ.get('DISPLAY'):
            ros_data = ROS2Data()
            root = tk.Tk()
            IHMApp(root, ros_data)
            root.mainloop()
            ros_data.destroy_node()
        else:
            ros_data = ROS2Data()
            ros_data.get_logger().warning(
                "Pas d'affichage graphique – IHM désactivée.")
            while rclpy.ok():
                rclpy.spin_once(ros_data.tirette_subscriber, timeout_sec=0.01)
        rclpy.shutdown()
    else:
        # Mode standalone (développement sans ROS2)
        from types import SimpleNamespace
        ros_data = SimpleNamespace(
            tirette_publisher    = SimpleNamespace(_publish=lambda d: None),
            odometry_subscriber = SimpleNamespace(
                odometry=SimpleNamespace(x=0.0, y=0.0, z=0.0)),
            timer_subscriber    = SimpleNamespace(time=SimpleNamespace(data=0)),
            ihm_publisher       = SimpleNamespace(
                _publish=lambda d: print(f"[ihm_data]   → {d}")),
            zone_data_publisher = SimpleNamespace(
                _publish=lambda d: print(f"[zone_data]  → {d}")),
            detected_robot_subscriber=SimpleNamespace(),
            match_started=False,
        )
        root = tk.Tk()
        IHMApp(root, ros_data)
        Simulateur(root, ros_data)
        root.mainloop()


if __name__ == "__main__":
    main()
