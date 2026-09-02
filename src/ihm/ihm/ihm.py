#!/usr/bin/env python3
"""IHM CDR2026 – Interface robot avec sélection couleur, zones kapla et match."""

import math
import os
import tkinter as tk
from time import sleep

from PIL import Image, ImageTk

# ZONE_POSSIBLE (donnée d'année) est partagée via cmd_txt.constants, source config/robot.yaml.
from cmd_txt.constants import ZONE_POSSIBLE


def _config_asset(*parts):
    """Chemin d'une ressource dans config/ (racine workspace), via cdr_config sur
    le PYTHONPATH. Fallback : ancien emplacement embarqué dans le paquet."""
    try:
        import cdr_config
        return os.path.join(os.path.dirname(os.path.abspath(cdr_config.__file__)), *parts)
    except Exception:
        return os.path.join(os.path.dirname(__file__), *parts)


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
_HAS_ROS = False
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String, Int8
    from geometry_msgs.msg import Point, Polygon
    from cmd_txt.Command import Command
    _HAS_ROS = True
    # Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
    try:
        from cdr_logging import patch_rclpy_logging
        patch_rclpy_logging()
    except Exception:
        pass
except ImportError:
    pass

if not _HAS_ROS:
    from types import SimpleNamespace

    class Int8: pass
    class String: pass
    class Point: x = 0.0; y = 0.0; z = 0.0
    class Polygon: pass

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
        self.pause_publisher           = self.create_publisher(Int8, 'pause', 10)
        self.lidar_config_publisher    = self.create_publisher(String, 'lidar_config', 10)
        self.update_position_publisher = self.create_publisher(Point, 'update_position', 10)
        self.dynamixel_publisher       = self.create_publisher(String, 'instruction_dynamixel', 10)
        self.request_cam_publisher     = self.create_publisher(Int8, 'request_cam', 10)

        self.odometry_subscriber       = self.create_subscription(Point, 'odometry', self.handle_odometry, 10)
        self.timer_subscriber          = self.create_subscription(Int8, 'timer', self.handle_timer, 10)
        self.tirette_subscriber        = self.create_subscription(Int8, 'tirette', self.handle_tirette, 10)
        self.ihm_subscriber            = self.create_subscription(String, 'ihm_data', self.handle_ihm_data, 10)
        self.detected_robot_subscriber = self.create_subscription(Polygon, 'detected_robot', self.handle_detected_robot, 10)

        self.instruction_subscriber    = self.create_subscription(String, 'instruction_motor', self.handle_instruction, 10)
        self.instruction_act_subscriber = self.create_subscription(String, 'instruction_action', self.handle_instruction, 10)

        self.match_started             = False
        self.tirette = -2
        self.timer = -1
        self.odometry = Point()
        self.ihm_data = ""
        self.detected_robot = Polygon()
        self.instruction = ""          # dernière commande envoyée (décodée), pour affichage

        col = Int8()
        col.data = self.couleur
        data = String()
        data.data = self.zone

        if not os.environ.get('DISPLAY'):
            # Le spin est indispensable : sans lui handle_ihm_data ne s'exécute
            # jamais (callbacks rclpy = pendant un spin) -> boucle infinie qui
            # inondait le topic. Le timeout cadence aussi la re-publication.
            while self.ihm_data != self.zone:
                self.ihm_publisher.publish(data)
                self.color_publisher.publish(col)
                rclpy.spin_once(self, timeout_sec=0.1)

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

    def handle_instruction(self, msg: String):
        # Dernière commande envoyée aux cartes, décodée en court pour affichage (vue table).
        try:
            from cmd_txt.Command import Command
            c = Command.decode(msg.data)
            vals = [(-v if s else v) for v, s in zip(c.value, c.signed_value) if v]
            sub = f"/{c.subtype.name}" if c.subtype.name != "NONE" else ""
            self.instruction = f"{c.type.name}{sub} {vals if vals else ''}".strip()
        except Exception:
            self.instruction = msg.data


# ── Application principale ────────────────────────────────────────────────
class IHMApp:

    def __init__(self, root, ros_data=None):
        self.root      = root
        self.ros_data  = ros_data
        self.couleur   = None   # "Bleu" | "Jaune"
        self.type_match = None  # "Libre" | "Strategie"
        self.strategie  = None  # "A" | "B" | "C" | "D"
        self.zone_data  = None  # dernier zone_data envoyé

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
        # Sans spin, les callbacks d'abonnement ne s'exécutent JAMAIS en rclpy :
        # tirette/timer/odométrie restaient figés et check_tirette ne voyait
        # jamais la vraie tirette. (Même principe que sim_view._tick.)
        rclpy.spin_once(self.ros_data, timeout_sec=0)
        self._status_vars["Tirette"].set(f"Tirette: {self.ros_data.tirette}")
        self._status_vars["Timer"].set(f"Timer: {self.ros_data.timer}s")
        self._status_vars["Pos"].set(f"X:{self.ros_data.odometry.x:.0f} Y:{self.ros_data.odometry.y:.0f} A:{self.ros_data.odometry.z:.0f}°")

        if self._current == "ExecutionMatch":
            self.screens["ExecutionMatch"].refresh()
        elif self._current == "InitPosition":
            self.screens["InitPosition"].check_tirette()

        self.root.after(100, self._ros_tick)

    def toggle_pause(self):
        # Pause/reprise du match : publie 1/0 sur `pause` ; le moteur (cmd_txt/cmd_auto)
        # fige sa stratégie et le timer gèle le compte à rebours (canal lidar A1/A0 intact).
        self.paused = not getattr(self, 'paused', False)
        if self.ros_data:
            msg = Int8()
            msg.data = 1 if self.paused else 0
            self.ros_data.pause_publisher.publish(msg)
            self.ros_data.get_logger().info(
                "Match en pause (IHM)" if self.paused else "Reprise du match (IHM)")
        return self.paused

    def quitter(self):
        # Arrêt général propre : on publie tirette=2 ; chaque nœud (cmd_txt,
        # communication, timer, lidar, predict_path, sllidar, dynamixel) le reçoit
        # et se coupe lui-même proprement (destroy_node + shutdown). Plus de pkill.
        if self.ros_data:
            msg = Int8()
            msg.data = 2
            self.ros_data.tirette_publisher.publish(msg)
            self.ros_data.get_logger().info("Arrêt général du ROS (tirette=2)")
            sleep(0.2)
        self.root.destroy()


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
# Sélection Kapla – logique de l'écran plein écran (inliné depuis choix_couleur_capla.py)
# ═══════════════════════════════════════════════════════════════════════════

# Zones de ramassage
_CAPLA_ZONES_RAMASSAGE = [
    ("zone_ramassage_1", 100/4,  (2000-1300)/4, 250/4,  (2000-1100)/4, "black"),  # Z1 – gauche haut
    ("zone_ramassage_2", 100/4,  (2000-500)/4,  250/4,  (2000-300)/4,  "black"),  # Z2 – gauche bas
    ("zone_ramassage_3", 1000/4, (2000-250)/4,  1200/4, (2000-100)/4,  "black"),  # Z3 – centre-gauche bas
    ("zone_ramassage_4", 1050/4, (2000-870)/4,  1250/4, (2000-725)/4,  "black"),  # Z4 – centre-gauche
    ("zone_ramassage_8", 1750/4, (2000-870)/4,  1950/4, (2000-725)/4,  "black"),  # Z5 – centre-droit (symétrique Z4)
    ("zone_ramassage_7", 1800/4, (2000-250)/4,  2000/4, (2000-100)/4,  "black"),  # Z6 – centre-droit bas (symétrique Z3)
    ("zone_ramassage_6", 2750/4, (2000-500)/4,  2900/4, (2000-300)/4,  "black"),  # Z7 – droite bas (symétrique Z2)
    ("zone_ramassage_5", 2750/4, (2000-1300)/4, 2900/4, (2000-1100)/4, "black"),  # Z8 – droite haut (symétrique Z1)
]

def _capla_zone_orientation(zone_nom):
    if zone_nom.endswith(("_3", "_4", "_7", "_8")):
        return "horizontal"
    return "vertical"

# ═══════════════════════════════════════════════════════════════════════════
# 1 – Menu Principal
# ═══════════════════════════════════════════════════════════════════════════
class MenuPrincipal(BaseEcran):
    def __init__(self, parent, app):
        super().__init__(parent, app, "Menu Principal")

        wrap = tk.Frame(self.body, bg=FOND)
        wrap.pack(expand=True)

        items = [
            ("Match",                         VERT,  lambda: app.show("ChoixZones")),
            ("Option Lidar",                  VERT,  lambda: app.show("OptionsLidar")),
            ("Initialiser position initiale", VERT,  lambda: app.show("InitPosition")),
            ("Data",                          VERT,  lambda: app.show("DataDebug")),
            ("⏸ Pause",                       ORANGE, self._toggle_pause),
            ("Quitter",                       ROUGE, app.quitter),
        ]
        for text, color, cmd in items:
            btn = tk.Button(wrap, text=text, bg=color, fg=BTN_FG,
                            font=F_BTN, relief=tk.FLAT, cursor="hand2",
                            width=34, height=2, command=cmd)
            btn.pack(pady=5)
            if text.startswith("⏸"):
                self._pause_btn = btn

    def _toggle_pause(self):
        paused = self.app.toggle_pause()
        self._pause_btn.configure(text="▶ Reprendre" if paused else "⏸ Pause",
                                  bg=VERT if paused else ORANGE)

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
        color_id = 1 if self.app.couleur == "Bleu" else 2
        if self.app.ros_data:
            msg = Int8()
            msg.data = color_id
            self.app.ros_data.color_publisher.publish(msg)
        self.app.show("ChoixTypeMatch")


# ═══════════════════════════════════════════════════════════════════════════
# 3 – Configuration des zones kapla (grille tactile)
# ═══════════════════════════════════════════════════════════════════════════
class ChoixZones(BaseEcran):
    """Image de la table en fond – blocs kapla positionnés aux vraies coordonnées.
    Tap sur un bloc individuel = bascule Bleu ↔ Jaune instantanément.
    Optimisé écran tactile 5 pouces (Raspberry Pi 5).
    """

    _COL_FILL  = {1: BLEU_KAPLA, 2: JAUNE_KAPLA}
    _COL_LABEL = {1: "B",        2: "J"}
    _TOGGLE    = {1: 2, 2: 1}

    # Taille des blocs en pixels dans l'espace canvas final
    _BLK_W = 34   # largeur d'un bloc (zones verticales)
    _BLK_H = 44   # hauteur d'un bloc (zones horizontales)
    _GAP   = 3    # écart entre blocs

    def __init__(self, parent, app):
        super().__init__(parent, app, "Zones Kapla")
        self._colors    = [[1, 1, 2, 2] for _ in range(NUM_ZONES)]
        self._photo     = None   # référence ImageTk (évite le GC)
        self._tap_zones = []     # (zone_idx, bloc_k, x0, y0, x1, y1)

        cv = tk.Canvas(self.body, bg="#1B5E20", cursor="hand2",
                       highlightthickness=0)
        cv.pack(fill=tk.BOTH, expand=True)
        self._cv = cv
        cv.bind("<Configure>", lambda e: self._redraw(e.width, e.height))
        cv.bind("<Button-1>", self._on_tap)

    # ── Dessin ────────────────────────────────────────────────────────────

    def _redraw(self, cw, ch):
        if cw < 10 or ch < 10:
            return
        cv = self._cv
        cv.delete("all")
        self._tap_zones = []

        # Image de la table mise à l'échelle (déplacée dans config/img).
        _img_path = _config_asset("img", "table.png")
        try:
            img = Image.open(_img_path)
            img = img.resize((cw, ch), Image.LANCZOS)
            self._photo = ImageTk.PhotoImage(img)
            cv.create_image(0, 0, anchor="nw", image=self._photo)
        except Exception:
            cv.create_rectangle(0, 0, cw, ch, fill="#1B5E20", outline="")

        # Facteurs d'échelle depuis l'espace original 750×500 vers le canvas
        sx = cw / 750.0
        sy = ch / 500.0

        for idx, (name, zx1, zy1, zx2, zy2, _) in enumerate(_CAPLA_ZONES_RAMASSAGE):
            cx = ((zx1 + zx2) / 2) * sx
            cy = ((zy1 + zy2) / 2) * sy
            self._draw_zone_overlay(idx, cx, cy, _capla_zone_orientation(name))

    def _draw_zone_overlay(self, idx, cx, cy, orientation):
        cv     = self._cv
        colors = self._colors[idx]
        bw, bh, gap = self._BLK_W, self._BLK_H, self._GAP
        n = 4

        if orientation == "horizontal":
            total_w = n * bw + (n - 1) * gap
            total_h = bh
        else:
            total_w = bw
            total_h = n * bh + (n - 1) * gap

        # Fond semi-transparent pour lisibilité sur l'image
        pad = 5
        cv.create_rectangle(
            cx - total_w / 2 - pad, cy - total_h / 2 - pad,
            cx + total_w / 2 + pad, cy + total_h / 2 + pad,
            fill="white", outline="#455A64", width=1, stipple="gray50")

        # Numéro de zone au-dessus du groupe
        cv.create_text(cx, cy - total_h / 2 - pad - 7,
                       text=f"Z{idx + 1}", fill="white",
                       font=("Arial", 9, "bold"))

        # Blocs kapla individuels
        for k in range(n):
            if orientation == "horizontal":
                bx0 = cx - total_w / 2 + k * (bw + gap)
                bx1 = bx0 + bw
                by0 = cy - bh / 2
                by1 = cy + bh / 2
            else:
                bx0 = cx - bw / 2
                bx1 = cx + bw / 2
                by0 = cy - total_h / 2 + k * (bh + gap)
                by1 = by0 + bh

            tag  = f"z{idx}_b{k}"
            fill = self._COL_FILL[colors[k]]
            cv.create_rectangle(bx0, by0, bx1, by1,
                                fill=fill, outline="white", width=2, tags=tag)
            cv.create_text((bx0 + bx1) / 2, (by0 + by1) / 2,
                           text=self._COL_LABEL[colors[k]],
                           fill="white", font=("Arial", 12, "bold"), tags=tag)
            self._tap_zones.append((idx, k, bx0, by0, bx1, by1))

    # ── Interaction ───────────────────────────────────────────────────────

    def _on_tap(self, event):
        for zone_idx, bloc_k, x0, y0, x1, y1 in self._tap_zones:
            if x0 <= event.x <= x1 and y0 <= event.y <= y1:
                self._colors[zone_idx][bloc_k] = self._TOGGLE[self._colors[zone_idx][bloc_k]]
                tag  = f"z{zone_idx}_b{bloc_k}"
                fill = self._COL_FILL[self._colors[zone_idx][bloc_k]]
                lbl  = self._COL_LABEL[self._colors[zone_idx][bloc_k]]
                for item in self._cv.find_withtag(tag):
                    if self._cv.type(item) == "rectangle":
                        self._cv.itemconfig(item, fill=fill)
                    elif self._cv.type(item) == "text":
                        self._cv.itemconfig(item, text=lbl)
                return

    def on_show(self):
        self.app.root.update_idletasks()
        cw = self._cv.winfo_width()
        ch = self._cv.winfo_height()
        if cw > 10:
            self._redraw(cw, ch)

    # ── Footer ────────────────────────────────────────────────────────────

    def _extra_footer(self):
        self._send_btn = tk.Button(
            self._footer, text="✓ Confirmer & Envoyer",
            font=("Arial", 16, "bold"),
            bg="#00838F", fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
            padx=24, pady=10, command=self._confirmer)
        self._send_btn.pack(side=tk.RIGHT)

    def _confirmer(self):
        configs = []
        for colors in self._colors:
            cfg = next((k for k, v in ZONE_POSSIBLE.items() if v == colors), "-1")
            configs.append(cfg)
        data = ":".join(configs)
        if self.app.ros_data:
            msg = String()
            msg.data = data
            self.app.ros_data.zone_data_publisher.publish(msg)
        self.app.set_zone_data(data)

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
        f.rowconfigure(3, weight=1)

        layout = [("1", 0, 0, 1), ("2", 0, 1, 2), ("3", 1, 0, 3),
                  ("4", 1, 1, 4), ("5", 2, 0, 5), ("6", 2, 1, 6)]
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
        if self.app.ros_data:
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
        # Arrêt général du ROS : même principe que le bouton « Quitter »
        # (signal d'arrêt tirette=99, fermeture de l'IHM, puis pkill de tous les
        # nœuds). FIN/tirette=2 n'arrête que les STM32 ; ici on coupe tout le ROS.
        self.app.quitter()

    def _toggle_pause(self):
        # Publie réellement la pause/reprise (topic `pause`) via l'app, et reflète l'état.
        self._pause_actif = self.app.toggle_pause()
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

        # Valeurs initiales depuis la config centrale (fallback = défauts du nœud lidar).
        try:
            from cdr_config import CONFIG
            self._dist_scale.set(CONFIG["lidar"]["threshold_detection_mm"])
            self._angle_scale.set(CONFIG["lidar"]["fov_deg"])
        except Exception:
            self._dist_scale.set(400)
            self._angle_scale.set(60)

    def _extra_footer(self):
        tk.Button(self._footer, text="Enregistrer", font=F_BTN_SM,
                  bg=VERT, fg=BTN_FG, relief=tk.FLAT, cursor="hand2",
                  padx=14, pady=6, command=self._enregistrer
                  ).pack(side=tk.RIGHT)

    def _enregistrer(self):
        # Publie "dist_mm;fov_deg" sur `lidar_config` : le nœud lidar applique à chaud.
        if self.app.ros_data:
            msg = String()
            msg.data = f"{self._dist_scale.get()};{self._angle_scale.get()}"
            self.app.ros_data.lidar_config_publisher.publish(msg)
            self.app.ros_data.get_logger().info(f"Options lidar envoyées: {msg.data}")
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
        if not self.app.ros_data:
            return
        cmd = Command("D14")
        msg = String()
        msg.data = cmd.encode()
        self.app.ros_data.dynamixel_publisher.publish(msg)

    def _dynamixel_repli(self):
        if not self.app.ros_data:
            return
        cmd = Command("D13")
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
        # θ en degrés, convention firmware (0=haut/+X, +90=gauche) -> écran (-sin, -cos)
        rad = math.radians(theta)
        adx = -math.sin(rad) * 22
        ady = -math.cos(rad) * 22
        self._canvas.create_line(cx, cy, cx + adx, cy + ady,
            fill="white", width=2, arrow=tk.LAST, tags="robot")

        cmd = self.ros_data.instruction
        self._pos_lbl.configure(
            text=f"X: {x:.0f} mm   Y: {y:.0f} mm   θ: {theta:.0f}°"
                 + (f"   |   {cmd}" if cmd else ""))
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
                # spin_once attend un Node, pas une Subscription (l'ancien appel
                # levait une exception : ce chemin n'avait jamais fonctionné).
                rclpy.spin_once(ros_data, timeout_sec=0.1)
        rclpy.shutdown()
    else:
        # Mode standalone (développement sans ROS2)
        from types import SimpleNamespace
        
        class MockRosData(SimpleNamespace):
            pass
            
        ros_data = MockRosData(
            tirette_publisher    = SimpleNamespace(publish=lambda d: setattr(ros_data, 'tirette', d.data)),
            odometry_subscriber = SimpleNamespace(
                odometry=SimpleNamespace(x=0.0, y=0.0, z=0.0)),
            timer_subscriber    = SimpleNamespace(time=SimpleNamespace(data=0)),
            ihm_publisher       = SimpleNamespace(
                publish=lambda d: print(f"[ihm_data]   → {d}")),
            zone_data_publisher = SimpleNamespace(
                publish=lambda d: print(f"[zone_data]  → {d.data}")),
            color_publisher     = SimpleNamespace(publish=lambda d: None),
            get_zone_publisher  = SimpleNamespace(publish=lambda d: None),
            update_position_publisher = SimpleNamespace(publish=lambda d: None),
            dynamixel_publisher = SimpleNamespace(publish=lambda d: None),
            request_cam_publisher = SimpleNamespace(publish=lambda d: None),
            detected_robot_subscriber=SimpleNamespace(),
            match_started=False,
            tirette=-2,
            timer=-1,
            odometry=SimpleNamespace(x=0.0, y=0.0, z=0.0)
        )
        root = tk.Tk()
        IHMApp(root, ros_data)
        Simulateur(root, ros_data)
        root.mainloop()


if __name__ == "__main__":
    main()
