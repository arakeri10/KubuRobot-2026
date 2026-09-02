"""Visualisation graphique de la simulation CDR2026 (Tkinter).

Nœud d'affichage temps réel : s'abonne aux topics ROS et dessine, sur une vue
de table, le robot (position/cap, avec sa dynamique réaliste venue de match_sim),
sa trace, l'adversaire (déplaçable à la souris), le chemin A* prédit, et un
bandeau d'état (timer, pose, esquive lidar A1/A0, action en cours + chrono).
Quelques boutons permettent aussi de piloter un match (couleur, zone, Lancer,
Pause, Fin). Fonctionne avec match_sim + brain (théorique) ou le vrai robot.

Lancement : ros2 run sim_view sim_view   (nécessite un affichage / VNC).
"""

import json
import math
import os
import time
import tkinter as tk

import rclpy

# Compat logger rclpy <-> modules compilés (.so) : voir config/cdr_logging.py
try:
    from cdr_logging import patch_rclpy_logging
    patch_rclpy_logging()
except Exception:
    pass
from rclpy.node import Node
from std_msgs.msg import String, Int8
from geometry_msgs.msg import Point, Point32, Polygon

try:
    from PIL import Image, ImageTk            # image de fond de table (optionnelle)
    _HAS_PIL = True
except ImportError:
    _HAS_PIL = False

from cmd_txt.Command import Command, ComType, Type, SubType

try:
    from predict_path.zones_config import FORBIDDEN_ZONES, RESTRICTED_ZONES
except ImportError:
    FORBIDDEN_ZONES, RESTRICTED_ZONES = [], []

FIELD_X = 2000   # mm (largeur, axe vertical à l'écran)
FIELD_Y = 3000   # mm (longueur, axe horizontal à l'écran)
SCALE = 0.22     # px/mm
PAD = 14
# match_sim émet l'angle d'odométrie en degrés (mettre False si radians).
THETA_IS_DEGREES = True
LIDAR_FOV = 60.0     # deg : demi-cône avant de détection (±60°, comme lidar.py)
LIDAR_RANGE = 400.0  # mm  : portée d'arrêt affichée (threshold_detection_distance)

A1 = Command("A1").encode()   # stop lidar
A0 = Command("A0").encode()   # reprise lidar


class SimData(Node):
    """Nœud ROS : stocke le dernier état reçu et publie les commandes de l'IHM."""

    def __init__(self):
        super().__init__('sim_view')
        self.x = self.y = self.theta = 0.0
        self.speed = 0.0              # vitesse mesurée depuis l'odométrie (mm/s)
        self._lt = None               # horodatage de la dernière odométrie
        self.opponent = None          # (x, y) mm ou None
        self.path = []                # [(x, y), ...] waypoints A*
        self.timer_val = -1
        self.color = 0
        self.zone = "-1"
        self.lidar_stop = False
        self.action = "-"
        self.action_t0 = time.monotonic()

        self.create_subscription(Point, 'odometry', self._on_odom, 10)
        self.create_subscription(String, 'path_response', self._on_path, 10)
        self.create_subscription(Int8, 'timer', lambda m: setattr(self, 'timer_val', m.data), 10)
        self.create_subscription(Int8, 'color_data', lambda m: setattr(self, 'color', m.data), 10)
        self.create_subscription(String, 'instruction_general', self._on_general, 10)
        self.create_subscription(String, 'instruction_motor', self._on_action, 10)
        self.create_subscription(String, 'instruction_action', self._on_action, 10)
        self.create_subscription(String, 'instruction_dynamixel', self._on_action, 10)

        self.pub_color = self.create_publisher(Int8, 'color_data', 10)
        self.pub_ihm = self.create_publisher(String, 'ihm_data', 10)
        self.pub_zone = self.create_publisher(String, 'zone_data', 10)
        self.pub_tirette = self.create_publisher(Int8, 'tirette', 10)
        self.pub_update_pos = self.create_publisher(Point, 'update_position', 10)
        self.pub_opponent = self.create_publisher(Polygon, 'sim_opponent', 10)

    # ---- callbacks d'état ----
    def _on_odom(self, m: Point):
        now = time.monotonic()
        if self._lt is not None and now > self._lt:
            self.speed = math.hypot(m.x - self.x, m.y - self.y) / (now - self._lt)
        self._lt = now
        self.x, self.y, self.theta = m.x, m.y, m.z

    def _on_path(self, m: String):
        try:
            self.path = [(w['x'], w['y']) for w in json.loads(m.data)]
        except (ValueError, TypeError):
            self.path = []

    def _on_general(self, m: String):
        try:
            cmd = Command.decode(m.data)
        except Exception:
            return
        if cmd.type == Type.LIDAR:
            self.lidar_stop = (cmd.subtype == SubType.LIDAR_STOP)
        else:
            self._set_action(cmd)

    def _on_action(self, m: String):
        try:
            cmd = Command.decode(m.data)
        except Exception:
            return
        self._set_action(cmd)

    def _set_action(self, cmd):
        v = cmd.value
        self.action = f"{cmd.type.name}/{cmd.subtype.name} ({v[0]},{v[1]})"
        self.action_t0 = time.monotonic()

    # ---- commandes (rôle IHM) ----
    def set_color(self, c):
        self.color = c
        self.pub_color.publish(Int8(data=c))

    def set_zone(self, z):
        self.zone = str(z)
        self.pub_ihm.publish(String(data=str(z)))
        self.pub_zone.publish(String(data="2:1:4:3:5:1:2:3"))

    def send_tirette(self, v):
        self.pub_tirette.publish(Int8(data=v))

    def lancer(self):
        self.pub_update_pos.publish(Point(x=1000.0, y=1000.0, z=-90.0))
        self.send_tirette(0)

    def set_opponent(self, x, y):
        self.opponent = (x, y)
        poly = Polygon()
        for dx in (-60, 0, 60):
            for dy in (-60, 0, 60):
                p = Point32(); p.x = float(x + dx); p.y = float(y + dy); p.z = 0.0
                poly.points.append(p)
        self.pub_opponent.publish(poly)

    def clear_opponent(self):
        self.opponent = None
        self.pub_opponent.publish(Polygon())


class SimViewApp:
    def __init__(self, root, data: SimData):
        self.root = root
        self.data = data
        self._tirette = -1
        root.title("CDR2026 — Simulation graphique")
        root.configure(bg="#212121")

        cw = int(FIELD_Y * SCALE)
        ch = int(FIELD_X * SCALE)

        top = tk.Frame(root, bg="#212121"); top.pack(padx=PAD, pady=(PAD, 4))
        self.cv = tk.Canvas(top, width=cw, height=ch, bg="#F5F5F5",
                            highlightthickness=2, highlightbackground="#546E7A")
        self.cv.pack(side=tk.LEFT)
        self.cv.bind("<Button-1>", self._on_drag)
        self.cv.bind("<B1-Motion>", self._on_drag)
        self.cv.bind("<Button-3>", lambda e: data.clear_opponent())

        # ---- panneau d'état ----
        panel = tk.Frame(top, bg="#263238"); panel.pack(side=tk.LEFT, fill=tk.Y, padx=(10, 0))
        self._vars = {}
        for key in ("Timer", "Pose", "Vitesse", "Lidar", "Action", "Chrono", "Couleur/Zone"):
            tk.Label(panel, text=key, bg="#263238", fg="#80CBC4",
                     font=("Arial", 9, "bold"), anchor="w").pack(fill=tk.X, padx=8, pady=(6, 0))
            v = tk.StringVar(value="-")
            self._vars[key] = v
            tk.Label(panel, textvariable=v, bg="#263238", fg="white",
                     font=("Arial", 10), anchor="w").pack(fill=tk.X, padx=8)
        self._lidar_lbl = tk.Label(panel, text="RUN", bg="#2E7D32", fg="white",
                                   font=("Arial", 12, "bold"), width=10)
        self._lidar_lbl.pack(pady=8)

        # ---- bandeau de contrôle ----
        ctl = tk.Frame(root, bg="#212121"); ctl.pack(fill=tk.X, padx=PAD, pady=(0, PAD))
        tk.Button(ctl, text="Bleu", bg="#1565C0", fg="white", width=6,
                  command=lambda: data.set_color(1)).pack(side=tk.LEFT, padx=2)
        tk.Button(ctl, text="Jaune", bg="#F9A825", fg="black", width=6,
                  command=lambda: data.set_color(2)).pack(side=tk.LEFT, padx=2)
        tk.Label(ctl, text=" Zone:", bg="#212121", fg="white").pack(side=tk.LEFT)
        for z in range(8):
            tk.Button(ctl, text=str(z), width=2,
                      command=lambda zz=z: data.set_zone(zz)).pack(side=tk.LEFT, padx=1)
        tk.Button(ctl, text="Lancer", bg="#4CAF50", fg="white",
                  command=self._lancer).pack(side=tk.LEFT, padx=(10, 2))
        tk.Button(ctl, text="Pause", bg="#FB8C00", fg="white",
                  command=self._pause).pack(side=tk.LEFT, padx=2)
        tk.Button(ctl, text="Fin", bg="#D32F2F", fg="white",
                  command=lambda: data.send_tirette(2)).pack(side=tk.LEFT, padx=2)
        tk.Label(ctl, text="  (clic gauche = placer l'adversaire, clic droit = retirer)",
                 bg="#212121", fg="#90A4AE", font=("Arial", 8)).pack(side=tk.LEFT, padx=8)

        self._trail = []
        self._draw_static()
        self._tick()

    # ---- conversions table <-> canvas ----
    def _to_cv(self, x, y):
        return y * SCALE, (FIELD_X - x) * SCALE

    def _to_table(self, cx, cy):
        return FIELD_X - cy / SCALE, cx / SCALE

    def _draw_static(self):
        s, cw, ch = SCALE, FIELD_Y * SCALE, FIELD_X * SCALE

        # Image de la table en fond (sous la grille et les zones). Silencieux si
        # PIL/le fichier manquent : on garde le fond uni + la grille.
        self._bg_photo = None
        if _HAS_PIL:
            try:
                import cdr_config
                img_path = os.path.join(
                    os.path.dirname(os.path.abspath(cdr_config.__file__)), "img", "table.png")
            except Exception:
                img_path = os.path.join(os.path.dirname(__file__), "img", "table.png")
            try:
                img = Image.open(img_path).resize((int(cw), int(ch)), Image.LANCZOS)
                self._bg_photo = ImageTk.PhotoImage(img)
                self.cv.create_image(0, 0, anchor="nw", image=self._bg_photo)
            except Exception:
                self._bg_photo = None

        for yg in range(0, FIELD_Y + 1, 500):
            self.cv.create_line(yg * s, 0, yg * s, ch, fill="#E0E0E0")
        for xg in range(0, FIELD_X + 1, 500):
            self.cv.create_line(0, (FIELD_X - xg) * s, cw, (FIELD_X - xg) * s, fill="#E0E0E0")
        # Si l'image de table est en fond, on dessine les zones en CONTOUR seul
        # (sinon l'aplat masquerait la carte) ; sans image, aplat lisible.
        r_fill = "" if self._bg_photo else "#FFE082"
        f_fill = "" if self._bg_photo else "#EF9A9A"
        for _, x1, y1, x2, y2 in RESTRICTED_ZONES:
            self.cv.create_rectangle(y1 * s, (FIELD_X - x2) * s, y2 * s, (FIELD_X - x1) * s,
                                     fill=r_fill, outline="#E65100")
        for _, x1, y1, x2, y2 in FORBIDDEN_ZONES:
            self.cv.create_rectangle(y1 * s, (FIELD_X - x2) * s, y2 * s, (FIELD_X - x1) * s,
                                     fill=f_fill, outline="#C62828")

        # Éléments de jeu depuis la config centrale : zones de récupération (bord, vert)
        # et zones de dépôt (carrés 200 mm, violet). Silencieux si config/ absente.
        try:
            from cdr_config import CONFIG
            for z in CONFIG.get("zones", []):
                cx, cy = self._to_cv(z["x"], z["y"])
                self.cv.create_oval(cx - 4, cy - 4, cx + 4, cy + 4,
                                    fill="#2E7D32", outline="")
                self.cv.create_text(cx, cy - 9, text=f"R{z['id']}",
                                    fill="#2E7D32", font=("Arial", 7, "bold"))
            for d in CONFIG.get("zones_depot", []):
                x1, y1 = self._to_cv(d["x"] + 100, d["y"] - 100)
                x2, y2 = self._to_cv(d["x"] - 100, d["y"] + 100)
                self.cv.create_rectangle(x1, y1, x2, y2,
                                         outline="#6A1B9A", width=2)
                self.cv.create_text((x1 + x2) / 2, (y1 + y2) / 2, text=f"D{d['id']}",
                                    fill="#6A1B9A", font=("Arial", 7, "bold"))
        except ImportError:
            pass

        self.cv.create_rectangle(0, 0, cw, ch, outline="#546E7A", width=2)

    # ---- interactions ----
    def _on_drag(self, event):
        x, y = self._to_table(event.x, event.y)
        x = max(0, min(FIELD_X, x)); y = max(0, min(FIELD_Y, y))
        self.data.set_opponent(x, y)

    def _lancer(self):
        if self.data.color == 0:
            self.data.set_color(1)
        self.data.lancer()
        self._tirette = 1
        self.root.after(600, lambda: self.data.send_tirette(1))

    def _pause(self):
        self._tirette = 0 if self._tirette == 1 else 1
        self.data.send_tirette(self._tirette)

    # ---- boucle d'affichage + spin ROS ----
    def _tick(self):
        rclpy.spin_once(self.data, timeout_sec=0)
        d = self.data
        self.cv.delete("dyn")

        # trace
        self._trail.append((d.x, d.y))
        if len(self._trail) > 200:
            self._trail.pop(0)
        if len(self._trail) > 1:
            pts = []
            for (x, y) in self._trail:
                cx, cy = self._to_cv(x, y); pts += [cx, cy]
            self.cv.create_line(*pts, fill="#90CAF9", width=1, tags="dyn")

        # chemin A*
        if len(d.path) > 1:
            pts = []
            for (x, y) in d.path:
                cx, cy = self._to_cv(x, y); pts += [cx, cy]
            self.cv.create_line(*pts, fill="#7E57C2", width=2, tags="dyn")
            for (x, y) in d.path:
                cx, cy = self._to_cv(x, y)
                self.cv.create_oval(cx - 2, cy - 2, cx + 2, cy + 2,
                                    fill="#7E57C2", outline="", tags="dyn")

        # cône de détection lidar (FOV avant ±LIDAR_FOV jusqu'à la distance d'arrêt)
        rx, ry = self._to_cv(d.x, d.y)
        head = math.radians(d.theta) if THETA_IS_DEGREES else d.theta
        rpx = LIDAR_RANGE * SCALE
        cone = [rx, ry]
        for a in range(-int(LIDAR_FOV), int(LIDAR_FOV) + 1, 10):
            ang = head + math.radians(a)
            # convention robot (0=haut, +90=gauche) -> direction écran = (-sin, -cos)
            cone += [rx - math.sin(ang) * rpx, ry - math.cos(ang) * rpx]
        self.cv.create_polygon(*cone, fill=("#EF9A9A" if d.lidar_stop else "#A5D6A7"),
                               outline="#90A4AE", stipple="gray25", tags="dyn")

        # adversaire
        if d.opponent is not None:
            cx, cy = self._to_cv(*d.opponent)
            self.cv.create_oval(cx - 14, cy - 14, cx + 14, cy + 14,
                                fill="#E53935", outline="white", width=2, tags="dyn")
            self.cv.create_text(cx, cy - 20, text="ADV", fill="#E53935",
                                font=("Arial", 8, "bold"), tags="dyn")

        # robot
        cx, cy = self._to_cv(d.x, d.y)
        col = "#F9A825" if d.color == 2 else "#1565C0"
        self.cv.create_oval(cx - 10, cy - 10, cx + 10, cy + 10,
                            fill=col, outline="white", width=2, tags="dyn")
        rad = math.radians(d.theta) if THETA_IS_DEGREES else d.theta
        self.cv.create_line(cx, cy, cx - math.sin(rad) * 24, cy - math.cos(rad) * 24,
                            fill="white", width=2, arrow=tk.LAST, tags="dyn")

        # panneau
        self._vars["Timer"].set(f"{d.timer_val} s")
        self._vars["Pose"].set(f"X={d.x:.0f}  Y={d.y:.0f}  θ={d.theta:.0f}°")
        self._vars["Vitesse"].set(f"{d.speed:.0f} mm/s")
        self._vars["Action"].set(d.action)
        self._vars["Chrono"].set(f"{time.monotonic() - d.action_t0:.1f} s")
        self._vars["Couleur/Zone"].set(
            f"{'Bleu' if d.color == 1 else 'Jaune' if d.color == 2 else '-'}  /  zone {d.zone}")
        if d.lidar_stop:
            self._lidar_lbl.configure(text="STOP", bg="#C62828")
        else:
            self._lidar_lbl.configure(text="RUN", bg="#2E7D32")

        self.root.after(80, self._tick)


def main(args=None):
    rclpy.init(args=args)
    data = SimData()
    root = tk.Tk()
    SimViewApp(root, data)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        data.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
