#!/usr/bin/env python3
"""
Test standalone de l'IHM — aucune dépendance ROS2.

Lancer depuis la racine du workspace :
    python3 src/ihm/ihm/ihm_test.py
"""

import os
import sys
from types import SimpleNamespace

# ── 1. Ajouter le package ihm au chemin Python ─────────────────────────────
_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG_ROOT = os.path.dirname(_HERE)          # .../src/ihm
sys.path.insert(0, _PKG_ROOT)

# ── 2. Mocker rclpy avant tout import ─────────────────────────────────────
sys.modules['rclpy'] = SimpleNamespace(
    init=lambda args=None: None,
    shutdown=lambda: None,
    ok=lambda: True,
    spin_once=lambda node, timeout_sec=0: None,
)
sys.modules['rclpy.node'] = SimpleNamespace(
    Node=type('Node', (), {
        '__init__': lambda self, name='': None,
        'get_logger': lambda self: SimpleNamespace(
            info=lambda m: None,
            warning=lambda m: None,
        ),
        'declare_parameter': lambda self, *a, **kw: None,
        'get_parameter': lambda self, n: SimpleNamespace(
            get_parameter_value=lambda: SimpleNamespace(integer_value=0)
        ),
        'destroy_node': lambda self: None,
    })
)

# ── 3. Mocker les modules pubsub ───────────────────────────────────────────
class _Dummy:
    def __init__(self, *a, **kw): pass
    def _publish(self, *a): pass

for _mod, _names in (
    ('pubsub.ihm_pubsub',           ['IHMPublisher', 'IHMSubscriber']),
    ('pubsub.tirette_pubsub',       ['TirettePublisher', 'TiretteSubscriber']),
    ('pubsub.odometry_pubsub',      ['OdometrySubscriber']),
    ('pubsub.timer_pubsub',         ['TimerSubscriber']),
    ('pubsub.detected_robot_pubsub',['DetectedRobotSubscriber']),
):
    sys.modules[_mod] = SimpleNamespace(**{n: _Dummy for n in _names})

sys.modules['pubsub'] = SimpleNamespace()

# ── 4. Importer l'IHM réelle ───────────────────────────────────────────────
from ihm.ihm import IHMApp  # noqa: E402  (imports après les mocks)

# ── 5. Données simulées ────────────────────────────────────────────────────
import tkinter as tk  # noqa: E402

class MockROS2Data:
    """Remplace ROS2Data avec des valeurs contrôlables depuis le simulateur."""
    def __init__(self):
        self.tirette_subscriber       = SimpleNamespace(tirette=-1)
        self.odometry_subscriber      = SimpleNamespace(
            odometry=SimpleNamespace(x=0.0, y=0.0, z=0.0))
        self.timer_subscriber         = SimpleNamespace(
            time=SimpleNamespace(data=0))
        self.ihm_publisher            = SimpleNamespace(
            _publish=lambda d: print(f"[IHM publish] {d}"))
        self.detected_robot_subscriber = SimpleNamespace()

    # Méthodes que _ros_tick() appelle via rclpy.spin_once → no-op


# ── 6. Panneau de simulation ───────────────────────────────────────────────
class Simulateur(tk.Toplevel):
    """Fenêtre de contrôle pour simuler les entrées ROS2."""

    def __init__(self, parent, ros_data):
        super().__init__(parent)
        self.ros_data = ros_data
        self.title("Simulateur ROS2")
        self.geometry("300x340")
        self.resizable(False, False)
        self.configure(bg="#263238")

        # Empêche de fermer le simulateur sans fermer l'IHM
        self.protocol("WM_DELETE_WINDOW", parent.destroy)

        # Position en dehors de la fenêtre principale
        parent.update_idletasks()
        x = parent.winfo_x() + parent.winfo_width() + 10
        y = parent.winfo_y()
        self.geometry(f"+{x}+{y}")

        self._build()
        self._auto_timer()

    def _lbl(self, text):
        return tk.Label(self, text=text, bg="#263238", fg="#B0BEC5",
                        font=("Arial", 9))

    def _build(self):
        # Titre
        tk.Label(self, text="Simulateur ROS2", bg="#263238", fg="white",
                 font=("Arial", 11, "bold")).pack(pady=(10, 6))
        tk.Frame(self, height=1, bg="#546E7A").pack(fill=tk.X, padx=12)

        # ── Tirette ──────────────────────────────────────────────────────
        f1 = tk.Frame(self, bg="#263238")
        f1.pack(fill=tk.X, padx=16, pady=(10, 4))
        self._lbl("Tirette").pack(in_=f1, side=tk.LEFT)
        self._tir_var = tk.StringVar(value="État : -1")
        tk.Label(f1, textvariable=self._tir_var, bg="#263238",
                 fg="#80CBC4", font=("Arial", 9, "bold")).pack(side=tk.RIGHT)

        f1b = tk.Frame(self, bg="#263238")
        f1b.pack(fill=tk.X, padx=16, pady=(0, 8))
        tk.Button(f1b, text="Tirer la tirette (→ 1)",
                  bg="#00695C", fg="white", font=("Arial", 9),
                  relief=tk.FLAT, cursor="hand2",
                  command=self._tirer).pack(side=tk.LEFT, padx=(0, 6))
        tk.Button(f1b, text="Remettre (→ -1)",
                  bg="#546E7A", fg="white", font=("Arial", 9),
                  relief=tk.FLAT, cursor="hand2",
                  command=self._reset_tirette).pack(side=tk.LEFT)

        # ── Odométrie ────────────────────────────────────────────────────
        tk.Frame(self, height=1, bg="#546E7A").pack(fill=tk.X, padx=12)
        tk.Label(self, text="Odométrie (mm)", bg="#263238", fg="#B0BEC5",
                 font=("Arial", 9, "bold")).pack(pady=(8, 2))

        for axis, attr in (("X", "x"), ("Y", "y"), ("θ (rad)", "z")):
            row = tk.Frame(self, bg="#263238")
            row.pack(fill=tk.X, padx=16, pady=2)
            tk.Label(row, text=f"{axis} :", width=7, bg="#263238",
                     fg="#B0BEC5", font=("Arial", 9), anchor="w").pack(side=tk.LEFT)
            var = tk.DoubleVar(value=0.0)
            tk.Scale(row, variable=var, from_=-1500, to=1500,
                     orient=tk.HORIZONTAL, length=180, bg="#263238",
                     fg="#80CBC4", highlightthickness=0, troughcolor="#37474F",
                     font=("Arial", 8),
                     command=lambda v, a=attr: setattr(
                         self.ros_data.odometry_subscriber.odometry, a, float(v))
                     ).pack(side=tk.LEFT)
            if axis == "θ (rad)":
                tk.Scale(row, variable=var, from_=-4, to=4,
                         orient=tk.HORIZONTAL, length=180, bg="#263238",
                         fg="#80CBC4", highlightthickness=0,
                         troughcolor="#37474F",
                         font=("Arial", 8), resolution=0.1,
                         command=lambda v, a=attr: setattr(
                             self.ros_data.odometry_subscriber.odometry, a, float(v))
                         ).pack(side=tk.LEFT)

        # ── Timer ────────────────────────────────────────────────────────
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
        self.ros_data.tirette_subscriber.tirette = 1
        self._tir_var.set("État : 1  ✓")

    def _reset_tirette(self):
        self.ros_data.tirette_subscriber.tirette = -1
        self._tir_var.set("État : -1")

    def _auto_timer(self):
        if self._auto_var.get():
            t = self.ros_data.timer_subscriber.time.data + 1
            self.ros_data.timer_subscriber.time.data = t
            self._timer_var.set(f"{t} s")
        self.after(1000, self._auto_timer)


# ── 7. Point d'entrée ──────────────────────────────────────────────────────
def main():
    ros_data = MockROS2Data()
    root = tk.Tk()
    app = IHMApp(root, ros_data)
    Simulateur(root, ros_data)
    root.mainloop()


if __name__ == "__main__":
    main()
