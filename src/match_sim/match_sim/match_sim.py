"""Simulateur de match piloté au clavier (aucun matériel requis).

Package indépendant : il pilote `cmd_txt`, `communication`, `predict_path` et
`timer` comme le ferait le vrai matériel, sans rien modifier de ces nœuds.

Ce nœud joue deux rôles :

1. **STM32 virtuel** : il crée deux pseudo-terminaux (pty) que `communication`
   ouvre à la place des vrais ports `/dev/STM32Moteur` / `/dev/STM32Action`
   (via les variables d'env `STM32_MOTEUR_PORT` / `STM32_ACTION_PORT`). Il parle
   le protocole des STM32 : répond au link-test, acquitte chaque trame reçue, et
   émet l'odométrie en suivant une **rampe** de déplacement. L'ack forcé de
   `communication` ayant été retiré, c'est ce STM32 virtuel (au rythme de la
   rampe) qui cadence l'avancement du match.

2. **IHM / panneau de contrôle** : au clavier, l'opérateur publie couleur, zone,
   « Lancer », pause, fin de match et adversaire simulé — de quoi dérouler un
   match complet en software.

Lancement (2 terminaux) :
  T1 :  ros2 run match_sim match_sim         (ce nœud — garde le clavier)
  T2 :  bash Shell/Sim.sh                     (communication + cmd_txt + predict_path + timer)
Le simulateur doit être démarré EN PREMIER (il crée les pty que le brain ouvre).
"""

import math
import os
import pty
import select
import sys
import termios
import time
import tty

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
from sensor_msgs.msg import LaserScan

from cmd_txt.Command import Command, ComType, Type, SubType

try:
    from cdr_config import CONFIG
except ImportError:
    CONFIG = None   # config/ hors du PYTHONPATH (lancement hors scripts) -> valeurs par défaut

LINK_PREFIX = Command('L').encode()[0:5]        # "50010" -> trame de link-test
LINK_MOTEUR = "/tmp/cdr_STM32Moteur"
LINK_ACTION = "/tmp/cdr_STM32Action"

# --- Dynamique réaliste, calée sur le firmware moteur (cdr-2026-steve-carte-moteur) ---
# Le firmware applique un profil trapézoïdal (accel v_min->v_max, décel près de la
# cible) + PD distance + PID orientation. MS<x> sélectionne un PRESET de vitesse :
# 0=lent (v_max 600), 1=moyen (1500), 2=rapide (2300). Ces v_max sont en PWM moteur,
# pas en mm/s -> on en donne ici une ESTIMATION mm/s (à affiner par mesure réelle).
MS_PRESETS = (CONFIG or {}).get("speed", {}).get("ms_presets_mmps") or {0: 300.0, 1: 700.0, 2: 1100.0}  # source config/robot.yaml ; fallback littéral
VMAX_DEFAULT = 600.0  # mm/s  : vitesse max par défaut (avant toute commande MS)
ACCEL = 900.0         # mm/s² : accel/décel (décel ~600 mm à 1 m/s, cf. DECELERATION_DISTANCE)
ARRIVE_TOL = 15.0     # mm    : tolérance d'arrivée (TRANSLATION_TOL firmware = 15000 µm)
ENTRAX = 306.0        # mm    : entraxe roues codeuses (firmware) -> ω_max = 2·vmax/entraxe
WMAX_CAP = 360.0      # deg/s : plafond de vitesse angulaire
WACCEL = 720.0        # deg/s²: accélération angulaire
SCAN_MAX_MM = 3000.0  # mm   : portée du lidar simulé (au-delà, pas d'écho)
SCAN_PERIOD = 0.1     # s    : période d'émission du /scan (10 Hz, comme un vrai lidar)
INSTANT_ACK_DELAY = 0.08   # s : acquittement des commandes non-mouvement
ODOM_PERIOD = 0.05    # s : période d'émission de l'odométrie (20 Hz)

HELP = """
================ SIMULATEUR DE MATCH CDR2026 (clavier) ================
  b / y   couleur Bleue / Jaune
  0..7    zone de départ (ihm_data)
  l       LANCER : update_position(angle -90) -> tirette=0 (charge) -> tirette=1
  espace  pause / reprise (tirette 1<->0)
  e       fin de match (tirette=2)
  o       adversaire lidar ON/OFF (position par défaut 1000,1500)
  p       adversaire : saisir les coordonnées 'x y' (Entrée vide = OFF)
  m       bascule AUTO-ACK <-> PAS-A-PAS
  n       (pas-à-pas) valider / acquitter la commande courante
  i       afficher l'état courant
  ?       cette aide
  q       quitter
======================================================================
  (Lance le brain dans l'autre terminal :  bash Shell/Sim.sh)
"""


def _sv(cmd: Command, i: int) -> int:
    """Valeur signée du champ i d'une commande décodée."""
    return -cmd.value[i] if cmd.signed_value[i] else cmd.value[i]


class MatchSim(Node):

    def __init__(self):
        super().__init__('match_sim')

        # --- pty (STM32 virtuels) : index 0 = Moteur, 1 = Action ---
        self._ports = []           # [(name, master_fd, link), ...]
        self._buffers = ["", ""]
        self._open_port("Moteur", LINK_MOTEUR)
        self._open_port("Action", LINK_ACTION)
        self._link_ok = [False, False]

        # --- état physique simulé ---
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0               # vitesse linéaire courante (mm/s)
        self.w = 0.0               # vitesse angulaire courante (deg/s)
        self.vmax = VMAX_DEFAULT   # vitesse max courante (pilotée par MS)
        self._last_step = None     # horodatage du dernier pas de simulation
        self._rampe = None         # mouvement en cours (cadence le match)
        self._pending = []         # [(due_time, port_idx, ack_frame)] acks différés
        self._last_odom = 0.0

        # --- état match / IHM ---
        self.color = 0
        self.zone = "-1"
        self.tirette_val = -1
        self.match_time = -1
        self._opponent = None      # (x, y) ou None
        self._last_opp_pub = 0.0
        self._opp = None           # adversaire (vérité terrain, topic sim_opponent) pour le /scan
        self._lidar_blocked = False
        self._last_scan = 0.0
        self._manual = False       # mode pas-à-pas (n = valider la commande)
        self._step_queue = []      # [(idx, inner, cmd, ack)] en attente de validation
        self._go_at = None         # instant (monotonic) où publier tirette=1 (Lancer one-shot)

        # --- publishers (rôle IHM / contrôle) ---
        self.pub_color = self.create_publisher(Int8, 'color_data', 10)
        self.pub_ihm = self.create_publisher(String, 'ihm_data', 10)
        self.pub_zone = self.create_publisher(String, 'zone_data', 10)
        self.pub_tirette = self.create_publisher(Int8, 'tirette', 10)
        self.pub_update_pos = self.create_publisher(Point, 'update_position', 10)
        self.pub_opponent = self.create_publisher(Polygon, 'sim_opponent', 10)   # vérité terrain adversaire
        self.pub_scan = self.create_publisher(LaserScan, 'scan', 10)             # /scan pour le nœud lidar

        # --- subscribers (suivi pour l'affichage + esquive adversaire) ---
        self.create_subscription(Int8, 'tirette', lambda m: setattr(self, 'tirette_val', m.data), 10)
        self.create_subscription(Int8, 'timer', lambda m: setattr(self, 'match_time', m.data), 10)
        self.create_subscription(Polygon, 'sim_opponent', self._on_opponent, 10)
        self.create_subscription(String, 'instruction_general', self._on_general, 10)  # A1/A0 du nœud lidar

        # --- clavier (mode cbreak, non bloquant) ---
        self._kbd_ok = sys.stdin.isatty()
        self._old_termios = None
        if self._kbd_ok:
            self._old_termios = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

        # --- timers ---
        self.create_timer(0.005, self._serial_poll)    # 200 Hz : lecture des pty
        self.create_timer(0.02, self._sim_step)        # 50 Hz : rampe + odométrie + acks
        self.create_timer(0.03, self._keyboard_poll)   # ~30 Hz : clavier

        sys.stdout.write(HELP)
        self.get_logger().info(f"match_sim prêt. pty: {LINK_MOTEUR} , {LINK_ACTION}")
        self.get_logger().info("Démarre maintenant le brain : bash Shell/Sim.sh (dans un autre terminal)")

    # ------------------------------------------------------------------ pty
    def _open_port(self, name, link):
        master, slave = pty.openpty()
        try:
            tty.setraw(slave)
        except Exception:
            pass
        slave_name = os.ttyname(slave)
        try:
            if os.path.islink(link) or os.path.exists(link):
                os.remove(link)
        except OSError:
            pass
        os.symlink(slave_name, link)
        os.set_blocking(master, False)
        os.close(slave)            # communication rouvrira l'esclave via le lien
        self._ports.append((name, master, link))

    def _send(self, port_idx, frame: str):
        try:
            os.write(self._ports[port_idx][1], frame.encode('utf-8'))
        except OSError:
            pass

    def _serial_poll(self):
        for idx, (_, master, _) in enumerate(self._ports):
            r, _, _ = select.select([master], [], [], 0)
            if not r:
                continue
            try:
                data = os.read(master, 4096)
            except OSError:
                continue
            if not data:
                continue
            self._buffers[idx] += data.decode(errors='ignore')
            self._extract(idx)

    def _extract(self, idx):
        buf = self._buffers[idx]
        while True:
            start = buf.find('[')
            if start == -1:
                buf = ""
                break
            end = buf.find(']', start)
            if end == -1:
                buf = buf[start:]
                break
            frame = buf[start:end + 1]
            buf = buf[end + 1:]
            self._on_frame(idx, frame)
        self._buffers[idx] = buf

    # --------------------------------------------------- STM32 virtuel : trames
    def _on_frame(self, idx, frame: str):
        inner = frame[1:-1]
        if len(inner) != 26:
            return
        if inner.startswith(LINK_PREFIX):
            self._send(idx, frame)          # echo : valide le link
            if not self._link_ok[idx]:
                self._link_ok[idx] = True
                self.get_logger().info(f"Link STM32 {self._ports[idx][0]} validé")
            return
        try:
            cmd = Command.decode(inner)
        except Exception:
            return
        ack = '[' + inner[:-1] + '1]'

        if self._manual:
            # Pas-à-pas : on met la commande en file et on attend la touche 'n'.
            # (dédup : une commande ALL est écrite sur les 2 ports -> 1 seule entrée)
            if not any(q[1] == inner for q in self._step_queue):
                self._step_queue.append((idx, inner, cmd, ack))
                self._info(f"[PAS-A-PAS] file={len(self._step_queue)} : {self._label(cmd)} — 'n' pour valider")
            return

        if cmd.com_type == ComType.MOTOR and cmd.type == Type.MOVE and cmd.subtype == SubType.COORDINATE_MOVE:
            self._start_rampe(idx, ack, tx=_sv(cmd, 0), ty=_sv(cmd, 1))
        elif cmd.com_type == ComType.MOTOR and cmd.type == Type.MOVE and cmd.subtype == SubType.ORIENTATION_MOVE:
            self._start_rampe(idx, ack, ttheta=_sv(cmd, 0))
        elif cmd.com_type == ComType.MOTOR and cmd.type == Type.UP_POS:
            self.x, self.y, self.theta = _sv(cmd, 0), _sv(cmd, 1), _sv(cmd, 2)
            self.get_logger().info(f"update_position -> pose=({self.x:.0f},{self.y:.0f},{self.theta:.0f})")
            self._pending.append((time.monotonic() + 0.05, idx, ack))
        elif cmd.com_type == ComType.MOTOR and cmd.type == Type.MOTOR and cmd.subtype == SubType.MOTOR_SPEED:
            # MS<x> : sélectionne un preset de vitesse (0=lent, 1=moyen, 2=rapide).
            self.vmax = MS_PRESETS.get(_sv(cmd, 0), MS_PRESETS[0])
            self.get_logger().info(f"MS{_sv(cmd, 0)} -> vmax = {self.vmax:.0f} mm/s")
            self._pending.append((time.monotonic() + INSTANT_ACK_DELAY, idx, ack))
        else:
            if cmd.type == Type.START:
                self.x, self.y, self.theta = _sv(cmd, 0), _sv(cmd, 1), _sv(cmd, 2)
            self._pending.append((time.monotonic() + INSTANT_ACK_DELAY, idx, ack))

    def _start_rampe(self, idx, ack, tx=None, ty=None, ttheta=None):
        # On enregistre seulement la cible ; la dynamique (accel/vmax/décel) est
        # intégrée pas à pas dans _sim_step (mouvement réaliste, pas linéaire).
        if ttheta is not None:
            self._rampe = dict(idx=idx, ack=ack, kind='th', tth=float(ttheta))
        else:
            self._rampe = dict(idx=idx, ack=ack, kind='xy', tx=float(tx), ty=float(ty))

    @staticmethod
    def _ang_err(target, cur):
        """Erreur angulaire normalisée dans [-180, 180] degrés."""
        return (target - cur + 180.0) % 360.0 - 180.0

    def _wmax(self):
        # Vitesse angulaire max liée à l'entraxe : ω = 2·vmax/entraxe (rad/s).
        return min(WMAX_CAP, math.degrees(2.0 * self.vmax / ENTRAX))

    def _turn_toward(self, target, dt):
        """Tourne la tête du robot vers `target` (deg) d'au plus _wmax()*dt."""
        e = self._ang_err(target, self.theta)
        max_step = self._wmax() * dt
        self.theta = target if abs(e) <= max_step else self.theta + math.copysign(max_step, e)

    def _on_opponent(self, msg: Polygon):
        # Vérité terrain de l'adversaire (placé par la GUI) -> sert à générer le /scan.
        if not msg.points:
            self._opp = None
        else:
            self._opp = (sum(p.x for p in msg.points) / len(msg.points),
                         sum(p.y for p in msg.points) / len(msg.points))

    def _on_general(self, msg: String):
        # A1/A0 émis par le vrai nœud lidar -> on bloque/débloque le déplacement.
        try:
            cmd = Command.decode(msg.data)
        except Exception:
            return
        if cmd.type == Type.LIDAR:
            blocked = (cmd.subtype == SubType.LIDAR_STOP)
            if blocked != self._lidar_blocked:
                self._lidar_blocked = blocked
                self.get_logger().info(f"Esquive lidar : {'STOP (A1)' if blocked else 'RUN (A0)'}")

    def _emit_scan(self):
        """Génère un /scan (LaserScan) où l'adversaire apparaît à son angle/distance
        relatifs, pour être traité par le VRAI nœud lidar (-> detected_robot + A1/A0)."""
        n = 360
        ranges = [float('inf')] * n
        inten = [0.0] * n
        if self._opp is not None:
            dx, dy = self._opp[0] - self.x, self._opp[1] - self.y
            dist = math.hypot(dx, dy)
            if dist < SCAN_MAX_MM:
                rel = (math.degrees(math.atan2(-dy, dx)) - self.theta) % 360.0  # 0 = devant (Y inversé)
                idx = int(round(rel)) % n
                for k in (-1, 0, 1):                  # petit amas (robustesse du groupage lidar)
                    j = (idx + k) % n
                    ranges[j] = dist / 1000.0         # mètres
                    inten[j] = 15.0                   # qualité attendue par lidar.py
        msg = LaserScan()
        msg.ranges = ranges
        msg.intensities = inten
        self.pub_scan.publish(msg)

    # ------------------------------------------------ dynamique + odométrie + acks
    def _move_step(self, dt):
        """Intègre le déplacement en cours avec un profil de vitesse réaliste."""
        r = self._rampe
        if r['kind'] == 'xy':
            dx, dy = r['tx'] - self.x, r['ty'] - self.y
            d = math.hypot(dx, dy)
            if d > ARRIVE_TOL:
                # Convention robot : 0=+X, +90=gauche (Y inversé, cf. firmware posY-=dY)
                self._turn_toward(math.degrees(math.atan2(-dy, dx)), dt)
            if self._lidar_blocked:
                self.v = max(0.0, self.v - ACCEL * dt)         # adversaire devant : on freine et on attend
            else:
                decel_d = self.v * self.v / (2 * ACCEL)        # distance pour s'arrêter
                if d <= decel_d:
                    self.v = max(0.0, self.v - ACCEL * dt)     # décélération
                else:
                    self.v = min(self.vmax, self.v + ACCEL * dt)  # accélération
            step = self.v * dt
            if not self._lidar_blocked and (step >= d or d < ARRIVE_TOL):   # arrivée (tol 15 mm)
                self.x, self.y, self.v = r['tx'], r['ty'], 0.0
                self._send(r['idx'], r['ack']); self._rampe = None
            elif d > 0.0:
                self.x += dx / d * step
                self.y += dy / d * step
        else:  # rotation 'th'
            e = self._ang_err(r['tth'], self.theta)
            if self._lidar_blocked:
                self.w = max(0.0, self.w - WACCEL * dt)        # adversaire devant : on stoppe aussi la rotation
            else:
                decel_a = self.w * self.w / (2 * WACCEL)
                if abs(e) <= decel_a:
                    self.w = max(0.0, self.w - WACCEL * dt)
                else:
                    self.w = min(self._wmax(), self.w + WACCEL * dt)
            step = self.w * dt
            if not self._lidar_blocked and step >= abs(e):    # arrivée
                self.theta, self.w = r['tth'], 0.0
                self._send(r['idx'], r['ack']); self._rampe = None
            elif step > 0.0:
                self.theta += math.copysign(step, e)

    def _sim_step(self):
        now = time.monotonic()
        dt = 0.0 if self._last_step is None else min(0.1, now - self._last_step)
        self._last_step = now

        if now - self._last_scan >= SCAN_PERIOD:
            self._last_scan = now
            self._emit_scan()
        if self._rampe is not None and dt > 0.0:
            self._move_step(dt)

        if self._pending:
            due = [p for p in self._pending if p[0] <= now]
            self._pending = [p for p in self._pending if p[0] > now]
            for _, idx, ack in due:
                self._send(idx, ack)

        if now - self._last_odom >= ODOM_PERIOD:
            self._last_odom = now
            self._emit_odometry()

        if self._opponent is not None and now - self._last_opp_pub >= 0.2:
            self._last_opp_pub = now
            self._publish_opponent()

        # Lancer : publication one-shot de tirette=1 (0.6 s après update_position)
        if self._go_at is not None and now >= self._go_at:
            self._go_at = None
            self.pub_tirette.publish(Int8(data=1))
            self._info("tirette=1 : match démarré")

    def _emit_odometry(self):
        c = Command("MO-1")          # MOTOR / ODOMETER : préfixe 10704
        c.value[0] = abs(int(self.x)); c.signed_value[0] = self.x < 0
        c.value[1] = abs(int(self.y)); c.signed_value[1] = self.y < 0
        c.value[2] = abs(int(self.theta)); c.signed_value[2] = self.theta < 0
        self._send(0, '[' + c.encode() + ']')     # odométrie = STM32 Moteur (index 0)

    def _publish_opponent(self):
        poly = Polygon()
        ox, oy = self._opponent
        for dx in (-60, 0, 60):
            for dy in (-60, 0, 60):
                p = Point32(); p.x = float(ox + dx); p.y = float(oy + dy); p.z = 0.0
                poly.points.append(p)
        self.pub_opponent.publish(poly)

    # ----------------------------------------------------------------- clavier
    def _keyboard_poll(self):
        if not self._kbd_ok:
            return
        while select.select([sys.stdin], [], [], 0)[0]:
            ch = sys.stdin.read(1)
            if not ch:
                break
            self._on_key(ch)

    def _on_key(self, ch):
        if ch in ('b', 'y'):
            self.color = 1 if ch == 'b' else 2
            self.pub_color.publish(Int8(data=self.color))
            self._info(f"Couleur = {'Bleu' if self.color == 1 else 'Jaune'}")
        elif ch in '01234567':
            self.zone = ch
            self.pub_ihm.publish(String(data=ch))
            self.pub_zone.publish(String(data="2:1:4:3:5:1:2:3"))   # zone_data par défaut
            self._info(f"Zone de départ = {ch}")
        elif ch == 'l':
            self._lancer()
        elif ch == ' ':
            new = 0 if self.tirette_val == 1 else 1
            self.pub_tirette.publish(Int8(data=new))
            self._info("Pause" if new == 0 else "Reprise")
        elif ch == 'e':
            self.pub_tirette.publish(Int8(data=2))
            self._info("Fin de match (tirette=2)")
        elif ch == 'o':
            if self._opponent is None:
                self._opponent = (1000, 1500)
                self._publish_opponent()
                self._info("Adversaire ON @ (1000,1500)")
            else:
                self._opponent = None
                self.pub_opponent.publish(Polygon())        # plus de points -> grille restaurée
                self._info("Adversaire OFF")
        elif ch == 'p':
            self._set_opponent_coords()
        elif ch == 'm':
            self._manual = not self._manual
            if not self._manual:
                self._drain_queue()
            self._info(f"Mode = {'PAS-A-PAS (n = valider chaque commande)' if self._manual else 'AUTO-ACK'}")
        elif ch == 'n':
            self._ack_one()
        elif ch == 'i':
            self._status()
        elif ch in ('?', 'h'):
            sys.stdout.write(HELP)
        elif ch == 'q':
            self._info("Arrêt du simulateur.")
            rclpy.shutdown()

    def _lancer(self):
        if self.color == 0:
            self._info("Choisis d'abord une couleur (b/y) puis une zone (0..7).")
            return
        # « Lancer » de l'IHM : update_position (angle négatif testé) puis tirette 0->1
        self.pub_update_pos.publish(Point(x=1000.0, y=1000.0, z=-90.0))
        self.pub_tirette.publish(Int8(data=0))              # charge zone_<n>
        self._info(f"Lancer : update_position(-90) + chargement zone_{self.zone} (Go dans 0.6 s)")
        self._go_at = time.monotonic() + 0.6                # tirette=1 one-shot (cf. _sim_step)

    # ------------------------------------------------------------ pas-à-pas
    def _label(self, cmd) -> str:
        v = cmd.value
        return f"{cmd.com_type.name}/{cmd.type.name}/{cmd.subtype.name} val={v[0]},{v[1]},{v[2]}"

    def _apply_instant(self, cmd):
        """Applique l'effet d'une commande sur la pose (validation pas-à-pas)."""
        if cmd.com_type == ComType.MOTOR and cmd.type == Type.MOVE and cmd.subtype == SubType.COORDINATE_MOVE:
            self.x, self.y = _sv(cmd, 0), _sv(cmd, 1)
        elif cmd.com_type == ComType.MOTOR and cmd.type == Type.MOVE and cmd.subtype == SubType.ORIENTATION_MOVE:
            self.theta = _sv(cmd, 0)
        elif (cmd.com_type == ComType.MOTOR and cmd.type == Type.UP_POS) or cmd.type == Type.START:
            self.x, self.y, self.theta = _sv(cmd, 0), _sv(cmd, 1), _sv(cmd, 2)

    def _send_ack(self, cmd, idx, ack):
        """Émet l'acquittement. Une commande globale (ALL) doit être validée par
        TOUS les ports (cf. _GENERAL_INSTRUCTION_VALIDATION de communication) ;
        les autres uniquement sur le port d'origine."""
        if cmd.com_type == ComType.ALL:
            for i in range(len(self._ports)):
                self._send(i, ack)
        else:
            self._send(idx, ack)

    def _ack_one(self):
        if not self._step_queue:
            self._info("Pas-à-pas : rien à valider")
            return
        idx, inner, cmd, ack = self._step_queue.pop(0)
        self._apply_instant(cmd)
        self._send_ack(cmd, idx, ack)
        self._info(f"[PAS-A-PAS] validé : {self._label(cmd)} -> "
                   f"pose=({self.x:.0f},{self.y:.0f},{self.theta:.0f})  (reste {len(self._step_queue)})")

    def _drain_queue(self):
        """Vide la file en attente (au retour en mode AUTO)."""
        while self._step_queue:
            idx, inner, cmd, ack = self._step_queue.pop(0)
            self._apply_instant(cmd)
            self._send_ack(cmd, idx, ack)

    def _set_opponent_coords(self):
        """Saisie clavier (en mode ligne) des coordonnées de l'adversaire."""
        if self._kbd_ok and self._old_termios is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old_termios)
        try:
            raw = input("\nCoordonnées adversaire 'x y' (Entrée vide = OFF) : ").strip()
        except (EOFError, KeyboardInterrupt):
            raw = ""
        finally:
            if self._kbd_ok:
                tty.setcbreak(sys.stdin.fileno())
        if not raw:
            self._opponent = None
            self.pub_opponent.publish(Polygon())
            self._info("Adversaire OFF")
            return
        try:
            parts = raw.replace(',', ' ').split()
            x, y = float(parts[0]), float(parts[1])
        except (ValueError, IndexError):
            self._info(f"Saisie invalide : '{raw}' (attendu : x y)")
            return
        self._opponent = (x, y)
        self._publish_opponent()
        self._info(f"Adversaire @ ({x:.0f}, {y:.0f})")

    # ----------------------------------------------------------------- divers
    def _info(self, msg):
        sys.stdout.write("\r>>> " + msg + "\n")
        sys.stdout.flush()

    def _status(self):
        self._info(
            f"pose=({self.x:.0f},{self.y:.0f},{self.theta:.0f})  "
            f"couleur={self.color}  zone={self.zone}  tirette={self.tirette_val}  "
            f"temps={self.match_time}  links={self._link_ok}  "
            f"rampe={'oui' if self._rampe else 'non'}  adversaire={self._opponent}  "
            f"mode={'PAS-A-PAS' if self._manual else 'auto'}  file={len(self._step_queue)}")

    def destroy_node(self):
        if self._kbd_ok and self._old_termios is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old_termios)
        for _, master, link in self._ports:
            try:
                os.close(master)
            except OSError:
                pass
            try:
                if os.path.islink(link):
                    os.remove(link)
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MatchSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
