"""Nœud cmd_auto : stratégie AUTONOME du robot CDR2026.

Réutilise la logique principale partagée (match_engine.MatchEngine : envoi série,
feedbacks, enchaînement de la command_list, reroute lidar/A*, retour-zone) en la
SOUS-CLASSANT — au même titre que cmd_txt (ce sont des stratégies frères) — et
remplace la source « fichier txt séquentiel » par un cerveau décisionnel
(decision.DecisionMaker) qui choisit les objectifs et ajoute lui-même les
commandes dans la liste.

cmd_auto est une ALTERNATIVE à cmd_txt (on lance l'un OU l'autre selon la
stratégie voulue) — c'est le rôle du futur nœud « cerveau » de choisir.
"""
import rclpy
from std_msgs.msg import String

from match_engine.engine import MatchEngine as _Engine
from match_engine.command import Command

from cmd_auto.decision import DecisionMaker, MatchState, RecoveryZone, DepositZone

try:
    from cdr_config import CONFIG
except ImportError:
    CONFIG = None   # config/ hors du PYTHONPATH (lancement hors scripts) -> aucune zone


class cmd_auto(_Engine):
    NODE_NAME = "cmd_auto"

    def __init__(self):
        super().__init__()
        rob = (CONFIG or {}).get("robot", {})
        self.brain = DecisionMaker(
            half_width_mm=rob.get("chassis_width_mm", 220) / 2,
            half_length_mm=rob.get("chassis_length_mm", 330) / 2,
            clearance_mm=rob.get("zone_clearance_mm", 15),
            # Sans cette marge (= l'instant du retour-zone), le cerveau re-décidait
            # un objectif quand la séquence back_to_zone se terminait (liste vide
            # -> all_commands_executed -> decide) et le robot QUITTAIT la zone
            # d'arrivée dans les dernières secondes du match.
            return_margin_s=(CONFIG or {}).get("match", {}).get("time_back_to_zone_s", 7),
        )
        # Recalage mid-match à la demande : cmd_txt le gère par fichier ; cmd_auto insère
        # la séquence de recalage de la config en tête de la liste, puis reprend la stratégie.
        self.recalage_subscriber = self.create_subscription(
            String, 'recalage_request', self.handle_recalage_request, 10)
        self.get_logger().info("cmd_auto (décisionnel) prêt")

    def handle_recalage_request(self, msg):
        seqs = (CONFIG or {}).get("recalage", {}).get("sequence", {})
        key = "blue" if self.color == 1 else "yellow" if self.color == 2 else None
        cmds = []
        for raw in (seqs.get(key, []) if key else []):
            try:
                cmds.append(Command(raw))
            except ValueError as exc:
                self.get_logger().warning(f"cmd_auto recalage: commande invalide '{raw}': {exc}")
        if cmds:
            self.command_list[:0] = cmds          # insère en tête, reprise de la stratégie ensuite
            self.current_command = self.command_list[0]
            self.last_sended_command = None
            self.get_logger().info(f"cmd_auto: recalage mid-match ({len(cmds)} commande(s))")
        else:
            self.get_logger().warning("cmd_auto: recalage demandé mais aucune séquence en config")

    # ── État monde -> état de décision ──────────────────────────────────────
    def _zone_colors(self, zone_id: int) -> list[int]:
        """Couleurs des 4 kaplas de la zone, depuis zone_color (id zone -> index id-1, comme cmd_txt).

        Avant réception de zone_data, zone_color vaut [3,3,3,3] -> dépose tout (couleur inconnue).
        """
        idx = zone_id - 1
        if 0 <= idx < len(self.zone_color):
            return list(self.zone_color[idx])
        return [3, 3, 3, 3]

    def _state(self) -> MatchState:
        cfg = CONFIG or {}
        recovery = [
            RecoveryZone(id=int(z["id"]), edge_x=float(z["x"]), edge_y=float(z["y"]),
                         cx=float(z["cx"]), cy=float(z["cy"]),
                         colors=self._zone_colors(int(z["id"])))
            for z in cfg.get("zones", [])
        ]
        deposit = [
            DepositZone(id=int(d["id"]), x=float(d["x"]), y=float(d["y"]))
            for d in cfg.get("zones_depot", [])
        ]
        return MatchState(
            color=self.color,
            robot_x=self.odometry.x,
            robot_y=self.odometry.y,
            time_left=self.time,
            recovery=recovery,
            deposit=deposit,
            opponent_points=[(p.x, p.y) for p in self.detected_robot.points],
        )

    def _decide_into_list(self) -> bool:
        """Demande la suite au cerveau et l'ajoute à command_list. Renvoie True si non vide."""
        decided = self.brain.decide(self._state())
        for raw in decided:
            try:
                self.command_list.append(Command(raw))
            except ValueError as exc:
                self.get_logger().warning(f"cmd_auto: commande décidée invalide '{raw}': {exc}")
        if decided:
            self.get_logger().info(f"cmd_auto: {len(decided)} commande(s) décidée(s): {decided}")
        return bool(self.command_list)

    # ── Surcharges des points d'extension du moteur ─────────────────────────
    def load_match_plan(self):
        """Source autonome : on décide la séquence initiale (pas de fichier txt)."""
        self.command_list.clear()
        self.brain.reset()
        self._decide_into_list()
        self.command_loaded = True
        self.current_command = self.command_list[0] if self.command_list else None

    def all_commands_executed(self):
        """Au lieu de s'arrêter quand la liste est vide : on re-décide la suite."""
        if self._decide_into_list():
            self.current_command = self.command_list[0]
            self.get_logger().info("cmd_auto: nouvel objectif décidé")
        else:
            super().all_commands_executed()

    def match_loop(self):
        # Si le plan initial était vide (ex. temps inconnu au chargement : le timer
        # publie avant qu'on soit abonné), on re-décide dès qu'on est idle en match —
        # le temps réel arrive à la 1re seconde du compte à rebours.
        if self.current_command is None and not self.paused:
            if self._decide_into_list():
                self.current_command = self.command_list[0]
                self.last_sended_command = None
                self.get_logger().info("cmd_auto: décision (reprise depuis l'état idle)")
        super().match_loop()


def main(args=None):
    rclpy.init(args=args)
    node = cmd_auto()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Arrêt de cmd_auto")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
