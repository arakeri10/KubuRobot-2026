"""Stratégie SÉQUENTIELLE (cmd_txt) du robot CDR2026.

Réutilise la logique principale (match_engine.MatchEngine) et ne fournit que la
SOURCE des commandes : chargement/parsing des fichiers .txt de zone + logique
RELEASE (réordonnancement selon les couleurs de kaplas).
"""
import os

import rclpy
from std_msgs.msg import String, Int8

from match_engine.engine import MatchEngine
from match_engine.command import Command, Type, SubType
from cmd_txt.constants import TXT_DIR

HAND_POS = {SubType.FRONT: 1, SubType.REAR: 2, SubType.LEFT: 3, SubType.RIGHT: 4}
POMP_POS = {"0": "3", "1": "2", "2": "1", "3": "4"}
ZONE_GET = []


class cmd_txt(MatchEngine):

    NODE_NAME = 'cmd_txt'

    def __init__(self):
        super().__init__()
        # Recalage = recharger un plan txt nommé (spécifique à la stratégie séquentielle).
        self.recalage_subscriber = self.create_subscription(
            String, 'recalage_request', self.handle_recalage_request, 10)
        self.get_logger().info("cmd_txt prêt (stratégie séquentielle txt)")

    def load_match_plan(self):
        """Source séquentielle : charge le fichier de la zone de départ sélectionnée."""
        self.load_command(f"zone_{self.ihm_data}")

    def handle_recalage_request(self, msg: String):
        file_name = (msg.data or "").strip()
        if not file_name:
            self.get_logger().warning("Recalage demandé sans nom de fichier")
            return
        self.get_logger().info(f"Recalage demandé: {file_name}")
        self.load_command(file_name)

    def load_command(self, file_name: str):
        self.command_list.clear()
        ZONE_GET.clear()
        self.temporaire = -1
        zone_dir = "Blue" if self.color == 1 else "Yellow"
        files = os.path.join(TXT_DIR, "Zone", zone_dir, f"{file_name}.txt")
        if not os.path.exists(files):
            self.get_logger().error(f"Fichier de commandes introuvable: {files}")
            msg = Int8()
            msg.data = -1
            self.tirette_publisher.publish(msg)  # reset tirette to non sélectionnée
            return
        self.get_logger().info(f"Chargement des commandes depuis {file_name}")
        with open(files, 'r') as file:
            for line in file:

                if "#" in line:
                    if line.strip() == "# Temporaire":
                        self.temporaire = len(self.command_list)-1
                    line = line[:line.index("#")]
                command = line.strip()

                if not command:
                    self.get_logger().debug("Ligne videe ou commentée ignorée")
                    continue
                try:
                    if command.startswith("PR") and command[-2] == "5":
                        if len(command) > 4:
                            ZONE_GET.append(int(command[-1]))
                            self.get_logger().info(f"Zone à libérer ajoutée: {ZONE_GET[-1]}")
                    if command.startswith("PP") and command[-2] == "5":
                        for i in range(1, 4):
                            self.command_list.append(Command(f"PP{command[2]}{i}"))
                            self.command_list.append(Command("Y100"))
                        self.command_list.append(Command(f"PP{command[2]}{4}"))
                        continue
                    command = Command(command)
                    self.command_list.append(command)
                except ValueError as e:
                    self.get_logger().warning(f"Erreur lors du décodage de la commande '{command}': {e}")

        temp_lst = [data for data in self.command_list]
        for i, data in enumerate(self.command_list):
            if data.type == Type.RELEASE:
                if len(ZONE_GET) == 0:
                    # Debug: afficher l'état courant des couleurs de zones
                    self.get_logger().error("Aucune zone à libérer trouvée pour la commande de release")
                    self.get_logger().debug(f"Etat zone_color (par défaut si non reçu zone_data): {self.zone_color}")
                    continue
                idx = temp_lst.index(data)
                temp_lst.pop(idx)
                for pos, color in enumerate(self.zone_color[ZONE_GET[0]-1]):
                    if color == 3 or color == self.color:
                        temp_lst.insert(idx, Command(f"PR{HAND_POS[data.subtype]}{POMP_POS[str(pos)]}"))
                        idx += 1
                        self.temporaire += 1
                    else:
                        temp_lst.insert(self.temporaire, Command(f"PR{HAND_POS[data.subtype]}{POMP_POS[str(pos)]}"))
                        self.temporaire += 1

                ZONE_GET.pop(0)
        self.command_list.clear()
        self.command_list.extend(temp_lst)

        self.command_loaded = True
        self.get_logger().info(f"{len(self.command_list)} commandes chargées depuis {files}")
        self.current_command = self.command_list[0] if self.command_list else None
        self.display_commands()


def main(args=None):
    rclpy.init(args=args)
    cmd_node = cmd_txt()
    try:
        rclpy.spin(cmd_node)
    except KeyboardInterrupt:
        pass
    finally:
        cmd_node.get_logger().info("Arrêt de cmd_txt")
        cmd_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
