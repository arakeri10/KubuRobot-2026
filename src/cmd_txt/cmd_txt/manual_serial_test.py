#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# Import local pour lancement direct avec python3.
# Command.py doit être dans le même dossier que ce script.
from Command import Command, ComType


# =============================================================================
# CONFIGURATION PAR DÉFAUT
# =============================================================================

DEFAULT_PID_DISTANCE_P = 10
DEFAULT_PID_DISTANCE_I = 0
DEFAULT_PID_DISTANCE_D = 1000

DEFAULT_PID_ANGLE_P = 11
DEFAULT_PID_ANGLE_I = 0
DEFAULT_PID_ANGLE_D = 750
DEFAULT_MANUAL_DISTANCE = 200
DEFAULT_MANUAL_ANGLE = 30

DEFAULT_FEEDBACK_TIMEOUT = 1.0


class ManualSerialTester(Node):
    def __init__(self):
        super().__init__("manual_serial_tester")

        # ---------------------------------------------------------------------
        # Publishers vers les cartes
        # ---------------------------------------------------------------------
        self.motor_pub = self.create_publisher(String, "instruction_motor", 10)
        self.action_pub = self.create_publisher(String, "instruction_action", 10)
        self.dynamixel_pub = self.create_publisher(String, "instruction_dynamixel", 10)
        self.sensor_pub = self.create_publisher(String, "instruction_sensor", 10)
        self.general_pub = self.create_publisher(String, "instruction_general", 10)
        self.path_pub = self.create_publisher(String, "path_request", 10)

        # ---------------------------------------------------------------------
        # Subscribers feedbacks
        # ---------------------------------------------------------------------
        self.create_subscription(String, "motor_feedback", self.handle_motor_feedback, 10)
        self.create_subscription(String, "action_feedback", self.handle_action_feedback, 10)
        self.create_subscription(String, "dynamixel_feedback", self.handle_dynamixel_feedback, 10)
        self.create_subscription(String, "sensor_feedback", self.handle_sensor_feedback, 10)
        self.create_subscription(String, "general_feedback", self.handle_general_feedback, 10)

        self.last_feedbacks = {
            "motor": None,
            "action": None,
            "dynamixel": None,
            "sensor": None,
            "general": None,
        }

        self.feedback_history = []
        self.pid_already_sent = False

        self.get_logger().info("Manual serial tester prêt.")

    # -------------------------------------------------------------------------
    # Feedback callbacks
    # -------------------------------------------------------------------------

    def _store_feedback(self, source: str, data: str):
        self.last_feedbacks[source] = data
        self.feedback_history.append((time.strftime("%H:%M:%S"), source, data))

        if len(self.feedback_history) > 50:
            self.feedback_history.pop(0)

        print(f"\n[FEEDBACK {source.upper()}] {data}")

    def handle_motor_feedback(self, msg: String):
        self._store_feedback("motor", msg.data)

    def handle_action_feedback(self, msg: String):
        self._store_feedback("action", msg.data)

    def handle_dynamixel_feedback(self, msg: String):
        self._store_feedback("dynamixel", msg.data)

    def handle_sensor_feedback(self, msg: String):
        self._store_feedback("sensor", msg.data)

    def handle_general_feedback(self, msg: String):
        self._store_feedback("general", msg.data)

    # -------------------------------------------------------------------------
    # ROS helpers
    # -------------------------------------------------------------------------

    def spin_some(self, duration_sec: float = 0.2):
        """
        Traite les callbacks ROS pendant duration_sec secondes.
        Cela évite d'utiliser rclpy.spin() dans un thread permanent.
        """
        start = time.monotonic()

        while rclpy.ok() and time.monotonic() - start < duration_sec:
            rclpy.spin_once(self, timeout_sec=0.02)

    def get_topic_for_com_type(self, com_type: ComType):
        if com_type == ComType.MOTOR:
            return "instruction_motor", self.motor_pub

        if com_type == ComType.ACTION:
            return "instruction_action", self.action_pub

        if com_type == ComType.DYNAMIXEL:
            return "instruction_dynamixel", self.dynamixel_pub

        if com_type == ComType.SENSOR:
            return "instruction_sensor", self.sensor_pub

        if com_type == ComType.ALL:
            return "instruction_general", self.general_pub

        if com_type == ComType.PREDICT_PATH:
            return "path_request", self.path_pub

        return None, None

    def send_raw_encoded(self, encoded: str, com_type: ComType) -> bool:
        topic, publisher = self.get_topic_for_com_type(com_type)

        if publisher is None:
            print("[WARN] Commande non envoyée : ComType.NONE ou inconnu.")
            return False

        msg = String()
        msg.data = encoded
        publisher.publish(msg)

        print(f"[SEND] topic={topic}")
        print(f"[SEND] encoded={encoded}")

        # Laisse le temps à ROS de traiter la publication.
        self.spin_some(0.05)

        return True

    def wait_feedback(
        self,
        expected_feedback: str,
        timeout_sec: float = DEFAULT_FEEDBACK_TIMEOUT,
    ) -> bool:
        """
        Attend le feedback exact attendu.
        Exemple attendu : [50010000000000000000000001]
        """
        print(f"[WAIT] Feedback attendu pendant {timeout_sec:.1f}s : {expected_feedback}")

        start = time.monotonic()

        while rclpy.ok() and time.monotonic() - start < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.02)

            for source, feedback in self.last_feedbacks.items():
                if feedback == expected_feedback:
                    print(f"[OK] Feedback reçu sur {source}: {feedback}")
                    return True

        print("[WARN] Aucun feedback attendu reçu.")
        return False

    # -------------------------------------------------------------------------
    # Command sending
    # -------------------------------------------------------------------------

    def send_command_text(
        self,
        command_text: str,
        wait_feedback: bool = True,
        feedback_timeout: float = DEFAULT_FEEDBACK_TIMEOUT,
    ) -> bool:
        command_text = command_text.strip()

        if not command_text:
            print("[WARN] Commande vide.")
            return False

        try:
            command = Command(command_text)
        except Exception as e:
            print(f"[ERROR] Commande invalide : {e}")
            return False

        encoded = command.encode()
        expected_feedback = command.feedback_command()

        print("\n--- Commande décodée ---")
        print(f"Texte            : {command_text}")
        print(command)
        print(f"Encoded          : {encoded}")
        print(f"Feedback attendu : {expected_feedback}")

        sent = self.send_raw_encoded(encoded, command.com_type)

        if sent and wait_feedback:
            return self.wait_feedback(expected_feedback, timeout_sec=feedback_timeout)

        return sent

    def send_update_position(self):
        x = ask_int("X actuel > ")
        y = ask_int("Y actuel > ")
        orientation = ask_int("Orientation actuelle > ")

        command = Command.get_update_position_command(x, y, orientation)
        encoded = command.encode()
        expected_feedback = command.feedback_command()

        print("\n--- Commande update position ---")
        print(command)
        print(f"Encoded          : {encoded}")
        print(f"Feedback attendu : {expected_feedback}")

        sent = self.send_raw_encoded(encoded, command.com_type)

        if sent:
            self.wait_feedback(expected_feedback, timeout_sec=DEFAULT_FEEDBACK_TIMEOUT)

    # -------------------------------------------------------------------------
    # PID helpers
    # -------------------------------------------------------------------------

    def send_pid_values(
        self,
        distance_p: int,
        distance_i: int,
        distance_d: int,
        angle_p: int,
        angle_i: int,
        angle_d: int,
    ):
        print("\n--- Envoi PID moteur ---")

        ok_distance = self.send_command_text(
            f"MAD;{distance_p};{distance_i};{distance_d}",
            wait_feedback=True,
        )

        ok_angle = self.send_command_text(
            f"MAO;{angle_p};{angle_i};{angle_d}",
            wait_feedback=True,
        )

        self.pid_already_sent = ok_distance and ok_angle

        if self.pid_already_sent:
            print("[OK] PID distance et angle envoyés avec feedback.")
        else:
            print("[WARN] PID envoyés, mais un ou plusieurs feedbacks sont manquants.")

    def send_default_pid(self, ask_values: bool = True):
        print("\n--- PID moteur ---")

        if ask_values:
            distance_p = ask_int(
                f"PID distance P, défaut {DEFAULT_PID_DISTANCE_P} > ",
                default=DEFAULT_PID_DISTANCE_P,
            )
            distance_i = ask_int(
                f"PID distance I, défaut {DEFAULT_PID_DISTANCE_I} > ",
                default=DEFAULT_PID_DISTANCE_I,
            )
            distance_d = ask_int(
                f"PID distance D, défaut {DEFAULT_PID_DISTANCE_D} > ",
                default=DEFAULT_PID_DISTANCE_D,
            )

            angle_p = ask_int(
                f"PID angle P, défaut {DEFAULT_PID_ANGLE_P} > ",
                default=DEFAULT_PID_ANGLE_P,
            )
            angle_i = ask_int(
                f"PID angle I, défaut {DEFAULT_PID_ANGLE_I} > ",
                default=DEFAULT_PID_ANGLE_I,
            )
            angle_d = ask_int(
                f"PID angle D, défaut {DEFAULT_PID_ANGLE_D} > ",
                default=DEFAULT_PID_ANGLE_D,
            )
        else:
            distance_p = DEFAULT_PID_DISTANCE_P
            distance_i = DEFAULT_PID_DISTANCE_I
            distance_d = DEFAULT_PID_DISTANCE_D

            angle_p = DEFAULT_PID_ANGLE_P
            angle_i = DEFAULT_PID_ANGLE_I
            angle_d = DEFAULT_PID_ANGLE_D

        self.send_pid_values(
            distance_p,
            distance_i,
            distance_d,
            angle_p,
            angle_i,
            angle_d,
        )

    def ensure_pid_before_motion(self):
        if self.pid_already_sent:
            return

        print("\n[INFO] Les PID n'ont pas encore été envoyés dans cette session.")
        should_send = ask_yes_no(
            "Envoyer les PID par défaut avant le mouvement ?",
            default=True,
        )

        if should_send:
            self.send_default_pid(ask_values=False)
        else:
            print("[WARN] Mouvement envoyé sans initialisation PID dans ce script.")

    # -------------------------------------------------------------------------
    # Manual motion helpers
    # -------------------------------------------------------------------------

    def manual_coordinate_move(self):
        self.ensure_pid_before_motion()

        x = ask_int("X > ")
        y = ask_int("Y > ")

        self.send_command_text(f"C;X{x};Y{y}")

    def manual_orientation_move(self):
        self.ensure_pid_before_motion()

        angle = ask_int("Angle orientation > ")

        self.send_command_text(f"O;{angle}")

    def small_forward(self):
        self.ensure_pid_before_motion()

        distance = ask_int(
            f"Distance X à envoyer, défaut {DEFAULT_MANUAL_DISTANCE} > ",
            default=DEFAULT_MANUAL_DISTANCE,
        )

        self.send_command_text(f"C;X{distance};Y0")

    def small_rotation(self):
        self.ensure_pid_before_motion()

        angle = ask_int(
            f"Angle à envoyer, défaut {DEFAULT_MANUAL_ANGLE} > ",
            default=DEFAULT_MANUAL_ANGLE,
        )

        self.send_command_text(f"O;{angle}")

    # -------------------------------------------------------------------------
    # Display
    # -------------------------------------------------------------------------

    def print_last_feedbacks(self):
        print("\n--- Derniers feedbacks reçus ---")
        for key, value in self.last_feedbacks.items():
            print(f"{key:10s}: {value}")

    def print_feedback_history(self):
        print("\n--- Historique feedbacks ---")

        if not self.feedback_history:
            print("Aucun feedback reçu.")
            return

        for hour, source, data in self.feedback_history:
            print(f"{hour} | {source:10s} | {data}")


# =============================================================================
# Console helpers
# =============================================================================

def ask_int(prompt: str, default: int | None = None) -> int:
    while True:
        raw = input(prompt).strip()

        if raw == "" and default is not None:
            return default

        try:
            return int(raw)
        except ValueError:
            print("Entrée invalide, il faut un nombre entier.")


def ask_yes_no(prompt: str, default: bool = False) -> bool:
    suffix = " [O/n] " if default else " [o/N] "

    raw = input(prompt + suffix).strip().lower()

    if raw == "":
        return default

    return raw in ("o", "oui", "y", "yes")


def print_menu():
    print("\n==============================")
    print(" TEST MANUEL CARTES ROBOT")
    print("==============================")
    print("1  - Envoyer une commande libre")
    print("2  - Déplacement coordonnée C;X;Y")
    print("3  - Rotation orientation O;angle")
    print("4  - Vitesse moteur MS")
    print("5  - Direction moteur MD")
    print("6  - Unlock wheels U")
    print("7  - Stop général F")
    print("8  - Reset général R")
    print("9  - Start position S;X;Y;O")
    print("10 - Pompe PP")
    print("11 - Release PR")
    print("12 - NEMA N")
    print("13 - Dynamixel routine D")
    print("14 - Lidar resume A0")
    print("15 - Lidar stop A1")
    print("16 - Debug général I")
    print("17 - Link général L")
    print("18 - Update position odométrie")
    print("19 - Afficher derniers feedbacks")
    print("20 - Afficher historique feedbacks")
    print("21 - Petite avance manuelle")
    print("22 - Petite rotation manuelle")
    print("23 - Envoyer PID moteur")
    print("24 - Envoyer PID moteur par défaut")
    print("25 - Séquence simple: PID défaut + Unlock + petite avance")
    print("0  - Quitter")
    print("==============================")


def console_loop(node: ManualSerialTester):
    while rclpy.ok():
        # Traite les éventuels feedbacks arrivés avant l'affichage du menu.
        node.spin_some(0.05)

        print_menu()
        choice = input("Choix > ").strip()

        if choice == "0":
            print("Arrêt demandé.")
            break

        elif choice == "1":
            cmd = input("Commande texte à envoyer > ")
            node.send_command_text(cmd)

        elif choice == "2":
            node.manual_coordinate_move()

        elif choice == "3":
            node.manual_orientation_move()

        elif choice == "4":
            speed = ask_int("Vitesse moteur > ")
            node.send_command_text(f"MS{speed}")

        elif choice == "5":
            direction = ask_int("Direction moteur > ")
            node.send_command_text(f"MD{direction}")

        elif choice == "6":
            node.send_command_text("U")

        elif choice == "7":
            node.send_command_text("F")

        elif choice == "8":
            node.send_command_text("R")

        elif choice == "9":
            x = ask_int("X initial > ")
            y = ask_int("Y initial > ")
            orientation = ask_int("Orientation initiale > ")
            node.send_command_text(f"S;X{x};Y{y};O{orientation}")

        elif choice == "10":
            print("Position : 1=FRONT, 2=REAR, 3=LEFT, 4=RIGHT")
            pos = ask_int("Position > ")
            pump = ask_int("Pompe > ")
            node.send_command_text(f"PP{pos}{pump}")

        elif choice == "11":
            print("Position : 1=FRONT, 2=REAR, 3=LEFT, 4=RIGHT")
            pos = ask_int("Position > ")
            pump = ask_int("Pompe > ")
            node.send_command_text(f"PR{pos}{pump}")

        elif choice == "12":
            value = ask_int("Valeur NEMA > ")
            node.send_command_text(f"N{value}")

        elif choice == "13":
            routine = ask_int("Numéro routine Dynamixel > ")
            node.send_command_text(f"D{routine}")

        elif choice == "14":
            node.send_command_text("A0")

        elif choice == "15":
            node.send_command_text("A1")

        elif choice == "16":
            node.send_command_text("I")

        elif choice == "17":
            node.send_command_text("L")

        elif choice == "18":
            node.send_update_position()

        elif choice == "19":
            node.print_last_feedbacks()

        elif choice == "20":
            node.print_feedback_history()

        elif choice == "21":
            node.small_forward()

        elif choice == "22":
            node.small_rotation()

        elif choice == "23":
            node.send_default_pid(ask_values=True)

        elif choice == "24":
            node.send_default_pid(ask_values=False)

        elif choice == "25":
            print("\n--- Séquence simple ---")
            node.send_default_pid(ask_values=False)
            node.send_command_text("U")
            node.small_forward()

        else:
            print("Choix invalide.")

        # Traite les feedbacks arrivés juste après l'action.
        node.spin_some(0.1)


def main(args=None):
    rclpy.init(args=args)

    node = ManualSerialTester()

    try:
        console_loop(node)
    except KeyboardInterrupt:
        print("\nCtrl+C reçu, arrêt.")
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()