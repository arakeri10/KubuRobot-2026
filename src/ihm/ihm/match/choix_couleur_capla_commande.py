from cmd_txt.Command import Command, ComType, Type
from pubsub.ihm_pubsub import IHMPublisher, IHMFeedbackSubscriber
import rclpy

# on envoie tout le tableau des couleurs
def envoyer_couleurs_capla(couleurs_tableau):
    ihm_publisher = IHMPublisher()
    ihm_feedback_subscriber = IHMFeedbackSubscriber()

    list_color: list[list[int]] = [[3, 3, 3, 3] for _ in range(10)]
    for keys, item in couleurs_tableau.items():
        list_color[int(keys[-1])-1] = [1 if color == "blue" else 2 if color == "yellow" else 0 for color in item]

    for color in list_color:
        cmd = Command(f"Z{color[0]}{color[1]}{color[2]}{color[3]}")
        ihm_publisher._publish(cmd.encode())
        while ihm_feedback_subscriber.start.data != cmd.feedback_command():
            rclpy.spin_once(ihm_feedback_subscriber)    
            