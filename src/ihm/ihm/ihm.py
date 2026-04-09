import tkinter as tk
from PIL import Image, ImageTk
import os
import rclpy
from rclpy.node import Node

from ihm.menu_depart import menu

from pubsub.ihm_pubsub import IHMPublisher
from pubsub.tirette_pubsub import TirettePublisher

from pubsub.odometry_pubsub import OdometrySubscriber
from pubsub.timer_pubsub import TimerSubscriber
from pubsub.tirette_pubsub import TiretteSubscriber
from pubsub.ihm_pubsub import IHMSubscriber
from pubsub.detected_robot_pubsub import DetectedRobotSubscriber

program_tirette = [-1, 0, 1]  
# -1: zone non sélectionnée
# 0: Zone selectionné, en attante du début du match
# 1: Match démarré
from ihm.constants import WIDTH, HEIGHT

class ROS2Data(Node):

    def __init__(self):
        super().__init__('ROS2Data')

        self.get_logger().info("Initialisation du nœud ROS2Data")

        # Récupération des paramètres
        self.declare_parameter("Starting", -1)
        self.zone = self.get_parameter('Starting').get_parameter_value().integer_value
        if self.zone is None:
            self.zone = 0
        self.get_logger().info(f"Zone de démarage du robot : {self.zone}")

        self.ihm_publisher = IHMPublisher()
        self.tirette_publisher = TirettePublisher()
        
        self.odometry_subscriber = OdometrySubscriber()
        self.timer_subscriber = TimerSubscriber()
        self.tirette_subscriber = TiretteSubscriber()
        self.ihm_subscriber = IHMSubscriber()
        self.detected_robot_subscriber = DetectedRobotSubscriber()

        if not os.environ.get('DISPLAY'):
            while self.ihm_subscriber.start.data != self.zone:
                self.ihm_publisher._publish(self.zone)
                rclpy.spin_once(self.ihm_subscriber, timeout_sec=0.00000001)
            
            self.get_logger().info(f"Zone de départ selectionnée : {self.ihm_subscriber.start.data}") 

class ROS2GUI(Node):
    def __init__(self):
        # Initialisation du Nœud ROS2
        super().__init__('ROS2GUI')

        self.get_logger().info("Initialisation de l'interface utilisateur ROS2GUI")

        # Initialisation de l'interface graphique Tkinter
        self.fenetre = tk.Tk()
        self.fenetre.title("IHM Robot")
        # self.fenetre.geometry(f"{WIDTH}x{HEIGHT}")
        self.fenetre.attributes("-fullscreen", True)


        #self.image = Image.open(f"{os.getcwd()}/src/ihm/ihm/img/table.png")
        #image = self.image.resize((WIDTH, HEIGHT), Image.LANCZOS)
        #self.photo = ImageTk.PhotoImage(image)

        self.canvas = tk.Canvas(self.fenetre, width=WIDTH, height=HEIGHT)
        self.canvas.pack()
        #self.canvas.create_image(0, 0, anchor="nw", image=self.photo)
        #self.canvas.image = self.photo
        menu(self.canvas, self.fenetre)
        #self.fenetre.mainloop()

        


def main(args=None):

    # Initialiser ROS2
    rclpy.init(args=args)

    # Créer l'interface utilisateur ROS2GUI avec les images de fond et à superposer
    if os.environ.get('DISPLAY'):
        ros2_gui = ROS2GUI()
        ros2_data = ROS2Data()
        ros2_data.get_logger().warning("Affichage graphique disponible, interface Tkinter activée.")
    else:
        ros2_data = ROS2Data()
        ros2_data.get_logger().warning("Pas d'affichage graphique, interface Tkinter désactivée.")

    bool_tirette = False
    rclpy.spin_once(ros2_data.ihm_subscriber, timeout_sec=0.00000001)

    while ros2_data.tirette_subscriber.tirette in program_tirette:
        rclpy.spin_once(ros2_data.ihm_subscriber, timeout_sec=0.00000001)
        rclpy.spin_once(ros2_data.tirette_subscriber, timeout_sec=0.00000001)
        if os.environ.get('DISPLAY'):
            ros2_gui.fenetre.update_idletasks()
            ros2_gui.fenetre.update()

    ros2_data.get_logger().info("Arrêt de l'interface utilisateur")
    ros2_data.destroy_node()
    if os.environ.get('DISPLAY'):
        ros2_gui.fenetre.destroy()
        ros2_gui.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()