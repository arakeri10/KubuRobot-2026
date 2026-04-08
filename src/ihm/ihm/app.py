class App:
    def __init__(self, fenetre, canvas):
        self.fenetre = fenetre
        self.canvas = canvas

        # Etat global
        self.couleur = None
        self.type_match = None
        self.sequence_zones = []
        self.sequence_caisse = []
        self.strategie = None

        self.robot_x = 0
        self.robot_y = 0
        self.robot_angle = 0

        self.options = {
            "robot_adverse": False,
            "deplacement": True,
            "timer": True,
            "pause": False
        }