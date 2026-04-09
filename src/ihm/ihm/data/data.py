from PIL import Image, ImageTk
import os
from ihm.constants import WIDTH, HEIGHT
from ..statut.get_statut import get_all_statuts, create_status_bar, update_status_bar


CHOIX_MENU = [
    ("Dynamixel", "blue"),
    ("Moteur", "blue"),
    ("Lidar", "blue"),
    ("Nema", "blue"),
    ("Microswitch", "blue"),
    ("Quitter", "red"),
]



# =========================
# Création des boutons centrés
# =========================
def gui_data(canvas, fenetre):



    image = Image.open(f"{os.getcwd()}/src/ihm/ihm/img/fonddecran.png")
    photo = ImageTk.PhotoImage(image)

    canvas.create_image(0, 0, anchor="nw", image=photo)
    canvas.image = photo
    create_status_bar(canvas)
    update_status_bar(canvas)
    largeur_fenetre = int(canvas["width"])
    hauteur_fenetre = int(canvas["height"])

    largeur_bouton = 350
    hauteur_bouton = 60
    espace = 20

    hauteur_totale = len(CHOIX_MENU) * hauteur_bouton + (len(CHOIX_MENU) - 1) * espace
    y_depart = (hauteur_fenetre - hauteur_totale) / 2

    for i, (nom, couleur) in enumerate(CHOIX_MENU):

        x1 = (largeur_fenetre - largeur_bouton) / 2
        y1 = y_depart + i * (hauteur_bouton + espace)
        x2 = x1 + largeur_bouton
        y2 = y1 + hauteur_bouton

        rect = canvas.create_rectangle(
            x1, y1, x2, y2,
            fill=couleur,
            outline="black",
            width=2
        )

        texte = canvas.create_text(
            (x1 + x2) / 2,
            (y1 + y2) / 2,
            text=nom,
            fill="white",
            font=("Arial", 14, "bold")
        )

        canvas.tag_bind(rect, "<Button-1>",
                        lambda e, n=nom: action_menu(n, fenetre, canvas))

        canvas.tag_bind(texte, "<Button-1>",
                        lambda e, n=nom: action_menu(n, fenetre, canvas))

# =========================
# Actions des boutons
# =========================
def action_menu(nom, fenetre, canvas):

    if nom == "Dynamixel":
        print("Bouton Dynamixel cliqué")

    elif nom == "Moteur":
        print("Bouton Moteur cliqué")

    elif nom == "Lidar":
        print("Bouton Lidar cliqué")

    elif nom == "Nema":
        print("Bouton Nema cliqué")

    elif nom == "Microswitch":
        print("Bouton Microswitch cliqué")

    elif nom == "Quitter":
        from ihm.menu_depart import menu
        menu(canvas, fenetre)
