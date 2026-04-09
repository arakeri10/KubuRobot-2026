from PIL import Image, ImageTk
import os
from .match.type_match.zones import creer_zones
from .match.choix_couleur import choix_couleur
from .template_tkinter import template
from .statut.get_statut import get_all_statuts, create_status_bar, update_status_bar


# WIDTH = 1000
# HEIGHT = 700
# =========================
# MENU DE DÉPART
# =========================

CHOIX_MENU = [
    ("Match", "red"),
    ("Option Lidar", "red"),
    ("Initialiser position initiale", "red"),
    ("Data", "red"),
    ("Quitter", "red"),
]

# =========================
# Création des boutons centrés
# =========================
def menu(canvas, fenetre):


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

def affichage_image(canvas):
    # Charger et redimensionner l'image
    image = Image.open("img/table.png")
    image = image.resize((WIDTH, HEIGHT), Image.LANCZOS)
    photo = ImageTk.PhotoImage(image)

    # Image de fond
    canvas.create_image(0, 0, anchor="nw", image=photo)
    canvas.image = photo
    return canvas

# =========================
# Actions des boutons
# =========================
def action_menu(nom, fenetre, canvas):

    if nom == "Match":
        print("Démarrage du match")

        # Supprime les boutons
        canvas.delete("all")

        # import ici afin de rompre le cycle circulaire

        choix_couleur(canvas, fenetre)

    elif nom == "Option Lidar":
        from .lidar.options_lidar import options_lidar
        options_lidar(canvas, fenetre)

    elif nom == "Initialiser position initiale":
        from .init_position.init_position import gui_recalage
        gui_recalage(canvas, fenetre)

    elif nom == "Data":
        from .data.data import gui_data
        gui_data(canvas, fenetre)

    elif nom == "Quitter":
        print("Fermeture de l'application")
        fenetre.destroy()
