from PIL import Image, ImageTk
import os
import tkinter as tk
from ihm.constants import WIDTH, HEIGHT
from ..statut.get_statut import get_all_statuts, create_status_bar, update_status_bar

CHOIX_MENU = [
    ("Distance", "red"),
    ("Angle", "red"),
    ("Enregister", "red"),
    ("Quitter", "red"),
]


# =========================
# Création du layout avec 2 boutons + sliders, et 2 boutons carrés en bas
# =========================
def options_lidar(canvas, fenetre):

    image = Image.open(f"{os.getcwd()}/src/ihm/ihm/img/fonddecran.png")
    photo = ImageTk.PhotoImage(image)

    canvas.create_image(0, 0, anchor="nw", image=photo)
    canvas.image = photo
    create_status_bar(canvas)
    update_status_bar(canvas)
    largeur_fenetre = int(canvas["width"])
    hauteur_fenetre = int(canvas["height"])

    # Paramètres des boutons principaux
    largeur_bouton = 350
    hauteur_bouton = 60
    espace = 20

    # Positionnement pour les deux premiers boutons (Distance, Angle)
    y_top = 80
    for i, (nom, couleur) in enumerate(CHOIX_MENU[:2]):
        x1 = (largeur_fenetre - largeur_bouton) / 2
        y1 = y_top + i * (hauteur_bouton + espace + 60)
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

        canvas.tag_bind(rect, "<Button-1>", lambda e, n=nom: action_menu(n, fenetre, canvas))
        canvas.tag_bind(texte, "<Button-1>", lambda e, n=nom: action_menu(n, fenetre, canvas))

        # Slider sous chaque bouton
        scale_length = largeur_bouton - 40
        scale = tk.Scale(canvas.master, from_=0, to=100, orient=tk.HORIZONTAL, length=scale_length)
        # position du slider centré sous le bouton
        scale_x = (x1 + x2) / 2
        scale_y = y2 + 30
        canvas.create_window(scale_x, scale_y, window=scale)

        # conserver référence pour éviter garbage collection
        if nom == "Distance":
            canvas.distance_scale = scale
        else:
            canvas.angle_scale = scale

    # Boutons carrés en bas pour Enregister et Quitter
    square_size = 90
    margin_bottom = 30
    margin_side = 60
    y_bottom_top = hauteur_fenetre - margin_bottom - square_size

    # Enregister gauche
    ex1 = margin_side
    ey1 = y_bottom_top
    ex2 = ex1 + square_size
    ey2 = ey1 + square_size
    rect_save = canvas.create_rectangle(ex1, ey1, ex2, ey2, fill="green", outline="black", width=2)
    txt_save = canvas.create_text((ex1 + ex2) / 2, (ey1 + ey2) / 2, text="Enregister", fill="white", font=("Arial", 10, "bold"))
    canvas.tag_bind(rect_save, "<Button-1>", lambda e: action_menu("Enregister", fenetre, canvas))
    canvas.tag_bind(txt_save, "<Button-1>", lambda e: action_menu("Enregister", fenetre, canvas))

    # Quitter droit
    qx2 = largeur_fenetre - margin_side
    qx1 = qx2 - square_size
    qy1 = y_bottom_top
    qy2 = qy1 + square_size
    rect_quit = canvas.create_rectangle(qx1, qy1, qx2, qy2, fill="red", outline="black", width=2)
    txt_quit = canvas.create_text((qx1 + qx2) / 2, (qy1 + qy2) / 2, text="Quitter", fill="white", font=("Arial", 10, "bold"))
    canvas.tag_bind(rect_quit, "<Button-1>", lambda e: action_menu("Quitter", fenetre, canvas))
    canvas.tag_bind(txt_quit, "<Button-1>", lambda e: action_menu("Quitter", fenetre, canvas))

# =========================
# Actions des boutons
# =========================
def action_menu(nom, fenetre, canvas):

    if nom == "Distance":
        print("Bouton Distance cliqué")

    elif nom == "Angle":
        print("Bouton Angle cliqué")

    elif nom == "Enregister":
        print("Bouton Enregister cliqué")

    elif nom == "Quitter":
        #detruit les sliders
        if hasattr(canvas, 'distance_scale'):
            canvas.distance_scale.destroy()
        if hasattr(canvas, 'angle_scale'):
            canvas.angle_scale.destroy()
        from ihm.menu_depart import menu
        menu(canvas, fenetre)
