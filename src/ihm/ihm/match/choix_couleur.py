# =============================================================================
# écran de sélection d'équipe
# deux gros boutons sur la ligne du haut et "Retour" en bas
# =============================================================================
from PIL import Image, ImageTk
import os
from ihm.constants import WIDTH, HEIGHT
from ..statut.get_statut import get_all_statuts, create_status_bar, update_status_bar

def choix_couleur(canvas, fenetre):
    """Affiche deux zones cliquables bleue/jaune et un bouton retour.

    Le canevas est utilisé pour dessiner ; la logique de clic est
    gérée via des bindings sur les rectangles et le texte correspondant.
    """

    # efface ce qui était dessiné précédemment
    canvas.delete("all")

    image = Image.open(f"{os.getcwd()}/src/ihm/ihm/img/fonddecran.png")
    photo = ImageTk.PhotoImage(image)

    canvas.create_image(0, 0, anchor="nw", image=photo)
    canvas.image = photo
    create_status_bar(canvas)
    update_status_bar(canvas)
    w = int(canvas["width"])
    h = int(canvas["height"])

    # espace et dimensions
    margin = w * 0.05            # marge extérieure
    spacing = w * 0.05           # écart entre les deux grandes zones
    btn_w = (w - 2 * margin - spacing) / 2
    btn_h = h * 0.7              # hauteur raisonnable

    # coordonnées ``Bleu`` (à gauche)
    bx1 = margin
    by1 = margin
    bx2 = bx1 + btn_w
    by2 = by1 + btn_h

    # coordonnées ``Jaune`` (à droite, séparé par spacing)
    yx1 = bx2 + spacing
    yx2 = yx1 + btn_w
    yy1 = by1
    yy2 = by2

    # rectangle bleu
    create_button(canvas, bx1, by1, bx2, by2, "Bleu", "blue")

    # rectangle jaune
    create_button(canvas, yx1, yy1, yx2, yy2, "Jaune", "yellow")

    # bouton Retour en bas, largeur réduite
    rx1 = w * 0.25
    ry1 = h - margin - 60
    rx2 = w * 0.75
    ry2 = h - margin
    create_button(canvas, rx1, ry1, rx2, ry2, "Retour", "red")


# helper utilitaire pour éviter duplication de code

def create_button(canvas, x1, y1, x2, y2, label, colour):
    rect = canvas.create_rectangle(
        x1, y1, x2, y2, fill=colour, stipple="gray75", outline="black", width=2
    )
    txt = canvas.create_text(
        (x1 + x2) / 2,
        (y1 + y2) / 2,
        text=label,
        fill="white",
        
        font=("Arial", 16, "bold")
    )
    # associe l'action au clic
    canvas.tag_bind(rect, "<Button-1>", lambda e, n=label: action_menu(n, canvas.master, canvas))
    canvas.tag_bind(txt,  "<Button-1>", lambda e, n=label: action_menu(n, canvas.master, canvas))



# =========================
# Actions des boutons
# =========================
def action_menu(nom, fenetre, canvas):

    if nom == "Bleu":
        print("Equipe Bleue sélectionnée")
        canvas.delete("all")
        # passer à l'écran suivant en important localement
        # from .choix_type_match import choix_type_match
        # choix_type_match(canvas, fenetre)
        from .choix_couleur_capla import choix_couleur_capla
        choix_couleur_capla(canvas, fenetre)

    elif nom == "Jaune":
        print("Equipe Jaune sélectionnée")
        canvas.delete("all")
        # from .choix_type_match import choix_type_match
        # choix_type_match(canvas, fenetre)
        from .choix_couleur_capla import choix_couleur_capla
        choix_couleur_capla(canvas, fenetre)

    elif nom == "Retour":
        print("Retour au menu principal")
        canvas.delete("all")
        # lazy import to avoid circular dependency
        from ..menu_depart import menu
        menu(canvas, fenetre)
