# =============================================================================
# écran de sélection d'équipe
# deux gros boutons sur la ligne du haut et "Retour" en bas
# =============================================================================


def choix_type_match(canvas, fenetre):
    """Affiche deux zones cliquables match libre/match strategie et un bouton retour.

    Le canevas est utilisé pour dessiner ; la logique de clic est
    gérée via des bindings sur les rectangles et le texte correspondant.
    """

    # efface ce qui était dessiné précédemment
    canvas.delete("all")

    w = int(canvas["width"])
    h = int(canvas["height"])

    # espace et dimensions
    margin = w * 0.05            # marge extérieure
    spacing = w * 0.05           # écart entre les deux grandes zones
    btn_w = (w - 2 * margin - spacing) / 2
    btn_h = h * 0.7              # hauteur raisonnable

    # coordonnées ``match libre`` (à gauche)
    lx1 = margin
    ly1 = margin
    lx2 = lx1 + btn_w
    ly2 = ly1 + btn_h

    # coordonnées ``match strategie`` (à droite, séparé par spacing)
    sx1 = lx2 + spacing
    sx2 = sx1 + btn_w
    sy1 = ly1
    sy2 = ly2

    # rectangle match libre
    create_button(canvas, lx1, ly1, lx2, ly2, "Match Libre", "green")

    # rectangle match strategie
    create_button(canvas, sx1, sy1, sx2, sy2, "Match Strategie", "green")

    # bouton Retour en bas, largeur réduite
    rx1 = w * 0.25
    ry1 = h - margin - 60
    rx2 = w * 0.75
    ry2 = h - margin
    create_button(canvas, rx1, ry1, rx2, ry2, "Retour", "red")


# helper utilitaire pour éviter duplication de code

def create_button(canvas, x1, y1, x2, y2, label, colour):
    rect = canvas.create_rectangle(
        x1, y1, x2, y2, fill=colour, outline="black", width=2
    )
    txt = canvas.create_text(
        (x1 + x2) / 2,
        (y1 + y2) / 2,
        text=label,
        fill="black",
        font=("Arial", 16, "bold")
    )
    # associe l'action au clic
    canvas.tag_bind(rect, "<Button-1>", lambda e, n=label: action_menu(n, canvas.master, canvas))
    canvas.tag_bind(txt,  "<Button-1>", lambda e, n=label: action_menu(n, canvas.master, canvas))



# =========================
# Actions des boutons
# =========================
def action_menu(nom, fenetre, canvas):

    if nom == "Match Libre":
        print("Match Libre sélectionné")
        canvas.delete("all")
        # afficher l'écran du match libre
        from .type_match.match_libre.match_libre import action
        action(fenetre, canvas)

    elif nom == "Match Strategie":
        print("Match Strategie sélectionné")
        canvas.delete("all")
        from .type_match.match_strategie.match_strategie import action
        action(fenetre, canvas)

    elif nom == "Retour":
        print("Retour au choix couleur")
        canvas.delete("all")
        from .choix_couleur import choix_couleur
        choix_couleur(canvas, fenetre)
        
      