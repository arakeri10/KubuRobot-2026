def clear(app):
    app.canvas.delete("all")

def go_menu(app):
    from screens.menu_depart import afficher_menu
    clear(app)
    afficher_menu(app)

def go_choix_couleur(app):
    from screens.match.choix_couleur import afficher
    clear(app)
    afficher(app)

def go_choix_type_match(app):
    from screens.match.choix_type_match import afficher
    clear(app)
    afficher(app)

def go_match_libre(app):
    from screens.match.type_match.match_libre import afficher
    clear(app)
    afficher(app)