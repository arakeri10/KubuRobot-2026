from PIL import Image, ImageTk
from ..zones import creer_zones
# from .match.choix_couleur_equipe import choix_couleur

WIDTH = 1000
HEIGHT = 700

def affichage_image(canvas):
    # Charger et redimensionner l'image (chemin relatif)
    import os
    try:
        base = os.path.dirname(__file__)
        path = os.path.join(base, "..", "img", "table.png")
        path = os.path.normpath(path)
        image = Image.open(path)
    except Exception:
        return canvas

    image = image.resize((WIDTH, HEIGHT), Image.LANCZOS)
    photo = ImageTk.PhotoImage(image)

    canvas.create_image(0, 0, anchor="nw", image=photo)
    canvas.image = photo
    return canvas

# =========================
# Actions des boutons
# =========================
def action(fenetre, canvas):

    canvas = affichage_image(canvas)
    creer_zones(canvas, fenetre)
