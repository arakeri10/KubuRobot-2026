import tkinter as tk
import os

zone_active = None
sequence = []

btn_b = None
btn_y = None
label_compteur = None


def annuler_sequence():
    global zone_active
    if zone_active is not None:
        print("Séquence annulée")
        nettoyer_interface()


# =========================
# Démarrage d'une séquence
# =========================
def demarrer_sequence(nom_zone, fenetre):
    global zone_active, sequence, label_compteur

    # Si une autre séquence était en cours → annulation
    if zone_active is not None and zone_active != nom_zone:
        annuler_sequence()

    zone_active = nom_zone
    sequence = []

    afficher_boutons(fenetre)

    label_compteur = tk.Label(
        fenetre,
        text="Sélections restantes : 4",
        font=("Arial", 14, "bold")
    )
    label_compteur.place(x=420, y=510)



# =========================
# Boutons B / Y
# =========================
def afficher_boutons(fenetre):
    global btn_b, btn_y

    btn_b = tk.Button(
        fenetre, text="B", width=10, height=2,
        command=lambda: clic("B", fenetre)
    )

    btn_y = tk.Button(
        fenetre, text="Y", width=10, height=2,
        command=lambda: clic("Y", fenetre)
    )

    btn_b.place(x=400, y=550)
    btn_y.place(x=550, y=550)


# =========================
# Clic sur B ou Y
# =========================
def clic(couleur, fenetre):
    global sequence, label_compteur

    sequence.append(couleur)

    restant = 4 - len(sequence)
    label_compteur.config(
        text=f"Sélections restantes : {restant}"
    )

    if len(sequence) == 4:
        sauvegarder_sequence()
        nettoyer_interface()


# =========================
# Sauvegarde sans doublon
# =========================
def sauvegarder_sequence():
    lignes = []

    # Lire fichier existant
    if os.path.exists("combinaisons.txt"):
        with open("combinaisons.txt", "r") as f:
            lignes = f.readlines()

    # Supprimer ancienne ligne de la zone
    lignes = [
        ligne for ligne in lignes
        if not ligne.startswith(zone_active + " ")
    ]

    # Ajouter nouvelle ligne
    lignes.append(
        f"{zone_active} {' '.join(sequence)}\n"
    )

    # Réécriture complète
    with open("combinaisons.txt", "w") as f:
        f.writelines(lignes)


# =========================
# Nettoyage fin de séquence
# =========================
def nettoyer_interface():
    global btn_b, btn_y, label_compteur
    global zone_active, sequence

    btn_b.destroy()
    btn_y.destroy()
    label_compteur.destroy()

    zone_active = None
    sequence = []
