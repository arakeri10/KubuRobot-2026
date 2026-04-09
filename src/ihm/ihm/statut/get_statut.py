"""Placeholder status functions for the IHM (no ROS here).

Chaque fonction retourne pour l'instant la chaîne "statut".
Ces fonctions seront appelées ensuite depuis le Tkinter.
"""

import tkinter as tk
from PIL import Image, ImageTk
import os

__all__ = [
    "get_statut_commande",
    "get_statut_capteurs",
    "get_statut_dynamixel",
    "get_statut_ihm",
    "get_statut_timer",
    "get_all_statuts",
]


def get_statut_commande() -> str:
    """Statut du noeud de commande (placeholder)."""
    return "statut"


def get_statut_capteurs() -> str:
    """Statut des capteurs / acquisition (placeholder)."""
    return "statut"


def get_statut_dynamixel() -> str:
    """Statut des servomoteurs Dynamixel (placeholder)."""
    return "statut"


def get_statut_ihm() -> str:
    """Statut de l'interface utilisateur (placeholder)."""
    return "statut"


def get_statut_timer() -> str:
    """Statut du timer / boucle (placeholder)."""
    return "statut"


def get_all_statuts() -> dict:
    """Retourne un dict avec les 5 statuts.

    Exemples de clés: 'commande', 'capteurs', 'dynamixel', 'ihm', 'timer'.
    """
    return {
        "commande": get_statut_commande(),
        "capteurs": get_statut_capteurs(),
        "dynamixel": get_statut_dynamixel(),
        "ihm": get_statut_ihm(),
        "timer": get_statut_timer(),
    }


def create_status_bar(canvas):
    """Crée la barre de statuts en haut du canvas.

    Stocke les ids de texte dans `canvas.status_texts` pour mises à jour.
    """
    if hasattr(canvas, "status_texts"):
        return

    width = int(canvas["width"])
    bar_height = 30
    canvas.create_rectangle(0, 0, width, bar_height, fill="#2f2f2f", outline="")

    labels = [
        ("commande", "Cmd"),
        ("capteurs", "Capteurs"),
        ("dynamixel", "Dynamixel"),
        ("ihm", "IHM"),
        ("timer", "Timer"),
    ]

    margin = 10
    slot_w = (width - 2 * margin) / len(labels)

    canvas.status_texts = {}
    for i, (key, short) in enumerate(labels):
        x = margin + i * slot_w + slot_w / 2
        text_id = canvas.create_text(x, bar_height / 2,
                                     text=f"{short}: ...",
                                     fill="white",
                                     font=("Arial", 11))
        canvas.status_texts[key] = text_id


def update_status_bar(canvas, interval_ms=1000):
    print("Updating status bar with current statuts...")
    