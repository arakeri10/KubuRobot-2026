# Formatage des différents fichiers textes

## Description des fichiers textes
Il existe 3 types de fichiers textes utilisés dans ce projet :

### Fichiers `zone_X.txt`
Les fichiers `zone_X.txt`, où X est le numéro de la zone (0 à 4 dans le cas de la CDR 2025 et 0 à 2 dans le cas de la CDR 2026). Ces fichiers contiennent les suites d'instructions que le robot doit réaliser pour chaque zone.

### Fichiers de commandes Dynamixel 
le fichier `Dynamixel_Command.txt`, qui contient l'ensembles des commandes Dynamixel utilisées par le robot. Le numéro de la commande précédé par la lettre `D` sera ensuite utilisé dans les fichiers `zone_X.txt` pour indiquer au robot d'exécuter cette commande.

### Fichier des paramètres PID
le fichier `PID_Parameters.txt`, qui contient les paramètres des régulateurs PID  utilisés par le robot lors d'un déplacement de coordonnées ou d'angle.

## Formatage des fichiers textes
### Fichiers `zone_X.txt`
Chaque ligne de ces fichiers représente une instruction que le robot doit exécuter. Les instructions sont composées d'un code d'instruction suivi de paramètres spécifiques à cette instruction. Voici les instructions disponibles :
- `STARTX` : Permet de d'envoyer la commande de début de match au différents microcontrolleur STM32 du robot. X représente l'identifiant de la zone de dépért.
- ``
- ``
- ``
- ``
- ``
- ``
- ``
- ``