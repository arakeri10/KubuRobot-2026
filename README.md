# KubuRobot 2026

ROS 2 software for an autonomous robot built for the 2026 French Robotics Cup (*Coupe de France de Robotique*, CDR). During a 100-second match, the robot moves around a 3 × 2 m table, picks up and drops off game elements, avoids the opposing robot and returns to its zone before time runs out.

## Features

- **Two strategies:** a scripted sequence read from text files, or autonomous decisions made during the match
- **Path planning** with the A* algorithm, taking the opponent's position into account
- **Opponent detection** with a lidar, and emergency stop
- **Touch interface** to choose the team colour and starting zone, and prepare the match
- **Simulator** to run a full match without the robot

## Packages

| Package | Role |
|---|---|
| `match_engine` | Shared match logic and command protocol |
| `cmd_txt` / `cmd_auto` | Scripted / autonomous strategy |
| `predict_path` | A* path planning |
| `lidar` | Opponent detection and emergency stop |
| `communication` | Serial link with the STM32 boards (motors and actuators) |
| `ihm` | Touch interface |
| `timer` | Match timer |
| `match_sim` / `sim_view` | Match simulator / graphical view |

`DynamixelSDK` and `sllidar_ros2` are third-party packages for the servomotors and the lidar.

**Tech stack:** ROS 2 Jazzy, Python, C++, STM32, Dynamixel, lidar

The rest of this documentation is in French.

# Préambule

Cette documentation a pour but de facilité la compréhension gloable de l'ensemble du projet ROS2 de la CDR2026. Chaque noeud a son propre `README.md` afin de détailler chaque spécification de chaque noeud. <br> 
On a par la suite utiliser le terme workspace pour définir l'ensemble du projet ROS2 et package pour chaque noeud.

# Comment paramétrer un port USB et le renommer

Afin de simplifier les écritures et être sur de communiquer avec la bonne carte electronique, chaque carte est renommer et est visible plus facilement lors de l'execution des commandes `lsusb` ou `ls -la /dev`. Cela permet surtout de simplifier le nom du port utiliser par la suite dans le workspace lors de la communication. 

Maintenant qu'on a vu l'utilité de renommer les ports USB, passons à la pratique de comment le faire.

Dans un premier temps il faut aller chercher les identifiant du port que l'ont souhaite renommer. Pour ce faire, il faut executer la commande `lsusb`. Si vous ne trouvez pas "facilement" le port en question, débranchez le cable USB, executez de nouveau `lsusb` et comparez les deux messages de sortie. <br> 
Une fois le bon port trouver repérez la colone d'identifiant `ID`. Dans cette colone, il devrait y avoir deux nombres séparer par des `:`. Le nombre de gauche correspondra à l'identifiant Vendeur ou `idVendor`, quant au nombre de droite il correspondra à l'identifiant produit ou `idProduct`.
Gardez bien ces deux numéro de coté ils serviront pour la suite.

On va ensuite créer la règle qui permet au port d'avoir un nom personnalisé. Entrez la commande `sudo nano /etc/udev/rules.d/99-usb-serial.rules`. Dans ce fichier, écrivez `SUBSYSTEM=="tty", ATTRS{idVendor}=="<IdVendeur>", ATTRS{idProduct}=="<IdProduit>", SYMLINK+="<Name>"`. Remplissez les champs `<IdVendeur>` `<IdProduit>` avec les ids récupérer précedement. Le `<Name>` est remplir selon vos préférences pour la suite. 

Avant de pouvoir utiliser la nouvelle nomenclature, il faut executer les deux commandes suivantes afin de mettre à jour.

- `sudo udevadm control --reload-rules`
- `sudo udevadm trigger`

Si vous souhaitez vérifier si l'opération à correctement été réalisée, executer la commande `ls -la /dev` et cherché Le nom du port que vous avez mis dans la règle. Il devrait être sous la forme `<Name> -> <Port>`. Avec `<Name>` le nom du port mis dans la règle et `<Port>` le nom du port (Exemple `SerialDynamixel -> ttyUSB0`)

# Lancement globale du code. 

Pour lancer l'ensemble des packages et réaliser un match, il existe deux méthode :
- La première utiles pour lancer en boucle afin de maximiser les tests. il vous suffit d'aller dans `~/cdr2026_ws/Shell` et d'y executer le `Launch.sh` via la commande `bash Launch.sh (Zone)` (ou `bash ~/cdr2026_ws/Shell/Launch.sh (Zone)` pour l'executer de n'importe quel sous dossier)


# Lancement d'un unique Node
Pour run un node de manière unitaire, vous pouvez executer la commande `ros2 run <package> <script>`. 
- `<package>` est le nom utilisé lors de la création du package <br>
- `<script>` est le nom utilisé dans le `setup.py` du package (pour python) ou dans le `CMakeLists.txt` (pour cpp)

Voici quelque exemple tirés des différents packages utilisé dans ce workspace

- `ros2 run cmd_txt cmd_txt`
- `ros2 run dynamixel_sdk_examples read_write_node`
- `ros2 run ihm ihm`
- `ros2 run lidar lidar`
- `ros2 run timer timer`
- `ros2 launch sllidar_ros2 sllidar_a2m12_launch.py`








