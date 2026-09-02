#!/bin/bash
# ============================================================================
# Mise en place d'un BUREAU VIRTUEL VNC (TigerVNC) sur le Pi, pour afficher à
# distance les interfaces graphiques (sim_view, IHM) sans écran physique.
# À lancer UNE SEULE FOIS. Nécessite le réseau et sudo (installe des paquets).
# ============================================================================
set -e

echo "[1/4] Installation de TigerVNC + bureau léger XFCE..."
sudo apt update
sudo apt install -y tigervnc-standalone-server tigervnc-common \
                    xfce4 xfce4-goodies dbus-x11

echo "[2/4] Configuration de ~/.vnc/xstartup (lance le bureau XFCE)..."
mkdir -p "$HOME/.vnc"
cat > "$HOME/.vnc/xstartup" <<'EOF'
#!/bin/sh
unset SESSION_MANAGER
unset DBUS_SESSION_BUS_ADDRESS
export XDG_SESSION_TYPE=x11
exec startxfce4
EOF
chmod +x "$HOME/.vnc/xstartup"

echo "[3/4] Définis maintenant un mot de passe VNC :"
vncpasswd

echo "[4/4] Terminé."
cat <<EOF

──────────────────────────────────────────────────────────────────────────
DÉMARRER le bureau virtuel (display :1, port 5901) :
    bash $(dirname "$(readlink -f "$0")")/vnc_start.sh

CONNEXION sécurisée depuis ton PC (tunnel SSH + client VNC) :
    ssh -L 5901:localhost:5901 $USER@<IP_DU_PI>
    # puis dans ton client VNC (RealVNC/TigerVNC viewer) : localhost:5901

DANS le bureau VNC, ouvre un terminal et lance la simulation :
    cd ~/cdr2026_ws
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    bash Shell/sim_keyboard.sh   &   # STM32 virtuel (T1)
    bash Shell/Sim.sh            &   # brain (T2)
    ros2 run sim_view sim_view       # la GUI graphique

ARRÊTER le bureau : bash $(dirname "$(readlink -f "$0")")/vnc_stop.sh
──────────────────────────────────────────────────────────────────────────
EOF
