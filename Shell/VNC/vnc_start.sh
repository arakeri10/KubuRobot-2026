#!/bin/bash
# Démarre le bureau virtuel VNC sur le display :1 (port 5901), accessible
# uniquement en local (-localhost yes) -> à atteindre via un tunnel SSH :
#     ssh -L 5901:localhost:5901 <user>@<IP_DU_PI>
# puis connecter ton client VNC à localhost:5901
vncserver -kill :1 >/dev/null 2>&1 || true
vncserver :1 -geometry 1280x800 -depth 24 -localhost yes
echo "Bureau VNC prêt sur :1 (port 5901). Tunnel SSH conseillé pour s'y connecter."
