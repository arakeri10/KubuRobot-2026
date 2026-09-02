"""Cerveau décisionnel de cmd_auto : cycle RÉCUPÉRATION -> DÉPÔT (couleur).

Module PUR (sans ROS) -> testable. La politique :
  - tant qu'un bras est libre et qu'il reste des zones de récup : aller ramasser
    (approche perpendiculaire au bord + cap face à la zone, préhension d'une rangée) ;
  - sinon, déposer ce qu'on porte dans une zone de dépôt, en ne relâchant QUE notre couleur.

Géométrie : centre_robot = bord_zone + (demi-extension + clearance) vers le terrain.
Demi-extension selon le bras : LARGEUR/2 pour les bras face/dos, LONGUEUR/2 pour gauche/droite.
Convention firmware des caps : avant du robot à θ -> direction (cos θ, -sin θ)
(0=haut/+X, +90=gauche/-Y, -90=droite/+Y, 180=bas/-X).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import hypot, atan2, degrees

# Bras du robot : numéro (= HAND_POS de cmd_txt) + angle du bras relatif à l'avant.
ARM_NUM = {"front": 1, "rear": 2, "left": 3, "right": 4}
ARM_ANGLE = {"front": 0.0, "left": 90.0, "right": -90.0, "rear": 180.0}
# Position de kapla (0..3) -> numéro de pompe (repris de cmd_txt.POMP_POS).
POMP_POS = {0: "3", 1: "2", 2: "1", 3: "4"}
HALF_DEPOT_MM = 100.0   # zones de dépôt = carrés de 200 mm


@dataclass
class RecoveryZone:
    id: int
    edge_x: float          # milieu du bord côté terrain
    edge_y: float
    cx: float              # centre de la zone (pour la direction d'approche)
    cy: float
    colors: list[int] = field(default_factory=lambda: [3, 3, 3, 3])  # couleurs des 4 kaplas


@dataclass
class DepositZone:
    id: int
    x: float               # centre
    y: float


@dataclass
class MatchState:
    color: int             # 1=bleu, 2=jaune
    robot_x: float
    robot_y: float
    time_left: int
    recovery: list[RecoveryZone] = field(default_factory=list)
    deposit: list[DepositZone] = field(default_factory=list)
    opponent_points: list[tuple[float, float]] = field(default_factory=list)


def _dist(ax, ay, bx, by):
    return hypot(ax - bx, ay - by)


def _norm_angle(a: float) -> int:
    return int(round(((a + 180.0) % 360.0) - 180.0))


def _heading_facing(ox: float, oy: float) -> float:
    """Cap (deg) pour faire face à la direction -(ox,oy) : avant=(cosθ,-sinθ)=(-ox,-oy)."""
    return degrees(atan2(oy, -ox))


def recovery_approach(edge_x, edge_y, cx, cy, offset):
    """Point d'approche (centre robot) + cap face à la zone de récup.

    Approche perpendiculaire au bord, vers le terrain (à l'opposé de l'intérieur).
    """
    ox, oy = edge_x - cx, edge_y - cy            # vecteur sortant (intérieur -> bord)
    n = hypot(ox, oy) or 1.0
    ox, oy = ox / n, oy / n
    ax = edge_x + offset * ox
    ay = edge_y + offset * oy
    return ax, ay, _heading_facing(ox, oy)


def deposit_approach(robot_x, robot_y, cx, cy, offset):
    """Approche d'une zone de dépôt : on s'arrête à `offset` du centre, côté robot, face au centre."""
    ux, uy = robot_x - cx, robot_y - cy
    n = hypot(ux, uy) or 1.0
    ux, uy = ux / n, uy / n
    ax = cx + offset * ux
    ay = cy + offset * uy
    return ax, ay, _heading_facing(ux, uy)


class DecisionMaker:
    """Politique récup->dépôt avec suivi des 4 bras. La navigation passe par A*
    (G) pour contourner les éléments de jeu ; l'esquive de l'adversaire est
    gérée en route par le reroute lidar du moteur, pas ici."""

    def __init__(self, half_width_mm: float = 110.0, half_length_mm: float = 165.0,
                 clearance_mm: float = 15.0, return_margin_s: int = 0):
        self.half_width = half_width_mm
        self.half_length = half_length_mm
        self.clearance = clearance_mm
        self.return_margin_s = return_margin_s
        self.reset()

    def _arm_offset(self, arm: str) -> float:
        """Demi-extension + clearance : largeur/2 pour face/dos, longueur/2 pour gauche/droite."""
        half = self.half_width if arm in ("front", "rear") else self.half_length
        return half + self.clearance

    def reset(self) -> None:
        self.free_arms = ["front", "rear", "left", "right"]
        self.carried: list[tuple[str, list[int]]] = []   # (bras, couleurs) en attente de dépôt
        self.done_recovery: set[int] = set()
        self.done_deposit: set[int] = set()

    def _move(self, state: MatchState, x: float, y: float) -> str:
        # Toujours via predict_path (G) : A* contourne les éléments de jeu
        # (zones interdites/restreintes) au lieu de foncer en ligne droite à
        # travers. Le coût A* (~6 ms) est négligeable devant un objectif.
        # L'évitement de l'ADVERSAIRE est délégué au reroute lidar (engine) :
        # le cerveau vise toujours la zone la plus proche, sans la "sauter" si
        # un adversaire est détecté près (un filtrage préemptif fige les zones
        # proches d'un adversaire statique -> le robot s'arrête trop tôt).
        return f"G;X{int(round(x))};Y{int(round(y))}"

    def decide(self, state: MatchState) -> list[str]:
        """Prochaine séquence de commandes (un ramassage OU un dépôt), ou [] si fini."""
        if state.time_left <= self.return_margin_s:
            return []
        remaining = [z for z in state.recovery if z.id not in self.done_recovery]
        if self.free_arms and remaining:
            return self._grab(state, remaining)
        if self.carried:
            return self._deposit(state)
        return []

    def _grab(self, state: MatchState, remaining: list[RecoveryZone]) -> list[str]:
        zone = min(remaining, key=lambda z: _dist(state.robot_x, state.robot_y, z.edge_x, z.edge_y))
        arm = self.free_arms.pop(0)
        self.done_recovery.add(zone.id)
        self.carried.append((arm, list(zone.colors)))
        ax, ay, base = recovery_approach(zone.edge_x, zone.edge_y, zone.cx, zone.cy,
                                         self._arm_offset(arm))
        heading = _norm_angle(base - ARM_ANGLE[arm])   # orienter pour présenter le bras choisi
        num = ARM_NUM[arm]
        cmds = [self._move(state, ax, ay), f"OR{heading}"]
        for p in range(1, 5):                          # préhension de la rangée de 4 kaplas
            cmds.append(f"PP{num}{p}")
            if p < 4:
                cmds.append("Y100")
        return cmds

    def _deposit(self, state: MatchState) -> list[str]:
        remaining = [d for d in state.deposit if d.id not in self.done_deposit]
        if not remaining:
            return []
        arm, colors = self.carried.pop(0)
        dz = min(remaining, key=lambda d: _dist(state.robot_x, state.robot_y, d.x, d.y))
        self.done_deposit.add(dz.id)
        self.free_arms.append(arm)                     # bras libéré après dépôt
        ax, ay, base = deposit_approach(state.robot_x, state.robot_y, dz.x, dz.y,
                                        HALF_DEPOT_MM + self._arm_offset(arm))
        heading = _norm_angle(base - ARM_ANGLE[arm])
        num = ARM_NUM[arm]
        cmds = [self._move(state, ax, ay), f"OR{heading}"]
        for pos, c in enumerate(colors):               # ne déposer QUE notre couleur (ou inconnu=3)
            if c == state.color or c == 3:
                cmds.append(f"PR{num}{POMP_POS[pos]}")
        return cmds
