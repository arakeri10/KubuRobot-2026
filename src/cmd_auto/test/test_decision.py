"""Tests unitaires du cerveau décisionnel récup->dépôt (module pur, sans ROS)."""
from cmd_auto.decision import (DecisionMaker, MatchState, RecoveryZone, DepositZone,
                               recovery_approach)


def _rec(id, ex, ey, cx, cy, colors=None):
    return RecoveryZone(id=id, edge_x=ex, edge_y=ey, cx=cx, cy=cy,
                        colors=colors or [3, 3, 3, 3])


def test_recovery_approach_geometry():
    # bord côté terrain (1200,250), centre (1200,175), offset 180 -> (1200,430), cap 90
    assert tuple(round(v) for v in recovery_approach(1200, 250, 1200, 175, 180)) == (1200, 430, 90)
    # zone latérale (725,1150) centre (797.5,1150) -> (545,1150), cap 0
    assert tuple(round(v) for v in recovery_approach(725, 1150, 797.5, 1150, 180)) == (545, 1150, 0)
    # zone haute (400,2750) centre (400,2825) -> (400,2570), cap -90
    assert tuple(round(v) for v in recovery_approach(400, 2750, 400, 2825, 180)) == (400, 2570, -90)


def test_arm_offset_front_vs_side():
    dm = DecisionMaker(half_width_mm=110, half_length_mm=165, clearance_mm=15)
    assert dm._arm_offset("front") == 125 and dm._arm_offset("rear") == 125   # largeur/2 + 15
    assert dm._arm_offset("left") == 180 and dm._arm_offset("right") == 180    # longueur/2 + 15


def test_grab_sequence_front_arm():
    dm = DecisionMaker(half_width_mm=110, half_length_mm=165, clearance_mm=15)
    s = MatchState(color=1, robot_x=1200, robot_y=600, time_left=90,
                   recovery=[_rec(1, 1200, 250, 1200, 175)], deposit=[DepositZone(1, 800, 1500)])
    cmds = dm.decide(s)
    assert cmds[0] == "G;X1200;Y375"   # bras face -> bord(250) + largeur/2(110) + 15 = 375 (via A*)
    assert cmds[1] == "OR90"
    assert cmds[2:] == ["PP11", "Y100", "PP12", "Y100", "PP13", "Y100", "PP14"]
    assert dm.free_arms == ["rear", "left", "right"]
    assert dm.carried == [("front", [3, 3, 3, 3])]


def test_deposit_only_our_color():
    dm = DecisionMaker()
    zone = _rec(1, 1200, 250, 1200, 175, colors=[1, 2, 1, 2])
    s1 = MatchState(color=1, robot_x=1200, robot_y=430, time_left=90,
                    recovery=[zone], deposit=[DepositZone(1, 800, 1500)])
    dm.decide(s1)                                   # grab (bras front)
    s2 = MatchState(color=1, robot_x=1200, robot_y=430, time_left=80,
                    recovery=[zone], deposit=[DepositZone(1, 800, 1500)])
    cmds = dm.decide(s2)                            # plus de récup dispo -> dépôt
    releases = [c for c in cmds if c.startswith("PR")]
    assert releases == ["PR13", "PR11"]             # seules les positions de couleur 1
    assert "front" in dm.free_arms                  # bras libéré


def test_grab_then_deposit_cycle_4_arms():
    dm = DecisionMaker()
    recs = [_rec(i, 1200, 250, 1200, 175) for i in range(1, 5)]
    dep = [DepositZone(i, 800, 1500) for i in range(1, 5)]
    s = MatchState(color=1, robot_x=1200, robot_y=600, time_left=90, recovery=recs, deposit=dep)
    # 4 ramassages consomment les 4 bras
    for _ in range(4):
        dm.decide(s)
    assert dm.free_arms == [] and len(dm.carried) == 4
    # puis dépôts
    dm.decide(s)
    assert len(dm.carried) == 3 and len(dm.free_arms) == 1


def test_empty_when_time_low():
    dm = DecisionMaker(return_margin_s=10)
    s = MatchState(color=1, robot_x=0, robot_y=0, time_left=5,
                   recovery=[_rec(1, 1200, 250, 1200, 175)])
    assert dm.decide(s) == []


def test_no_redecision_after_back_to_zone_time():
    # Scénario post-retour-zone : la command_list vide redemande une décision
    # (all_commands_executed de cmd_auto). Même avec zones restantes, bras libres
    # ET kaplas portés, le cerveau doit rester muet une fois la marge atteinte —
    # sinon le robot quitte la zone d'arrivée dans les dernières secondes.
    dm = DecisionMaker(return_margin_s=7)
    dm.decide(MatchState(color=1, robot_x=1200, robot_y=600, time_left=90,
                         recovery=[_rec(1, 1200, 250, 1200, 175)],
                         deposit=[DepositZone(1, 800, 1500)]))   # un grab : bras chargé
    after_btz = MatchState(color=1, robot_x=500, robot_y=2450, time_left=2,
                           recovery=[_rec(2, 400, 250, 400, 175)],
                           deposit=[DepositZone(1, 800, 1500)])
    assert dm.decide(after_btz) == []


def test_navigation_uses_pathfinding():
    # Toute navigation passe par predict_path (G) pour contourner les éléments
    # de jeu, même sans adversaire (avant : C droit à travers les zones).
    # L'évitement de l'adversaire est délégué au reroute lidar, pas au cerveau.
    dm = DecisionMaker()
    s = MatchState(color=1, robot_x=1200, robot_y=600, time_left=90,
                   recovery=[_rec(1, 1200, 250, 1200, 175)], deposit=[DepositZone(1, 800, 1500)])
    assert dm.decide(s)[0].startswith("G;")


def test_grabs_nearest_zone_even_with_opponent_detected():
    # Le cerveau NE saute PAS une zone proche d'un adversaire (un filtrage
    # préemptif figeait les zones près d'un adversaire statique -> arrêt trop
    # tôt). Il vise la plus proche ; l'esquive est gérée en route par le lidar.
    dm = DecisionMaker()
    s = MatchState(color=1, robot_x=1200, robot_y=600, time_left=90,
                   recovery=[_rec(1, 1200, 250, 1200, 175)], deposit=[DepositZone(1, 800, 1500)],
                   opponent_points=[(1200, 300)])   # adversaire juste devant la zone
    dm.decide(s)
    assert 1 in dm.done_recovery         # la zone est bien ramassée malgré l'adversaire
