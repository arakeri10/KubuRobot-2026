"""Anti-régression de l'angle mort du cône de détection (wrap-around d'angle).

Bug d'origine : `difference_angle = (angle + robot_angle) % 360 - robot_angle`
n'était pas normalisé. Un obstacle à 10° à droite de l'avant (angle lidar 350)
donnait un écart de 350 (hors ±fov) tant que le cap ne provoquait pas de wrap :
le robot était aveugle sur une tranche du cône selon son cap absolu.
"""
import types

from lidar.lidar import Lidar, fov_offset


def test_fov_offset_normalizes_wraparound():
    assert fov_offset(350, 0) == -10        # 10° à droite de l'avant
    assert fov_offset(10, 0) == 10          # 10° à gauche de l'avant
    assert fov_offset(90, 0) == 90          # hors cône ±60
    assert fov_offset(170, 180) == -10      # marche arrière : 10° du cul du robot
    assert fov_offset(10, 180) == -170      # marche arrière : point devant = ignoré


def _fake_lidar(theta, angle_dist_pairs):
    """Lidar minimal (méthodes non liées) : robot au centre, points injectés."""
    return types.SimpleNamespace(
        angle_tab=[a for a, _ in angle_dist_pairs],
        distance_tab=[d for _, d in angle_dist_pairs],
        quality_tab=[15] * len(angle_dist_pairs),
        robot=types.SimpleNamespace(x=1000.0, y=1500.0, theta=theta),
        table=types.SimpleNamespace(width=2000, length=3000,
                                    detection_border_origin_x=200,
                                    detection_border_origin_y=200),
        lidar_base_angle=0,
        fov_deg=60,
        inverse_orientation=False,
        angle_direction=0,
        get_logger=lambda: types.SimpleNamespace(debug=lambda *a, **k: None),
        group_points=lambda pts: pts,
    )


def test_point_right_of_front_detected_at_any_heading():
    # Obstacle à 10° à droite de l'avant, 400 mm : doit déclencher quel que soit
    # le cap. theta=0 était le cas aveugle ; theta=20 fonctionnait déjà.
    for theta in (0, 20, 45, -90, 180):
        fake = _fake_lidar(theta, [(350, 400)])
        Lidar.detect_robots(fake)
        assert len(fake.robots_detected) == 1, f"angle mort à theta={theta}"


def test_point_behind_is_ignored_when_moving_forward():
    fake = _fake_lidar(0, [(180, 400)])
    Lidar.detect_robots(fake)
    assert fake.robots_detected == []
