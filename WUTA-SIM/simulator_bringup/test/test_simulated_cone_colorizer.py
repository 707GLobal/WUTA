from math import pi

from wuta_msgs.msg import Cone

from simulator_bringup.simulated_cone_colorizer import (
    _lidar_to_map_xy,
    _load_truth_cones,
    _nearest_truth_color,
)
from simulator_bringup.track_truth_map_publisher import (
    TrackTruthMapPublisher,
    _resolve_track_file,
)


def test_lidar_to_map_xy_applies_pose_yaw():
    x, y = _lidar_to_map_xy(2.0, 0.0, 10.0, 20.0, pi / 2.0)
    assert abs(x - 10.0) < 1e-9
    assert abs(y - 22.0) < 1e-9


def test_nearest_truth_color_matches_within_gate():
    truth = [
        (2.0, 1.0, Cone.COLOR_BLUE),
        (2.0, -1.0, Cone.COLOR_YELLOW),
    ]
    assert _nearest_truth_color(2.1, 0.9, truth, 0.5) == Cone.COLOR_BLUE
    assert _nearest_truth_color(2.1, -0.9, truth, 0.5) == Cone.COLOR_YELLOW


def test_nearest_truth_color_rejects_distant_detection():
    truth = [(2.0, 1.0, Cone.COLOR_BLUE)]
    assert _nearest_truth_color(4.0, 1.0, truth, 0.5) is None


def test_resolve_track_file_from_search_dirs(tmp_path, monkeypatch):
    tracks_dir = tmp_path / "tracks"
    tracks_dir.mkdir()
    expected = tracks_dir / "track2.yaml"
    expected.write_text("track: {}\n", encoding="utf-8")
    monkeypatch.setattr(
        "simulator_bringup.track_truth_map_publisher._track_search_dirs",
        lambda: [tracks_dir],
    )

    assert _resolve_track_file("track2") == expected


def test_track_colors_preserve_red_and_orange_separately(tmp_path):
    track_file = tmp_path / "red_blue.yaml"
    track_file.write_text(
        "track:\n"
        "  red_cones: [[1, 2]]\n"
        "  blue_cones: [[1, -2]]\n"
        "  yellow_cones: [[2, 0]]\n"
        "  orange_cones: [[3, 0]]\n"
        "  unknown_cones: [[4, 0]]\n",
        encoding="utf-8",
    )
    assert set(_load_truth_cones(track_file)) == {
        (1.0, 2.0, 0), (1.0, -2.0, 2), (2.0, 0.0, 1),
        (3.0, 0.0, 3), (4.0, 0.0, 4),
    }

    # Loading a track needs no ROS node; verify the actual ConeMap grouping too.
    publisher = object.__new__(TrackTruthMapPublisher)
    publisher.map_frame = "map"
    cone_map = publisher._load_cone_map(track_file)
    assert cone_map.header.frame_id == "map"
    for field, color in (("red_cones", 0), ("yellow_cones", 1),
                         ("blue_cones", 2), ("orange_cones", 3),
                         ("unknown_cones", 4)):
        cones = getattr(cone_map, field)
        assert len(cones) == 1
        assert cones[0].color == color
