from types import SimpleNamespace

import pytest
from PySide6.QtWidgets import QApplication

from vacuum_gui.gridmap import Grid
from vacuum_gui.map_view import MapView
from vacuum_gui.model import Detection, Detections, PoseEstimate


@pytest.fixture(scope='module')
def app():
    return QApplication.instance() or QApplication([])


def test_detected_dirt_uses_one_item_per_kind_and_remains_inspectable(app):
    view = MapView()
    view.set_grid(Grid.from_occupancy(20, 20, .05, 0, 0, (0,) * 400))
    spots = tuple(Detection(i, .2, .3, 'crumbs', .8, 3) for i in range(60))
    view.set_detections(Detections(spots))
    assert len(view._layers['dirt_detected']) == 1
    assert view.nearest_detection(.2, .3) in spots
    view.set_detections(Detections())
    assert not view._layers['dirt_detected']


def test_clock_reset_allows_fresh_robot_transforms(app):
    pytest.importorskip('rclpy')
    from geometry_msgs.msg import TransformStamped
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer

    from vacuum_gui.ros_backend import RosBackend

    backend = RosBackend()
    buffer = Buffer()
    backend._node = SimpleNamespace(tf_buffer=buffer)
    view = MapView()
    view.set_grid(Grid.from_occupancy(20, 20, .05, 0, 0, (0,) * 400))
    backend.pose_received.connect(view.set_pose)

    def send_transform(parent, child, stamp, x=0, static=False):
        msg = TransformStamped()
        msg.header.frame_id = parent
        msg.header.stamp.sec = stamp
        msg.child_frame_id = child
        msg.transform.translation.x = x
        msg.transform.rotation.w = 1.0
        setter = buffer.set_transform_static if static else buffer.set_transform
        setter(msg, 'test')

    send_transform('map', 'odom', 0, static=True)
    send_transform('odom', 'base_footprint', 100, x=.6)
    clock = Clock()
    clock.clock.sec = 100
    backend.on_clock(clock)
    backend._update_pose(backend._node)
    assert view._pose == PoseEstimate(.6, 0, 0, 100)
    clock.clock.sec = 1
    backend.on_clock(clock)
    assert view._pose is None
    assert not view._robot_item.isVisible()
    send_transform('odom', 'base_footprint', 1, x=.2)
    backend._update_pose(backend._node)
    assert view._pose == PoseEstimate(.2, 0, 0, 1)
    assert view._robot_item.isVisible()

    send_transform('base_footprint', 'base_scan', 0, x=.075, static=True)
    scans = []
    backend.scan_received.connect(scans.append)
    scan = LaserScan()
    scan.header.frame_id = 'base_scan'
    scan.header.stamp.sec = 1
    scan.angle_increment = .1
    scan.range_min, scan.range_max = .1, 10
    scan.ranges = [1.0]
    backend.on_scan(scan)
    assert scans[0].robot_x == pytest.approx(.275)
    assert scans[0].points[0] == pytest.approx((1.275, 0))
