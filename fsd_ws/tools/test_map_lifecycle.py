#!/usr/bin/env python3
"""Built-node regressions for frozen IDs, whole-lap planning and localization gating."""
import math
import csv
import os
from pathlib import Path
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = '91'
import rclpy
from ament_index_python.packages import get_package_prefix
from fsd_msgs.msg import (Cone3D, Cone3DArray, ConeMap, ConeMapEntry, TrackStatus,
                          PathPointArray, SpeedLimit)
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    node = rclpy.create_node('map_lifecycle_regression')
    root = get_package_prefix('fsd_cpp') + '/lib/fsd_cpp/'
    odom_pub = node.create_publisher(Odometry, '/odometry/filtered', 10)
    cones_pub = node.create_publisher(Cone3DArray, '/perception/cones', 10)
    maps, states, paths, caps = [], [], [], []
    subscriptions = [
        node.create_subscription(ConeMap, '/mapping/track', maps.append, 10),
        node.create_subscription(TrackStatus, '/mapping/status', states.append, 10),
        node.create_subscription(PathPointArray, '/planning/path', paths.append, 10),
        node.create_subscription(SpeedLimit, '/planning/speed_limit', caps.append, 10),
    ]
    children = []

    def spin(seconds, publish):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            publish(node.get_clock().now().to_msg())
            rclpy.spin_once(node, timeout_sec=0.01)
            time.sleep(0.01)

    def odom(stamp, x=0.0, y=0.0, speed=0.0):
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id = stamp, 'odom'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = float(speed)
        odom_pub.publish(msg)

    def cones(stamp, shift=0.0, extras=False):
        msg = Cone3DArray()
        msg.header.stamp, msg.header.frame_id = stamp, 'base_link'
        for color, side in [(0, 1.75), (1, -1.75)]:
            for x in [3.0, 6.0, 9.0]:
                c = Cone3D()
                c.color, c.x, c.y, c.depth_sigma = color, x + shift, side, 0.1
                msg.cones.append(c)
        if extras:
            for i in range(20):
                c = Cone3D()
                c.color, c.x, c.y, c.depth_sigma = (0 if i % 2 else 255), 20.0+i, 1.0, 3.0
                msg.cones.append(c)
        for side in [-1.7, 1.7]:
            c = Cone3D()
            c.color, c.x, c.y, c.depth_sigma = 2, 2.0+shift, side, .1
            msg.cones.append(c)
        cones_pub.publish(msg)

    try:
        mapper = subprocess.Popen([root+'cone_mapping_node', '--ros-args',
            '-p', 'localize_min_landmarks:=6', '-p', 'localize_min_inliers:=4',
            '-p', 'require_orange_lap_gate:=true',
            '-p', 'min_lap_distance_m:=5.0'], stdout=subprocess.DEVNULL)
        children.append(mapper)
        spin(3.0, lambda stamp: (odom(stamp), cones(stamp)))
        assert maps and len(maps[-1].cones) == 8, f'Mapper landmarks: {[len(m.cones) for m in maps[-6:]]}'
        for x, y in [(3, 0), (3, 3), (-1, 3), (-1, 0), (2.2, 0)]:
            spin(.25, lambda stamp, x=x, y=y: odom(stamp, x, y, 8.0))
        spin(.3, lambda stamp: odom(stamp, .2, 0))
        assert states and states[-1].map_frozen, 'Map did not freeze after a valid lap crossing'
        before = [(c.id, c.color, c.x, c.y) for c in maps[-1].cones]
        spin(.8, lambda stamp: (odom(stamp, .2), cones(stamp, 30.0)))
        assert [(c.id, c.color, c.x, c.y) for c in maps[-1].cones] == before, 'Known track spawned/remapped cones'
        spin(.3, lambda stamp: (odom(stamp, .2), cones(stamp)))
        for x, y in [(3, 0), (3, 3), (-1, 3), (-1, 0), (2.2, 0)]:
            spin(.25, lambda stamp, x=x, y=y: odom(stamp, x, y, 8.0))
        spin(.3, lambda stamp: (odom(stamp, .2), cones(stamp)))
        assert states[-1].laps_completed >= 2
        assert [(c.id, c.color, c.x, c.y) for c in maps[-1].cones] == before, 'Second lap changed the frozen map'
        print('PASS: orange-gate lap closure freezes IDs and coordinates; later laps do not remap')
        spin(.6, lambda stamp: (odom(stamp, .2), cones(stamp, extras=True)))
        assert states[-1].localization_valid and states[-1].correspondence_ratio > .99, 'Unusable far detections diluted valid correspondence'
        spin(.6, lambda stamp: (odom(stamp, .2), cones(stamp, .6)))
        assert states[-1].matched_cones == 6 and not states[-1].localization_valid, 'Unapplied large correction unlocked racing'
        assert [(c.id, c.color, c.x, c.y) for c in maps[-1].cones] == before
        print('PASS: eligible-only correspondence ratio and pose-convergence gate; racing map stays immutable')
        mapper.terminate(); mapper.wait(timeout=5)

        map_pub = node.create_publisher(ConeMap, '/mapping/track', 10)
        state_pub = node.create_publisher(TrackStatus, '/mapping/status', 10)
        planner_log = tempfile.TemporaryFile(mode='w+')
        planner = subprocess.Popen([root+'path_planning_node', '--ros-args',
            '-p', 'v_explore_mps:=2.5', '-p', 'v_race_mps:=10.0'],
            stdout=planner_log, stderr=subprocess.STDOUT)
        children.append(planner)
        track = ConeMap(); track.header.frame_id = 'odom'
        for i in range(72):
            angle = -math.pi / 2 + 2 * math.pi * i / 72
            for color, radius in [(0, 18.25), (1, 21.75)]:
                c = ConeMapEntry()
                c.id, c.color, c.observation_count = 2*i+color+1, color, 10
                c.x, c.y = radius * math.cos(angle), 20 + radius * math.sin(angle)
                c.side = 1 if color == 0 else 2
                track.cones.append(c)

        def known(stamp, localized=True, age=0, x=0.0, y=0.0, reverse=False):
            msg = Odometry()
            msg.header.stamp, msg.header.frame_id = stamp, 'odom'
            msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = (1.0, 0.0) if reverse else (0.0, 1.0)
            odom_pub.publish(msg); cones(stamp)
            track.header.stamp = stamp; map_pub.publish(track)
            status = TrackStatus()
            status.header.stamp, status.header.frame_id = stamp, 'odom'
            status.header.stamp.sec -= age
            status.mode, status.map_frozen, status.localization_valid = 1, True, localized
            status.matched_cones, status.correspondence_ratio, status.localization_rms_m = 6, 1.0, .05
            state_pub.publish(status)

        caps.clear(); paths.clear()
        spin(4.0, lambda stamp: known(stamp, False))
        planner_log.flush(); planner_log.seek(0)
        initial_log = planner_log.read()
        assert caps and all(c.reason != 1 for c in caps[-3:]), f'Initial caps={[(c.reason,c.v_max_mps) for c in caps[-3:]]}, process={planner.poll()}, log={initial_log}'
        planner_log.flush(); planner_log.seek(0)
        assert planner_log.read().count('global racing line:') == 1, 'Route was not prepared once while awaiting localization'
        spin(2.0, known)
        assert caps and any(c.reason == 1 and c.v_max_mps > 2.5 for c in caps[-10:]), 'Full map never produced a race-speed global route'
        assert paths and any(len(p.points) > 80 and all(q.target_speed_mps > 0 for q in p.points) for p in paths[-10:]), 'Periodic speed profile/global geometry missing'
        print('PASS: full persistent map builds a periodic race route while local observations cover only 9 m')
        assert max(p.target_speed_mps for p in paths[-1].points) > 9.0, 'Known-track profile did not use the higher race ceiling'
        for label, options in [
            ('lost correspondence', {'localized': False}),
            ('stale status timestamp', {'age': 3}),
            ('future status timestamp', {'age': -3}),
            ('off-route pose', {'y': 5.0}),
            ('opposite heading', {'reverse': True}),
        ]:
            caps.clear()
            spin(.8, lambda stamp, options=options: known(stamp, **options))
            assert caps and all(c.reason != 1 and c.v_max_mps <= 2.5 for c in caps[-3:]), label+' retained racing speed'
            print('PASS: '+label+' falls back below racing speed')
        planner_log.flush(); planner_log.seek(0)
        assert planner_log.read().count('global racing line:') == 1, 'Unchanged map was repeatedly optimized'

        # The cone count stays identical: changing geometry must invalidate a
        # previously accepted route, and an invalid map must not be solved at 10 Hz.
        original = [(c.x, c.y) for c in track.cones]
        for c in track.cones:
            c.x, c.y = float(c.id)*3.0, 0.0
        caps.clear()
        spin(1.2, known)
        assert all(c.reason != 1 and c.v_max_mps <= 2.5 for c in caps[-3:]), 'Changed geometry reused an obsolete route'
        planner_log.flush(); planner_log.seek(0)
        assert planner_log.read().count('known-track map rejected:') == 1, 'Rejected immutable map was repeatedly solved'
        for c, (x, y) in zip(track.cones, original):
            c.x, c.y = x, y
        spin(1.0, known)
        assert any(c.reason == 1 for c in caps[-3:]), 'Valid map replacement did not recover racing'
        print('PASS: same-count geometry invalidation, cached rejection, and replacement-map recovery')
        fixture = Path(__file__).resolve().parents[1] / 'src/fsd_cpp/test/fixtures/fsds_learned_cones.csv'
        track.cones.clear()
        with fixture.open() as stream:
            for row in csv.reader(stream):
                c = ConeMapEntry()
                c.id, c.color, c.x, c.y, c.observation_count = int(row[0]), int(row[1]), float(row[2]), float(row[3]), int(row[4])
                track.cones.append(c)
        caps.clear()
        spin(1.5, known)
        planner_log.flush(); planner_log.seek(0)
        actual_log = planner_log.read()
        assert 'from 207 cones (cached)' in actual_log, actual_log
        assert any(c.reason == 1 for c in caps[-3:]), 'Recorded FSDS map failed to authorize a matched start pose'
        print('PASS: actual FSDS learned-map replay builds a cached race route and periodic speed profile')
        planner.terminate(); planner.wait(timeout=5)
        planner_log.close()
    finally:
        for child in children:
            if child.poll() is None:
                child.terminate(); child.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
