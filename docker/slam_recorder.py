#!/usr/bin/env python3
"""Records the SLAM outputs of rosSlamTest and writes them to OUT_DIR on SIGINT/SIGTERM.

/positionOverTime    nav_msgs/Path   optimised pose-graph vertices (SLAM)
/positionOverTimeGT  nav_msgs/Path   EKF (DVL+IMU dead reckoning) pose at each vertex
/loopClosures        MarkerArray     one arrow per loop-closure edge
/occupancyHilbertMap OccupancyGrid   sonar intensity map built from the SLAM poses
/slamEndPose         PoseStamped     newest vertex (stamped with the sonar time)
/publisherPoseEkf    PoseWithCov.    EKF (DVL+IMU dead reckoning) from ekfNode
/sonar/intensity     SonarEcho       only the first stamp (time of graph vertex 0)

positionOverTimeGT is not used: rosSlamTest never fills the vertices' ground-truth transform (all zeros).
The EKF dead-reckoning trajectory is expressed in the SLAM frame (vertex 0 = EKF pose at the first
sonar beam) and compared with every slamEndPose at the same stamp: the difference is the correction
that FS2D scan matching + loop closures applied to pure dead reckoning.
"""
import json, os, signal, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Path, OccupancyGrid
from visualization_msgs.msg import MarkerArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from ping360_sonar_msgs.msg import SonarEcho

OUT = os.environ.get('OUT_DIR', '/out')


class Recorder(Node):
    def __init__(self):
        super().__init__('slam_recorder')
        qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.slam = self.ekf = self.lc = self.grid = None
        self.n_end = 0
        self.last_update = time.time()
        self.create_subscription(Path, 'positionOverTime', lambda m: setattr(self, 'slam', m), qos)
        self.create_subscription(Path, 'positionOverTimeGT', lambda m: setattr(self, 'ekf', m), qos)
        self.create_subscription(MarkerArray, 'loopClosures', lambda m: setattr(self, 'lc', m), qos)
        self.create_subscription(OccupancyGrid, 'occupancyHilbertMap', lambda m: setattr(self, 'grid', m), qos)
        self.create_subscription(PoseStamped, 'slamEndPose', self.on_end, qos)
        self.create_subscription(PoseWithCovarianceStamped, 'publisherPoseEkf', self.on_ekf, qos)
        self.create_subscription(SonarEcho, 'sonar/intensity', self.on_sonar, qos)
        self.ekf_list, self.end_list, self.t0 = [], [], None
        self.create_timer(1.0, self.heartbeat)

    @staticmethod
    def T(p, stamp):
        x, y, z, w = p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        M = np.eye(4); M[:3, :3] = R; M[:3, 3] = [p.position.x, p.position.y, p.position.z]
        return stamp.sec + stamp.nanosec * 1e-9, M

    def on_ekf(self, m):
        self.ekf_list.append(self.T(m.pose.pose, m.header.stamp))

    def on_sonar(self, m):
        if self.t0 is None:
            self.t0 = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_end(self, m):
        # slamToolsRos builds this stamp as rclcpp::Time(double seconds), which the int64 constructor
        # reads as nanoseconds: sec*1e9+nanosec is the vertex time truncated to whole seconds.
        _, M = self.T(m.pose, m.header.stamp)
        self.end_list.append((float(m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec), M))
        self.n_end += 1
        self.last_update = time.time()

    def heartbeat(self):
        # idle-seconds file lets run_demo.sh know when the SLAM node has caught up
        with open(os.path.join(OUT, '.idle'), 'w') as f:
            f.write('%d %d\n' % (int(time.time() - self.last_update), self.n_end))

    def dump(self):
        os.makedirs(OUT, exist_ok=True)
        xy = lambda p: np.array([[q.pose.position.x, q.pose.position.y] for q in p.poses]) if p else np.zeros((0, 2))
        s, e = xy(self.slam), xy(self.ekf)
        np.savetxt(os.path.join(OUT, 'slam_path.csv'), s, delimiter=',', header='x,y', comments='')
        # EKF dead reckoning in the SLAM frame, built the way rosSlamTest builds its odometry edges
        # (slamToolsRos::calculatePoseDiffByTimeDepOnEKF): body-frame EKF increment between
        # consecutive vertex stamps, z and roll/pitch dropped, chained in 2D from vertex 0 = identity.
        e = np.zeros((0, 2)); diff = np.zeros(1); first_diff = 0.0
        if self.ekf_list and self.end_list and self.t0 is not None:
            te = np.array([t for t, _ in self.ekf_list])
            at = lambda t: self.ekf_list[int(np.clip(np.searchsorted(te, t), 0, len(te) - 1))][1]
            # 1-s stamp resolution: keep the last SLAM pose of each second
            last = {}
            for t, M in self.end_list:
                last[t] = M
            ends = sorted(last.items())
            stamps = [self.t0] + [t for t, _ in ends]
            x = y = yaw = 0.0; pts = [(0.0, 0.0)]; prev = at(stamps[0])
            for t in stamps[1:]:
                cur = at(t); rel = np.linalg.inv(prev) @ cur; prev = cur
                dx, dy, dyaw = rel[0, 3], rel[1, 3], np.arctan2(rel[1, 0], rel[0, 0])
                x += np.cos(yaw) * dx - np.sin(yaw) * dy; y += np.sin(yaw) * dx + np.cos(yaw) * dy; yaw += dyaw
                pts.append((x, y))
            e = np.array(pts)
            diff = np.array([np.hypot(M[0, 3] - e[k + 1, 0], M[1, 3] - e[k + 1, 1])
                             for k, (_, M) in enumerate(ends)])
            first_diff = float(diff[0])
        np.savetxt(os.path.join(OUT, 'ekf_path.csv'), e, delimiter=',', header='x,y', comments='')
        n_lc = len(self.lc.markers) if self.lc else 0
        length = float(np.sum(np.linalg.norm(np.diff(e, axis=0), axis=1))) if len(e) > 1 else 0.0
        slam_len = float(np.sum(np.linalg.norm(np.diff(s, axis=0), axis=1))) if len(s) > 1 else 0.0
        grid_known = 0
        if self.grid is not None:
            g = np.array(self.grid.data, dtype=np.int16).reshape(self.grid.info.height, self.grid.info.width)
            grid_known = int(np.count_nonzero(g > 0))
        summary = dict(vertices=len(s), loop_closure_edges=n_lc, slam_end_pose_msgs=self.n_end,
                       ekf_path_length_m=round(length, 2), slam_path_length_m=round(slam_len, 2),
                       slam_vs_ekf_first_m=round(first_diff, 3), slam_vs_ekf_max_m=round(float(diff.max()), 3),
                       slam_vs_ekf_mean_m=round(float(diff.mean()), 3),
                       slam_vs_ekf_final_m=round(float(diff[-1]), 3),
                       slam_extent_m=[round(float(v), 2) for v in (s.max(0) - s.min(0))] if len(s) else [0, 0],
                       map_nonzero_cells=grid_known,
                       map_size=[self.grid.info.width, self.grid.info.height] if self.grid else None)
        with open(os.path.join(OUT, 'summary.json'), 'w') as f:
            json.dump(summary, f, indent=1)
        try:
            import matplotlib; matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            if self.grid is not None:
                info = self.grid.info
                ext = [info.origin.position.x, info.origin.position.x + info.width * info.resolution,
                       info.origin.position.y, info.origin.position.y + info.height * info.resolution]
                plt.figure(figsize=(8, 8))
                plt.imshow(g, origin='lower', extent=ext, cmap='gray')
                if len(s):
                    plt.plot(s[:, 0], s[:, 1], 'r-', lw=1, label='SLAM')
                plt.legend(); plt.title('occupancyHilbertMap + SLAM path')
                plt.savefig(os.path.join(OUT, 'map.png'), dpi=120); plt.close()
            plt.figure(figsize=(7, 7))
            if len(e): plt.plot(e[:, 0], e[:, 1], 'b-', lw=1, label='EKF dead reckoning (DVL+IMU)')
            if len(s): plt.plot(s[:, 0], s[:, 1], 'r-', lw=1, label='SLAM (FS2D + GTSAM)')
            if self.lc:
                for m in self.lc.markers:
                    if len(m.points) == 2:
                        plt.plot([m.points[0].x, m.points[1].x], [m.points[0].y, m.points[1].y], 'g-', lw=0.5)
            plt.axis('equal'); plt.legend(); plt.title('trajectories (green: loop closures)')
            plt.savefig(os.path.join(OUT, 'trajectory.png'), dpi=120); plt.close()
        except Exception as ex:  # plotting is optional
            print('[recorder] plot failed:', ex)
        print('[recorder] summary ' + json.dumps(summary), flush=True)


def main():
    rclpy.init()
    node = Recorder()
    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *a: stop.update(v=True))
    signal.signal(signal.SIGINT, lambda *a: stop.update(v=True))
    while rclpy.ok() and not stop['v']:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.dump()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
