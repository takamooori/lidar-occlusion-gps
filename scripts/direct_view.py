#!/usr/bin/env python3
"""direct_view.py - スカイマップ（HTML）の秒を入れて、その時刻に重ねた点群を RViz で見る

direct_occlusion.py と同じ計算をその場でやり直す（保存はしない。1 時刻あたり数秒、次の時刻へはすぐ）。
時刻 t は GLIM の最初のフレームからの秒。skymap_direct.html のフレームの秒、CSV の t と同じ。

入力  --bag, --dump。<dump>/analysis/direct/ の direct_occlusion.csv と _rays.npz（計算の設定）を使う。
      direct_compare.csv があれば GNSS の位置と誤差も出す。
RViz（座標は GLIM の地図。glim_inspector の [4] の /glim_map と重ねられる）
  点群   /direct_cloud      重ねた点。赤 = 遮蔽の判定に使った点、灰 = 重ねたが判定に使わなかった点
         /direct_scan       その時刻のスキャン 1 枚（地面なども全部。周りの様子を見る用。計算には使わない）
  印     /direct_path       GLIM の軌跡
         /direct_robot      今の位置（LiDAR）と文字（t・遮蔽率・GNSS の誤差）
         /direct_rays_hit   当たった光線（LiDAR から、その光線をふさいだ点まで）
         /direct_rays_open  空いている光線（長さ --ray-len）
         /direct_gnss       GNSS の位置と誤差の線
  TF map → direct_sensor（RViz の視点がロボットについてくる）
使い方
  python3 direct_view.py --bag ~/ros2_ws/bag/0731 --dump ~/ros2_ws/dump/kitakan_0731-1
  （別のターミナル）rviz2 -d ~/ros2_ws/dump/kitakan_0731-1/analysis/direct/direct_view.rviz
"""

import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import direct_occlusion as D  # noqa: E402
from occlusion_core import compute_occlusion  # noqa: E402

HELP = """
  操作   455      その秒に一番近い時刻へ
         Enter/n  次の時刻    p  前の時刻    +10 / -10  秒で進める・戻す
         max      遮蔽率（15〜90°）が最大の時刻
         s        点群を .ply で保存    h  この説明    q  終了
"""


def _display(cls, name, topic, enabled=True, extra=""):
    return (f"    - Class: rviz_default_plugins/{cls}\n"
            f"      Enabled: {'true' if enabled else 'false'}\n"
            f"      Name: {name}\n"
            f"      Topic:\n"
            f"        Value: {topic}\n" + extra)


_PC = "      Color Transformer: RGB8\n      Size (m): {size}\n      Style: Flat Squares\n      Alpha: {alpha}\n"
RVIZ_CONFIG = ("Visualization Manager:\n  Class: \"\"\n  Displays:\n"
               "    - Class: rviz_default_plugins/Grid\n      Enabled: true\n      Name: Grid\n"
               "      Reference Frame: direct_sensor\n      Cell Size: 5\n      Plane Cell Count: 16\n"
               "      Color: 150; 150; 155\n"
               + _display("PointCloud2", "points used / not used (/direct_cloud)", "/direct_cloud", True,
                          _PC.format(size=0.08, alpha=1))
               + _display("PointCloud2", "current scan (/direct_scan)", "/direct_scan", True,
                          _PC.format(size=0.04, alpha=0.6))
               + _display("MarkerArray", "trajectory (/direct_path)", "/direct_path")
               + _display("MarkerArray", "robot + text (/direct_robot)", "/direct_robot")
               + _display("MarkerArray", "rays hit (/direct_rays_hit)", "/direct_rays_hit")
               + _display("MarkerArray", "rays open (/direct_rays_open)", "/direct_rays_open", False)
               + _display("MarkerArray", "GNSS (/direct_gnss)", "/direct_gnss")
               + _display("PointCloud2", "GLIM map (/glim_map from glim_inspector [4])", "/glim_map", False,
                          "      Color Transformer: FlatColor\n      Color: 120; 130; 140\n"
                          "      Size (m): 0.05\n      Style: Flat Squares\n")
               + "  Global Options:\n    Fixed Frame: map\n    Background Color: 48; 48; 48\n  Name: root\n"
               "  Tools:\n    - Class: rviz_default_plugins/MoveCamera\n"
               "  Views:\n    Current:\n      Class: rviz_default_plugins/Orbit\n      Target Frame: direct_sensor\n"
               "      Distance: 35\n      Pitch: 0.75\n      Yaw: 3.9\n"
               "      Focal Point:\n        X: 0\n        Y: 0\n        Z: 0\n"
               "Window Geometry:\n  Height: 900\n  Width: 1400\n")

RED, GRAY, SCAN = (209, 90, 82), (150, 155, 165), (205, 205, 210)
C_PATH, C_ROBOT, C_HIT, C_OPEN, C_GNSS, C_TEXT = ((0.55, 0.62, 0.70, 0.9), (0.25, 0.56, 0.51, 1.0),
                                                   (0.82, 0.35, 0.32, 0.7), (0.32, 0.47, 0.67, 0.45),
                                                   (0.44, 0.70, 0.45, 1.0), (0.95, 0.95, 0.95, 1.0))


class Session:
    """必要な時刻だけ計算し直す. 先の時刻へは続きから読み、戻るときや遠くへ飛ぶときは読み直す."""

    def __init__(self, files, topic, traj, cfg, rays):
        self.files, self.topic, self.traj, self.cfg, self.rays = files, topic, traj, cfg, rays
        self.t_cur = None

    def _start_time(self, te):
        """この時刻の窓に残りうる一番古いスキャンの少し前（止まっていた時間が長くても足りるように）."""
        tr, c = self.traj, self.cfg
        mt_e, d_e = np.interp(te, tr.st, tr.mtime), np.interp(te, tr.st, tr.dist)
        old = (tr.st < te) & ((mt_e - tr.mtime > c.window_time + 1.0) | (d_e - tr.dist > c.window_dist + 1.0))
        idx = np.flatnonzero(old)
        t_from = tr.st[idx[-1]] if len(idx) else tr.st[0] - 1.0
        return min(t_from, te - c.window_time - 1.0) - 2.0

    def compute(self, te):
        if self.t_cur is None or te < self.t_cur or te - self.t_cur > 30.0:
            self.it = D.iter_topic(self.files, self.topic, t_from=self._start_time(te))
            self.acc = D.Accumulator(self.cfg, self.rays)
            self.pending, self.last = None, None
        while True:                                   # te までのスキャンを足す（本計算と同じく t <= te）
            if self.pending is None:
                nxt = next(self.it, None)
                if nxt is None:
                    break
                try:
                    t, _, xyz, _ = D.parse_custom_msg(nxt[1])
                except ValueError:
                    continue
                self.pending = (t, xyz)
            t, xyz = self.pending
            if t > te:
                break
            self.pending = None
            pose = self.traj.at(t)
            if pose is None:
                continue
            self.acc.add(t, pose, xyz)
            self.last = (t, pose, xyz)
        self.t_cur = te
        pose = self.traj.at(te)
        if pose is None or self.last is None or te - self.last[0] > self.cfg.stale_sec or not self.acc.scans:
            return None
        self.acc.prune(pose)
        if not self.acc.scans:
            return None
        hits, info = self.acc.compute(pose)
        pts_w, loc, keep = self.acc.last_cloud
        return dict(t=te, pose=pose, hits=hits, info=info, pts_w=pts_w, loc=loc, keep=keep, scan=self.last)


def ray_dirs_world(rays, pose, frame):
    if frame == "level":
        yaw = math.atan2(pose.R[1, 0], pose.R[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack([c * rays[:, 0] - s * rays[:, 1], s * rays[:, 0] + c * rays[:, 1], rays[:, 2]])
    return rays @ pose.R.T


def main():
    ap = argparse.ArgumentParser(description="その時刻に重ねた点群を RViz で見る（t を入れる）")
    ap.add_argument("--bag", required=True)
    ap.add_argument("--dump", required=True)
    ap.add_argument("--dir", default=None, help="direct_occlusion の出力フォルダ（既定 <dump>/analysis/direct）")
    ap.add_argument("--topic", default="/livox/lidar2")
    ap.add_argument("--t", type=float, default=None, help="最初に出す秒")
    ap.add_argument("--ray-stride", type=int, default=2, help="出す光線の間引き（2 = 500 本）")
    ap.add_argument("--ray-len", type=float, default=6.0, help="空いている光線の長さ [m]")
    a = ap.parse_args()

    dump = os.path.expanduser(a.dump).rstrip("/")
    ddir = os.path.expanduser(a.dir) if a.dir else os.path.join(dump, "analysis", "direct")
    occ_csv = os.path.join(ddir, "direct_occlusion.csv")
    npz = os.path.join(ddir, "direct_occlusion_rays.npz")
    cmp_csv = os.path.join(ddir, "direct_compare.csv")
    if not (os.path.exists(occ_csv) and os.path.exists(npz)):
        sys.exit(f"先に direct_occlusion.py を実行してください（{occ_csv} が無い）")
    cfg = D.Config(**json.loads(str(np.load(npz)["config"])))
    st, T, _ = D.load_glim_frames(dump)
    traj = D.Trajectory(st, T, cfg.stop_speed, cfg.pose_max_gap)
    rays = D.fibonacci_hemisphere(cfg.n_rays)
    _, el_ray = D.azimuth_elevation(rays)
    O = pd.read_csv(occ_csv)
    O["t"] = O.stamp - st[0]
    O = O[O.valid == 1].reset_index(drop=True)
    step = float(np.median(np.diff(O.t))) if len(O) > 1 else 1.0

    def tl(t):
        """表示用の秒. 1 Hz 以下なら整数に切り捨て（HTML のフレームの秒と同じ）."""
        return f"{math.floor(t)}" if step >= 0.9 else f"{math.floor(t * 10) / 10:.1f}"
    C = pd.read_csv(cmp_csv) if os.path.exists(cmp_csv) else None
    sess = Session(D.bag_files(a.bag), a.topic, traj, cfg, rays)

    # ---- ROS ----
    import rclpy
    from geometry_msgs.msg import Point
    from sensor_msgs.msg import PointCloud2, PointField
    from visualization_msgs.msg import Marker, MarkerArray
    try:
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import TransformBroadcaster
    except ImportError:
        TransformBroadcaster = None

    rviz_path = os.path.join(ddir, "direct_view.rviz")
    old = open(rviz_path).read() if os.path.exists(rviz_path) else ""
    if "/direct_rays_hit" not in old:          # 無いか古い形のときだけ作る（RViz で保存した設定は消さない）
        with open(rviz_path, "w") as fp:
            fp.write(RVIZ_CONFIG)

    def cloud_msg(xyz, col):
        rgb = ((col[:, 0].astype(np.uint32) << 16) | (col[:, 1].astype(np.uint32) << 8)
               | col[:, 2].astype(np.uint32)).view(np.float32)
        arr = np.zeros(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
        arr["x"], arr["y"], arr["z"] = np.asarray(xyz, np.float32).T
        arr["rgb"] = rgb
        m = PointCloud2()
        m.header.frame_id = "map"
        m.height, m.width = 1, len(arr)
        m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, n in enumerate(["x", "y", "z", "rgb"])]
        m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 16, 16 * len(arr), True
        m.data = arr.tobytes()
        return m

    def marker(ns, typ, rgba, scale, mid=0):
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)        # ROS のメッセージは float しか受け付けない
        m.color.r, m.color.g, m.color.b, m.color.a = (float(v) for v in rgba)
        return m

    def array(*markers):
        arr = MarkerArray()
        clear = Marker()
        clear.action = 3                                   # DELETEALL（前の時刻の印を消す）
        arr.markers = [clear] + [m for m in markers if m is not None]
        return arr

    def P(v):
        return Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))

    path = marker("path", Marker.LINE_STRIP, C_PATH, (0.08, 0, 0))
    path.points = [P(v) for v in np.column_stack([T[::3, 0, 3], T[::3, 1, 3], T[::3, 2, 3]])]
    sel = np.arange(len(rays))[::max(1, a.ray_stride)]

    def hit_points_world(r):
        """当たった光線ごとに、その光線をふさいだ点（一番近い点）の地図上の位置."""
        loc_k, w_k = r["loc"][r["keep"]], r["pts_w"][r["keep"]]
        up = np.flatnonzero(loc_k[:, 2] > 0)
        res = compute_occlusion(loc_k[up], rays=rays, max_dist=cfg.max_dist, min_dist=cfg.min_dist,
                                el_min_deg=cfg.el_min, angle_deg=cfg.angle, track_hits=True)
        idx = res.ray_hit_point_idx
        out = np.full((len(rays), 3), np.nan)
        ok = idx >= 0
        out[ok] = w_k[up][idx[ok]]
        return out

    def build(r):
        pose, p = r["pose"], r["pose"].p
        msgs = {"cloud": cloud_msg(r["pts_w"], np.where(r["keep"][:, None], RED, GRAY).astype(np.uint8))}
        _, sp, xyz = r["scan"]
        q = xyz[np.isfinite(xyz).all(1)]
        rr = np.linalg.norm(q, axis=1)
        q = D.voxel_downsample(q[(rr > 0.3) & (rr < 40.0)], 0.1)
        w = q @ sp.R.T + sp.p
        msgs["scan"] = cloud_msg(w, np.tile(SCAN, (len(w), 1)).astype(np.uint8))
        msgs["path"] = array(path)

        robot = marker("robot", Marker.SPHERE, C_ROBOT, (0.5, 0.5, 0.5))
        robot.pose.position = P(p)
        o = r["row"]
        txt = f"t = {tl(r['t'] - st[0])} s\nocc {o['occ_all']:.2f}  (15-90: {o['occ_e15_90']:.2f})"
        g = r.get("gnss")
        gm = gl = None
        if g is not None:
            txt += f"\nGNSS error {g['err']:.2f} m"
            ant = np.array([g["gnss_wx"], g["gnss_wy"], p[2]])
            gm = marker("gnss", Marker.SPHERE, C_GNSS, (0.4, 0.4, 0.4))
            gm.pose.position = P(ant)
            gl = marker("gnss_error", Marker.LINE_LIST, C_GNSS, (0.05, 0, 0), 1)
            gl.points = [P(p), P(ant)]
        text = marker("text", Marker.TEXT_VIEW_FACING, C_TEXT, (0, 0, 0.6), 1)
        text.pose.position = P(p + np.array([0, 0, 3.5]))
        text.text = txt
        msgs["robot"] = array(robot, text)
        msgs["gnss"] = array(gm, gl)

        hp = r["hit_pts"][sel]
        hit = r["hits"][sel] & np.isfinite(hp).all(1)
        mh = marker("rays_hit", Marker.LINE_LIST, C_HIT, (0.03, 0, 0))
        for e in hp[hit]:
            mh.points += [P(p), P(e)]
        msgs["rays_hit"] = array(mh)
        dirs = ray_dirs_world(rays[sel], pose, cfg.frame) * a.ray_len
        mo = marker("rays_open", Marker.LINE_LIST, C_OPEN, (0.03, 0, 0))
        for d in dirs[~r["hits"][sel]]:
            mo.points += [P(p), P(p + d)]
        msgs["rays_open"] = array(mo)
        msgs["tf"] = (p, math.atan2(pose.R[1, 0], pose.R[0, 0]))
        return msgs

    rclpy.init()
    node = rclpy.create_node("direct_view")
    pubs = {k: node.create_publisher(PointCloud2, f"/direct_{k}", 10) for k in ("cloud", "scan")}
    pubs.update({k: node.create_publisher(MarkerArray, f"/direct_{k}", 10)
                 for k in ("path", "robot", "rays_hit", "rays_open", "gnss")})
    tfb = TransformBroadcaster(node) if TransformBroadcaster else None
    state = {"msgs": None, "stop": False}
    lock = threading.Lock()

    def worker():
        while not state["stop"] and rclpy.ok():
            with lock:
                msgs = state["msgs"]
            if msgs is not None:
                now = node.get_clock().now().to_msg()
                for k, pub in pubs.items():
                    msg = msgs[k]
                    for m in (msg.markers if hasattr(msg, "markers") else [msg]):
                        m.header.stamp = now
                    pub.publish(msg)
                if tfb is not None:
                    p, yaw = msgs["tf"]
                    tf = TransformStamped()
                    tf.header.stamp, tf.header.frame_id, tf.child_frame_id = now, "map", "direct_sensor"
                    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, p)
                    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                    tfb.sendTransform(tf)
            time.sleep(0.5)

    threading.Thread(target=worker, daemon=True).start()

    print()
    print(f"  時刻   {len(O)} 個（t = {tl(O.t.iloc[0])} 〜 {tl(O.t.iloc[-1])} s）")
    print(f"  設定   計算したときと同じ（{cfg.frame} / {cfg.stop_mode} / {cfg.window_dist:.0f} m・{cfg.window_time:.0f} s）")
    print(f"  GNSS   {'あり' if C is not None else 'なし（direct_compare.py を実行すると出る）'}")
    print()
    print(f"  RViz   rviz2 -d {rviz_path}")
    if tfb is None:
        print("         （tf2_ros が無いので、視点はロボットについてきません）")
    print(HELP)

    cur = {"i": None, "res": None}
    BL = list(zip(D.BAND_EDGES[:-1], D.BAND_EDGES[1:]))

    def show(i):
        o = O.iloc[i]
        t0w = time.perf_counter()
        r = sess.compute(float(o.stamp))
        if r is None:
            print(f"\n  t = {tl(o.t)} s   点群がありません（姿勢が無いか、スキャンが途切れている）\n")
            return
        r["row"] = o
        r["hit_pts"] = hit_points_world(r)
        b = D.band_occ(r["hits"], el_ray)
        same = abs(b["occ_all"] - o.occ_all) < 5e-4 and abs(b["occ_e15_90"] - o.occ_e15_90) < 5e-4
        if C is not None:
            j = int(np.argmin(np.abs(C.stamp.values - o.stamp)))
            if abs(C.stamp.values[j] - o.stamp) < 0.05 and np.isfinite(C.err.values[j]):
                r["gnss"] = C.iloc[j].to_dict()
        msgs = build(r)
        with lock:
            state["msgs"] = msgs
        cur["i"], cur["res"] = i, r

        info, pose = r["info"], r["pose"]
        g = r.get("gnss")
        print()
        print(f"  ── t = {tl(o.t)} s " + "─" * 40)
        print(f"  遮蔽率   全体 {b['occ_all']:.2f}    15〜90° {b['occ_e15_90']:.2f}"
              + ("" if same else "    ※ CSV と違う"))
        print("  帯       " + "".join(f"{f'{lo}-{hi}':>7s}" for lo, hi in BL))
        print("           " + "".join(f"{b[f'occ_e{lo:02d}_{hi:02d}']:7.2f}" for lo, hi in BL))
        if g is not None:
            print(f"  GNSS     誤差 {g['err']:.2f} m    {g.get('pos_type', '')}")
        print(f"  重ねた   {info['window_dist']:.1f} m / {info['window_sec']:.1f} s    点 {info['n_points']:,}"
              + ("    止まっている" if not pose.moving else ""))
        print(f"  位置     ({pose.p[0]:.1f}, {pose.p[1]:.1f})    計算 {time.perf_counter() - t0w:.1f} s")
        print()

    def nearest(tq):
        if step >= 0.9:                                   # 整数の秒（HTML の表示）で選ぶ
            m = np.flatnonzero(np.floor(O.t.values) == math.floor(tq))
            if len(m):
                return int(m[0])
        return int(np.argmin(np.abs(O.t.values - tq)))

    show(nearest(a.t) if a.t is not None else 0)
    while True:
        try:
            cmd = input("  > ").strip().lower()
        except EOFError:
            break
        i = cur["i"] if cur["i"] is not None else 0
        if cmd == "q":
            break
        if cmd in ("", "n"):
            show(min(i + 1, len(O) - 1))
        elif cmd == "p":
            show(max(i - 1, 0))
        elif cmd == "max":
            show(int(O.occ_e15_90.values.argmax()))
        elif cmd == "h":
            print(HELP)
        elif cmd == "s":
            r = cur["res"]
            if r is not None:
                path_ = os.path.join(ddir, "clouds", f"cloud_t{tl(r['t'] - st[0])}.ply")
                D.write_ply(path_, r["loc"], r["keep"])
                print(f"  保存   {path_}（LiDAR が原点、x = 前、z = 上）\n")
        elif cmd[:1] in "+-" and cmd[1:].replace(".", "", 1).isdigit():
            show(nearest(O.t.values[i] + float(cmd)))
        else:
            try:
                show(nearest(float(cmd)))
            except ValueError:
                print("  わからない入力です（h で説明）")
    state["stop"] = True
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
