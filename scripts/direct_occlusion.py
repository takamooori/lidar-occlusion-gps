#!/usr/bin/env python3
"""direct_occlusion.py - bag の上向き LiDAR を直接蓄積して遮蔽率を出す（オフライン）

実機の occlusion_rate ノードと同じ考え方（スキャンを直近 5 m 分ためて、上半球に光線を飛ばす）を
bag と GLIM の姿勢で計算し直す。光線が当たったかの判定は occlusion_core.compute_occlusion
（地図からの値・スカイマップと同じ判定）。

入力
  --bag        bag のフォルダ（sqlite3 の *.db3）。/livox/lidar2 = livox_ros_driver2/msg/CustomMsg
  --dump       GLIM の dump。各 data.txt の frame_* にある 10 Hz の T_world_lidar を姿勢に使う
  --times-csv  遮蔽率を出す時刻（extract_gps_raw.py の gps_raw.csv の stamp 列）。省略時は --rate [Hz]
出力（--out のフォルダ。省略時は <dump>/analysis/direct）
  direct_occlusion.csv       時刻ごとの位置・傾き・速さ・遮蔽率（全体と 15° 帯）。t = GLIM の最初のフレームからの秒
  direct_occlusion_rays.npz  光線ごとの当たり（帯の区切りは後から自由に変えられる）
  skymap_direct.html         スカイマップ・ブラウザ（export_skymap_html.py と同じ画面。フレームの秒は t と同じ）
  ※ その時刻に重ねた点群は direct_view.py（RViz）で t を入れて見る。GNSS との比較は direct_compare.py

実機のノードとの違い
  - 姿勢        : /odom/combine（平面の位置と向き）→ GLIM の 6 自由度（傾きも入る）
  - 仰角の基準  : --frame level（既定）= 重力に対する水平。sensor = LiDAR の座標（実機と同じ）
  - 止まったとき: --stop-mode pause（既定）= 止まっている間は「時間で捨てる」時計を止める。
                  止まっている間に録ったスキャンは直近 window_time 秒分だけ残す。
                  node = 実機と同じ（走行距離 window_dist か 時間 window_time を超えたら捨てる）
  - 点の下限    : --el-min 0（既定）。実機・occlusion_core の既定は 15°
  - 判定        : 1° 格子の近似ではなく occlusion_core（点と光線の角度で判定）

使い方（lidar_occlusion_gps/scripts で実行。occlusion_core.py・export_skymap_html.py を使う）
  # まず読み取りの確認だけ（数秒）
  python3 direct_occlusion.py --bag ~/ros2_ws/bag/0731 --dump ~/ros2_ws/dump/kitakan_0731-1 --check
  # 本計算（GNSS の時刻ごと）
  python3 direct_occlusion.py --bag ~/ros2_ws/bag/0731 --dump ~/ros2_ws/dump/kitakan_0731-1 \
      --times-csv ~/ros2_ws/dump/kitakan_0731-1/analysis/gps_raw.csv
  # HTML だけ作り直す（保存済みの CSV と npz から。数秒。--bag はいらない）
  python3 direct_occlusion.py --dump ~/ros2_ws/dump/kitakan_0731-1 --html-only
"""

import argparse
import collections
import csv
import datetime
import glob
import json
import math
import os
import re
import sqlite3
import struct
import sys
import time
from dataclasses import dataclass, asdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from occlusion_core import compute_occlusion, fibonacci_hemisphere, azimuth_elevation  # noqa: E402

BAND_EDGES = [0, 15, 30, 45, 60, 75, 90]   # CSV に出す帯（光線ごとの結果は npz に全部残す）


# ======================================================================
# GLIM の姿勢（data.txt の frame_* を全部読む）
# ======================================================================
_MAT = r"\s*" + r"\s+".join([r"([-+\d.eE]+)"] * 16)
_RE_STAMP = re.compile(r"stamp:\s*([\d.]+)")
_RE_TWL = re.compile(r"T_world_lidar:\s*\n" + _MAT)
_RE_TOL = re.compile(r"T_odom_lidar:\s*\n" + _MAT)


def load_glim_frames(dump_dir):
    """dump の全 data.txt から (stamp, T_world_lidar) を集める. 戻り値: stamps (n,), T (n,4,4)."""
    files = sorted(glob.glob(os.path.join(dump_dir, "[0-9]" * 6, "data.txt")))
    if not files:
        raise FileNotFoundError(f"data.txt が見つかりません: {dump_dir}")
    stamps, mats, n_odom = [], [], 0
    for f in files:
        with open(f) as fp:
            txt = fp.read()
        for blk in re.split(r"\nframe_\d+\s*\n", txt)[1:]:
            ms = _RE_STAMP.search(blk)
            mt = _RE_TWL.search(blk)
            if mt is None:
                mt = _RE_TOL.search(blk)
                n_odom += mt is not None
            if ms and mt:
                stamps.append(float(ms.group(1)))
                mats.append(np.array([float(v) for v in mt.groups()]).reshape(4, 4))
    if not stamps:
        raise RuntimeError("data.txt から姿勢を読めませんでした（frame_* / T_world_lidar を確認）")
    if n_odom:
        print(f"WARNING: T_world_lidar が無いフレーム {n_odom} 個は T_odom_lidar を使用")
    st = np.array(stamps)
    T = np.array(mats)
    st, idx = np.unique(st, return_index=True)    # submap の境目の重複を除く（時刻順にもなる）
    return st, T[idx], len(files)


def _mat2quat(m):
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def _quat2mat(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def _slerp(q0, q1, a):
    d = float(np.dot(q0, q1))
    if d < 0.0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(min(d, 1.0))
    return (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)


@dataclass
class Pose:
    t: float
    p: np.ndarray        # (3,) world 位置
    R: np.ndarray        # (3,3) world ← lidar
    d: float             # 走行距離 [m]（3 次元）
    mt: float            # 動いている時間の累計 [s]（止まっている間は進まない）
    v: float             # 速さ [m/s]
    moving: bool

    def euler_deg(self):
        R = self.R
        yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 0]))))
        roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
        return yaw, pitch, roll, tilt


class Trajectory:
    """GLIM の 10 Hz の姿勢を時刻で補間する（位置は線形、回転は slerp）."""

    def __init__(self, st, T, stop_speed, max_gap, speed_win=0.5):
        self.st, self.max_gap = st, max_gap
        self.p = T[:, :3, 3].copy()
        q = np.array([_mat2quat(m) for m in T[:, :3, :3]])
        for k in range(1, len(q)):                    # 符号をそろえる（補間で遠回りしない）
            if np.dot(q[k], q[k - 1]) < 0:
                q[k] = -q[k]
        self.q = q
        step = np.r_[0.0, np.linalg.norm(np.diff(self.p, axis=0), axis=1)]
        self.dist = np.cumsum(step)
        lo = np.clip(st - speed_win, st[0], st[-1])
        hi = np.clip(st + speed_win, st[0], st[-1])
        self.speed = np.linalg.norm(self._lin_vec(hi) - self._lin_vec(lo), axis=1) / np.maximum(hi - lo, 1e-3)
        self.moving = self.speed >= stop_speed
        dt = np.r_[0.0, np.diff(st)]
        self.mtime = np.cumsum(np.where(self.moving, dt, 0.0))

    def _lin_vec(self, tq):
        return np.column_stack([np.interp(tq, self.st, self.p[:, k]) for k in range(3)])

    def at(self, t):
        st = self.st
        if t < st[0] or t > st[-1]:
            return None
        i = int(np.searchsorted(st, t))
        i = min(max(i, 1), len(st) - 1)
        t0, t1 = st[i - 1], st[i]
        if t1 - t0 > self.max_gap:
            return None
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        lin = lambda arr: (1 - a) * arr[i - 1] + a * arr[i]  # noqa: E731
        q = _slerp(self.q[i - 1], self.q[i], a)
        return Pose(t, lin(self.p), _quat2mat(q), float(lin(self.dist)), float(lin(self.mtime)),
                    float(lin(self.speed)), bool(self.moving[i if a >= 0.5 else i - 1]))


# ======================================================================
# bag（sqlite3）と livox_ros_driver2/msg/CustomMsg の読み取り
# ======================================================================
# CustomPoint: uint32 offset_time, float32 x, y, z, uint8 reflectivity, tag, line
# CDR では次の要素の uint32 の前に 1 バイト詰め物が入るので 1 点 20 バイト（最後の点だけ 19 バイト）
_PT20 = np.dtype({"names": ["t", "x", "y", "z", "refl", "tag", "line"],
                  "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                  "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 20})
_PT19 = np.dtype({"names": _PT20.names, "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                  "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": 19})


def parse_custom_msg(buf):
    """CustomMsg の CDR（little endian）を numpy で直接読む（rclpy の 1 点ずつの変換より速い）.

    戻り値: (header の時刻 [s], timebase [ns], xyz (N,3) float32, tag (N,) uint8)
    並びが想定と違えば ValueError（--check で rclpy の結果と突き合わせられる）.
    """
    if len(buf) < 8 or buf[0] != 0 or buf[1] != 1:
        raise ValueError("CDR little endian ではありません")
    b = memoryview(buf)[4:]
    sec, nsec, slen = struct.unpack_from("<iII", b, 0)
    base = 12 + slen                                  # frame_id の後
    for align in (8, 4):                              # uint64 の揃え（XCDR1 は 8）
        off = (base + align - 1) // align * align
        if off + 20 > len(b):
            continue
        timebase, point_num = struct.unpack_from("<QI", b, off)
        o = off + 8 + 4 + 1 + 3                       # timebase, point_num, lidar_id, rsvd[3]
        (n,) = struct.unpack_from("<I", b, o)
        o += 4
        if n != point_num:
            continue
        rem = len(b) - o
        if n == 0:
            return sec + nsec * 1e-9, timebase, np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
        if 20 * n - 1 <= rem <= 20 * n + 3:
            pts = np.frombuffer(bytes(b[o:o + 20 * n - 1]) + b"\x00", dtype=_PT20, count=n)
        elif rem == 19 * n:
            pts = np.frombuffer(bytes(b[o:o + 19 * n]), dtype=_PT19, count=n)
        else:
            continue
        xyz = np.column_stack([pts["x"], pts["y"], pts["z"]]).astype(np.float32)
        return sec + nsec * 1e-9, timebase, xyz, pts["tag"].copy()
    raise ValueError("CustomMsg の並びが想定と違います（--check で確認してください）")


def bag_files(bag):
    bag = os.path.expanduser(bag)
    if os.path.isfile(bag):
        return [bag]
    files = glob.glob(os.path.join(bag, "*.db3"))
    num = lambda f: int(m.group(1)) if (m := re.search(r"_(\d+)\.db3$", f)) else 0  # noqa: E731
    files.sort(key=lambda f: (num(f), f))
    if not files:
        raise FileNotFoundError(f"*.db3 が見つかりません: {bag}（mcap は未対応）")
    return files


def iter_topic(files, topic, t_from=None):
    """(受信時刻 ns, CDR bytes) を時刻順に返す."""
    found = False
    for f in files:
        con = sqlite3.connect(f"file:{f}?mode=ro", uri=True)
        row = con.execute("SELECT id FROM topics WHERE name=?", (topic,)).fetchone()
        if row is None:
            con.close()
            continue
        found = True
        q, prm = "SELECT timestamp, data FROM messages WHERE topic_id=?", [row[0]]
        if t_from is not None:
            q += " AND timestamp>=?"
            prm.append(int(t_from * 1e9))
        # 時刻の索引があるときだけ並べ替える（無いと点群ごと一時領域で並べ替えて遅くなるため、録った順のまま読む）
        has_idx = con.execute("SELECT 1 FROM sqlite_master WHERE type='index' AND tbl_name='messages' "
                              "AND sql LIKE '%timestamp%'").fetchone()
        for ts, data in con.execute(q + (" ORDER BY timestamp" if has_idx else ""), prm):
            yield ts, data
        con.close()
    if not found:
        raise RuntimeError(f"bag に {topic} がありません")


# ======================================================================
# 直接蓄積
# ======================================================================
def voxel_downsample(pts, size):
    """ボクセルごとに 1 点だけ残す（occlusion_rate.py と同じ。代表点は元の点）."""
    if len(pts) == 0 or size <= 0.0:
        return pts
    keys = np.floor(pts / size).astype(np.int64)
    keys -= keys.min(axis=0)
    span = keys.max(axis=0) + 1
    flat = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
    _, idx = np.unique(flat, return_index=True)
    return pts[idx]


@dataclass
class Config:
    window_dist: float = 5.0
    window_time: float = 5.0
    stop_mode: str = "pause"
    stop_speed: float = 0.05
    voxel: float = 0.3
    min_dist: float = 1.5
    max_dist: float = 30.0
    el_min: float = 0.0
    angle: float = 5.0
    n_rays: int = 1000
    frame: str = "level"
    add_z_min: float = 0.0
    pose_max_gap: float = 0.35
    stale_sec: float = 1.0


Scan = collections.namedtuple("Scan", "t d mt stationary w")


class Accumulator:
    def __init__(self, cfg, rays):
        self.c, self.rays = cfg, rays
        self.scans = collections.deque()
        self.sin_el = math.sin(math.radians(cfg.el_min))

    def add(self, t, pose, xyz):
        c = self.c
        p = xyz[np.isfinite(xyz).all(axis=1)]
        r = np.linalg.norm(p, axis=1)
        p = p[(r > c.min_dist) & (r < c.max_dist + c.window_dist)]   # 自分の車体・遠すぎる点
        zrel = p @ pose.R[2] if c.frame == "level" else p[:, 2]        # センサより下の点は捨てる
        p = voxel_downsample(p[zrel > c.add_z_min], c.voxel)
        w = (p @ pose.R.T + pose.p).astype(np.float32)
        self.scans.append(Scan(t, pose.d, pose.mt, not pose.moving, w))

    def prune(self, pose):
        c, s = self.c, self.scans
        if c.stop_mode == "node":
            while s and (pose.d - s[0].d > c.window_dist or pose.t - s[0].t > c.window_time):
                s.popleft()
            return
        keep = [x for x in s
                if pose.d - x.d <= c.window_dist
                and pose.mt - x.mt <= c.window_time
                and not (x.stationary and pose.t - x.t > c.window_time)]
        if len(keep) != len(s):
            self.scans = collections.deque(keep)

    def compute(self, pose):
        c = self.c
        pts = voxel_downsample(np.concatenate([x.w for x in self.scans]), c.voxel)
        rel = pts.astype(np.float64) - pose.p
        if c.frame == "level":           # 向きだけ回す（上下は重力の向きのまま）
            yaw = math.atan2(pose.R[1, 0], pose.R[0, 0])
            cy, sy = math.cos(yaw), math.sin(yaw)
            loc = np.column_stack([cy * rel[:, 0] + sy * rel[:, 1],
                                   -sy * rel[:, 0] + cy * rel[:, 1], rel[:, 2]])
        else:                            # LiDAR の座標（実機と同じ）
            loc = rel @ pose.R
        d = np.linalg.norm(loc, axis=1)
        keep = (d > c.min_dist) & (d < c.max_dist) & (loc[:, 2] > self.sin_el * d)
        res = compute_occlusion(loc[keep], rays=self.rays, max_dist=c.max_dist, min_dist=c.min_dist,
                                el_min_deg=c.el_min, angle_deg=c.angle, track_hits=False)
        s = self.scans
        info = dict(n_scans=len(s), n_points=int(keep.sum()),
                    window_dist=s[-1].d - s[0].d, window_sec=s[-1].t - s[0].t)
        self.last_cloud = (pts, loc.astype(np.float32), keep)   # 表示用（地図の座標・センサが原点の座標・判定に使ったか）
        return res.ray_hit_mask.copy(), info


# ======================================================================
# 確認モード
# ======================================================================
def run_check(args, files, traj):
    print(f"bag: {len(files)} ファイル  先頭={os.path.basename(files[0])}")
    con = sqlite3.connect(f"file:{files[0]}?mode=ro", uri=True)
    for name, typ in con.execute("SELECT name, type FROM topics ORDER BY name"):
        mark = "  <-" if name == args.topic else ""
        print(f"  {name:28s} {typ}{mark}")
    con.close()

    n_ok, dts, stamps, first = 0, [], [], None
    allxyz, alltag = [], []
    for k, (ts, data) in enumerate(iter_topic(files, args.topic)):
        if k >= args.check_n:
            break
        t, tb, xyz, tag = parse_custom_msg(data)
        if first is None:
            first = (data, xyz, t, tb, ts)
        n_ok += 1
        stamps.append(t)
        j = int(np.argmin(np.abs(traj.st - t)))
        dts.append(t - traj.st[j])
        allxyz.append(xyz)
        alltag.append(tag)
    if first is None:
        sys.exit(f"{args.topic} のメッセージがありません")
    data, xyz0, t0, tb0, ts0 = first
    print(f"\n読めたメッセージ: {n_ok}  1 通目の点数: {len(xyz0)}")
    print(f"  header の時刻 - 受信時刻   = {t0 - ts0 * 1e-9:+.3f} s")
    print(f"  header の時刻 - timebase   = {t0 - tb0 * 1e-9:+.3f} s")
    print(f"  メッセージの間隔の中央値   = {np.median(np.diff(stamps)):.3f} s")
    xyz = np.concatenate(allxyz)
    r = np.linalg.norm(xyz, axis=1)
    el = np.degrees(np.arcsin(np.clip(xyz[:, 2] / np.maximum(r, 1e-6), -1, 1)))[r > 0.1]
    print(f"  距離 [m]  : 中央値={np.median(r):.1f}  0 の点={100 * (r < 0.1).mean():.1f}%")
    print(f"  仰角 [deg]: 1%={np.percentile(el, 1):+.1f}  50%={np.median(el):+.1f}  99%={np.percentile(el, 99):+.1f}"
          "   （MID-360 なら おおむね -7〜+52）")
    tags, cnt = np.unique(np.concatenate(alltag), return_counts=True)
    print("  tag       : " + "  ".join(f"{int(a)}:{100 * b / cnt.sum():.1f}%" for a, b in zip(tags, cnt)))
    dts = np.abs(np.array(dts))
    print(f"\nGLIM の姿勢（{len(traj.st)} フレーム, {traj.st[0]:.2f} 〜 {traj.st[-1]:.2f}）との時刻差")
    print(f"  最も近いフレームとの差: 中央値={np.median(dts) * 1e3:.1f} ms  最大={dts.max() * 1e3:.1f} ms")
    if np.median(dts) > 0.02:
        print("  WARNING: 時刻が合っていません。bag と dump の組み合わせ・GLIM の時刻の取り方を確認してください")
    try:
        from rclpy.serialization import deserialize_message
        from livox_ros_driver2.msg import CustomMsg
        m = deserialize_message(data, CustomMsg)
        ref = np.array([[q.x, q.y, q.z] for q in m.points[:2000]], dtype=np.float32)
        same = len(m.points) == len(xyz0) and np.array_equal(ref, xyz0[:len(ref)])
        print(f"\nrclpy での読み取りと一致: {'OK' if same else 'NG（並びの想定が違う）'}")
    except ImportError:
        print("\n（rclpy / livox_ros_driver2 を読み込めないので、rclpy との突き合わせは省略）")


# ======================================================================
# 本体
# ======================================================================
def band_occ(hits, el):
    out = {"occ_all": float(hits.mean())}
    for lo, hi in zip(BAND_EDGES[:-1], BAND_EDGES[1:]):
        m = (el >= lo) & ((el < hi) if hi < 90 else (el <= hi))
        out[f"occ_e{lo:02d}_{hi:02d}"] = float(hits[m].mean()) if m.any() else float("nan")
    m = el >= 15
    out["occ_e15_90"] = float(hits[m].mean())
    return out


def cloud_colors(loc, keep):
    """表示用の点と色. 赤 = 遮蔽の判定に使った点（1.5〜30 m・水平より上）、灰 = それ以外、緑の線 = 前方向（1 m）."""
    arrow = np.column_stack([np.linspace(0, 1, 21), np.zeros(21), np.zeros(21)]).astype(np.float32)
    xyz = np.concatenate([loc, arrow]).astype(np.float32)
    col = np.where(keep[:, None], [209, 90, 82], [170, 175, 185])
    col = np.concatenate([col, np.tile([63, 142, 131], (len(arrow), 1))]).astype(np.uint8)
    return xyz, col


def write_ply(path, loc, keep):
    """重ねた点群を .ply で保存. センサが原点、x = 前、z = 上（色は cloud_colors）."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    xyz, col = cloud_colors(loc, keep)
    v = np.zeros(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                  ("r", "u1"), ("g", "u1"), ("b", "u1")])
    v["x"], v["y"], v["z"] = xyz.T
    v["r"], v["g"], v["b"] = col.T
    head = ("ply\nformat binary_little_endian 1.0\n"
            f"element vertex {len(v)}\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
    with open(path, "wb") as fp:
        fp.write(head.encode("ascii"))
        fp.write(v.tobytes())


HTML_BAND_MIN = 15.0   # スカイマップの遮蔽率は 15〜90° の光線だけで数える（15° 未満は灰色で表示し、分母にも入れない）


def _sub(html, old, new):
    if old not in html:
        raise RuntimeError(f"export_skymap_html.TEMPLATE に見つかりません: {old[:50]}")
    return html.replace(old, new)


def write_html(path, dump_name, rows, hits, el_ray, az_ray, cfg, north_az, stride, t0):
    from export_skymap_html import TEMPLATE
    masked = el_ray < HTML_BAND_MIN
    R = int((~masked).sum())
    step = float(np.median(np.diff([r["stamp"] for r in rows]))) if len(rows) > 1 else 1.0
    tlabel = (lambda t: f"{math.floor(t)}") if step >= 0.9 else (lambda t: f"{math.floor(t * 10) / 10:.1f}")   # 1 Hz なら整数に切り捨て
    bands = [f"occ_e{lo:02d}_{hi:02d}" for lo, hi in zip(BAND_EDGES[:-1], BAND_EDGES[1:])]
    frames = []
    for row, h in list(zip(rows, hits))[::max(1, stride)]:
        if not row["valid"]:
            continue
        status = np.where(masked, 2, np.where(h, 1, 0))
        nhit = int((status == 1).sum())
        b = band_occ(np.asarray(h, bool), el_ray)
        t = row["stamp"] - t0
        frames.append({"label": tlabel(t) + "s", "t": round(t, 2), "stamp": round(row["stamp"], 2),
                       "occ": round(nhit / R, 4), "nhit": nhit, "nray": R,
                       "occ_all": round(b["occ_all"], 4), "bands": [round(b[c], 3) for c in bands],
                       "x": round(row["x"], 3), "y": round(row["y"], 3),
                       "status": "".join(chr(48 + int(s)) for s in status)})
    data = {"meta": {"dump": f"{dump_name} / 直接蓄積", "n_rays": len(el_ray), "el_min": HTML_BAND_MIN,
                     "point_el_min": cfg.el_min, "north_az": north_az, "max_dist": cfg.max_dist,
                     "min_dist": cfg.min_dist, "angle": cfg.angle, "stride": stride,
                     "band_labels": [f"{lo}〜{hi}" for lo, hi in zip(BAND_EDGES[:-1], BAND_EDGES[1:])],
                     "generated": datetime.datetime.now().strftime("%Y-%m-%d %H:%M")},
            "az": [round(float(a), 2) for a in az_ray - north_az],
            "el": [round(float(e), 2) for e in el_ray], "frames": frames}
    html = TEMPLATE
    # 見出し・ラベル
    html = _sub(html, "キーフレーム位置（GLIM軌跡 · 遮蔽率カラー）", "評価時刻の位置（GLIM軌跡 · 15〜90° の遮蔽率カラー）")
    html = _sub(html, '<span class="k">遮蔽率 occ</span>', '<span class="k">遮蔽率（15〜90°）</span>')
    html = _sub(html, '<span class="k">ヒット / 全レイ</span>', '<span class="k">当たり / 光線（15〜90°）</span>')
    html = _sub(html, '<span class="k">stamp</span>', '<span class="k">t</span>')
    html = _sub(html, "mask外(仰角&lt;", "計算外(仰角&lt;")
    html = _sub(html, "ml.textContent='mask角='", "ml.textContent='下限='")
    # 全体と帯ごとの値
    html = _sub(html, '<div class="occbar"><i id="occbar"></i></div>',
                '<div class="occbar"><i id="occbar"></i></div>\n'
                '        <div class="hint" id="bandv" style="font-family:var(--mono);color:var(--muted)"></div>')
    # t を入れて飛ぶ
    html = _sub(html, '<input type="number" id="num" min="0" value="0"></div>',
                '<input type="number" id="num" min="0" value="0"></div>\n'
                '          <div class="row"><label class="lbl">t [s]</label>\n'
                '            <input type="number" id="tin" step="0.1" placeholder="秒">\n'
                '            <button id="tgo">移動</button></div>')
    # 表示の中身
    html = _sub(html, "const DATA = __DATA__;", "const DATA = __DATA__;\nconst BANDS = DATA.meta.band_labels || [];")
    html = _sub(html, "document.getElementById('hitv').textContent=fr.nhit+' / '+N_RAYS;",
                "document.getElementById('hitv').textContent=fr.nhit+' / '+(fr.nray||N_RAYS);")
    html = _sub(html, "document.getElementById('framev').textContent=fr.label;",
                "document.getElementById('framev').textContent=cur;")
    html = _sub(html, "document.getElementById('stampv').textContent=(fr.stamp!=null?fr.stamp:'–');",
                "document.getElementById('stampv').textContent=fr.t.toFixed(1)+' s';\n"
                "  document.getElementById('bandv').innerHTML='全体（0〜90°） '+fr.occ_all.toFixed(3)+'<br>'"
                "+BANDS.map((b,i)=>b+'° '+fr.bands[i].toFixed(2)).join(' · ');")
    html = _sub(html, "setFrame(0);\n</script>",
                "function gotoT(){const v=parseFloat(document.getElementById('tin').value);if(isNaN(v))return;\n"
                "  let b=0,d=Infinity;FRAMES.forEach((f,i)=>{const e=Math.abs(f.t-v);if(e<d){d=e;b=i;}});stop();setFrame(b);}\n"
                "document.getElementById('tgo').onclick=gotoT;\n"
                "document.getElementById('tin').addEventListener('keydown',e=>{if(e.key==='Enter')gotoT();});\n"
                "setFrame(0);\n</script>")
    html = html.replace("__DATA__", json.dumps(data, ensure_ascii=False, separators=(",", ":")))
    with open(path, "w", encoding="utf-8") as fp:
        fp.write(html)
    return len(frames)


def write_html_from_saved(out_dir, dump_name, north_az, stride):
    """保存済みの direct_occlusion.csv と direct_occlusion_rays.npz から HTML だけ作り直す（計算し直さない）."""
    csv_path = os.path.join(out_dir, "direct_occlusion.csv")
    npz_path = os.path.join(out_dir, "direct_occlusion_rays.npz")
    if not (os.path.exists(csv_path) and os.path.exists(npz_path)):
        sys.exit(f"{csv_path} と {npz_path} がありません（先に本計算をしてください）")
    with open(csv_path) as fp:
        rows = []
        for r in csv.DictReader(fp):
            v = int(r["valid"])
            rows.append({"stamp": float(r["stamp"]), "t": float(r["t"]), "valid": v,
                         "x": float(r["x"]) if v else 0.0, "y": float(r["y"]) if v else 0.0})
    z = np.load(npz_path)
    hits = z["hits"]
    if len(hits) != len(rows) or not np.allclose(z["stamp"], [r["stamp"] for r in rows], atol=1e-3):
        sys.exit("CSV と npz の時刻が合いません（同じ計算の出力か確認してください）")
    saved = json.loads(str(z["config"]))
    cfg = Config(**{k: v for k, v in saved.items() if k in asdict(Config())})
    t0 = rows[0]["stamp"] - rows[0]["t"]
    html_path = os.path.join(out_dir, "skymap_direct.html")
    nf = write_html(html_path, dump_name, rows, hits, z["ray_el_deg"], z["ray_az_deg"], cfg, north_az, stride, t0)
    print(f"HTML: {html_path}（{nf} フレーム）")


def main():
    ap = argparse.ArgumentParser(description="bag の上向き LiDAR を直接蓄積して遮蔽率を出す（オフライン）")
    ap.add_argument("--bag", default=None, help="bag のフォルダ（*.db3）。--html-only のときはいらない")
    ap.add_argument("--dump", required=True, help="GLIM の dump（姿勢に使う）")
    ap.add_argument("--out", default=None, help="出力フォルダ（既定 <dump>/analysis/direct）")
    ap.add_argument("--topic", default="/livox/lidar2")
    ap.add_argument("--times-csv", default=None, help="遮蔽率を出す時刻の CSV（stamp 列）")
    ap.add_argument("--rate", type=float, default=1.0, help="--times-csv が無いときの間隔 [Hz]")
    ap.add_argument("--start", type=float, default=0.0, help="軌跡の先頭から何秒後から計算するか")
    ap.add_argument("--duration", type=float, default=0.0, help="計算する長さ [s]（0 = 最後まで）")
    ap.add_argument("--check", action="store_true", help="読み取りと時刻合わせの確認だけ")
    ap.add_argument("--check-n", type=int, default=50)
    ap.add_argument("--no-html", action="store_true")
    ap.add_argument("--html-only", action="store_true", help="保存済みの CSV と npz から HTML だけ作り直す")
    ap.add_argument("--html-stride", type=int, default=1, help="HTML に入れる行の間引き")
    ap.add_argument("--north-az", type=float, default=0.0, help="スカイマップの上に回す方位 [deg]")
    for f, v in asdict(Config()).items():
        ap.add_argument("--" + f.replace("_", "-"), type=type(v), default=v)
    args = ap.parse_args()
    cfg = Config(**{f: getattr(args, f) for f in asdict(Config())})
    if cfg.stop_mode not in ("pause", "node") or cfg.frame not in ("level", "sensor"):
        sys.exit("--stop-mode は pause / node、--frame は level / sensor")

    dump = os.path.expanduser(args.dump).rstrip("/")
    if args.html_only:
        out_dir = os.path.expanduser(args.out) if args.out else os.path.join(dump, "analysis", "direct")
        write_html_from_saved(out_dir, os.path.basename(dump), args.north_az, args.html_stride)
        return
    if not args.bag:
        sys.exit("--bag を指定してください（HTML だけなら --html-only）")
    st, T, n_files = load_glim_frames(dump)
    traj = Trajectory(st, T, cfg.stop_speed, cfg.pose_max_gap)
    print(f"GLIM の姿勢: {len(st)} フレーム（data.txt {n_files} 個）  {st[-1] - st[0]:.1f} s  "
          f"走行 {traj.dist[-1]:.1f} m  止まっている割合 {100 * (~traj.moving).mean():.1f}%")
    files = bag_files(args.bag)
    if args.check:
        run_check(args, files, traj)
        return

    # ---- 遮蔽率を出す時刻 ----
    t_lo = st[0] + args.start
    t_hi = st[-1] if args.duration <= 0 else min(st[-1], t_lo + args.duration)
    if args.times_csv:
        with open(os.path.expanduser(args.times_csv)) as fp:
            times = np.unique([float(r["stamp"]) for r in csv.DictReader(fp) if r.get("stamp")])
    else:
        times = np.arange(t_lo, t_hi, 1.0 / args.rate)
    times = times[(times >= t_lo) & (times <= t_hi)]
    if len(times) == 0:
        sys.exit("遮蔽率を出す時刻がありません（--times-csv の stamp と dump の時刻範囲を確認）")

    rays = fibonacci_hemisphere(cfg.n_rays)
    az_ray, el_ray = azimuth_elevation(rays)
    acc = Accumulator(cfg, rays)
    out_dir = os.path.expanduser(args.out) if args.out else os.path.join(dump, "analysis", "direct")
    os.makedirs(out_dir, exist_ok=True)
    print(f"時刻: {len(times)} 点  ({times[0] - st[0]:.1f} 〜 {times[-1] - st[0]:.1f} s)  出力: {out_dir}")
    print("設定: " + "  ".join(f"{k}={v}" for k, v in asdict(cfg).items()))

    rows, hits_all = [], []
    cnt = collections.Counter()
    state = {"last": None}
    t_wall = time.perf_counter()

    def evaluate(te):
        pose = traj.at(te)
        row = {"t": te - st[0], "stamp": te, "valid": 0}
        if pose is None or state["last"] is None or te - state["last"] > cfg.stale_sec or not acc.scans:
            cnt["eval_invalid"] += 1
            rows.append(row)
            hits_all.append(np.zeros(len(rays), bool))
            return
        acc.prune(pose)
        if not acc.scans:
            cnt["eval_invalid"] += 1
            rows.append(row)
            hits_all.append(np.zeros(len(rays), bool))
            return
        hits, info = acc.compute(pose)
        yaw, pitch, roll, tilt = pose.euler_deg()
        row.update(valid=1, x=pose.p[0], y=pose.p[1], z=pose.p[2], yaw_deg=yaw, pitch_deg=pitch,
                   roll_deg=roll, tilt_deg=tilt, speed=pose.v, stopped=int(not pose.moving),
                   dist=pose.d, **info, **band_occ(hits, el_ray))
        rows.append(row)
        hits_all.append(hits)

    ie = 0
    for ts, data in iter_topic(files, args.topic, t_from=times[0] - 6 * cfg.window_time - 5):
        try:
            t, _, xyz, _ = parse_custom_msg(data)
        except ValueError:
            cnt["scan_bad"] += 1
            continue
        while ie < len(times) and times[ie] < t:
            evaluate(times[ie])
            ie += 1
            if ie % 50 == 0 or ie == len(times):
                el_s = time.perf_counter() - t_wall
                print(f"\r  {ie}/{len(times)}  経過 {el_s:.0f} s  残り約 {el_s / ie * (len(times) - ie):.0f} s   ",
                      end="", flush=True)
        if ie >= len(times):
            break
        pose = traj.at(t)
        if pose is None:
            cnt["scan_no_pose"] += 1
            continue
        acc.add(t, pose, xyz)
        state["last"] = t
        cnt["scan_used"] += 1
    while ie < len(times):
        evaluate(times[ie])
        ie += 1
    print()

    # ---- 書き出し ----
    cols = ["t", "stamp", "valid", "x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg", "tilt_deg", "speed",
            "stopped", "dist", "n_scans", "n_points", "window_dist", "window_sec", "occ_all"]
    cols += [f"occ_e{lo:02d}_{hi:02d}" for lo, hi in zip(BAND_EDGES[:-1], BAND_EDGES[1:])] + ["occ_e15_90"]
    csv_path = os.path.join(out_dir, "direct_occlusion.csv")
    with open(csv_path, "w", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(cols)
        for r in rows:
            out = []
            for c in cols:
                v = r.get(c, "")
                out.append(f"{v:.6f}" if c == "stamp" else (f"{v:.2f}" if c == "t" else
                                                             (f"{v:.4f}" if isinstance(v, float) else v)))
            w.writerow(out)
    hits_arr = np.array(hits_all, dtype=bool)
    npz_path = os.path.join(out_dir, "direct_occlusion_rays.npz")
    np.savez_compressed(npz_path, stamp=np.array([r["stamp"] for r in rows]),
                        valid=np.array([r["valid"] for r in rows], bool), hits=hits_arr,
                        rays=rays, ray_az_deg=az_ray, ray_el_deg=el_ray,
                        config=json.dumps(asdict(cfg)))
    print(f"CSV : {csv_path}")
    print(f"光線: {npz_path}")
    valid = [r for r in rows if r["valid"]]
    if valid and not args.no_html:
        html_path = os.path.join(out_dir, "skymap_direct.html")
        nf = write_html(html_path, os.path.basename(dump), rows, hits_all, el_ray, az_ray, cfg,
                        args.north_az, args.html_stride, st[0])
        print(f"HTML: {html_path}（{nf} フレーム）")

    print(f"\nスキャン: 使用 {cnt['scan_used']}  姿勢なし {cnt['scan_no_pose']}  読めない {cnt['scan_bad']}")
    print(f"時刻    : 有効 {len(valid)} / {len(rows)}（無効 {cnt['eval_invalid']}: 姿勢なし・点群が古い）")
    if valid:
        def q(c):
            a = np.array([r[c] for r in valid])
            return f"{np.nanmean(a):.3f} [{np.nanmin(a):.3f}–{np.nanmax(a):.3f}]"
        print(f"遮蔽率  : 全体 {q('occ_all')}")
        for c in cols[cols.index("occ_all") + 1:]:
            print(f"          {c[4:]:8s} {q(c)}")
        print(f"重ねた範囲: {np.median([r['window_dist'] for r in valid]):.1f} m / "
              f"{np.median([r['window_sec'] for r in valid]):.1f} s（中央値）  "
              f"点数 {np.median([r['n_points'] for r in valid]):.0f}（中央値）")
    print(f"計算時間: {time.perf_counter() - t_wall:.0f} s")


if __name__ == "__main__":
    main()
