#!/usr/bin/env python3
"""direct_compare.py - GLIM を参照軌跡にして、GNSS の誤差（位置・方位）と遮蔽率を時刻ごとに並べる

direct_occlusion.py の遮蔽率と extract_gps_raw.py の gps_raw.csv を、GNSS の時刻ごとに 1 行にまとめる（実験2 の元データ）。
参照軌跡は GLIM（dump の 10 Hz の姿勢）。GNSS の座標への合わせ方は実験3（eval_glim.py）と同じ:
  GNSS と形が合う窓（15 秒・8 m 以上・残差 RMS < 5 cm・方位差 < 3°）ごとに合わせ、窓の間は走行距離に比例して混ぜる。
  遮蔽率も受信機の申告も使わない。合う窓が 1 つも無いとき（PPP の 0731 など）は、全体を 1 回で合わせる（fit）。
GLIM → GNSS の決めごと: 時刻のずれ --dt 0.1 s、LiDAR → アンテナ --lever -0.02 0.196 m、縮尺 --scale 1.0
  ※ 実験3 の縮尺 1.006 は /odom/UM982（Position_magnification あり）用。gps_raw.csv は緯度経度から直接なので 1.0

出力（<dump>/analysis/direct/）
  direct_compare.csv          1 行 = GNSS の 1 時刻。t（GLIM の最初のフレームからの秒）, stamp,
                              gnss_x/y, ref_x/y（参照のアンテナ位置、GNSS 座標）, ref_unc（前後の窓の食い違い）,
                              err, err_along, err_cross, gnss_yaw_deg, ref_yaw_deg, yaw_err_deg（取り付けのずれを引いた値）,
                              gnss_wx/wy（GNSS を GLIM の座標に直した位置。direct_view.py で使う）,
                              GNSS の品質（quality, pos_type, lat_sd …）, 遮蔽率（occ_*）, valid_occ, speed, stopped, window_sec, tilt_deg
  direct_compare_anchors.csv  合わせに使った窓
使い方（lidar_occlusion_gps/scripts で）
  python3 direct_compare.py --dump ~/ros2_ws/dump/kitakan_0731-1
"""

import argparse
import os
import sys

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from direct_occlusion import load_glim_frames  # noqa: E402

BANDS = ["occ_all", "occ_e00_15", "occ_e15_30", "occ_e30_45", "occ_e45_60", "occ_e60_75", "occ_e75_90", "occ_e15_90"]
GNSS_COLS = ["quality", "quality_label", "num_sv", "hdop", "diff_age_s", "pos_type", "lat_sd", "lon_sd", "alt_sd",
             "diff_age", "sol_age", "num_tracked", "num_used"]
OCC_COLS = ["valid", "speed", "stopped", "window_sec", "n_points", "tilt_deg"] + BANDS
FIX_TYPES = {"NARROW_INT", "WIDE_INT", "L1_INT", "INS_RTKFIXED"}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def ang(R):
    return np.arctan2(R[1, 0], R[0, 0])


# ======================================================================
# GLIM（実験3 の eval_glim.py と同じ計算）
# ======================================================================
def glim_track(dump):
    st, T, _ = load_glim_frames(dump)
    yaw = np.unwrap(np.arctan2(T[:, 1, 0], T[:, 0, 0]))
    return np.column_stack([st, T[:, 0, 3], T[:, 1, 3], yaw])


def glim_at(ch, tt, dt, lever):
    """GLIM の位置（アンテナ位置に直したもの）と方位."""
    x = np.interp(tt - dt, ch[:, 0], ch[:, 1])
    y = np.interp(tt - dt, ch[:, 0], ch[:, 2])
    yw = np.interp(tt - dt, ch[:, 0], ch[:, 3])
    px = x + np.cos(yw) * lever[0] - np.sin(yw) * lever[1]
    py = y + np.sin(yw) * lever[0] + np.cos(yw) * lever[1]
    return np.column_stack([px, py]), yw


def se2_fit(P, Q, sc=1.0):
    mp, mq = P.mean(0), Q.mean(0)
    H = ((P - mp) * sc).T @ (Q - mq)
    th = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    return R, mq - sc * R @ mp


def find_anchors(ch, t, Q, he, a):
    """GNSS と形が合う窓（実験3 と同じ条件）. 止まっている所は位置だけ合わせ、向きは近い窓から借りる."""
    P, _ = glim_at(ch, t, a.dt, a.lever)
    dist = np.r_[0, np.cumsum(np.linalg.norm(np.diff(ch[:, 1:3], axis=0), axis=1))]

    def dd(x):
        return np.interp(x - a.dt, ch[:, 0], dist)

    A, s = [], t[0]
    while s + a.anchor_win <= t[-1] + 1e-6:
        e = s + a.anchor_win
        m = (t >= s) & (t < e)
        if m.sum() >= a.anchor_min_n:
            trav = dd(e) - dd(s)
            head_ok = np.mean(np.abs(he[m]) < a.anchor_head) > 0.95
            if trav >= a.anchor_travel:
                R, tr = se2_fit(P[m], Q[m], a.scale)
                rms = np.sqrt(np.mean(np.sum((a.scale * P[m] @ R.T + tr - Q[m]) ** 2, axis=1)))
                if rms < a.anchor_rms and head_ok:
                    A.append(dict(t0=s, t1=e, R=R, tr=tr, rms=rms, kind="move"))
            elif trav < 0.3 and head_ok and np.sqrt(Q[m].var(0).sum()) < 0.02:
                A.append(dict(t0=s, t1=e, R=None, tr=None, rms=np.sqrt(Q[m].var(0).sum()), kind="static",
                              p=P[m].mean(0), q=Q[m].mean(0)))
        s += 2.0
    mv = [x for x in A if x["kind"] == "move"]
    for x in A:
        if x["kind"] == "static":
            if not mv:
                x["kind"] = "drop"
                continue
            n = min(mv, key=lambda b: min(abs(b["t0"] - x["t1"]), abs(x["t0"] - b["t1"])))
            x["R"] = n["R"]
            x["tr"] = x["q"] - a.scale * n["R"] @ x["p"]
    return [x for x in A if x["kind"] != "drop"], dd


def build_reference(ch, anchors, dd, tt, a):
    """時刻 tt の参照位置・方位・合わせの回転角と、前後の窓の食い違い（不確かさの目安）. 窓が片側だけの所は nan."""
    P, yw = glim_at(ch, tt, a.dt, a.lever)
    dist = dd(tt)
    n = len(tt)
    ref = np.full((n, 2), np.nan)
    unc = np.full(n, np.nan)
    rot = np.full(n, np.nan)
    inside = (tt - a.dt >= ch[0, 0]) & (tt - a.dt <= ch[-1, 0])
    st = np.array([x["t0"] for x in anchors])
    en = np.array([x["t1"] for x in anchors])
    for i in np.flatnonzero(inside):
        t = tt[i]
        ins = np.flatnonzero((st <= t) & (en >= t))
        if len(ins):
            x = anchors[ins[np.argmin([anchors[j]["rms"] if anchors[j]["kind"] == "move" else 1.0 for j in ins])]]
            ref[i] = a.scale * P[i] @ x["R"].T + x["tr"]
            unc[i], rot[i] = 0.0, ang(x["R"])
            continue
        pv, nx = np.flatnonzero(en < t), np.flatnonzero(st > t)
        if len(pv) and len(nx):
            a0, a1 = anchors[pv[-1]], anchors[nx[0]]
            d0, d1 = dd(a0["t1"]), dd(a1["t0"])
            w = (t - a0["t1"]) / (a1["t0"] - a0["t1"]) if d1 - d0 < 1e-3 else np.clip((dist[i] - d0) / (d1 - d0), 0, 1)
            r0 = a.scale * P[i] @ a0["R"].T + a0["tr"]
            r1 = a.scale * P[i] @ a1["R"].T + a1["tr"]
            ref[i] = (1 - w) * r0 + w * r1
            unc[i] = np.linalg.norm(r0 - r1)
            rot[i] = ang(a0["R"]) + w * wrap(ang(a1["R"]) - ang(a0["R"]))
        elif (len(pv) and t - en[pv[-1]] <= a.edge) or (len(nx) and st[nx[0]] - t <= a.edge):
            x = anchors[pv[-1]] if len(pv) else anchors[nx[0]]
            ref[i] = a.scale * P[i] @ x["R"].T + x["tr"]
            unc[i], rot[i] = 0.0, ang(x["R"])
    return ref, unc, rot, P, yw


def global_fit(P, Q, a, iters=3):
    """全体を 1 回で合わせる（外れ値を除きながら）. 合う窓が無いとき用."""
    ok = np.isfinite(P).all(1) & np.isfinite(Q).all(1)
    m = ok.copy()
    for _ in range(iters):
        R, tr = se2_fit(P[m], Q[m], a.scale)
        res = np.linalg.norm(a.scale * P @ R.T + tr - Q, axis=1)
        thr = max(1.0, 3.0 * np.median(res[m]))
        m = ok & (res < thr)
    rms = np.sqrt(np.mean(res[m] ** 2))
    return R, tr, rms, m.mean()


# ======================================================================
# 本体
# ======================================================================
def main():
    ap = argparse.ArgumentParser(description="GLIM を参照軌跡にして GNSS の誤差と遮蔽率を時刻ごとに並べる")
    ap.add_argument("--dump", required=True)
    ap.add_argument("--gnss-csv", default=None, help="既定 <dump>/analysis/gps_raw.csv")
    ap.add_argument("--occ-csv", default=None, help="既定 <dump>/analysis/direct/direct_occlusion.csv")
    ap.add_argument("--out", default=None, help="既定 <dump>/analysis/direct/direct_compare.csv")
    ap.add_argument("--align", default="auto", choices=["auto", "anchors", "fit", "start"],
                    help="auto = RTK FIX が 2 割以上あれば anchors（実験3 と同じ）、無ければ fit（全体を 1 回）")
    ap.add_argument("--dt", type=float, default=0.1, help="GNSS の時刻 - GLIM の時刻 [s]")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--lever", type=float, nargs=2, default=[-0.02, 0.196], help="LiDAR → アンテナ（前, 左）[m]")
    ap.add_argument("--anchor-win", type=float, default=15.0)
    ap.add_argument("--anchor-travel", type=float, default=8.0)
    ap.add_argument("--anchor-rms", type=float, default=0.05)
    ap.add_argument("--anchor-head", type=float, default=3.0)
    ap.add_argument("--anchor-min-n", type=int, default=0, help="窓の中の GNSS の最少数（0 = 60%% × 窓 × 出力の速さ）")
    ap.add_argument("--edge", type=float, default=20.0, help="最初・最後の窓の外を何秒まで参照に使うか")
    ap.add_argument("--anchor-fix-only", action="store_true",
                    help="窓を RTK FIX の時刻だけで作る（既定は実験3 と同じく受信機の申告を使わない）")
    ap.add_argument("--dt-scan", action="store_true", help="--dt を 0〜0.3 s で変えて、合う窓の残差を比べる")
    ap.add_argument("--min-window-sec", type=float, default=4.0, help="相関を見るときの、点がたまった秒の下限")
    a = ap.parse_args()

    dump = os.path.expanduser(a.dump).rstrip("/")
    gpath = os.path.expanduser(a.gnss_csv) if a.gnss_csv else os.path.join(dump, "analysis", "gps_raw.csv")
    opath = os.path.expanduser(a.occ_csv) if a.occ_csv else os.path.join(dump, "analysis", "direct", "direct_occlusion.csv")
    out = os.path.expanduser(a.out) if a.out else os.path.join(dump, "analysis", "direct", "direct_compare.csv")

    ch = glim_track(dump)
    t0 = ch[0, 0]
    G = pd.read_csv(gpath)
    G = G[G.x.notna() & G.y.notna()].sort_values("stamp").reset_index(drop=True)
    G = G[(G.stamp - a.dt >= ch[0, 0]) & (G.stamp - a.dt <= ch[-1, 0])].reset_index(drop=True)
    tt, Q = G.stamp.to_numpy(), G[["x", "y"]].to_numpy()
    gyaw = G["yaw"].to_numpy(dtype=float) if "yaw" in G else np.full(len(G), np.nan)
    rate = 1.0 / np.median(np.diff(tt))
    if a.anchor_min_n <= 0:
        a.anchor_min_n = max(5, int(0.6 * a.anchor_win * rate))
    print(f"GLIM: {len(ch)} フレーム {ch[-1, 0] - t0:.1f} s / GNSS: {len(G)} 時刻（{rate:.1f} Hz）  "
          f"dt={a.dt} s  縮尺={a.scale}  アンテナ={tuple(a.lever)} m")

    # 方位の食い違い（窓の条件に使う）
    _, yw_all = glim_at(ch, tt, a.dt, a.lever)
    have_yaw = np.isfinite(gyaw).any()
    if have_yaw:
        d = wrap(gyaw - yw_all)
        c = np.arctan2(np.nansum(np.sin(d)), np.nansum(np.cos(d)))
        he = np.degrees(wrap(d - wrap(c + np.nanmedian(wrap(d - c)))))
        he = np.nan_to_num(he, nan=180.0)
    else:
        he = np.zeros(len(tt))
    new = np.r_[True, np.diff(Q, axis=0).any(axis=1)]
    fixmask = np.zeros(len(G), bool)
    if "pos_type" in G:
        fixmask |= G.pos_type.isin(FIX_TYPES).to_numpy()
    if "quality" in G:
        fixmask |= (pd.to_numeric(G.quality, errors="coerce") == 4).to_numpy()
    use = new & fixmask if a.anchor_fix_only else new

    if a.dt_scan:
        print("dt を変えたときの、合う窓の数と残差の中央値（RTK のデータで使う）")
        for dt in np.arange(0.0, 0.31, 0.05):
            b = argparse.Namespace(**{**vars(a), "dt": dt})
            A, _ = find_anchors(ch, tt[use], Q[use], he[use], b)
            mv = [x["rms"] for x in A if x["kind"] == "move"]
            print(f"  dt={dt:.2f} s: 窓 {len(mv):3d}  残差 中央値 {np.median(mv) * 100 if mv else np.nan:.1f} cm")

    # ---- 合わせ ----
    mode = a.align
    A = []
    if mode == "auto":
        # 窓ごとの合わせは「形が合う所の GNSS は正しい」が前提なので RTK（FIX）のデータだけに使う。
        # PPP などは短い区間では形が合っても全体がずれているので、窓ごとに合わせると参照がそのずれについていってしまう
        if fixmask.mean() < 0.2:
            print(f"RTK FIX が {100 * fixmask.mean():.0f}% しかない → 全体を 1 回で合わせます（fit）。窓ごとは --align anchors")
            mode = "fit"
    if mode in ("auto", "anchors"):
        A, dd = find_anchors(ch, tt[use], Q[use], he[use], a)
        n_move = sum(x["kind"] == "move" for x in A)
        if n_move == 0:
            if mode == "anchors":
                sys.exit("合う窓がありません（RTK で FIX している区間が無い）。--align fit を使ってください")
            print("合う窓が無い（RTK で FIX している区間が無い）→ 全体を 1 回で合わせます（fit）")
            mode = "fit"
        else:
            mode = "anchors"
    if mode == "anchors":
        ref, unc, rot, P, yw = build_reference(ch, A, dd, tt, a)
        mv = [x for x in A if x["kind"] == "move"]
        gaps = [(round(A[i]["t1"] - t0), round(A[i + 1]["t0"] - t0)) for i in range(len(A) - 1)
                if A[i + 1]["t0"] - A[i]["t1"] > 10]
        print(f"合わせ: 窓ごと（実験3 と同じ）  走行中 {len(mv)}・止まっている所 {len(A) - len(mv)}  "
              f"残差 中央値 {np.median([x['rms'] for x in mv]) * 100:.1f} cm  "
              f"参照がある時刻 {100 * np.isfinite(ref[:, 0]).mean():.0f}%  10 s を超える間 {gaps}")
    else:
        P, yw = glim_at(ch, tt, a.dt, a.lever)
        if mode == "start":
            i = 0
            th = (gyaw[i] - yw[i]) if have_yaw and np.isfinite(gyaw[i]) else 0.0
            R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
            tr = Q[i] - a.scale * R @ P[i]
            print(f"合わせ: 最初の時刻（t={tt[i] - t0:.1f} s）の位置と GNSS の方位  回転 {np.degrees(th):+.2f}°")
        else:
            R, tr, rms, frac = global_fit(P[new], Q[new], a)
            print(f"合わせ: 全体を 1 回（外れ値を除いて {100 * frac:.0f}% の時刻で）  回転 {np.degrees(ang(R)):+.2f}°  "
                  f"残差 RMS {rms:.2f} m")
            print("  ※ 1 回の合わせでは、一周で数 m ずれることがある（実験3 で確認済み）。RTK のデータでは窓ごとの合わせになる")
        ref = a.scale * P @ R.T + tr
        unc = np.full(len(tt), np.nan)
        rot = np.full(len(tt), ang(R))

    # ---- 誤差 ----
    e = Q - ref
    ref_yaw = yw + rot
    err = np.linalg.norm(e, axis=1)
    along = e[:, 0] * np.cos(ref_yaw) + e[:, 1] * np.sin(ref_yaw)
    cross = -e[:, 0] * np.sin(ref_yaw) + e[:, 1] * np.cos(ref_yaw)
    # GNSS を GLIM の座標に直した位置（表示用）
    cr, sr = np.cos(rot), np.sin(rot)
    ew = np.column_stack([cr * e[:, 0] + sr * e[:, 1], -sr * e[:, 0] + cr * e[:, 1]]) / a.scale
    gw = P + ew

    R_ = pd.DataFrame({"t": tt - t0, "stamp": tt, "gnss_x": Q[:, 0], "gnss_y": Q[:, 1], "ref_x": ref[:, 0], "ref_y": ref[:, 1],
                       "ref_unc": unc, "err": err, "err_along": along, "err_cross": cross,
                       "gnss_yaw_deg": np.degrees(wrap(gyaw)), "ref_yaw_deg": np.degrees(wrap(ref_yaw)),
                       "gnss_wx": gw[:, 0], "gnss_wy": gw[:, 1], "new": new.astype(int)})
    for c in GNSS_COLS:
        if c in G:
            R_[c] = G[c].values

    # ---- 遮蔽率をつなぐ ----
    if os.path.exists(opath):
        O = pd.read_csv(opath).sort_values("stamp")
        O = O[["stamp"] + [c for c in OCC_COLS if c in O]].rename(columns={"valid": "valid_occ"})
        R_ = pd.merge_asof(R_.sort_values("stamp"), O, on="stamp", direction="nearest", tolerance=0.02)
        print(f"遮蔽率: {opath}（つながった時刻 {int(R_.valid_occ.fillna(0).sum())} / {len(R_)}）")
    else:
        print(f"WARNING: 遮蔽率の CSV が無い: {opath}")

    # 方位の誤差（取り付けのずれ = 開けた所の平均を引く）
    if have_yaw:
        d = wrap(np.radians(R_.gnss_yaw_deg) - np.radians(R_.ref_yaw_deg))
        open_ = np.isfinite(d) & (R_.get("occ_e15_90", pd.Series(0, index=R_.index)).fillna(1) < 0.3)
        if open_.sum() < 10:
            open_ = np.isfinite(d)
        off = np.arctan2(np.sin(d[open_]).mean(), np.cos(d[open_]).mean())
        R_["yaw_err_deg"] = np.degrees(wrap(d - off))
        print(f"方位: 取り付けのずれ {np.degrees(off):+.2f}°（開けた所の平均）を引いた")

    os.makedirs(os.path.dirname(out), exist_ok=True)
    R_.to_csv(out, index=False, float_format="%.4f")
    if A:
        pd.DataFrame([{"t0": x["t0"] - t0, "t1": x["t1"] - t0, "kind": x["kind"], "rms": x["rms"],
                       "rot_deg": np.degrees(ang(x["R"]))} for x in A]).to_csv(
            out.replace(".csv", "_anchors.csv"), index=False, float_format="%.4f")
    print(f"-> {out}")

    # ---- まとめ ----
    ok = np.isfinite(R_.err)
    print(f"\n誤差（参照がある {ok.sum()} 時刻）: 中央値 {R_.err[ok].median():.2f}  RMS {np.sqrt((R_.err[ok] ** 2).mean()):.2f}  "
          f"95% {R_.err[ok].quantile(0.95):.2f}  最大 {R_.err[ok].max():.2f} m   "
          f"前後 RMS {np.sqrt((R_.err_along[ok] ** 2).mean()):.2f}  左右 RMS {np.sqrt((R_.err_cross[ok] ** 2).mean()):.2f} m")
    if "yaw_err_deg" in R_:
        y = R_.yaw_err_deg[ok].abs()
        print(f"方位の誤差: 中央値 {y.median():.1f}°  95% {y.quantile(0.95):.1f}°  最大 {y.max():.1f}°")
    if "valid_occ" not in R_:
        return
    m = ok & (R_.valid_occ == 1) & (R_.stopped == 0) & (R_.window_sec >= a.min_window_sec)
    print(f"\n遮蔽率と誤差（走っている間・点が {a.min_window_sec:.0f} 秒分以上たまった {m.sum()} 時刻）")
    print(f"  {'帯':10s} {'r(誤差)':>8s} {'順位相関':>8s} {'r(左右)':>8s}" + (f" {'r(方位)':>8s}" if "yaw_err_deg" in R_ else ""))
    S = R_[m].assign(cross_abs=R_.err_cross.abs(), yaw_abs=R_.get("yaw_err_deg", pd.Series(np.nan, index=R_.index)).abs())
    for c in BANDS:
        line = (f"  {c[4:]:10s} {S[c].corr(S.err):+8.2f} {S[c].corr(S.err, method='spearman'):+8.2f} "
                f"{S[c].corr(S.cross_abs):+8.2f}")
        if "yaw_err_deg" in R_:
            line += f" {S[c].corr(S.yaw_abs):+8.2f}"
        print(line)
    bins = [0, 0.3, 0.5, 0.7, 0.9, 1.0001]
    R_["bin"] = pd.cut(R_.occ_e15_90, bins, right=False)
    agg = {"n": ("err", "size"), "err_mean": ("err", "mean"), "err_median": ("err", "median"),
           "err_p95": ("err", lambda s: s.quantile(0.95))}
    if "yaw_err_deg" in R_:
        agg["yaw_abs_median"] = ("yaw_err_deg", lambda s: s.abs().median())
    T = R_[m].groupby("bin", observed=True).agg(**agg)
    if "pos_type" in R_:
        T["NONE_%"] = R_[m].groupby("bin", observed=True)["pos_type"].apply(lambda s: 100 * (s == "NONE").mean())
        T["FIX_%"] = R_[m].groupby("bin", observed=True)["pos_type"].apply(lambda s: 100 * s.isin(FIX_TYPES).mean())
    print("\n遮蔽率（15〜90°）ごとの誤差 [m]")
    print(T.round(2).to_string())


if __name__ == "__main__":
    main()
