#!/usr/bin/env python3
"""
BeamNG.drive 首都高ネットワーク（C1 + C2 + 湾岸B + K1/K3 + 11号台場 + K5大黒 + K6/東海 + 4号新宿 + 1号羽田）
マルチ路線・壁開口JCTランプ・5大PA・初台ICガレージ・全域AI/ナビ生成エンジン

標準ライブラリのみで動作する。
"""

from __future__ import annotations

import math
from typing import Any, Callable


Vec3 = tuple[float, float, float]
Vec2 = tuple[float, float]


def _v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_len(a: Vec3) -> float:
    return math.sqrt(_v_dot(a, a))


def _v_norm(a: Vec3) -> Vec3:
    length = _v_len(a)
    if length < 1e-12:
        return (0.0, 0.0, 1.0)
    return (a[0] / length, a[1] / length, a[2] / length)


def _smoothstep(t: float) -> float:
    t_clamped = max(0.0, min(1.0, t))
    return t_clamped * t_clamped * (3.0 - 2.0 * t_clamped)


def _finalize_frames(samples: list[dict[str, Any]], closed: bool) -> dict[str, float]:
    """サンプル列に T, R, U フレームを付与し、総延長・最小曲率半径・最大勾配を返す。"""
    n = len(samples)
    min_radius = float("inf")
    max_grade = 0.0

    for k in range(n):
        if closed:
            p_prev = samples[(k - 1) % n]["pos"]
            p_curr = samples[k]["pos"]
            p_next = samples[(k + 1) % n]["pos"]
        else:
            p_prev = samples[max(0, k - 1)]["pos"]
            p_curr = samples[k]["pos"]
            p_next = samples[min(n - 1, k + 1)]["pos"]

        tangent = _v_norm(_v_sub(p_next, p_prev))
        horiz_t = _v_norm((tangent[0], tangent[1], 0.0))
        r0 = _v_norm(_v_cross(horiz_t, (0.0, 0.0, 1.0)))
        bank_rad = math.radians(float(samples[k].get("bank_deg", 0.0)))
        right = _v_norm(_v_add(_v_scale(r0, math.cos(bank_rad)), _v_scale((0.0, 0.0, 1.0), math.sin(bank_rad))))
        up = _v_norm(_v_cross(right, tangent))

        samples[k]["T"] = tangent
        samples[k]["R"] = right
        samples[k]["U"] = up
        samples[k].setdefault("open_left", False)
        samples[k].setdefault("open_right", False)

        if 0 < k < n - 1 or closed:
            v1 = (p_curr[0] - p_prev[0], p_curr[1] - p_prev[1], 0.0)
            v2 = (p_next[0] - p_curr[0], p_next[1] - p_curr[1], 0.0)
            v3 = (p_next[0] - p_prev[0], p_next[1] - p_prev[1], 0.0)
            signed_area2 = _v_cross(v1, v2)[2]
            area2 = abs(signed_area2)
            radius = float("inf")
            if area2 > 1e-6:
                radius = (_v_len(v1) * _v_len(v2) * _v_len(v3)) / (2.0 * area2)
                if radius < min_radius:
                    min_radius = radius
            samples[k]["curve_radius_m"] = radius
            samples[k]["curve_dir"] = 1 if signed_area2 > 0 else (-1 if signed_area2 < 0 else 0)
        else:
            samples[k]["curve_radius_m"] = float("inf")
            samples[k]["curve_dir"] = 0

        if k + 1 < n or closed:
            p_to = samples[(k + 1) % n]["pos"]
            ds_h = math.hypot(p_to[0] - p_curr[0], p_to[1] - p_curr[1])
            if ds_h > 1e-3:
                g = abs(p_to[2] - p_curr[2]) / ds_h
                if g > max_grade:
                    max_grade = g

    total_len = samples[-1]["s_m"] if n > 0 else 0.0
    return {
        "total_length_m": total_len,
        "sample_count": float(n),
        "min_curvature_radius_m": min_radius,
        "max_grade_ratio": max_grade,
    }


def build_open_route_samples(
    route_def: dict[str, Any],
    origin_lat: float,
    origin_lon: float,
    elev_offset: float,
    latlon_to_local_xy: Callable[[float, float, float, float], tuple[float, float]],
    catmull_rom: Callable[[Vec3, Vec3, Vec3, Vec3, float, float], Vec3],
) -> tuple[list[dict[str, Any]], dict[str, int], dict[str, float]]:
    """開区間路線の制御点列から等間隔サンプル点・制御点マップ・幾何統計を生成する。"""
    cps = route_def["control_points"]
    spacing = float(route_def.get("sample_spacing_m", 15.0))
    n_cp = len(cps)
    assert n_cp >= 2, f"Route {route_def['id']} requires at least 2 control points"

    cp_pos: list[Vec3] = []
    for cp in cps:
        x, y = latlon_to_local_xy(cp["lat"], cp["lon"], origin_lat, origin_lon)
        z = float(cp["elev_m"]) + elev_offset
        cp_pos.append((x, y, z))

    sub_steps = 36
    dense: list[dict[str, Any]] = []
    for i in range(n_cp - 1):
        p1 = cp_pos[i]
        p2 = cp_pos[i + 1]
        p0 = cp_pos[i - 1] if i > 0 else _v_sub(_v_scale(p1, 2.0), p2)
        p3 = cp_pos[i + 2] if i + 2 < n_cp else _v_sub(_v_scale(p2, 2.0), p1)
        cp_a = cps[i]
        cp_b = cps[i + 1]
        struct_a = cp_a.get("structure", "elevated")
        struct_b = cp_b.get("structure", "elevated")
        for s in range(sub_steps):
            t = s / sub_steps
            pos = catmull_rom(p0, p1, p2, p3, t, 0.5)
            bank = float(cp_a.get("bank_deg", 0.0)) * (1.0 - _smoothstep(t)) + float(cp_b.get("bank_deg", 0.0)) * _smoothstep(t)
            # bridge クレストは橋梁頂部付近に限定し、前後CPへ過度に広がらないようにする
            if struct_a == "bridge" and struct_b != "bridge":
                st = struct_a if t < 0.35 else struct_b
            elif struct_b == "bridge" and struct_a != "bridge":
                st = struct_a if t < 0.65 else struct_b
            else:
                st = struct_a if t < 0.5 else struct_b
            dense.append({
                "pos": pos,
                "bank_deg": bank,
                "sector_id": f"{route_def['id']}_all",
                "structure": st,
            })
    dense.append({
        "pos": cp_pos[-1],
        "bank_deg": float(cps[-1].get("bank_deg", 0.0)),
        "sector_id": f"{route_def['id']}_all",
        "structure": cps[-1].get("structure", "elevated"),
    })

    cum_len = [0.0]
    for i in range(len(dense) - 1):
        cum_len.append(cum_len[-1] + _v_len(_v_sub(dense[i + 1]["pos"], dense[i]["pos"])))
    total_len = cum_len[-1]

    n_segs = max(6, int(round(total_len / spacing)))
    actual_spacing = total_len / n_segs
    samples: list[dict[str, Any]] = []
    d_idx = 0
    for k in range(n_segs + 1):
        target_s = min(total_len, k * actual_spacing)
        while d_idx + 1 < len(cum_len) - 1 and cum_len[d_idx + 1] <= target_s:
            d_idx += 1
        s0 = cum_len[d_idx]
        s1 = cum_len[d_idx + 1]
        frac = (target_s - s0) / max(s1 - s0, 1e-9)
        da = dense[d_idx]
        db = dense[min(len(dense) - 1, d_idx + 1)]
        pos = _v_add(_v_scale(da["pos"], 1.0 - frac), _v_scale(db["pos"], frac))
        bank = da["bank_deg"] * (1.0 - frac) + db["bank_deg"] * frac
        st = da["structure"] if frac < 0.5 else db["structure"]
        samples.append({
            "idx": k,
            "s_m": target_s,
            "pos": pos,
            "bank_deg": bank,
            "sector_id": da["sector_id"],
            "structure": st,
            "open_left": False,
            "open_right": False,
        })

    cp_to_sample: dict[str, int] = {}
    for i, cp in enumerate(cps):
        tp = cp_pos[i]
        best_idx = min(range(len(samples)), key=lambda idx: _v_len(_v_sub(samples[idx]["pos"], tp)))
        cp_to_sample[cp["name"]] = best_idx

    stats = _finalize_frames(samples, closed=False)
    stats["actual_spacing_m"] = actual_spacing
    return samples, cp_to_sample, stats


def mark_open(
    samps: list[dict[str, Any]],
    center_idx: int,
    side: int,
    *,
    closed: bool,
    half_span_m: float = 32.0,
) -> None:
    """本線の指定中心インデックス周囲の片側壁を開口マークする（closed を明示指定）。"""
    key = "open_left" if side < 0 else "open_right"
    n_s = len(samps)
    if n_s == 0:
        return
    step_m = max(4.0, (samps[-1]["s_m"] - samps[0]["s_m"]) / max(1, n_s - 1)) if n_s > 1 else 12.0
    half_cnt = max(2, int(round(half_span_m / step_m)))
    for d in range(-half_cnt, half_cnt):
        if closed:
            j = (center_idx + d) % n_s
            samps[j][key] = True
        else:
            j = center_idx + d
            if 0 <= j < n_s:
                samps[j][key] = True


def mark_unconnected_endpoints(
    route_samples: list[dict[str, Any]],
    connected_ends: set[str] | tuple[str, ...] | list[str],
) -> None:
    """未接続の開区間路線終端に Colmesh-1 / Visual 終端封鎖壁フラグを設定する。"""
    if not route_samples:
        return
    conn = set(connected_ends)
    if "start" not in conn:
        route_samples[0]["cap_start_wall"] = True
    if "end" not in conn:
        route_samples[-1]["cap_end_wall"] = True


def _sample_along_mainline(
    samples: list[dict[str, Any]],
    start_idx: int,
    step_dir: int,
    dist_m: float,
    closed: bool,
) -> dict[str, Any]:
    """本線サンプル列に沿って start_idx から step_dir (±1) 方向へ dist_m 進んだ補間サンプルを返す。"""
    n = len(samples)
    if n <= 1 or dist_m <= 1e-6:
        s0 = samples[start_idx]
        return {
            "pos": s0["pos"],
            "T": s0["T"],
            "R": s0["R"],
            "U": s0["U"],
            "bank_deg": float(s0.get("bank_deg", 0.0)),
            "structure": s0.get("structure", "elevated"),
        }

    accum = 0.0
    curr_i = start_idx
    for _ in range(n):
        if closed:
            next_i = (curr_i + step_dir) % n
        else:
            next_i = curr_i + step_dir
            if next_i < 0 or next_i >= n:
                sc = samples[curr_i]
                rem = dist_m - accum
                t_dir = _v_scale(sc["T"], float(step_dir))
                return {
                    "pos": _v_add(sc["pos"], _v_scale(t_dir, rem)),
                    "T": sc["T"],
                    "R": sc["R"],
                    "U": sc["U"],
                    "bank_deg": float(sc.get("bank_deg", 0.0)),
                    "structure": sc.get("structure", "elevated"),
                }
        pa = samples[curr_i]["pos"]
        pb = samples[next_i]["pos"]
        seg_len = _v_len(_v_sub(pb, pa))
        if accum + seg_len >= dist_m or seg_len < 1e-6:
            frac = (dist_m - accum) / max(seg_len, 1e-6)
            frac = max(0.0, min(1.0, frac))
            sa = samples[curr_i]
            sb = samples[next_i]
            return {
                "pos": _v_add(_v_scale(pa, 1.0 - frac), _v_scale(pb, frac)),
                "T": _v_norm(_v_add(_v_scale(sa["T"], 1.0 - frac), _v_scale(sb["T"], frac))),
                "R": _v_norm(_v_add(_v_scale(sa["R"], 1.0 - frac), _v_scale(sb["R"], frac))),
                "U": _v_norm(_v_add(_v_scale(sa["U"], 1.0 - frac), _v_scale(sb["U"], frac))),
                "bank_deg": float(sa.get("bank_deg", 0.0)) * (1.0 - frac) + float(sb.get("bank_deg", 0.0)) * frac,
                "structure": sa.get("structure", "elevated") if frac < 0.5 else sb.get("structure", "elevated"),
            }
        accum += seg_len
        curr_i = next_i

    s_last = samples[curr_i]
    return {
        "pos": s_last["pos"],
        "T": s_last["T"],
        "R": s_last["R"],
        "U": s_last["U"],
        "bank_deg": float(s_last.get("bank_deg", 0.0)),
        "structure": s_last.get("structure", "elevated"),
    }


def _project_point_onto_mainline(
    pt: Vec3,
    samples_m: list[dict[str, Any]],
    center_idx: int,
    closed_m: bool,
    search_rad: int = 30,
) -> tuple[int, float, float]:
    """pt を本線サンプル列の最近傍セグメントへ射影し、(seg_idx, u_on_main, t_seg) を返す。"""
    n_m = len(samples_m)
    best_seg = center_idx
    best_d2 = float("inf")
    best_u = 0.0
    best_t = 0.0

    for d in range(-search_rad, search_rad + 1):
        if closed_m:
            j = (center_idx + d) % n_m
            jn = (j + 1) % n_m
        else:
            j = center_idx + d
            jn = j + 1
            if j < 0 or jn >= n_m:
                continue
        pa = samples_m[j]["pos"]
        pb = samples_m[jn]["pos"]
        ab = _v_sub(pb, pa)
        ab2 = _v_dot(ab, ab)
        if ab2 < 1e-6:
            continue
        t = max(0.0, min(1.0, _v_dot(_v_sub(pt, pa), ab) / ab2))
        proj = _v_add(pa, _v_scale(ab, t))
        diff = _v_sub(pt, proj)
        d2 = _v_dot(diff, diff)
        if d2 < best_d2:
            best_d2 = d2
            best_seg = j
            r_interp = _v_norm(_v_add(_v_scale(samples_m[j]["R"], 1.0 - t), _v_scale(samples_m[jn]["R"], t)))
            best_u = _v_dot(diff, r_interp)
            best_t = t

    return best_seg, best_u, best_t


def build_jct_ramp_samples(
    jct_def: dict[str, Any],
    samples_a: list[dict[str, Any]],
    idx_a: int,
    half_w_a: float,
    samples_b: list[dict[str, Any]],
    idx_b: int,
    half_w_b: float,
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
    ramp_width_m: float = 12.0,
    *,
    closed_a: bool = False,
    closed_b: bool = False,
) -> tuple[list[dict[str, Any]], dict[str, float]]:
    """
    本線Aと本線Bの指定地点間を端面直結 (end_to_end) / 接線一致ゴアフレア (end_to_side / side_to_side) で結び、
    幾何干渉ルールに基づき本線・ランプ双方の隣接外壁を自動開口する。
    """
    side_a = int(jct_def["side_a"])
    side_b = int(jct_def["side_b"])
    offset_a_m = float(jct_def.get("offset_a_m", 0.0))
    offset_b_m = float(jct_def.get("offset_b_m", 0.0))
    ramp_half = ramp_width_m * 0.5
    wall_t = 0.5
    flare_len = 45.0

    def _shift_idx(samps: list[dict[str, Any]], idx: int, off_m: float, is_closed: bool) -> int:
        if abs(off_m) < 1e-6 or len(samps) < 2:
            return idx
        step = max(1.0, (samps[-1]["s_m"] - samps[0]["s_m"]) / max(1, len(samps) - 1))
        shift = int(round(off_m / step))
        if is_closed:
            return (idx + shift) % len(samps)
        return min(max(0, idx + shift), len(samps) - 1)

    idx_a = _shift_idx(samples_a, idx_a, offset_a_m, closed_a)
    idx_b = _shift_idx(samples_b, idx_b, offset_b_m, closed_b)

    is_start_a = (not closed_a) and (idx_a == 0)
    is_end_a = (not closed_a) and (idx_a == len(samples_a) - 1)
    is_axial_a = is_start_a or is_end_a

    is_start_b = (not closed_b) and (idx_b == 0)
    is_end_b = (not closed_b) and (idx_b == len(samples_b) - 1)
    is_axial_b = is_start_b or is_end_b

    has_median = is_axial_a and is_axial_b

    sa = samples_a[idx_a]
    sb = samples_b[idx_b]

    # 端面直結でない開区間終端の中央分離帯端面を水密キャップ指定
    if is_axial_a and not is_axial_b:
        samples_a[idx_a]["cap_median_start" if is_start_a else "cap_median_end"] = True
    if is_axial_b and not is_axial_a:
        samples_b[idx_b]["cap_median_start" if is_start_b else "cap_median_end"] = True

    chord_ab = _v_sub(sb["pos"], sa["pos"])
    d_ab = max(40.0, _v_len(chord_ab))

    def _build_flare_a(step_dir_a: int) -> tuple[list[dict[str, Any]], Vec3, Vec3, float, float, float, float]:
        if is_axial_a:
            dir_a = sa["T"] if is_end_a else _v_scale(sa["T"], -1.0)
            return [], sa["pos"], dir_a, half_w_a, half_w_a, 0.0, 0.0
        m_side_on_ramp_a = -side_a * step_dir_a
        n_flare = 4
        pts: list[dict[str, Any]] = []
        for fi in range(n_flare + 1):
            tf = fi / n_flare
            mf = _sample_along_mainline(samples_a, idx_a, step_dir_a, tf * flare_len, closed_a)
            u_vis_in = half_w_a
            u_vis_out = (half_w_a + wall_t) + _smoothstep(tf) * ((half_w_a - 0.14 + ramp_width_m) - (half_w_a + wall_t))
            u_center = 0.5 * (u_vis_in + u_vis_out)
            hw_each = 0.5 * (u_vis_out - u_vis_in)
            if fi == n_flare:
                u_center = half_w_a - 0.14 + ramp_half
                hw_main = ramp_half - 0.14
                hw_out = ramp_half
            else:
                hw_main = hw_each
                hw_out = hw_each
            hw_l = hw_main if m_side_on_ramp_a < 0 else hw_out
            hw_r = hw_out if m_side_on_ramp_a < 0 else hw_main
            ce_l = 0.28 if m_side_on_ramp_a < 0 else 0.0
            ce_r = 0.28 if m_side_on_ramp_a > 0 else 0.0
            pts.append({
                "pos": cross_point(mf, side_a * u_center, 0.0),
                "half_w_l": hw_l,
                "half_w_r": hw_r,
                "col_ext_l": ce_l,
                "col_ext_r": ce_r,
                "bank_deg": float(mf.get("bank_deg", 0.0)),
                "mf": mf,
            })
        return (
            pts,
            pts[-1]["pos"],
            _v_scale(pts[-1]["mf"]["T"], float(step_dir_a)),
            pts[-1]["half_w_l"],
            pts[-1]["half_w_r"],
            pts[-1]["col_ext_l"],
            pts[-1]["col_ext_r"],
        )

    def _build_flare_b(approach_step_b: int) -> tuple[list[dict[str, Any]], Vec3, Vec3, float, float, float, float]:
        if is_axial_b:
            t_in_b = sb["T"] if is_start_b else _v_scale(sb["T"], -1.0)
            return [], sb["pos"], t_in_b, half_w_b, half_w_b, 0.0, 0.0
        step_dir_b = -approach_step_b  # BからA側へ向かう歩幅方向
        m_side_on_ramp_b = -side_b * approach_step_b
        n_flare = 4
        pts: list[dict[str, Any]] = []
        for fi in range(n_flare, -1, -1):
            tf = fi / n_flare
            mf = _sample_along_mainline(samples_b, idx_b, step_dir_b, tf * flare_len, closed_b)
            u_vis_in = half_w_b
            u_vis_out = (half_w_b + wall_t) + _smoothstep(tf) * ((half_w_b - 0.14 + ramp_width_m) - (half_w_b + wall_t))
            u_center = 0.5 * (u_vis_in + u_vis_out)
            hw_each = 0.5 * (u_vis_out - u_vis_in)
            if fi == n_flare:
                u_center = half_w_b - 0.14 + ramp_half
                hw_main = ramp_half - 0.14
                hw_out = ramp_half
            else:
                hw_main = hw_each
                hw_out = hw_each
            hw_l = hw_main if m_side_on_ramp_b < 0 else hw_out
            hw_r = hw_out if m_side_on_ramp_b < 0 else hw_main
            ce_l = 0.28 if m_side_on_ramp_b < 0 else 0.0
            ce_r = 0.28 if m_side_on_ramp_b > 0 else 0.0
            pts.append({
                "pos": cross_point(mf, side_b * u_center, 0.0),
                "half_w_l": hw_l,
                "half_w_r": hw_r,
                "col_ext_l": ce_l,
                "col_ext_r": ce_r,
                "bank_deg": float(mf.get("bank_deg", 0.0)),
                "mf": mf,
            })
        return (
            pts,
            pts[0]["pos"],
            _v_scale(pts[0]["mf"]["T"], float(approach_step_b)),
            pts[0]["half_w_l"],
            pts[0]["half_w_r"],
            pts[0]["col_ext_l"],
            pts[0]["col_ext_r"],
        )

    def _eval_candidate(step_a: int, step_b: int, ka: float, kb: float) -> tuple[float, float]:
        fa, p_fs, t_fs, hwl_s, hwr_s, cel_s, cer_s = _build_flare_a(step_a)
        fb, p_fe, t_fe, hwl_e, hwr_e, cel_e, cer_e = _build_flare_b(step_b)
        dist_f = max(40.0, _v_len(_v_sub(p_fe, p_fs)))
        m0 = _v_scale(t_fs, max(60.0, min(dist_f * ka, 1200.0)))
        m1 = _v_scale(t_fe, max(60.0, min(dist_f * kb, 1200.0)))
        n_fd = 64
        free_pos: list[Vec3] = []
        for i in range(n_fd + 1):
            t = i / n_fd
            t2 = t * t
            t3 = t2 * t
            h00 = 2.0 * t3 - 3.0 * t2 + 1.0
            h10 = t3 - 2.0 * t2 + t
            h01 = -2.0 * t3 + 3.0 * t2
            h11 = t3 - t2
            free_pos.append((
                h00 * p_fs[0] + h10 * m0[0] + h01 * p_fe[0] + h11 * m1[0],
                h00 * p_fs[1] + h10 * m0[1] + h01 * p_fe[1] + h11 * m1[1],
                h00 * p_fs[2] + h10 * m0[2] + h01 * p_fe[2] + h11 * m1[2],
            ))
        all_p = [x["pos"] for x in fa[:-1]] + free_pos + [x["pos"] for x in fb[1:]]
        min_r_dense = float("inf")
        total_c = 0.0
        for i in range(len(all_p) - 1):
            total_c += _v_len(_v_sub(all_p[i + 1], all_p[i]))
        for i in range(1, len(all_p) - 1):
            pa_, pb_, pc_ = all_p[i - 1], all_p[i], all_p[i + 1]
            v1 = (pb_[0] - pa_[0], pb_[1] - pa_[1], 0.0)
            v2 = (pc_[0] - pb_[0], pc_[1] - pb_[1], 0.0)
            v3 = (pc_[0] - pa_[0], pc_[1] - pa_[1], 0.0)
            a2 = abs(_v_cross(v1, v2)[2])
            if a2 > 1e-6:
                r = (_v_len(v1) * _v_len(v2) * _v_len(v3)) / (2.0 * a2)
                if r < min_r_dense:
                    min_r_dense = r

        # 中間部が本線空間を横断・干渉しないか確認（c2_central等の地下トンネル衝突を防止）
        crosses_main = False
        for idx_f in range(6, n_fd - 5, 3):
            fp = free_pos[idx_f]
            for msamps, m_hw, m_idx, m_closed in ((samples_a, half_w_a, idx_a, closed_a), (samples_b, half_w_b, idx_b, closed_b)):
                _, u_m, _ = _project_point_onto_mainline(fp, msamps, m_idx, m_closed, search_rad=40)
                # 最寄りサンプルとの標高差確認
                n_m = len(msamps)
                near_ms = min((msamps[(m_idx + d) % n_m] if m_closed else msamps[min(max(0, m_idx + d), n_m - 1)] for d in range(-40, 41, 2)),
                              key=lambda ms: (ms["pos"][0] - fp[0])**2 + (ms["pos"][1] - fp[1])**2)
                d2 = (near_ms["pos"][0] - fp[0])**2 + (near_ms["pos"][1] - fp[1])**2
                if d2 < (m_hw + 5.0)**2 and abs(near_ms["pos"][2] - fp[2]) < 3.5:
                    if abs(u_m) < m_hw + 3.0:
                        crosses_main = True
                        break
            if crosses_main:
                break

        score = min_r_dense * (0.05 if crosses_main else 1.0)
        return score, total_c

    def_sa = 1 if _v_dot(chord_ab, sa["T"]) >= 0.0 else -1
    def_sb = 1 if _v_dot(chord_ab, sb["T"]) >= 0.0 else -1
    sa_opts = [1, -1] if not is_axial_a else [def_sa]
    sb_opts = [1, -1] if not is_axial_b else [def_sb]
    len_cap = d_ab * 2.1 + 120.0

    best_score = -1.0
    best_cfg = (def_sa, def_sb, 0.38, 0.38)
    for sta in sa_opts:
        for stb in sb_opts:
            for ka in (0.38, 0.55, 0.75, 0.95, 1.15, 1.35):
                for kb in (0.38, 0.55, 0.75, 0.95, 1.15, 1.35):
                    sc_val, tc = _eval_candidate(sta, stb, ka, kb)
                    if tc > len_cap:
                        continue
                    if sc_val > best_score:
                        best_score = sc_val
                        best_cfg = (sta, stb, ka, kb)

    best_sa, best_sb, best_ka, best_kb = best_cfg
    flare_a_pts, p_free_start, t_free_start, hw_free_start_l, hw_free_start_r, col_ext_start_l, col_ext_start_r = _build_flare_a(best_sa)
    flare_b_pts, p_free_end, t_free_end, hw_free_end_l, hw_free_end_r, col_ext_end_l, col_ext_end_r = _build_flare_b(best_sb)
    bank_a = float(sa.get("bank_deg", 0.0)) if not is_axial_a else 0.0
    bank_b = float(sb.get("bank_deg", 0.0)) if not is_axial_b else 0.0

    # --- 中間フリーエルミート曲線 ---
    chord_free = _v_sub(p_free_end, p_free_start)
    dist_free = max(40.0, _v_len(chord_free))
    m0 = _v_scale(t_free_start, max(60.0, min(dist_free * best_ka, 1200.0)))
    m1 = _v_scale(t_free_end, max(60.0, min(dist_free * best_kb, 1200.0)))

    n_free_dense = 72
    free_pts: list[dict[str, Any]] = []
    for i in range(n_free_dense + 1):
        t = i / n_free_dense
        t2 = t * t
        t3 = t2 * t
        h00 = 2.0 * t3 - 3.0 * t2 + 1.0
        h10 = t3 - 2.0 * t2 + t
        h01 = -2.0 * t3 + 3.0 * t2
        h11 = t3 - t2
        p = (
            h00 * p_free_start[0] + h10 * m0[0] + h01 * p_free_end[0] + h11 * m1[0],
            h00 * p_free_start[1] + h10 * m0[1] + h01 * p_free_end[1] + h11 * m1[1],
            h00 * p_free_start[2] + h10 * m0[2] + h01 * p_free_end[2] + h11 * m1[2],
        )
        # 幅・col_ext の滑らかなテーパ
        if is_axial_a and is_axial_b:
            st = _smoothstep(t)
            hw_l = hw_free_start_l * (1.0 - st) + hw_free_end_l * st
            hw_r = hw_free_start_r * (1.0 - st) + hw_free_end_r * st
            ce_l, ce_r = 0.0, 0.0
        else:
            s_approx = t * dist_free
            if is_axial_a:
                taper_a = _smoothstep(min(1.0, s_approx / min(85.0, dist_free * 0.45)))
                hw_l_a = hw_free_start_l * (1.0 - taper_a) + ramp_half * taper_a
                hw_r_a = hw_free_start_r * (1.0 - taper_a) + ramp_half * taper_a
                ce_l_a, ce_r_a = 0.0, 0.0
            else:
                taper_a = _smoothstep(min(1.0, s_approx / min(18.0, dist_free * 0.2)))
                hw_l_a = hw_free_start_l * (1.0 - taper_a) + ramp_half * taper_a
                hw_r_a = hw_free_start_r * (1.0 - taper_a) + ramp_half * taper_a
                ce_l_a = col_ext_start_l * (1.0 - taper_a)
                ce_r_a = col_ext_start_r * (1.0 - taper_a)

            s_rem = (1.0 - t) * dist_free
            if is_axial_b:
                taper_b = _smoothstep(min(1.0, s_rem / min(85.0, dist_free * 0.45)))
                hw_l_b = hw_free_end_l * (1.0 - taper_b) + ramp_half * taper_b
                hw_r_b = hw_free_end_r * (1.0 - taper_b) + ramp_half * taper_b
                ce_l_b, ce_r_b = 0.0, 0.0
            else:
                taper_b = _smoothstep(min(1.0, s_rem / min(18.0, dist_free * 0.2)))
                hw_l_b = hw_free_end_l * (1.0 - taper_b) + ramp_half * taper_b
                hw_r_b = hw_free_end_r * (1.0 - taper_b) + ramp_half * taper_b
                ce_l_b = col_ext_end_l * (1.0 - taper_b)
                ce_r_b = col_ext_end_r * (1.0 - taper_b)

            w_a = 1.0 - t
            w_b = t
            hw_l = hw_l_a * w_a + hw_l_b * w_b
            hw_r = hw_r_a * w_a + hw_r_b * w_b
            ce_l = ce_l_a if s_approx <= s_rem else ce_l_b
            ce_r = ce_r_a if s_approx <= s_rem else ce_r_b

        bk = bank_a * (1.0 - _smoothstep(min(1.0, (t * dist_free) / 40.0))) + bank_b * (1.0 - _smoothstep(min(1.0, ((1.0 - t) * dist_free) / 40.0)))
        free_pts.append({
            "pos": p,
            "half_w_l": hw_l,
            "half_w_r": hw_r,
            "col_ext_l": ce_l,
            "col_ext_r": ce_r,
            "bank_deg": bk,
        })

    # --- 3区間を統合し ~14m ピッチでリサンプリング ---
    dense_all: list[dict[str, Any]] = []
    if flare_a_pts:
        dense_all.extend(flare_a_pts[:-1])  # p_free_start の重複を防止
    dense_all.extend(free_pts)
    if flare_b_pts:
        dense_all.extend(flare_b_pts[1:])   # p_free_end の重複を防止

    cum = [0.0]
    for i in range(len(dense_all) - 1):
        cum.append(cum[-1] + _v_len(_v_sub(dense_all[i + 1]["pos"], dense_all[i]["pos"])))
    total_len = cum[-1]

    n_segs = max(4, int(round(total_len / 14.0)))
    actual_step = total_len / n_segs
    ramp_samples: list[dict[str, Any]] = []
    d_idx = 0
    for k in range(n_segs + 1):
        target_s = min(total_len, k * actual_step)
        while d_idx + 1 < len(cum) - 1 and cum[d_idx + 1] <= target_s:
            d_idx += 1
        s0, s1 = cum[d_idx], cum[d_idx + 1]
        frac = (target_s - s0) / max(s1 - s0, 1e-9)
        da = dense_all[d_idx]
        db = dense_all[min(len(dense_all) - 1, d_idx + 1)]
        pos = _v_add(_v_scale(da["pos"], 1.0 - frac), _v_scale(db["pos"], frac))
        hw_l = da["half_w_l"] * (1.0 - frac) + db["half_w_l"] * frac
        hw_r = da["half_w_r"] * (1.0 - frac) + db["half_w_r"] * frac
        ce_l = da["col_ext_l"] * (1.0 - frac) + db["col_ext_l"] * frac
        ce_r = da["col_ext_r"] * (1.0 - frac) + db["col_ext_r"] * frac
        bk = float(da.get("bank_deg", 0.0)) * (1.0 - frac) + float(db.get("bank_deg", 0.0)) * frac
        ramp_samples.append({
            "idx": k,
            "s_m": target_s,
            "pos": pos,
            "bank_deg": bk,
            "sector_id": jct_def["id"],
            "structure": "elevated",
            "has_median": has_median,
            "half_w_l": hw_l,
            "half_w_r": hw_r,
            "col_ext_l": ce_l,
            "col_ext_r": ce_r,
            "open_left": False,
            "open_right": False,
        })

    stats = _finalize_frames(ramp_samples, closed=False)
    stats["actual_spacing_m"] = actual_step
    stats["has_median"] = 1.0 if has_median else 0.0

    # 端面直結点および側方ゴア端の T, R, U を本線フレームに厳密一致させて 0mm 継ぎ目・0度接線接続を保証
    if is_axial_a:
        sgn = 1.0 if is_end_a else -1.0
        ramp_samples[0]["T"] = _v_scale(sa["T"], sgn)
        ramp_samples[0]["R"] = _v_scale(sa["R"], sgn)
        ramp_samples[0]["U"] = sa["U"]
        ramp_samples[0]["pos"] = sa["pos"]
    else:
        ramp_samples[0]["T"] = _v_scale(sa["T"], float(best_sa))
        ramp_samples[0]["R"] = _v_scale(sa["R"], float(best_sa))
        ramp_samples[0]["U"] = sa["U"]
    if is_axial_b:
        sgn = 1.0 if is_start_b else -1.0
        ramp_samples[-1]["T"] = _v_scale(sb["T"], sgn)
        ramp_samples[-1]["R"] = _v_scale(sb["R"], sgn)
        ramp_samples[-1]["U"] = sb["U"]
        ramp_samples[-1]["pos"] = sb["pos"]
    else:
        ramp_samples[-1]["T"] = _v_scale(sb["T"], float(best_sb))
        ramp_samples[-1]["R"] = _v_scale(sb["R"], float(best_sb))
        ramp_samples[-1]["U"] = sb["U"]

    # --- トンネル本線接続部の最終 ~45m を structure="tunnel" へ遷移 ---
    struct_a = sa.get("structure", "elevated")
    struct_b = sb.get("structure", "elevated")
    if struct_a == "tunnel":
        for rs in ramp_samples:
            if rs["s_m"] <= 46.0:
                rs["structure"] = "tunnel"
    if struct_b == "tunnel":
        for rs in ramp_samples:
            if total_len - rs["s_m"] <= 46.0:
                rs["structure"] = "tunnel"
    if struct_a == "trench":
        for rs in ramp_samples:
            if rs["s_m"] <= 46.0 and rs["structure"] != "tunnel":
                rs["structure"] = "trench"
    if struct_b == "trench":
        for rs in ramp_samples:
            if total_len - rs["s_m"] <= 46.0 and rs["structure"] != "tunnel":
                rs["structure"] = "trench"

    # --- 幾何学的壁開口ルール (側方合流・分岐部の本線・ランプ双方を自動開口) ---
    def _apply_side_openings(
        samples_m: list[dict[str, Any]],
        idx_m: int,
        side_m: int,
        m_hw: float,
        closed_m: bool,
        from_start: bool,
    ) -> None:
        n_m = len(samples_m)
        n_r = len(ramp_samples)
        m_open_key = "open_left" if side_m < 0 else "open_right"
        thresh = m_hw + wall_t + 0.55

        # ランプ上の対象範囲 (接続端から 160m 以内)
        cand_k: list[int] = []
        for k in range(n_r):
            d_end = ramp_samples[k]["s_m"] if from_start else (total_len - ramp_samples[k]["s_m"])
            if d_end <= 160.0:
                cand_k.append(k)
        if not cand_k:
            return

        # ランプ各サンプルが本線に干渉するか判定し、ランプ側を開口
        overlapping_k: set[int] = set()
        for k in cand_k:
            rk = ramp_samples[k]
            j_near, _, _ = _project_point_onto_mainline(rk["pos"], samples_m, idx_m, closed_m)
            mj = samples_m[j_near]
            r_side = -1 if _v_dot(_v_sub(mj["pos"], rk["pos"]), rk["R"]) < 0.0 else 1
            hw_side = float(rk["half_w_l"] if r_side < 0 else rk["half_w_r"])
            p_edge = cross_point(rk, r_side * hw_side, 0.0)
            _, u_j, _ = _project_point_onto_mainline(p_edge, samples_m, idx_m, closed_m)
            if side_m * u_j < thresh:
                overlapping_k.add(k)
                r_key = "open_left" if r_side < 0 else "open_right"
                rk[r_key] = True
                # セグメント (k-1, k) および (k, k+1) の双方を確実にカバー
                if k - 1 >= 0:
                    prev_rk = ramp_samples[k - 1]
                    prev_r_side = -1 if _v_dot(_v_sub(mj["pos"], prev_rk["pos"]), prev_rk["R"]) < 0.0 else 1
                    prev_rk["open_left" if prev_r_side < 0 else "open_right"] = True

        # 本線側セグメント (j, j+1) の開口判定
        # ランプの干渉区間ポリラインへ本線各セグメントの中点を射影し、実際の干渉区間のみ開口
        if not overlapping_k:
            return
        k_lo = max(0, min(overlapping_k) - 1)
        k_hi = min(n_r - 1, max(overlapping_k) + 1)

        for d in range(-22, 23):
            if closed_m:
                j = (idx_m + d) % n_m
                jn = (j + 1) % n_m
            else:
                j = idx_m + d
                jn = j + 1
                if j < 0 or jn >= n_m:
                    continue
            seg_mid = _v_scale(_v_add(samples_m[j]["pos"], samples_m[jn]["pos"]), 0.5)
            # ランプ干渉区間への最近接点を探す
            best_d2 = float("inf")
            best_u_on_m = 9999.0
            within_span = False
            r_mid_dir = _v_norm(_v_add(samples_m[j]["R"], samples_m[jn]["R"]))
            for k in range(k_lo, k_hi):
                ra_k = ramp_samples[k]
                rb_k = ramp_samples[k + 1]
                r_side_a = -1 if _v_dot(_v_sub(seg_mid, ra_k["pos"]), ra_k["R"]) < 0.0 else 1
                r_side_b = -1 if _v_dot(_v_sub(seg_mid, rb_k["pos"]), rb_k["R"]) < 0.0 else 1
                pa_e = cross_point(ra_k, r_side_a * float(ra_k["half_w_l"] if r_side_a < 0 else ra_k["half_w_r"]), 0.0)
                pb_e = cross_point(rb_k, r_side_b * float(rb_k["half_w_l"] if r_side_b < 0 else rb_k["half_w_r"]), 0.0)
                ab = _v_sub(pb_e, pa_e)
                ab2 = _v_dot(ab, ab)
                if ab2 < 1e-6:
                    continue
                t_raw = _v_dot(_v_sub(seg_mid, pa_e), ab) / ab2
                if -0.05 <= t_raw <= 1.05:
                    t_c = max(0.0, min(1.0, t_raw))
                    proj_e = _v_add(pa_e, _v_scale(ab, t_c))
                    diff = _v_sub(proj_e, seg_mid)
                    d2 = _v_dot(diff, diff)
                    if d2 < best_d2:
                        best_d2 = d2
                        best_u_on_m = _v_dot(diff, r_mid_dir)
                        within_span = True
            if within_span and side_m * best_u_on_m < thresh:
                samples_m[j][m_open_key] = True

    if not is_axial_a:
        _apply_side_openings(samples_a, idx_a, side_a, half_w_a, closed_a, from_start=True)
    if not is_axial_b:
        _apply_side_openings(samples_b, idx_b, side_b, half_w_b, closed_b, from_start=False)

    # col_ext は開口区間内部のみ有効とし、非開口側および遷移境界点では 0.0 に揃えて T-junction を防止
    n_r = len(ramp_samples)
    for k in range(n_r):
        ol = bool(ramp_samples[k]["open_left"])
        orr = bool(ramp_samples[k]["open_right"])
        if not ol or (k > 0 and not bool(ramp_samples[k - 1]["open_left"])):
            ramp_samples[k]["col_ext_l"] = 0.0
        if not orr or (k > 0 and not bool(ramp_samples[k - 1]["open_right"])):
            ramp_samples[k]["col_ext_r"] = 0.0

    return ramp_samples, stats


def _add_tapered_box_segment(
    mb: Any,
    sa: dict[str, Any],
    sb: dict[str, Any],
    u_min_a: float,
    u_max_a: float,
    u_min_b: float,
    u_max_b: float,
    v_min: float,
    v_max: float,
    mat_top: str,
    mat_sides: str,
    cap_start: bool,
    cap_end: bool,
    uv_v_a: float,
    uv_v_b: float,
    uv_u_range: tuple[float, float] = (0.0, 1.0),
    include_bottom: bool = True,
    include_left: bool = True,
    include_right: bool = True,
    include_top: bool = True,
    cross_point: Callable[[dict[str, Any], float, float], Vec3] | None = None,
) -> None:
    """sa->sb 間に可変幅四角形断面ボックスを押し出して生成する（add_extruded_box_segment は別途温存）。"""
    if cross_point is None:
        def _cp(s: dict[str, Any], u_m: float, v_m: float) -> Vec3:
            p, r, u = s["pos"], s["R"], s["U"]
            return (p[0] + u_m * r[0] + v_m * u[0], p[1] + u_m * r[1] + v_m * u[1], p[2] + u_m * r[2] + v_m * u[2])
        cross_point = _cp

    a_bl = cross_point(sa, u_min_a, v_min)
    a_br = cross_point(sa, u_max_a, v_min)
    a_tr = cross_point(sa, u_max_a, v_max)
    a_tl = cross_point(sa, u_min_a, v_max)

    b_bl = cross_point(sb, u_min_b, v_min)
    b_br = cross_point(sb, u_max_b, v_min)
    b_tr = cross_point(sb, u_max_b, v_max)
    b_tl = cross_point(sb, u_min_b, v_max)

    r_avg = _v_norm(_v_add(sa["R"], sb["R"]))
    u_avg = _v_norm(_v_add(sa["U"], sb["U"]))

    if include_top:
        mb.add_quad(
            mat_top,
            a_tl, a_tr, b_tr, b_tl,
            (uv_u_range[0], uv_v_a), (uv_u_range[1], uv_v_a),
            (uv_u_range[1], uv_v_b), (uv_u_range[0], uv_v_b),
            u_avg,
        )
    if include_bottom:
        mb.add_quad(
            mat_sides,
            a_br, a_bl, b_bl, b_br,
            (0.0, uv_v_a), (1.0, uv_v_a), (1.0, uv_v_b), (0.0, uv_v_b),
            _v_scale(u_avg, -1.0),
        )
    if include_right:
        n_right = _v_cross(_v_sub(b_br, a_br), _v_sub(a_tr, a_br))
        exp_r = _v_norm(n_right) if _v_dot(n_right, r_avg) >= 0.0 else _v_norm(_v_scale(n_right, -1.0))
        if _v_len(n_right) < 1e-9:
            exp_r = r_avg
        mb.add_quad(
            mat_sides,
            a_br, b_br, b_tr, a_tr,
            (uv_v_a, 0.0), (uv_v_b, 0.0), (uv_v_b, 1.0), (uv_v_a, 1.0),
            exp_r,
        )
    if include_left:
        n_left = _v_cross(_v_sub(a_bl, b_bl), _v_sub(b_tl, b_bl))
        exp_l = _v_norm(n_left) if _v_dot(n_left, _v_scale(r_avg, -1.0)) >= 0.0 else _v_norm(_v_scale(n_left, -1.0))
        if _v_len(n_left) < 1e-9:
            exp_l = _v_scale(r_avg, -1.0)
        mb.add_quad(
            mat_sides,
            b_bl, a_bl, a_tl, b_tl,
            (uv_v_b, 0.0), (uv_v_a, 0.0), (uv_v_a, 1.0), (uv_v_b, 1.0),
            exp_l,
        )
    if cap_start:
        mb.add_quad(
            mat_sides,
            a_bl, a_br, a_tr, a_tl,
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
            _v_scale(sa["T"], -1.0),
        )
    if cap_end:
        mb.add_quad(
            mat_sides,
            b_br, b_bl, b_tl, b_tr,
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
            sb["T"],
        )


def lerp_sample(sa: dict[str, Any], sb: dict[str, Any], frac: float, s_b_eff: float | None = None) -> dict[str, Any]:
    """2サンプル点間を補間した中間サンプルを生成する（可変幅 half_w_l / half_w_r も補間）。"""
    sa_s = float(sa["s_m"])
    sb_s = float(sb["s_m"]) if s_b_eff is None else s_b_eff
    pos = _v_add(_v_scale(sa["pos"], 1.0 - frac), _v_scale(sb["pos"], frac))
    t_vec = _v_norm(_v_add(_v_scale(sa["T"], 1.0 - frac), _v_scale(sb["T"], frac)))
    r_vec = _v_norm(_v_add(_v_scale(sa["R"], 1.0 - frac), _v_scale(sb["R"], frac)))
    u_vec = _v_norm(_v_add(_v_scale(sa["U"], 1.0 - frac), _v_scale(sb["U"], frac)))
    out: dict[str, Any] = {
        "idx": sa["idx"],
        "s_m": sa_s + (sb_s - sa_s) * frac,
        "pos": pos,
        "bank_deg": float(sa.get("bank_deg", 0.0)) * (1.0 - frac) + float(sb.get("bank_deg", 0.0)) * frac,
        "sector_id": sa["sector_id"],
        "structure": sa["structure"],
        "T": t_vec,
        "R": r_vec,
        "U": u_vec,
        "open_left": bool(sa.get("open_left", False)),
        "open_right": bool(sa.get("open_right", False)),
    }
    if "half_w_l" in sa or "half_w_l" in sb:
        hwl_a = float(sa.get("half_w_l", sa.get("half_w_r", 6.0)))
        hwl_b = float(sb.get("half_w_l", sb.get("half_w_r", hwl_a)))
        out["half_w_l"] = hwl_a * (1.0 - frac) + hwl_b * frac
    if "half_w_r" in sa or "half_w_r" in sb:
        hwr_a = float(sa.get("half_w_r", sa.get("half_w_l", 6.0)))
        hwr_b = float(sb.get("half_w_r", sb.get("half_w_l", hwr_a)))
        out["half_w_r"] = hwr_a * (1.0 - frac) + hwr_b * frac
    if "col_ext_l" in sa or "col_ext_l" in sb:
        out["col_ext_l"] = float(sa.get("col_ext_l", 0.0)) * (1.0 - frac) + float(sb.get("col_ext_l", 0.0)) * frac
    if "col_ext_r" in sa or "col_ext_r" in sb:
        out["col_ext_r"] = float(sa.get("col_ext_r", 0.0)) * (1.0 - frac) + float(sb.get("col_ext_r", 0.0)) * frac
    if "has_median" in sa:
        out["has_median"] = sa["has_median"]
    return out


def _triangulate_polygon_2d(poly: list[Vec2]) -> list[tuple[int, int, int]]:
    """単純2D多角形（CCW想定）を耳切り法で三角形分割する（ゼロ退化・外部依存なし）。"""
    n = len(poly)
    if n < 3:
        return []
    # 符号付き面積で向きを確認し CCW 化
    area2 = sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n))
    idxs = list(range(n)) if area2 >= 0.0 else list(reversed(range(n)))

    def _cross2(o: Vec2, a: Vec2, b: Vec2) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def _pt_in_tri(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool:
        c1 = _cross2(a, b, p)
        c2 = _cross2(b, c, p)
        c3 = _cross2(c, a, p)
        return c1 >= -1e-9 and c2 >= -1e-9 and c3 >= -1e-9

    tris: list[tuple[int, int, int]] = []
    guard = 0
    while len(idxs) > 3 and guard < n * n:
        guard += 1
        m = len(idxs)
        ear_found = False
        for k in range(m):
            i_prev = idxs[(k - 1) % m]
            i_curr = idxs[k]
            i_next = idxs[(k + 1) % m]
            a, b, c = poly[i_prev], poly[i_curr], poly[i_next]
            if _cross2(a, b, c) <= 1e-9:
                continue
            inside = False
            for j in idxs:
                if j in (i_prev, i_curr, i_next):
                    continue
                if _pt_in_tri(poly[j], a, b, c):
                    inside = True
                    break
            if not inside:
                tris.append((i_prev, i_curr, i_next))
                idxs.pop(k)
                ear_found = True
                break
        if not ear_found:
            break
    if len(idxs) == 3:
        a, b, c = poly[idxs[0]], poly[idxs[1]], poly[idxs[2]]
        if abs(_cross2(a, b, c)) > 1e-9:
            tris.append((idxs[0], idxs[1], idxs[2]))
    return tris


def _emit_cap_poly_2d(
    mb: Any,
    sample: dict[str, Any],
    poly_uv: list[Vec2],
    normal_sign: float,
    mat: str,
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
) -> None:
    """sample 断面上の 2D 多角形 poly_uv を法線 normal_sign * sample['T'] 向きで三角形分割して追加する。"""
    tris = _triangulate_polygon_2d(poly_uv)
    if not tris:
        return
    exp_n = _v_scale(sample["T"], normal_sign)
    # MeshBuilder.add_quad の代わりに共有可能な頂点で三角形を直接追加できるが、
    # add_quad 互換で退化三角形の無い quad/tri を出力するため add_tri がある場合は使用し、
    # 無ければ 1 頂点重複ゼロの退化しない三角形出力、または mb API を確認する
    pts_3d = [cross_point(sample, u, v) for u, v in poly_uv]
    if hasattr(mb, "tris_by_mat") and hasattr(mb, "_add_pos") and hasattr(mb, "_add_norm") and hasattr(mb, "_add_uv"):
        v_ids = [mb._add_pos(p) for p in pts_3d]
        uv_ids = [mb._add_uv((u * 0.1, v * 0.1)) for u, v in poly_uv]
        n_id = mb._add_norm(_v_norm(exp_n))
        bucket = mb.tris_by_mat.setdefault(mat, [])
        for i0, i1, i2 in tris:
            a, b, c = pts_3d[i0], pts_3d[i1], pts_3d[i2]
            cn = _v_cross(_v_sub(b, a), _v_sub(c, a))
            if 0.5 * _v_len(cn) < 1e-6:
                continue
            if _v_dot(cn, exp_n) < 0.0:
                i1, i2 = i2, i1
            bucket.append(((v_ids[i0], n_id, uv_ids[i0]), (v_ids[i1], n_id, uv_ids[i1]), (v_ids[i2], n_id, uv_ids[i2])))
    else:
        for i0, i1, i2 in tris:
            a, b, c = pts_3d[i0], pts_3d[i1], pts_3d[i2]
            mb.add_quad(mat, a, b, c, c, (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), exp_n)


def _sample_profile_params(
    s: dict[str, Any],
    half_w: float,
    wall_t: float,
    open_left: bool,
    open_right: bool,
) -> tuple[float, float, float, float, float, str]:
    hw_l = float(s.get("half_w_l", half_w))
    hw_r = float(s.get("half_w_r", half_w))
    ext_l = float(s.get("col_ext_l", 0.0)) if open_left else 0.0
    ext_r = float(s.get("col_ext_r", 0.0)) if open_right else 0.0
    col_in_l = hw_l - 0.14 + ext_l
    col_in_r = hw_r - 0.14 + ext_r
    col_out_l = hw_l + wall_t
    col_out_r = hw_r + wall_t
    struct_type = str(s.get("structure", "elevated"))
    return col_in_l, col_in_r, col_out_l, col_out_r, hw_l, struct_type


def add_colmesh_profile_ex(
    mb: Any,
    sa: dict[str, Any],
    sb: dict[str, Any],
    half_w: float,
    wall_t: float,
    deck_t: float,
    uv_vr_a: float,
    uv_vr_b: float,
    uv_vw_a: float,
    uv_vw_b: float,
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
    *,
    road_mat: str = "c1_asphalt_road",
    has_median: bool = True,
    open_left: bool = False,
    open_right: bool = False,
    split_wall_v: float | None = None,
) -> None:
    """
    壁開口 (open_left / open_right)、可変幅 (half_w_l / half_w_r)、
    トンネル屋根保持開口、および中央分離帯有無 (has_median) に対応した
    水密マニフォールド Colmesh-1 断面を生成する。
    """
    col_in_l_a, col_in_r_a, col_out_l_a, col_out_r_a, _, struct_type = _sample_profile_params(
        sa, half_w, wall_t, open_left, open_right
    )
    col_in_l_b, col_in_r_b, col_out_l_b, col_out_r_b, _, _ = _sample_profile_params(
        sb, half_w, wall_t, open_left, open_right
    )

    col_med_half = 0.36
    col_med_h = 1.45
    tunnel_roof_top = 5.8
    col_wall_h = 5.2 if struct_type in ("trench", "tunnel") else 2.8

    r_avg = _v_norm(_v_add(sa["R"], sb["R"]))
    u_avg = _v_norm(_v_add(sa["U"], sb["U"]))

    def add_strip(
        u0_a: float, v0: float, u1_a: float, v1: float,
        u0_b: float, u1_b: float,
        mat: str, exp_n: Vec3,
        uu0: float, uu1: float, vv0: float, vv1: float,
    ) -> None:
        pa0 = cross_point(sa, u0_a, v0)
        pa1 = cross_point(sa, u1_a, v1)
        pb1 = cross_point(sb, u1_b, v1)
        pb0 = cross_point(sb, u0_b, v0)
        # テーパ壁の場合は実法線を採用して向き整合性を確保
        raw_n = _v_cross(_v_sub(pa1, pa0), _v_sub(pb1, pa0))
        if _v_len(raw_n) > 1e-9:
            eff_n = _v_norm(raw_n) if _v_dot(raw_n, exp_n) >= 0.0 else _v_norm(_v_scale(raw_n, -1.0))
        else:
            eff_n = exp_n
        mb.add_quad(
            mat, pa0, pa1, pb1, pb0,
            (uu0, vv0), (uu1, vv0), (uu1, vv1), (uu0, vv1),
            eff_n,
        )

    # 上面（中央分離帯あり/なし）
    if has_median:
        add_strip(-col_in_l_a, 0.0, -col_med_half, 0.0, -col_in_l_b, -col_med_half, road_mat, u_avg, 0.0, 0.5, uv_vr_a, uv_vr_b)
        add_strip(-col_med_half, 0.0, -col_med_half, col_med_h, -col_med_half, -col_med_half, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_med_half, col_med_h, col_med_half, col_med_h, -col_med_half, col_med_half, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_med_half, col_med_h, col_med_half, 0.0, col_med_half, col_med_half, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_med_half, 0.0, col_in_r_a, 0.0, col_med_half, col_in_r_b, road_mat, u_avg, 0.5, 1.0, uv_vr_a, uv_vr_b)
    else:
        add_strip(-col_in_l_a, 0.0, col_in_r_a, 0.0, -col_in_l_b, col_in_r_b, road_mat, u_avg, 0.0, 1.0, uv_vr_a, uv_vr_b)

    if struct_type == "tunnel":
        # 天井上面・天井下面（開口の有無に関わらず常に水密トンネル屋根を保持）
        add_strip(col_in_r_a, 5.2, -col_in_l_a, 5.2, col_in_r_b, -col_in_l_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_out_l_a, tunnel_roof_top, col_out_r_a, tunnel_roof_top, -col_out_l_b, col_out_r_b, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)

        # 屋根左右外縁 (5.2 .. 5.8) は常に存在
        add_strip(col_out_r_a, tunnel_roof_top, col_out_r_a, 5.2, col_out_r_b, col_out_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_out_l_a, 5.2, -col_out_l_a, tunnel_roof_top, -col_out_l_b, -col_out_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)

        # 右側壁または右開口 (5.2m壁は v=2.8 で分割して elevated 遷移時の T-junction を解消)
        if not open_right:
            add_strip(col_in_r_a, 0.0, col_in_r_a, 2.8, col_in_r_b, col_in_r_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_in_r_a, 2.8, col_in_r_a, 5.2, col_in_r_b, col_in_r_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_out_r_a, 5.2, col_out_r_a, 2.8, col_out_r_b, col_out_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_out_r_a, 2.8, col_out_r_a, -deck_t, col_out_r_b, col_out_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        else:
            add_strip(col_in_r_a, 0.0, col_in_r_a, -deck_t, col_in_r_b, col_in_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_out_r_a, 5.2, col_in_r_a, 5.2, col_out_r_b, col_in_r_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)

        # 底面は (-col_in_l, -deck_t) と (+col_in_r, -deck_t) で分割し、開口遷移時に T-junction が生じないようにする
        if not open_right:
            add_strip(col_out_r_a, -deck_t, col_in_r_a, -deck_t, col_out_r_b, col_in_r_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_in_r_a, -deck_t, -col_in_l_a, -deck_t, col_in_r_b, -col_in_l_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        if not open_left:
            add_strip(-col_in_l_a, -deck_t, -col_out_l_a, -deck_t, -col_in_l_b, -col_out_l_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)

        # 左側壁または左開口
        if not open_left:
            add_strip(-col_out_l_a, -deck_t, -col_out_l_a, 2.8, -col_out_l_b, -col_out_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_out_l_a, 2.8, -col_out_l_a, 5.2, -col_out_l_b, -col_out_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_in_l_a, 5.2, -col_in_l_a, 2.8, -col_in_l_b, -col_in_l_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_in_l_a, 2.8, -col_in_l_a, 0.0, -col_in_l_b, -col_in_l_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        else:
            add_strip(-col_in_l_a, -deck_t, -col_in_l_a, 0.0, -col_in_l_b, -col_in_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_in_l_a, 5.2, -col_out_l_a, 5.2, -col_in_l_b, -col_out_l_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        return

    # 非トンネル (elevated / bridge / trench)
    if not open_right:
        if col_wall_h > 2.85:
            add_strip(col_in_r_a, 0.0, col_in_r_a, 2.8, col_in_r_b, col_in_r_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_in_r_a, 2.8, col_in_r_a, col_wall_h, col_in_r_b, col_in_r_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_in_r_a, col_wall_h, col_out_r_a, col_wall_h, col_in_r_b, col_out_r_b, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_out_r_a, col_wall_h, col_out_r_a, 2.8, col_out_r_b, col_out_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_out_r_a, 2.8, col_out_r_a, -deck_t, col_out_r_b, col_out_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        else:
            add_strip(col_in_r_a, 0.0, col_in_r_a, col_wall_h, col_in_r_b, col_in_r_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_in_r_a, col_wall_h, col_out_r_a, col_wall_h, col_in_r_b, col_out_r_b, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(col_out_r_a, col_wall_h, col_out_r_a, -deck_t, col_out_r_b, col_out_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    else:
        add_strip(col_in_r_a, 0.0, col_in_r_a, -deck_t, col_in_r_b, col_in_r_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)

    if not open_right:
        add_strip(col_out_r_a, -deck_t, col_in_r_a, -deck_t, col_out_r_b, col_in_r_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(col_in_r_a, -deck_t, -col_in_l_a, -deck_t, col_in_r_b, -col_in_l_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
    if not open_left:
        add_strip(-col_in_l_a, -deck_t, -col_out_l_a, -deck_t, -col_in_l_b, -col_out_l_b, "c1_col_wall", _v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)

    if not open_left:
        if col_wall_h > 2.85:
            add_strip(-col_out_l_a, -deck_t, -col_out_l_a, 2.8, -col_out_l_b, -col_out_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_out_l_a, 2.8, -col_out_l_a, col_wall_h, -col_out_l_b, -col_out_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_out_l_a, col_wall_h, -col_in_l_a, col_wall_h, -col_out_l_b, -col_in_l_b, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_in_l_a, col_wall_h, -col_in_l_a, 2.8, -col_in_l_b, -col_in_l_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_in_l_a, 2.8, -col_in_l_a, 0.0, -col_in_l_b, -col_in_l_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        else:
            add_strip(-col_out_l_a, -deck_t, -col_out_l_a, col_wall_h, -col_out_l_b, -col_out_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_out_l_a, col_wall_h, -col_in_l_a, col_wall_h, -col_out_l_b, -col_in_l_b, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
            add_strip(-col_in_l_a, col_wall_h, -col_in_l_a, 0.0, -col_in_l_b, -col_in_l_b, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    else:
        add_strip(-col_in_l_a, -deck_t, -col_in_l_a, 0.0, -col_in_l_b, -col_in_l_b, "c1_col_wall", _v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)


def _emit_colmesh_end_cap(
    mb: Any,
    s: dict[str, Any],
    half_w: float,
    wall_t: float,
    deck_t: float,
    has_median: bool,
    open_left: bool,
    open_right: bool,
    normal_sign: float,
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
) -> None:
    """セクターまたはランプ端部の全断面を水密に閉じる（エッジ共有ゼロ・T-junctionゼロ）。"""
    col_in_l, col_in_r, col_out_l, col_out_r, _, struct_type = _sample_profile_params(
        s, half_w, wall_t, open_left, open_right
    )
    med_h, med_v = 0.36, 1.45
    wall_h = 5.2 if struct_type in ("trench", "tunnel") else 2.8

    def _road_top_pts() -> list[Vec2]:
        if has_median:
            return [(col_in_r, 0.0), (med_h, 0.0), (med_h, med_v), (-med_h, med_v), (-med_h, 0.0), (-col_in_l, 0.0)]
        return [(col_in_r, 0.0), (-col_in_l, 0.0)]

    if struct_type != "tunnel":
        poly: list[Vec2] = []
        if not open_left:
            poly.append((-col_out_l, -deck_t))
        poly.append((-col_in_l, -deck_t))
        poly.append((col_in_r, -deck_t))
        if not open_right:
            poly.append((col_out_r, -deck_t))
            if wall_h > 2.85:
                poly.append((col_out_r, 2.8))
            poly.append((col_out_r, wall_h))
            poly.append((col_in_r, wall_h))
            if wall_h > 2.85:
                poly.append((col_in_r, 2.8))
        poly.extend(_road_top_pts())
        if not open_left:
            if wall_h > 2.85:
                poly.append((-col_in_l, 2.8))
            poly.append((-col_in_l, wall_h))
            poly.append((-col_out_l, wall_h))
            if wall_h > 2.85:
                poly.append((-col_out_l, 2.8))
        _emit_cap_poly_2d(mb, s, poly, normal_sign, "c1_col_wall", cross_point)
        return

    # トンネル断面
    if open_left and open_right:
        deck_poly = [(-col_in_l, -deck_t), (col_in_r, -deck_t), *_road_top_pts()]
        roof_poly = [(-col_out_l, 5.2), (-col_in_l, 5.2), (col_in_r, 5.2), (col_out_r, 5.2), (col_out_r, 5.8), (-col_out_l, 5.8)]
        _emit_cap_poly_2d(mb, s, deck_poly, normal_sign, "c1_col_wall", cross_point)
        _emit_cap_poly_2d(mb, s, roof_poly, normal_sign, "c1_col_wall", cross_point)
    elif open_left or open_right:
        if open_right and not open_left:
            c_poly = [
                (-col_out_l, -deck_t),
                (-col_in_l, -deck_t),
                (col_in_r, -deck_t),
                *_road_top_pts(),
                (-col_in_l, 2.8),
                (-col_in_l, 5.2),
                (col_in_r, 5.2),
                (col_out_r, 5.2),
                (col_out_r, 5.8),
                (-col_out_l, 5.8),
                (-col_out_l, 5.2),
                (-col_out_l, 2.8),
            ]
        else:
            c_poly = [
                (-col_in_l, -deck_t),
                (col_in_r, -deck_t),
                (col_out_r, -deck_t),
                (col_out_r, 2.8),
                (col_out_r, 5.2),
                (col_out_r, 5.8),
                (-col_out_l, 5.8),
                (-col_out_l, 5.2),
                (-col_in_l, 5.2),
                (col_in_r, 5.2),
                (col_in_r, 2.8),
                *_road_top_pts(),
            ]
        _emit_cap_poly_2d(mb, s, c_poly, normal_sign, "c1_col_wall", cross_point)
    else:
        u_poly = [
            (-col_out_l, -deck_t),
            (-col_in_l, -deck_t),
            (col_in_r, -deck_t),
            (col_out_r, -deck_t),
            (col_out_r, 2.8),
            (col_out_r, 5.2),
            (col_in_r, 5.2),
            (col_in_r, 2.8),
            *_road_top_pts(),
            (-col_in_l, 2.8),
            (-col_in_l, 5.2),
            (-col_out_l, 5.2),
            (-col_out_l, 2.8),
        ]
        roof_poly = [(-col_out_l, 5.2), (-col_in_l, 5.2), (col_in_r, 5.2), (col_out_r, 5.2), (col_out_r, 5.8), (-col_out_l, 5.8)]
        _emit_cap_poly_2d(mb, s, u_poly, normal_sign, "c1_col_wall", cross_point)
        _emit_cap_poly_2d(mb, s, roof_poly, normal_sign, "c1_col_wall", cross_point)


def _emit_colmesh_transition_caps(
    mb: Any,
    s: dict[str, Any],
    half_w: float,
    wall_t: float,
    deck_t: float,
    prev_state: tuple[str, bool, bool, bool],
    curr_state: tuple[str, bool, bool, bool],
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
) -> None:
    """隣接セグメント間で structure / open_left / open_right が変化する位置に水密断面キャップを生成する。"""
    st_p, ol_p, or_p, _ = prev_state
    st_c, ol_c, or_c, _ = curr_state
    wh_p = 5.2 if st_p in ("trench", "tunnel") else 2.8
    wh_c = 5.2 if st_c in ("trench", "tunnel") else 2.8

    _, _, col_out_l_p, col_out_r_p, _, _ = _sample_profile_params(s, half_w, wall_t, ol_p, or_p)
    col_in_l_p = float(s.get("half_w_l", half_w)) - 0.14 + (float(s.get("col_ext_l", 0.0)) if ol_p else 0.0)
    col_in_r_p = float(s.get("half_w_r", half_w)) - 0.14 + (float(s.get("col_ext_r", 0.0)) if or_p else 0.0)
    col_in_l_c = float(s.get("half_w_l", half_w)) - 0.14 + (float(s.get("col_ext_l", 0.0)) if ol_c else 0.0)
    col_in_r_c = float(s.get("half_w_r", half_w)) - 0.14 + (float(s.get("col_ext_r", 0.0)) if or_c else 0.0)
    col_out_l = col_out_l_p
    col_out_r = col_out_r_p

    # 左側壁遷移
    if ol_p != ol_c:
        if not ol_p and ol_c:
            poly_l = [(-col_out_l, -deck_t), (-col_in_l_p, -deck_t), (-col_in_l_c, 0.0)]
            if wh_p > 2.85:
                poly_l.extend([(-col_in_l_p, 2.8), (-col_in_l_p, wh_p), (-col_out_l, wh_p), (-col_out_l, 2.8)])
            else:
                poly_l.extend([(-col_in_l_p, wh_p), (-col_out_l, wh_p)])
            _emit_cap_poly_2d(mb, s, poly_l, 1.0, "c1_col_wall", cross_point)
        else:
            poly_l = [(-col_out_l, -deck_t), (-col_in_l_c, -deck_t), (-col_in_l_c, 0.0)]
            if wh_c > 2.85:
                poly_l.extend([(-col_in_l_c, 2.8), (-col_in_l_c, wh_c), (-col_out_l, wh_c), (-col_out_l, 2.8)])
            else:
                poly_l.extend([(-col_in_l_c, wh_c), (-col_out_l, wh_c)])
            _emit_cap_poly_2d(mb, s, poly_l, -1.0, "c1_col_wall", cross_point)
    elif not ol_p and not ol_c and abs(wh_p - wh_c) > 1e-3:
        v_lo, v_hi = min(wh_p, wh_c), max(wh_p, wh_c)
        nsign = 1.0 if wh_p > wh_c else -1.0
        poly_l = [(-col_out_l, v_lo), (-col_in_l_p, v_lo), (-col_in_l_p, v_hi), (-col_out_l, v_hi)]
        _emit_cap_poly_2d(mb, s, poly_l, nsign, "c1_col_wall", cross_point)

    # 右側壁遷移
    if or_p != or_c:
        if not or_p and or_c:
            poly_r = [(col_in_r_p, -deck_t), (col_out_r, -deck_t)]
            if wh_p > 2.85:
                poly_r.extend([(col_out_r, 2.8), (col_out_r, wh_p), (col_in_r_p, wh_p), (col_in_r_p, 2.8)])
            else:
                poly_r.extend([(col_out_r, wh_p), (col_in_r_p, wh_p)])
            poly_r.append((col_in_r_p, 0.0))
            _emit_cap_poly_2d(mb, s, poly_r, 1.0, "c1_col_wall", cross_point)
        else:
            poly_r = [(col_in_r_c, -deck_t), (col_out_r, -deck_t)]
            if wh_c > 2.85:
                poly_r.extend([(col_out_r, 2.8), (col_out_r, wh_c), (col_in_r_c, wh_c), (col_in_r_c, 2.8)])
            else:
                poly_r.extend([(col_out_r, wh_c), (col_in_r_c, wh_c)])
            poly_r.append((col_in_r_c, 0.0))
            _emit_cap_poly_2d(mb, s, poly_r, -1.0, "c1_col_wall", cross_point)
    elif not or_p and not or_c and abs(wh_p - wh_c) > 1e-3:
        v_lo, v_hi = min(wh_p, wh_c), max(wh_p, wh_c)
        nsign = 1.0 if wh_p > wh_c else -1.0
        poly_r = [(col_in_r_p, v_lo), (col_out_r, v_lo), (col_out_r, v_hi), (col_in_r_p, v_hi)]
        _emit_cap_poly_2d(mb, s, poly_r, nsign, "c1_col_wall", cross_point)

    # トンネル屋根遷移 (tunnel <-> 非tunnel)
    if (st_p == "tunnel") != (st_c == "tunnel"):
        nsign = 1.0 if st_p == "tunnel" else -1.0
        ol_t = ol_p if st_p == "tunnel" else ol_c
        or_t = or_p if st_p == "tunnel" else or_c
        cil = float(s.get("half_w_l", half_w)) - 0.14 + (float(s.get("col_ext_l", 0.0)) if ol_t else 0.0)
        cir = float(s.get("half_w_r", half_w)) - 0.14 + (float(s.get("col_ext_r", 0.0)) if or_t else 0.0)
        # (-col_out_l, 5.2), (-cil, 5.2), (cir, 5.2), (col_out_r, 5.2), (col_out_r, 5.8), (-col_out_l, 5.8)
        roof_poly = [(-col_out_l, 5.2), (-cil, 5.2), (cir, 5.2), (col_out_r, 5.2), (col_out_r, 5.8), (-col_out_l, 5.8)]
        _emit_cap_poly_2d(mb, s, roof_poly, nsign, "c1_col_wall", cross_point)


def _add_terminal_wall_block(
    vis: Any,
    col: Any,
    sample: dict[str, Any],
    half_w: float,
    wall_t: float,
    deck_t: float,
    is_start: bool,
    add_extruded_box_segment: Callable[..., Any],
) -> None:
    """独立閉鎖終端 (cap_start_wall / cap_end_wall) に水密 2.8m 終端コンクリート壁を追加する。"""
    hw_l = float(sample.get("half_w_l", half_w))
    hw_r = float(sample.get("half_w_r", half_w))
    t_vec = sample["T"]
    if is_start:
        p_a = _v_sub(sample["pos"], _v_scale(t_vec, 0.55))
        p_b = _v_add(sample["pos"], _v_scale(t_vec, 0.05))
    else:
        p_a = _v_sub(sample["pos"], _v_scale(t_vec, 0.05))
        p_b = _v_add(sample["pos"], _v_scale(t_vec, 0.55))
    sa_w = {"pos": p_a, "R": sample["R"], "T": t_vec, "U": sample["U"]}
    sb_w = {"pos": p_b, "R": sample["R"], "T": t_vec, "U": sample["U"]}

    add_extruded_box_segment(
        col, sa_w, sb_w,
        -(hw_l + wall_t), hw_r + wall_t, -deck_t, 2.8,
        mat_top="c1_col_wall", mat_sides="c1_col_wall",
        cap_start=True, cap_end=True, uv_v_a=0.0, uv_v_b=1.0,
    )
    add_extruded_box_segment(
        vis, sa_w, sb_w,
        -(hw_l + wall_t + 0.02), hw_r + wall_t + 0.02, -deck_t - 0.02, 2.8,
        mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
        cap_start=True, cap_end=True, uv_v_a=0.0, uv_v_b=1.0,
    )


def build_route_segment_meshes(
    samples: list[dict[str, Any]],
    seg_indices: list[int],
    width_m: float,
    has_median: bool,
    closed: bool,
    *,
    mesh_builder_cls: type,
    add_extruded_box_segment: Callable[..., Any],
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
    lerp_sample: Callable[[dict[str, Any], dict[str, Any], float, float | None], dict[str, Any]],
) -> tuple[Any, Any, Any]:
    """拡張路線・JCTランプ1セクター分の Visual / LOD / 水密 Colmesh-1 を生成する。"""
    half_w = width_m * 0.5
    wall_t = 0.5
    deck_t = 0.6

    n_all = len(samples)
    vis = mesh_builder_cls()
    lod = mesh_builder_cls()
    col = mesh_builder_cls(weld_vertices=True)

    uv_pitch_road = 16.0
    uv_pitch_wall = 8.0

    valid_seg_indices = [idx for idx in seg_indices if closed or idx + 1 < n_all]
    if not valid_seg_indices:
        return vis, lod, col

    def _lerp_ex(sa: dict[str, Any], sb: dict[str, Any], frac: float, s_b_eff: float) -> dict[str, Any]:
        sm = lerp_sample(sa, sb, frac, s_b_eff)
        if "half_w_l" in sa or "half_w_l" in sb:
            hwl_a = float(sa.get("half_w_l", half_w))
            hwl_b = float(sb.get("half_w_l", half_w))
            sm["half_w_l"] = hwl_a * (1.0 - frac) + hwl_b * frac
        if "half_w_r" in sa or "half_w_r" in sb:
            hwr_a = float(sa.get("half_w_r", half_w))
            hwr_b = float(sb.get("half_w_r", half_w))
            sm["half_w_r"] = hwr_a * (1.0 - frac) + hwr_b * frac
        if "col_ext_l" in sa or "col_ext_l" in sb:
            sm["col_ext_l"] = float(sa.get("col_ext_l", 0.0)) * (1.0 - frac) + float(sb.get("col_ext_l", 0.0)) * frac
        if "col_ext_r" in sa or "col_ext_r" in sb:
            sm["col_ext_r"] = float(sa.get("col_ext_r", 0.0)) * (1.0 - frac) + float(sb.get("col_ext_r", 0.0)) * frac
        sm["open_left"] = bool(sa.get("open_left", False))
        sm["open_right"] = bool(sa.get("open_right", False))
        if "has_median" in sa:
            sm["has_median"] = sa["has_median"]
        return sm

    prev_state: tuple[str, bool, bool, bool] | None = None

    for pos_i, idx in enumerate(valid_seg_indices):
        sa = samples[idx]
        sb = samples[(idx + 1) % n_all]
        s_a = sa["s_m"]
        s_b = sb["s_m"] if sb["s_m"] > s_a else sa["s_m"] + 15.0

        vr_a, vr_b = s_a / uv_pitch_road, s_b / uv_pitch_road
        vw_a, vw_b = s_a / uv_pitch_wall, s_b / uv_pitch_wall
        open_l = bool(sa.get("open_left", False))
        open_r = bool(sa.get("open_right", False))
        seg_has_median = bool(sa["has_median"]) if "has_median" in sa else has_median

        hw_l_a = float(sa.get("half_w_l", half_w))
        hw_r_a = float(sa.get("half_w_r", half_w))
        hw_l_b = float(sb.get("half_w_l", half_w))
        hw_r_b = float(sb.get("half_w_r", half_w))

        cap_s = (not closed) and (idx == 0)
        cap_e = (not closed) and (idx + 1 == n_all - 1)
        curr_state = (str(sa["structure"]), open_l, open_r, seg_has_median)

        # 隣接セグメントとの Colmesh-1 & Visual 遷移キャップ
        if prev_state is not None and prev_state != curr_state:
            _emit_colmesh_transition_caps(col, sa, half_w, wall_t, deck_t, prev_state, curr_state, cross_point)
            st_p, ol_p, or_p, _ = prev_state
            if ol_p != open_l:
                vh = 5.2 if (st_p == "tunnel" or sa["structure"] == "tunnel") else 1.48
                _emit_cap_poly_2d(
                    vis, sa,
                    [(-hw_l_a - wall_t, -0.05), (-hw_l_a, -0.05), (-hw_l_a, vh), (-hw_l_a - wall_t, vh)],
                    1.0 if (not ol_p and open_l) else -1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )
            if or_p != open_r:
                vh = 5.2 if (st_p == "tunnel" or sa["structure"] == "tunnel") else 1.48
                _emit_cap_poly_2d(
                    vis, sa,
                    [(hw_r_a, -0.05), (hw_r_a + wall_t, -0.05), (hw_r_a + wall_t, vh), (hw_r_a, vh)],
                    1.0 if (not or_p and open_r) else -1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )

        # 隣接セクター境界に open_left / open_right 変化がある場合は Visual 壁キャップを付与
        if pos_i == 0 and idx > 0:
            s_prev = samples[idx - 1]
            if bool(s_prev.get("open_left", False)) and not open_l:
                vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                _emit_cap_poly_2d(vis, sa, [(-hw_l_a - wall_t, -0.05), (-hw_l_a, -0.05), (-hw_l_a, vh), (-hw_l_a - wall_t, vh)], -1.0, "c1_barrier_wall", cross_point)
            if bool(s_prev.get("open_right", False)) and not open_r:
                vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                _emit_cap_poly_2d(vis, sa, [(hw_r_a, -0.05), (hw_r_a + wall_t, -0.05), (hw_r_a + wall_t, vh), (hw_r_a, vh)], -1.0, "c1_barrier_wall", cross_point)

        # セクター先頭端の水密 Colmesh-1 キャップ
        if pos_i == 0 and not closed:
            _emit_colmesh_end_cap(col, sa, half_w, wall_t, deck_t, seg_has_median, open_l, open_r, -1.0, cross_point)

        # 接続端の中央分離帯 Visual キャップ
        if cap_s and seg_has_median and sa.get("cap_median_start"):
            _emit_cap_poly_2d(vis, sa, [(-0.36, 0.0), (0.36, 0.0), (0.36, 0.24), (-0.36, 0.24)], -1.0, "c1_median_wall", cross_point)
            for v_lo, v_hi in ((0.44, 0.62), (0.68, 0.86)):
                _emit_cap_poly_2d(vis, sa, [(-0.35, v_lo), (-0.23, v_lo), (-0.23, v_hi), (-0.35, v_hi)], -1.0, "c1_guardrail_metal", cross_point)
                _emit_cap_poly_2d(vis, sa, [(0.23, v_lo), (0.35, v_lo), (0.35, v_hi), (0.23, v_hi)], -1.0, "c1_guardrail_metal", cross_point)

        # Visual 路面スラブ（可変幅テーパ対応）
        has_joint = sa["structure"] in ("elevated", "bridge") and idx % 5 == 0 and (not open_l and not open_r) and abs(hw_l_a - hw_l_b) < 1e-3 and abs(hw_r_a - hw_r_b) < 1e-3
        if has_joint:
            s_mid = _lerp_ex(sa, sb, 0.05, s_b)
            vr_m = vr_a + (vr_b - vr_a) * 0.05
            vw_m = vw_a + (vw_b - vw_a) * 0.05
            _add_tapered_box_segment(
                vis, sa, s_mid, -hw_l_a, hw_r_a, -hw_l_a, hw_r_a, -deck_t, 0.0,
                mat_top="c1_expansion_joint", mat_sides="c1_barrier_wall",
                cap_start=cap_s, cap_end=False, uv_v_a=0.0, uv_v_b=1.0, uv_u_range=(0.0, 1.0),
                cross_point=cross_point,
            )
            _add_tapered_box_segment(
                vis, s_mid, sb, -hw_l_a, hw_r_a, -hw_l_b, hw_r_b, -deck_t, 0.0,
                mat_top="c1_asphalt_road", mat_sides="c1_barrier_wall",
                cap_start=False, cap_end=cap_e, uv_v_a=vr_m, uv_v_b=vr_b, uv_u_range=(0.0, 1.0),
                cross_point=cross_point,
            )
        else:
            _add_tapered_box_segment(
                vis, sa, sb, -hw_l_a, hw_r_a, -hw_l_b, hw_r_b, -deck_t, 0.0,
                mat_top="c1_asphalt_road", mat_sides="c1_barrier_wall",
                cap_start=cap_s, cap_end=cap_e, uv_v_a=vr_a, uv_v_b=vr_b, uv_u_range=(0.0, 1.0),
                cross_point=cross_point,
            )

        # 外壁・ガードレール（開口していない側のみ描画）
        gr_a, gr_b = s_a / 4.0, s_b / 4.0
        if sa["structure"] != "tunnel":
            if not open_l:
                _add_tapered_box_segment(
                    vis, sa, sb, -hw_l_a - wall_t, -hw_l_a, -hw_l_b - wall_t, -hw_l_b, -0.05, 0.50,
                    mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b, include_top=False,
                    cross_point=cross_point,
                )
                _add_tapered_box_segment(
                    vis, sa, sb, -hw_l_a - wall_t, -hw_l_a, -hw_l_b - wall_t, -hw_l_b, 0.50, 1.48,
                    mat_top="c1_guardrail_metal", mat_sides="c1_soundbarrier_panel",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b, include_bottom=False,
                    cross_point=cross_point,
                )
                if min(hw_l_a, hw_l_b) >= 0.4:
                    _add_tapered_box_segment(
                        vis, sa, sb, -hw_l_a, -hw_l_a + 0.14, -hw_l_b, -hw_l_b + 0.14, 0.46, 0.88,
                        mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                        cap_start=False, cap_end=False, uv_v_a=gr_a, uv_v_b=gr_b, include_left=False,
                        cross_point=cross_point,
                    )
            if not open_r:
                _add_tapered_box_segment(
                    vis, sa, sb, hw_r_a, hw_r_a + wall_t, hw_r_b, hw_r_b + wall_t, -0.05, 0.50,
                    mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b, include_top=False,
                    cross_point=cross_point,
                )
                _add_tapered_box_segment(
                    vis, sa, sb, hw_r_a, hw_r_a + wall_t, hw_r_b, hw_r_b + wall_t, 0.50, 1.48,
                    mat_top="c1_guardrail_metal", mat_sides="c1_soundbarrier_panel",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b, include_bottom=False,
                    cross_point=cross_point,
                )
                if min(hw_r_a, hw_r_b) >= 0.4:
                    _add_tapered_box_segment(
                        vis, sa, sb, hw_r_a - 0.14, hw_r_a, hw_r_b - 0.14, hw_r_b, 0.46, 0.88,
                        mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                        cap_start=False, cap_end=False, uv_v_a=gr_a, uv_v_b=gr_b, include_right=False,
                        cross_point=cross_point,
                    )
        else:
            if not open_l:
                _add_tapered_box_segment(
                    vis, sa, sb, -hw_l_a - wall_t, -hw_l_a, -hw_l_b - wall_t, -hw_l_b, -0.05, 5.2,
                    mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b,
                    cross_point=cross_point,
                )
            if not open_r:
                _add_tapered_box_segment(
                    vis, sa, sb, hw_r_a, hw_r_a + wall_t, hw_r_b, hw_r_b + wall_t, -0.05, 5.2,
                    mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b,
                    cross_point=cross_point,
                )
            _add_tapered_box_segment(
                vis, sa, sb, -hw_l_a - wall_t, hw_r_a + wall_t, -hw_l_b - wall_t, hw_r_b + wall_t, 5.2, 5.8,
                mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b,
                cross_point=cross_point,
            )
            if idx % 2 == 0 and min(hw_l_a, hw_r_a, hw_l_b, hw_r_b) >= 3.0:
                lu_off = min(hw_l_a, hw_r_a) * 0.48
                for lu in (-lu_off, lu_off):
                    add_extruded_box_segment(
                        vis, sa, sb, lu - 0.35, lu + 0.35, 5.06, 5.20,
                        mat_top="c1_tunnel_light", mat_sides="c1_tunnel_light",
                        cap_start=False, cap_end=False, uv_v_a=vw_a, uv_v_b=vw_b, include_top=False,
                    )

        if seg_has_median:
            add_extruded_box_segment(
                vis, sa, sb, -0.36, 0.36, 0.0, 0.24,
                mat_top="c1_median_wall", mat_sides="c1_median_wall",
                cap_start=False, cap_end=False, uv_v_a=vw_a, uv_v_b=vw_b, include_bottom=False,
            )
            for v_lo, v_hi in ((0.44, 0.62), (0.68, 0.86)):
                add_extruded_box_segment(
                    vis, sa, sb, -0.35, -0.23, v_lo, v_hi,
                    mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                    cap_start=False, cap_end=False, uv_v_a=gr_a, uv_v_b=gr_b, include_right=False,
                )
                add_extruded_box_segment(
                    vis, sa, sb, 0.23, 0.35, v_lo, v_hi,
                    mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                    cap_start=False, cap_end=False, uv_v_a=gr_a, uv_v_b=gr_b, include_left=False,
                )

        if sa["structure"] in ("elevated", "bridge"):
            va_l = -(hw_l_a - 1.7) if hw_l_a > 2.2 else -(hw_l_a * 0.5)
            va_r = (hw_r_a - 1.7) if hw_r_a > 2.2 else (hw_r_a * 0.5)
            vb_l = -(hw_l_b - 1.7) if hw_l_b > 2.2 else -(hw_l_b * 0.5)
            vb_r = (hw_r_b - 1.7) if hw_r_b > 2.2 else (hw_r_b * 0.5)
            if (va_r - va_l) > 0.2 and (vb_r - vb_l) > 0.2:
                _add_tapered_box_segment(
                    vis, sa, sb, va_l, va_r, vb_l, vb_r, -2.35, -deck_t,
                    mat_top="c1_viaduct_steel", mat_sides="c1_viaduct_steel",
                    cap_start=cap_s, cap_end=cap_e, uv_v_a=vw_a, uv_v_b=vw_b, include_top=False,
                    cross_point=cross_point,
                )
        elif sa["structure"] == "trench":
            if not open_l:
                _add_tapered_box_segment(
                    vis, sa, sb, -hw_l_a - wall_t - 1.1, -hw_l_a - wall_t, -hw_l_b - wall_t - 1.1, -hw_l_b - wall_t, -18.0, 5.2,
                    mat_top="c1_concrete_pier", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False, uv_v_a=vw_a, uv_v_b=vw_b, include_bottom=False,
                    cross_point=cross_point,
                )
            if not open_r:
                _add_tapered_box_segment(
                    vis, sa, sb, hw_r_a + wall_t, hw_r_a + wall_t + 1.1, hw_r_b + wall_t, hw_r_b + wall_t + 1.1, -18.0, 5.2,
                    mat_top="c1_concrete_pier", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False, uv_v_a=vw_a, uv_v_b=vw_b, include_bottom=False,
                    cross_point=cross_point,
                )

        # 構造変化時の外壁高さ分割判定 (次のセグメントが別の壁高さの場合は v=2.8 で分割して T-junction 回避)
        split_v: float | None = None
        if pos_i + 1 < len(valid_seg_indices):
            s_next = samples[valid_seg_indices[pos_i + 1]]
            wh_here = 5.2 if sa["structure"] in ("trench", "tunnel") else 2.8
            wh_next = 5.2 if s_next["structure"] in ("trench", "tunnel") else 2.8
            if wh_here > wh_next:
                split_v = wh_next
        if prev_state is not None:
            wh_prev = 5.2 if prev_state[0] in ("trench", "tunnel") else 2.8
            wh_here = 5.2 if sa["structure"] in ("trench", "tunnel") else 2.8
            if wh_here > wh_prev:
                split_v = wh_prev

        # Colmesh-1
        if has_joint:
            add_colmesh_profile_ex(
                col, sa, s_mid, half_w, wall_t, deck_t, 0.0, 1.0, vw_a, vw_m, cross_point,
                road_mat="c1_expansion_joint", has_median=seg_has_median, open_left=open_l, open_right=open_r, split_wall_v=split_v,
            )
            add_colmesh_profile_ex(
                col, s_mid, sb, half_w, wall_t, deck_t, vr_m, vr_b, vw_m, vw_b, cross_point,
                road_mat="c1_asphalt_road", has_median=seg_has_median, open_left=open_l, open_right=open_r, split_wall_v=split_v,
            )
        else:
            add_colmesh_profile_ex(
                col, sa, sb, half_w, wall_t, deck_t, vr_a, vr_b, vw_a, vw_b, cross_point,
                road_mat="c1_asphalt_road", has_median=seg_has_median, open_left=open_l, open_right=open_r, split_wall_v=split_v,
            )

        # 終端時処理
        if cap_s and sa.get("cap_start_wall"):
            _add_terminal_wall_block(vis, col, sa, half_w, wall_t, deck_t, is_start=True, add_extruded_box_segment=add_extruded_box_segment)

        if pos_i == len(valid_seg_indices) - 1:
            if not closed:
                _emit_colmesh_end_cap(col, sb, half_w, wall_t, deck_t, seg_has_median, open_l, open_r, 1.0, cross_point)
            if cap_e and seg_has_median and sb.get("cap_median_end"):
                _emit_cap_poly_2d(vis, sb, [(-0.36, 0.0), (0.36, 0.0), (0.36, 0.24), (-0.36, 0.24)], 1.0, "c1_median_wall", cross_point)
                for v_lo, v_hi in ((0.44, 0.62), (0.68, 0.86)):
                    _emit_cap_poly_2d(vis, sb, [(-0.35, v_lo), (-0.23, v_lo), (-0.23, v_hi), (-0.35, v_hi)], 1.0, "c1_guardrail_metal", cross_point)
                    _emit_cap_poly_2d(vis, sb, [(0.23, v_lo), (0.35, v_lo), (0.35, v_hi), (0.23, v_hi)], 1.0, "c1_guardrail_metal", cross_point)
            if not closed and idx + 2 < n_all:
                s_after = samples[idx + 1]
                if not open_l and bool(s_after.get("open_left", False)):
                    vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                    _emit_cap_poly_2d(vis, sb, [(-hw_l_b - wall_t, -0.05), (-hw_l_b, -0.05), (-hw_l_b, vh), (-hw_l_b - wall_t, vh)], 1.0, "c1_barrier_wall", cross_point)
                if not open_r and bool(s_after.get("open_right", False)):
                    vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                    _emit_cap_poly_2d(vis, sb, [(hw_r_b, -0.05), (hw_r_b + wall_t, -0.05), (hw_r_b + wall_t, vh), (hw_r_b, vh)], 1.0, "c1_barrier_wall", cross_point)
            if cap_e and sb.get("cap_end_wall"):
                _add_terminal_wall_block(vis, col, sb, half_w, wall_t, deck_t, is_start=False, add_extruded_box_segment=add_extruded_box_segment)

        prev_state = curr_state

    # LOD (visual_a100): 4ステップおきに間引いた可変幅軽量上面
    stride = max(2, min(4, len(valid_seg_indices)))
    lod_nodes = valid_seg_indices[::stride]
    if not lod_nodes or lod_nodes[-1] != valid_seg_indices[-1]:
        lod_nodes.append(valid_seg_indices[-1])
    for i in range(len(lod_nodes)):
        idx_a = lod_nodes[i]
        idx_b = lod_nodes[i + 1] if i + 1 < len(lod_nodes) else ((valid_seg_indices[-1] + 1) % n_all if closed else min(n_all - 1, valid_seg_indices[-1] + 1))
        if idx_a == idx_b:
            continue
        sa = samples[idx_a]
        sb = samples[idx_b]
        hw_l_a = float(sa.get("half_w_l", half_w))
        hw_r_a = float(sa.get("half_w_r", half_w))
        hw_l_b = float(sb.get("half_w_l", half_w))
        hw_r_b = float(sb.get("half_w_r", half_w))
        vr_a = sa["s_m"] / uv_pitch_road
        vr_b = (sb["s_m"] if sb["s_m"] > sa["s_m"] else sa["s_m"] + 30.0) / uv_pitch_road
        u_avg = _v_norm(_v_add(sa["U"], sb["U"]))
        lod.add_quad(
            "c1_asphalt_road",
            cross_point(sa, -hw_l_a, 0.0), cross_point(sa, hw_r_a, 0.0),
            cross_point(sb, hw_r_b, 0.0), cross_point(sb, -hw_l_b, 0.0),
            (0.0, vr_a), (1.0, vr_a), (1.0, vr_b), (0.0, vr_b),
            u_avg,
        )

    return vis, lod, col


def build_pa_garage_meshes(
    pa_def: dict[str, Any],
    samples: list[dict[str, Any]],
    center_idx: int,
    main_half_w: float,
    *,
    mesh_builder_cls: type,
    add_extruded_box_segment: Callable[..., Any],
    cross_point: Callable[[dict[str, Any], float, float], Vec3],
) -> tuple[Any, Any, Any, dict[str, Any]]:
    """
    曲線本線に沿った PA / 初台ICガレージ用の水密駐車広場メッシュ（Visual + LOD + Colmesh-1）を生成し、
    接続側の本線外壁を全長開口し、建物・ライト・ゲート・スポーン位置メタデータを返す。
    """
    side = int(pa_def["side"])
    pad_w = float(pa_def["pad_w"])
    pad_len = float(pa_def["pad_len"])
    n_all = len(samples)

    step_m = max(8.0, (samples[-1]["s_m"] - samples[0]["s_m"]) / max(1, n_all - 1)) if n_all > 1 else 15.0
    half_cnt = math.ceil((pad_len * 0.5) / step_m) + 1
    i_start = max(0, center_idx - half_cnt)
    i_end = min(n_all - 1, center_idx + half_cnt)
    if i_end <= i_start:
        i_end = min(n_all - 1, i_start + 1)

    open_key = "open_left" if side < 0 else "open_right"
    for j in range(i_start, i_end):
        samples[j][open_key] = True

    vis = mesh_builder_cls()
    lod = mesh_builder_cls()
    col = mesh_builder_cls(weld_vertices=True)

    aisle_w = min(10.0, pad_w * 0.45)
    curb_w = 2.0
    park_w = max(4.0, pad_w - aisle_w - curb_w)

    # 横断座標ヘルパ (side < 0 は -R 側、side > 0 は +R 側)
    def _u_pair(d_near: float, d_far: float) -> tuple[float, float]:
        if side < 0:
            return -(main_half_w + d_far), -(main_half_w + d_near)
        return (main_half_w + d_near), (main_half_w + d_far)

    aisle_u0, aisle_u1 = _u_pair(0.0, aisle_w)
    park_u0, park_u1 = _u_pair(aisle_w, aisle_w + park_w)
    curb_u0, curb_u1 = _u_pair(aisle_w + park_w, pad_w)
    col_u0, col_u1 = _u_pair(-0.14, pad_w)  # Colmesh-1 は本線 Colmesh 外縁 (main_half_w - 0.14) に隙間なく密着

    wall_t = 0.6
    out_wall_u0, out_wall_u1 = _u_pair(pad_w, pad_w + wall_t)

    pa_span_samples = samples[i_start : i_end + 1]
    s_origin = pa_span_samples[0]["s_m"]
    total_pa_len = max(1.0, pa_span_samples[-1]["s_m"] - s_origin)

    for k in range(len(pa_span_samples) - 1):
        sa = pa_span_samples[k]
        sb = pa_span_samples[k + 1]
        cap_s = (k == 0)
        cap_e = (k + 1 == len(pa_span_samples) - 1)
        va = (sa["s_m"] - s_origin) / 16.0
        vb = (sb["s_m"] - s_origin) / 16.0
        wa = (sa["s_m"] - s_origin) / 8.0
        wb = (sb["s_m"] - s_origin) / 8.0

        # Visual: 1) ドライブ通路 (c1_pa_asphalt), 2) 駐車枠帯 (c1_pa_parking), 3) 建物前歩道縁石 (c1_barrier_wall)
        add_extruded_box_segment(
            vis, sa, sb, aisle_u0, aisle_u1, -0.6, 0.0,
            mat_top="c1_pa_asphalt", mat_sides="c1_barrier_wall",
            cap_start=cap_s, cap_end=cap_e, uv_v_a=va, uv_v_b=vb, uv_u_range=(0.0, 1.0),
        )
        add_extruded_box_segment(
            vis, sa, sb, park_u0, park_u1, -0.6, 0.0,
            mat_top="c1_pa_parking", mat_sides="c1_barrier_wall",
            cap_start=cap_s, cap_end=cap_e, uv_v_a=va, uv_v_b=vb, uv_u_range=(0.0, 1.0),
        )
        add_extruded_box_segment(
            vis, sa, sb, curb_u0, curb_u1, -0.6, 0.14,
            mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
            cap_start=cap_s, cap_end=cap_e, uv_v_a=wa, uv_v_b=wb, uv_u_range=(0.0, 1.0),
        )
        # Visual 外周壁
        add_extruded_box_segment(
            vis, sa, sb, out_wall_u0, out_wall_u1, -0.6, 1.5,
            mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
            cap_start=cap_s, cap_end=cap_e, uv_v_a=wa, uv_v_b=wb,
        )

        # Colmesh-1: 連続水密床板 (c1_pa_asphalt) + 連続外周壁 (c1_col_wall)、セクター内部キャップ無し
        add_extruded_box_segment(
            col, sa, sb, col_u0, col_u1, -0.6, 0.0,
            mat_top="c1_pa_asphalt", mat_sides="c1_col_wall",
            cap_start=cap_s, cap_end=cap_e, uv_v_a=va, uv_v_b=vb, uv_u_range=(0.0, 1.0),
        )
        add_extruded_box_segment(
            col, sa, sb, out_wall_u0, out_wall_u1, -0.6, 2.8,
            mat_top="c1_col_wall", mat_sides="c1_col_wall",
            cap_start=cap_s, cap_end=cap_e, uv_v_a=wa, uv_v_b=wb,
        )

        # LOD 簡易床板 (c1_pa_asphalt)
        u_avg = _v_norm(_v_add(sa["U"], sb["U"]))
        vis_in = -main_half_w if side > 0 else -(main_half_w + pad_w)
        vis_out = (main_half_w + pad_w) if side > 0 else -main_half_w
        if side > 0:
            vis_in = main_half_w
        lod.add_quad(
            "c1_pa_asphalt",
            cross_point(sa, vis_in, 0.0), cross_point(sa, vis_out, 0.0),
            cross_point(sb, vis_out, 0.0), cross_point(sb, vis_in, 0.0),
            (0.0, va), (1.0, va), (1.0, vb), (0.0, vb),
            u_avg,
        )

    # 前後エンド壁 (本線端の開口から 10.0m ドライブ通路分を除いた駐車帯前後に配置、床板との重複溶接を避けて 0.05m 内側に独立閉ボックス化)
    eu0, eu1 = _u_pair(aisle_w, pad_w)
    if eu1 - eu0 > 2.0:
        for end_samp, sign_t in ((pa_span_samples[0], 1.0), (pa_span_samples[-1], -1.0)):
            p_near = _v_add(end_samp["pos"], _v_scale(end_samp["T"], sign_t * 0.05))
            p_far = _v_add(end_samp["pos"], _v_scale(end_samp["T"], sign_t * 0.85))
            sa_e = {"pos": p_near if sign_t > 0 else p_far, "R": end_samp["R"], "T": end_samp["T"], "U": end_samp["U"]}
            sb_e = {"pos": p_far if sign_t > 0 else p_near, "R": end_samp["R"], "T": end_samp["T"], "U": end_samp["U"]}
            for mb in (vis, col):
                wmat = "c1_col_wall" if mb is col else "c1_barrier_wall"
                add_extruded_box_segment(
                    mb, sa_e, sb_e, eu0, eu1, 0.0, 2.8 if mb is col else 1.5,
                    mat_top=wmat, mat_sides=wmat, cap_start=True, cap_end=True, uv_v_a=0.0, uv_v_b=1.0,
                )

    sc = samples[center_idx]
    bldg_margin = 9.5 if pa_def["kind"] == "garage" else 7.5
    bldg_u = side * (main_half_w + pad_w - bldg_margin)
    spawn_u = side * (main_half_w + aisle_w + park_w * 0.45)
    gate_u = side * (main_half_w + aisle_w * 0.5)
    s_in = pa_span_samples[0]
    s_out = pa_span_samples[-1]

    meta = {
        "bldg_pos": cross_point(sc, bldg_u, 0.0),
        "spawn_pos": cross_point(sc, spawn_u, 0.6),
        "light_positions": [
            cross_point(pa_span_samples[min(1, len(pa_span_samples) - 1)], spawn_u, 6.0),
            cross_point(sc, spawn_u, 6.0),
            cross_point(pa_span_samples[max(0, len(pa_span_samples) - 2)], spawn_u, 6.0),
        ],
        "gate_positions": [
            cross_point(s_in, gate_u, 0.0),
            cross_point(s_out, gate_u, 0.0),
        ],
        "frame": sc,
        "side": side,
        "pad_len_actual_m": total_pa_len,
    }
    return vis, lod, col, meta
