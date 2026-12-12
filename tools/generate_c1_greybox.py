#!/usr/bin/env python3
"""
BeamNG.drive 首都高C1マップMOD（日本語非公式コミュニティ版）
グレーボックス＆マップ骨格 自動生成スクリプト

標準ライブラリのみで動作し、data/c1_centerline.json から以下を決定論的に生成する:
1. 閉ループ Centripetal Catmull-Rom スプラインによる C1 一周サンプル点
2. セクター別 Collada (.dae) メッシュ（Visual + LOD + 連続ソリッド Colmesh-1）
3. クリーンルーム・プロシージャル PNG テクスチャ＆マッププレビュー画像
4. BeamNG レベル定義 (info.json, main.materials.json, 分割 items.level.json)
"""

from __future__ import annotations

import json
import math
import shutil
import struct
import sys
import uuid
import zlib
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET
from xml.dom import minidom

TOOLS_DIR = Path(__file__).resolve().parent
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import network_builder  # noqa: E402
import scenery_builder  # noqa: E402

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_PATH = ROOT_DIR / "data" / "c1_centerline.json"
NETWORK_PATH = ROOT_DIR / "data" / "shutoko_network.json"
LEVEL_DIR = ROOT_DIR / "levels" / "c1_loop_jp"
UUID_NAMESPACE = uuid.UUID("8f4e2a10-6c3b-4d91-9b2e-1a7c3f01c100")

# 安全検証しきい値
MIN_TOTAL_LENGTH_M = 13000.0
MAX_TOTAL_LENGTH_M = 16000.0
MIN_CURVATURE_RADIUS_M = 35.0
MAX_GRADE_RATIO = 0.08  # 8%


Vec3 = tuple[float, float, float]
Vec2 = tuple[float, float]


def deterministic_uuid(key: str) -> str:
    """キー文字列から決定論的な UUIDv5 を生成する。"""
    return str(uuid.uuid5(UUID_NAMESPACE, key))


def v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def v_len(a: Vec3) -> float:
    return math.sqrt(v_dot(a, a))


def v_norm(a: Vec3) -> Vec3:
    length = v_len(a)
    if length < 1e-12:
        return (0.0, 0.0, 1.0)
    return (a[0] / length, a[1] / length, a[2] / length)


def latlon_to_local_xy(lat: float, lon: float, origin_lat: float, origin_lon: float) -> tuple[float, float]:
    """WGS84 緯度経度を原点基準のローカル平面座標 (East=X, North=Y, 単位m) へ変換する。"""
    rad_lat = math.radians(origin_lat)
    m_per_deg_lat = 111132.92 - 559.82 * math.cos(2 * rad_lat) + 1.175 * math.cos(4 * rad_lat)
    m_per_deg_lon = 111412.84 * math.cos(rad_lat) - 93.5 * math.cos(3 * rad_lat)
    x = (lon - origin_lon) * m_per_deg_lon
    y = (lat - origin_lat) * m_per_deg_lat
    return x, y


def centripetal_catmull_rom(p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, t: float, alpha: float = 0.5) -> Vec3:
    """Centripetal Catmull-Rom スプライン補間 (オーバーシュート・自己交差を防ぐ alpha=0.5)。"""
    def tj(ti: float, pa: Vec3, pb: Vec3) -> float:
        d = v_len(v_sub(pb, pa))
        return ti + max(d, 1e-4) ** alpha

    t0 = 0.0
    t1 = tj(t0, p0, p1)
    t2 = tj(t1, p1, p2)
    t3 = tj(t2, p2, p3)

    u = t1 + (t2 - t1) * t
    a1 = v_add(v_scale(p0, (t1 - u) / (t1 - t0)), v_scale(p1, (u - t0) / (t1 - t0)))
    a2 = v_add(v_scale(p1, (t2 - u) / (t2 - t1)), v_scale(p2, (u - t1) / (t2 - t1)))
    a3 = v_add(v_scale(p2, (t3 - u) / (t3 - t2)), v_scale(p3, (u - t2) / (t3 - t2)))

    b1 = v_add(v_scale(a1, (t2 - u) / (t2 - t0)), v_scale(a2, (u - t0) / (t2 - t0)))
    b2 = v_add(v_scale(a2, (t3 - u) / (t3 - t1)), v_scale(a3, (u - t1) / (t3 - t1)))

    return v_add(v_scale(b1, (t2 - u) / (t2 - t1)), v_scale(b2, (u - t1) / (t2 - t1)))


def smoothstep(t: float) -> float:
    return t * t * (3.0 - 2.0 * t)


def build_resampled_loop(data: dict[str, Any]) -> tuple[list[dict[str, Any]], dict[str, int], dict[str, float]]:
    """制御点列から等間隔閉ループサンプル点列と制御点インデックス・統計情報を生成する。"""
    origin = data["origin"]
    cps = data["control_points"]
    spacing = float(data["road_profile"]["sample_spacing_m"])
    n_cp = len(cps)

    cp_pos: list[Vec3] = []
    for cp in cps:
        x, y = latlon_to_local_xy(cp["lat"], cp["lon"], origin["lat"], origin["lon"])
        z = float(cp["elev_m"]) + float(origin.get("elevation_offset_m", 0.0))
        cp_pos.append((x, y, z))

    # 高密度にサンプリング
    sub_steps = 40
    dense: list[dict[str, Any]] = []
    for i in range(n_cp):
        p0 = cp_pos[(i - 1) % n_cp]
        p1 = cp_pos[i]
        p2 = cp_pos[(i + 1) % n_cp]
        p3 = cp_pos[(i + 2) % n_cp]
        cp_a = cps[i]
        cp_b = cps[(i + 1) % n_cp]

        for s in range(sub_steps):
            t = s / sub_steps
            pos = centripetal_catmull_rom(p0, p1, p2, p3, t, alpha=0.5)
            bank = float(cp_a["bank_deg"]) * (1.0 - smoothstep(t)) + float(cp_b["bank_deg"]) * smoothstep(t)
            dense.append({
                "pos": pos,
                "bank_deg": bank,
                "sector_id": cp_a["sector_id"],
                "structure": cp_a["structure"],
                "cp_index": i if s == 0 else -1,
            })

    # 弧長計算
    cum_len = [0.0]
    for i in range(len(dense)):
        a = dense[i]["pos"]
        b = dense[(i + 1) % len(dense)]["pos"]
        cum_len.append(cum_len[-1] + v_len(v_sub(b, a)))
    total_len = cum_len[-1]

    # 等間隔リサンプリング
    n_samples = max(80, int(round(total_len / spacing)))
    actual_spacing = total_len / n_samples

    samples: list[dict[str, Any]] = []
    d_idx = 0
    for k in range(n_samples):
        target_s = k * actual_spacing
        while d_idx + 1 < len(dense) and cum_len[d_idx + 1] <= target_s:
            d_idx += 1
        s0 = cum_len[d_idx]
        s1 = cum_len[d_idx + 1]
        frac = (target_s - s0) / max(s1 - s0, 1e-9)
        da = dense[d_idx]
        db = dense[(d_idx + 1) % len(dense)]
        pos = v_add(v_scale(da["pos"], 1.0 - frac), v_scale(db["pos"], frac))
        bank = da["bank_deg"] * (1.0 - frac) + db["bank_deg"] * frac
        samples.append({
            "idx": k,
            "s_m": target_s,
            "pos": pos,
            "bank_deg": bank,
            "sector_id": da["sector_id"],
            "structure": da["structure"],
        })

    # 制御点名 -> 最寄りサンプルインデックス
    cp_to_sample: dict[str, int] = {}
    for i, cp in enumerate(cps):
        target_p = cp_pos[i]
        best_idx = min(range(n_samples), key=lambda idx: v_len(v_sub(samples[idx]["pos"], target_p)))
        cp_to_sample[cp["name"]] = best_idx

    # フレーム (T, R, U) と幾何統計
    min_radius = float("inf")
    max_grade = 0.0
    for k in range(n_samples):
        p_prev = samples[(k - 1) % n_samples]["pos"]
        p_curr = samples[k]["pos"]
        p_next = samples[(k + 1) % n_samples]["pos"]

        tangent = v_norm(v_sub(p_next, p_prev))
        horiz_t = v_norm((tangent[0], tangent[1], 0.0))
        r0 = v_norm(v_cross(horiz_t, (0.0, 0.0, 1.0)))
        bank_rad = math.radians(samples[k]["bank_deg"])
        right = v_norm(v_add(v_scale(r0, math.cos(bank_rad)), v_scale((0.0, 0.0, 1.0), math.sin(bank_rad))))
        up = v_norm(v_cross(right, tangent))

        samples[k]["T"] = tangent
        samples[k]["R"] = right
        samples[k]["U"] = up
        samples[k]["open_left"] = False
        samples[k]["open_right"] = False

        # 水平曲率半径の概算 (3点外接円) とカーブ方向 (left=1, right=-1)
        v1 = (p_curr[0] - p_prev[0], p_curr[1] - p_prev[1], 0.0)
        v2 = (p_next[0] - p_curr[0], p_next[1] - p_curr[1], 0.0)
        v3 = (p_next[0] - p_prev[0], p_next[1] - p_prev[1], 0.0)
        signed_area2 = v_cross(v1, v2)[2]
        area2 = abs(signed_area2)
        radius = float("inf")
        if area2 > 1e-6:
            radius = (v_len(v1) * v_len(v2) * v_len(v3)) / (2.0 * area2)
            if radius < min_radius:
                min_radius = radius
        samples[k]["curve_radius_m"] = radius
        samples[k]["curve_dir"] = 1 if signed_area2 > 0 else (-1 if signed_area2 < 0 else 0)

        # 勾配
        ds_horiz = math.hypot(p_next[0] - p_curr[0], p_next[1] - p_curr[1])
        if ds_horiz > 1e-3:
            grade = abs(p_next[2] - p_curr[2]) / ds_horiz
            if grade > max_grade:
                max_grade = grade

    stats = {
        "total_length_m": total_len,
        "sample_count": float(n_samples),
        "actual_spacing_m": actual_spacing,
        "min_curvature_radius_m": min_radius,
        "max_grade_ratio": max_grade,
    }
    return samples, cp_to_sample, stats


class MeshBuilder:
    """法線方向チェック付きの三角形メッシュビルダー。"""

    def __init__(self, weld_vertices: bool = False) -> None:
        self.positions: list[Vec3] = []
        self.normals: list[Vec3] = []
        self.uvs: list[Vec2] = []
        self._weld_vertices = weld_vertices
        self._pos_map: dict[tuple[int, int, int], int] = {}
        # material_name -> list of (v_idx, n_idx, uv_idx) triples
        self.tris_by_mat: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int], tuple[int, int, int]]]] = {}

    def _add_pos(self, p: Vec3) -> int:
        if self._weld_vertices:
            key = (round(p[0] * 10000), round(p[1] * 10000), round(p[2] * 10000))
            existing = self._pos_map.get(key)
            if existing is not None:
                return existing
            idx = len(self.positions)
            self._pos_map[key] = idx
            self.positions.append(p)
            return idx
        self.positions.append(p)
        return len(self.positions) - 1

    def _add_norm(self, n: Vec3) -> int:
        self.normals.append(n)
        return len(self.normals) - 1

    def _add_uv(self, uv: Vec2) -> int:
        self.uvs.append(uv)
        return len(self.uvs) - 1

    def add_quad(
        self,
        material: str,
        p00: Vec3,
        p10: Vec3,
        p11: Vec3,
        p01: Vec3,
        uv00: Vec2,
        uv10: Vec2,
        uv11: Vec2,
        uv01: Vec2,
        expected_normal: Vec3,
    ) -> None:
        """
        期待される法線方向 (expected_normal) と一致する CCW 巻き順でクワッドを追加する。
        退化三角形や法線反転が発生した場合は例外で停止する。
        """
        exp_n = v_norm(expected_normal)
        raw_n = v_cross(v_sub(p10, p00), v_sub(p11, p00))
        if v_len(raw_n) < 1e-9:
            raise ValueError(f"退化クワッドが検出されました (material={material})")

        if v_dot(raw_n, exp_n) < 0.0:
            # 巻き順を反転して外向き法線に揃える
            pts = [p00, p01, p11, p10]
            uvs = [uv00, uv01, uv11, uv10]
        else:
            pts = [p00, p10, p11, p01]
            uvs = [uv00, uv10, uv11, uv01]

        # 2三角形の法線と面積を再確認
        for tri in ((0, 1, 2), (0, 2, 3)):
            a, b, c = pts[tri[0]], pts[tri[1]], pts[tri[2]]
            cn = v_cross(v_sub(b, a), v_sub(c, a))
            area = 0.5 * v_len(cn)
            if area < 1e-6:
                raise ValueError(f"退化三角形 (area={area}) が検出されました (material={material})")
            if v_dot(cn, exp_n) <= 0.0:
                raise ValueError(f"法線反転が検出されました (material={material})")

        v_ids = [self._add_pos(p) for p in pts]
        uv_ids = [self._add_uv(u) for u in uvs]
        n_id = self._add_norm(exp_n)

        bucket = self.tris_by_mat.setdefault(material, [])
        bucket.append(((v_ids[0], n_id, uv_ids[0]), (v_ids[1], n_id, uv_ids[1]), (v_ids[2], n_id, uv_ids[2])))
        bucket.append(((v_ids[0], n_id, uv_ids[0]), (v_ids[2], n_id, uv_ids[2]), (v_ids[3], n_id, uv_ids[3])))

    def total_triangles(self) -> int:
        return sum(len(v) for v in self.tris_by_mat.values())


def cross_point(sample: dict[str, Any], u_m: float, v_m: float) -> Vec3:
    """サンプル点の断面ローカル (u=右m, v=上m) をワールド座標へ変換する。"""
    p = sample["pos"]
    r = sample["R"]
    u = sample["U"]
    return (
        p[0] + u_m * r[0] + v_m * u[0],
        p[1] + u_m * r[1] + v_m * u[1],
        p[2] + u_m * r[2] + v_m * u[2],
    )


def add_extruded_box_segment(
    mb: MeshBuilder,
    sa: dict[str, Any],
    sb: dict[str, Any],
    u_min: float,
    u_max: float,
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
) -> None:
    """sa->sb 間に四角形断面ボックス（上面・左右面・任意で下面と前後キャップ）を押し出して生成する。"""
    # 断面4隅: BL, BR, TR, TL
    a_bl = cross_point(sa, u_min, v_min)
    a_br = cross_point(sa, u_max, v_min)
    a_tr = cross_point(sa, u_max, v_max)
    a_tl = cross_point(sa, u_min, v_max)

    b_bl = cross_point(sb, u_min, v_min)
    b_br = cross_point(sb, u_max, v_min)
    b_tr = cross_point(sb, u_max, v_max)
    b_tl = cross_point(sb, u_min, v_max)

    r_avg = v_norm(v_add(sa["R"], sb["R"]))
    u_avg = v_norm(v_add(sa["U"], sb["U"]))

    # 上面 (+U)
    if include_top:
        mb.add_quad(
            mat_top,
            a_tl, a_tr, b_tr, b_tl,
            (uv_u_range[0], uv_v_a), (uv_u_range[1], uv_v_a),
            (uv_u_range[1], uv_v_b), (uv_u_range[0], uv_v_b),
            u_avg,
        )
    # 下面 (-U)
    if include_bottom:
        mb.add_quad(
            mat_sides,
            a_br, a_bl, b_bl, b_br,
            (0.0, uv_v_a), (1.0, uv_v_a), (1.0, uv_v_b), (0.0, uv_v_b),
            v_scale(u_avg, -1.0),
        )
    # 右側面 (+R)
    if include_right:
        mb.add_quad(
            mat_sides,
            a_br, b_br, b_tr, a_tr,
            (uv_v_a, 0.0), (uv_v_b, 0.0), (uv_v_b, 1.0), (uv_v_a, 1.0),
            r_avg,
        )
    # 左側面 (-R)
    if include_left:
        mb.add_quad(
            mat_sides,
            b_bl, a_bl, a_tl, b_tl,
            (uv_v_b, 0.0), (uv_v_a, 0.0), (uv_v_a, 1.0), (uv_v_b, 1.0),
            v_scale(r_avg, -1.0),
        )

    if cap_start:
        mb.add_quad(
            mat_sides,
            a_bl, a_br, a_tr, a_tl,
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
            v_scale(sa["T"], -1.0),
        )
    if cap_end:
        mb.add_quad(
            mat_sides,
            b_br, b_bl, b_tl, b_tr,
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
            sb["T"],
        )


def lerp_sample(sa: dict[str, Any], sb: dict[str, Any], frac: float, s_b_eff: float | None = None) -> dict[str, Any]:
    """2サンプル点間を補間した中間サンプルを生成する（エキスパンションジョイント分割用）。"""
    sa_s = float(sa["s_m"])
    sb_s = float(sb["s_m"]) if s_b_eff is None else s_b_eff
    pos = v_add(v_scale(sa["pos"], 1.0 - frac), v_scale(sb["pos"], frac))
    t_vec = v_norm(v_add(v_scale(sa["T"], 1.0 - frac), v_scale(sb["T"], frac)))
    r_vec = v_norm(v_add(v_scale(sa["R"], 1.0 - frac), v_scale(sb["R"], frac)))
    u_vec = v_norm(v_add(v_scale(sa["U"], 1.0 - frac), v_scale(sb["U"], frac)))
    return {
        "idx": sa["idx"],
        "s_m": sa_s + (sb_s - sa_s) * frac,
        "pos": pos,
        "bank_deg": float(sa["bank_deg"]) * (1.0 - frac) + float(sb["bank_deg"]) * frac,
        "sector_id": sa["sector_id"],
        "structure": sa["structure"],
        "T": t_vec,
        "R": r_vec,
        "U": u_vec,
    }


def add_colmesh_profile_segment(
    mb: MeshBuilder,
    sa: dict[str, Any],
    sb: dict[str, Any],
    half_w: float,
    wall_t: float,
    deck_t: float,
    uv_vr_a: float,
    uv_vr_b: float,
    uv_vw_a: float,
    uv_vw_b: float,
    road_mat: str = "c1_asphalt_road",
) -> None:
    """
    水密・T-junctionゼロの12辺マニフォールド断面として Colmesh-1 を生成する。
    セクター境界の内部エンドキャップは一切出力せず、タイヤ引っ掛かりや壁登りを防ぐ。
    """
    col_inner_u = half_w - 0.14  # 10.36m: 見た目Wビームガードレール前面と一致
    col_outer_u = half_w + wall_t  # 11.00m
    col_med_half = 0.36
    col_med_h = 1.45  # 防眩板(1.36m)を覆い中央乗り上げを防止
    tunnel_roof_top = 5.8

    struct_type = sa["structure"]
    col_wall_h = 5.2 if struct_type in ("trench", "tunnel") else 2.8

    r_avg = v_norm(v_add(sa["R"], sb["R"]))
    u_avg = v_norm(v_add(sa["U"], sb["U"]))

    def add_strip(
        u0: float,
        v0: float,
        u1: float,
        v1: float,
        mat: str,
        exp_normal: Vec3,
        uv_u0: float,
        uv_u1: float,
        uv_v0: float,
        uv_v1: float,
    ) -> None:
        mb.add_quad(
            mat,
            cross_point(sa, u0, v0),
            cross_point(sa, u1, v1),
            cross_point(sb, u1, v1),
            cross_point(sb, u0, v0),
            (uv_u0, uv_v0),
            (uv_u1, uv_v0),
            (uv_u1, uv_v1),
            (uv_u0, uv_v1),
            exp_normal,
        )

    # 共通: 路面＋中央分離帯 (5辺, 10 tris/seg)
    add_strip(-col_inner_u, 0.0, -col_med_half, 0.0, road_mat, u_avg, 0.0, 0.5, uv_vr_a, uv_vr_b)
    add_strip(-col_med_half, 0.0, -col_med_half, col_med_h, "c1_col_wall", v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(-col_med_half, col_med_h, col_med_half, col_med_h, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(col_med_half, col_med_h, col_med_half, 0.0, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(col_med_half, 0.0, col_inner_u, 0.0, road_mat, u_avg, 0.5, 1.0, uv_vr_a, uv_vr_b)

    if struct_type != "tunnel":
        # elevated / trench 外壁＋床板下面 (7辺, 14 tris/seg)
        add_strip(col_inner_u, 0.0, col_inner_u, col_wall_h, "c1_col_wall", v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_inner_u, col_wall_h, col_outer_u, col_wall_h, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_outer_u, col_wall_h, col_outer_u, -deck_t, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_outer_u, -deck_t, -col_outer_u, -deck_t, "c1_col_wall", v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_outer_u, -deck_t, -col_outer_u, col_wall_h, "c1_col_wall", v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_outer_u, col_wall_h, -col_inner_u, col_wall_h, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_inner_u, col_wall_h, -col_inner_u, 0.0, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    else:
        # tunnel 内側天井＋外殻 (7辺, 14 tris/seg)
        add_strip(col_inner_u, 0.0, col_inner_u, 5.2, "c1_col_wall", v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_inner_u, 5.2, -col_inner_u, 5.2, "c1_col_wall", v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_inner_u, 5.2, -col_inner_u, 0.0, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_outer_u, tunnel_roof_top, col_outer_u, -deck_t, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(col_outer_u, -deck_t, -col_outer_u, -deck_t, "c1_col_wall", v_scale(u_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_outer_u, -deck_t, -col_outer_u, tunnel_roof_top, "c1_col_wall", v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
        add_strip(-col_outer_u, tunnel_roof_top, col_outer_u, tunnel_roof_top, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)


def build_sector_meshes(
    samples: list[dict[str, Any]],
    seg_indices: list[int],
    profile: dict[str, Any],
) -> tuple[MeshBuilder, MeshBuilder, MeshBuilder]:
    """
    1セクター分の 3 メッシュを生成する:
    - visual_a1000: 高精細見た目メッシュ
    - visual_a100:  遠景用軽量 LOD メッシュ (2ステップ間引き)
    - colmesh:      水密・非凹凸連続ソリッド Colmesh-1 (頂点溶接済み)
    """
    half_w = float(profile["total_width_m"]) * 0.5  # 10.5m
    wall_t = float(profile["outer_wall_thickness_m"])  # 0.5m
    wall_h = float(profile["outer_wall_height_m"])  # 1.3m
    deck_t = float(profile["deck_thickness_m"])  # 0.6m

    n_all = len(samples)
    vis = MeshBuilder()
    lod = MeshBuilder()
    col = MeshBuilder(weld_vertices=True)

    uv_pitch_road = 16.0  # 16m でテクスチャV=1ループ
    uv_pitch_wall = 8.0

    prev_state: tuple[str, bool, bool, bool] | None = None

    for pos_i, idx in enumerate(seg_indices):
        sa = samples[idx]
        sb = samples[(idx + 1) % n_all]
        s_a = sa["s_m"]
        s_b = sb["s_m"] if sb["s_m"] > s_a else sa["s_m"] + (samples[1]["s_m"] - samples[0]["s_m"])

        vr_a = s_a / uv_pitch_road
        vr_b = s_b / uv_pitch_road
        vw_a = s_a / uv_pitch_wall
        vw_b = s_b / uv_pitch_wall

        open_l = bool(sa.get("open_left", False))
        open_r = bool(sa.get("open_right", False))
        curr_state = (str(sa["structure"]), open_l, open_r, True)

        if prev_state is not None and prev_state != curr_state:
            network_builder._emit_colmesh_transition_caps(
                col, sa, half_w, wall_t, deck_t, prev_state, curr_state, cross_point
            )
            st_p, ol_p, or_p, _ = prev_state
            if ol_p != open_l:
                vh = 5.2 if (st_p == "tunnel" or sa["structure"] == "tunnel") else 1.48
                network_builder._emit_cap_poly_2d(
                    vis, sa,
                    [(-half_w - wall_t, -0.05), (-half_w, -0.05), (-half_w, vh), (-half_w - wall_t, vh)],
                    1.0 if (not ol_p and open_l) else -1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )
            if or_p != open_r:
                vh = 5.2 if (st_p == "tunnel" or sa["structure"] == "tunnel") else 1.48
                network_builder._emit_cap_poly_2d(
                    vis, sa,
                    [(half_w, -0.05), (half_w + wall_t, -0.05), (half_w + wall_t, vh), (half_w, vh)],
                    1.0 if (not or_p and open_r) else -1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )

        if pos_i == 0:
            s_prev = samples[(idx - 1) % n_all]
            if bool(s_prev.get("open_left", False)) and not open_l:
                vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                network_builder._emit_cap_poly_2d(
                    vis, sa,
                    [(-half_w - wall_t, -0.05), (-half_w, -0.05), (-half_w, vh), (-half_w - wall_t, vh)],
                    -1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )
            if bool(s_prev.get("open_right", False)) and not open_r:
                vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                network_builder._emit_cap_poly_2d(
                    vis, sa,
                    [(half_w, -0.05), (half_w + wall_t, -0.05), (half_w + wall_t, vh), (half_w, vh)],
                    -1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )
            network_builder._emit_colmesh_end_cap(
                col, sa, half_w, wall_t, deck_t, True, open_l, open_r, -1.0, cross_point
            )

        # 1) Visual: 路面＋高架床板 (高架橋脚50mピッチでエキスパンションジョイント帯 0.6m を挿入)
        has_joint = sa["structure"] == "elevated" and idx % 5 == 0
        if has_joint:
            s_mid = lerp_sample(sa, sb, 0.06, s_b)
            vr_m = vr_a + (vr_b - vr_a) * 0.06
            vw_m = vw_a + (vw_b - vw_a) * 0.06
            add_extruded_box_segment(
                vis, sa, s_mid,
                -half_w, half_w, -deck_t, 0.0,
                mat_top="c1_expansion_joint", mat_sides="c1_barrier_wall",
                cap_start=False, cap_end=False,
                uv_v_a=0.0, uv_v_b=1.0, uv_u_range=(0.0, 1.0),
            )
            add_extruded_box_segment(
                vis, s_mid, sb,
                -half_w, half_w, -deck_t, 0.0,
                mat_top="c1_asphalt_road", mat_sides="c1_barrier_wall",
                cap_start=False, cap_end=False,
                uv_v_a=vr_m, uv_v_b=vr_b, uv_u_range=(0.0, 1.0),
            )
        else:
            add_extruded_box_segment(
                vis, sa, sb,
                -half_w, half_w, -deck_t, 0.0,
                mat_top="c1_asphalt_road", mat_sides="c1_barrier_wall",
                cap_start=False, cap_end=False,
                uv_v_a=vr_a, uv_v_b=vr_b, uv_u_range=(0.0, 1.0),
            )
        # Visual: 外側壁（トンネル外はコンクリート地覆 0..0.50 + アルミ防音壁 0.50..1.48 + 金属笠木、開口側は省略）
        if sa["structure"] != "tunnel":
            if not open_l:
                add_extruded_box_segment(
                    vis, sa, sb,
                    -half_w - wall_t, -half_w, -0.05, 0.50,
                    mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_top=False,
                )
                add_extruded_box_segment(
                    vis, sa, sb,
                    -half_w - wall_t, -half_w, 0.50, 1.48,
                    mat_top="c1_guardrail_metal", mat_sides="c1_soundbarrier_panel",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_bottom=False,
                )
            if not open_r:
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w, half_w + wall_t, -0.05, 0.50,
                    mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_top=False,
                )
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w, half_w + wall_t, 0.50, 1.48,
                    mat_top="c1_guardrail_metal", mat_sides="c1_soundbarrier_panel",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_bottom=False,
                )
        else:
            if not open_l:
                add_extruded_box_segment(
                    vis, sa, sb,
                    -half_w - wall_t, -half_w, -0.05, wall_h,
                    mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                )
            if not open_r:
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w, half_w + wall_t, -0.05, wall_h,
                    mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                )

        # Visual: 中央分離帯（脱「石の塊」：低い縁石 0..0.24m + 2段金属ガードレール）
        add_extruded_box_segment(
            vis, sa, sb,
            -0.36, 0.36, 0.0, 0.24,
            mat_top="c1_median_wall", mat_sides="c1_median_wall",
            cap_start=False, cap_end=False,
            uv_v_a=vw_a, uv_v_b=vw_b,
            include_bottom=False,
        )
        gr_a = s_a / 4.0
        gr_b = s_b / 4.0
        # 外側壁Wビームガードレール（車道側立体張出し、開口側は省略）
        if not open_l:
            add_extruded_box_segment(
                vis, sa, sb,
                -half_w, -half_w + 0.14, 0.46, 0.88,
                mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                cap_start=False, cap_end=False,
                uv_v_a=gr_a, uv_v_b=gr_b,
                include_left=False,
            )
        if not open_r:
            add_extruded_box_segment(
                vis, sa, sb,
                half_w - 0.14, half_w, 0.46, 0.88,
                mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                cap_start=False, cap_end=False,
                uv_v_a=gr_a, uv_v_b=gr_b,
                include_right=False,
            )
        # 中央分離帯 2段金属ガードレール（下段 0.44..0.62, 上段 0.68..0.86、抜けのあるリアル構造）
        for v_lo, v_hi in ((0.44, 0.62), (0.68, 0.86)):
            add_extruded_box_segment(
                vis, sa, sb,
                -0.35, -0.23, v_lo, v_hi,
                mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                cap_start=False, cap_end=False,
                uv_v_a=gr_a, uv_v_b=gr_b,
                include_right=False,
            )
            add_extruded_box_segment(
                vis, sa, sb,
                0.23, 0.35, v_lo, v_hi,
                mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
                cap_start=False, cap_end=False,
                uv_v_a=gr_a, uv_v_b=gr_b,
                include_left=False,
            )

        # Visual: 急カーブ視線誘導シェブロン板 (半径 < 220m の外周防音壁上部、車道側へはみ出さない、開口側は省略)
        if sa.get("curve_radius_m", 9999.0) < 220.0 and sa.get("curve_dir", 0) != 0 and sa["structure"] != "tunnel":
            chev_a = s_a / 6.0
            chev_b = s_b / 6.0
            if sa["curve_dir"] > 0 and not open_r:
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w, half_w + 0.12, 1.48, 2.08,
                    mat_top="c1_chevron_sign", mat_sides="c1_chevron_sign",
                    cap_start=False, cap_end=False,
                    uv_v_a=chev_a, uv_v_b=chev_b,
                    include_bottom=False,
                )
            elif sa["curve_dir"] < 0 and not open_l:
                add_extruded_box_segment(
                    vis, sa, sb,
                    -half_w - 0.12, -half_w, 1.48, 2.08,
                    mat_top="c1_chevron_sign", mat_sides="c1_chevron_sign",
                    cap_start=False, cap_end=False,
                    uv_v_a=chev_a, uv_v_b=chev_b,
                    include_bottom=False,
                )

        # Visual: 高架鋼箱桁 (elevated 区間、21m道路対応)
        if sa["structure"] == "elevated":
            add_extruded_box_segment(
                vis, sa, sb,
                -8.8, 8.8, -2.35, -deck_t,
                mat_top="c1_viaduct_steel", mat_sides="c1_viaduct_steel",
                cap_start=False, cap_end=False,
                uv_v_a=vw_a, uv_v_b=vw_b,
                include_top=False,
            )

        # Visual: 掘割擁壁 (trench 区間、-5.5m 都市地面以下に確実に接地、開口側は省略)
        elif sa["structure"] == "trench":
            if not open_l:
                add_extruded_box_segment(
                    vis, sa, sb,
                    -half_w - wall_t - 1.1, -half_w - wall_t, -18.0, 5.2,
                    mat_top="c1_concrete_pier", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_bottom=False,
                )
            if not open_r:
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w + wall_t, half_w + wall_t + 1.1, -18.0, 5.2,
                    mat_top="c1_concrete_pier", mat_sides="c1_barrier_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_bottom=False,
                )

        # Visual: トンネル区間の屋根・側壁上部・ナトリウム照明帯
        elif sa["structure"] == "tunnel":
            if not open_l:
                add_extruded_box_segment(
                    vis, sa, sb,
                    -half_w - wall_t, -half_w, wall_h, 5.2,
                    mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_bottom=False,
                )
            if not open_r:
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w, half_w + wall_t, wall_h, 5.2,
                    mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                    cap_start=False, cap_end=False,
                    uv_v_a=vw_a, uv_v_b=vw_b,
                    include_bottom=False,
                )
            add_extruded_box_segment(
                vis, sa, sb,
                -half_w - wall_t, half_w + wall_t, 5.2, 5.8,
                mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                cap_start=False, cap_end=False,
                uv_v_a=vw_a, uv_v_b=vw_b,
            )
            # 天井左右車線上の連続照明帯 (20m中10mおきに点灯)
            if idx % 2 == 0:
                for lu in (-5.0, 5.0):
                    add_extruded_box_segment(
                        vis, sa, sb,
                        lu - 0.35, lu + 0.35, 5.06, 5.20,
                        mat_top="c1_tunnel_light", mat_sides="c1_tunnel_light",
                        cap_start=False, cap_end=False,
                        uv_v_a=vw_a, uv_v_b=vw_b,
                        include_top=False,
                    )

        # 2) Colmesh-1: 水密12辺マニフォールド・低摩擦壁・壁開口対応（ジョイント部は物理マテリアル切替）
        split_v: float | None = None
        if pos_i + 1 < len(seg_indices):
            s_next = samples[seg_indices[pos_i + 1]]
            wh_here = 5.2 if sa["structure"] in ("trench", "tunnel") else 2.8
            wh_next = 5.2 if s_next["structure"] in ("trench", "tunnel") else 2.8
            if wh_here > wh_next:
                split_v = wh_next
        if prev_state is not None:
            wh_prev = 5.2 if prev_state[0] in ("trench", "tunnel") else 2.8
            wh_here = 5.2 if sa["structure"] in ("trench", "tunnel") else 2.8
            if wh_here > wh_prev:
                split_v = wh_prev

        if has_joint and not open_l and not open_r:
            s_j1 = lerp_sample(sa, sb, 0.02, s_b)
            s_j2 = lerp_sample(sa, sb, 0.04, s_b)
            vw_j1 = vw_a + (vw_b - vw_a) * 0.02
            vw_j2 = vw_a + (vw_b - vw_a) * 0.04
            network_builder.add_colmesh_profile_ex(
                col, sa, s_j1,
                half_w, wall_t, deck_t,
                0.0, 0.30, vw_a, vw_j1, cross_point,
                road_mat="c1_expansion_joint", has_median=True, open_left=open_l, open_right=open_r,
                split_wall_v=split_v, road_v_a=0.0, road_v_b=-0.024,
            )
            network_builder.add_colmesh_profile_ex(
                col, s_j1, s_j2,
                half_w, wall_t, deck_t,
                0.30, 0.65, vw_j1, vw_j2, cross_point,
                road_mat="c1_expansion_joint", has_median=True, open_left=open_l, open_right=open_r,
                split_wall_v=split_v, road_v_a=-0.024, road_v_b=0.016,
            )
            network_builder.add_colmesh_profile_ex(
                col, s_j2, s_mid,
                half_w, wall_t, deck_t,
                0.65, 1.0, vw_j2, vw_m, cross_point,
                road_mat="c1_expansion_joint", has_median=True, open_left=open_l, open_right=open_r,
                split_wall_v=split_v, road_v_a=0.016, road_v_b=0.0,
            )
            network_builder.add_colmesh_profile_ex(
                col, s_mid, sb,
                half_w, wall_t, deck_t,
                vr_m, vr_b, vw_m, vw_b, cross_point,
                road_mat="c1_asphalt_road", has_median=True, open_left=open_l, open_right=open_r, split_wall_v=split_v,
            )
        else:
            network_builder.add_colmesh_profile_ex(
                col, sa, sb,
                half_w, wall_t, deck_t,
                vr_a, vr_b, vw_a, vw_b, cross_point,
                road_mat="c1_asphalt_road", has_median=True, open_left=open_l, open_right=open_r, split_wall_v=split_v,
            )

        if pos_i == len(seg_indices) - 1:
            sb_cap = sb if sb["structure"] == sa["structure"] else {**sb, "structure": sa["structure"]}
            network_builder._emit_colmesh_end_cap(
                col, sb_cap, half_w, wall_t, deck_t, True, open_l, open_r, 1.0, cross_point
            )
            if not open_l and bool(sb.get("open_left", False)):
                vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                network_builder._emit_cap_poly_2d(
                    vis, sb,
                    [(-half_w - wall_t, -0.05), (-half_w, -0.05), (-half_w, vh), (-half_w - wall_t, vh)],
                    1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )
            if not open_r and bool(sb.get("open_right", False)):
                vh = 5.2 if sa["structure"] == "tunnel" else 1.48
                network_builder._emit_cap_poly_2d(
                    vis, sb,
                    [(half_w, -0.05), (half_w + wall_t, -0.05), (half_w + wall_t, vh), (half_w, vh)],
                    1.0,
                    "c1_tunnel_wall" if vh > 2.0 else "c1_barrier_wall",
                    cross_point,
                )

        prev_state = curr_state

    # 3) LOD (visual_a100): 3ステップおきに間引いた軽量メッシュ
    stride = 3
    lod_nodes = seg_indices[::stride]
    if lod_nodes[-1] != seg_indices[-1]:
        lod_nodes.append(seg_indices[-1])
    for i in range(len(lod_nodes)):
        idx_a = lod_nodes[i]
        idx_b = lod_nodes[i + 1] if i + 1 < len(lod_nodes) else (seg_indices[-1] + 1) % n_all
        sa = samples[idx_a]
        sb = samples[idx_b]
        s_a = sa["s_m"]
        s_b = sb["s_m"] if sb["s_m"] > s_a else sa["s_m"] + 30.0
        vr_a = s_a / uv_pitch_road
        vr_b = s_b / uv_pitch_road
        # 簡易路面上面のみ＋簡易外壁（上面のみではなく薄いボックス、開口側は省略）
        r_avg = v_norm(v_add(sa["R"], sb["R"]))
        u_avg = v_norm(v_add(sa["U"], sb["U"]))
        step_cnt = (idx_b - idx_a) % n_all or 1
        lod_open_l = any(bool(samples[(idx_a + d) % n_all].get("open_left", False)) for d in range(step_cnt))
        lod_open_r = any(bool(samples[(idx_a + d) % n_all].get("open_right", False)) for d in range(step_cnt))
        lod.add_quad(
            "c1_asphalt_road",
            cross_point(sa, -half_w, 0.0),
            cross_point(sa, half_w, 0.0),
            cross_point(sb, half_w, 0.0),
            cross_point(sb, -half_w, 0.0),
            (0.0, vr_a), (1.0, vr_a), (1.0, vr_b), (0.0, vr_b),
            u_avg,
        )
        # 左壁内側
        if not lod_open_l:
            lod.add_quad(
                "c1_barrier_wall",
                cross_point(sa, -half_w, 0.0),
                cross_point(sb, -half_w, 0.0),
                cross_point(sb, -half_w, wall_h),
                cross_point(sa, -half_w, wall_h),
                (0.0, vr_a), (0.0, vr_b), (1.0, vr_b), (1.0, vr_a),
                r_avg,
            )
        # 右壁内側
        if not lod_open_r:
            lod.add_quad(
                "c1_barrier_wall",
                cross_point(sb, half_w, 0.0),
                cross_point(sa, half_w, 0.0),
                cross_point(sa, half_w, wall_h),
                cross_point(sb, half_w, wall_h),
                (0.0, vr_b), (0.0, vr_a), (1.0, vr_a), (1.0, vr_b),
                v_scale(r_avg, -1.0),
            )

    return vis, lod, col


def write_collada_dae(
    out_path: Path,
    sector_id: str,
    vis: MeshBuilder,
    lod: MeshBuilder,
    col: MeshBuilder,
) -> None:
    """BeamNG 準拠の階層 (base00 -> start01 + Colmesh-1) で Collada 1.4.1 XML を書き出す。"""
    NS = "http://www.collada.org/2005/11/COLLADASchema"
    ET.register_namespace("", NS)

    root = ET.Element(f"{{{NS}}}COLLADA", version="1.4.1")
    asset = ET.SubElement(root, f"{{{NS}}}asset")
    contrib = ET.SubElement(asset, f"{{{NS}}}contributor")
    ET.SubElement(contrib, f"{{{NS}}}author").text = "BeamNG JP Community C1 Generator"
    ET.SubElement(contrib, f"{{{NS}}}authoring_tool").text = "generate_c1_greybox.py"
    ET.SubElement(asset, f"{{{NS}}}created").text = "2026-01-01T00:00:00Z"
    ET.SubElement(asset, f"{{{NS}}}modified").text = "2026-01-01T00:00:00Z"
    ET.SubElement(asset, f"{{{NS}}}unit", name="meter", meter="1")
    ET.SubElement(asset, f"{{{NS}}}up_axis").text = "Z_UP"

    materials_list = sorted(
        set(vis.tris_by_mat.keys()) | set(lod.tris_by_mat.keys()) | set(col.tris_by_mat.keys())
    )

    lib_effects = ET.SubElement(root, f"{{{NS}}}library_effects")
    lib_mats = ET.SubElement(root, f"{{{NS}}}library_materials")
    for mat_name in materials_list:
        eff = ET.SubElement(lib_effects, f"{{{NS}}}effect", id=f"{mat_name}-effect")
        prof = ET.SubElement(eff, f"{{{NS}}}profile_COMMON")
        tech = ET.SubElement(prof, f"{{{NS}}}technique", sid="common")
        lamb = ET.SubElement(tech, f"{{{NS}}}lambert")
        diff = ET.SubElement(lamb, f"{{{NS}}}diffuse")
        ET.SubElement(diff, f"{{{NS}}}color", sid="diffuse").text = "0.5 0.5 0.5 1"

        mat = ET.SubElement(lib_mats, f"{{{NS}}}material", id=f"{mat_name}-material", name=mat_name)
        ET.SubElement(mat, f"{{{NS}}}instance_effect", url=f"#{mat_name}-effect")

    lib_geoms = ET.SubElement(root, f"{{{NS}}}library_geometries")

    def add_geometry(geom_id: str, mb: MeshBuilder) -> list[str]:
        geom = ET.SubElement(lib_geoms, f"{{{NS}}}geometry", id=geom_id, name=geom_id)
        mesh = ET.SubElement(geom, f"{{{NS}}}mesh")

        # Positions
        pos_src = ET.SubElement(mesh, f"{{{NS}}}source", id=f"{geom_id}-positions")
        pos_arr = ET.SubElement(pos_src, f"{{{NS}}}float_array", id=f"{geom_id}-positions-array", count=str(len(mb.positions) * 3))
        pos_arr.text = " ".join(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}" for p in mb.positions)
        tc = ET.SubElement(pos_src, f"{{{NS}}}technique_common")
        acc = ET.SubElement(tc, f"{{{NS}}}accessor", source=f"#{geom_id}-positions-array", count=str(len(mb.positions)), stride="3")
        for axis in ("X", "Y", "Z"):
            ET.SubElement(acc, f"{{{NS}}}param", name=axis, type="float")

        # Normals
        n_src = ET.SubElement(mesh, f"{{{NS}}}source", id=f"{geom_id}-normals")
        n_arr = ET.SubElement(n_src, f"{{{NS}}}float_array", id=f"{geom_id}-normals-array", count=str(len(mb.normals) * 3))
        n_arr.text = " ".join(f"{n[0]:.5f} {n[1]:.5f} {n[2]:.5f}" for n in mb.normals)
        tc = ET.SubElement(n_src, f"{{{NS}}}technique_common")
        acc = ET.SubElement(tc, f"{{{NS}}}accessor", source=f"#{geom_id}-normals-array", count=str(len(mb.normals)), stride="3")
        for axis in ("X", "Y", "Z"):
            ET.SubElement(acc, f"{{{NS}}}param", name=axis, type="float")

        # UVs
        uv_src = ET.SubElement(mesh, f"{{{NS}}}source", id=f"{geom_id}-map-0")
        uv_arr = ET.SubElement(uv_src, f"{{{NS}}}float_array", id=f"{geom_id}-map-0-array", count=str(len(mb.uvs) * 2))
        uv_arr.text = " ".join(f"{uv[0]:.4f} {uv[1]:.4f}" for uv in mb.uvs)
        tc = ET.SubElement(uv_src, f"{{{NS}}}technique_common")
        acc = ET.SubElement(tc, f"{{{NS}}}accessor", source=f"#{geom_id}-map-0-array", count=str(len(mb.uvs)), stride="2")
        for axis in ("S", "T"):
            ET.SubElement(acc, f"{{{NS}}}param", name=axis, type="float")

        verts = ET.SubElement(mesh, f"{{{NS}}}vertices", id=f"{geom_id}-vertices")
        ET.SubElement(verts, f"{{{NS}}}input", semantic="POSITION", source=f"#{geom_id}-positions")

        used_mats: list[str] = []
        for mat_name, tris in mb.tris_by_mat.items():
            if not tris:
                continue
            used_mats.append(mat_name)
            t_el = ET.SubElement(mesh, f"{{{NS}}}triangles", material=mat_name, count=str(len(tris)))
            ET.SubElement(t_el, f"{{{NS}}}input", semantic="VERTEX", source=f"#{geom_id}-vertices", offset="0")
            ET.SubElement(t_el, f"{{{NS}}}input", semantic="NORMAL", source=f"#{geom_id}-normals", offset="1")
            ET.SubElement(t_el, f"{{{NS}}}input", semantic="TEXCOORD", source=f"#{geom_id}-map-0", offset="2", set="0")
            indices: list[str] = []
            for tri in tris:
                for vi, ni, uvi in tri:
                    indices.append(f"{vi} {ni} {uvi}")
            ET.SubElement(t_el, f"{{{NS}}}p").text = " ".join(indices)

        return used_mats

    vis_mats = add_geometry(f"{sector_id}_visual_a1000-mesh", vis)
    lod_mats = add_geometry(f"{sector_id}_visual_a100-mesh", lod)
    col_mats = add_geometry(f"{sector_id}_colmesh-mesh", col)

    lib_scenes = ET.SubElement(root, f"{{{NS}}}library_visual_scenes")
    vscene = ET.SubElement(lib_scenes, f"{{{NS}}}visual_scene", id="Scene", name="Scene")

    def attach_geom_node(parent_el: ET.Element, node_name: str, geom_id: str, used_mats: list[str]) -> None:
        node = ET.SubElement(parent_el, f"{{{NS}}}node", id=node_name, name=node_name, type="NODE")
        ET.SubElement(node, f"{{{NS}}}matrix", sid="transform").text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"
        inst_geom = ET.SubElement(node, f"{{{NS}}}instance_geometry", url=f"#{geom_id}", name=node_name)
        bind_mat = ET.SubElement(inst_geom, f"{{{NS}}}bind_material")
        tc = ET.SubElement(bind_mat, f"{{{NS}}}technique_common")
        for m in used_mats:
            ET.SubElement(tc, f"{{{NS}}}instance_material", symbol=m, target=f"#{m}-material")

    base00 = ET.SubElement(vscene, f"{{{NS}}}node", id="base00", name="base00", type="NODE")
    ET.SubElement(base00, f"{{{NS}}}matrix", sid="transform").text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"

    start01 = ET.SubElement(base00, f"{{{NS}}}node", id="start01", name="start01", type="NODE")
    ET.SubElement(start01, f"{{{NS}}}matrix", sid="transform").text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"

    attach_geom_node(start01, f"{sector_id}_a1000", f"{sector_id}_visual_a1000-mesh", vis_mats)
    attach_geom_node(start01, f"{sector_id}_a100", f"{sector_id}_visual_a100-mesh", lod_mats)
    attach_geom_node(base00, "Colmesh-1", f"{sector_id}_colmesh-mesh", col_mats)

    scene_el = ET.SubElement(root, f"{{{NS}}}scene")
    ET.SubElement(scene_el, f"{{{NS}}}instance_visual_scene", url="#Scene")

    raw_bytes = ET.tostring(root, encoding="utf-8")
    pretty = minidom.parseString(raw_bytes).toprettyxml(indent="  ", encoding="utf-8")
    # 決定論的な LF 改行を保証
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(pretty.replace(b"\r\n", b"\n"))


def write_png_rgba(path: Path, width: int, height: int, pixels: bytearray) -> None:
    """標準ライブラリのみで決定論的 PNG (RGBA8) を出力する。"""
    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    raw_rows = bytearray()
    stride = width * 4
    for y in range(height):
        raw_rows.append(0)  # Filter type 0
        raw_rows.extend(pixels[y * stride : (y + 1) * stride])

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)
    idat = zlib.compress(bytes(raw_rows), level=6)
    png_bytes = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png_bytes)


def generate_textures(
    samples: list[dict[str, Any]],
    sectors_meta: list[dict[str, Any]],
    extra_routes: list[dict[str, Any]] | None = None,
    ramps: list[dict[str, Any]] | None = None,
    pa_metas: list[dict[str, Any]] | None = None,
) -> None:
    """クリーンルーム・高精細 PBR 道路テクスチャとプレビュー・ミニマップ画像を作成する。"""
    tex_dir = LEVEL_DIR / "art" / "textures"

    # 1) c1_asphalt_d.png (1024x1024): 21m幅リアル舗装（多重骨材・轍・ウェザリング・白線・伸縮継手）
    w, h = 1024, 1024
    buf = bytearray(w * h * 4)
    for y in range(h):
        v = y / h
        is_dash = 0.12 <= v <= 0.52
        is_joint = y < 10
        for x in range(w):
            u = x / w
            xm = (u - 0.5) * 21.0  # -10.5 .. +10.5
            axm = abs(xm)

            # 多重スケールアスファルト骨材
            n1 = ((x * 73856093) ^ (y * 19349663)) & 0xFF
            n2 = (((x >> 2) * 2654435761) ^ ((y >> 2) * 2246822519)) & 0xFF
            grain = (n1 % 15) - 7 + ((n2 % 9) - 4)
            r, g, b = 48 + grain, 50 + grain, 54 + grain

            # タイヤ轍（わずかに黒く滑らか）
            rut = (2.2 <= axm <= 3.7) or (6.4 <= axm <= 7.9)
            if rut:
                r -= 7
                g -= 7
                b -= 7
            # 路肩側の砂埃・ウェザリング
            elif axm > 9.35:
                r += 6
                g += 5
                b += 3

            # 伸縮継手ジョイント (16mに1本)
            if is_joint and axm < 9.6:
                tooth = ((x // 8) + (y // 4)) % 2 == 0
                r, g, b = (78, 82, 86) if tooth else (34, 36, 40)

            # 道路白線（わずかなかすれ表現付き）
            wear = (n1 % 100) < 92
            if wear:
                if 9.15 <= axm <= 9.37:  # 路肩外側白線
                    r, g, b = 228, 228, 224
                elif 0.62 <= axm <= 0.84:  # 中央分離帯際白線
                    r, g, b = 232, 222, 178
                elif 4.80 <= axm <= 5.02 and is_dash:  # 車線境界破線
                    r, g, b = 228, 228, 224

            idx = (y * w + x) * 4
            buf[idx : idx + 4] = bytes((max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b)), 255))
    write_png_rgba(tex_dir / "c1_asphalt_d.png", w, h, buf)

    # 1b) c1_asphalt_n.png & c1_asphalt_r.png (512x512): 舗装の微細凹凸と轍ツヤ
    aw, ah = 512, 512
    ahmap = bytearray(aw * ah)
    armap = bytearray(aw * ah)
    for y in range(ah):
        is_joint = y < 5
        for x in range(aw):
            xm = (x / aw - 0.5) * 21.0
            axm = abs(xm)
            n = ((x * 73856093) ^ (y * 19349663)) & 0xFF
            ahmap[y * aw + x] = 200 if is_joint else (105 + (n % 50))
            rut = (2.2 <= axm <= 3.7) or (6.4 <= axm <= 7.9)
            armap[y * aw + x] = 105 if is_joint else (168 if rut else 218)
    scenery_builder.height_to_normal_png(tex_dir / "c1_asphalt_n.png", aw, ah, ahmap, 1.6, write_png_rgba)
    scenery_builder.write_gray_png(tex_dir / "c1_asphalt_r.png", aw, ah, armap, write_png_rgba)

    # 2) c1_wall_d.png (512x512) & c1_wall_n.png (256x256): 打ち放しコンクリート型枠・Pコン・雨だれ
    w, h = 512, 512
    buf = bytearray(w * h * 4)
    for y in range(h):
        # 下部にわずかな路面跳ね返り汚れ
        dirt = max(0, int((y - 340) * 0.14))
        for x in range(w):
            n = ((x * 2654435761) ^ (y * 2246822519)) & 0xFF
            grain = (n % 11) - 5
            seam_x = (x % 128) < 2
            seam_y = (y % 128) < 2
            px_mod, py_mod = x % 128, y % 128
            pcon = ((px_mod - 24) ** 2 + (py_mod - 24) ** 2 < 10) or ((px_mod - 104) ** 2 + (py_mod - 104) ** 2 < 10)
            v = 148 + grain - dirt - (26 if (seam_x or seam_y) else 0) - (30 if pcon else 0)
            r, g, b = v, v - 1, v - 4
            if 220 <= y <= 236 and (x % 128) < 6:  # 控えめな高輝度反射テープ
                r, g, b = 235, 236, 238
            idx = (y * w + x) * 4
            buf[idx : idx + 4] = bytes((max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b)), 255))
    write_png_rgba(tex_dir / "c1_wall_d.png", w, h, buf)

    ww, wh = 256, 256
    whmap = bytearray(ww * wh)
    for y in range(wh):
        for x in range(ww):
            n = ((x * 2654435761) ^ (y * 2246822519)) & 0xFF
            seam = (x % 64 < 2) or (y % 64 < 2)
            whmap[y * ww + x] = 75 if seam else (120 + (n % 24))
    scenery_builder.height_to_normal_png(tex_dir / "c1_wall_n.png", ww, wh, whmap, 2.2, write_png_rgba)

    # 3) c1_tunnel_d.png (256x256): トンネル壁面タイル＆誘導帯
    w, h = 256, 256
    buf = bytearray(w * h * 4)
    for y in range(h):
        for x in range(w):
            n = ((x * 97531) ^ (y * 31337)) & 0xFF
            grain = (n % 9) - 4
            r, g, b = 175 + grain, 178 + grain, 172 + grain
            if y % 32 == 0 or x % 64 == 0:
                r -= 20
                g -= 20
                b -= 20
            if 180 <= y <= 194:
                r, g, b = 240, 170, 60
            idx = (y * w + x) * 4
            buf[idx : idx + 4] = bytes((max(0, min(255, r)), max(0, min(255, g)), max(0, min(255, b)), 255))
    write_png_rgba(tex_dir / "c1_tunnel_d.png", w, h, buf)

    # 4) c1_preview.png (1024x512): 全首都高ネットワーク プレビュー画像
    pw, ph = 1024, 512
    pbuf = bytearray(pw * ph * 4)
    for y in range(ph):
        for x in range(pw):
            idx = (y * pw + x) * 4
            grid = (x % 64 == 0) or (y % 64 == 0)
            base_r, base_g, base_b = (26, 34, 48) if grid else (14, 19, 28)
            pbuf[idx : idx + 4] = bytes((base_r, base_g, base_b, 255))

    all_preview_pts = [s["pos"] for s in samples]
    if extra_routes:
        for rt in extra_routes:
            all_preview_pts.extend(s["pos"] for s in rt["samples"])
    xs = [p[0] for p in all_preview_pts]
    ys = [p[1] for p in all_preview_pts]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    span = max(max_x - min_x, max_y - min_y, 1.0)
    scale = (ph * 0.84) / span
    cx = (min_x + max_x) * 0.5
    cy = (min_y + max_y) * 0.5

    def draw_disc(px: int, py: int, rad: int, col: tuple[int, int, int]) -> None:
        for dy in range(-rad, rad + 1):
            yy = py + dy
            if not (0 <= yy < ph):
                continue
            for dx in range(-rad, rad + 1):
                xx = px + dx
                if 0 <= xx < pw and dx * dx + dy * dy <= rad * rad:
                    i = (yy * pw + xx) * 4
                    pbuf[i : i + 4] = bytes((col[0], col[1], col[2], 255))

    if ramps:
        for rmp in ramps:
            for s in rmp["samples"]:
                sx = int(pw * 0.5 + (s["pos"][0] - cx) * scale)
                sy = int(ph * 0.5 - (s["pos"][1] - cy) * scale)
                draw_disc(sx, sy, 2, (200, 210, 225))
    if extra_routes:
        for rt in extra_routes:
            col = tuple(rt["color_rgb"])
            for s in rt["samples"]:
                sx = int(pw * 0.5 + (s["pos"][0] - cx) * scale)
                sy = int(ph * 0.5 - (s["pos"][1] - cy) * scale)
                draw_disc(sx, sy, 2, col)
    for s in samples:
        sx = int(pw * 0.5 + (s["pos"][0] - cx) * scale)
        sy = int(ph * 0.5 - (s["pos"][1] - cy) * scale)
        draw_disc(sx, sy, 3, (255, 95, 86))
    if pa_metas:
        for pm in pa_metas:
            sp = pm["spawn_pos"]
            sx = int(pw * 0.5 + (sp[0] - cx) * scale)
            sy = int(ph * 0.5 - (sp[1] - cy) * scale)
            draw_disc(sx, sy, 5, (255, 255, 255))
            draw_disc(sx, sy, 3, (255, 50, 50))

    write_png_rgba(LEVEL_DIR / "c1_preview.png", pw, ph, pbuf)

    # 5) minimap/c1_minimap.png (1024x1024): BeamNG ナビゲーションUI用ミニマップ (world [-22000..+22000])
    mw, mh = 1024, 1024
    mbuf = bytearray(mw * mh * 4)
    mm_half = 22000.0
    pal_cx, pal_cy = 253.0, 9452.0
    for y in range(mh):
        wy = mm_half - (y / mh) * (2.0 * mm_half)
        for x in range(mw):
            wx = -mm_half + (x / mw) * (2.0 * mm_half)
            idx = (y * mw + x) * 4
            coast_x = 1200.0 - 0.55 * wy if wy < 8000.0 else 1800.0 - 0.1 * (wy - 8000.0)
            in_bay = (wx > 2200.0 and wy < 8200.0) or (wx > coast_x and wy < 4000.0 and wx > -6800.0)
            if in_bay:
                mbuf[idx : idx + 4] = bytes((18, 36, 62, 255))
            elif (pal_cx - 680.0) <= wx <= (pal_cx + 560.0) and (pal_cy - 560.0) <= wy <= (pal_cy + 720.0):
                mbuf[idx : idx + 4] = bytes((22, 46, 30, 255))
            else:
                grid = (abs(wx % 2000.0) < 60.0) or (abs(wy % 2000.0) < 60.0)
                mbuf[idx : idx + 4] = bytes((28, 34, 46, 255) if grid else (18, 22, 32, 255))

    def draw_mm_disc(px: int, py: int, rad: int, col: tuple[int, int, int]) -> None:
        for dy in range(-rad, rad + 1):
            yy = py + dy
            if not (0 <= yy < mh):
                continue
            for dx in range(-rad, rad + 1):
                xx = px + dx
                if 0 <= xx < mw and dx * dx + dy * dy <= rad * rad:
                    i = (yy * mw + xx) * 4
                    mbuf[i : i + 4] = bytes((col[0], col[1], col[2], 255))

    if ramps:
        for rmp in ramps:
            for s in rmp["samples"]:
                mx = int((s["pos"][0] + mm_half) / (2.0 * mm_half) * mw)
                my = int((mm_half - s["pos"][1]) / (2.0 * mm_half) * mh)
                draw_mm_disc(mx, my, 2, (200, 210, 225))
    if extra_routes:
        for rt in extra_routes:
            col = tuple(rt["color_rgb"])
            for s in rt["samples"]:
                mx = int((s["pos"][0] + mm_half) / (2.0 * mm_half) * mw)
                my = int((mm_half - s["pos"][1]) / (2.0 * mm_half) * mh)
                draw_mm_disc(mx, my, 2, col)
    for s in samples:
        mx = int((s["pos"][0] + mm_half) / (2.0 * mm_half) * mw)
        my = int((mm_half - s["pos"][1]) / (2.0 * mm_half) * mh)
        draw_mm_disc(mx, my, 3, (255, 95, 86))
    if pa_metas:
        for pm in pa_metas:
            sp = pm["spawn_pos"]
            mx = int((sp[0] + mm_half) / (2.0 * mm_half) * mw)
            my = int((mm_half - sp[1]) / (2.0 * mm_half) * mh)
            draw_mm_disc(mx, my, 5, (255, 255, 255))
            draw_mm_disc(mx, my, 3, (255, 65, 65))

    write_png_rgba(LEVEL_DIR / "minimap" / "c1_minimap.png", mw, mh, mbuf)


def write_ndjson(path: Path, objects: list[dict[str, Any]]) -> None:
    """BeamNG の items.level.json 形式（1行1JSONオブジェクトのNDJSON）で保存する。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = [json.dumps(obj, ensure_ascii=False, separators=(",", ":")) for obj in objects]
    content = "\n".join(lines) + "\n"
    path.write_bytes(content.encode("utf-8"))


def write_json(path: Path, obj: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    text = json.dumps(obj, ensure_ascii=False, indent=2) + "\n"
    path.write_bytes(text.encode("utf-8"))


def generate_level_files(
    data: dict[str, Any],
    samples: list[dict[str, Any]],
    cp_to_sample: dict[str, int],
    stats: dict[str, float],
    sector_indices: dict[str, list[int]],
    *,
    extra_routes: list[dict[str, Any]] | None = None,
    ramps: list[dict[str, Any]] | None = None,
    pa_metas: list[dict[str, Any]] | None = None,
    roadwork_by_route: dict[str, list[tuple[int, str, int]]] | None = None,
    terminal_closures_by_route: dict[str, list[tuple[int, str]]] | None = None,
    bridge_pylon_placements: dict[tuple[str, int], str] | None = None,
    c1_sector_parts: dict[str, list[str]] | None = None,
    all_road_pts_2d: list[tuple[float, float]] | None = None,
    total_network_km: float = 14.30,
) -> None:
    """info.json, main.materials.json, 分割 items.level.json 群, map.json を生成する。"""
    sectors_meta = data["sectors"]

    def make_pbr_mat(
        mat_name: str,
        ground_type: str,
        base_color_factor: list[float],
        roughness: float,
        metallic: float = 0.0,
        base_map: str | None = None,
        normal_map: str | None = None,
        roughness_map: str | None = None,
        emissive_map: str | None = None,
        emissive_factor: list[float] | None = None,
    ) -> dict[str, Any]:
        stage0: dict[str, Any] = {
            "baseColorFactor": base_color_factor,
            "roughnessFactor": roughness,
            "metallicFactor": metallic,
        }
        if base_map:
            stage0["baseColorMap"] = base_map
        if normal_map:
            stage0["normalMap"] = normal_map
        if roughness_map:
            stage0["roughnessMap"] = roughness_map
        if emissive_map:
            stage0["emissiveMap"] = emissive_map
        if emissive_factor:
            stage0["emissiveFactor"] = emissive_factor
        return {
            "name": mat_name,
            "mapTo": mat_name,
            "class": "Material",
            "persistentId": deterministic_uuid(f"mat:{mat_name}"),
            "version": 1.5,
            "groundType": ground_type,
            "Stages": [stage0, {}, {}, {}],
        }

    # 1) main.materials.json (BeamNG PBR v1.5)
    materials_json = {
        "c1_asphalt_road": make_pbr_mat(
            "c1_asphalt_road", "ASPHALT", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_asphalt_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_asphalt_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_asphalt_r.png",
        ),
        "c1_ramp_asphalt": make_pbr_mat(
            "c1_ramp_asphalt", "ASPHALT", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_ramp_asphalt_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_r.png",
        ),
        "c1_asphalt_plain": make_pbr_mat(
            "c1_asphalt_plain", "ASPHALT", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_asphalt_plain_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_r.png",
        ),
        "c1_pa_asphalt": make_pbr_mat(
            "c1_pa_asphalt", "ASPHALT", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_pa_asphalt_r.png",
        ),
        "c1_pa_parking": make_pbr_mat(
            "c1_pa_parking", "ASPHALT", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_pa_parking_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_pa_parking_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_pa_parking_r.png",
        ),
        "c1_expansion_joint": make_pbr_mat(
            "c1_expansion_joint", "C1_EXPANSION_JOINT", [1, 1, 1, 1], 0.45, 0.65,
            base_map="/levels/c1_loop_jp/art/textures/c1_joint_d.png",
        ),
        "c1_barrier_wall": make_pbr_mat(
            "c1_barrier_wall", "CONCRETE", [0.90, 0.90, 0.89, 1], 0.88, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_wall_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_wall_n.png",
        ),
        "c1_median_wall": make_pbr_mat(
            "c1_median_wall", "CONCRETE", [0.80, 0.80, 0.78, 1], 0.88, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_wall_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_wall_n.png",
        ),
        "c1_col_wall": make_pbr_mat(
            "c1_col_wall", "C1_GUARDRAIL", [0.45, 0.46, 0.48, 1], 0.60, 0.25,
        ),
        "c1_tunnel_wall": make_pbr_mat(
            "c1_tunnel_wall", "CONCRETE", [0.95, 0.95, 0.95, 1], 0.72, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_tunnel_d.png",
        ),
        "c1_guardrail_metal": make_pbr_mat(
            "c1_guardrail_metal", "METAL", [0.96, 0.97, 0.98, 1], 1.0, 0.55,
            base_map="/levels/c1_loop_jp/art/textures/c1_guardrail_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_guardrail_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_guardrail_r.png",
        ),
        "c1_soundbarrier_panel": make_pbr_mat(
            "c1_soundbarrier_panel", "METAL", [0.94, 0.95, 0.96, 1], 0.65, 0.15,
            base_map="/levels/c1_loop_jp/art/textures/c1_soundbarrier_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_soundbarrier_n.png",
        ),
        "c1_antiglare_blade": make_pbr_mat(
            "c1_antiglare_blade", "METAL", [0.16, 0.28, 0.22, 1], 0.72, 0.0,
        ),
        "c1_delineator_orange": make_pbr_mat(
            "c1_delineator_orange", "METAL", [0.98, 0.48, 0.04, 1], 0.30, 0.1,
            emissive_factor=[0.45, 0.18, 0.01],
        ),
        "c1_sign_gantry": make_pbr_mat(
            "c1_sign_gantry", "METAL", [1, 1, 1, 1], 0.38, 0.05,
            base_map="/levels/c1_loop_jp/art/textures/c1_sign_gantry_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_sign_gantry_d.png",
            emissive_factor=[0.18, 0.22, 0.18],
        ),
        "c1_chevron_sign": make_pbr_mat(
            "c1_chevron_sign", "METAL", [1, 1, 1, 1], 0.40, 0.1,
            base_map="/levels/c1_loop_jp/art/textures/c1_chevron_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_chevron_d.png",
            emissive_factor=[0.22, 0.18, 0.03],
        ),
        "c1_roadwork_barricade": make_pbr_mat(
            "c1_roadwork_barricade", "METAL", [1, 1, 1, 1], 0.45, 0.2,
            base_map="/levels/c1_loop_jp/art/textures/c1_roadwork_barricade_d.png",
        ),
        "c1_roadwork_arrow": make_pbr_mat(
            "c1_roadwork_arrow", "METAL", [1, 1, 1, 1], 0.35, 0.1,
            base_map="/levels/c1_loop_jp/art/textures/c1_roadwork_arrow_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_roadwork_arrow_e.png",
            emissive_factor=[1.0, 0.85, 0.25],
        ),
        "c1_roadwork_sign": make_pbr_mat(
            "c1_roadwork_sign", "METAL", [1, 1, 1, 1], 0.40, 0.1,
            base_map="/levels/c1_loop_jp/art/textures/c1_roadwork_sign_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_roadwork_sign_d.png",
            emissive_factor=[0.22, 0.18, 0.12],
        ),
        "c1_viaduct_steel": make_pbr_mat(
            "c1_viaduct_steel", "METAL", [0.36, 0.42, 0.48, 1], 0.52, 0.45,
        ),
        "c1_concrete_pier": make_pbr_mat(
            "c1_concrete_pier", "CONCRETE", [0.68, 0.68, 0.66, 1], 0.88, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_wall_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_wall_n.png",
        ),
        "c1_tunnel_light": make_pbr_mat(
            "c1_tunnel_light", "CONCRETE", [1.0, 0.85, 0.55, 1], 0.30, 0.0,
            emissive_factor=[1.0, 0.72, 0.35],
        ),
        "c1_lamp_emissive": make_pbr_mat(
            "c1_lamp_emissive", "METAL", [1.0, 0.96, 0.88, 1], 0.25, 0.0,
            emissive_factor=[1.0, 0.92, 0.78],
        ),
        "c1_bldg_glass": make_pbr_mat(
            "c1_bldg_glass", "CONCRETE", [1, 1, 1, 1], 1.0, 0.25,
            base_map="/levels/c1_loop_jp/art/textures/c1_bldg_glass_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_bldg_glass_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_bldg_glass_r.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_bldg_window_e.png",
            emissive_factor=[0.42, 0.38, 0.28],
        ),
        "c1_bldg_concrete": make_pbr_mat(
            "c1_bldg_concrete", "CONCRETE", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_bldg_concrete_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_bldg_concrete_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_bldg_concrete_r.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_bldg_window_e.png",
            emissive_factor=[0.34, 0.30, 0.22],
        ),
        "c1_bldg_mid": make_pbr_mat(
            "c1_bldg_mid", "CONCRETE", [1, 1, 1, 1], 0.86, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_bldg_mid_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_bldg_window_e.png",
            emissive_factor=[0.28, 0.24, 0.18],
        ),
        "c1_bldg_base": make_pbr_mat(
            "c1_bldg_base", "CONCRETE", [0.22, 0.23, 0.25, 1], 0.78, 0.05,
        ),
        "c1_bldg_neon": make_pbr_mat(
            "c1_bldg_neon", "METAL", [1, 1, 1, 1], 0.35, 0.1,
            base_map="/levels/c1_loop_jp/art/textures/c1_bldg_neon_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_bldg_neon_e.png",
            emissive_factor=[0.55, 0.55, 0.55],
        ),
        "c1_bldg_roof": make_pbr_mat(
            "c1_bldg_roof", "CONCRETE", [0.30, 0.31, 0.33, 1], 0.90, 0.0,
        ),
        "c1_tower_red": make_pbr_mat(
            "c1_tower_red", "METAL", [0.86, 0.16, 0.12, 1], 0.45, 0.3,
            emissive_factor=[0.24, 0.05, 0.02],
        ),
        "c1_tower_white": make_pbr_mat(
            "c1_tower_white", "METAL", [0.94, 0.94, 0.94, 1], 0.45, 0.2,
            emissive_factor=[0.18, 0.15, 0.12],
        ),
        "c1_greenery": make_pbr_mat(
            "c1_greenery", "GRASS", [0.16, 0.30, 0.14, 1], 0.95, 0.0,
        ),
        "c1_tokyo_ground": make_pbr_mat(
            "c1_tokyo_ground", "ASPHALT", [1, 1, 1, 1], 0.92, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_tokyo_ground_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_tokyo_ground_e.png",
            emissive_factor=[0.55, 0.48, 0.36],
        ),
        "c1_orbis_warn": make_pbr_mat(
            "c1_orbis_warn", "METAL", [1, 1, 1, 1], 0.35, 0.1,
            base_map="/levels/c1_loop_jp/art/textures/c1_orbis_warn_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_orbis_warn_d.png",
            emissive_factor=[0.18, 0.18, 0.18],
        ),
        "c1_orbis_lens": make_pbr_mat(
            "c1_orbis_lens", "METAL", [1, 1, 1, 1], 0.18, 0.25,
            base_map="/levels/c1_loop_jp/art/textures/c1_orbis_lens_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_orbis_lens_d.png",
            emissive_factor=[0.28, 0.04, 0.04],
        ),
        "c1_warehouse": make_pbr_mat(
            "c1_warehouse", "METAL", [1, 1, 1, 1], 0.62, 0.35,
            base_map="/levels/c1_loop_jp/art/textures/c1_warehouse_d.png",
        ),
    }
    write_json(LEVEL_DIR / "main.materials.json", materials_json)

    # 1b) groundModels/c1_guardrail.json (壁登り防止用の低摩擦ガードレール物理モデル)
    ground_models_json = {
        "C1_GUARDRAIL": {
            "staticFrictionCoefficient": 0.25,
            "slidingFrictionCoefficient": 0.14,
            "hydrodynamicFriction": 0,
            "stribeckVelocity": 0.5,
            "strength": 1,
            "roughnessCoefficient": 0,
            "defaultDepth": 0,
            "collisiontype": "METAL",
            "skidMarks": False,
        }
    }
    write_json(LEVEL_DIR / "groundModels" / "c1_guardrail.json", ground_models_json)

    # 1c) groundModels/c1_expansion_joint.json (橋梁伸縮継手のFFB振動・走行感用物理モデル)
    expansion_joint_gm = {
        "C1_EXPANSION_JOINT": {
            "staticFrictionCoefficient": 0.80,
            "slidingFrictionCoefficient": 0.56,
            "hydrodynamicFriction": 0,
            "stribeckVelocity": 3.5,
            "strength": 1,
            "roughnessCoefficient": 0.48,
            "defaultDepth": 0,
            "collisiontype": "RUMBLE_STRIP",
            "skidMarks": False,
        }
    }
    write_json(LEVEL_DIR / "groundModels" / "c1_expansion_joint.json", expansion_joint_gm)

    # 2) SpawnSpheres & info.json (5大PA + 初台ICガレージ + C1既存6箇所)
    spawn_defs = data["spawn_points"]
    info_spawns: list[dict[str, Any]] = []
    spawn_objects: list[dict[str, Any]] = []

    if pa_metas:
        for pm in pa_metas:
            sc = pm["frame"]
            pos = pm["spawn_pos"]
            # spawn.lua の 180度Z反転を相殺して PA/ガレージ前方 (+T) を向く
            fwd = v_scale(sc["T"], -1.0)
            right = v_scale(sc["R"], -1.0)
            up = sc["U"]
            rot_mat = [
                round(right[0], 6), round(right[1], 6), round(right[2], 6),
                round(fwd[0], 6), round(fwd[1], 6), round(fwd[2], 6),
                round(up[0], 6), round(up[1], 6), round(up[2], 6),
            ]
            sp_name = pm["spawn_name"]
            spawn_objects.append({
                "name": sp_name,
                "class": "SpawnSphere",
                "persistentId": deterministic_uuid(f"spawn:{sp_name}"),
                "__parent": "PlayerDropPoints",
                "position": [round(pos[0], 4), round(pos[1], 4), round(pos[2], 4)],
                "rotationMatrix": rot_mat,
                "scale": [1, 1, 1],
                "dataBlock": "SpawnSphereMarker",
                "radius": 4.0,
                "sphereWeight": 1,
                "indoorWeight": 1,
                "outdoorWeight": 1,
            })
            info_spawns.append({
                "translationId": pm["display_name"],
                "objectname": sp_name,
                "preview": "c1_preview.png",
            })

    for sp in spawn_defs:
        s_idx = cp_to_sample[sp["control_point"]]
        samp = samples[s_idx]
        # 日本は左側通行: 外回りは左側車線 (-5.25m)、内回りは右側枠内 (+5.25m)
        lane_u = float(sp.get("lane_offset_m", -5.25 if sp["direction"] == "outer" else 5.25))
        pos = cross_point(samp, lane_u, 0.6)

        # spawn.lua が quat(spawnPoint:getRotation()) * quat(0,0,1,0) でZ軸180度反転させるため
        # SpawnSphere 自体は目標進行方向の逆向き (-T / +T) を設定しておく
        if sp["direction"] == "outer":
            fwd = v_scale(samp["T"], -1.0)
            right = v_scale(samp["R"], -1.0)
        else:
            fwd = samp["T"]
            right = samp["R"]
        up = samp["U"]

        rot_mat = [
            round(right[0], 6), round(right[1], 6), round(right[2], 6),
            round(fwd[0], 6), round(fwd[1], 6), round(fwd[2], 6),
            round(up[0], 6), round(up[1], 6), round(up[2], 6),
        ]

        spawn_objects.append({
            "name": sp["name"],
            "class": "SpawnSphere",
            "persistentId": deterministic_uuid(f"spawn:{sp['name']}"),
            "__parent": "PlayerDropPoints",
            "position": [round(pos[0], 4), round(pos[1], 4), round(pos[2], 4)],
            "rotationMatrix": rot_mat,
            "scale": [1, 1, 1],
            "dataBlock": "SpawnSphereMarker",
            "radius": 3.5,
            "sphereWeight": 1,
            "indoorWeight": 1,
            "outdoorWeight": 1,
        })
        info_spawns.append({
            "translationId": sp["translationId"],
            "objectname": sp["name"],
            "preview": "c1_preview.png",
        })

    default_spawn = (
        next((pm["spawn_name"] for pm in pa_metas if pm.get("is_default")), pa_metas[0]["spawn_name"])
        if pa_metas
        else next((sp["name"] for sp in spawn_defs if sp.get("is_default")), spawn_defs[0]["name"])
    )
    info_json = {
        "title": "Tokyo Shutoko Network (JP Community WIP)",
        "description": (
            f"BeamNG日本語非公式コミュニティによる首都高速ネットワークマップMOD (2026年時点構想・総延長 約{total_network_km:.1f}km)。"
            "C1・C2(大井〜葛西)・湾岸線・K1横羽/K3狩場・11号台場・K5大黒・4号新宿・1号羽田＆連絡道、5大PA＋初台ガレージ、夜景、エキスパンション、AI・BeamMP対応。"
        ),
        "authors": "Concept: taku / Lead: danbako / BeamNG JP Unofficial Community",
        "country": "Japan",
        "roads": "Highway",
        "biome": "Urban",
        "size": [44000, 44000],
        "previews": ["c1_preview.png"],
        "minimap": [
            {
                "file": "minimap/c1_minimap.png",
                "size": [44000, 44000],
                "offset": [-22000, 22000],
            }
        ],
        "defaultSpawnPointName": default_spawn,
        "spawnPoints": info_spawns,
        "roadRules": {
            "rightHandDrive": True,
            "turnOnRed": False,
        },
        "features": "Tokyo Shutoko Full Network (2026 Era), 5 PA + Hatsudai Garage, Anti-Snag Colmesh-1, Expansion Joints, AI Traffic (LHT), BeamMP Ready",
    }
    write_json(LEVEL_DIR / "info.json", info_json)

    # 3) 分割 MissionGroup シーンファイル群 (NDJSON)
    main_dir = LEVEL_DIR / "main"
    write_ndjson(
        main_dir / "items.level.json",
        [
            {
                "name": "MissionGroup",
                "class": "SimGroup",
                "persistentId": deterministic_uuid("group:MissionGroup"),
                "enabled": True,
            },
            {
                "name": "theLevelInfo",
                "class": "LevelInfo",
                "persistentId": deterministic_uuid("obj:theLevelInfo"),
                "__parent": "MissionGroup",
                "desc": "Tokyo Shutoko C1 Loop - BeamNG JP Community",
                "levelName": "c1_loop_jp",
                "nearClip": 0.1,
                "visibleDistance": 5500,
                "visibleDistanceTeleport": 5500,
                "decalBias": 0.0015,
                "fogColor": [0.55, 0.62, 0.72, 1],
                "fogDensity": 0.00022,
                "fogAtmosphereHeight": 400,
                "gravity": -9.81,
                "defaultAmbienceName": "AudioDefault",
                "globalEnviromentMap": "BNG_Sky_02_cubemap",
            },
        ],
    )

    mg_dir = main_dir / "MissionGroup"
    write_ndjson(
        mg_dir / "items.level.json",
        [
            {
                "name": "Environment",
                "class": "SimGroup",
                "persistentId": deterministic_uuid("group:Environment"),
                "__parent": "MissionGroup",
            },
            {
                "name": "PlayerDropPoints",
                "class": "SimGroup",
                "persistentId": deterministic_uuid("group:PlayerDropPoints"),
                "__parent": "MissionGroup",
            },
            {
                "name": "AIWaypoints",
                "class": "SimGroup",
                "persistentId": deterministic_uuid("group:AIWaypoints"),
                "__parent": "MissionGroup",
            },
            {
                "name": "Sectors",
                "class": "SimGroup",
                "persistentId": deterministic_uuid("group:Sectors"),
                "__parent": "MissionGroup",
            },
        ],
    )

    env_scenery = scenery_builder.build_environment_scenery_objects(
        float(data["origin"]["lat"]),
        float(data["origin"]["lon"]),
        latlon_to_local_xy,
        deterministic_uuid,
        avoid_pts_2d=all_road_pts_2d,
    )
    write_ndjson(
        mg_dir / "Environment" / "items.level.json",
        [
            {
                "name": "sky",
                "class": "ScatterSky",
                "persistentId": deterministic_uuid("env:sky"),
                "__parent": "Environment",
                "skyBrightness": 32,
                "sunSize": 1,
                "colorizeAmount": 0,
                "rayleighScattering": 0.0035,
                "mieScattering": 0.0025,
                "moonScale": 0.03,
                "shadowDistance": 600,
                "shadowSoftness": 0.25,
                "numSplits": 4,
                "logWeight": 0.92,
                "texSize": 1024,
            },
            {
                "name": "tod",
                "class": "TimeOfDay",
                "persistentId": deterministic_uuid("env:tod"),
                "__parent": "Environment",
                "time": 0.18,
                "dayLength": 1800,
                "play": False,
                "azimuthOverride": 0.0,
            },
            *env_scenery,
        ],
    )

    write_ndjson(mg_dir / "PlayerDropPoints" / "items.level.json", spawn_objects)

    pal_xy = latlon_to_local_xy(35.6852, 139.7528, float(data["origin"]["lat"]), float(data["origin"]["lon"]))
    rw_map = roadwork_by_route or {}
    tc_map = terminal_closures_by_route or {}
    pylon_map = bridge_pylon_placements or {}

    sectors_group_items: list[dict[str, Any]] = []
    total_scenery = {
        "streetlights": 0,
        "median_posts": 0,
        "gantries": 0,
        "piers": 0,
        "buildings": 0,
        "roadworks": 0,
        "lights": 0,
    }
    for sec in sectors_meta:
        sgroup = sec["scene_group"]
        sid = sec["id"]
        sectors_group_items.append({
            "name": sgroup,
            "class": "SimGroup",
            "persistentId": deterministic_uuid(f"group:{sgroup}"),
            "__parent": "Sectors",
        })
        scenery_objs, sec_counts = scenery_builder.build_sector_scenery_objects(
            sid, sgroup, samples, sector_indices[sid], cross_point, deterministic_uuid, cp_to_sample,
            half_w=float(data["road_profile"]["total_width_m"]) * 0.5,
            density_mode="urban",
            roadwork_specs=rw_map.get("c1"),
            avoid_pts_2d=all_road_pts_2d,
            palace_center_xy=pal_xy,
        )
        for k in total_scenery:
            total_scenery[k] += sec_counts[k]
        part_ids = (c1_sector_parts or {}).get(sid, [sid])
        road_ts_list = [
            {
                "name": f"{part_id}_road",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"ts:{part_id}_road"),
                "__parent": sgroup,
                "position": [0, 0, 0],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "scale": [1, 1, 1],
                "shapeName": f"/levels/c1_loop_jp/art/shapes/sectors/{part_id}.dae",
                "collisionType": "Collision Mesh",
                "decalType": "Collision Mesh",
                "useAnisotropic": True,
            }
            for part_id in part_ids
        ]
        write_ndjson(
            mg_dir / "Sectors" / sgroup / "items.level.json",
            [
                *road_ts_list,
                *scenery_objs,
            ],
        )

    # 拡張路線セクター群のシーン登録
    if extra_routes:
        for rt in extra_routes:
            rid = rt["id"]
            hw = rt["width_m"] * 0.5
            for chunk_idx, (sec_name, seg_idxs) in enumerate(rt["chunks"]):
                sgroup = f"Sector_{sec_name}"
                sectors_group_items.append({
                    "name": sgroup,
                    "class": "SimGroup",
                    "persistentId": deterministic_uuid(f"group:{sgroup}"),
                    "__parent": "Sectors",
                })
                scenery_seg_idxs = (
                    seg_idxs + [len(rt["samples"]) - 1]
                    if chunk_idx == len(rt["chunks"]) - 1
                    else seg_idxs
                )
                scenery_objs, sec_counts = scenery_builder.build_sector_scenery_objects(
                    sec_name, sgroup, rt["samples"], scenery_seg_idxs, cross_point, deterministic_uuid,
                    half_w=hw,
                    density_mode="highway",
                    roadwork_specs=rw_map.get(rid),
                    avoid_pts_2d=all_road_pts_2d,
                    palace_center_xy=pal_xy,
                    route_id=rid,
                    bridge_pylon_placements=pylon_map,
                    terminal_closures=tc_map.get(rid),
                )
                # roadwork_specs のインデックスが現在のチャンクに含まれるものだけに絞られる（for idx in seg_indices 内なので重複もしない）
                for k in total_scenery:
                    total_scenery[k] += sec_counts[k]
                write_ndjson(
                    mg_dir / "Sectors" / sgroup / "items.level.json",
                    [
                        {
                            "name": f"{sec_name}_road",
                            "class": "TSStatic",
                            "persistentId": deterministic_uuid(f"ts:{sec_name}_road"),
                            "__parent": sgroup,
                            "position": [0, 0, 0],
                            "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                            "scale": [1, 1, 1],
                            "shapeName": f"/levels/c1_loop_jp/art/shapes/sectors/{sec_name}.dae",
                            "collisionType": "Collision Mesh",
                            "decalType": "Collision Mesh",
                            "useAnisotropic": True,
                        },
                        *scenery_objs,
                    ],
                )

    # JCT接続ランプ群のシーン登録
    if ramps:
        jgroup = "Sector_JCT_Ramps"
        sectors_group_items.append({
            "name": jgroup,
            "class": "SimGroup",
            "persistentId": deterministic_uuid(f"group:{jgroup}"),
            "__parent": "Sectors",
        })
        ramp_objs: list[dict[str, Any]] = []
        for rmp in ramps:
            rid = rmp["id"]
            ramp_objs.append({
                "name": f"{rid}_road",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"ts:{rid}_road"),
                "__parent": jgroup,
                "position": [0, 0, 0],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "scale": [1, 1, 1],
                "shapeName": f"/levels/c1_loop_jp/art/shapes/sectors/{rid}.dae",
                "collisionType": "Collision Mesh",
                "decalType": "Collision Mesh",
                "useAnisotropic": True,
            })
        write_ndjson(mg_dir / "Sectors" / jgroup / "items.level.json", ramp_objs)

    # PA・初台ガレージ群のシーン登録
    if pa_metas:
        pgroup = "Sector_PA_Garages"
        sectors_group_items.append({
            "name": pgroup,
            "class": "SimGroup",
            "persistentId": deterministic_uuid(f"group:{pgroup}"),
            "__parent": "Sectors",
        })
        pa_objs: list[dict[str, Any]] = []
        for pm in pa_metas:
            pid = pm["id"]
            sc = pm["frame"]
            pa_objs.append({
                "name": f"{pid}_pad",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"ts:{pid}_pad"),
                "__parent": pgroup,
                "position": [0, 0, 0],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "scale": [1, 1, 1],
                "shapeName": f"/levels/c1_loop_jp/art/shapes/sectors/{pid}.dae",
                "collisionType": "Collision Mesh",
                "decalType": "Collision Mesh",
                "useAnisotropic": True,
            })
            # 建物プロップを配置（PA棟 または 初台ガレージ棟）
            bp = pm["bldg_pos"]
            sgn = float(pm["side"])
            # 建物の +Y 正面を本線側（内側）へ向ける
            r_b = v_scale(sc["T"], -sgn)
            t_b = v_scale(sc["R"], -sgn)
            u_b = sc["U"]
            b_rot = [
                round(r_b[0], 6), round(r_b[1], 6), round(r_b[2], 6),
                round(t_b[0], 6), round(t_b[1], 6), round(t_b[2], 6),
                round(u_b[0], 6), round(u_b[1], 6), round(u_b[2], 6),
            ]
            b_shape = "c1_garage_building.dae" if pm["kind"] == "garage" else "c1_pa_building.dae"
            pa_objs.append({
                "name": f"{pid}_bldg",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:pabldg:{pid}"),
                "__parent": pgroup,
                "position": [round(bp[0], 4), round(bp[1], 4), round(bp[2], 4)],
                "rotationMatrix": b_rot,
                "scale": [1, 1, 1],
                "shapeName": f"/levels/c1_loop_jp/art/shapes/props/{b_shape}",
                "collisionType": "None",
                "decalType": "None",
            })
            for li, lpos in enumerate(pm["light_positions"]):
                pa_objs.append({
                    "name": f"{pid}_light_{li}",
                    "class": "PointLight",
                    "persistentId": deterministic_uuid(f"light:pa:{pid}:{li}"),
                    "__parent": pgroup,
                    "position": [round(lpos[0], 4), round(lpos[1], 4), round(lpos[2], 4)],
                    "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                    "color": [1.0, 0.94, 0.84, 1.0],
                    "brightness": 1.65,
                    "radius": 45.0,
                    "castShadows": False,
                    "isEnabled": True,
                    "priority": 2,
                })
                total_scenery["lights"] += 1
            for gi, gpos in enumerate(pm.get("gate_positions", [])):
                pa_objs.append({
                    "name": f"{pid}_gate_light_{gi}",
                    "class": "PointLight",
                    "persistentId": deterministic_uuid(f"light:pagate:{pid}:{gi}"),
                    "__parent": pgroup,
                    "position": [round(gpos[0], 4), round(gpos[1], 4), round(gpos[2] + 4.5, 4)],
                    "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                    "color": [0.85, 0.96, 1.0, 1.0],
                    "brightness": 1.25,
                    "radius": 26.0,
                    "castShadows": False,
                    "isEnabled": True,
                    "priority": 2,
                })
                total_scenery["lights"] += 1
        write_ndjson(mg_dir / "Sectors" / pgroup / "items.level.json", pa_objs)

    # 首都高LHシステム オービス (15箇所: ガントリー + 250m手前予告看板 + 赤外線ストロボ + BeamNGTrigger)
    orbis_specs: list[tuple[str, str, int, str, float]] = [
        ("orbis_01_c1_ginza_out", "c1", 210, "LEFT", 16.667),
        ("orbis_02_c1_takebashi_out", "c1", 1180, "LEFT", 16.667),
        ("orbis_03_c1_shiba_in", "c1", 560, "RIGHT", 16.667),
        ("orbis_04_c1_edobashi_in", "c1", 1360, "RIGHT", 16.667),
        ("orbis_05_wangan_oi_w", "b_wangan", 620, "LEFT", 22.222),
        ("orbis_06_wangan_tunnel_w", "b_wangan", 1160, "LEFT", 22.222),
        ("orbis_07_wangan_tatsumi_e", "b_wangan", 200, "RIGHT", 22.222),
        ("orbis_08_wangan_daikoku_e", "b_wangan", 1950, "RIGHT", 22.222),
        ("orbis_09_haneda_south", "r1_haneda", 260, "LEFT", 16.667),
        ("orbis_10_haneda_north", "r1_haneda", 700, "RIGHT", 16.667),
        ("orbis_11_yokohane_south", "k1_k3_yokohane_kariba", 260, "LEFT", 16.667),
        ("orbis_12_yokohane_north", "k1_k3_yokohane_kariba", 840, "RIGHT", 16.667),
        ("orbis_13_c2_yamate_n", "c2_central", 1040, "LEFT", 16.667),
        ("orbis_14_c2_yamate_s", "c2_central", 1720, "RIGHT", 16.667),
        ("orbis_15_shinjuku_in", "r4_shinjuku", 190, "LEFT", 16.667),
    ]
    rt_orbis_map: dict[str, tuple[list[dict[str, Any]], float, bool]] = {
        "c1": (samples, float(data["road_profile"]["total_width_m"]) * 0.5, True),
    }
    if extra_routes:
        for rt in extra_routes:
            rt_orbis_map[rt["id"]] = (rt["samples"], float(rt["width_m"]) * 0.5, False)

    ogroup = "Sector_Orbis"
    sectors_group_items.append({
        "name": ogroup,
        "class": "SimGroup",
        "persistentId": deterministic_uuid(f"group:{ogroup}"),
        "__parent": "Sectors",
    })
    orbis_objs: list[dict[str, Any]] = []
    for oid, rid, base_idx, lane, lim_mps in orbis_specs:
        rs, hw, is_cl = rt_orbis_map[rid]
        n_rs = len(rs)
        gi = base_idx % n_rs if is_cl else max(30, min(n_rs - 30, base_idx))
        sg = rs[gi]
        dir_sgn = 1 if lane == "LEFT" else -1
        # c1_orbis_gantry は cx=-5.15 に外柱を持つため、LEFT(u<0) / RIGHT(u>0) 外縁 (-/+hw) に外柱が一致するよう配置する
        u_gantry = -dir_sgn * (hw - 5.15)
        u_trig = -dir_sgn * (hw * 0.50)
        gpos = cross_point(sg, u_gantry, 0.0)
        r_g = sg["R"] if lane == "LEFT" else v_scale(sg["R"], -1.0)
        t_g = sg["T"] if lane == "LEFT" else v_scale(sg["T"], -1.0)
        u_g = sg["U"]
        rot_g = [
            round(r_g[0], 6), round(r_g[1], 6), round(r_g[2], 6),
            round(t_g[0], 6), round(t_g[1], 6), round(t_g[2], 6),
            round(u_g[0], 6), round(u_g[1], 6), round(u_g[2], 6),
        ]
        orbis_objs.append({
            "name": f"{oid}_gantry",
            "class": "TSStatic",
            "persistentId": deterministic_uuid(f"prop:orbis_gantry:{oid}"),
            "__parent": ogroup,
            "position": [round(gpos[0], 4), round(gpos[1], 4), round(gpos[2], 4)],
            "rotationMatrix": rot_g,
            "scale": [1, 1, 1],
            "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_orbis_gantry.dae",
            "collisionType": "None",
            "decalType": "None",
        })

        # 250m 手前の上流路肩に予告看板を設置
        step_m = 10.0 if is_cl else 15.0
        w_shift = int(round(250.0 / step_m)) * dir_sgn
        wi = (gi - w_shift) % n_rs if is_cl else max(1, min(n_rs - 2, gi - w_shift))
        sw = rs[wi]
        wpos = cross_point(sw, -dir_sgn * (hw + 0.35), 0.25)
        r_w = sw["R"] if lane == "LEFT" else v_scale(sw["R"], -1.0)
        t_w = sw["T"] if lane == "LEFT" else v_scale(sw["T"], -1.0)
        u_w = sw["U"]
        orbis_objs.append({
            "name": f"{oid}_warn",
            "class": "TSStatic",
            "persistentId": deterministic_uuid(f"prop:orbis_warn:{oid}"),
            "__parent": ogroup,
            "position": [round(wpos[0], 4), round(wpos[1], 4), round(wpos[2], 4)],
            "rotationMatrix": [
                round(r_w[0], 6), round(r_w[1], 6), round(r_w[2], 6),
                round(t_w[0], 6), round(t_w[1], 6), round(t_w[2], 6),
                round(u_w[0], 6), round(u_w[1], 6), round(u_w[2], 6),
            ],
            "scale": [1, 1, 1],
            "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_orbis_warn_sign.dae",
            "collisionType": "None",
            "decalType": "None",
        })

        # 赤色赤外線ストロボフラッシュ PointLight (通常時消灯、超過時 speedTraps.lua が 0.1s 点灯)
        flash_name = f"{oid}_flash"
        fpos = cross_point(sg, u_gantry, 5.2)
        orbis_objs.append({
            "name": flash_name,
            "class": "PointLight",
            "persistentId": deterministic_uuid(f"light:orbis:{oid}"),
            "__parent": ogroup,
            "position": [round(fpos[0], 4), round(fpos[1], 4), round(fpos[2], 4)],
            "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
            "color": [1.0, 0.06, 0.02, 1.0],
            "brightness": 14.0,
            "radius": 65.0,
            "castShadows": False,
            "isEnabled": False,
            "priority": 1,
            "flareType": "BNG_Sunflare_3",
            "flareScale": 14.0,
        })

        # BeamNGTrigger (ローカル +Y = flow_T, ガントリー 12m 手前で速度判定)
        t_idx = (gi - dir_sgn) % n_rs if is_cl else max(1, min(n_rs - 2, gi - dir_sgn))
        st = rs[t_idx]
        tpos = cross_point(st, u_trig, 1.5)
        r_t = st["R"] if lane == "LEFT" else v_scale(st["R"], -1.0)
        t_t = st["T"] if lane == "LEFT" else v_scale(st["T"], -1.0)
        u_t = st["U"]
        orbis_objs.append({
            "name": f"{oid}_trigger",
            "class": "BeamNGTrigger",
            "persistentId": deterministic_uuid(f"trig:orbis:{oid}"),
            "__parent": ogroup,
            "position": [round(tpos[0], 4), round(tpos[1], 4), round(tpos[2], 4)],
            "rotationMatrix": [
                round(r_t[0], 6), round(r_t[1], 6), round(r_t[2], 6),
                round(t_t[0], 6), round(t_t[1], 6), round(t_t[2], 6),
                round(u_t[0], 6), round(u_t[1], 6), round(u_t[2], 6),
            ],
            "scale": [round(hw * 0.48, 2), 6.0, 4.5],
            "luaFunction": "onBeamNGTrigger",
            "speedTrapType": "speed",
            "speedLimit": lim_mps,
            "speedLimitTolerance": 8.333,
            "speedTrapLightName": flash_name,
        })
    write_ndjson(mg_dir / "Sectors" / ogroup / "items.level.json", orbis_objs)

    write_ndjson(mg_dir / "Sectors" / "items.level.json", sectors_group_items)
    print(
        f"[C1 Generator] 街並み・景観配置: 街灯={total_scenery['streetlights']}, "
        f"照明PointLight={total_scenery['lights']}, 工事通行止め={total_scenery['roadworks']}, "
        f"中央支柱防眩板={total_scenery['median_posts']}, 門型標識={total_scenery['gantries']}, "
        f"橋脚={total_scenery['piers']}, 沿道ビル={total_scenery['buildings']}, "
        f"環境オブジェクト={len(env_scenery)}"
    )

    # 4) AIトラフィック用 BeamNGWaypoint 群 & map.json (LHT 2+2車線独立ループ)
    wp_stride = 4  # 約40m間隔
    sector_wp_indices: dict[str, list[int]] = {sec["id"]: [] for sec in sectors_meta}
    for samp in samples:
        if samp["idx"] % wp_stride == 0:
            sector_wp_indices[samp["sector_id"]].append(samp["idx"])

    ai_waypoints: list[dict[str, Any]] = []
    outer_names_by_sec: list[list[str]] = []
    inner_names_by_sec: list[list[str]] = []

    for sec in sectors_meta:
        sid = sec["id"]
        idxs = sector_wp_indices[sid]
        assert idxs, f"AIWaypoints: セクター {sid} にノードがありません"

        sec_outer_names: list[str] = []
        for idx in idxs:
            samp = samples[idx]
            wp_name = f"wp_outer_{idx:04d}"
            pos = cross_point(samp, -4.90, 0.0)
            ai_waypoints.append({
                "name": wp_name,
                "class": "BeamNGWaypoint",
                "persistentId": deterministic_uuid(f"wp:{wp_name}"),
                "__parent": "AIWaypoints",
                "position": [round(pos[0], 4), round(pos[1], 4), round(pos[2], 4)],
                "scale": [4.1, 4.1, 4.1],
                "excludeFromMap": False,
            })
            sec_outer_names.append(wp_name)
        outer_names_by_sec.append(sec_outer_names)

        sec_inner_names: list[str] = []
        for idx in reversed(idxs):
            samp = samples[idx]
            wp_name = f"wp_inner_{idx:04d}"
            pos = cross_point(samp, 4.90, 0.0)
            ai_waypoints.append({
                "name": wp_name,
                "class": "BeamNGWaypoint",
                "persistentId": deterministic_uuid(f"wp:{wp_name}"),
                "__parent": "AIWaypoints",
                "position": [round(pos[0], 4), round(pos[1], 4), round(pos[2], 4)],
                "scale": [4.1, 4.1, 4.1],
                "excludeFromMap": False,
            })
            sec_inner_names.append(wp_name)
        inner_names_by_sec.append(sec_inner_names)

    # map.json: C1 閉ループセグメント (rules.rightHandDrive=true 下で lanesLeft=2, lanesRight=0)
    segments: dict[str, Any] = {}
    n_sec = len(sectors_meta)
    for i in range(n_sec):
        outer_nodes = outer_names_by_sec[i] + [outer_names_by_sec[(i + 1) % n_sec][0]]
        segments[f"c1_outer_s{i + 1:02d}"] = {
            "nodes": outer_nodes,
            "drivability": 1,
            "oneWay": True,
            "autoLanes": False,
            "lanesLeft": 2,
            "lanesRight": 0,
            "speedLimit": 22.22,
            "flipDirection": False,
            "autoJunction": False,
        }
        inner_nodes = inner_names_by_sec[i] + [inner_names_by_sec[(i - 1) % n_sec][0]]
        segments[f"c1_inner_s{i + 1:02d}"] = {
            "nodes": inner_nodes,
            "drivability": 1,
            "oneWay": True,
            "autoLanes": False,
            "lanesLeft": 2,
            "lanesRight": 0,
            "speedLimit": 22.22,
            "flipDirection": False,
            "autoJunction": False,
        }

    route_dir_wps: dict[str, tuple[list[tuple[str, list[float]]], list[tuple[str, list[float]]]]] = {}
    c1_outer_wps: list[tuple[str, list[float]]] = []
    c1_inner_wps: list[tuple[str, list[float]]] = []
    for w in ai_waypoints:
        wn = w["name"]
        if wn.startswith("wp_outer_"):
            c1_outer_wps.append((wn, w["position"]))
        elif wn.startswith("wp_inner_"):
            c1_inner_wps.append((wn, w["position"]))
    route_dir_wps["c1"] = (c1_outer_wps, c1_inner_wps)

    # 4b) 拡張路線・JCTランプの AI Waypoints & map.json セグメント追加
    if extra_routes:
        for rt in extra_routes:
            rid = rt["id"]
            rsamps = rt["samples"]
            lanes_n = int(rt.get("lanes_per_dir", 2))
            lane_u = float(rt["width_m"]) * 0.24
            wp_idxs = [i for i in range(0, len(rsamps), 3)]
            if wp_idxs[-1] != len(rsamps) - 1:
                wp_idxs.append(len(rsamps) - 1)
            fwd_names: list[str] = []
            rev_names: list[str] = []
            fwd_pts: list[tuple[str, list[float]]] = []
            rev_pts: list[tuple[str, list[float]]] = []
            for k in wp_idxs:
                sp = rsamps[k]
                fn = f"wp_{rid}_fwd_{k:04d}"
                fpos = cross_point(sp, -lane_u, 0.0)
                fpos_r = [round(fpos[0], 4), round(fpos[1], 4), round(fpos[2], 4)]
                ai_waypoints.append({
                    "name": fn, "class": "BeamNGWaypoint",
                    "persistentId": deterministic_uuid(f"wp:{fn}"), "__parent": "AIWaypoints",
                    "position": fpos_r,
                    "scale": [4.2, 4.2, 4.2], "excludeFromMap": False,
                })
                fwd_names.append(fn)
                fwd_pts.append((fn, fpos_r))
            for k in reversed(wp_idxs):
                sp = rsamps[k]
                rn = f"wp_{rid}_rev_{k:04d}"
                rpos = cross_point(sp, lane_u, 0.0)
                rpos_r = [round(rpos[0], 4), round(rpos[1], 4), round(rpos[2], 4)]
                ai_waypoints.append({
                    "name": rn, "class": "BeamNGWaypoint",
                    "persistentId": deterministic_uuid(f"wp:{rn}"), "__parent": "AIWaypoints",
                    "position": rpos_r,
                    "scale": [4.2, 4.2, 4.2], "excludeFromMap": False,
                })
                rev_names.append(rn)
                rev_pts.append((rn, rpos_r))
            route_dir_wps[rid] = (fwd_pts, rev_pts)
            segments[f"shutoko_{rid}_fwd"] = {
                "nodes": fwd_names, "drivability": 1, "oneWay": True, "autoLanes": False,
                "lanesLeft": lanes_n, "lanesRight": 0, "speedLimit": 22.22,
                "flipDirection": False, "autoJunction": False,
            }
            segments[f"shutoko_{rid}_rev"] = {
                "nodes": rev_names, "drivability": 1, "oneWay": True, "autoLanes": False,
                "lanesLeft": lanes_n, "lanesRight": 0, "speedLimit": 22.22,
                "flipDirection": False, "autoJunction": False,
            }

    if ramps:
        # ランプ両端を接続先路線・進行方向 (LEFT=fwd/outer, RIGHT=rev/inner) 専用チェーンへ厳密連結
        def nearest_wp_in(candidates: list[tuple[str, list[float]]], pt: tuple[float, float, float]) -> str:
            if not candidates:
                raise RuntimeError("AI車線候補リストが空のため、車線一致リンクを構築できません")
            best_n = candidates[0][0]
            best_d2 = float("inf")
            for wn, wp in candidates:
                dx = wp[0] - pt[0]
                dy = wp[1] - pt[1]
                dz = wp[2] - pt[2]
                d2 = dx * dx + dy * dy + dz * dz
                if d2 < best_d2:
                    best_d2 = d2
                    best_n = wn
            return best_n

        for rmp in ramps:
            rmp_id = rmp["id"]
            rsamps = rmp["samples"]

            if rmp.get("has_median"):
                # dual_axial (jct_daishi_yokohane): 中央分離帯を跨がず fwd(LEFT)/rev(RIGHT) 独立2車線で連結
                jdef = rmp.get("jct_def", {})
                route_a = jdef.get("route_a", "")
                route_b = jdef.get("route_b", "")
                chain_a1, chain_a2 = route_dir_wps.get(route_a, ([], []))
                chain_b1, chain_b2 = route_dir_wps.get(route_b, ([], []))
                lane_u = float(rmp.get("width_m", 21.0)) * 0.24
                r_idxs = [i for i in range(2, len(rsamps) - 1, 2)]
                if not r_idxs and len(rsamps) > 2:
                    r_idxs = [len(rsamps) // 2]
                fwd_r_names: list[str] = []
                rev_r_names: list[str] = []
                for k in r_idxs:
                    sp = rsamps[k]
                    fn = f"wp_{rmp_id}_fwd_{k:04d}"
                    fpos = cross_point(sp, -lane_u, 0.0)
                    ai_waypoints.append({
                        "name": fn, "class": "BeamNGWaypoint",
                        "persistentId": deterministic_uuid(f"wp:{fn}"), "__parent": "AIWaypoints",
                        "position": [round(fpos[0], 4), round(fpos[1], 4), round(fpos[2], 4)],
                        "scale": [4.2, 4.2, 4.2], "excludeFromMap": False,
                    })
                    fwd_r_names.append(fn)
                for k in reversed(r_idxs):
                    sp = rsamps[k]
                    rn = f"wp_{rmp_id}_rev_{k:04d}"
                    rpos = cross_point(sp, lane_u, 0.0)
                    ai_waypoints.append({
                        "name": rn, "class": "BeamNGWaypoint",
                        "persistentId": deterministic_uuid(f"wp:{rn}"), "__parent": "AIWaypoints",
                        "position": [round(rpos[0], 4), round(rpos[1], 4), round(rpos[2], 4)],
                        "scale": [4.2, 4.2, 4.2], "excludeFromMap": False,
                    })
                    rev_r_names.append(rn)
                p_start_fwd = cross_point(rsamps[0], -lane_u, 0.0)
                p_end_fwd = cross_point(rsamps[-1], -lane_u, 0.0)
                p_start_rev = cross_point(rsamps[0], lane_u, 0.0)
                p_end_rev = cross_point(rsamps[-1], lane_u, 0.0)
                n_a_fwd = nearest_wp_in(chain_a1, p_start_fwd)
                n_b_fwd = nearest_wp_in(chain_b1, p_end_fwd)
                n_b_rev = nearest_wp_in(chain_b2, p_end_rev)
                n_a_rev = nearest_wp_in(chain_a2, p_start_rev)
                segments[f"shutoko_ramp_{rmp_id}_fwd"] = {
                    "nodes": [n_a_fwd, *fwd_r_names, n_b_fwd],
                    "drivability": 1, "oneWay": True, "autoLanes": False,
                    "lanesLeft": 2, "lanesRight": 0, "speedLimit": 22.22,
                    "flipDirection": False, "autoJunction": False,
                }
                segments[f"shutoko_ramp_{rmp_id}_rev"] = {
                    "nodes": [n_b_rev, *rev_r_names, n_a_rev],
                    "drivability": 1, "oneWay": True, "autoLanes": False,
                    "lanesLeft": 2, "lanesRight": 0, "speedLimit": 22.22,
                    "flipDirection": False, "autoJunction": False,
                }
                continue

            # 片方向独立ランプ: src_route/src_lane → dst_route/dst_lane へ oneWay=True 単一接続
            src_route = str(rmp["src_route"])
            src_lane = str(rmp["src_lane"])
            dst_route = str(rmp["dst_route"])
            dst_lane = str(rmp["dst_lane"])
            src_chain = route_dir_wps[src_route][0 if src_lane == "LEFT" else 1]
            dst_chain = route_dir_wps[dst_route][0 if dst_lane == "LEFT" else 1]

            r_idxs = [i for i in range(0, len(rsamps), 2)]
            if r_idxs[-1] != len(rsamps) - 1:
                r_idxs.append(len(rsamps) - 1)
            r_names: list[str] = []
            for k in r_idxs:
                sp = rsamps[k]
                wn = f"wp_{rmp_id}_{k:04d}"
                wpos = cross_point(sp, 0.0, 0.0)
                ai_waypoints.append({
                    "name": wn, "class": "BeamNGWaypoint",
                    "persistentId": deterministic_uuid(f"wp:{wn}"), "__parent": "AIWaypoints",
                    "position": [round(wpos[0], 4), round(wpos[1], 4), round(wpos[2], 4)],
                    "scale": [4.2, 4.2, 4.2], "excludeFromMap": False,
                })
                r_names.append(wn)
            p_start = cross_point(rsamps[0], 0.0, 0.0)
            p_end = cross_point(rsamps[-1], 0.0, 0.0)
            n_src = nearest_wp_in(src_chain, p_start)
            n_dst = nearest_wp_in(dst_chain, p_end)
            segments[f"shutoko_ramp_{rmp_id}"] = {
                "nodes": [n_src, *r_names, n_dst],
                "drivability": 1, "oneWay": True, "autoLanes": False,
                "lanesLeft": 2, "lanesRight": 0, "speedLimit": 16.67,
                "flipDirection": False, "autoJunction": False,
            }

    write_ndjson(mg_dir / "AIWaypoints" / "items.level.json", ai_waypoints)
    write_json(LEVEL_DIR / "map.json", {"segments": segments})
    print(f"[C1 Generator] AIトラフィック生成: {len(ai_waypoints)} Waypoints, {len(segments)} map.json セグメント")


def main() -> int:
    data = json.loads(DATA_PATH.read_text(encoding="utf-8"))
    net_data = json.loads(NETWORK_PATH.read_text(encoding="utf-8"))

    # 原点一致保証（c1 と shutoko_network を共通原点に揃える）
    origin_lat = float(net_data["origin"]["lat"])
    origin_lon = float(net_data["origin"]["lon"])
    elev_offset = float(net_data["origin"].get("elevation_offset_m", 0.0))
    data["origin"] = net_data["origin"]

    samples, cp_to_sample, stats = build_resampled_loop(data)
    total_len = stats["total_length_m"]
    min_r = stats["min_curvature_radius_m"]
    max_g = stats["max_grade_ratio"]

    print(f"[Shutoko Generator] C1 総延長: {total_len:.1f} m ({total_len / 1000.0:.3f} km), 最小R={min_r:.1f}m, 最大勾配={max_g*100:.2f}%")
    assert MIN_TOTAL_LENGTH_M <= total_len <= MAX_TOTAL_LENGTH_M, f"C1総延長が範囲外です: {total_len:.1f}m"
    assert min_r >= MIN_CURVATURE_RADIUS_M, f"最小曲率半径が小さすぎます: {min_r:.2f}m"
    assert max_g <= MAX_GRADE_RATIO, f"最大勾配が急すぎます: {max_g * 100:.2f}%"

    # 拡張9路線のサンプル生成
    route_lookup: dict[str, dict[str, Any]] = {
        "c1": {
            "id": "c1",
            "samples": samples,
            "cp_map": cp_to_sample,
            "width_m": float(data["road_profile"]["total_width_m"]),
        }
    }
    extra_routes: list[dict[str, Any]] = []
    network_total_m = total_len

    for rt_def in net_data["routes"]:
        rid = rt_def["id"]
        rsamps, r_cp, r_stats = network_builder.build_open_route_samples(
            rt_def, origin_lat, origin_lon, elev_offset, latlon_to_local_xy, centripetal_catmull_rom
        )
        rlen = r_stats["total_length_m"]
        network_total_m += rlen
        print(
            f"  + 路線 {rid:24s}: {rlen/1000.0:5.2f} km ({len(rsamps):4d} pts), "
            f"minR={r_stats['min_curvature_radius_m']:6.1f}m, maxG={r_stats['max_grade_ratio']*100:4.2f}%"
        )
        # 約110セグメントごとにチャンク分割して3Dジョイント込みでも Colmesh-1 <= 8,000 tris を維持
        n_segs_total = len(rsamps) - 1
        chunk_size = 110
        chunks: list[tuple[str, list[int]]] = []
        chunk_num = 1
        for start_i in range(0, n_segs_total, chunk_size):
            end_i = min(n_segs_total, start_i + chunk_size)
            chunks.append((f"{rid}_s{chunk_num:02d}", list(range(start_i, end_i))))
            chunk_num += 1
        rt_entry = {
            "id": rid,
            "display_name": rt_def["display_name"],
            "width_m": float(rt_def["width_m"]),
            "lanes_per_dir": int(rt_def.get("lanes_per_dir", 2)),
            "color_rgb": rt_def.get("color_rgb", [180, 220, 255]),
            "samples": rsamps,
            "cp_map": r_cp,
            "chunks": chunks,
        }
        route_lookup[rid] = rt_entry
        extra_routes.append(rt_entry)

    # JCT 立体接続ランプ生成＋本線壁開口付与
    ramps: list[dict[str, Any]] = []
    connected_ends_by_route: dict[str, set[str]] = {}
    for jdef in net_data["jct_connections"]:
        ra = route_lookup[jdef["route_a"]]
        rb = route_lookup[jdef["route_b"]]
        ia = ra["cp_map"][jdef["cp_a"]]
        ib = rb["cp_map"][jdef["cp_b"]]
        closed_a = (jdef["route_a"] == "c1")
        closed_b = (jdef["route_b"] == "c1")

        for r_id, rt_obj, base_idx, off_m, is_closed in (
            (jdef["route_a"], ra, ia, float(jdef.get("offset_a_m", 0.0)), closed_a),
            (jdef["route_b"], rb, ib, float(jdef.get("offset_b_m", 0.0)), closed_b),
        ):
            if is_closed:
                continue
            rs = rt_obj["samples"]
            eff_idx = base_idx
            if abs(off_m) >= 1e-6 and len(rs) >= 2:
                step_m = max(1.0, (rs[-1]["s_m"] - rs[0]["s_m"]) / max(1, len(rs) - 1))
                eff_idx = min(max(0, base_idx + int(round(off_m / step_m))), len(rs) - 1)
            if eff_idx == 0:
                connected_ends_by_route.setdefault(r_id, set()).add("start")
            if eff_idx == len(rs) - 1:
                connected_ends_by_route.setdefault(r_id, set()).add("end")

        conns = network_builder.build_jct_connectors(
            jdef,
            ra["samples"], ia, ra["width_m"] * 0.5,
            rb["samples"], ib, rb["width_m"] * 0.5,
            cross_point, ramp_width_m=8.0,
            closed_a=closed_a,
            closed_b=closed_b,
        )
        for c in conns:
            st = c["stats"]
            network_total_m += st["total_length_m"]
            ramps.append(c)
            print(
                f"  * JCT {c['id']:26s} [{c['connector_type']:10s}] "
                f"{c['src_route']}.{c['src_lane']}->{c['dst_route']}.{c['dst_lane']}: "
                f"{st['total_length_m']:6.1f}m, minR={st['min_curvature_radius_m']:6.1f}m, maxG={st['max_grade_ratio']*100:4.2f}%"
            )

    # 未接続の開区間路線終端を水密終端壁＋全幅工事封鎖としてマーク
    terminal_closures_by_route: dict[str, list[tuple[int, str]]] = {}
    for rt in extra_routes:
        rid = rt["id"]
        rs = rt["samples"]
        conn_ends = connected_ends_by_route.get(rid, set())
        network_builder.mark_unconnected_endpoints(rs, conn_ends)
        t_closures: list[tuple[int, str]] = []
        if "start" not in conn_ends:
            t_closures.append((0, "start"))
        if "end" not in conn_ends:
            t_closures.append((len(rs) - 1, "end"))
        if t_closures:
            terminal_closures_by_route[rid] = t_closures

    # 長大橋 (鶴見つばさ橋・横浜ベイブリッジ・レインボーブリッジ) 主塔2本＋斜めケーブル仕様構築
    bridge_specs: list[dict[str, Any]] = []
    bridge_pylon_placements: dict[tuple[str, int], str] = {}
    bridge_defs = (
        ("tsurumi_tsubasa", "a_frame_center", "b_wangan", "b_tsurumi_tsubasa", 16, ("c1_pylon_tsubasa_1", "c1_pylon_tsubasa_2")),
        ("bay_bridge", "h_frame_double", "b_wangan", "b_bay_bridge", 14, ("c1_pylon_bay_1", "c1_pylon_bay_2")),
        ("rainbow", "h_frame_suspension", "r11_daiba", "r11_rainbow", 12, ("c1_pylon_rainbow_1", "c1_pylon_rainbow_2")),
    )
    for b_id, b_style, b_route_id, b_cp, delta_idx, (p1_name, p2_name) in bridge_defs:
        rt_b = route_lookup[b_route_id]
        b_samples = rt_b["samples"]
        cp_idx = rt_b["cp_map"][b_cp]
        idx1 = max(0, min(len(b_samples) - 1, cp_idx - delta_idx))
        idx2 = max(0, min(len(b_samples) - 1, cp_idx + delta_idx))
        assert idx1 < cp_idx < idx2, f"Bridge {b_id} pylon indices out of range: {idx1}, {cp_idx}, {idx2}"
        bridge_specs.append({
            "id": b_id,
            "style": b_style,
            "samples": b_samples,
            "half_w": rt_b["width_m"] * 0.5,
            "pylons": [
                {"prop_name": p1_name, "sample_idx": idx1},
                {"prop_name": p2_name, "sample_idx": idx2},
            ],
        })
        bridge_pylon_placements[(b_route_id, idx1)] = p1_name
        bridge_pylon_placements[(b_route_id, idx2)] = p2_name

    # 古い自動生成セクターDAE・JSONをクリーンアップ
    sectors_dae_dir = LEVEL_DIR / "art" / "shapes" / "sectors"
    if sectors_dae_dir.exists():
        shutil.rmtree(sectors_dae_dir)
    sectors_scene_dir = LEVEL_DIR / "main" / "MissionGroup" / "Sectors"
    if sectors_scene_dir.exists():
        shutil.rmtree(sectors_scene_dir)

    # PA・初台ガレージ生成＋本線壁開口
    pa_metas: list[dict[str, Any]] = []
    for pdef in net_data["pa_and_garages"]:
        rt = route_lookup[pdef["route"]]
        cidx = rt["cp_map"][pdef["cp"]]
        p_vis, p_lod, p_col, p_meta = network_builder.build_pa_garage_meshes(
            pdef, rt["samples"], cidx, rt["width_m"] * 0.5,
            mesh_builder_cls=MeshBuilder,
            add_extruded_box_segment=add_extruded_box_segment,
            cross_point=cross_point,
        )
        write_collada_dae(sectors_dae_dir / f"{pdef['id']}.dae", pdef["id"], p_vis, p_lod, p_col)
        p_meta.update({
            "id": pdef["id"],
            "spawn_name": pdef["spawn_name"],
            "display_name": pdef["display_name"],
            "kind": pdef["kind"],
            "is_default": bool(pdef.get("is_default", False)),
        })
        pa_metas.append(p_meta)
        print(f"  + PA/ガレージ {pdef['id']:18s}: vis={p_vis.total_triangles():4d}, col={p_col.total_triangles():4d}")

    # C1 8セクターのメッシュ出力（壁開口反映済み、Colmesh-1 <= 8,000 tris を維持）
    sector_indices: dict[str, list[int]] = {sec["id"]: [] for sec in data["sectors"]}
    for samp in samples:
        sector_indices[samp["sector_id"]].append(samp["idx"])

    c1_sector_parts: dict[str, list[str]] = {}
    print("[Shutoko Generator] セクター別メッシュ出力:")
    for sec in data["sectors"]:
        sid = sec["id"]
        idxs = sector_indices[sid]
        vis, lod, col = build_sector_meshes(samples, idxs, data["road_profile"])
        if col.total_triangles() <= 7800 or len(idxs) < 8:
            write_collada_dae(sectors_dae_dir / f"{sid}.dae", sid, vis, lod, col)
            c1_sector_parts[sid] = [sid]
            print(f"  - {sid:32s}: vis={vis.total_triangles():5d}, col={col.total_triangles():4d}")
        else:
            mid = len(idxs) // 2
            c1_sector_parts[sid] = []
            for part_id, part_idxs in ((sid, idxs[:mid]), (f"{sid}_p2", idxs[mid:])):
                p_vis, p_lod, p_col = build_sector_meshes(samples, part_idxs, data["road_profile"])
                write_collada_dae(sectors_dae_dir / f"{part_id}.dae", part_id, p_vis, p_lod, p_col)
                c1_sector_parts[sid].append(part_id)
                print(f"  - {part_id:32s}: vis={p_vis.total_triangles():5d}, col={p_col.total_triangles():4d}")

    # 拡張路線セクターのメッシュ出力
    for rt in extra_routes:
        for sec_name, seg_idxs in rt["chunks"]:
            vis, lod, col = network_builder.build_route_segment_meshes(
                rt["samples"], seg_idxs, rt["width_m"], has_median=True, closed=False,
                mesh_builder_cls=MeshBuilder,
                add_extruded_box_segment=add_extruded_box_segment,
                cross_point=cross_point,
                lerp_sample=lerp_sample,
            )
            write_collada_dae(sectors_dae_dir / f"{sec_name}.dae", sec_name, vis, lod, col)
            print(f"  - {sec_name:32s}: vis={vis.total_triangles():5d}, col={col.total_triangles():4d}")

    # JCT接続ランプのメッシュ出力
    for rmp in ramps:
        rid = rmp["id"]
        idxs = list(range(len(rmp["samples"]) - 1))
        vis, lod, col = network_builder.build_route_segment_meshes(
            rmp["samples"], idxs, rmp["width_m"], has_median=bool(rmp.get("has_median", False)), closed=False,
            mesh_builder_cls=MeshBuilder,
            add_extruded_box_segment=add_extruded_box_segment,
            cross_point=cross_point,
            lerp_sample=lerp_sample,
        )
        write_collada_dae(sectors_dae_dir / f"{rid}.dae", rid, vis, lod, col)

    # 工事通行止めマップ & 全道路2D回避点リスト
    roadwork_by_route: dict[str, list[tuple[int, str, int]]] = {}
    for rw in net_data.get("roadwork_closures", []):
        r_id = rw["route"]
        rt_obj = route_lookup[r_id]
        s_idx = rt_obj["cp_map"][rw["cp"]]
        roadwork_by_route.setdefault(r_id, []).append((s_idx, rw["cp"], int(rw["side"])))

    all_road_pts_2d: list[tuple[float, float]] = [(s["pos"][0], s["pos"][1]) for s in samples[::2]]
    for rt in extra_routes:
        all_road_pts_2d.extend((s["pos"][0], s["pos"][1]) for s in rt["samples"][::2])
    for rmp in ramps:
        all_road_pts_2d.extend((s["pos"][0], s["pos"][1]) for s in rmp["samples"])

    scenery_builder.generate_prop_meshes(LEVEL_DIR, MeshBuilder, bridge_specs=bridge_specs)
    generate_textures(samples, data["sectors"], extra_routes=extra_routes, ramps=ramps, pa_metas=pa_metas)
    scenery_builder.generate_scenery_textures(LEVEL_DIR, write_png_rgba)
    generate_level_files(
        data, samples, cp_to_sample, stats, sector_indices,
        extra_routes=extra_routes,
        ramps=ramps,
        pa_metas=pa_metas,
        roadwork_by_route=roadwork_by_route,
        terminal_closures_by_route=terminal_closures_by_route,
        bridge_pylon_placements=bridge_pylon_placements,
        c1_sector_parts=c1_sector_parts,
        all_road_pts_2d=all_road_pts_2d,
        total_network_km=network_total_m / 1000.0,
    )
    print(f"[Shutoko Generator] 首都高フルネットワーク生成完了！ 総延長 約{network_total_m/1000.0:.2f} km")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
