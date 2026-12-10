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

import scenery_builder  # noqa: E402

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_PATH = ROOT_DIR / "data" / "c1_centerline.json"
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
    add_strip(-col_inner_u, 0.0, -col_med_half, 0.0, "c1_asphalt_road", u_avg, 0.0, 0.5, uv_vr_a, uv_vr_b)
    add_strip(-col_med_half, 0.0, -col_med_half, col_med_h, "c1_col_wall", v_scale(r_avg, -1.0), 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(-col_med_half, col_med_h, col_med_half, col_med_h, "c1_col_wall", u_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(col_med_half, col_med_h, col_med_half, 0.0, "c1_col_wall", r_avg, 0.0, 1.0, uv_vw_a, uv_vw_b)
    add_strip(col_med_half, 0.0, col_inner_u, 0.0, "c1_asphalt_road", u_avg, 0.5, 1.0, uv_vr_a, uv_vr_b)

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

    for idx in seg_indices:
        sa = samples[idx]
        sb = samples[(idx + 1) % n_all]
        s_a = sa["s_m"]
        s_b = sb["s_m"] if sb["s_m"] > s_a else sa["s_m"] + (samples[1]["s_m"] - samples[0]["s_m"])

        vr_a = s_a / uv_pitch_road
        vr_b = s_b / uv_pitch_road
        vw_a = s_a / uv_pitch_wall
        vw_b = s_b / uv_pitch_wall

        # 1) Visual: 路面＋高架床板
        add_extruded_box_segment(
            vis, sa, sb,
            -half_w, half_w, -deck_t, 0.0,
            mat_top="c1_asphalt_road", mat_sides="c1_barrier_wall",
            cap_start=False, cap_end=False,
            uv_v_a=vr_a, uv_v_b=vr_b, uv_u_range=(0.0, 1.0),
        )
        # Visual: 外側壁（トンネル外はコンクリート地覆 0..0.50 + アルミ防音壁 0.50..1.48 + 金属笠木）
        if sa["structure"] != "tunnel":
            # 左側 地覆 + 防音パネル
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
            # 右側 地覆 + 防音パネル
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
            # トンネル内はコンクリート側壁 (0..1.3m)
            add_extruded_box_segment(
                vis, sa, sb,
                -half_w - wall_t, -half_w, -0.05, wall_h,
                mat_top="c1_barrier_wall", mat_sides="c1_barrier_wall",
                cap_start=False, cap_end=False,
                uv_v_a=vw_a, uv_v_b=vw_b,
            )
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
        # 外側壁Wビームガードレール（車道側立体張出し）
        add_extruded_box_segment(
            vis, sa, sb,
            -half_w, -half_w + 0.14, 0.46, 0.88,
            mat_top="c1_guardrail_metal", mat_sides="c1_guardrail_metal",
            cap_start=False, cap_end=False,
            uv_v_a=gr_a, uv_v_b=gr_b,
            include_left=False,
        )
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

        # Visual: 急カーブ視線誘導シェブロン板 (半径 < 220m の外周防音壁上部、車道側へはみ出さない)
        if sa.get("curve_radius_m", 9999.0) < 220.0 and sa.get("curve_dir", 0) != 0 and sa["structure"] != "tunnel":
            chev_a = s_a / 6.0
            chev_b = s_b / 6.0
            if sa["curve_dir"] > 0:
                add_extruded_box_segment(
                    vis, sa, sb,
                    half_w, half_w + 0.12, 1.48, 2.08,
                    mat_top="c1_chevron_sign", mat_sides="c1_chevron_sign",
                    cap_start=False, cap_end=False,
                    uv_v_a=chev_a, uv_v_b=chev_b,
                    include_bottom=False,
                )
            else:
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

        # Visual: 掘割擁壁 (trench 区間、-5.5m 都市地面以下に確実に接地)
        elif sa["structure"] == "trench":
            add_extruded_box_segment(
                vis, sa, sb,
                -half_w - wall_t - 1.1, -half_w - wall_t, -18.0, 5.2,
                mat_top="c1_concrete_pier", mat_sides="c1_barrier_wall",
                cap_start=False, cap_end=False,
                uv_v_a=vw_a, uv_v_b=vw_b,
                include_bottom=False,
            )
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
            add_extruded_box_segment(
                vis, sa, sb,
                -half_w - wall_t, -half_w, wall_h, 5.2,
                mat_top="c1_tunnel_wall", mat_sides="c1_tunnel_wall",
                cap_start=False, cap_end=False,
                uv_v_a=vw_a, uv_v_b=vw_b,
                include_bottom=False,
            )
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

        # 2) Colmesh-1: 水密12辺マニフォールド・低摩擦壁・内部キャップなし
        add_colmesh_profile_segment(
            col, sa, sb,
            half_w, wall_t, deck_t,
            vr_a, vr_b, vw_a, vw_b,
        )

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
        # 簡易路面上面のみ＋簡易外壁（上面のみではなく薄いボックス）
        r_avg = v_norm(v_add(sa["R"], sb["R"]))
        u_avg = v_norm(v_add(sa["U"], sb["U"]))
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


def generate_textures(samples: list[dict[str, Any]], sectors_meta: list[dict[str, Any]]) -> None:
    """クリーンルーム・高精細 PBR 道路テクスチャとプレビュー画像を作成する。"""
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

    # 4) c1_preview.png (1024x512): C1マッププレビュー画像
    pw, ph = 1024, 512
    pbuf = bytearray(pw * ph * 4)
    for y in range(ph):
        for x in range(pw):
            idx = (y * pw + x) * 4
            # 夜間背景グラデーション + グリッド
            grid = (x % 64 == 0) or (y % 64 == 0)
            base_r, base_g, base_b = (26, 34, 48) if grid else (14, 19, 28)
            pbuf[idx : idx + 4] = bytes((base_r, base_g, base_b, 255))

    xs = [s["pos"][0] for s in samples]
    ys = [s["pos"][1] for s in samples]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    span = max(max_x - min_x, max_y - min_y, 1.0)
    scale = (ph * 0.78) / span
    cx = (min_x + max_x) * 0.5
    cy = (min_y + max_y) * 0.5

    sector_colors = {
        sec["id"]: col
        for sec, col in zip(
            sectors_meta,
            [
                (255, 95, 86),
                (255, 175, 64),
                (240, 220, 75),
                (105, 220, 120),
                (70, 210, 210),
                (90, 155, 255),
                (170, 125, 255),
                (255, 110, 200),
            ],
        )
    }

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

    for s in samples:
        sx = int(pw * 0.5 + (s["pos"][0] - cx) * scale)
        sy = int(ph * 0.5 - (s["pos"][1] - cy) * scale)
        draw_disc(sx, sy, 4, sector_colors.get(s["sector_id"], (255, 255, 255)))

    write_png_rgba(LEVEL_DIR / "c1_preview.png", pw, ph, pbuf)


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
            emissive_factor=[0.28, 0.25, 0.18],
        ),
        "c1_bldg_concrete": make_pbr_mat(
            "c1_bldg_concrete", "CONCRETE", [1, 1, 1, 1], 1.0, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_bldg_concrete_d.png",
            normal_map="/levels/c1_loop_jp/art/textures/c1_bldg_concrete_n.png",
            roughness_map="/levels/c1_loop_jp/art/textures/c1_bldg_concrete_r.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_bldg_window_e.png",
            emissive_factor=[0.22, 0.20, 0.15],
        ),
        "c1_bldg_mid": make_pbr_mat(
            "c1_bldg_mid", "CONCRETE", [1, 1, 1, 1], 0.86, 0.0,
            base_map="/levels/c1_loop_jp/art/textures/c1_bldg_mid_d.png",
            emissive_map="/levels/c1_loop_jp/art/textures/c1_bldg_window_e.png",
            emissive_factor=[0.18, 0.16, 0.12],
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

    # 2) SpawnSpheres & info.json
    spawn_defs = data["spawn_points"]
    info_spawns: list[dict[str, Any]] = []
    spawn_objects: list[dict[str, Any]] = []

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

    default_spawn = next((sp["name"] for sp in spawn_defs if sp.get("is_default")), spawn_defs[0]["name"])
    info_json = {
        "title": "Tokyo Shutoko C1 Loop (JP Community WIP)",
        "description": (
            f"BeamNG日本語非公式コミュニティによる首都高速都心環状線(C1)マップMOD (MVPグレーボックス・総延長 約{stats['total_length_m']/1000.0:.2f}km)。"
            "軽量設計・完全クリーンルーム開発・連続ソリッドColmesh-1による物理安定性・AIトラフィック(左側通行)・BeamMP対応。"
        ),
        "authors": "Concept: taku / Lead: danbako / BeamNG JP Unofficial Community",
        "country": "Japan",
        "roads": "Highway",
        "biome": "Urban",
        "size": [5500, 5500],
        "previews": ["c1_preview.png"],
        "defaultSpawnPointName": default_spawn,
        "spawnPoints": info_spawns,
        "roadRules": {
            "rightHandDrive": True,
            "turnOnRed": False,
        },
        "features": "Tokyo Shutoko C1 Loop, Anti-Snag Colmesh-1, 8-Sector Modular Architecture, AI Traffic (LHT 2+2 Lanes), BeamMP Ready",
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
                "visibleDistance": 3500,
                "visibleDistanceTeleport": 3500,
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

    sectors_group_items: list[dict[str, Any]] = []
    total_scenery = {"streetlights": 0, "median_posts": 0, "gantries": 0, "piers": 0, "buildings": 0}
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
            sid, sgroup, samples, sector_indices[sid], cross_point, deterministic_uuid
        )
        for k in total_scenery:
            total_scenery[k] += sec_counts[k]
        write_ndjson(
            mg_dir / "Sectors" / sgroup / "items.level.json",
            [
                {
                    "name": f"{sid}_road",
                    "class": "TSStatic",
                    "persistentId": deterministic_uuid(f"ts:{sid}_road"),
                    "__parent": sgroup,
                    "position": [0, 0, 0],
                    "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                    "scale": [1, 1, 1],
                    "shapeName": f"/levels/c1_loop_jp/art/shapes/sectors/{sid}.dae",
                    "collisionType": "Collision Mesh",
                    "decalType": "Collision Mesh",
                    "useAnisotropic": True,
                },
                *scenery_objs,
            ],
        )
    write_ndjson(mg_dir / "Sectors" / "items.level.json", sectors_group_items)
    print(
        f"[C1 Generator] 街並み・景観配置: 街灯={total_scenery['streetlights']}, "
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

    write_ndjson(mg_dir / "AIWaypoints" / "items.level.json", ai_waypoints)

    # map.json: rules.rightHandDrive=true 下での 2車線一方通行 (lanesLeft=2, lanesRight=0 -> "++")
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

    write_json(LEVEL_DIR / "map.json", {"segments": segments})
    print(f"[C1 Generator] AIトラフィック生成: {len(ai_waypoints)} Waypoints, {len(segments)} map.json セグメント")


def main() -> int:
    data = json.loads(DATA_PATH.read_text(encoding="utf-8"))
    samples, cp_to_sample, stats = build_resampled_loop(data)

    total_len = stats["total_length_m"]
    min_r = stats["min_curvature_radius_m"]
    max_g = stats["max_grade_ratio"]

    print(f"[C1 Generator] 総延長: {total_len:.1f} m ({total_len / 1000.0:.3f} km)")
    print(f"[C1 Generator] サンプル数: {int(stats['sample_count'])} (実ピッチ {stats['actual_spacing_m']:.3f} m)")
    print(f"[C1 Generator] 最小水平曲率半径: {min_r:.2f} m (基準 >= {MIN_CURVATURE_RADIUS_M:.1f} m)")
    print(f"[C1 Generator] 最大縦断勾配: {max_g * 100:.2f} % (基準 <= {MAX_GRADE_RATIO * 100:.1f} %)")

    assert MIN_TOTAL_LENGTH_M <= total_len <= MAX_TOTAL_LENGTH_M, f"総延長が範囲外です: {total_len:.1f}m"
    assert min_r >= MIN_CURVATURE_RADIUS_M, f"最小曲率半径が小さすぎます: {min_r:.2f}m"
    assert max_g <= MAX_GRADE_RATIO, f"最大勾配が急すぎます: {max_g * 100:.2f}%"

    # セクターごとにサンプルインデックスをまとめる
    sector_indices: dict[str, list[int]] = {sec["id"]: [] for sec in data["sectors"]}
    for samp in samples:
        sector_indices[samp["sector_id"]].append(samp["idx"])

    print("[C1 Generator] セクター別メッシュ生成:")
    for sec in data["sectors"]:
        sid = sec["id"]
        idxs = sector_indices[sid]
        assert idxs, f"セクター {sid} にサンプルがありません"
        vis, lod, col = build_sector_meshes(samples, idxs, data["road_profile"])
        dae_path = LEVEL_DIR / "art" / "shapes" / "sectors" / f"{sid}.dae"
        write_collada_dae(dae_path, sid, vis, lod, col)
        print(
            f"  - {sid:32s}: segs={len(idxs):3d}, "
            f"vis={vis.total_triangles():5d} tris, "
            f"lod={lod.total_triangles():4d} tris, "
            f"col={col.total_triangles():4d} tris"
        )

    scenery_builder.generate_prop_meshes(LEVEL_DIR, MeshBuilder)
    generate_textures(samples, data["sectors"])
    scenery_builder.generate_scenery_textures(LEVEL_DIR, write_png_rgba)
    generate_level_files(data, samples, cp_to_sample, stats, sector_indices)
    print("[C1 Generator] 生成完了！")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
