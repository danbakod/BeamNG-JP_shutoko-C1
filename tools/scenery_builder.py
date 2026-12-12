#!/usr/bin/env python3
"""
BeamNG.drive 首都高C1マップMOD
共有プロップ・背景街並み・ランドマーク・プロシージャル PBR 景観テクスチャ ビルダー

すべて Python 3 標準ライブラリのみで決定論的に生成し、
他ゲーム由来アセットを一切使わないクリーンルーム設計を維持する。
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Callable
import xml.etree.ElementTree as ET
from xml.dom import minidom


def _hash_u32(a: int, b: int = 0, c: int = 0) -> int:
    x = (a * 374761393 + b * 668265263 + c * 2147483647 + 1597334677) & 0xFFFFFFFF
    x = ((x ^ (x >> 13)) * 1274126177) & 0xFFFFFFFF
    return (x ^ (x >> 16)) & 0xFFFFFFFF


def _clamp8(v: float) -> int:
    if v <= 0.0:
        return 0
    if v >= 255.0:
        return 255
    return int(v)


def height_to_normal_png(
    path: Path,
    w: int,
    h: int,
    height_buf: list[float] | bytearray,
    strength: float,
    write_png_rgba: Callable[[Path, int, int, bytearray], None],
) -> None:
    """高さ配列 (0..255) から接線空間 NormalMap PNG を生成する (フラット面 = 128,128,255)。"""
    nbuf = bytearray(w * h * 4)
    for y in range(h):
        ym = (y - 1) % h
        yp = (y + 1) % h
        for x in range(w):
            xm = (x - 1) % w
            xp = (x + 1) % w
            dx = (float(height_buf[y * w + xp]) - float(height_buf[y * w + xm])) / 255.0
            dy = (float(height_buf[yp * w + x]) - float(height_buf[ym * w + x])) / 255.0
            nx = -dx * strength
            ny = -dy * strength
            nz = 1.0
            inv = 1.0 / math.sqrt(nx * nx + ny * ny + nz * nz)
            r = _clamp8((nx * inv * 0.5 + 0.5) * 255.0)
            g = _clamp8((ny * inv * 0.5 + 0.5) * 255.0)
            b = _clamp8((nz * inv * 0.5 + 0.5) * 255.0)
            idx = (y * w + x) * 4
            nbuf[idx : idx + 4] = bytes((r, g, b, 255))
    write_png_rgba(path, w, h, nbuf)


def write_gray_png(
    path: Path,
    w: int,
    h: int,
    gray_buf: list[int] | bytearray,
    write_png_rgba: Callable[[Path, int, int, bytearray], None],
) -> None:
    """グレースケール配列 (0..255) を RGBA PNG として書き出す (RoughnessMap 等)。"""
    buf = bytearray(w * h * 4)
    for i, val in enumerate(gray_buf):
        v = 0 if val < 0 else (255 if val > 255 else int(val))
        j = i * 4
        buf[j : j + 4] = bytes((v, v, v, 255))
    write_png_rgba(path, w, h, buf)


def _add_prism(
    mb: Any,
    z0: float,
    z1: float,
    hx0: float,
    hy0: float,
    hx1: float,
    hy1: float,
    mat_sides: str,
    mat_top: str | None = None,
    mat_bottom: str | None = None,
    cx: float = 0.0,
    cy: float = 0.0,
    uv_scale_u: float = 1.0,
    uv_scale_v: float = 1.0,
    top_uv_full: bool = False,
    side_uv_full: bool = False,
) -> None:
    """ローカル座標でテーパー可能な四角柱（外向きCCW法線）を MeshBuilder に追加する。"""
    b0 = (cx - hx0, cy - hy0, z0)
    b1 = (cx + hx0, cy - hy0, z0)
    b2 = (cx + hx0, cy + hy0, z0)
    b3 = (cx - hx0, cy + hy0, z0)

    t0 = (cx - hx1, cy - hy1, z1)
    t1 = (cx + hx1, cy - hy1, z1)
    t2 = (cx + hx1, cy + hy1, z1)
    t3 = (cx - hx1, cy + hy1, z1)

    dz = max(z1 - z0, 1e-4)
    vu = 1.0 if side_uv_full else (2.0 * hx0) * uv_scale_u
    vv = 1.0 if side_uv_full else dz * uv_scale_v
    wu = 1.0 if side_uv_full else (2.0 * hy0) * uv_scale_u

    mb.add_quad(mat_sides, b0, b1, t1, t0, (0.0, 0.0), (vu, 0.0), (vu, vv), (0.0, vv), (0.0, -1.0, 0.0))
    mb.add_quad(mat_sides, b1, b2, t2, t1, (0.0, 0.0), (wu, 0.0), (wu, vv), (0.0, vv), (1.0, 0.0, 0.0))
    mb.add_quad(mat_sides, b2, b3, t3, t2, (0.0, 0.0), (vu, 0.0), (vu, vv), (0.0, vv), (0.0, 1.0, 0.0))
    mb.add_quad(mat_sides, b3, b0, t0, t3, (0.0, 0.0), (wu, 0.0), (wu, vv), (0.0, vv), (-1.0, 0.0, 0.0))

    if mat_top:
        u1 = 1.0 if top_uv_full else (2.0 * hx1) * uv_scale_u
        v1 = 1.0 if top_uv_full else (2.0 * hy1) * uv_scale_u
        mb.add_quad(mat_top, t0, t1, t2, t3, (0.0, 0.0), (u1, 0.0), (u1, v1), (0.0, v1), (0.0, 0.0, 1.0))

    if mat_bottom:
        mb.add_quad(mat_bottom, b3, b2, b1, b0, (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0, -1.0))


def _add_slanted_beam(
    mb: Any,
    p0: tuple[float, float, float],
    p1: tuple[float, float, float],
    half_thick: float,
    mat: str,
    *,
    half_width: float | None = None,
) -> None:
    """任意の2点 p0 -> p1 を結ぶ3D斜め角柱ビーム（外向きCCW法線・退化三角形ゼロ）を追加する。"""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1e-3 or half_thick < 1e-4:
        return

    inv_l = 1.0 / length
    dv = (dx * inv_l, dy * inv_l, dz * inv_l)
    ref = (1.0, 0.0, 0.0) if abs(dv[2]) > 0.98 else (0.0, 0.0, 1.0)

    # side_u = norm(dv x ref)
    sx = dv[1] * ref[2] - dv[2] * ref[1]
    sy = dv[2] * ref[0] - dv[0] * ref[2]
    sz = dv[0] * ref[1] - dv[1] * ref[0]
    sl = math.sqrt(sx * sx + sy * sy + sz * sz)
    if sl < 1e-9:
        return
    su = (sx / sl, sy / sl, sz / sl)

    # perp_w = norm(su x dv)
    px = su[1] * dv[2] - su[2] * dv[1]
    py = su[2] * dv[0] - su[0] * dv[2]
    pz = su[0] * dv[1] - su[1] * dv[0]
    pl = math.sqrt(px * px + py * py + pz * pz)
    if pl < 1e-9:
        return
    pw = (px / pl, py / pl, pz / pl)

    hw = half_thick if half_width is None else half_width
    ht = half_thick

    def corner(base: tuple[float, float, float], u_s: float, w_s: float) -> tuple[float, float, float]:
        return (
            base[0] + u_s * hw * su[0] + w_s * ht * pw[0],
            base[1] + u_s * hw * su[1] + w_s * ht * pw[1],
            base[2] + u_s * hw * su[2] + w_s * ht * pw[2],
        )

    a0 = corner(p0, -1.0, -1.0)
    a1 = corner(p0, 1.0, -1.0)
    a2 = corner(p0, 1.0, 1.0)
    a3 = corner(p0, -1.0, 1.0)

    b0 = corner(p1, -1.0, -1.0)
    b1 = corner(p1, 1.0, -1.0)
    b2 = corner(p1, 1.0, 1.0)
    b3 = corner(p1, -1.0, 1.0)

    v_len = max(1.0, length * 0.5)
    mb.add_quad(mat, a0, b0, b1, a1, (0.0, 0.0), (0.0, v_len), (1.0, v_len), (1.0, 0.0), (-pw[0], -pw[1], -pw[2]))
    mb.add_quad(mat, a1, b1, b2, a2, (0.0, 0.0), (0.0, v_len), (1.0, v_len), (1.0, 0.0), su)
    mb.add_quad(mat, a2, b2, b3, a3, (0.0, 0.0), (0.0, v_len), (1.0, v_len), (1.0, 0.0), pw)
    mb.add_quad(mat, a3, b3, b0, a0, (0.0, 0.0), (0.0, v_len), (1.0, v_len), (1.0, 0.0), (-su[0], -su[1], -su[2]))
    mb.add_quad(mat, a3, a2, a1, a0, (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-dv[0], -dv[1], -dv[2]))
    mb.add_quad(mat, b0, b1, b2, b3, (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), dv)


def write_prop_collada_dae(out_path: Path, prop_name: str, mb: Any) -> None:
    """装飾・背景プロップ用の Collada 1.4.1 (base00 -> start01 -> <prop>_a1000) を書き出す。"""
    ns = "http://www.collada.org/2005/11/COLLADASchema"
    ET.register_namespace("", ns)

    root = ET.Element(f"{{{ns}}}COLLADA", version="1.4.1")
    asset = ET.SubElement(root, f"{{{ns}}}asset")
    contrib = ET.SubElement(asset, f"{{{ns}}}contributor")
    ET.SubElement(contrib, f"{{{ns}}}author").text = "BeamNG JP Community Scenery Builder"
    ET.SubElement(contrib, f"{{{ns}}}authoring_tool").text = "scenery_builder.py"
    ET.SubElement(asset, f"{{{ns}}}created").text = "2026-01-01T00:00:00Z"
    ET.SubElement(asset, f"{{{ns}}}modified").text = "2026-01-01T00:00:00Z"
    ET.SubElement(asset, f"{{{ns}}}unit", name="meter", meter="1")
    ET.SubElement(asset, f"{{{ns}}}up_axis").text = "Z_UP"

    used_mats = [m for m, tris in mb.tris_by_mat.items() if tris]
    lib_effects = ET.SubElement(root, f"{{{ns}}}library_effects")
    lib_mats = ET.SubElement(root, f"{{{ns}}}library_materials")
    for mat_name in used_mats:
        eff = ET.SubElement(lib_effects, f"{{{ns}}}effect", id=f"{mat_name}-effect")
        prof = ET.SubElement(eff, f"{{{ns}}}profile_COMMON")
        tech = ET.SubElement(prof, f"{{{ns}}}technique", sid="common")
        lamb = ET.SubElement(tech, f"{{{ns}}}lambert")
        diff = ET.SubElement(lamb, f"{{{ns}}}diffuse")
        ET.SubElement(diff, f"{{{ns}}}color", sid="diffuse").text = "0.5 0.5 0.5 1"

        mat = ET.SubElement(lib_mats, f"{{{ns}}}material", id=f"{mat_name}-material", name=mat_name)
        ET.SubElement(mat, f"{{{ns}}}instance_effect", url=f"#{mat_name}-effect")

    geom_id = f"{prop_name}_a1000-mesh"
    lib_geoms = ET.SubElement(root, f"{{{ns}}}library_geometries")
    geom = ET.SubElement(lib_geoms, f"{{{ns}}}geometry", id=geom_id, name=geom_id)
    mesh = ET.SubElement(geom, f"{{{ns}}}mesh")

    pos_src = ET.SubElement(mesh, f"{{{ns}}}source", id=f"{geom_id}-positions")
    pos_arr = ET.SubElement(pos_src, f"{{{ns}}}float_array", id=f"{geom_id}-positions-array", count=str(len(mb.positions) * 3))
    pos_arr.text = " ".join(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}" for p in mb.positions)
    tc = ET.SubElement(pos_src, f"{{{ns}}}technique_common")
    acc = ET.SubElement(tc, f"{{{ns}}}accessor", source=f"#{geom_id}-positions-array", count=str(len(mb.positions)), stride="3")
    for axis in ("X", "Y", "Z"):
        ET.SubElement(acc, f"{{{ns}}}param", name=axis, type="float")

    n_src = ET.SubElement(mesh, f"{{{ns}}}source", id=f"{geom_id}-normals")
    n_arr = ET.SubElement(n_src, f"{{{ns}}}float_array", id=f"{geom_id}-normals-array", count=str(len(mb.normals) * 3))
    n_arr.text = " ".join(f"{n[0]:.5f} {n[1]:.5f} {n[2]:.5f}" for n in mb.normals)
    tc = ET.SubElement(n_src, f"{{{ns}}}technique_common")
    acc = ET.SubElement(tc, f"{{{ns}}}accessor", source=f"#{geom_id}-normals-array", count=str(len(mb.normals)), stride="3")
    for axis in ("X", "Y", "Z"):
        ET.SubElement(acc, f"{{{ns}}}param", name=axis, type="float")

    uv_src = ET.SubElement(mesh, f"{{{ns}}}source", id=f"{geom_id}-map-0")
    uv_arr = ET.SubElement(uv_src, f"{{{ns}}}float_array", id=f"{geom_id}-map-0-array", count=str(len(mb.uvs) * 2))
    uv_arr.text = " ".join(f"{uv[0]:.4f} {uv[1]:.4f}" for uv in mb.uvs)
    tc = ET.SubElement(uv_src, f"{{{ns}}}technique_common")
    acc = ET.SubElement(tc, f"{{{ns}}}accessor", source=f"#{geom_id}-map-0-array", count=str(len(mb.uvs)), stride="2")
    for axis in ("S", "T"):
        ET.SubElement(acc, f"{{{ns}}}param", name=axis, type="float")

    verts = ET.SubElement(mesh, f"{{{ns}}}vertices", id=f"{geom_id}-vertices")
    ET.SubElement(verts, f"{{{ns}}}input", semantic="POSITION", source=f"#{geom_id}-positions")

    for mat_name in used_mats:
        tris = mb.tris_by_mat[mat_name]
        t_el = ET.SubElement(mesh, f"{{{ns}}}triangles", material=mat_name, count=str(len(tris)))
        ET.SubElement(t_el, f"{{{ns}}}input", semantic="VERTEX", source=f"#{geom_id}-vertices", offset="0")
        ET.SubElement(t_el, f"{{{ns}}}input", semantic="NORMAL", source=f"#{geom_id}-normals", offset="1")
        ET.SubElement(t_el, f"{{{ns}}}input", semantic="TEXCOORD", source=f"#{geom_id}-map-0", offset="2", set="0")
        t_el_indices = [f"{vi} {ni} {uvi}" for tri in tris for (vi, ni, uvi) in tri]
        ET.SubElement(t_el, f"{{{ns}}}p").text = " ".join(t_el_indices)

    lib_scenes = ET.SubElement(root, f"{{{ns}}}library_visual_scenes")
    vscene = ET.SubElement(lib_scenes, f"{{{ns}}}visual_scene", id="Scene", name="Scene")

    base00 = ET.SubElement(vscene, f"{{{ns}}}node", id="base00", name="base00", type="NODE")
    ET.SubElement(base00, f"{{{ns}}}matrix", sid="transform").text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"

    start01 = ET.SubElement(base00, f"{{{ns}}}node", id="start01", name="start01", type="NODE")
    ET.SubElement(start01, f"{{{ns}}}matrix", sid="transform").text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"

    node_name = f"{prop_name}_a1000"
    pnode = ET.SubElement(start01, f"{{{ns}}}node", id=node_name, name=node_name, type="NODE")
    ET.SubElement(pnode, f"{{{ns}}}matrix", sid="transform").text = "1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"
    inst_geom = ET.SubElement(pnode, f"{{{ns}}}instance_geometry", url=f"#{geom_id}", name=node_name)
    bind_mat = ET.SubElement(inst_geom, f"{{{ns}}}bind_material")
    tc = ET.SubElement(bind_mat, f"{{{ns}}}technique_common")
    for m in used_mats:
        ET.SubElement(tc, f"{{{ns}}}instance_material", symbol=m, target=f"#{m}-material")

    scene_el = ET.SubElement(root, f"{{{ns}}}scene")
    ET.SubElement(scene_el, f"{{{ns}}}instance_visual_scene", url="#Scene")

    raw_bytes = ET.tostring(root, encoding="utf-8")
    pretty = minidom.parseString(raw_bytes).toprettyxml(indent="  ", encoding="utf-8")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(pretty.replace(b"\r\n", b"\n"))


def generate_scenery_textures(
    level_dir: Path,
    write_png_rgba: Callable[[Path, int, int, bytearray], None],
) -> None:
    """高精細 PBR 景観テクスチャ群 (Albedo / Normal / Roughness / Emissive) を生成する。"""
    tex_dir = level_dir / "art" / "textures"

    # 1) c1_guardrail_d/n/r.png (256x256): 亜鉛メッキWビームガードレール
    w, h = 256, 256
    buf = bytearray(w * h * 4)
    hmap = bytearray(w * h)
    rmap = bytearray(w * h)
    for y in range(h):
        yn = y / h
        # 2山Wビーム断面高さ (0.12..0.88 の範囲に波型)
        if 0.12 <= yn <= 0.88:
            phase = (yn - 0.12) / 0.76 * 2.0 * math.pi * 1.5
            beam_h = 128.0 + 95.0 * math.sin(phase)
        else:
            beam_h = 70.0
        for x in range(w):
            n = (_hash_u32(x, y, 11) % 9) - 4
            # スパン継ぎ目 (x=0..3) とボルト頭
            seam = (x % 128) < 3
            bolt = ((x % 128) in (6, 7)) and (y in (64, 65, 190, 191))
            val_h = beam_h - (55.0 if seam else 0.0) + (50.0 if bolt else 0.0)
            hmap[y * w + x] = _clamp8(val_h)

            shade = int((beam_h - 128.0) * 0.25)
            base = 186 + shade + n - (35 if seam else 0)
            r = g = b = base
            rough = 84  # ~0.33 金属光沢
            # 中央反射デリネータライン
            if 122 <= y <= 134:
                r, g, b = 242, 244, 246
                rough = 45
            idx = (y * w + x) * 4
            buf[idx : idx + 4] = bytes((_clamp8(r), _clamp8(g), _clamp8(b), 255))
            rmap[y * w + x] = rough
    write_png_rgba(tex_dir / "c1_guardrail_d.png", w, h, buf)
    height_to_normal_png(tex_dir / "c1_guardrail_n.png", w, h, hmap, 3.2, write_png_rgba)
    write_gray_png(tex_dir / "c1_guardrail_r.png", w, h, rmap, write_png_rgba)

    # 2) c1_soundbarrier_d/n.png (256x256): 首都高アルミ吸音パネル防音壁
    w, h = 256, 256
    buf = bytearray(w * h * 4)
    hmap = bytearray(w * h)
    for y in range(h):
        for x in range(w):
            n = (_hash_u32(x, y, 19) % 7) - 3
            post = (x % 64) < 5
            slit = (not post) and ((y % 12) < 2) and (20 < y < 235)
            cap = y < 14
            base_h = 165.0 if post else (180.0 if cap else (85.0 if slit else 135.0))
            hmap[y * w + x] = _clamp8(base_h)
            col = 158 if post else (175 if cap else (112 if slit else 166))
            col += n
            idx = (y * w + x) * 4
            buf[idx : idx + 4] = bytes((_clamp8(col), _clamp8(col + 2), _clamp8(col + 5), 255))
    write_png_rgba(tex_dir / "c1_soundbarrier_d.png", w, h, buf)
    height_to_normal_png(tex_dir / "c1_soundbarrier_n.png", w, h, hmap, 2.4, write_png_rgba)

    # 3) c1_chevron_d.png (256x256): 急カーブ視線誘導シェブロン
    w, h = 256, 256
    buf = bytearray(w * h * 4)
    for y in range(h):
        dy = abs(y - 128)
        for x in range(w):
            stripe = ((x + dy) // 32) % 2 == 0
            if y < 18 or y > 238:
                r, g, b = 48, 50, 54
            elif stripe:
                r, g, b = 245, 200, 24
            else:
                r, g, b = 26, 28, 32
            idx = (y * w + x) * 4
            buf[idx : idx + 4] = bytes((r, g, b, 255))
    write_png_rgba(tex_dir / "c1_chevron_d.png", w, h, buf)

    # 4) ガラスカーテンウォール (512x512): c1_bldg_glass_d/n/r.png + c1_bldg_window_e.png
    w, h = 512, 512
    gbuf = bytearray(w * h * 4)
    ebuf = bytearray(w * h * 4)
    hmap = bytearray(w * h)
    rmap = bytearray(w * h)
    floor_h = 64  # 8フロア
    bay_w = 64    # 8スパン
    for y in range(h):
        fl = y // floor_h
        fy = y % floor_h
        # スパンドレル帯 (各階上端 0..16px) と窓ガラス (16..62px)
        is_spandrel = fy < 16 or fy >= 62
        sky_grad = int(18.0 * (1.0 - fy / floor_h))
        for x in range(w):
            bay = x // bay_w
            fx = x % bay_w
            is_mullion = (fx < 4) or (fx >= 60) or (fx in (31, 32))
            idx = (y * w + x) * 4
            p_i = y * w + x

            if is_spandrel or is_mullion:
                # 構造フレーム (アルミ/ダークスチール)
                gbuf[idx : idx + 4] = bytes((48, 54, 64, 255))
                ebuf[idx : idx + 4] = bytes((0, 0, 0, 255))
                hmap[p_i] = 185 if is_mullion else 160
                rmap[p_i] = 158  # ~0.62
            else:
                # リアルな低彩度カーテンウォールガラス＋室内ブラインド気配
                tint = (_hash_u32(bay, fl, 21) % 14) - 7
                r = 34 + tint + sky_grad // 2
                g = 52 + tint + sky_grad
                b = 76 + tint + sky_grad
                gbuf[idx : idx + 4] = bytes((_clamp8(r), _clamp8(g), _clamp8(b), 255))
                hmap[p_i] = 100
                rmap[p_i] = 24  # ~0.095 強い空反射

                # フロア連帯点灯 (同じ階の同じテナント帯でまとめて点灯、昼白飛びを抑えた自然光)
                zone = bay // 2
                lit = (_hash_u32(zone, fl, 99) % 100) < 34
                if lit:
                    warm = _hash_u32(zone, fl, 105) % 30
                    # 天井側が少し明るいグラデーション
                    fade = 1.0 - 0.35 * ((fy - 16) / 46.0)
                    ebuf[idx : idx + 4] = bytes((
                        _clamp8((225 - warm // 2) * fade),
                        _clamp8((200 - warm // 3) * fade),
                        _clamp8((145 + warm) * fade),
                        255,
                    ))
                else:
                    ebuf[idx : idx + 4] = bytes((0, 0, 0, 255))
    write_png_rgba(tex_dir / "c1_bldg_glass_d.png", w, h, gbuf)
    height_to_normal_png(tex_dir / "c1_bldg_glass_n.png", w, h, hmap, 2.2, write_png_rgba)
    write_gray_png(tex_dir / "c1_bldg_glass_r.png", w, h, rmap, write_png_rgba)
    write_png_rgba(tex_dir / "c1_bldg_window_e.png", w, h, ebuf)

    # 5) モダンコンクリート連窓オフィスビル (512x512): c1_bldg_concrete_d/n/r.png
    w, h = 512, 512
    cbuf = bytearray(w * h * 4)
    hmap = bytearray(w * h)
    rmap = bytearray(w * h)
    for y in range(h):
        fl = y // 64
        fy = y % 64
        # 16..50px が横長リボンウィンドウ、0..16 & 50..64 がコンクリート/タイル壁
        is_win_y = 18 <= fy <= 48
        is_ledge = 14 <= fy < 18
        for x in range(w):
            fx = x % 128
            bay = x // 128
            is_pillar = fx < 14 or fx >= 114
            is_sub_mullion = (fx % 32) < 3
            idx = (y * w + x) * 4
            p_i = y * w + x

            if is_win_y and (not is_pillar):
                if is_sub_mullion:
                    cbuf[idx : idx + 4] = bytes((52, 56, 62, 255))
                    hmap[p_i] = 145
                    rmap[p_i] = 140
                else:
                    tone = (_hash_u32(bay, fl, 37) % 12) - 6
                    cbuf[idx : idx + 4] = bytes((38 + tone, 48 + tone, 62 + tone, 255))
                    hmap[p_i] = 90
                    rmap[p_i] = 32  # ガラス反射
            else:
                n = (_hash_u32(x, y, 31) % 7) - 3
                tile_seam = (x % 32 == 0) or (y % 16 == 0)
                base = 146 + n - (18 if tile_seam else 0) - (16 if is_ledge else 0)
                cbuf[idx : idx + 4] = bytes((_clamp8(base), _clamp8(base - 3), _clamp8(base - 8), 255))
                hmap[p_i] = 195 if is_pillar else (140 if tile_seam else 175)
                rmap[p_i] = 215
    write_png_rgba(tex_dir / "c1_bldg_concrete_d.png", w, h, cbuf)
    height_to_normal_png(tex_dir / "c1_bldg_concrete_n.png", w, h, hmap, 2.0, write_png_rgba)
    write_gray_png(tex_dir / "c1_bldg_concrete_r.png", w, h, rmap, write_png_rgba)

    # 6) 中層マンション・オフィス (512x512): c1_bldg_mid_d.png
    w, h = 512, 512
    mbuf = bytearray(w * h * 4)
    for y in range(h):
        fy = y % 64
        for x in range(w):
            fx = x % 128
            idx = (y * w + x) * 4
            n = (_hash_u32(x, y, 47) % 7) - 3
            if 10 <= fx <= 118 and 26 <= fy <= 50:
                # バルコニー手すり (白系ガラス/パネル)
                v = 178 + n
                mbuf[idx : idx + 4] = bytes((v, v + 2, v + 5, 255))
            elif 14 <= fx <= 114 and 8 <= fy < 26:
                # バルコニー奥の暗がり＋窓サッシ
                mbuf[idx : idx + 4] = bytes((38, 44, 52, 255))
            else:
                # 落ち着きのあるベージュグレー外壁
                v = 152 + n - (14 if (y % 64 < 4) else 0)
                mbuf[idx : idx + 4] = bytes((v, v - 4, v - 10, 255))
    write_png_rgba(tex_dir / "c1_bldg_mid_d.png", w, h, mbuf)

    # 7) 都会の落ち着いた商業縦看板 (512x512): c1_bldg_neon_d.png & c1_bldg_neon_e.png
    w, h = 512, 512
    nbuf = bytearray(w * h * 4)
    nebuf = bytearray(w * h * 4)
    for y in range(h):
        for x in range(w):
            idx = (y * w + x) * 4
            # 外枠のダークアルミフレーム
            if x < 24 or x >= 488 or y < 20 or y >= 492:
                nbuf[idx : idx + 4] = bytes((38, 42, 48, 255))
                nebuf[idx : idx + 4] = bytes((0, 0, 0, 255))
            # 細枠ライン
            elif x < 34 or x >= 478 or y < 30 or y >= 482:
                nbuf[idx : idx + 4] = bytes((185, 192, 204, 255))
                nebuf[idx : idx + 4] = bytes((70, 75, 85, 255))
            # 上部深紅アクセント帯
            elif 42 <= y <= 112 and 48 <= x <= 464:
                nbuf[idx : idx + 4] = bytes((155, 34, 42, 255))
                nebuf[idx : idx + 4] = bytes((120, 24, 30, 255))
            # 中央クリーン白の縦バー（控えめなロゴ風シルエット）
            elif (140 <= y <= 440 and 216 <= x <= 296) and ((y - 140) % 72 < 46):
                nbuf[idx : idx + 4] = bytes((228, 232, 238, 255))
                nebuf[idx : idx + 4] = bytes((165, 175, 195, 255))
            else:
                # ダークネイビー本体
                nbuf[idx : idx + 4] = bytes((20, 32, 54, 255))
                nebuf[idx : idx + 4] = bytes((8, 14, 28, 255))
    write_png_rgba(tex_dir / "c1_bldg_neon_d.png", w, h, nbuf)
    write_png_rgba(tex_dir / "c1_bldg_neon_e.png", w, h, nebuf)

    # 8) 首都高グリーン門型案内標識 (512x256): c1_sign_gantry_d.png
    w, h = 512, 256
    sbuf = bytearray(w * h * 4)
    for y in range(h):
        for x in range(w):
            idx = (y * w + x) * 4
            # 外枠白ボーダー
            border = (6 <= x <= 505 and 6 <= y <= 249) and not (14 <= x <= 497 and 14 <= y <= 241)
            # C1 環状マーク (左上の白い丸輪)
            dcx, dcy = x - 88, y - 82
            d2 = dcx * dcx + dcy * dcy
            ring = (26 * 26 <= d2 <= 38 * 38)
            # 路線案内文字風の白い横バー群 (右上部)
            text_bar = (150 <= x <= 440 and 48 <= y <= 70) or (150 <= x <= 360 and 86 <= y <= 104)
            # 2車線分の白い下向き矢印 (x=156, x=356 付近)
            arrow = False
            for ax in (156, 356):
                if abs(x - ax) <= 10 and 145 <= y <= 198:
                    arrow = True
                if 198 <= y <= 224 and abs(x - ax) <= max(0, (224 - y)):
                    arrow = True
            if border or ring or text_bar or arrow:
                sbuf[idx : idx + 4] = bytes((238, 242, 240, 255))
            else:
                # 首都高グリーン (#006837)
                sbuf[idx : idx + 4] = bytes((0, 104, 55, 255))
    write_png_rgba(tex_dir / "c1_sign_gantry_d.png", w, h, sbuf)

    # 9) c1_tokyo_ground_d.png (1024x1024): 50km x 50km 東京〜横浜ベースマップ
    # 新ワールド原点 (35.6000, 139.7500 = 大井〜平和島付近) 基準:
    # 皇居はおよそ (ix=+253m, iy=+9452m) 付近
    gw, gh = 1024, 1024
    tbuf = bytearray(gw * gh * 4)
    half_span = 25000.0
    pal_cx, pal_cy = 253.0, 9452.0
    for y in range(gh):
        wy = half_span - (y / gh) * (2.0 * half_span)
        for x in range(gw):
            wx = -half_span + (x / gw) * (2.0 * half_span)
            idx = (y * gw + x) * 4
            # 東京湾・横浜港（お台場〜羽田沖〜大黒・本牧沖）の簡易マスク
            coast_x = 1200.0 - 0.55 * wy if wy < 8000.0 else 1800.0 - 0.1 * (wy - 8000.0)
            in_bay = (wx > 2200.0 and wy < 8200.0) or (wx > coast_x and wy < 4000.0 and wx > -6800.0)
            if in_bay:
                n = (_hash_u32(x, y, 55) % 9) - 4
                tbuf[idx : idx + 4] = bytes((22 + n, 44 + n, 72 + n, 255))
            elif (pal_cx - 680.0) <= wx <= (pal_cx + 560.0) and (pal_cy - 560.0) <= wy <= (pal_cy + 720.0):
                moat = (
                    (abs(wx - (pal_cx + 500.0)) < 55.0 and (pal_cy - 520.0) <= wy <= (pal_cy + 680.0))
                    or (abs(wx - (pal_cx - 620.0)) < 55.0 and (pal_cy - 520.0) <= wy <= (pal_cy + 680.0))
                    or (abs(wy - (pal_cy + 660.0)) < 55.0 and (pal_cx - 620.0) <= wx <= (pal_cx + 520.0))
                    or (abs(wy - (pal_cy - 500.0)) < 55.0 and (pal_cx - 620.0) <= wx <= (pal_cx + 520.0))
                )
                if moat:
                    tbuf[idx : idx + 4] = bytes((32, 62, 86, 255))
                else:
                    n = (_hash_u32(x, y, 66) % 13) - 6
                    tbuf[idx : idx + 4] = bytes((36 + n, 64 + n, 34 + n, 255))
            else:
                grid_x = abs((wx % 160.0)) < 14.0
                grid_y = abs((wy % 160.0)) < 14.0
                n = (_hash_u32(x // 4, y // 4, 88) % 15) - 7
                if grid_x or grid_y:
                    tbuf[idx : idx + 4] = bytes((52 + n, 54 + n, 58 + n, 255))
                else:
                    tbuf[idx : idx + 4] = bytes((38 + n, 40 + n, 44 + n, 255))
    write_png_rgba(tex_dir / "c1_tokyo_ground_d.png", gw, gh, tbuf)

    # 10) c1_joint_d.png (256x256): 鋼製くし型エキスパンションジョイント
    jw, jh = 256, 256
    jbuf = bytearray(jw * jh * 4)
    for y in range(jh):
        for x in range(jw):
            xm = (x / jw - 0.5) * 21.0
            axm = abs(xm)
            n = (_hash_u32(x, y, 71) % 11) - 5
            idx = (y * jw + x) * 4
            # 両端 12% はコンクリート縁取り、中央 76% が噛み合い鋼製フィンガープレート
            if y < 28 or y >= jh - 28:
                v = 92 + n
                jbuf[idx : idx + 4] = bytes((v, v, v - 2, 255))
            else:
                tooth = ((x // 10) + (y // 24)) % 2 == 0
                seam = 118 <= y <= 138 and (((x // 10) % 2 == 0) ^ (y < 128))
                if axm < 0.42:
                    v = 60 + n
                elif seam:
                    v = 34 + n
                elif tooth:
                    v = 114 + n
                else:
                    v = 84 + n
                jbuf[idx : idx + 4] = bytes((_clamp8(v), _clamp8(v + 3), _clamp8(v + 7), 255))
    write_png_rgba(tex_dir / "c1_joint_d.png", jw, jh, jbuf)

    # 11) c1_roadwork_barricade_d.png (256x128): 紅白斜め縞 工事バリケード板
    bw, bh = 256, 128
    bbuf = bytearray(bw * bh * 4)
    for y in range(bh):
        for x in range(bw):
            idx = (y * bw + x) * 4
            border = x < 8 or x >= bw - 8 or y < 10 or y >= bh - 10
            if border:
                bbuf[idx : idx + 4] = bytes((48, 52, 58, 255))
            elif ((x + y) // 28) % 2 == 0:
                bbuf[idx : idx + 4] = bytes((216, 40, 36, 255))
            else:
                bbuf[idx : idx + 4] = bytes((242, 242, 240, 255))
    write_png_rgba(tex_dir / "c1_roadwork_barricade_d.png", bw, bh, bbuf)

    # 12) c1_roadwork_arrow_d.png & _e.png (256x128): 高輝度LED電光矢印板
    aw, ah = 256, 128
    abuf = bytearray(aw * ah * 4)
    aebuf = bytearray(aw * ah * 4)
    for y in range(ah):
        for x in range(aw):
            idx = (y * aw + x) * 4
            border = x < 10 or x >= aw - 10 or y < 10 or y >= ah - 10
            # 左向き＆上向き警告シェブロン（ドットLED風パターン）
            dy = abs(y - ah // 2)
            dot = ((x % 12) in (3, 4, 5, 6, 7)) and ((y % 12) in (3, 4, 5, 6, 7))
            lit_shape = (
                (80 <= x <= 215 and dy <= 16)
                or (36 <= x < 104 and dy <= (x - 36) * 0.72)
            )
            if border:
                abuf[idx : idx + 4] = bytes((40, 42, 46, 255))
                aebuf[idx : idx + 4] = bytes((0, 0, 0, 255))
            elif lit_shape and dot:
                abuf[idx : idx + 4] = bytes((255, 195, 28, 255))
                aebuf[idx : idx + 4] = bytes((255, 175, 20, 255))
            else:
                abuf[idx : idx + 4] = bytes((20, 22, 26, 255))
                aebuf[idx : idx + 4] = bytes((0, 0, 0, 255))
    write_png_rgba(tex_dir / "c1_roadwork_arrow_d.png", aw, ah, abuf)
    write_png_rgba(tex_dir / "c1_roadwork_arrow_e.png", aw, ah, aebuf)

    # 13) c1_roadwork_sign_d.png (256x256): 「工事中・通行止め」オレンジ工事看板
    sw, sh = 256, 256
    snbuf = bytearray(sw * sh * 4)
    for y in range(sh):
        for x in range(sw):
            idx = (y * sw + x) * 4
            frame = (8 <= x <= sw - 9 and 8 <= y <= sh - 9) and not (18 <= x <= sw - 19 and 18 <= y <= sh - 19)
            # 上部: 赤丸＋白横棒（車両進入禁止/通行止めピクト）
            dx, dy = x - 128, y - 92
            d2 = dx * dx + dy * dy
            in_circle = d2 <= 46 * 46
            stop_bar = in_circle and (abs(dy) <= 10 and abs(dx) <= 32)
            # 下部: 太い黒文字風ブロック（工事・通行止イメージ）
            text_blk = (
                (44 <= x <= 212 and 164 <= y <= 184)
                or (56 <= x <= 200 and 198 <= y <= 216)
            )
            if frame:
                snbuf[idx : idx + 4] = bytes((245, 245, 245, 255))
            elif stop_bar:
                snbuf[idx : idx + 4] = bytes((248, 248, 248, 255))
            elif in_circle:
                snbuf[idx : idx + 4] = bytes((214, 34, 34, 255))
            elif text_blk:
                snbuf[idx : idx + 4] = bytes((24, 24, 26, 255))
            else:
                snbuf[idx : idx + 4] = bytes((236, 130, 20, 255))
    write_png_rgba(tex_dir / "c1_roadwork_sign_d.png", sw, sh, snbuf)

    # 14) PA/ガレージ専用 クリーンアスファルト (512x512): c1_pa_asphalt_d/n/r.png (本線白線ゼロ)
    paw, pah = 512, 512
    pabuf = bytearray(paw * pah * 4)
    pahmap = bytearray(paw * pah)
    parmap = bytearray(paw * pah)
    for y in range(pah):
        for x in range(paw):
            u = x / paw
            n1 = _hash_u32(x, y, 211) & 0xFF
            n2 = _hash_u32(x >> 2, y >> 2, 223) & 0xFF
            grain = (n1 % 13) - 6 + ((n2 % 7) - 3)
            # 2方向の自然な走行タイヤ跡のみ（白線・伸縮継手なし）
            tire = (0.20 <= u <= 0.34) or (0.66 <= u <= 0.80)
            darken = 6 if tire else 0
            r = 46 + grain - darken
            g = 48 + grain - darken
            b = 52 + grain - darken
            idx = (y * paw + x) * 4
            p_i = y * paw + x
            pabuf[idx : idx + 4] = bytes((_clamp8(r), _clamp8(g), _clamp8(b), 255))
            pahmap[p_i] = 112 + (n1 % 42)
            parmap[p_i] = 172 if tire else 214
    write_png_rgba(tex_dir / "c1_pa_asphalt_d.png", paw, pah, pabuf)
    height_to_normal_png(tex_dir / "c1_pa_asphalt_n.png", paw, pah, pahmap, 1.4, write_png_rgba)
    write_gray_png(tex_dir / "c1_pa_asphalt_r.png", paw, pah, parmap, write_png_rgba)

    # 15) PA/ガレージ専用 駐車マス＆輪止めテクスチャ (1024x1024 _d, 512x512 _n/_r): c1_pa_parking_*
    # V方向に1タイルあたり4台分の駐車枠 (256px/枠) + 区画線 + 輪止めバー + 通路境界線
    pkw, pkh = 1024, 1024
    pkbuf = bytearray(pkw * pkh * 4)
    stall_h = 256
    for y in range(pkh):
        sy = y % stall_h
        is_divider = (sy < 8) or (sy >= stall_h - 8)
        in_wheelstop_y = 48 <= sy <= (stall_h - 48)
        is_aisle_tick = (sy < 32) or (sy >= stall_h - 32)
        for x in range(pkw):
            n1 = _hash_u32(x, y, 307) & 0xFF
            n2 = _hash_u32(x >> 2, y >> 2, 313) & 0xFF
            grain = (n1 % 11) - 5 + ((n2 % 7) - 3)
            # 駐車マス中央のわずかなタイヤ跡・オイル汚れ表現
            stall_tire = (72 <= sy <= 104) or (152 <= sy <= 184)
            base_dark = 4 if (stall_tire and 160 <= x <= 900) else 0
            r = 45 + grain - base_dark
            g = 47 + grain - base_dark
            b = 51 + grain - base_dark

            paint_wear = (n1 % 100) < 96
            is_back_line = 968 <= x <= 984
            is_aisle_edge = (16 <= x <= 28) and is_aisle_tick
            is_stall_line = is_divider and (28 <= x <= 984)
            is_wheel_stop = in_wheelstop_y and (848 <= x <= 884)

            if is_wheel_stop:
                # 視認性の高いイエロー輪止めブロック (斜めハッチ陰影付き)
                hatch = ((y // 16) % 2 == 0)
                if 854 <= x <= 878:
                    r, g, b = (238, 190, 26) if hatch else (210, 162, 18)
                else:
                    r, g, b = 158, 122, 18
            elif paint_wear and (is_back_line or is_aisle_edge or is_stall_line):
                # くっきりした白塗装区画線
                r, g, b = 236, 238, 236

            idx = (y * pkw + x) * 4
            pkbuf[idx : idx + 4] = bytes((_clamp8(r), _clamp8(g), _clamp8(b), 255))
    write_png_rgba(tex_dir / "c1_pa_parking_d.png", pkw, pkh, pkbuf)

    pknw, pknh = 512, 512
    pkhmap = bytearray(pknw * pknh)
    pkrmap = bytearray(pknw * pknh)
    stall_hn = 128
    for y in range(pknh):
        sy = y % stall_hn
        is_divider = (sy < 4) or (sy >= stall_hn - 4)
        in_ws_y = 24 <= sy <= (stall_hn - 24)
        is_aisle_tick = (sy < 16) or (sy >= stall_hn - 16)
        for x in range(pknw):
            n1 = _hash_u32(x, y, 331) & 0xFF
            is_back_line = 484 <= x <= 492
            is_aisle_edge = (8 <= x <= 14) and is_aisle_tick
            is_stall_line = is_divider and (14 <= x <= 492)
            is_ws = in_ws_y and (424 <= x <= 442)
            p_i = y * pknw + x
            if is_ws:
                pkhmap[p_i] = 240
                pkrmap[p_i] = 120
            elif is_back_line or is_aisle_edge or is_stall_line:
                pkhmap[p_i] = 148
                pkrmap[p_i] = 142
            else:
                pkhmap[p_i] = 110 + (n1 % 40)
                pkrmap[p_i] = 212
    height_to_normal_png(tex_dir / "c1_pa_parking_n.png", pknw, pknh, pkhmap, 1.8, write_png_rgba)
    write_gray_png(tex_dir / "c1_pa_parking_r.png", pknw, pknh, pkrmap, write_png_rgba)

    # 16) JCT片方向2車線ランプ専用アスファルト (512x512): c1_ramp_asphalt_d.png
    # 白実線外側縁 + 中央白破線 (黄色センターライン無し)
    rw, rh = 512, 512
    rbuf = bytearray(rw * rh * 4)
    for y in range(rh):
        dash_on = (y % 128) < 58
        for x in range(rw):
            u = x / rw
            n1 = _hash_u32(x, y, 401) & 0xFF
            n2 = _hash_u32(x >> 2, y >> 2, 409) & 0xFF
            grain = (n1 % 13) - 6 + ((n2 % 7) - 3)
            tire = (0.16 <= u <= 0.36) or (0.64 <= u <= 0.84)
            darken = 7 if tire else 0
            r = 45 + grain - darken
            g = 47 + grain - darken
            b = 51 + grain - darken
            wear = (n1 % 100) < 95
            outer_line = (0.042 <= u <= 0.072) or (0.928 <= u <= 0.958)
            center_dash = dash_on and (0.486 <= u <= 0.514)
            if wear and (outer_line or center_dash):
                r, g, b = 232, 235, 232
            idx = (y * rw + x) * 4
            rbuf[idx : idx + 4] = bytes((_clamp8(r), _clamp8(g), _clamp8(b), 255))
    write_png_rgba(tex_dir / "c1_ramp_asphalt_d.png", rw, rh, rbuf)

    # 17) JCT分岐・合流ゴア部専用 無地アスファルト (256x256): c1_asphalt_plain_d.png (白線無し)
    plw, plh = 256, 256
    plbuf = bytearray(plw * plh * 4)
    for y in range(plh):
        for x in range(plw):
            n1 = _hash_u32(x, y, 431) & 0xFF
            n2 = _hash_u32(x >> 2, y >> 2, 439) & 0xFF
            grain = (n1 % 13) - 6 + ((n2 % 7) - 3)
            r = 44 + grain
            g = 46 + grain
            b = 50 + grain
            idx = (y * plw + x) * 4
            plbuf[idx : idx + 4] = bytes((_clamp8(r), _clamp8(g), _clamp8(b), 255))
    write_png_rgba(tex_dir / "c1_asphalt_plain_d.png", plw, plh, plbuf)

    # 18) 東京・横浜ベースマップ夜間発光マップ (512x512): c1_tokyo_ground_e.png
    egw, egh = 512, 512
    egbuf = bytearray(egw * egh * 4)
    half_span = 25000.0
    pal_cx, pal_cy = 253.0, 9452.0
    for y in range(egh):
        wy = half_span - (y / egh) * (2.0 * half_span)
        for x in range(egw):
            wx = -half_span + (x / egw) * (2.0 * half_span)
            idx = (y * egw + x) * 4
            coast_x = 1200.0 - 0.55 * wy if wy < 8000.0 else 1800.0 - 0.1 * (wy - 8000.0)
            in_bay = (wx > 2200.0 and wy < 8200.0) or (wx > coast_x and wy < 4000.0 and wx > -6800.0)
            in_pal = (pal_cx - 680.0) <= wx <= (pal_cx + 560.0) and (pal_cy - 560.0) <= wy <= (pal_cy + 720.0)
            if in_bay or in_pal:
                egbuf[idx : idx + 4] = bytes((0, 0, 0, 255))
            else:
                h = _hash_u32(x, y, 509)
                grid_ave = abs(wx % 320.0) < 16.0 or abs(wy % 320.0) < 16.0
                city_dot = (h % 7) == 0
                d_core = math.hypot(wx - 400.0, wy - 8600.0)
                density = 1.0 if d_core < 7500.0 else 0.55
                if grid_ave:
                    val = int(175 * density)
                    egbuf[idx : idx + 4] = bytes((val, int(val * 0.86), int(val * 0.60), 255))
                elif city_dot:
                    val = int((60 + (h % 95)) * density)
                    egbuf[idx : idx + 4] = bytes((val, int(val * 0.88), int(val * 0.68), 255))
                else:
                    egbuf[idx : idx + 4] = bytes((10, 10, 14, 255))
    write_png_rgba(tex_dir / "c1_tokyo_ground_e.png", egw, egh, egbuf)

    # 19) オービス予告警告看板 (256x256): c1_orbis_warn_d.png
    ow, oh = 256, 256
    obuf = bytearray(ow * oh * 4)
    for y in range(oh):
        for x in range(ow):
            idx = (y * ow + x) * 4
            outer_b = x < 8 or x >= ow - 8 or y < 8 or y >= oh - 8
            red_b = (8 <= x < 18 or ow - 18 <= x < ow - 8 or 8 <= y < 18 or oh - 18 <= y < oh - 8)
            # カメラピクト (上半分) + 太赤帯・黒帯文字風バー (下半分)
            cam_body = 76 <= x <= 162 and 52 <= y <= 112
            cam_lens = ((x - 168) ** 2 + (y - 82) ** 2) <= 18 * 18
            lens_inner = ((x - 168) ** 2 + (y - 82) ** 2) <= 9 * 9
            red_band = 24 <= x <= 231 and 136 <= y <= 166
            txt1 = 36 <= x <= 220 and 182 <= y <= 202
            txt2 = 52 <= x <= 204 and 212 <= y <= 228
            if outer_b or txt1 or txt2:
                obuf[idx : idx + 4] = bytes((24, 26, 30, 255))
            elif red_b or red_band or lens_inner:
                obuf[idx : idx + 4] = bytes((216, 32, 32, 255))
            elif cam_body or cam_lens:
                obuf[idx : idx + 4] = bytes((38, 42, 48, 255))
            else:
                obuf[idx : idx + 4] = bytes((242, 242, 240, 255))
    write_png_rgba(tex_dir / "c1_orbis_warn_d.png", ow, oh, obuf)

    # 20) オービス LHシステム 赤外線レンズ部 (128x128): c1_orbis_lens_d.png
    lw, lh = 128, 128
    lbuf = bytearray(lw * lh * 4)
    for y in range(lh):
        for x in range(lw):
            idx = (y * lw + x) * 4
            dx, dy = x - 64, y - 64
            d2 = dx * dx + dy * dy
            if d2 <= 36 * 36:
                lbuf[idx : idx + 4] = bytes((180, 20, 24, 255))
            elif d2 <= 46 * 46:
                lbuf[idx : idx + 4] = bytes((48, 22, 24, 255))
            else:
                lbuf[idx : idx + 4] = bytes((28, 30, 34, 255))
    write_png_rgba(tex_dir / "c1_orbis_lens_d.png", lw, lh, lbuf)

    # 21) 湾岸大型物流倉庫外壁 (256x256): c1_warehouse_d.png
    ww, wh = 256, 256
    wbuf = bytearray(ww * wh * 4)
    for y in range(wh):
        for x in range(ww):
            idx = (y * ww + x) * 4
            n = (_hash_u32(x, y, 613) % 9) - 4
            rib = 6 if (x % 16) < 4 else 0
            band = 48 <= y <= 70
            shutter = y >= 156 and (x % 64) >= 10 and (x % 64) <= 54
            if band:
                wbuf[idx : idx + 4] = bytes((38 + n, 94 + n, 148 + n, 255))
            elif shutter:
                s_line = 12 if (y % 12) < 3 else 0
                wbuf[idx : idx + 4] = bytes((84 + n - s_line, 88 + n - s_line, 94 + n - s_line, 255))
            else:
                v = 138 + n - rib
                wbuf[idx : idx + 4] = bytes((_clamp8(v), _clamp8(v + 2), _clamp8(v + 6), 255))
    write_png_rgba(tex_dir / "c1_warehouse_d.png", ww, wh, wbuf)


def _cross_point_local(sample: dict[str, Any], u_m: float, v_m: float) -> tuple[float, float, float]:
    p = sample["pos"]
    r = sample["R"]
    u = sample["U"]
    return (
        p[0] + u_m * r[0] + v_m * u[0],
        p[1] + u_m * r[1] + v_m * u[1],
        p[2] + u_m * r[2] + v_m * u[2],
    )


def _pylon_plumb_frame(sample: dict[str, Any]) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    """主塔サンプルの水平鉛直フレーム (origin, R_h, T_h) を返す (Z_UP=(0,0,1))。"""
    t = sample["T"]
    tl = math.hypot(t[0], t[1]) or 1.0
    th = (t[0] / tl, t[1] / tl, 0.0)
    # cross(T_h, Z_UP) = (th_y, -th_x, 0)
    rh = (th[1], -th[0], 0.0)
    return sample["pos"], rh, th


def _world_to_pylon_local(
    p_world: tuple[float, float, float],
    origin: tuple[float, float, float],
    rh: tuple[float, float, float],
    th: tuple[float, float, float],
) -> tuple[float, float, float]:
    dx = p_world[0] - origin[0]
    dy = p_world[1] - origin[1]
    dz = p_world[2] - origin[2]
    return (
        dx * rh[0] + dy * rh[1] + dz * rh[2],
        dx * th[0] + dy * th[1] + dz * th[2],
        dz,
    )


def _build_custom_bridge_pylon(
    mesh_builder_cls: type,
    style: str,
    samples: list[dict[str, Any]],
    p_idx: int,
    other_idx: int,
    half_w: float,
) -> Any:
    """湾岸線ベイブリッジ・鶴見つばさ橋・レインボーブリッジのカスタム主塔＆斜めケーブル MeshBuilder を構築する。"""
    mb = mesh_builder_cls()
    n_samples = len(samples)
    origin, rh, th = _pylon_plumb_frame(samples[p_idx])

    def deck_local(delta: int, u_anchor: float, v_anchor: float) -> tuple[float, float, float]:
        idx = max(0, min(n_samples - 1, p_idx + delta))
        pw = _cross_point_local(samples[idx], u_anchor, v_anchor)
        return _world_to_pylon_local(pw, origin, rh, th)

    if style == "h_frame_double":
        # 横浜ベイブリッジ: 白色H型ツインタワー + 2面ファン斜張ケーブル
        tower_x = 14.2
        anchor_u = 12.8
        for sx in (-tower_x, tower_x):
            _add_prism(mb, -48.0, 0.0, 2.1, 2.5, 1.8, 2.1, "c1_concrete_pier", "c1_concrete_pier", "c1_concrete_pier", cx=sx)
            _add_prism(mb, 0.0, 74.0, 1.45, 1.75, 1.15, 1.40, "c1_tower_white", "c1_tower_white", None, cx=sx)
            _add_prism(mb, 74.0, 76.5, 0.85, 0.85, 0.45, 0.45, "c1_tower_red", "c1_tower_red", None, cx=sx)
        _add_prism(mb, 22.0, 25.5, tower_x + 0.5, 1.25, tower_x + 0.5, 1.25, "c1_tower_white", "c1_tower_white", "c1_tower_white")
        _add_prism(mb, 62.0, 66.0, tower_x + 0.4, 1.15, tower_x + 0.4, 1.15, "c1_tower_white", "c1_tower_white", "c1_tower_white")

        deltas = (-12, -10, -8, -6, -4, -2, 2, 4, 6, 8, 10, 12)
        for sgn in (-1.0, 1.0):
            for d in deltas:
                z_top = 72.0 - (12 - abs(d)) * 1.6
                p_top = (sgn * tower_x, 0.0, z_top)
                p_deck = deck_local(d, sgn * anchor_u, -0.3)
                _add_slanted_beam(mb, p_top, p_deck, 0.12, "c1_viaduct_steel")

    elif style == "a_frame_center":
        # 鶴見つばさ橋: 中央1面吊り逆Y字/A型白色タワー + 中央分離帯ファン斜張ケーブル
        leg_x = 14.2
        for sx in (-leg_x, leg_x):
            _add_prism(mb, -48.0, 0.0, 2.1, 2.5, 1.8, 2.1, "c1_concrete_pier", "c1_concrete_pier", "c1_concrete_pier", cx=sx)
            _add_slanted_beam(mb, (sx, 0.0, 0.0), (0.0, 0.0, 60.0), 1.45, "c1_tower_white", half_width=1.35)
        _add_prism(mb, 22.0, 25.2, 9.6, 1.15, 9.6, 1.15, "c1_tower_white", "c1_tower_white", "c1_tower_white")
        _add_prism(mb, 59.0, 79.0, 1.35, 1.60, 1.00, 1.25, "c1_tower_white", "c1_tower_white", "c1_tower_white")
        _add_prism(mb, 79.0, 81.5, 0.75, 0.75, 0.40, 0.40, "c1_tower_red", "c1_tower_red", None)

        deltas = (-12, -10, -8, -6, -4, -2, 2, 4, 6, 8, 10, 12)
        for d in deltas:
            z_top = 76.0 - (12 - abs(d)) * 1.8
            p_top = (0.0, 0.0, z_top)
            p_deck = deck_local(d, 0.0, 0.2)
            _add_slanted_beam(mb, p_top, p_deck, 0.13, "c1_viaduct_steel")

    else:
        # レインボーブリッジ (h_frame_suspension): 白色H型ツインタワー + カテナリー主ケーブル + 斜張補助ケーブル
        tower_x = max(12.2, half_w + 1.7)
        anchor_u = max(10.8, half_w + 0.3)
        for sx in (-tower_x, tower_x):
            _add_prism(mb, -48.0, 0.0, 2.0, 2.4, 1.7, 2.0, "c1_concrete_pier", "c1_concrete_pier", "c1_concrete_pier", cx=sx)
            _add_prism(mb, 0.0, 76.0, 1.35, 1.65, 1.05, 1.30, "c1_tower_white", "c1_tower_white", None, cx=sx)
            _add_prism(mb, 76.0, 78.5, 0.80, 0.80, 0.42, 0.42, "c1_tower_red", "c1_tower_red", None, cx=sx)
        _add_prism(mb, 22.0, 25.5, tower_x + 0.5, 1.20, tower_x + 0.5, 1.20, "c1_tower_white", "c1_tower_white", "c1_tower_white")
        _add_prism(mb, 66.0, 70.0, tower_x + 0.4, 1.15, tower_x + 0.4, 1.15, "c1_tower_white", "c1_tower_white", "c1_tower_white")

        mid_idx = (p_idx + other_idx) // 2
        dir_side = -1 if other_idx > p_idx else 1
        side_anchor_idx = max(0, min(n_samples - 1, p_idx + dir_side * 11))

        for sgn in (-1.0, 1.0):
            p_top_cat = (sgn * tower_x, 0.0, 74.0)
            p_mid_world = _cross_point_local(samples[mid_idx], sgn * anchor_u, 12.0)
            p_mid_local = _world_to_pylon_local(p_mid_world, origin, rh, th)

            # 主径間カテナリー主ケーブル (4分割の斜め連結ビームで滑らかな懸垂曲線を描く)
            prev_pt = p_top_cat
            for step in range(1, 5):
                f = step / 4.0
                cx_w = p_top_cat[0] * (1.0 - f) + p_mid_local[0] * f
                cy_w = p_top_cat[1] * (1.0 - f) + p_mid_local[1] * f
                # 中央(f=1)で傾き0となる放物線 (z_top -> z_mid)
                cz_w = p_mid_local[2] + (p_top_cat[2] - p_mid_local[2]) * ((1.0 - f) ** 2)
                cur_pt = (cx_w, cy_w, cz_w)
                _add_slanted_beam(mb, prev_pt, cur_pt, 0.16, "c1_viaduct_steel")
                prev_pt = cur_pt

            # 側径間バックステイ主ケーブル (2分割で主塔頂部から側径間桁端へ張る)
            p_side_world = _cross_point_local(samples[side_anchor_idx], sgn * anchor_u, -0.3)
            p_side_local = _world_to_pylon_local(p_side_world, origin, rh, th)
            mid_side = (
                0.5 * (p_top_cat[0] + p_side_local[0]),
                0.5 * (p_top_cat[1] + p_side_local[1]),
                p_side_local[2] + 0.30 * (p_top_cat[2] - p_side_local[2]),
            )
            _add_slanted_beam(mb, p_top_cat, mid_side, 0.16, "c1_viaduct_steel")
            _add_slanted_beam(mb, mid_side, p_side_local, 0.16, "c1_viaduct_steel")

            # 斜め補助ステイケーブル (独立垂直ポールはゼロ)
            for d in (-9, -6, -3, 3, 6, 9):
                z_stay = 71.0 - (9 - abs(d)) * 1.4
                p_stay_top = (sgn * tower_x, 0.0, z_stay)
                p_stay_deck = deck_local(d, sgn * anchor_u, -0.3)
                _add_slanted_beam(mb, p_stay_top, p_stay_deck, 0.10, "c1_viaduct_steel")

    return mb


def generate_prop_meshes(
    level_dir: Path,
    mesh_builder_cls: type,
    *,
    bridge_specs: list[dict[str, Any]] | None = None,
) -> None:
    """共有プロップ（街灯・中央支柱防眩板・門型標識・橋脚・長大橋主塔・ビル群・ランドマーク・地面）を生成する。"""
    props_dir = level_dir / "art" / "shapes" / "props"
    env_dir = level_dir / "art" / "shapes" / "env"

    # 1) 首都高Y字ツイン街灯 (c1_streetlight.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, -0.25, 0.35, 0.20, 0.20, 0.16, 0.16, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel")
    _add_prism(mb, 0.35, 7.2, 0.15, 0.15, 0.09, 0.09, "c1_viaduct_steel", "c1_viaduct_steel", None)
    # 左右斜め上向きY字アーム (21m道路用にワイド化)
    for sgn in (-1.0, 1.0):
        _add_prism(mb, 7.15, 7.65, 0.80, 0.07, 0.80, 0.07, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel", cx=sgn * 0.85)
        _add_prism(mb, 7.60, 8.15, 0.95, 0.07, 0.95, 0.07, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel", cx=sgn * 2.35)
        _add_prism(mb, 8.02, 8.24, 0.48, 0.22, 0.42, 0.18, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=sgn * 3.10)
        _add_prism(mb, 7.95, 8.02, 0.40, 0.17, 0.40, 0.17, "c1_lamp_emissive", None, "c1_lamp_emissive", cx=sgn * 3.10)
    write_prop_collada_dae(props_dir / "c1_streetlight.dae", "c1_streetlight", mb)

    # 2) 中央分離帯 支柱＆防眩板＆デリネータ 20mユニット (c1_median_post_unit.dae)
    mb = mesh_builder_cls()
    for py in (-6.67, 0.0, 6.67):
        # シャープな鋼製ガードレール支柱 (縁石上 v=0.22..0.88)
        for px in (-0.24, 0.24):
            _add_prism(mb, 0.22, 0.88, 0.035, 0.035, 0.035, 0.035, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=px, cy=py)
        # スリム防眩ブレード (薄型遮光板: v=0.88..1.36)
        _add_prism(mb, 0.88, 1.36, 0.015, 0.11, 0.015, 0.11, "c1_antiglare_blade", "c1_antiglare_blade", "c1_antiglare_blade", cx=0.0, cy=py)
        # オレンジ反射デリネータ (中央支柱頭)
        if abs(py) < 0.1:
            _add_prism(mb, 0.72, 0.84, 0.05, 0.04, 0.05, 0.04, "c1_delineator_orange", "c1_delineator_orange", None, cx=0.0, cy=py + 1.5)
    write_prop_collada_dae(props_dir / "c1_median_post_unit.dae", "c1_median_post_unit", mb)

    # 3) 首都高 門型案内標識ガントリー (c1_gantry_sign.dae: 21m道路対応)
    mb = mesh_builder_cls()
    # 左右トラス支柱 (外側壁外側の u = +-11.2m)
    for sx in (-11.2, 11.2):
        _add_prism(mb, -1.5, 6.9, 0.28, 0.28, 0.25, 0.25, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel", cx=sx)
    # 横断トラス梁 (上弦・下弦)
    _add_prism(mb, 6.05, 6.30, 11.45, 0.20, 11.45, 0.20, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel")
    _add_prism(mb, 6.85, 7.10, 11.45, 0.20, 11.45, 0.20, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel")
    # 首都高グリーン案内板パネル (外回り左車線側中心 cx=-5.0m と 内回り右車線側中心 cx=+5.0m)
    for sign_cx, face_dir in ((-5.0, -1.0), (5.0, 1.0)):
        _add_prism(mb, 5.2, 7.6, 3.8, 0.10, 3.8, 0.10, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel", cx=sign_cx, cy=face_dir * 0.28)
        # 視認側へ正面UV (0..1、v=0が下辺・v=1が上辺) で案内標識クワッドを貼る
        sy = face_dir * 0.40
        z0, z1 = 5.25, 7.55
        x0, x1 = sign_cx - 3.75, sign_cx + 3.75
        if face_dir < 0:
            # -Y 向き (外回り進行方向 +Y に向かう車から正面に見える面)
            mb.add_quad(
                "c1_sign_gantry",
                (x0, sy, z0), (x1, sy, z0), (x1, sy, z1), (x0, sy, z1),
                (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
                (0.0, -1.0, 0.0),
            )
        else:
            # +Y 向き (内回り進行方向 -Y に向かう車から正面に見える面)
            mb.add_quad(
                "c1_sign_gantry",
                (x1, sy, z0), (x0, sy, z0), (x0, sy, z1), (x1, sy, z1),
                (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
                (0.0, 1.0, 0.0),
            )
    write_prop_collada_dae(props_dir / "c1_gantry_sign.dae", "c1_gantry_sign", mb)

    # 4) 高架T字橋脚 (c1_viaduct_pier.dae): z=0 が桁下面
    mb = mesh_builder_cls()
    _add_prism(mb, -1.8, 0.0, 6.8, 1.10, 6.8, 1.10, "c1_concrete_pier", "c1_concrete_pier", "c1_concrete_pier")
    _add_prism(mb, -45.0, -1.8, 1.45, 1.10, 1.45, 1.10, "c1_concrete_pier", None, "c1_concrete_pier")
    write_prop_collada_dae(props_dir / "c1_viaduct_pier.dae", "c1_viaduct_pier", mb)

    # 5) ガラス張りオフィスビル (bldg_glass_01.dae: 20x20x44, 基壇+パラペット+塔屋)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 6.0, 10.4, 10.4, 10.4, 10.4, "c1_bldg_base", "c1_bldg_roof", "c1_bldg_roof", uv_scale_u=1/16, uv_scale_v=1/16)
    _add_prism(mb, 6.0, 42.0, 10.0, 10.0, 10.0, 10.0, "c1_bldg_glass", "c1_bldg_roof", None, uv_scale_u=1/28, uv_scale_v=1/28)
    _add_prism(mb, 42.0, 43.2, 10.1, 10.1, 10.1, 10.1, "c1_bldg_base", "c1_bldg_roof", None)
    _add_prism(mb, 43.2, 47.0, 4.5, 4.5, 4.5, 4.5, "c1_bldg_roof", "c1_bldg_roof", None)
    write_prop_collada_dae(props_dir / "bldg_glass_01.dae", "bldg_glass_01", mb)

    # 6) モダンコンクリート連窓オフィス (bldg_concrete_01.dae: 20x20x36)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 5.5, 10.3, 10.3, 10.3, 10.3, "c1_bldg_base", "c1_bldg_roof", "c1_bldg_roof")
    _add_prism(mb, 5.5, 34.0, 10.0, 10.0, 10.0, 10.0, "c1_bldg_concrete", "c1_bldg_roof", None, uv_scale_u=1/28, uv_scale_v=1/28)
    _add_prism(mb, 34.0, 35.0, 10.1, 10.1, 10.1, 10.1, "c1_bldg_base", "c1_bldg_roof", None)
    _add_prism(mb, 35.0, 38.5, 4.0, 4.0, 4.0, 4.0, "c1_bldg_roof", "c1_bldg_roof", None)
    write_prop_collada_dae(props_dir / "bldg_concrete_01.dae", "bldg_concrete_01", mb)

    # 7) 超高層タワー (bldg_tower_01.dae: 26x26x94, セットバック+航空障害灯)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 8.0, 13.5, 13.5, 13.5, 13.5, "c1_bldg_base", "c1_bldg_roof", "c1_bldg_roof")
    _add_prism(mb, 8.0, 58.0, 13.0, 13.0, 13.0, 13.0, "c1_bldg_glass", "c1_bldg_roof", None, uv_scale_u=1/28, uv_scale_v=1/28)
    _add_prism(mb, 58.0, 90.0, 9.2, 9.2, 9.2, 9.2, "c1_bldg_glass", "c1_bldg_roof", None, uv_scale_u=1/28, uv_scale_v=1/28)
    _add_prism(mb, 89.2, 90.2, 9.4, 9.4, 9.4, 9.4, "c1_tower_red", "c1_tower_red", "c1_tower_red")
    _add_prism(mb, 90.2, 94.5, 5.0, 5.0, 5.0, 5.0, "c1_bldg_roof", "c1_bldg_roof", None)
    _add_prism(mb, 94.5, 102.0, 0.25, 0.25, 0.12, 0.12, "c1_viaduct_steel", "c1_tower_red", None)
    write_prop_collada_dae(props_dir / "bldg_tower_01.dae", "bldg_tower_01", mb)

    # 8) 都会商業ビル (bldg_commercial_01.dae: 18x18x30, スリム縦袖看板付き)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 5.0, 9.2, 9.2, 9.2, 9.2, "c1_bldg_base", "c1_bldg_roof", "c1_bldg_roof")
    _add_prism(mb, 5.0, 29.0, 9.0, 9.0, 9.0, 9.0, "c1_bldg_concrete", "c1_bldg_roof", None, uv_scale_u=1/28, uv_scale_v=1/28)
    # 1箇所のみの控えめな縦長袖看板 (幅1.0m × 高さ11m)
    _add_prism(mb, 10.0, 21.0, 0.50, 0.28, 0.50, 0.28, "c1_bldg_neon", "c1_bldg_roof", "c1_bldg_roof", cx=7.6, cy=-9.28, side_uv_full=True)
    write_prop_collada_dae(props_dir / "bldg_commercial_01.dae", "bldg_commercial_01", mb)

    # 9) 中層マンション/オフィス (bldg_mid_01.dae: 16x16x24)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 3.5, 8.2, 8.2, 8.2, 8.2, "c1_bldg_base", "c1_bldg_roof", "c1_bldg_roof")
    _add_prism(mb, 3.5, 24.0, 8.0, 8.0, 8.0, 8.0, "c1_bldg_mid", "c1_bldg_roof", None, uv_scale_u=1/26, uv_scale_v=1/26)
    write_prop_collada_dae(props_dir / "bldg_mid_01.dae", "bldg_mid_01", mb)

    # 10) 芝公園 赤白333mランドマークタワー (c1_tokyo_landmark_tower.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 48.0, 22.0, 22.0, 14.5, 14.5, "c1_tower_red", "c1_tower_red", "c1_bldg_roof")
    _add_prism(mb, 48.0, 98.0, 14.5, 14.5, 9.8, 9.8, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 98.0, 145.0, 9.8, 9.8, 7.2, 7.2, "c1_tower_red", "c1_tower_red", None)
    _add_prism(mb, 145.0, 156.0, 12.5, 12.5, 12.5, 12.5, "c1_tunnel_light", "c1_tower_white", "c1_tower_white")
    _add_prism(mb, 156.0, 200.0, 6.6, 6.6, 4.6, 4.6, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 200.0, 245.0, 4.6, 4.6, 3.0, 3.0, "c1_tower_red", "c1_tower_red", None)
    _add_prism(mb, 245.0, 253.0, 6.2, 6.2, 6.2, 6.2, "c1_tunnel_light", "c1_tower_white", "c1_tower_white")
    _add_prism(mb, 253.0, 295.0, 2.0, 2.0, 1.1, 1.1, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 295.0, 333.0, 1.1, 1.1, 0.35, 0.35, "c1_tower_red", "c1_tower_red", None)
    write_prop_collada_dae(props_dir / "c1_tokyo_landmark_tower.dae", "c1_tokyo_landmark_tower", mb)

    # 11) 皇居・公園緑地クラスター (c1_greenery_block.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, -2.0, 11.0, 22.0, 20.0, 18.0, 16.0, "c1_greenery", "c1_greenery", "c1_greenery")
    _add_prism(mb, 4.0, 16.0, 13.0, 12.0, 9.0, 8.0, "c1_greenery", "c1_greenery", None, cx=5.0, cy=-4.0)
    _add_prism(mb, 3.0, 14.0, 11.0, 10.0, 7.5, 7.0, "c1_greenery", "c1_greenery", None, cx=-7.0, cy=5.0)
    write_prop_collada_dae(props_dir / "c1_greenery_block.dae", "c1_greenery_block", mb)

    # 12) 東京〜横浜地面プレート 50km x 50km (c1_tokyo_ground.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, -0.5, 0.0, 25000.0, 25000.0, 25000.0, 25000.0, "c1_tokyo_ground", "c1_tokyo_ground", "c1_tokyo_ground", top_uv_full=True)
    write_prop_collada_dae(env_dir / "c1_tokyo_ground.dae", "c1_tokyo_ground", mb)

    # 14) 大型斜張橋・吊橋 主塔ゲートタワー (汎用フォールバック + カスタム3橋×2基)
    mb = mesh_builder_cls()
    for sx in (-14.5, 14.5):
        _add_prism(mb, -48.0, 0.0, 2.2, 2.6, 1.9, 2.2, "c1_concrete_pier", "c1_concrete_pier", "c1_concrete_pier", cx=sx)
        _add_prism(mb, 0.0, 74.0, 1.5, 1.8, 1.05, 1.3, "c1_tower_white", "c1_tower_white", None, cx=sx)
        _add_prism(mb, 74.0, 76.5, 0.85, 0.85, 0.45, 0.45, "c1_tower_red", "c1_tower_red", None, cx=sx)
    # 上下横梁（道路クリアランス 15m以上）
    _add_prism(mb, 22.0, 25.5, 15.0, 1.3, 15.0, 1.3, "c1_tower_white", "c1_tower_white", "c1_tower_white")
    _add_prism(mb, 64.0, 68.0, 15.0, 1.2, 15.0, 1.2, "c1_tower_white", "c1_tower_white", "c1_tower_white")
    # 斜めケーブルシルエット（垂直ポール廃止）
    for sx in (-14.2, 14.2):
        for cy_deck, z_top in ((-72.0, 72.0), (-48.0, 66.0), (-24.0, 58.0), (24.0, 58.0), (48.0, 66.0), (72.0, 72.0)):
            _add_slanted_beam(mb, (sx, 0.0, z_top), (sx * 0.92, cy_deck, -0.2), 0.13, "c1_viaduct_steel")
    write_prop_collada_dae(props_dir / "c1_bridge_pylon.dae", "c1_bridge_pylon", mb)

    if bridge_specs:
        for bspec in bridge_specs:
            style = str(bspec["style"])
            bsamples = bspec["samples"]
            bhw = float(bspec["half_w"])
            pylons = bspec["pylons"]
            for pi, pentry in enumerate(pylons):
                pname = str(pentry["prop_name"])
                pidx = int(pentry["sample_idx"])
                other_p = pylons[1 - pi] if len(pylons) > 1 else pentry
                other_idx = int(other_p["sample_idx"])
                pmb = _build_custom_bridge_pylon(mesh_builder_cls, style, bsamples, pidx, other_idx, bhw)
                write_prop_collada_dae(props_dir / f"{pname}.dae", pname, pmb)

    # 15) 首都高PA 管理棟・休憩施設 (c1_pa_building.dae: 庇柱・玄関ポータル・暖色窓灯・PA看板付き)
    mb = mesh_builder_cls()
    # 基壇＋正面エントランスエプロン (+Y が駐車場・本線側正面)
    _add_prism(mb, 0.0, 0.45, 13.0, 7.2, 13.0, 7.2, "c1_bldg_base", "c1_bldg_roof", None)
    _add_prism(mb, 0.0, 0.28, 13.0, 1.5, 13.0, 1.5, "c1_bldg_base", "c1_bldg_roof", None, cy=8.4)
    # メイン棟 1F・2F躯体 + 屋上パラペット + 設備塔屋
    _add_prism(mb, 0.45, 7.3, 12.0, 5.9, 12.0, 5.9, "c1_bldg_concrete", "c1_bldg_roof", None, uv_scale_u=1/16, uv_scale_v=1/12)
    _add_prism(mb, 7.3, 7.85, 12.2, 6.1, 12.2, 6.1, "c1_bldg_base", "c1_bldg_roof", None)
    _add_prism(mb, 7.85, 9.2, 4.2, 2.6, 4.2, 2.6, "c1_bldg_roof", "c1_bldg_roof", None, cy=-1.8)
    # 正面窓帯 (2F連窓 + 1F左右店舗窓: ガラス反射 & 暖色エミッシブ)
    _add_prism(mb, 4.4, 6.4, 10.6, 0.14, 10.6, 0.14, "c1_bldg_glass", "c1_viaduct_steel", None, cy=5.95, uv_scale_u=1/14, uv_scale_v=1/8)
    for wx in (-7.5, 7.5):
        _add_prism(mb, 0.9, 3.1, 3.3, 0.14, 3.3, 0.14, "c1_bldg_glass", "c1_viaduct_steel", None, cx=wx, cy=5.95, uv_scale_u=1/10, uv_scale_v=1/6)
    # 中央PA入口ポータル（ガラス自動ドア＋暖色照明枠）
    _add_prism(mb, 0.45, 3.35, 3.0, 0.22, 3.0, 0.22, "c1_viaduct_steel", "c1_viaduct_steel", None, cy=6.05)
    _add_prism(mb, 0.55, 3.05, 2.55, 0.10, 2.55, 0.10, "c1_bldg_glass", None, None, cy=6.22, uv_scale_u=1/8, uv_scale_v=1/6)
    _add_prism(mb, 3.08, 3.30, 2.65, 0.16, 2.65, 0.16, "c1_lamp_emissive", None, "c1_lamp_emissive", cy=6.28)
    # 張出し大庇キャノピー＋4本支持柱＋庇下照明
    _add_prism(mb, 3.55, 4.05, 13.4, 2.0, 13.4, 2.0, "c1_viaduct_steel", "c1_bldg_roof", "c1_bldg_base", cy=7.45)
    for col_x in (-10.8, -3.6, 3.6, 10.8):
        _add_prism(mb, 0.28, 3.55, 0.22, 0.22, 0.20, 0.20, "c1_viaduct_steel", None, None, cx=col_x, cy=8.85)
    _add_prism(mb, 3.42, 3.55, 11.8, 0.35, 11.8, 0.35, "c1_lamp_emissive", None, "c1_lamp_emissive", cy=8.2)
    # くっきり視認できる PA サインボード (正面庇上 + 側面袖看板)
    _add_prism(mb, 4.05, 5.15, 7.6, 0.22, 7.6, 0.22, "c1_viaduct_steel", "c1_viaduct_steel", None, cy=9.25)
    mb.add_quad(
        "c1_bldg_neon",
        (-7.4, 9.48, 4.12), (7.4, 9.48, 4.12), (7.4, 9.48, 5.08), (-7.4, 9.48, 5.08),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
        (0.0, 1.0, 0.0),
    )
    write_prop_collada_dae(props_dir / "c1_pa_building.dae", "c1_pa_building", mb)

    # 16) 初台ICガレージ棟 (c1_garage_building.dae: ワイド3連サービスベイ＋高輝度キャノピー＋青白ガレージ看板)
    mb = mesh_builder_cls()
    # 基壇＋前面サービスエプロン
    _add_prism(mb, 0.0, 0.40, 14.0, 9.6, 14.0, 9.6, "c1_bldg_base", "c1_bldg_roof", None)
    _add_prism(mb, 0.0, 0.24, 14.0, 1.8, 14.0, 1.8, "c1_bldg_base", "c1_bldg_roof", None, cy=10.6)
    # ガレージ主棟 + 屋上パラペット + 空調ユニット
    _add_prism(mb, 0.40, 7.0, 13.0, 8.4, 13.0, 8.4, "c1_bldg_concrete", "c1_bldg_roof", None, uv_scale_u=1/18, uv_scale_v=1/12)
    _add_prism(mb, 7.0, 7.6, 13.4, 8.8, 13.4, 8.8, "c1_viaduct_steel", "c1_bldg_roof", "c1_bldg_base")
    _add_prism(mb, 7.6, 8.8, 3.6, 2.4, 3.6, 2.4, "c1_bldg_roof", "c1_bldg_roof", None, cx=-5.0, cy=-2.0)
    # 3連ワイドサービスベイ (各ベイ開口フレーム＋上部半開シャッター＋内部暖色バック＋天井灯)
    for bay_x in (-7.8, 0.0, 7.8):
        # 左右スチールピラスター & 上部まぐさ
        _add_prism(mb, 0.40, 4.55, 0.35, 0.35, 0.35, 0.35, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=bay_x - 3.1, cy=8.45)
        _add_prism(mb, 0.40, 4.55, 0.35, 0.35, 0.35, 0.35, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=bay_x + 3.1, cy=8.45)
        _add_prism(mb, 4.15, 4.60, 3.45, 0.38, 3.45, 0.38, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=bay_x, cy=8.45)
        # ロールアップシャッター上部 + 暖色ガラス奥行き
        _add_prism(mb, 3.05, 4.15, 2.75, 0.14, 2.75, 0.14, "c1_soundbarrier_panel", None, "c1_viaduct_steel", cx=bay_x, cy=8.32)
        _add_prism(mb, 0.40, 3.05, 2.75, 0.10, 2.75, 0.10, "c1_bldg_glass", None, None, cx=bay_x, cy=8.26, uv_scale_u=1/8, uv_scale_v=1/6)
        _add_prism(mb, 3.92, 4.12, 2.50, 0.20, 2.50, 0.20, "c1_lamp_emissive", None, "c1_lamp_emissive", cx=bay_x, cy=8.55)
    # 2階フロント観測ウィンドウ帯
    _add_prism(mb, 5.1, 6.45, 11.4, 0.14, 11.4, 0.14, "c1_bldg_glass", "c1_viaduct_steel", None, cy=8.45, uv_scale_u=1/16, uv_scale_v=1/8)
    # ワイド前庇キャノピー＋両端柱＋高輝度キャノピー照明
    _add_prism(mb, 4.65, 5.20, 13.8, 2.4, 13.8, 2.4, "c1_viaduct_steel", "c1_bldg_roof", "c1_bldg_base", cy=10.2)
    for col_x in (-12.4, -3.9, 3.9, 12.4):
        _add_prism(mb, 0.24, 4.65, 0.24, 0.24, 0.22, 0.22, "c1_viaduct_steel", None, None, cx=col_x, cy=11.8)
    _add_prism(mb, 4.48, 4.65, 12.4, 0.55, 12.4, 0.55, "c1_lamp_emissive", None, "c1_lamp_emissive", cy=10.8)
    # 本線・駐車場正面へ向けた大型青白ガレージ看板 (キャノピー上 + 屋上タワー看板)
    _add_prism(mb, 5.20, 6.45, 10.4, 0.24, 10.4, 0.24, "c1_viaduct_steel", "c1_viaduct_steel", None, cy=12.15)
    mb.add_quad(
        "c1_sign_gantry",
        (-10.2, 12.40, 5.28), (10.2, 12.40, 5.28), (10.2, 12.40, 6.38), (-10.2, 12.40, 6.38),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
        (0.0, 1.0, 0.0),
    )
    _add_prism(mb, 7.6, 9.4, 6.2, 0.26, 6.2, 0.26, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=3.5, cy=8.2)
    mb.add_quad(
        "c1_sign_gantry",
        (-2.5, 8.48, 7.68), (9.5, 8.48, 7.68), (9.5, 8.48, 9.32), (-2.5, 8.48, 9.32),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
        (0.0, 1.0, 0.0),
    )
    write_prop_collada_dae(props_dir / "c1_garage_building.dae", "c1_garage_building", mb)

    # 13) 「道路工事により通行止め」プロップキット (c1_roadwork_closed_set.dae)
    # 路肩幅(±0.45m以内・長さ8m)に縦列配置し、走行車線を塞がず分岐規制を視覚化
    mb = mesh_builder_cls()
    # カラーコーン × 6本（手前〜奥に整列）
    for cy_pos in (-3.6, -2.2, -0.8, 0.8, 2.2, 3.6):
        _add_prism(mb, 0.0, 0.04, 0.17, 0.17, 0.17, 0.17, "c1_bldg_base", "c1_bldg_base", None, cx=0.0, cy=cy_pos)
        _add_prism(mb, 0.04, 0.72, 0.14, 0.14, 0.035, 0.035, "c1_delineator_orange", "c1_tower_white", None, cx=0.0, cy=cy_pos)
    # 紅白A型バリケード × 2基
    for cy_pos in (-2.6, 2.6):
        _add_prism(mb, 0.0, 0.85, 0.06, 0.04, 0.06, 0.04, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=-0.26, cy=cy_pos)
        _add_prism(mb, 0.0, 0.85, 0.06, 0.04, 0.06, 0.04, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=0.26, cy=cy_pos)
        _add_prism(mb, 0.42, 0.82, 0.36, 0.05, 0.36, 0.05, "c1_roadwork_barricade", "c1_viaduct_steel", "c1_viaduct_steel", cx=0.0, cy=cy_pos, side_uv_full=True)
    # 工事通行止め看板スタンド (手前 y=-1.3m)
    _add_prism(mb, 0.0, 1.95, 0.04, 0.04, 0.04, 0.04, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=0.0, cy=-1.3)
    _add_prism(mb, 1.05, 2.00, 0.40, 0.03, 0.40, 0.03, "c1_roadwork_sign", "c1_viaduct_steel", "c1_viaduct_steel", cx=0.0, cy=-1.3, side_uv_full=True)
    # 大型LED電光矢印板 + 上部アンバー警告ビーコン (奥 y=+1.3m)
    _add_prism(mb, 0.0, 2.15, 0.05, 0.05, 0.05, 0.05, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=0.0, cy=1.3)
    _add_prism(mb, 1.30, 1.95, 0.44, 0.04, 0.44, 0.04, "c1_roadwork_arrow", "c1_viaduct_steel", "c1_viaduct_steel", cx=0.0, cy=1.3, side_uv_full=True)
    _add_prism(mb, 1.98, 2.22, 0.09, 0.09, 0.08, 0.08, "c1_delineator_orange", "c1_delineator_orange", None, cx=0.0, cy=1.3)
    write_prop_collada_dae(props_dir / "c1_roadwork_closed_set.dae", "c1_roadwork_closed_set", mb)

    # 14) 東京スカイツリー風 634m ランドマークタワー (c1_skytree_tower.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 90.0, 34.0, 34.0, 26.0, 26.0, "c1_tower_white", "c1_tower_white", "c1_bldg_roof")
    _add_prism(mb, 90.0, 220.0, 26.0, 26.0, 17.5, 17.5, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 220.0, 340.0, 17.5, 17.5, 12.0, 12.0, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 340.0, 362.0, 21.0, 21.0, 21.0, 21.0, "c1_bldg_glass", "c1_lamp_emissive", "c1_tower_white")
    _add_prism(mb, 362.0, 444.0, 11.5, 11.5, 9.0, 9.0, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 444.0, 458.0, 15.0, 15.0, 15.0, 15.0, "c1_bldg_neon", "c1_lamp_emissive", "c1_tower_white")
    _add_prism(mb, 458.0, 560.0, 5.5, 5.5, 3.0, 3.0, "c1_tower_white", "c1_tower_white", None)
    _add_prism(mb, 560.0, 634.0, 2.5, 2.5, 0.6, 0.6, "c1_tower_red", "c1_tower_red", "c1_tower_red")
    write_prop_collada_dae(props_dir / "c1_skytree_tower.dae", "c1_skytree_tower", mb)

    # 15) 横浜ランドマークタワー風 296m 超高層 (c1_landmark_yokohama.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 42.0, 28.0, 28.0, 26.0, 26.0, "c1_bldg_concrete", "c1_bldg_roof", None)
    _add_prism(mb, 42.0, 165.0, 25.0, 25.0, 20.0, 20.0, "c1_bldg_glass", "c1_bldg_roof", None, uv_scale_u=1/24, uv_scale_v=1/24)
    _add_prism(mb, 165.0, 275.0, 20.0, 20.0, 14.5, 14.5, "c1_bldg_concrete", "c1_bldg_roof", None, uv_scale_u=1/24, uv_scale_v=1/24)
    _add_prism(mb, 275.0, 296.0, 13.0, 13.0, 10.0, 10.0, "c1_bldg_neon", "c1_lamp_emissive", "c1_bldg_roof")
    write_prop_collada_dae(props_dir / "c1_landmark_yokohama.dae", "c1_landmark_yokohama", mb)

    # 16) 大観覧車 (c1_ferris_wheel.dae: 直径94m、中心高さ56m)
    mb = mesh_builder_cls()
    for sx_sign in (-1.0, 1.0):
        _add_slanted_beam(mb, (sx_sign * 7.5, -22.0, 0.0), (sx_sign * 5.2, 0.0, 56.0), 1.2, "c1_tower_white", half_width=1.2)
        _add_slanted_beam(mb, (sx_sign * 7.5, 22.0, 0.0), (sx_sign * 5.2, 0.0, 56.0), 1.2, "c1_tower_white", half_width=1.2)
    _add_prism(mb, 54.5, 57.5, 8.2, 1.5, 8.2, 1.5, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel")
    wheel_r = 46.0
    n_sp = 12
    for i in range(n_sp):
        a0 = 2.0 * math.pi * i / n_sp
        a1 = 2.0 * math.pi * (i + 1) / n_sp
        p0 = (0.0, wheel_r * math.cos(a0), 56.0 + wheel_r * math.sin(a0))
        p1 = (0.0, wheel_r * math.cos(a1), 56.0 + wheel_r * math.sin(a1))
        _add_slanted_beam(mb, p0, p1, 0.9, "c1_bldg_neon", half_width=1.8)
        _add_slanted_beam(mb, (0.0, 0.0, 56.0), p0, 0.35, "c1_tower_white", half_width=0.35)
    write_prop_collada_dae(props_dir / "c1_ferris_wheel.dae", "c1_ferris_wheel", mb)

    # 17) 港湾コンテナガントリークレーン (c1_port_crane.dae)
    mb = mesh_builder_cls()
    for lx in (-9.0, 9.0):
        for ly in (-10.0, 10.0):
            _add_prism(mb, 0.0, 44.0, 0.95, 0.95, 0.75, 0.75, "c1_tower_red", "c1_tower_red", "c1_tower_red", cx=lx, cy=ly)
    _add_prism(mb, 24.0, 26.2, 11.5, 11.5, 11.5, 11.5, "c1_tower_white", "c1_tower_white", "c1_tower_white")
    _add_prism(mb, 36.0, 39.0, 10.5, 36.0, 10.5, 36.0, "c1_tower_red", "c1_tower_white", "c1_tower_white", cy=12.0)
    _add_slanted_beam(mb, (-8.5, 10.0, 44.0), (0.0, 0.0, 62.0), 0.75, "c1_tower_red", half_width=0.75)
    _add_slanted_beam(mb, (8.5, 10.0, 44.0), (0.0, 0.0, 62.0), 0.75, "c1_tower_red", half_width=0.75)
    _add_slanted_beam(mb, (0.0, 0.0, 62.0), (0.0, 42.0, 38.5), 0.55, "c1_tower_white", half_width=0.55)
    _add_slanted_beam(mb, (0.0, 0.0, 62.0), (0.0, -22.0, 38.5), 0.55, "c1_tower_white", half_width=0.55)
    write_prop_collada_dae(props_dir / "c1_port_crane.dae", "c1_port_crane", mb)

    # 18) 東京湾コンテナ船 (c1_cargo_ship.dae: 長さ180m)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 4.5, 13.5, 86.0, 14.5, 92.0, "c1_tower_red", "c1_viaduct_steel", "c1_viaduct_steel")
    _add_prism(mb, 4.5, 10.5, 14.5, 92.0, 14.0, 88.0, "c1_viaduct_steel", "c1_bldg_roof", "c1_viaduct_steel")
    _add_prism(mb, 10.5, 32.0, 12.0, 10.0, 11.0, 9.0, "c1_tower_white", "c1_bldg_roof", None, cy=-64.0)
    _add_prism(mb, 24.0, 29.0, 15.0, 4.5, 15.0, 4.5, "c1_bldg_glass", "c1_bldg_roof", None, cy=-60.0)
    stack_mats = ("c1_tower_red", "c1_warehouse", "c1_sign_gantry", "c1_bldg_neon")
    for k_y in range(-3, 5):
        cy_s = k_y * 15.0 + 10.0
        for kx, x_off in enumerate((-6.5, 0.0, 6.5)):
            m_name = stack_mats[(k_y + kx) % len(stack_mats)]
            _add_prism(mb, 10.5, 18.5 + ((k_y + kx) % 3) * 3.0, 2.8, 6.2, 2.8, 6.2, m_name, m_name, None, cx=x_off, cy=cy_s)
    write_prop_collada_dae(props_dir / "c1_cargo_ship.dae", "c1_cargo_ship", mb)

    # 19) 湾岸大型物流倉庫 (c1_warehouse_bay.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 13.5, 32.0, 18.0, 32.0, 18.0, "c1_warehouse", "c1_bldg_roof", None, uv_scale_u=1/16, uv_scale_v=1/14)
    _add_prism(mb, 13.5, 15.2, 18.0, 8.0, 18.0, 8.0, "c1_viaduct_steel", "c1_bldg_roof", None)
    write_prop_collada_dae(props_dir / "c1_warehouse_bay.dae", "c1_warehouse_bay", mb)

    # 20) 街路樹・公園樹木 (c1_street_tree.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 3.6, 0.45, 0.45, 0.35, 0.35, "c1_bldg_base", None, None)
    _add_prism(mb, 3.2, 7.6, 2.8, 2.8, 3.6, 3.6, "c1_greenery", "c1_greenery", "c1_greenery")
    _add_prism(mb, 7.6, 10.5, 3.6, 3.6, 1.4, 1.4, "c1_greenery", "c1_greenery", None)
    write_prop_collada_dae(props_dir / "c1_street_tree.dae", "c1_street_tree", mb)

    # 21) 首都高LHシステム オービス門型ガントリ (c1_orbis_gantry.dae: 片側2〜3車線オーバーヘッド)
    mb = mesh_builder_cls()
    # 左路肩支持柱 (-5.2m) & 片持ちオーバーヘッド桁 (x=-5.2..+4.2, z=6.1m)
    _add_prism(mb, 0.0, 6.45, 0.24, 0.24, 0.22, 0.22, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=-5.15)
    _add_prism(mb, 5.95, 6.45, 4.9, 0.26, 4.9, 0.26, "c1_viaduct_steel", "c1_viaduct_steel", "c1_viaduct_steel", cx=-0.5)
    for cam_x in (-1.9, 1.9):
        _add_prism(mb, 5.35, 5.95, 0.28, 0.45, 0.28, 0.45, "c1_tower_white", "c1_tower_white", "c1_bldg_base", cx=cam_x, cy=0.05)
        _add_prism(mb, 5.38, 5.88, 0.24, 0.04, 0.24, 0.04, "c1_orbis_lens", "c1_viaduct_steel", "c1_viaduct_steel", cx=cam_x, cy=-0.42, side_uv_full=True)
    # 中央赤外線ストロボ発光ボックス (z=5.3..5.9)
    _add_prism(mb, 5.35, 5.90, 0.42, 0.36, 0.42, 0.36, "c1_viaduct_steel", "c1_viaduct_steel", "c1_bldg_base", cx=0.0, cy=0.0)
    _add_prism(mb, 5.40, 5.85, 0.36, 0.04, 0.36, 0.04, "c1_orbis_lens", None, None, cx=0.0, cy=-0.38, side_uv_full=True)
    write_prop_collada_dae(props_dir / "c1_orbis_gantry.dae", "c1_orbis_gantry", mb)

    # 22) オービス手前予告警告看板 (c1_orbis_warn_sign.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, 0.0, 3.85, 0.08, 0.08, 0.08, 0.08, "c1_viaduct_steel", "c1_viaduct_steel", None, cx=0.0)
    _add_prism(mb, 2.35, 3.95, 0.85, 0.05, 0.85, 0.05, "c1_orbis_warn", "c1_viaduct_steel", "c1_viaduct_steel", cx=0.0, cy=-0.04, side_uv_full=True)
    write_prop_collada_dae(props_dir / "c1_orbis_warn_sign.dae", "c1_orbis_warn_sign", mb)


def build_environment_scenery_objects(
    origin_lat: float,
    origin_lon: float,
    latlon_to_local_xy: Callable[[float, float, float, float], tuple[float, float]],
    deterministic_uuid: Callable[[str], str],
    avoid_pts_2d: list[tuple[float, float]] | None = None,
) -> list[dict[str, Any]]:
    """東京・横浜地面、スカイツリー/東京タワー/横浜ランドマーク/大観覧車、新宿・丸の内/湾岸スカイライン、港湾クレーン/貨物船を Environment 配下に生成する。"""
    objs: list[dict[str, Any]] = [
        {
            "name": "c1_tokyo_ground_plane",
            "class": "TSStatic",
            "persistentId": deterministic_uuid("env:c1_tokyo_ground_plane"),
            "__parent": "Environment",
            "position": [0, 0, -5.5],
            "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
            "scale": [1, 1, 1],
            "shapeName": "/levels/c1_loop_jp/art/shapes/env/c1_tokyo_ground.dae",
            "collisionType": "None",
            "decalType": "None",
        }
    ]

    avoid_grid: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for rx, ry in (avoid_pts_2d or ()):
        avoid_grid.setdefault((int(math.floor(rx / 40.0)), int(math.floor(ry / 40.0))), []).append((rx, ry))

    def _is_clear(bx: float, by: float, safe_r: float) -> bool:
        if not avoid_grid:
            return True
        r2 = safe_r * safe_r
        cx0, cy0 = int(math.floor(bx / 40.0)), int(math.floor(by / 40.0))
        rad_cells = max(1, int(math.ceil(safe_r / 40.0)))
        for gx in range(cx0 - rad_cells, cx0 + rad_cells + 1):
            for gy in range(cy0 - rad_cells, cy0 + rad_cells + 1):
                for rx, ry in avoid_grid.get((gx, gy), ()):
                    dx, dy = bx - rx, by - ry
                    if dx * dx + dy * dy < r2:
                        return False
        return True

    def _add_env_prop(
        name: str, shape: str, wx: float, wy: float, wz: float, yaw_deg: float,
        scale: tuple[float, float, float] = (1.0, 1.0, 1.0), safe_r: float = 0.0,
    ) -> None:
        if safe_r > 0.0 and not _is_clear(wx, wy, safe_r):
            return
        ang = math.radians(yaw_deg)
        ca, sa = round(math.cos(ang), 6), round(math.sin(ang), 6)
        objs.append({
            "name": name,
            "class": "TSStatic",
            "persistentId": deterministic_uuid(f"env:{name}"),
            "__parent": "Environment",
            "position": [round(wx, 2), round(wy, 2), round(wz, 2)],
            "rotationMatrix": [ca, -sa, 0, sa, ca, 0, 0, 0, 1],
            "scale": [round(scale[0], 3), round(scale[1], 3), round(scale[2], 3)],
            "shapeName": f"/levels/c1_loop_jp/art/shapes/props/{shape}.dae",
            "collisionType": "None",
            "decalType": "None",
        })

    # 主要ランドマーク (芝公園タワー・東京スカイツリー・横浜ランドマーク・3大観覧車)
    tx, ty = latlon_to_local_xy(35.6586, 139.7454, origin_lat, origin_lon)
    _add_env_prop("c1_tokyo_landmark_tower", "c1_tokyo_landmark_tower", tx, ty, -5.5, 0.0)
    sx, sy = latlon_to_local_xy(35.7101, 139.8107, origin_lat, origin_lon)
    _add_env_prop("c1_skytree_tower", "c1_skytree_tower", sx, sy, -5.5, 0.0, safe_r=55.0)
    yx, yy = latlon_to_local_xy(35.4549, 139.6314, origin_lat, origin_lon)
    _add_env_prop("c1_landmark_yokohama", "c1_landmark_yokohama", yx, yy, -5.5, 25.0, safe_r=48.0)

    for fw_name, flat, flon, fyaw in (
        ("c1_ferris_minatomirai", 35.4553, 139.6368, 35.0),
        ("c1_ferris_kasai", 35.6435, 139.8595, 15.0),
        ("c1_ferris_odaiba", 35.6263, 139.7824, 90.0),
    ):
        fx, fy = latlon_to_local_xy(flat, flon, origin_lat, origin_lon)
        _add_env_prop(fw_name, "c1_ferris_wheel", fx, fy, -5.5, fyaw, safe_r=45.0)

    # 都心・副都心スカイライン超高層クラスタ (西新宿・丸の内/大手町・品川・汐留/六本木・みなとみらい・お台場/有明)
    skyline_clusters = [
        ("shinjuku", 35.6896, 139.6917, 420.0, 20, (1.1, 2.2)),
        ("marunouchi", 35.6812, 139.7650, 480.0, 20, (1.0, 1.9)),
        ("roppongi_shiodome", 35.6615, 139.7350, 520.0, 18, (0.95, 1.85)),
        ("shinagawa", 35.6284, 139.7405, 450.0, 16, (0.9, 1.6)),
        ("minatomirai", 35.4570, 139.6335, 500.0, 18, (0.95, 1.75)),
        ("odaiba_ariake", 35.6290, 139.7810, 620.0, 16, (0.8, 1.45)),
    ]
    sky_shapes = ("bldg_tower_01", "bldg_glass_01", "bldg_concrete_01", "bldg_commercial_01")
    for cname, clat, clon, rad_m, cnt, z_rng in skyline_clusters:
        cx_c, cy_c = latlon_to_local_xy(clat, clon, origin_lat, origin_lon)
        for i in range(cnt):
            h = _hash_u32(i + 17, len(cname) * 31, 701)
            r_dist = 70.0 + ((h % 1000) / 1000.0) * rad_m
            ang = ((h >> 10) % 360) * math.pi / 180.0
            bx = cx_c + r_dist * math.cos(ang)
            by = cy_c + r_dist * math.sin(ang)
            shp = sky_shapes[(h >> 20) % len(sky_shapes)]
            sz = z_rng[0] + (((h >> 14) % 100) / 100.0) * (z_rng[1] - z_rng[0])
            sc_xy = 1.05 + ((h >> 6) % 5) * 0.15
            _add_env_prop(f"sky_{cname}_{i:02d}", shp, bx, by, -5.5, float((h >> 3) % 180), (sc_xy, sc_xy, sz), safe_r=44.0)

    # 港湾ガントリークレーン列＆物流倉庫群 (大井埠頭・青海埠頭・大黒埠頭・本牧埠頭)
    port_zones = [
        ("oi_terminal", 35.5950, 139.7660, 0.0, 7, 145.0, 55.0),
        ("aomi_terminal", 35.6160, 139.7765, 90.0, 6, 150.0, -55.0),
        ("daikoku_pier", 35.4580, 139.6835, 30.0, 6, 150.0, -60.0),
        ("honmoku_pier", 35.4320, 139.6690, -25.0, 6, 145.0, 60.0),
    ]
    for pz_name, plat, plon, yaw_d, count, pitch, wh_off in port_zones:
        px, py = latlon_to_local_xy(plat, plon, origin_lat, origin_lon)
        rad_yaw = math.radians(yaw_d)
        tx_dir, ty_dir = math.cos(rad_yaw), math.sin(rad_yaw)
        nx_dir, ny_dir = -ty_dir, tx_dir
        for k in range(count):
            off = (k - count * 0.5) * pitch
            gx = px + off * tx_dir
            gy = py + off * ty_dir
            _add_env_prop(f"crane_{pz_name}_{k:02d}", "c1_port_crane", gx, gy, -5.5, yaw_d, safe_r=38.0)
            if k % 2 == 0:
                wx_w = gx + wh_off * nx_dir
                wy_w = gy + wh_off * ny_dir
                _add_env_prop(f"wh_{pz_name}_{k:02d}", "c1_warehouse_bay", wx_w, wy_w, -5.5, yaw_d, (1.1, 1.1, 1.0), safe_r=46.0)

    # 東京湾・横浜港 コンテナ船 (レインボー・羽田沖・鶴見・ベイブリッジ航路沿い, 海面 z=-5.5)
    ship_coords = [
        (35.6225, 139.7565, 110.0), (35.6140, 139.7920, 145.0),
        (35.5880, 139.7860, 15.0), (35.5650, 139.8050, 20.0),
        (35.5350, 139.8120, -15.0), (35.5020, 139.7780, 45.0),
        (35.4750, 139.7260, 60.0), (35.4620, 139.6980, -70.0),
        (35.4460, 139.6850, 35.0), (35.4380, 139.6540, 80.0),
        (35.4720, 139.6620, 15.0), (35.6350, 139.8320, -30.0),
    ]
    for si, (slat, slon, syaw) in enumerate(ship_coords):
        shx, shy = latlon_to_local_xy(slat, slon, origin_lat, origin_lon)
        _add_env_prop(f"bay_ship_{si:02d}", "c1_cargo_ship", shx, shy, -5.5, syaw, safe_r=55.0)

    # 羽田空港ターミナル＆管制塔シルエット
    hx, hy = latlon_to_local_xy(35.5494, 139.7798, origin_lat, origin_lon)
    _add_env_prop("haneda_terminal_t1", "c1_warehouse_bay", hx - 160.0, hy, -5.5, 18.0, (2.6, 1.5, 1.4), safe_r=65.0)
    _add_env_prop("haneda_terminal_t2", "c1_warehouse_bay", hx + 180.0, hy - 80.0, -5.5, 18.0, (2.6, 1.5, 1.4), safe_r=65.0)
    _add_env_prop("haneda_atc_tower", "bldg_tower_01", hx, hy + 120.0, -5.5, 0.0, (0.65, 0.65, 0.95), safe_r=45.0)

    pal_cx, pal_cy = latlon_to_local_xy(35.6852, 139.7528, origin_lat, origin_lon)
    for gx in range(-520, 440, 145):
        for gy in range(-420, 580, 145):
            h = _hash_u32(gx + 1000, gy + 1000, 404)
            if h % 6 == 0:
                continue
            jx = pal_cx + gx + ((h % 51) - 25)
            jy = pal_cy + gy + (((h >> 6) % 51) - 25)
            sc = 1.6 + ((h >> 12) % 10) * 0.14
            ang = ((h >> 16) % 360) * math.pi / 180.0
            ca, sa = round(math.cos(ang), 6), round(math.sin(ang), 6)
            objs.append({
                "name": f"imperial_greenery_{gx}_{gy}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"env:green:{gx}:{gy}"),
                "__parent": "Environment",
                "position": [round(float(jx), 2), round(float(jy), 2), -5.5],
                "rotationMatrix": [ca, -sa, 0, sa, ca, 0, 0, 0, 1],
                "scale": [round(sc, 3), round(sc, 3), round(0.9 + (h % 5) * 0.12, 3)],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_greenery_block.dae",
                "collisionType": "None",
                "decalType": "None",
            })

    return objs


def build_sector_scenery_objects(
    sector_id: str,
    scene_group: str,
    samples: list[dict[str, Any]],
    seg_indices: list[int],
    cross_point: Callable[[dict[str, Any], float, float], tuple[float, float, float]],
    deterministic_uuid: Callable[[str], str],
    cp_to_sample: dict[str, int] | None = None,
    *,
    half_w: float = 10.5,
    density_mode: str = "urban",
    roadwork_specs: list[tuple[int, str, int]] | None = None,
    avoid_pts_2d: list[tuple[float, float]] | None = None,
    palace_center_xy: tuple[float, float] = (253.0, 9452.0),
    route_id: str = "",
    bridge_pylon_placements: dict[tuple[str, int], str] | None = None,
    terminal_closures: list[tuple[int, str]] | None = None,
) -> tuple[list[dict[str, Any]], dict[str, int]]:
    """セクター別の街灯・夜景PointLight・工事通行止め・中央支柱防眩板・門型案内標識・高架橋脚・長大橋主塔・沿道ビル群を構築する。"""
    objs: list[dict[str, Any]] = []
    counts = {
        "streetlights": 0,
        "median_posts": 0,
        "gantries": 0,
        "piers": 0,
        "buildings": 0,
        "roadworks": 0,
        "lights": 0,
    }
    occupied_cells: set[tuple[int, int]] = set()
    road_pts_2d = avoid_pts_2d if avoid_pts_2d is not None else [
        (samples[i]["pos"][0], samples[i]["pos"][1]) for i in range(0, len(samples), 2)
    ]
    # O(1) 近傍探索用の道路回避グリッド (40m セル)
    avoid_grid: dict[tuple[int, int], list[tuple[float, float]]] = {}
    for rx, ry in road_pts_2d:
        avoid_grid.setdefault((int(math.floor(rx / 40.0)), int(math.floor(ry / 40.0))), []).append((rx, ry))

    # 未収録路線分岐の「道路工事により通行止め」配置マップ
    roadwork_idx_map: dict[int, tuple[str, int]] = {}
    if roadwork_specs:
        for rw_idx, rw_label, rw_side in roadwork_specs:
            roadwork_idx_map[rw_idx] = (rw_label, rw_side)
    elif cp_to_sample:
        roadwork_jct_sides: dict[str, int] = {
            "edobashi_jct": 1,
            "kyobashi_jct": -1,
            "shiodome_jct": -1,
            "ichinohashi_jct": -1,
            "tanimachi_jct": -1,
            "takebashi_jct": -1,
        }
        for cp_name, side_sgn in roadwork_jct_sides.items():
            if cp_name in cp_to_sample:
                roadwork_idx_map[cp_to_sample[cp_name]] = (cp_name, side_sgn)

    terminal_closure_map: dict[int, str] = {}
    if terminal_closures:
        for tc_idx, tc_kind in terminal_closures:
            terminal_closure_map[int(tc_idx)] = str(tc_kind)

    pylon_placements = bridge_pylon_placements or {}

    is_urban = density_mode == "urban"
    med_stride = 2 if is_urban else 3
    lamp_stride = 4 if is_urban else 5
    light_stride = 8 if is_urban else 12
    gantry_stride = 60 if is_urban else 90
    pier_stride = 5 if is_urban else 6
    bldg_stride = 2 if is_urban else 4
    gantry_scale_x = round(half_w / 10.5, 4)
    pal_cx, pal_cy = palace_center_xy

    def rot_from_frame(samp: dict[str, Any]) -> list[float]:
        r, t, u = samp["R"], samp["T"], samp["U"]
        return [
            round(r[0], 6), round(r[1], 6), round(r[2], 6),
            round(t[0], 6), round(t[1], 6), round(t[2], 6),
            round(u[0], 6), round(u[1], 6), round(u[2], 6),
        ]

    bldg_catalog = [
        ("bldg_glass_01", 20.0, 20.0, 44.0),
        ("bldg_concrete_01", 20.0, 20.0, 36.0),
        ("bldg_commercial_01", 18.0, 18.0, 30.0),
        ("bldg_mid_01", 16.0, 16.0, 24.0),
        ("bldg_tower_01", 26.0, 26.0, 94.0),
        ("c1_warehouse_bay", 32.0, 18.0, 15.0),
        ("c1_street_tree", 4.0, 4.0, 10.5),
    ]

    for idx in seg_indices:
        samp = samples[idx]
        struct_type = samp["structure"]

        # 1) 中央分離帯 支柱＆防眩板ユニット
        if idx % med_stride == 0:
            mp = cross_point(samp, 0.0, 0.0)
            objs.append({
                "name": f"{sector_id}_medpost_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:medpost:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(mp[0], 4), round(mp[1], 4), round(mp[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [1, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_median_post_unit.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            counts["median_posts"] += 1

        # 2) 首都高Y字ツイン街灯 (トンネル以外、縁石上 v=0.22 に接地)
        if struct_type != "tunnel" and idx % lamp_stride == 0:
            lp = cross_point(samp, 0.0, 0.22)
            objs.append({
                "name": f"{sector_id}_lamp_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:lamp:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(lp[0], 4), round(lp[1], 4), round(lp[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [1, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_streetlight.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            counts["streetlights"] += 1

        # 2b) 夜景対応 軽量 PointLight (影なし: 街灯 / トンネルナトリウム灯)
        if struct_type != "tunnel" and idx % light_stride == 0:
            pl_pos = cross_point(samp, 0.0, 7.5)
            objs.append({
                "name": f"{sector_id}_nightlight_{idx:04d}",
                "class": "PointLight",
                "persistentId": deterministic_uuid(f"light:street:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(pl_pos[0], 4), round(pl_pos[1], 4), round(pl_pos[2], 4)],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "color": [1.0, 0.90, 0.72, 1.0],
                "brightness": 1.35,
                "radius": 42.0,
                "castShadows": False,
                "isEnabled": True,
                "priority": 2,
            })
            counts["lights"] += 1
        elif struct_type == "tunnel" and idx % 4 == 0:
            tl_pos = cross_point(samp, 0.0, 4.6)
            objs.append({
                "name": f"{sector_id}_tunlight_{idx:04d}",
                "class": "PointLight",
                "persistentId": deterministic_uuid(f"light:tunnel:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(tl_pos[0], 4), round(tl_pos[1], 4), round(tl_pos[2], 4)],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "color": [1.0, 0.62, 0.22, 1.0],
                "brightness": 1.55,
                "radius": 32.0,
                "castShadows": False,
                "isEnabled": True,
                "priority": 2,
            })
            counts["lights"] += 1

        # 2c) 未収録路線分岐の「道路工事により通行止め」キット＆アンバー警告灯
        if idx in roadwork_idx_map and struct_type != "tunnel":
            cp_name, side_sgn = roadwork_idx_map[idx]
            rw_u = side_sgn * (half_w - 0.65)
            rw_pos = cross_point(samp, rw_u, 0.0)
            objs.append({
                "name": f"{sector_id}_roadwork_{cp_name}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:roadwork:{sector_id}:{cp_name}"),
                "__parent": scene_group,
                "position": [round(rw_pos[0], 4), round(rw_pos[1], 4), round(rw_pos[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [1, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_roadwork_closed_set.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            rw_light_pos = cross_point(samp, rw_u, 2.4)
            objs.append({
                "name": f"{sector_id}_roadwork_light_{cp_name}",
                "class": "PointLight",
                "persistentId": deterministic_uuid(f"light:roadwork:{sector_id}:{cp_name}"),
                "__parent": scene_group,
                "position": [round(rw_light_pos[0], 4), round(rw_light_pos[1], 4), round(rw_light_pos[2], 4)],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "color": [1.0, 0.52, 0.04, 1.0],
                "brightness": 1.50,
                "radius": 18.0,
                "castShadows": False,
                "isEnabled": True,
                "priority": 2,
            })
            counts["roadworks"] += 1
            counts["lights"] += 1

        # 2d) 独立路線終端の全幅工事封鎖セット (roadwork_closures と重複しない終端専用)
        if idx in terminal_closure_map:
            end_kind = terminal_closure_map[idx]
            # 終端壁の手前側 (start=+4.2m, end=-4.2m) に配置して路面内に収め、進入車方向へ正対させる
            t_vec = samp["T"]
            r_vec = samp["R"]
            u_vec = samp["U"]
            inward_sgn = 1.0 if end_kind == "start" else -1.0
            face_sgn = -1.0 if end_kind == "start" else 1.0
            term_rot = [
                round(r_vec[0] * face_sgn, 6), round(r_vec[1] * face_sgn, 6), round(r_vec[2] * face_sgn, 6),
                round(t_vec[0] * face_sgn, 6), round(t_vec[1] * face_sgn, 6), round(t_vec[2] * face_sgn, 6),
                round(u_vec[0], 6), round(u_vec[1], 6), round(u_vec[2], 6),
            ]
            for lane_k, rw_u in enumerate((-5.25, 0.0, 5.25)):
                base_pt = cross_point(samp, rw_u, 0.0)
                rw_pos = (
                    base_pt[0] + inward_sgn * 4.2 * t_vec[0],
                    base_pt[1] + inward_sgn * 4.2 * t_vec[1],
                    base_pt[2] + inward_sgn * 4.2 * t_vec[2],
                )
                objs.append({
                    "name": f"{sector_id}_term_roadwork_{end_kind}_{lane_k}",
                    "class": "TSStatic",
                    "persistentId": deterministic_uuid(f"prop:term_roadwork:{sector_id}:{end_kind}:{lane_k}"),
                    "__parent": scene_group,
                    "position": [round(rw_pos[0], 4), round(rw_pos[1], 4), round(rw_pos[2], 4)],
                    "rotationMatrix": term_rot,
                    "scale": [1, 1, 1],
                    "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_roadwork_closed_set.dae",
                    "collisionType": "None",
                    "decalType": "None",
                })
                counts["roadworks"] += 1
            tl_base = cross_point(samp, 0.0, 2.4)
            tl_pos = (
                tl_base[0] + inward_sgn * 4.2 * t_vec[0],
                tl_base[1] + inward_sgn * 4.2 * t_vec[1],
                tl_base[2] + inward_sgn * 4.2 * t_vec[2],
            )
            objs.append({
                "name": f"{sector_id}_term_roadwork_light_{end_kind}",
                "class": "PointLight",
                "persistentId": deterministic_uuid(f"light:term_roadwork:{sector_id}:{end_kind}"),
                "__parent": scene_group,
                "position": [round(tl_pos[0], 4), round(tl_pos[1], 4), round(tl_pos[2], 4)],
                "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
                "color": [1.0, 0.52, 0.04, 1.0],
                "brightness": 1.65,
                "radius": 24.0,
                "castShadows": False,
                "isEnabled": True,
                "priority": 2,
            })
            counts["lights"] += 1

        # 3) 首都高 門型案内標識ガントリー (トンネル以外・道路幅比例スケール)
        if struct_type != "tunnel" and idx % gantry_stride == 25:
            gp = cross_point(samp, 0.0, 0.0)
            objs.append({
                "name": f"{sector_id}_gantry_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:gantry:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(gp[0], 4), round(gp[1], 4), round(gp[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [gantry_scale_x, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_gantry_sign.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            counts["gantries"] += 1

        # 4) 高架T字橋脚 (elevated / bridge 区間)
        if struct_type in ("elevated", "bridge") and idx % pier_stride == 0:
            pp = cross_point(samp, 0.0, -2.35)
            objs.append({
                "name": f"{sector_id}_pier_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:pier:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(pp[0], 4), round(pp[1], 4), round(pp[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [gantry_scale_x, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_viaduct_pier.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            counts["piers"] += 1

        # 4b) 長大橋カスタム主塔ゲートタワー (各橋2本、水平鉛直フレーム + scale=[1,1,1])
        pylon_prop = pylon_placements.get((route_id, idx))
        if pylon_prop:
            origin, rh, th = _pylon_plumb_frame(samp)
            pylon_rot = [
                round(rh[0], 6), round(rh[1], 6), 0,
                round(th[0], 6), round(th[1], 6), 0,
                0, 0, 1,
            ]
            objs.append({
                "name": f"{sector_id}_bpylon_{pylon_prop}_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:bpylon:{route_id}:{pylon_prop}:{idx}"),
                "__parent": scene_group,
                "position": [round(origin[0], 4), round(origin[1], 4), round(origin[2], 4)],
                "rotationMatrix": pylon_rot,
                "scale": [1, 1, 1],
                "shapeName": f"/levels/c1_loop_jp/art/shapes/props/{pylon_prop}.dae",
                "collisionType": "None",
                "decalType": "None",
            })

        # 5) 沿道都心ビル・倉庫・街路樹群 (全道路点との干渉回避・水域/皇居除外付き)
        if idx % bldg_stride == 0 and struct_type != "bridge":
            row_offsets = (36.0, 68.0, 108.0) if is_urban else (42.0, 82.0)
            for side in (-1.0, 1.0):
                for row_i, base_off in enumerate(row_offsets):
                    h = _hash_u32(idx, int(side + 2), row_i + 17)
                    if (h % 10) < (1 if is_urban else 2):
                        continue

                    lat_off = side * (base_off + (half_w - 10.5) + (h % 13))
                    bx = samp["pos"][0] + lat_off * samp["R"][0]
                    by = samp["pos"][1] + lat_off * samp["R"][1]

                    if (pal_cx - 680.0) <= bx <= (pal_cx + 560.0) and (pal_cy - 560.0) <= by <= (pal_cy + 720.0):
                        continue
                    coast_x = 1200.0 - 0.55 * by if by < 8000.0 else 1800.0 - 0.1 * (by - 8000.0)
                    if (bx > 2200.0 and by < 8200.0) or (bx > coast_x and by < 4000.0 and bx > -6800.0):
                        continue

                    cell = (int(math.floor(bx / 28.0)), int(math.floor(by / 28.0)))
                    if cell in occupied_cells:
                        continue

                    roll = (h >> 5) % 100
                    if sector_id in ("sector_01_edobashi", "sector_02_ginza_shiodome", "sector_05_tanimachi_kasumigaseki", "sector_08_kandabashi"):
                        if roll < 20 and row_i == 1:
                            b_idx = 4
                        elif roll < 35:
                            b_idx = 2
                        elif roll < 72:
                            b_idx = 0
                        else:
                            b_idx = 1
                    elif sector_id in ("sector_03_hamasakibashi", "sector_04_ichinohashi"):
                        if roll < 10 and row_i == 1:
                            b_idx = 4
                        elif roll < 45:
                            b_idx = 3
                        elif roll < 75:
                            b_idx = 1
                        else:
                            b_idx = 0
                    else:
                        if roll < 12 and row_i == 1:
                            b_idx = 4
                        elif roll < 26 and row_i == 0:
                            b_idx = 6
                        elif roll < 44 and row_i >= 1:
                            b_idx = 5
                        elif roll < 64:
                            b_idx = 0
                        elif roll < 82:
                            b_idx = 1
                        else:
                            b_idx = 3

                    b_name, bw, bd, _bh = bldg_catalog[b_idx]
                    if b_idx == 6:
                        sx = 1.1 + ((h >> 12) % 5) * 0.15
                        sy = sx
                        sz = 1.0 + ((h >> 18) % 5) * 0.15
                    else:
                        sx = 0.8 + ((h >> 12) % 7) * 0.1
                        sy = 0.8 + ((h >> 15) % 7) * 0.1
                        sz = 0.75 + ((h >> 18) % 10) * 0.08
                        if b_idx == 4:
                            sz = 0.75 + ((h >> 18) % 8) * 0.12
                        elif b_idx == 5:
                            sx = 0.75 + ((h >> 12) % 5) * 0.1
                            sy = 0.75 + ((h >> 15) % 5) * 0.1
                            sz = 0.85 + ((h >> 18) % 4) * 0.12

                    footprint_rad = 0.5 * math.hypot(bw * sx, bd * sy)
                    safe_dist = max(17.5, half_w + 6.0) + footprint_rad
                    safe_dist_sq = safe_dist * safe_dist

                    too_close = False
                    bcx, bcy = int(math.floor(bx / 40.0)), int(math.floor(by / 40.0))
                    for gx in range(bcx - 1, bcx + 2):
                        for gy in range(bcy - 1, bcy + 2):
                            for rx, ry in avoid_grid.get((gx, gy), ()):
                                dx = bx - rx
                                dy = by - ry
                                if dx * dx + dy * dy < safe_dist_sq:
                                    too_close = True
                                    break
                            if too_close:
                                break
                        if too_close:
                            break
                    if too_close:
                        continue

                    occupied_cells.add(cell)
                    r, t = samp["R"], samp["T"]
                    rl = math.hypot(r[0], r[1]) or 1.0
                    tl = math.hypot(t[0], t[1]) or 1.0
                    rxn, ryn = r[0] / rl, r[1] / rl
                    txn, tyn = t[0] / tl, t[1] / tl

                    objs.append({
                        "name": f"{sector_id}_bldg_{idx:04d}_{int(side+2)}_{row_i}",
                        "class": "TSStatic",
                        "persistentId": deterministic_uuid(f"prop:bldg:{sector_id}:{idx}:{side}:{row_i}"),
                        "__parent": scene_group,
                        "position": [round(bx, 3), round(by, 3), -5.5],
                        "rotationMatrix": [
                            round(rxn, 6), round(ryn, 6), 0,
                            round(txn, 6), round(tyn, 6), 0,
                            0, 0, 1,
                        ],
                        "scale": [round(sx, 3), round(sy, 3), round(sz, 3)],
                        "shapeName": f"/levels/c1_loop_jp/art/shapes/props/{b_name}.dae",
                        "collisionType": "None",
                        "decalType": "None",
                    })
                    counts["buildings"] += 1

    return objs, counts
