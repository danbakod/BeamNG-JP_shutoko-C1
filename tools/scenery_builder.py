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

    # 9) c1_tokyo_ground_d.png (1024x1024): 16km x 16km 東京ベースマップ
    gw, gh = 1024, 1024
    tbuf = bytearray(gw * gh * 4)
    half_span = 8000.0
    for y in range(gh):
        wy = half_span - (y / gh) * (2.0 * half_span)
        for x in range(gw):
            wx = -half_span + (x / gw) * (2.0 * half_span)
            idx = (y * gw + x) * 4
            if (wx > 2200.0 and wy < -800.0) or (wx > 1200.0 and wy < -3200.0) or (wx + (-wy) > 4800.0 and wy < -1200.0):
                n = (_hash_u32(x, y, 55) % 9) - 4
                tbuf[idx : idx + 4] = bytes((22 + n, 44 + n, 72 + n, 255))
            elif -680.0 <= wx <= 560.0 and -560.0 <= wy <= 720.0:
                moat = (
                    (abs(wx - 500.0) < 55.0 and -520.0 <= wy <= 680.0)
                    or (abs(wx + 620.0) < 55.0 and -520.0 <= wy <= 680.0)
                    or (abs(wy - 660.0) < 55.0 and -620.0 <= wx <= 520.0)
                    or (abs(wy + 500.0) < 55.0 and -620.0 <= wx <= 520.0)
                )
                if moat:
                    tbuf[idx : idx + 4] = bytes((32, 62, 86, 255))
                else:
                    n = (_hash_u32(x, y, 66) % 13) - 6
                    tbuf[idx : idx + 4] = bytes((36 + n, 64 + n, 34 + n, 255))
            else:
                grid_x = abs((wx % 120.0)) < 12.0
                grid_y = abs((wy % 120.0)) < 12.0
                n = (_hash_u32(x // 4, y // 4, 88) % 15) - 7
                if grid_x or grid_y:
                    tbuf[idx : idx + 4] = bytes((52 + n, 54 + n, 58 + n, 255))
                else:
                    tbuf[idx : idx + 4] = bytes((38 + n, 40 + n, 44 + n, 255))
    write_png_rgba(tex_dir / "c1_tokyo_ground_d.png", gw, gh, tbuf)


def generate_prop_meshes(level_dir: Path, mesh_builder_cls: type) -> None:
    """共有プロップ（街灯・中央支柱防眩板・門型標識・橋脚・ビル群・ランドマーク・地面）を生成する。"""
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

    # 12) 東京地面プレート 16km x 16km (c1_tokyo_ground.dae)
    mb = mesh_builder_cls()
    _add_prism(mb, -0.5, 0.0, 8000.0, 8000.0, 8000.0, 8000.0, "c1_tokyo_ground", "c1_tokyo_ground", "c1_tokyo_ground", top_uv_full=True)
    write_prop_collada_dae(env_dir / "c1_tokyo_ground.dae", "c1_tokyo_ground", mb)


def build_environment_scenery_objects(
    origin_lat: float,
    origin_lon: float,
    latlon_to_local_xy: Callable[[float, float, float, float], tuple[float, float]],
    deterministic_uuid: Callable[[str], str],
) -> list[dict[str, Any]]:
    """東京地面・芝公園333mランドマークタワー・皇居緑地ブロックを Environment 配下に生成する。"""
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

    tx, ty = latlon_to_local_xy(35.6586, 139.7454, origin_lat, origin_lon)
    objs.append({
        "name": "c1_tokyo_landmark_tower",
        "class": "TSStatic",
        "persistentId": deterministic_uuid("env:c1_tokyo_landmark_tower"),
        "__parent": "Environment",
        "position": [round(tx, 3), round(ty, 3), -5.5],
        "rotationMatrix": [1, 0, 0, 0, 1, 0, 0, 0, 1],
        "scale": [1, 1, 1],
        "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_tokyo_landmark_tower.dae",
        "collisionType": "None",
        "decalType": "None",
    })

    for gx in range(-520, 440, 175):
        for gy in range(-420, 580, 175):
            h = _hash_u32(gx + 1000, gy + 1000, 404)
            if h % 5 == 0:
                continue
            jx = gx + ((h % 51) - 25)
            jy = gy + (((h >> 6) % 51) - 25)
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
) -> tuple[list[dict[str, Any]], dict[str, int]]:
    """セクター別の街灯・中央支柱防眩板・門型案内標識・高架橋脚・沿道ビル群を構築する。"""
    objs: list[dict[str, Any]] = []
    counts = {"streetlights": 0, "median_posts": 0, "gantries": 0, "piers": 0, "buildings": 0}
    occupied_cells: set[tuple[int, int]] = set()
    road_pts_2d = [(samples[i]["pos"][0], samples[i]["pos"][1]) for i in range(0, len(samples), 2)]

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
    ]

    for idx in seg_indices:
        samp = samples[idx]
        struct_type = samp["structure"]

        # 1) 中央分離帯 支柱＆防眩板ユニット (20mピッチ・全区間、低い縁石上に接地)
        if idx % 2 == 0:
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

        # 2) 首都高Y字ツイン街灯 (40mピッチ、トンネル以外、縁石上 v=0.22 に接地)
        if struct_type != "tunnel" and idx % 4 == 0:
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

        # 3) 首都高 門型案内標識ガントリー (約600mおき、トンネル以外)
        if struct_type != "tunnel" and idx % 60 == 25:
            gp = cross_point(samp, 0.0, 0.0)
            objs.append({
                "name": f"{sector_id}_gantry_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:gantry:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(gp[0], 4), round(gp[1], 4), round(gp[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [1, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_gantry_sign.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            counts["gantries"] += 1

        # 4) 高架T字橋脚 (50mピッチ、elevated 区間のみ)
        if struct_type == "elevated" and idx % 5 == 0:
            pp = cross_point(samp, 0.0, -2.35)
            objs.append({
                "name": f"{sector_id}_pier_{idx:04d}",
                "class": "TSStatic",
                "persistentId": deterministic_uuid(f"prop:pier:{sector_id}:{idx}"),
                "__parent": scene_group,
                "position": [round(pp[0], 4), round(pp[1], 4), round(pp[2], 4)],
                "rotationMatrix": rot_from_frame(samp),
                "scale": [1, 1, 1],
                "shapeName": "/levels/c1_loop_jp/art/shapes/props/c1_viaduct_pier.dae",
                "collisionType": "None",
                "decalType": "None",
            })
            counts["piers"] += 1

        # 5) 沿道都心ビル群 (30mごと、左右×2列、全道路点との干渉回避付き)
        if idx % 3 == 0:
            for side in (-1.0, 1.0):
                for row_i, base_off in enumerate((37.0, 72.0)):
                    h = _hash_u32(idx, int(side + 2), row_i + 17)
                    if (h % 10) < 2:
                        continue

                    lat_off = side * (base_off + (h % 13))
                    bx = samp["pos"][0] + lat_off * samp["R"][0]
                    by = samp["pos"][1] + lat_off * samp["R"][1]

                    if -680.0 <= bx <= 560.0 and -560.0 <= by <= 720.0:
                        continue
                    if (bx > 2200.0 and by < -800.0) or (bx > 1200.0 and by < -3200.0):
                        continue

                    cell = (int(math.floor(bx / 26.0)), int(math.floor(by / 26.0)))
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
                        elif roll < 45:
                            b_idx = 0
                        elif roll < 75:
                            b_idx = 1
                        else:
                            b_idx = 3

                    b_name, bw, bd, _bh = bldg_catalog[b_idx]
                    sx = 0.8 + ((h >> 12) % 7) * 0.1
                    sy = 0.8 + ((h >> 15) % 7) * 0.1
                    sz = 0.75 + ((h >> 18) % 10) * 0.08
                    if b_idx == 4:
                        sz = 0.75 + ((h >> 18) % 8) * 0.12

                    footprint_rad = 0.5 * math.hypot(bw * sx, bd * sy)
                    safe_dist_sq = (15.5 + footprint_rad) ** 2

                    too_close = False
                    for rx, ry in road_pts_2d:
                        dx = bx - rx
                        dy = by - ry
                        if dx * dx + dy * dy < safe_dist_sq:
                            too_close = True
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
