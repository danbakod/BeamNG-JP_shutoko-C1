#!/usr/bin/env python3
"""
BeamNG.drive 首都高C1マップMOD 自動品質検証スクリプト (CI / ローカル共通)

チェック項目:
1. 必須ファイル・ライセンス・クレジット存在チェック
2. JSON / NDJSON (items.level.json) 構文, persistentId 一意性, __parent 参照整合性
3. TSStatic の collisionType チェック ("Visible Mesh" 禁止) & shapeName 実在確認
4. Collada (.dae) 構造チェック (base00 直下に start01 と Colmesh-1), ポリゴン予算,
   退化三角形チェック, Colmesh-1 法線向き整合性, マテリアル登録チェック
5. テクスチャ PNG 解像度 (<=2048px) & ファイルサイズ (<=2MB) チェック
6. 禁止ファイル拡張子 / クリーンルーム違反疑いファイル名チェック
"""

from __future__ import annotations

import json
import math
import re
import struct
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

ROOT_DIR = Path(__file__).resolve().parent.parent
LEVEL_DIR = ROOT_DIR / "levels" / "c1_loop_jp"

MAX_VISUAL_TRIS_PER_DAE = 25000
MAX_COLMESH_TRIS_PER_DAE = 8000
MAX_PROP_TRIS_PER_DAE = 5000
MAX_TEXTURE_BYTES = 2 * 1024 * 1024
MAX_TEXTURE_DIM = 2048
MIN_TRI_AREA = 1e-6

FORBIDDEN_EXTS = {".blend", ".blend1", ".blend2", ".psd", ".ai", ".max", ".fbx", ".tmp", ".bak"}
SUSPICIOUS_TOKENS = ("srp", "shutoko_revival", "assetto", "ac_track")


class ValidationReport:
    def __init__(self) -> None:
        self.errors: list[str] = []
        self.warnings: list[str] = []
        self.passes: list[str] = []

    def ok(self, msg: str) -> None:
        self.passes.append(msg)

    def warn(self, msg: str) -> None:
        self.warnings.append(msg)

    def err(self, msg: str) -> None:
        self.errors.append(msg)


def check_required_files(rep: ValidationReport) -> None:
    required = [
        ROOT_DIR / "LICENSE-CODE",
        ROOT_DIR / "LICENSE-ASSETS",
        ROOT_DIR / "CREDITS.md",
        LEVEL_DIR / "info.json",
        LEVEL_DIR / "main.materials.json",
        LEVEL_DIR / "groundModels" / "c1_guardrail.json",
        LEVEL_DIR / "map.json",
    ]
    missing = [p for p in required if not p.is_file()]
    if missing:
        for p in missing:
            rep.err(f"必須ファイルが不足しています: {p.relative_to(ROOT_DIR)}")
    else:
        rep.ok("必須ファイル・ライセンス・クレジット・map.json の存在確認 OK")


def load_materials(rep: ValidationReport) -> set[str]:
    mat_path = LEVEL_DIR / "main.materials.json"
    if not mat_path.is_file():
        return set()
    try:
        data = json.loads(mat_path.read_text(encoding="utf-8"))
    except Exception as exc:
        rep.err(f"main.materials.json の JSON パースに失敗しました: {exc}")
        return set()

    mat_names: set[str] = set()
    for key, val in data.items():
        if not isinstance(val, dict):
            continue
        mat_names.add(key)
        if "mapTo" in val:
            mat_names.add(str(val["mapTo"]))
        if val.get("version") != 1.5:
            rep.err(f"マテリアル '{key}' の version が 1.5 ではありません: {val.get('version')}")
        if not val.get("groundType"):
            rep.warn(f"マテリアル '{key}' に groundType が設定されていません")
        for stage in val.get("Stages", []):
            if isinstance(stage, dict):
                for tex_key in ("baseColorMap", "emissiveMap", "normalMap", "roughnessMap"):
                    tpath = stage.get(tex_key, "")
                    if isinstance(tpath, str) and tpath.startswith("/levels/c1_loop_jp/"):
                        rel_tex = tpath[len("/levels/c1_loop_jp/") :]
                        if not (LEVEL_DIR / rel_tex).is_file():
                            rep.err(f"マテリアル '{key}' の {tex_key} が存在しません: {tpath}")
    col_wall = data.get("c1_col_wall")
    if not isinstance(col_wall, dict):
        rep.err("main.materials.json に衝突壁用マテリアル 'c1_col_wall' が定義されていません")
    elif col_wall.get("groundType") != "C1_GUARDRAIL":
        rep.err(
            f"マテリアル 'c1_col_wall' の groundType が 'C1_GUARDRAIL' ではありません: {col_wall.get('groundType')}"
        )

    gm_path = LEVEL_DIR / "groundModels" / "c1_guardrail.json"
    if gm_path.is_file():
        try:
            gm_data = json.loads(gm_path.read_text(encoding="utf-8"))
        except Exception as exc:
            rep.err(f"groundModels/c1_guardrail.json の JSON パースに失敗しました: {exc}")
        else:
            gm = gm_data.get("C1_GUARDRAIL")
            if not isinstance(gm, dict):
                rep.err("groundModels/c1_guardrail.json に 'C1_GUARDRAIL' が定義されていません")
            else:
                sf = float(gm.get("staticFrictionCoefficient", 999.0))
                slf = float(gm.get("slidingFrictionCoefficient", 999.0))
                if sf > 0.4 or slf > 0.25:
                    rep.err(
                        f"C1_GUARDRAIL の摩擦係数が高すぎます (static={sf} <= 0.4, sliding={slf} <= 0.25)"
                    )

    rep.ok(f"main.materials.json 検証 OK ({len(data)} マテリアル定義)")
    return mat_names


def check_level_json_and_scene(rep: ValidationReport) -> tuple[dict[str, Any], dict[str, tuple[dict[str, Any], Path]]]:
    info_path = LEVEL_DIR / "info.json"
    try:
        info = json.loads(info_path.read_text(encoding="utf-8"))
    except Exception as exc:
        rep.err(f"info.json の JSON パースに失敗しました: {exc}")
        return {}, {}

    all_objects: dict[str, tuple[dict[str, Any], Path]] = {}
    persistent_ids: dict[str, Path] = {}
    ts_statics: list[tuple[dict[str, Any], Path]] = []

    item_files = sorted((LEVEL_DIR / "main").rglob("items.level.json"))
    if not item_files:
        rep.err("levels/c1_loop_jp/main 配下に items.level.json が1つも見つかりません")
        return info, {}

    for fpath in item_files:
        raw_lines = fpath.read_text(encoding="utf-8").splitlines()
        for lineno, line in enumerate(raw_lines, start=1):
            stripped = line.strip()
            if not stripped:
                continue
            try:
                obj = json.loads(stripped)
            except Exception as exc:
                rep.err(f"NDJSON パースエラー {fpath.relative_to(ROOT_DIR)}:{lineno}: {exc}")
                continue
            if not isinstance(obj, dict):
                rep.err(f"JSON オブジェクトではありません {fpath.relative_to(ROOT_DIR)}:{lineno}")
                continue

            pid = obj.get("persistentId")
            if pid:
                if pid in persistent_ids:
                    rep.err(
                        f"persistentId が重複しています ({pid}): "
                        f"{persistent_ids[pid].relative_to(ROOT_DIR)} と {fpath.relative_to(ROOT_DIR)}"
                    )
                else:
                    persistent_ids[pid] = fpath

            name = obj.get("name")
            if name:
                all_objects[name] = (obj, fpath)

            if obj.get("class") == "TSStatic":
                ts_statics.append((obj, fpath))

    # __parent 参照チェック
    for name, (obj, fpath) in all_objects.items():
        parent = obj.get("__parent")
        if name == "MissionGroup":
            continue
        if not parent:
            rep.err(f"'{name}' に __parent がありません ({fpath.relative_to(ROOT_DIR)})")
        elif parent not in all_objects:
            rep.err(f"'{name}' の __parent='{parent}' がシーン内に存在しません ({fpath.relative_to(ROOT_DIR)})")

    # info.json のスポーンポイント実在チェック
    for sp in info.get("spawnPoints", []):
        obj_name = sp.get("objectname")
        if obj_name not in all_objects:
            rep.err(f"info.json のスポーン '{obj_name}' がシーン内に存在しません")

    # TSStatic の collisionType と shapeName チェック
    for obj, fpath in ts_statics:
        ctype = obj.get("collisionType")
        if ctype == "Visible Mesh":
            rep.err(
                f"TSStatic '{obj.get('name')}' で collisionType='Visible Mesh' が使用されています "
                f"(車を食う原因となるため禁止: {fpath.relative_to(ROOT_DIR)})"
            )
        elif ctype not in ("Collision Mesh", "None"):
            rep.warn(f"TSStatic '{obj.get('name')}' の collisionType='{ctype}' を確認してください")

        shape = obj.get("shapeName", "")
        if shape.startswith("/levels/c1_loop_jp/"):
            rel_shape = shape[len("/levels/c1_loop_jp/") :]
            target = LEVEL_DIR / rel_shape
            if not target.is_file():
                rep.err(f"TSStatic '{obj.get('name')}' の shapeName が存在しません: {shape}")

    rep.ok(
        f"シーン階層・NDJSON 検証 OK ({len(item_files)} ファイル, "
        f"{len(all_objects)} オブジェクト, {len(ts_statics)} TSStatic)"
    )
    return info, all_objects


def _verify_directed_loop(rep: ValidationReport, label: str, segs: list[tuple[str, dict[str, Any]]], valid_wps: set[str]) -> None:
    if not segs:
        rep.err(f"map.json に {label} 用セグメントが見つかりません")
        return

    adj: dict[str, list[str]] = {}
    in_deg: dict[str, int] = {}
    out_deg: dict[str, int] = {}
    referenced: set[str] = set()

    for seg_name, seg in segs:
        nodes = seg.get("nodes")
        if not isinstance(nodes, list) or len(nodes) < 2:
            rep.err(f"map.json セグメント '{seg_name}' の nodes が不正です")
            continue
        if float(seg.get("drivability", 0)) <= 0:
            rep.err(f"map.json セグメント '{seg_name}' の drivability が 0 以下です")
        if seg.get("autoLanes") is not False or seg.get("lanesLeft") != 2 or seg.get("lanesRight") != 0:
            rep.err(
                f"map.json セグメント '{seg_name}' の車線設定が左側通行2車線仕様"
                "(autoLanes=false, lanesLeft=2, lanesRight=0) と一致しません"
            )
        for n in nodes:
            referenced.add(n)
            if n not in valid_wps:
                rep.err(f"map.json セグメント '{seg_name}' が未定義または無効な BeamNGWaypoint '{n}' を参照しています")
        for u, v in zip(nodes[:-1], nodes[1:]):
            adj.setdefault(u, []).append(v)
            out_deg[u] = out_deg.get(u, 0) + 1
            in_deg[v] = in_deg.get(v, 0) + 1

    dead_ends = [n for n in referenced if in_deg.get(n, 0) < 1 or out_deg.get(n, 0) < 1]
    if dead_ends:
        rep.err(f"{label} ナヴィグラフに閉じていないノードがあります: {dead_ends[:5]}")
        return

    # 先頭ノードから辿って全ノードを巡回し先頭へ戻れるか確認
    start = segs[0][1]["nodes"][0]
    visited: set[str] = set()
    curr = start
    for _ in range(len(referenced) + 1):
        visited.add(curr)
        nxts = adj.get(curr, [])
        if not nxts:
            break
        curr = nxts[0]
        if curr == start:
            break
    if curr != start or len(visited) != len(referenced):
        rep.err(
            f"{label} ナヴィグラフが単一の閉ループになっていません "
            f"(到達={len(visited)}/{len(referenced)}, 終端={curr})"
        )


def check_ai_traffic_and_beammp(
    rep: ValidationReport,
    info: dict[str, Any],
    all_objects: dict[str, tuple[dict[str, Any], Path]],
) -> None:
    # 1) BeamMP 互換レベルID・info.jsonチェック
    if not re.fullmatch(r"[a-z0-9_]+", LEVEL_DIR.name):
        rep.err(f"BeamMP 互換性エラー: レベルフォルダ名 '{LEVEL_DIR.name}' は小文字英数字とアンダースコアのみにしてください")

    # 2) 左側通行 (rightHandDrive: true) チェック
    road_rules = info.get("roadRules")
    if not isinstance(road_rules, dict) or road_rules.get("rightHandDrive") is not True:
        rep.err("info.json の roadRules.rightHandDrive が true に設定されていません（日本の左側通行に必須）")

    # 3) theLevelInfo.globalEnviromentMap チェック
    level_info_entry = all_objects.get("theLevelInfo")
    if not level_info_entry or not level_info_entry[0].get("globalEnviromentMap"):
        rep.err("theLevelInfo に globalEnviromentMap が設定されていません（車両反射エラー防止のため必須）")

    # 4) BeamNGWaypoint & map.json 閉ループ検証
    valid_wps = {
        name
        for name, (obj, _) in all_objects.items()
        if obj.get("class") == "BeamNGWaypoint" and obj.get("excludeFromMap") is not True
    }
    if not valid_wps:
        rep.err("シーン内に有効な BeamNGWaypoint が存在しません")
        return

    map_path = LEVEL_DIR / "map.json"
    if not map_path.is_file():
        return
    try:
        map_data = json.loads(map_path.read_text(encoding="utf-8"))
    except Exception as exc:
        rep.err(f"map.json の JSON パースに失敗しました: {exc}")
        return

    segments = map_data.get("segments")
    if not isinstance(segments, dict) or not segments:
        rep.err("map.json の segments が空または不正です")
        return

    outer_segs = sorted((k, v) for k, v in segments.items() if k.startswith("c1_outer_"))
    inner_segs = sorted((k, v) for k, v in segments.items() if k.startswith("c1_inner_"))
    _verify_directed_loop(rep, "外回り (Outer)", outer_segs, valid_wps)
    _verify_directed_loop(rep, "内回り (Inner)", inner_segs, valid_wps)

    rep.ok(
        f"AIトラフィック (LHT 2+2閉ループ) & BeamMP 互換性 検証 OK "
        f"({len(valid_wps)} Waypoints, {len(segments)} segments)"
    )


def _strip_ns(tag: str) -> str:
    return tag.split("}", 1)[-1] if "}" in tag else tag


def _find_child(el: ET.Element, name: str) -> ET.Element | None:
    for child in el:
        if _strip_ns(child.tag) == name:
            return child
    return None


def _find_children(el: ET.Element, name: str) -> list[ET.Element]:
    return [child for child in el if _strip_ns(child.tag) == name]


def check_collada_files(
    rep: ValidationReport,
    defined_materials: set[str],
    all_objects: dict[str, tuple[dict[str, Any], Path]],
) -> None:
    dae_files = sorted((LEVEL_DIR / "art").rglob("*.dae"))
    if not dae_files:
        rep.err("levels/c1_loop_jp/art 配下に .dae ファイルが1つも見つかりません")
        return

    shape_ctypes: dict[str, set[str]] = {}
    for obj, _ in all_objects.values():
        if obj.get("class") == "TSStatic":
            shape = str(obj.get("shapeName", ""))
            ctype = str(obj.get("collisionType", ""))
            if shape:
                shape_ctypes.setdefault(shape, set()).add(ctype)

    sector_count = 0
    prop_count = 0
    for dae in dae_files:
        rel = dae.relative_to(ROOT_DIR)
        shape_url = "/levels/c1_loop_jp/" + dae.relative_to(LEVEL_DIR).as_posix()
        ctypes = shape_ctypes.get(shape_url, set())
        is_decorative_prop = (
            ("props" in dae.parts or "env" in dae.parts)
            and "Collision Mesh" not in ctypes
        )
        if is_decorative_prop:
            prop_count += 1
        else:
            sector_count += 1
        try:
            tree = ET.parse(dae)
        except Exception as exc:
            rep.err(f"Collada XML パースエラー ({rel}): {exc}")
            continue
        root = tree.getroot()

        # geometry ID -> (positions, normals, tri_count, used_mats, degenerate_count, flipped_norm_count)
        geom_stats: dict[str, dict[str, Any]] = {}
        lib_geoms = _find_child(root, "library_geometries")
        if lib_geoms is not None:
            for geom in _find_children(lib_geoms, "geometry"):
                gid = geom.attrib.get("id", "")
                mesh = _find_child(geom, "mesh")
                if mesh is None:
                    continue

                sources: dict[str, tuple[list[float], int]] = {}
                for src in _find_children(mesh, "source"):
                    sid = src.attrib.get("id", "")
                    farr = _find_child(src, "float_array")
                    tc = _find_child(src, "technique_common")
                    acc = _find_child(tc, "accessor") if tc is not None else None
                    stride = int(acc.attrib.get("stride", "3")) if acc is not None else 3
                    vals = [float(x) for x in (farr.text or "").split()] if farr is not None else []
                    sources[f"#{sid}"] = (vals, stride)

                verts_map: dict[str, str] = {}
                verts_el = _find_child(mesh, "vertices")
                if verts_el is not None:
                    vid = f"#{verts_el.attrib.get('id', '')}"
                    for inp in _find_children(verts_el, "input"):
                        if inp.attrib.get("semantic") == "POSITION":
                            verts_map[vid] = inp.attrib.get("source", "")

                tri_total = 0
                degen_count = 0
                flipped_count = 0
                used_mats: list[str] = []

                for tri_el in _find_children(mesh, "triangles"):
                    mat_sym = tri_el.attrib.get("material", "")
                    if mat_sym:
                        used_mats.append(mat_sym)
                    inputs = _find_children(tri_el, "input")
                    stride_p = max((int(i.attrib.get("offset", "0")) for i in inputs), default=0) + 1
                    pos_src_key = None
                    pos_off = 0
                    norm_src_key = None
                    norm_off = None

                    for inp in inputs:
                        sem = inp.attrib.get("semantic")
                        off = int(inp.attrib.get("offset", "0"))
                        src_ref = inp.attrib.get("source", "")
                        if sem == "VERTEX":
                            pos_src_key = verts_map.get(src_ref, src_ref)
                            pos_off = off
                        elif sem == "POSITION":
                            pos_src_key = src_ref
                            pos_off = off
                        elif sem == "NORMAL":
                            norm_src_key = src_ref
                            norm_off = off

                    p_el = _find_child(tri_el, "p")
                    p_idx = [int(x) for x in (p_el.text or "").split()] if p_el is not None else []
                    pos_vals, pos_stride = sources.get(pos_src_key or "", ([], 3))
                    norm_vals, norm_stride = sources.get(norm_src_key or "", ([], 3)) if norm_src_key else ([], 3)

                    tri_verts = 3 * stride_p
                    n_tris = len(p_idx) // tri_verts if tri_verts > 0 else 0
                    tri_total += n_tris

                    for t in range(n_tris):
                        base = t * tri_verts
                        vi0 = p_idx[base + pos_off] * pos_stride
                        vi1 = p_idx[base + stride_p + pos_off] * pos_stride
                        vi2 = p_idx[base + 2 * stride_p + pos_off] * pos_stride
                        p0 = pos_vals[vi0 : vi0 + 3]
                        p1 = pos_vals[vi1 : vi1 + 3]
                        p2 = pos_vals[vi2 : vi2 + 3]

                        e1 = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
                        e2 = (p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2])
                        cx = e1[1] * e2[2] - e1[2] * e2[1]
                        cy = e1[2] * e2[0] - e1[0] * e2[2]
                        cz = e1[0] * e2[1] - e1[1] * e2[0]
                        area = 0.5 * math.sqrt(cx * cx + cy * cy + cz * cz)
                        if area < MIN_TRI_AREA:
                            degen_count += 1

                        if norm_off is not None and norm_vals:
                            ni0 = p_idx[base + norm_off] * norm_stride
                            nx, ny, nz = norm_vals[ni0 : ni0 + 3]
                            if cx * nx + cy * ny + cz * nz <= 0.0:
                                flipped_count += 1

                geom_stats[gid] = {
                    "tris": tri_total,
                    "degen": degen_count,
                    "flipped": flipped_count,
                    "mats": used_mats,
                }

        # シーン階層検査 (base00 -> start01 + Colmesh-1)
        lib_scenes = _find_child(root, "library_visual_scenes")
        if lib_scenes is None:
            rep.err(f"library_visual_scenes がありません ({rel})")
            continue
        vscene = _find_child(lib_scenes, "visual_scene")
        if vscene is None:
            rep.err(f"visual_scene がありません ({rel})")
            continue

        top_nodes = {n.attrib.get("name", ""): n for n in _find_children(vscene, "node")}
        if "base00" not in top_nodes:
            rep.err(f"ルートノード 'base00' が見つかりません ({rel})")
            continue

        base00 = top_nodes["base00"]
        base_children = {n.attrib.get("name", ""): n for n in _find_children(base00, "node")}
        if "start01" not in base_children:
            rep.err(f"'base00' 直下に 'start01' が見つかりません ({rel})")
            continue

        start01 = base_children["start01"]
        colmesh_node = base_children.get("Colmesh-1")
        if not is_decorative_prop and colmesh_node is None:
            rep.err(f"'base00' 直下に 'Colmesh-1' が見つかりません ({rel})")
            continue

        # start01 配下に Colmesh が誤って入っていないか確認
        def collect_geoms(node: ET.Element) -> tuple[list[str], list[str]]:
            g_urls: list[str] = []
            names: list[str] = [node.attrib.get("name", "")]
            for ig in _find_children(node, "instance_geometry"):
                url = ig.attrib.get("url", "").lstrip("#")
                if url:
                    g_urls.append(url)
            for sub in _find_children(node, "node"):
                sg, sn = collect_geoms(sub)
                g_urls.extend(sg)
                names.extend(sn)
            return g_urls, names

        vis_gids, vis_names = collect_geoms(start01)
        if any("colmesh" in n.lower() for n in vis_names):
            rep.err(f"'start01' 配下に Colmesh ノードが混入しています ({rel})")

        col_gids: list[str] = []
        if colmesh_node is not None:
            col_gids, _ = collect_geoms(colmesh_node)
            if not col_gids:
                rep.err(f"'Colmesh-1' にジオメトリがアタッチされていません ({rel})")

        vis_tris = sum(geom_stats.get(g, {}).get("tris", 0) for g in vis_gids)
        col_tris = sum(geom_stats.get(g, {}).get("tris", 0) for g in col_gids)

        vis_limit = MAX_PROP_TRIS_PER_DAE if is_decorative_prop else MAX_VISUAL_TRIS_PER_DAE
        if vis_tris > vis_limit:
            rep.err(f"Visual ポリゴン数超過 ({vis_tris} > {vis_limit}): {rel}")
        if col_tris > MAX_COLMESH_TRIS_PER_DAE:
            rep.err(f"Colmesh-1 ポリゴン数超過 ({col_tris} > {MAX_COLMESH_TRIS_PER_DAE}): {rel}")

        total_degen = sum(geom_stats.get(g, {}).get("degen", 0) for g in (vis_gids + col_gids))
        total_flipped = sum(geom_stats.get(g, {}).get("flipped", 0) for g in (vis_gids + col_gids))
        if total_degen > 0:
            rep.err(f"退化三角形が {total_degen} 個検出されました ({rel})")
        if total_flipped > 0:
            rep.err(f"法線反転三角形が {total_flipped} 個検出されました ({rel})")

        for g in vis_gids + col_gids:
            for mat_sym in geom_stats.get(g, {}).get("mats", []):
                if defined_materials and mat_sym not in defined_materials:
                    rep.err(f"未定義のマテリアル '{mat_sym}' が使用されています ({rel})")

    rep.ok(
        f"Collada (.dae) 構造・ポリゴン予算・法線・退化三角形 検証 OK "
        f"(道路セクター={sector_count}, 景観プロップ={prop_count})"
    )


def check_textures_and_forbidden_files(rep: ValidationReport) -> None:
    pngs = sorted(LEVEL_DIR.rglob("*.png"))
    for p in pngs:
        rel = p.relative_to(ROOT_DIR)
        size = p.stat().st_size
        if size > MAX_TEXTURE_BYTES:
            rep.err(f"PNG ファイルサイズ上限超過 ({size} bytes > {MAX_TEXTURE_BYTES}): {rel}")
        data = p.read_bytes()
        if len(data) < 24 or data[:8] != b"\x89PNG\r\n\x1a\n" or data[12:16] != b"IHDR":
            rep.err(f"不正な PNG ファイルです: {rel}")
            continue
        w, h = struct.unpack(">II", data[16:24])
        if w > MAX_TEXTURE_DIM or h > MAX_TEXTURE_DIM:
            rep.err(f"PNG 解像度上限超過 ({w}x{h} > {MAX_TEXTURE_DIM}): {rel}")

    for f in LEVEL_DIR.rglob("*"):
        if not f.is_file():
            continue
        rel = f.relative_to(ROOT_DIR)
        if f.suffix.lower() in FORBIDDEN_EXTS:
            rep.err(f"levels/ 配下に作業用・禁止拡張子ファイルがあります: {rel}")
        low = f.name.lower()
        for tok in SUSPICIOUS_TOKENS:
            if tok in low:
                rep.err(f"クリーンルーム規約違反の疑いがあるファイル名です ({tok}): {rel}")

    rep.ok(f"テクスチャ解像度・サイズ・禁止ファイル 検証 OK ({len(pngs)} PNG)")


def main() -> int:
    rep = ValidationReport()
    check_required_files(rep)
    mats = load_materials(rep)
    info, all_objects = check_level_json_and_scene(rep)
    check_ai_traffic_and_beammp(rep, info, all_objects)
    check_collada_files(rep, mats, all_objects)
    check_textures_and_forbidden_files(rep)

    print("=== BeamNG C1 MOD 品質検証レポート ===")
    for msg in rep.passes:
        print(f"[PASS] {msg}")
    for msg in rep.warnings:
        print(f"[WARN] {msg}")
    for msg in rep.errors:
        print(f"[FAIL] {msg}")

    print(f"結果: PASS={len(rep.passes)}, WARN={len(rep.warnings)}, FAIL={len(rep.errors)}")
    return 1 if rep.errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
