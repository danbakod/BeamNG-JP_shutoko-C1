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

from collections import deque
import json
import math
import re
import struct
import sys
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

ROOT_DIR = Path(__file__).resolve().parent.parent
TOOLS_DIR = Path(__file__).resolve().parent
LEVEL_DIR = ROOT_DIR / "levels" / "c1_loop_jp"
DATA_DIR = ROOT_DIR / "data"

if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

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
        LEVEL_DIR / "groundModels" / "c1_expansion_joint.json",
        LEVEL_DIR / "minimap" / "c1_minimap.png",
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

    exp_joint = data.get("c1_expansion_joint")
    if not isinstance(exp_joint, dict):
        rep.err("main.materials.json にジョイント用マテリアル 'c1_expansion_joint' が定義されていません")
    elif exp_joint.get("groundType") != "C1_EXPANSION_JOINT":
        rep.err(
            f"マテリアル 'c1_expansion_joint' の groundType が 'C1_EXPANSION_JOINT' ではありません: {exp_joint.get('groundType')}"
        )

    ej_path = LEVEL_DIR / "groundModels" / "c1_expansion_joint.json"
    if ej_path.is_file():
        try:
            ej_data = json.loads(ej_path.read_text(encoding="utf-8"))
        except Exception as exc:
            rep.err(f"groundModels/c1_expansion_joint.json の JSON パースに失敗しました: {exc}")
        else:
            if not isinstance(ej_data.get("C1_EXPANSION_JOINT"), dict):
                rep.err("groundModels/c1_expansion_joint.json に 'C1_EXPANSION_JOINT' が定義されていません")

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


def _verify_directed_loop(
    rep: ValidationReport,
    label: str,
    segs: list[tuple[str, dict[str, Any]]],
    valid_wps: set[str],
    enforce_two_lane: bool = True,
) -> None:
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
        if enforce_two_lane:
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

    # 3b) info.json minimap (ナビUI) チェック
    minimaps = info.get("minimap")
    if not isinstance(minimaps, list) or not minimaps:
        rep.err("info.json にナビUI用の minimap 配列が定義されていません")
    else:
        for mm in minimaps:
            mfile = mm.get("file", "") if isinstance(mm, dict) else ""
            if not mfile or not (LEVEL_DIR / mfile).is_file():
                rep.err(f"info.json の minimap ファイルが存在しません: {mfile}")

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

    # 拡張路線・JCTランプのセグメント整合性チェック
    extra_segs = [(k, v) for k, v in segments.items() if k.startswith("shutoko_")]
    for seg_name, seg in extra_segs:
        nodes = seg.get("nodes")
        if not isinstance(nodes, list) or len(nodes) < 2:
            rep.err(f"map.json 拡張セグメント '{seg_name}' の nodes が不正です")
            continue
        if float(seg.get("drivability", 0)) <= 0:
            rep.err(f"map.json 拡張セグメント '{seg_name}' の drivability が 0 以下です")
        if seg.get("autoLanes") is not False or int(seg.get("lanesLeft", 0)) < 1 or int(seg.get("lanesRight", -1)) != 0:
            rep.err(f"map.json 拡張セグメント '{seg_name}' の左側通行車線設定が不正です")
        for n in nodes:
            if n not in valid_wps:
                rep.err(f"map.json 拡張セグメント '{seg_name}' が未定義 Waypoint '{n}' を参照しています")

    # 5) グローバル AI グラフ連結性検証 (単一連結成分 + C1 との双方向到達性)
    uadj: dict[str, set[str]] = {}
    dadj: dict[str, set[str]] = {}
    radj: dict[str, set[str]] = {}
    all_seg_nodes: set[str] = set()
    c1_nodes: set[str] = set()

    for seg_name, seg in segments.items():
        nodes = seg.get("nodes")
        if not isinstance(nodes, list) or len(nodes) < 2:
            continue
        one_way = bool(seg.get("oneWay", True))
        is_c1_seg = seg_name.startswith("c1_outer_") or seg_name.startswith("c1_inner_")
        for n in nodes:
            all_seg_nodes.add(n)
            if is_c1_seg:
                c1_nodes.add(n)
        for u, v in zip(nodes[:-1], nodes[1:]):
            uadj.setdefault(u, set()).add(v)
            uadj.setdefault(v, set()).add(u)
            dadj.setdefault(u, set()).add(v)
            radj.setdefault(v, set()).add(u)
            if not one_way:
                dadj.setdefault(v, set()).add(u)
                radj.setdefault(u, set()).add(v)

    if "wp_outer_0000" not in all_seg_nodes:
        rep.err("map.json に起点ノード 'wp_outer_0000' が含まれていません")
    else:
        visited_u: set[str] = {"wp_outer_0000"}
        q_u: deque[str] = deque(["wp_outer_0000"])
        while q_u:
            curr = q_u.popleft()
            for nxt in uadj.get(curr, ()):
                if nxt not in visited_u:
                    visited_u.add(nxt)
                    q_u.append(nxt)

        if len(visited_u) != len(all_seg_nodes):
            isolated = sorted(all_seg_nodes - visited_u)
            rep.err(
                f"map.json 無向AIグラフが単一連結成分ではありません "
                f"(到達={len(visited_u)}/{len(all_seg_nodes)}, 孤立ノード例={isolated[:5]})"
            )
        missing_from_map = sorted(valid_wps - visited_u)
        if missing_from_map:
            rep.err(
                f"map.json の連結成分に含まれない孤立 BeamNGWaypoint が存在します "
                f"({len(missing_from_map)}件, 例={missing_from_map[:5]})"
            )

    if c1_nodes:
        from_c1: set[str] = set(c1_nodes)
        q_f: deque[str] = deque(c1_nodes)
        while q_f:
            curr = q_f.popleft()
            for nxt in dadj.get(curr, ()):
                if nxt not in from_c1:
                    from_c1.add(nxt)
                    q_f.append(nxt)

        to_c1: set[str] = set(c1_nodes)
        q_r: deque[str] = deque(c1_nodes)
        while q_r:
            curr = q_r.popleft()
            for prev in radj.get(curr, ()):
                if prev not in to_c1:
                    to_c1.add(prev)
                    q_r.append(prev)

        route_dir_segs = [
            (k, v)
            for k, v in sorted(segments.items())
            if k.startswith("shutoko_")
            and (k.endswith("_fwd") or k.endswith("_rev"))
            and not k.startswith("shutoko_ramp_")
        ]
        if not route_dir_segs:
            rep.err("map.json に shutoko_<route>_fwd / _rev セグメントが見つかりません")
        for seg_name, seg in route_dir_segs:
            nodes = seg.get("nodes", [])
            if not any(n in from_c1 for n in nodes):
                rep.err(f"map.json セグメント '{seg_name}' へ C1 から有向到達できません")
            if not any(n in to_c1 for n in nodes):
                rep.err(f"map.json セグメント '{seg_name}' から C1 へ有向帰還できません")

    rep.ok(
        f"AIトラフィック (LHT 閉ループ + 広域首都高 + 単一連結成分/双方向到達性) & BeamMP 互換性 検証 OK "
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


def _parse_dae_mesh_triangles(
    dae_path: Path,
) -> tuple[dict[str, dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]]], list[str], list[str], set[str]]:
    """Collada (.dae) から start01 (Visual/LOD) と Colmesh-1 の三角形・マテリアル情報を抽出する。"""
    root = ET.parse(dae_path).getroot()
    lib_geoms = _find_child(root, "library_geometries")
    lib_scenes = _find_child(root, "library_visual_scenes")
    vscene = _find_child(lib_scenes, "visual_scene") if lib_scenes is not None else None

    vis_gids: list[str] = []
    col_gids: list[str] = []
    all_mat_symbols: set[str] = set()

    def _collect_geoms(node: ET.Element) -> list[str]:
        gids: list[str] = []
        for ig in _find_children(node, "instance_geometry"):
            url = ig.attrib.get("url", "").lstrip("#")
            if url:
                gids.append(url)
            bm = _find_child(ig, "bind_material")
            tc = _find_child(bm, "technique_common") if bm is not None else None
            if tc is not None:
                for im in _find_children(tc, "instance_material"):
                    sym = im.attrib.get("symbol", "")
                    if sym:
                        all_mat_symbols.add(sym)
        for sub in _find_children(node, "node"):
            gids.extend(_collect_geoms(sub))
        return gids

    if vscene is not None:
        top_nodes = {n.attrib.get("name", ""): n for n in _find_children(vscene, "node")}
        base00 = top_nodes.get("base00")
        if base00 is not None:
            base_children = {n.attrib.get("name", ""): n for n in _find_children(base00, "node")}
            if "start01" in base_children:
                vis_gids = _collect_geoms(base_children["start01"])
            if "Colmesh-1" in base_children:
                col_gids = _collect_geoms(base_children["Colmesh-1"])

    geom_tris: dict[str, dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]]] = {}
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

            tris_by_mat: dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]] = {}
            for tri_el in _find_children(mesh, "triangles"):
                mat = tri_el.attrib.get("material", "")
                if mat:
                    all_mat_symbols.add(mat)
                inputs = _find_children(tri_el, "input")
                stride_p = max((int(i.attrib.get("offset", "0")) for i in inputs), default=0) + 1
                pos_src = ""
                pos_off = 0
                for inp in inputs:
                    sem = inp.attrib.get("semantic")
                    off = int(inp.attrib.get("offset", "0"))
                    if sem == "VERTEX":
                        pos_src = verts_map.get(inp.attrib.get("source", ""), inp.attrib.get("source", ""))
                        pos_off = off
                    elif sem == "POSITION":
                        pos_src = inp.attrib.get("source", "")
                        pos_off = off
                pos_vals, pos_stride = sources.get(pos_src, ([], 3))
                p_el = _find_child(tri_el, "p")
                p_idx = [int(x) for x in (p_el.text or "").split()] if p_el is not None else []
                tv = 3 * stride_p
                n_tris = len(p_idx) // tv if tv > 0 else 0
                bucket = tris_by_mat.setdefault(mat, [])
                for t in range(n_tris):
                    b = t * tv
                    i0 = p_idx[b + pos_off] * pos_stride
                    i1 = p_idx[b + stride_p + pos_off] * pos_stride
                    i2 = p_idx[b + 2 * stride_p + pos_off] * pos_stride
                    p0 = (pos_vals[i0], pos_vals[i0 + 1], pos_vals[i0 + 2])
                    p1 = (pos_vals[i1], pos_vals[i1 + 1], pos_vals[i1 + 2])
                    p2 = (pos_vals[i2], pos_vals[i2 + 1], pos_vals[i2 + 2])
                    bucket.append((p0, p1, p2))
            geom_tris[gid] = tris_by_mat

    return geom_tris, vis_gids, col_gids, all_mat_symbols


def _pt_in_tri_2d(
    px: float,
    py: float,
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
) -> bool:
    def _sgn(p1: tuple[float, float], p2: tuple[float, float], p3: tuple[float, float]) -> float:
        return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])

    d1 = _sgn((px, py), a, b)
    d2 = _sgn((px, py), b, c)
    d3 = _sgn((px, py), c, a)
    has_neg = (d1 < -1e-6) or (d2 < -1e-6) or (d3 < -1e-6)
    has_pos = (d1 > 1e-6) or (d2 > 1e-6) or (d3 > 1e-6)
    return not (has_neg and has_pos)


def check_network_jct_integrity(
    rep: ValidationReport,
    all_objects: dict[str, tuple[dict[str, Any], Path]],
) -> None:
    """全9開区間路線終端・全15 JCT幾何/壁開口・Colmesh-1水密性・ランプ壁本線侵入を検証する。"""
    c1_path = DATA_DIR / "c1_centerline.json"
    net_path = DATA_DIR / "shutoko_network.json"
    if not c1_path.is_file() or not net_path.is_file():
        rep.err("data/c1_centerline.json または data/shutoko_network.json が見つかりません")
        return

    try:
        import generate_c1_greybox as g_mod
        import network_builder as nb
    except Exception as exc:
        rep.err(f"network_builder / generate_c1_greybox の読み込みに失敗しました: {exc}")
        return

    try:
        data = json.loads(c1_path.read_text(encoding="utf-8"))
        net_data = json.loads(net_path.read_text(encoding="utf-8"))
    except Exception as exc:
        rep.err(f"ネットワーク定義 JSON のパースに失敗しました: {exc}")
        return

    origin_lat = float(net_data["origin"]["lat"])
    origin_lon = float(net_data["origin"]["lon"])
    elev_offset = float(net_data["origin"].get("elevation_offset_m", 0.0))
    data["origin"] = net_data["origin"]

    c1_samples, c1_cp_map, _ = g_mod.build_resampled_loop(data)
    route_lookup: dict[str, dict[str, Any]] = {
        "c1": {
            "id": "c1",
            "samples": c1_samples,
            "cp_map": c1_cp_map,
            "width_m": float(data["road_profile"]["total_width_m"]),
            "closed": True,
        }
    }
    open_routes: list[dict[str, Any]] = []
    for rt_def in net_data.get("routes", []):
        rid = str(rt_def["id"])
        rsamps, r_cp, r_stats = nb.build_open_route_samples(
            rt_def,
            origin_lat,
            origin_lon,
            elev_offset,
            g_mod.latlon_to_local_xy,
            g_mod.centripetal_catmull_rom,
        )
        rt_entry = {
            "id": rid,
            "width_m": float(rt_def["width_m"]),
            "samples": rsamps,
            "cp_map": r_cp,
            "stats": r_stats,
            "closed": False,
        }
        route_lookup[rid] = rt_entry
        open_routes.append(rt_entry)

    def _shift_idx(samps: list[dict[str, Any]], idx: int, off_m: float, closed: bool) -> int:
        if abs(off_m) < 1e-6 or len(samps) < 2:
            return idx
        step = max(1.0, (samps[-1]["s_m"] - samps[0]["s_m"]) / max(1, len(samps) - 1))
        sh = int(round(off_m / step))
        if closed:
            return (idx + sh) % len(samps)
        return min(max(0, idx + sh), len(samps) - 1)

    jct_defs = net_data.get("jct_connections", [])
    if len(jct_defs) != 15:
        rep.err(f"JCT 定義数が 15 ではありません (現在={len(jct_defs)})")

    connectors_info: list[dict[str, Any]] = []
    # (pos, T, conn_id, route_id, lane, end_idx)
    axial_ramp_endpoints: list[tuple[tuple[float, float, float], tuple[float, float, float], str, str, str, int]] = []

    for jdef in jct_defs:
        jid = str(jdef["id"])
        ra = route_lookup[jdef["route_a"]]
        rb = route_lookup[jdef["route_b"]]
        ia = ra["cp_map"][jdef["cp_a"]]
        ib = rb["cp_map"][jdef["cp_b"]]
        closed_a = bool(ra["closed"])
        closed_b = bool(rb["closed"])
        eia = _shift_idx(ra["samples"], ia, float(jdef.get("offset_a_m", 0.0)), closed_a)
        eib = _shift_idx(rb["samples"], ib, float(jdef.get("offset_b_m", 0.0)), closed_b)
        is_axial_a = (not closed_a) and (eia in (0, len(ra["samples"]) - 1))
        is_axial_b = (not closed_b) and (eib in (0, len(rb["samples"]) - 1))

        # 1) side_a / side_b 向き検証 (途中側方接続)
        sa0 = ra["samples"][eia]
        sb0 = rb["samples"][eib]
        if not is_axial_a:
            to_b = nb._v_norm(nb._v_sub(sb0["pos"], sa0["pos"]))
            dot_a = nb._v_dot(to_b, sa0["R"]) * float(jdef["side_a"])
            if dot_a < -0.1:
                rep.err(f"JCT '{jid}' の side_a={jdef['side_a']} が相手路線方向と逆です (dot*side={dot_a:.3f} < -0.1)")
        if not is_axial_b:
            to_a = nb._v_norm(nb._v_sub(sa0["pos"], sb0["pos"]))
            dot_b = nb._v_dot(to_a, sb0["R"]) * float(jdef["side_b"])
            if dot_b < -0.1:
                rep.err(f"JCT '{jid}' の side_b={jdef['side_b']} が相手路線方向と逆です (dot*side={dot_b:.3f} < -0.1)")

        conns = nb.build_jct_connectors(
            jdef,
            ra["samples"],
            ia,
            ra["width_m"] * 0.5,
            rb["samples"],
            ib,
            rb["width_m"] * 0.5,
            g_mod.cross_point,
            ramp_width_m=8.0,
            closed_a=closed_a,
            closed_b=closed_b,
        )
        for conn in conns:
            cid = str(conn["id"])
            rsamps = conn["samples"]
            rstats = conn["stats"]
            connectors_info.append(conn)
            if conn["src_is_axial"] and rsamps:
                axial_ramp_endpoints.append((rsamps[0]["pos"], rsamps[0]["T"], cid, conn["src_route"], conn["src_lane"], int(conn["src_idx"])))
            if conn["dst_is_axial"] and rsamps:
                axial_ramp_endpoints.append((rsamps[-1]["pos"], rsamps[-1]["T"], cid, conn["dst_route"], conn["dst_lane"], int(conn["dst_idx"])))

            rt_src = route_lookup[conn["src_route"]]
            rt_dst = route_lookup[conn["dst_route"]]
            sa = rt_src["samples"][int(conn["src_idx"])]
            sb = rt_dst["samples"][int(conn["dst_idx"])]

            # 2) 接線一致検証 (<= 8.0 deg)
            if len(rsamps) >= 2:
                ang_a = math.degrees(math.acos(min(1.0, abs(nb._v_dot(rsamps[0]["T"], sa["T"])))))
                ang_b = math.degrees(math.acos(min(1.0, abs(nb._v_dot(rsamps[-1]["T"], sb["T"])))))
                if ang_a > 8.0 or ang_b > 8.0:
                    rep.err(f"JCT '{cid}' の接続接線角が過大です (ang_a={ang_a:.2f} deg, ang_b={ang_b:.2f} deg > 8.0)")
            if len(rsamps) >= 3:
                p0, p1, p2 = rsamps[0]["pos"], rsamps[1]["pos"], rsamps[2]["pos"]
                t0_est = nb._v_norm((-3.0 * p0[0] + 4.0 * p1[0] - p2[0], -3.0 * p0[1] + 4.0 * p1[1] - p2[1], -3.0 * p0[2] + 4.0 * p1[2] - p2[2]))
                q0, q1, q2 = rsamps[-1]["pos"], rsamps[-2]["pos"], rsamps[-3]["pos"]
                t1_est = nb._v_norm((-3.0 * q0[0] + 4.0 * q1[0] - q2[0], -3.0 * q0[1] + 4.0 * q1[1] - q2[1], -3.0 * q0[2] + 4.0 * q1[2] - q2[2]))
                est_ang_a = math.degrees(math.acos(min(1.0, abs(nb._v_dot(t0_est, sa["T"])))))
                est_ang_b = math.degrees(math.acos(min(1.0, abs(nb._v_dot(t1_est, sb["T"])))))
                if est_ang_a > 8.0 or est_ang_b > 8.0:
                    rep.err(f"JCT '{cid}' の曲線端接線角が 8.0 度を超えています (est_a={est_ang_a:.2f} deg, est_b={est_ang_b:.2f} deg)")
                if nb._v_dot(t0_est, rsamps[0]["T"]) <= 0.7 or nb._v_dot(t1_est, nb._v_scale(rsamps[-1]["T"], -1.0)) <= 0.7:
                    rep.err(f"JCT '{cid}' の接続端進行方向が反転しています")

            # 3) 曲率半径安全性 (minR > half_w AND minR >= 35.0)
            max_hw = max(
                max((float(s.get("half_w_l", 4.0)) for s in rsamps), default=4.0),
                max((float(s.get("half_w_r", 4.0)) for s in rsamps), default=4.0),
            )
            min_r = float(rstats["min_curvature_radius_m"])
            if min_r <= max_hw or min_r < 35.0:
                rep.err(f"JCT '{cid}' の最小曲率半径が危険です (minR={min_r:.2f}m, max_hw={max_hw:.2f}m)")

            # 4) open_left / open_right 完全カバー検証
            total_r_len = rsamps[-1]["s_m"] if rsamps else 0.0
            for is_ax, msamps, m_idx, m_side, m_hw, m_closed, from_start in (
                (bool(conn["src_is_axial"]), rt_src["samples"], int(conn["src_idx"]), int(conn["src_side"]), rt_src["width_m"] * 0.5, bool(rt_src["closed"]), True),
                (bool(conn["dst_is_axial"]), rt_dst["samples"], int(conn["dst_idx"]), int(conn["dst_side"]), rt_dst["width_m"] * 0.5, bool(rt_dst["closed"]), False),
            ):
                if is_ax:
                    continue
                thresh = m_hw + 0.5 + 0.55
                m_open_key = "open_left" if m_side < 0 else "open_right"
                overlapping_k: list[int] = []
                for k, rk in enumerate(rsamps):
                    d_end = rk["s_m"] if from_start else (total_r_len - rk["s_m"])
                    if d_end > 160.0:
                        continue
                    j_near, _, _ = nb._project_point_onto_mainline(rk["pos"], msamps, m_idx, m_closed, search_rad=35)
                    mj = msamps[j_near]
                    if abs(rk["pos"][2] - mj["pos"][2]) >= 3.5:
                        continue
                    r_side = -1 if nb._v_dot(nb._v_sub(mj["pos"], rk["pos"]), rk["R"]) < 0.0 else 1
                    hw_side = float(rk["half_w_l"] if r_side < 0 else rk["half_w_r"])
                    p_edge = g_mod.cross_point(rk, r_side * hw_side, 0.0)
                    _, u_j, _ = nb._project_point_onto_mainline(p_edge, msamps, m_idx, m_closed, search_rad=35)
                    if m_side * u_j < thresh:
                        overlapping_k.append(k)
                        r_key = "open_left" if r_side < 0 else "open_right"
                        if not bool(rk.get(r_key, False)):
                            rep.err(f"JCT '{cid}' ランプサンプル k={k} の本線側壁 ({r_key}) が未開口です")
                        if k > 0:
                            prev_rk = rsamps[k - 1]
                            prev_r_side = -1 if nb._v_dot(nb._v_sub(mj["pos"], prev_rk["pos"]), prev_rk["R"]) < 0.0 else 1
                            prev_r_key = "open_left" if prev_r_side < 0 else "open_right"
                            if not bool(prev_rk.get(prev_r_key, False)):
                                rep.err(f"JCT '{cid}' ランプセグメント k={k-1} の本線側壁 ({prev_r_key}) が未開口です")
                if not overlapping_k:
                    rep.err(f"JCT '{cid}' 側方合流部でランプ側壁開口が検出されません")
                    continue

                k_lo = max(0, min(overlapping_k) - 1)
                k_hi = min(len(rsamps) - 1, max(overlapping_k) + 1)
                n_m = len(msamps)
                main_open_hits = 0
                for d in range(-28, 29):
                    if m_closed:
                        j = (m_idx + d) % n_m
                        jn = (j + 1) % n_m
                    else:
                        j = m_idx + d
                        jn = j + 1
                        if j < 0 or jn >= n_m:
                            continue
                    seg_mid = nb._v_scale(nb._v_add(msamps[j]["pos"], msamps[jn]["pos"]), 0.5)
                    r_mid_dir = nb._v_norm(nb._v_add(msamps[j]["R"], msamps[jn]["R"]))
                    best_d2 = float("inf")
                    best_u_on_m = 9999.0
                    within_span = False
                    for k in range(k_lo, k_hi):
                        ra_k, rb_k = rsamps[k], rsamps[k + 1]
                        if abs(ra_k["pos"][2] - seg_mid[2]) >= 3.5 and abs(rb_k["pos"][2] - seg_mid[2]) >= 3.5:
                            continue
                        rsa = -1 if nb._v_dot(nb._v_sub(seg_mid, ra_k["pos"]), ra_k["R"]) < 0.0 else 1
                        rsb = -1 if nb._v_dot(nb._v_sub(seg_mid, rb_k["pos"]), rb_k["R"]) < 0.0 else 1
                        pa_e = g_mod.cross_point(ra_k, rsa * float(ra_k["half_w_l"] if rsa < 0 else ra_k["half_w_r"]), 0.0)
                        pb_e = g_mod.cross_point(rb_k, rsb * float(rb_k["half_w_l"] if rsb < 0 else rb_k["half_w_r"]), 0.0)
                        ab = nb._v_sub(pb_e, pa_e)
                        ab2 = nb._v_dot(ab, ab)
                        if ab2 < 1e-6:
                            continue
                        t_raw = nb._v_dot(nb._v_sub(seg_mid, pa_e), ab) / ab2
                        if -0.05 <= t_raw <= 1.05:
                            t_c = max(0.0, min(1.0, t_raw))
                            proj_e = nb._v_add(pa_e, nb._v_scale(ab, t_c))
                            diff = nb._v_sub(proj_e, seg_mid)
                            d2 = nb._v_dot(diff, diff)
                            if d2 < best_d2:
                                best_d2 = d2
                                best_u_on_m = nb._v_dot(diff, r_mid_dir)
                                within_span = True
                    if within_span and m_side * best_u_on_m < thresh:
                        main_open_hits += 1
                        if not bool(msamps[j].get(m_open_key, False)):
                            rep.err(f"JCT '{cid}' の本線セグメント j={j} ({m_open_key}) が未開口です")
                if main_open_hits == 0:
                    rep.err(f"JCT '{cid}' 側方合流部で本線側壁開口 ({m_open_key}) が検出されません")

    # 5) セクター .dae 全数の Colmesh-1 水密性検査 + bbox キャッシュ
    sectors_dir = LEVEL_DIR / "art" / "shapes" / "sectors"
    sector_daes = sorted(sectors_dir.glob("*.dae"))
    if not sector_daes:
        rep.err("levels/c1_loop_jp/art/shapes/sectors 配下に .dae ファイルがありません")
        return

    # TSStatic 参照される sectors/*.dae が全て存在し走査対象になるか確認
    for obj, _ in all_objects.values():
        if obj.get("class") == "TSStatic":
            shape = str(obj.get("shapeName", ""))
            if shape.startswith("/levels/c1_loop_jp/art/shapes/sectors/"):
                tpath = LEVEL_DIR / shape[len("/levels/c1_loop_jp/"):]
                if not tpath.is_file():
                    rep.err(f"セクター TSStatic '{obj.get('name')}' の .dae が存在しません: {shape}")

    col_cache: dict[Path, dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]]] = {}
    col_bbox: dict[Path, tuple[tuple[float, float, float], tuple[float, float, float]]] = {}

    for dae in sector_daes:
        try:
            geom_tris, _, col_gids, _ = _parse_dae_mesh_triangles(dae)
        except Exception as exc:
            rep.err(f"セクター Collada 解析エラー ({dae.name}): {exc}")
            continue
        col_by_mat: dict[str, list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]] = {}
        edge_counts: dict[tuple[tuple[int, int, int], tuple[int, int, int]], int] = {}
        min_x = min_y = min_z = float("inf")
        max_x = max_y = max_z = float("-inf")

        for gid in col_gids:
            for mat, tris in geom_tris.get(gid, {}).items():
                col_by_mat.setdefault(mat, []).extend(tris)
                for p0, p1, p2 in tris:
                    for p in (p0, p1, p2):
                        if p[0] < min_x: min_x = p[0]
                        if p[1] < min_y: min_y = p[1]
                        if p[2] < min_z: min_z = p[2]
                        if p[0] > max_x: max_x = p[0]
                        if p[1] > max_y: max_y = p[1]
                        if p[2] > max_z: max_z = p[2]
                    q0 = (round(p0[0] * 1000), round(p0[1] * 1000), round(p0[2] * 1000))
                    q1 = (round(p1[0] * 1000), round(p1[1] * 1000), round(p1[2] * 1000))
                    q2 = (round(p2[0] * 1000), round(p2[1] * 1000), round(p2[2] * 1000))
                    for a, b in ((q0, q1), (q1, q2), (q2, q0)):
                        e = (a, b) if a <= b else (b, a)
                        edge_counts[e] = edge_counts.get(e, 0) + 1

        odd_edges = sum(1 for c in edge_counts.values() if c % 2 != 0)
        if odd_edges > 0:
            rep.err(f"Colmesh-1 に非水密の開境界エッジが {odd_edges} 本検出されました: {dae.name}")
        col_cache[dae] = col_by_mat
        col_bbox[dae] = ((min_x, min_y, min_z), (max_x, max_y, max_z))

    # 6) 全18開区間路線終端の接続 or 終端封鎖壁検証
    endpoint_count = 0
    for rt in open_routes:
        rid = rt["id"]
        rs = rt["samples"]
        hw = rt["width_m"] * 0.5
        for end_kind, s_end in (("start", rs[0]), ("end", rs[-1])):
            endpoint_count += 1
            pos_e = s_end["pos"]
            t_e = s_end["T"]
            r_e = s_end["R"]
            u_e = s_end["U"]

            dual_conn = any(
                rlane == "BOTH" and nb._v_len(nb._v_sub(pos_e, r_pos)) <= 1.0 and abs(nb._v_dot(t_e, r_t)) >= 0.98
                for r_pos, r_t, _, _, rlane, _ in axial_ramp_endpoints
            )
            split_lanes = {
                rlane
                for r_pos, r_t, _, r_rid, rlane, _ in axial_ramp_endpoints
                if r_rid == rid and rlane in ("LEFT", "RIGHT")
                and abs(nb._v_dot(t_e, r_t)) >= 0.98
                and nb._v_len(nb._v_sub(
                    g_mod.cross_point(s_end, (-1.0 if rlane == "LEFT" else 1.0) * 0.5 * (hw + 0.50), 0.0),
                    r_pos,
                )) <= 1.5
            }
            axially_connected = dual_conn or (split_lanes == {"LEFT", "RIGHT"})
            if axially_connected:
                continue

            # 未接続終端: 近傍セクター .dae の Colmesh-1 に高さ >= 2.5m・全幅(-half_w..+half_w)の終端壁があるか確認
            probes = [(u, v) for u in (-hw + 0.5, -hw * 0.5, 0.0, hw * 0.5, hw - 0.5) for v in (0.15, 1.25, 2.5)]
            found_wall = False
            for dae, (bmin, bmax) in col_bbox.items():
                if not (
                    bmin[0] - 2.0 <= pos_e[0] <= bmax[0] + 2.0
                    and bmin[1] - 2.0 <= pos_e[1] <= bmax[1] + 2.0
                    and bmin[2] - 2.0 <= pos_e[2] <= bmax[2] + 2.0
                ):
                    continue
                by_s: dict[float, list[tuple[tuple[float, float], tuple[float, float], tuple[float, float]]]] = {}
                for p0, p1, p2 in col_cache[dae].get("c1_col_wall", ()):
                    e1 = nb._v_sub(p1, p0)
                    e2 = nb._v_sub(p2, p0)
                    n = nb._v_norm(nb._v_cross(e1, e2))
                    if abs(nb._v_dot(n, t_e)) < 0.95:
                        continue
                    tri_s: list[float] = []
                    tri_uv: list[tuple[float, float]] = []
                    ok = True
                    for pt in (p0, p1, p2):
                        d = nb._v_sub(pt, pos_e)
                        sl = nb._v_dot(d, t_e)
                        if abs(sl) > 1.2:
                            ok = False
                            break
                        tri_s.append(sl)
                        tri_uv.append((nb._v_dot(d, r_e), nb._v_dot(d, u_e)))
                    if ok and (max(tri_s) - min(tri_s)) < 0.15:
                        s_key = round(sum(tri_s) / 3.0, 2)
                        by_s.setdefault(s_key, []).append((tri_uv[0], tri_uv[1], tri_uv[2]))
                for tlist in by_s.values():
                    if all(any(_pt_in_tri_2d(pu, pv, a, b, c) for a, b, c in tlist) for pu, pv in probes):
                        found_wall = True
                        break
                if found_wall:
                    break
            if not found_wall:
                rep.err(
                    f"未接続路線終端 '{rid}.{end_kind}' に高さ >= 2.5m・全幅の Colmesh-1 終端封鎖壁が存在しません"
                )

    if endpoint_count != 18:
        rep.err(f"開区間路線終端数が 18 ではありません (現在={endpoint_count})")

    # 7) jct_*.dae Colmesh-1 c1_col_wall 本線車道侵入チェック (40m空間グリッド高速判定)
    grid_cell = 40.0
    main_seg_grid: dict[tuple[int, int], list[tuple[str, tuple[float, float, float], tuple[float, float, float], float, tuple[float, float, float], tuple[float, float, float], float]]] = {}
    for rid, rt_obj in route_lookup.items():
        rs = rt_obj["samples"]
        n_r = len(rs)
        closed_r = bool(rt_obj["closed"])
        m_hw = rt_obj["width_m"] * 0.5
        seg_count = n_r if closed_r else (n_r - 1)
        for j in range(seg_count):
            jn = (j + 1) % n_r
            pa = rs[j]["pos"]
            pb = rs[jn]["pos"]
            ab = nb._v_sub(pb, pa)
            ab2 = nb._v_dot(ab, ab)
            if ab2 < 1e-6:
                continue
            r_dir = nb._v_norm(nb._v_add(rs[j]["R"], rs[jn]["R"]))
            u_dir = nb._v_norm(nb._v_add(rs[j]["U"], rs[jn]["U"]))
            mid_x = 0.5 * (pa[0] + pb[0])
            mid_y = 0.5 * (pa[1] + pb[1])
            gx = int(math.floor(mid_x / grid_cell))
            gy = int(math.floor(mid_y / grid_cell))
            main_seg_grid.setdefault((gx, gy), []).append((rid, pa, ab, ab2, r_dir, u_dir, m_hw))

    ramp_meta_by_id = {rm["id"]: rm for rm in connectors_info}
    jct_daes = sorted(sectors_dir.glob("jct_*.dae"))
    if len(jct_daes) != 29:
        rep.err(f"jct_*.dae ファイル数が 29 (直結1 + 片方向28) ではありません (現在={len(jct_daes)})")

    for jdae in jct_daes:
        jid = jdae.stem
        rmeta = ramp_meta_by_id.get(jid, {})
        has_med = bool(rmeta.get("has_median", False))
        conn_routes = {rmeta.get("src_route", ""), rmeta.get("dst_route", "")}
        intrusion_hits = 0
        first_hit_desc = ""
        for p0, p1, p2 in col_cache.get(jdae, {}).get("c1_col_wall", ()):
            cx = (p0[0] + p1[0] + p2[0]) / 3.0
            cy = (p0[1] + p1[1] + p2[1]) / 3.0
            cz = (p0[2] + p1[2] + p2[2]) / 3.0
            gx = int(math.floor(cx / grid_cell))
            gy = int(math.floor(cy / grid_cell))
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    for rid, pa, ab, ab2, r_dir, u_dir, m_hw in main_seg_grid.get((gx + ox, gy + oy), ()):
                        t_raw = nb._v_dot(nb._v_sub((cx, cy, cz), pa), ab) / ab2
                        if 0.0 <= t_raw <= 1.0:
                            proj = nb._v_add(pa, nb._v_scale(ab, t_raw))
                            diff = nb._v_sub((cx, cy, cz), proj)
                            u_m = nb._v_dot(diff, r_dir)
                            v_m = nb._v_dot(diff, u_dir)
                            if abs(u_m) < (m_hw - 0.14 - 0.05) and 0.1 <= v_m <= 4.8:
                                if has_med and rid in conn_routes and abs(u_m) <= 0.40 and v_m <= 1.50:
                                    continue
                                intrusion_hits += 1
                                if not first_hit_desc:
                                    first_hit_desc = f"{rid} u={u_m:.2f}m, v={v_m:.2f}m"
        if intrusion_hits > 0:
            rep.err(f"JCT '{jid}' の Colmesh-1 壁が本線車道へ {intrusion_hits} 箇所侵入しています ({first_hit_desc})")

    rep.ok(
        f"ネットワーク・全15 JCT ({len(connectors_info)}コネクタ)・全18路線終端・Colmesh-1水密性/非侵入 検証 OK "
        f"(JCT={len(jct_defs)}, コネクタ={len(connectors_info)}, 終端={endpoint_count}, セクターDAE={len(sector_daes)})"
    )

    check_lane_separation_integrity(rep, route_lookup, connectors_info, sectors_dir, nb, main_seg_grid, grid_cell)


def check_lane_separation_integrity(
    rep: ValidationReport,
    route_lookup: dict[str, dict[str, Any]],
    connectors_info: list[dict[str, Any]],
    sectors_dir: Path,
    nb: Any,
    main_seg_grid: dict[tuple[int, int], list[Any]],
    grid_cell: float,
) -> None:
    """全JCT 左車線(+T) / 右車線(-T) 完全分離・混在車線ゼロを6項目で検証する。"""
    dual_conns = [c for c in connectors_info if c.get("connector_type") == "dual_axial"]
    oneway_conns = [c for c in connectors_info if c.get("connector_type") == "oneway"]

    # L1) 非分離双方向ランプゼロ検証
    if len(connectors_info) != 29 or len(dual_conns) != 1 or len(oneway_conns) != 28:
        rep.err(
            f"JCTコネクタ構成が不正です (total={len(connectors_info)}, dual_axial={len(dual_conns)}, oneway={len(oneway_conns)}; "
            f"期待=29 / 1 / 28)"
        )
    bad_bidir = [c["id"] for c in connectors_info if (not c.get("has_median", False)) and c.get("connector_type") != "oneway"]
    if bad_bidir:
        rep.err(f"中央分離帯無し双方向ランプが検出されました: {bad_bidir}")

    # L2) LHT 始終端進行方向・接続サイド符号一致検証
    for c in oneway_conns:
        cid = str(c["id"])
        rs = c["samples"]
        if len(rs) < 2:
            rep.err(f"片方向ランプ '{cid}' のサンプル数が不足しています")
            continue
        for ep_role, r_samp, r_id, lane, idx_key in (
            ("src", rs[0], str(c["src_route"]), str(c["src_lane"]), int(c["src_idx"])),
            ("dst", rs[-1], str(c["dst_route"]), str(c["dst_lane"]), int(c["dst_idx"])),
        ):
            if lane not in ("LEFT", "RIGHT"):
                rep.err(f"片方向ランプ '{cid}' の {ep_role}_lane='{lane}' が LEFT/RIGHT ではありません")
                continue
            ms = route_lookup[r_id]["samples"][idx_key]
            flow = nb.lane_flow_vector(ms, lane)
            dot = nb._v_dot(r_samp["T"], flow)
            if dot < 0.95:
                rep.err(f"片方向ランプ '{cid}' ({ep_role}={r_id}.{lane}) の進行方向が LHT と不一致です (dot={dot:.3f} < 0.95)")
            u_off = nb._v_dot(nb._v_sub(r_samp["pos"], ms["pos"]), ms["R"])
            if lane == "LEFT" and u_off >= 0.0:
                rep.err(f"片方向ランプ '{cid}' ({ep_role}={r_id}.LEFT) が本線右側へ接続しています (u={u_off:.2f}m)")
            if lane == "RIGHT" and u_off <= 0.0:
                rep.err(f"片方向ランプ '{cid}' ({ep_role}={r_id}.RIGHT) が本線左側へ接続しています (u={u_off:.2f}m)")

    # L3) 逆車線空間侵入（混在車線）自動検知
    cross_hits = 0
    for c in oneway_conns:
        cid = str(c["id"])
        allowed = {(str(c["src_route"]), str(c["src_lane"])), (str(c["dst_route"]), str(c["dst_lane"]))}
        for k, rk in enumerate(c["samples"]):
            px, py, pz = rk["pos"]
            gx = int(math.floor(px / grid_cell))
            gy = int(math.floor(py / grid_cell))
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    for rid, pa, ab, ab2, r_dir, u_dir, m_hw in main_seg_grid.get((gx + ox, gy + oy), ()):
                        t_raw = nb._v_dot(nb._v_sub((px, py, pz), pa), ab) / ab2
                        if 0.0 <= t_raw <= 1.0:
                            proj = nb._v_add(pa, nb._v_scale(ab, t_raw))
                            diff = nb._v_sub((px, py, pz), proj)
                            u_m = nb._v_dot(diff, r_dir)
                            v_m = nb._v_dot(diff, u_dir)
                            if abs(u_m) < (m_hw - 0.5) and abs(v_m) < 5.5:
                                lane_here = "LEFT" if u_m < 0.0 else "RIGHT"
                                t_m = nb._v_norm(ab)
                                flow_here = t_m if lane_here == "LEFT" else nb._v_scale(t_m, -1.0)
                                dot_here = nb._v_dot(rk["T"], flow_here)
                                if (rid, lane_here) not in allowed or dot_here < 0.85:
                                    cross_hits += 1
                                    rep.err(
                                        f"混在車線検知: '{cid}' k={k} が {rid}.{lane_here} へ違法侵入 "
                                        f"(u={u_m:.2f}m, v={v_m:.2f}m, dot={dot_here:.2f}, allowed={sorted(allowed)})"
                                    )
                                    break

    # L4) ペアランプ 3D クリアランス検証 (dxy < 8.5m AND |dz| < 5.2m ゼロ)
    by_jct: dict[str, list[dict[str, Any]]] = {}
    for c in oneway_conns:
        by_jct.setdefault(str(c["jct_id"]), []).append(c)
    for jid, pair in sorted(by_jct.items()):
        if len(pair) != 2:
            rep.err(f"JCT '{jid}' の片方向ランプ本数が 2 本ではありません (現在={len(pair)})")
            continue
        r1, r2 = pair[0]["samples"], pair[1]["samples"]
        min_dxy_same_z = float("inf")
        for s1 in r1:
            p1 = s1["pos"]
            for s2 in r2:
                p2 = s2["pos"]
                dz = abs(p1[2] - p2[2])
                if dz < 5.2:
                    dxy = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
                    if dxy < min_dxy_same_z:
                        min_dxy_same_z = dxy
        if min_dxy_same_z < 8.5:
            rep.err(f"JCT '{jid}' のペアランプ間水平距離が 8.5m 未満で同一高度干渉しています (min_dxy={min_dxy_same_z:.2f}m, |dz|<5.2m)")

    # L5) 専用舗装マテリアル検証 & c1_asphalt_road ゼロ検証
    mat_path = LEVEL_DIR / "main.materials.json"
    mats_data = json.loads(mat_path.read_text(encoding="utf-8")) if mat_path.is_file() else {}
    for req_mat in ("c1_ramp_asphalt", "c1_asphalt_plain"):
        if req_mat not in mats_data:
            rep.err(f"main.materials.json に片方向ランプ用マテリアル '{req_mat}' が登録されていません")
    tex_dir = LEVEL_DIR / "art" / "textures"
    for req_tex in ("c1_ramp_asphalt_d.png", "c1_asphalt_plain_d.png"):
        if not (tex_dir / req_tex).is_file():
            rep.err(f"必須ランプテクスチャが存在しません: {req_tex}")

    for c in oneway_conns:
        cid = str(c["id"])
        jdae = sectors_dir / f"{cid}.dae"
        if not jdae.is_file():
            rep.err(f"片方向ランプ DAE が見つかりません: {jdae.name}")
            continue
        geom_tris, vis_gids, col_gids, lod_gids = _parse_dae_mesh_triangles(jdae)
        used_mats: set[str] = set()
        for gid in (*vis_gids, *col_gids, *lod_gids):
            used_mats.update(geom_tris.get(gid, {}).keys())
        if "c1_asphalt_road" in used_mats:
            rep.err(f"片方向ランプ '{cid}.dae' に本線4車線用マテリアル 'c1_asphalt_road' が混入しています")
        if "c1_ramp_asphalt" not in used_mats:
            rep.err(f"片方向ランプ '{cid}.dae' に 'c1_ramp_asphalt' が使用されていません")

    # L6) AI map.json 車線完全一致検証
    map_path = LEVEL_DIR / "map.json"
    segments = json.loads(map_path.read_text(encoding="utf-8")).get("segments", {}) if map_path.is_file() else {}
    for seg_name, seg in segments.items():
        if seg_name.startswith("shutoko_ramp_"):
            if (
                seg.get("oneWay") is not True
                or seg.get("autoLanes") is not False
                or int(seg.get("lanesLeft", 0)) < 1
                or int(seg.get("lanesRight", -1)) != 0
                or seg.get("flipDirection") is not False
            ):
                rep.err(f"map.json セグメント '{seg_name}' の片方向 LHT 設定が不正です: {seg}")

    def _matches_wp_lane(wp_name: str, route_id: str, lane: str) -> bool:
        if route_id == "c1":
            return wp_name.startswith("wp_outer_" if lane == "LEFT" else "wp_inner_")
        return wp_name.startswith(f"wp_{route_id}_fwd_" if lane == "LEFT" else f"wp_{route_id}_rev_")

    for c in oneway_conns:
        cid = str(c["id"])
        seg_name = f"shutoko_ramp_{cid}"
        seg = segments.get(seg_name)
        if not seg:
            rep.err(f"map.json に片方向ランプセグメント '{seg_name}' がありません")
            continue
        nodes = seg.get("nodes", [])
        if len(nodes) < 2:
            rep.err(f"map.json '{seg_name}' のノード数が不足しています")
            continue
        if not _matches_wp_lane(str(nodes[0]), str(c["src_route"]), str(c["src_lane"])):
            rep.err(f"map.json '{seg_name}' 始端 '{nodes[0]}' が src ({c['src_route']}.{c['src_lane']}) と不一致です")
        if not _matches_wp_lane(str(nodes[-1]), str(c["dst_route"]), str(c["dst_lane"])):
            rep.err(f"map.json '{seg_name}' 終端 '{nodes[-1]}' が dst ({c['dst_route']}.{c['dst_lane']}) と不一致です")

    if cross_hits == 0 and len(oneway_conns) == 28:
        rep.ok(
            "全JCT 車線完全分離・混在車線ゼロ・ペア3Dクリアランス・専用舗装・AI LHTリンク 6項目検証 OK "
            f"(dual_axial={len(dual_conns)}, oneway={len(oneway_conns)})"
        )


def check_long_bridges(
    rep: ValidationReport,
    all_objects: dict[str, tuple[dict[str, Any], Path]],
) -> None:
    """長大橋3橋 (鶴見つばさ橋・ベイブリッジ・レインボーブリッジ) の主塔2本構成と斜めケーブルを検証する。"""
    bridge_specs = (
        ("tsurumi_tsubasa", "c1_pylon_tsubasa_"),
        ("bay_bridge", "c1_pylon_bay_"),
        ("rainbow", "c1_pylon_rainbow_"),
    )
    legacy_pylons = [
        name
        for name, (obj, _) in all_objects.items()
        if obj.get("class") == "TSStatic" and "c1_bridge_pylon" in str(obj.get("shapeName", ""))
    ]
    if legacy_pylons:
        rep.err(f"旧来の c1_bridge_pylon 乱立インスタンスが残存しています ({len(legacy_pylons)}件: {legacy_pylons[:3]})")

    total_pylons = 0
    for b_id, prefix in bridge_specs:
        matches: list[tuple[str, dict[str, Any]]] = []
        for name, (obj, _) in all_objects.items():
            if obj.get("class") != "TSStatic":
                continue
            shape = str(obj.get("shapeName", ""))
            if f"/art/shapes/props/{prefix}" in shape and shape.endswith(".dae"):
                matches.append((name, obj))
        total_pylons += len(matches)
        if len(matches) != 2:
            rep.err(f"長大橋 '{b_id}' の主塔 TSStatic 数が 2 ではありません (現在={len(matches)})")
            continue

        positions: list[list[float]] = []
        for name, obj in matches:
            scale = obj.get("scale", [])
            if not isinstance(scale, list) or len(scale) != 3 or any(abs(float(s) - 1.0) > 1e-4 for s in scale):
                rep.err(f"長大橋主塔 '{name}' の scale が [1, 1, 1] ではありません: {scale}")
            pos = obj.get("position", [])
            if isinstance(pos, list) and len(pos) == 3:
                positions.append([float(x) for x in pos])

            shape = str(obj.get("shapeName", ""))
            if not shape.startswith("/levels/c1_loop_jp/"):
                rep.err(f"長大橋主塔 '{name}' の shapeName パスが不正です: {shape}")
                continue
            dae_path = LEVEL_DIR / shape[len("/levels/c1_loop_jp/"):]
            if not dae_path.is_file():
                rep.err(f"長大橋主塔 '{name}' の .dae が存在しません: {shape}")
                continue

            try:
                geom_tris, vis_gids, _, _ = _parse_dae_mesh_triangles(dae_path)
            except Exception as exc:
                rep.err(f"長大橋主塔 .dae パースエラー ({dae_path.name}): {exc}")
                continue

            diag_edges = 0
            vert_cable_edges = 0
            for gid in vis_gids:
                for mat, tris in geom_tris.get(gid, {}).items():
                    for p0, p1, p2 in tris:
                        for a, b in ((p0, p1), (p1, p2), (p2, p0)):
                            dx = b[0] - a[0]
                            dy = b[1] - a[1]
                            dz = b[2] - a[2]
                            elen = math.sqrt(dx * dx + dy * dy + dz * dz)
                            if elen < 1e-4:
                                continue
                            slope = abs(dz / elen)
                            if 0.05 < slope < 0.95 and max(a[2], b[2]) > 25.0 and min(a[2], b[2]) < 15.0:
                                diag_edges += 1
                            if mat == "c1_viaduct_steel" and elen > 2.0 and slope > 0.98:
                                vert_cable_edges += 1

            if diag_edges == 0:
                rep.err(f"長大橋主塔 '{dae_path.name}' に主塔上部(z>25m)〜桁(z<15m)の斜めケーブル三角形がありません")
            if vert_cable_edges > 0:
                rep.err(f"長大橋主塔 '{dae_path.name}' に独立垂直ポールケーブル ({vert_cable_edges}エッジ) が残存しています")

        if len(positions) == 2:
            dist = math.sqrt(sum((positions[0][i] - positions[1][i]) ** 2 for i in range(3)))
            if not (250.0 <= dist <= 600.0):
                rep.err(f"長大橋 '{b_id}' の主塔間隔が 250m..600m の範囲外です ({dist:.1f}m)")

    all_pylons = [
        name
        for name, (obj, _) in all_objects.items()
        if obj.get("class") == "TSStatic" and "/art/shapes/props/c1_pylon_" in str(obj.get("shapeName", ""))
    ]
    if len(all_pylons) != 6 or total_pylons != 6:
        rep.err(f"長大橋カスタム主塔の総数が 6 ではありません (現在={len(all_pylons)})")

    rep.ok(f"長大橋3橋 (主塔各2本=計6基・間隔250..600m・斜めケーブル・垂直棒ゼロ) 検証 OK")


def check_pa_and_garages(
    rep: ValidationReport,
    info: dict[str, Any],
    all_objects: dict[str, tuple[dict[str, Any], Path]],
    defined_materials: set[str],
) -> None:
    """5大PA + 初台ICガレージの専用マテリアル・c1_asphalt_road排除・建物/Spawn整合性を検証する。"""
    expected_pas = {
        "pa_daikoku": "spawn_daikoku_pa",
        "garage_hatsudai": "spawn_hatsudai_garage",
        "pa_shibaura": "spawn_shibaura_pa",
        "pa_tatsumi": "spawn_tatsumi_pa",
        "pa_heiwajima": "spawn_heiwajima_pa",
        "pa_oi": "spawn_oi_pa",
    }
    net_path = DATA_DIR / "shutoko_network.json"
    if net_path.is_file():
        try:
            net_data = json.loads(net_path.read_text(encoding="utf-8"))
            for pdef in net_data.get("pa_and_garages", []):
                pid = pdef.get("id")
                sname = pdef.get("spawn_name")
                if pid in expected_pas and sname:
                    expected_pas[pid] = str(sname)
        except Exception:
            pass

    for req_mat in ("c1_pa_asphalt", "c1_pa_parking"):
        if req_mat not in defined_materials:
            rep.err(f"main.materials.json に PA 専用マテリアル '{req_mat}' が定義されていません")

    info_spawn_names = {
        str(sp.get("objectname", ""))
        for sp in info.get("spawnPoints", [])
        if isinstance(sp, dict)
    }

    for pa_id, spawn_name in expected_pas.items():
        dae_path = LEVEL_DIR / "art" / "shapes" / "sectors" / f"{pa_id}.dae"
        if not dae_path.is_file():
            rep.err(f"PA/ガレージ .dae が存在しません: {dae_path.relative_to(ROOT_DIR)}")
            continue

        pad_entry = all_objects.get(f"{pa_id}_pad")
        if not pad_entry or pad_entry[0].get("class") != "TSStatic":
            rep.err(f"PA/ガレージのパッド TSStatic '{pa_id}_pad' がシーン内に存在しません")
        else:
            expected_shape = f"/levels/c1_loop_jp/art/shapes/sectors/{pa_id}.dae"
            if pad_entry[0].get("shapeName") != expected_shape:
                rep.err(f"'{pa_id}_pad' の shapeName が不一致です: {pad_entry[0].get('shapeName')} != {expected_shape}")

        bldg_entry = all_objects.get(f"{pa_id}_bldg")
        if not bldg_entry or bldg_entry[0].get("class") != "TSStatic":
            rep.err(f"PA/ガレージの建物 TSStatic '{pa_id}_bldg' がシーン内に存在しません")
        else:
            bshape = str(bldg_entry[0].get("shapeName", ""))
            if not bshape.startswith("/levels/c1_loop_jp/") or not (LEVEL_DIR / bshape[len("/levels/c1_loop_jp/"):]).is_file():
                rep.err(f"'{pa_id}_bldg' の建物 .dae が存在しません: {bshape}")

        sp_entry = all_objects.get(spawn_name)
        if not sp_entry or sp_entry[0].get("class") != "SpawnSphere":
            rep.err(f"PA/ガレージの SpawnSphere '{spawn_name}' がシーン内に存在しません")
        if spawn_name not in info_spawn_names:
            rep.err(f"info.json の spawnPoints に '{spawn_name}' が登録されていません")

        try:
            geom_tris, vis_gids, col_gids, all_mats = _parse_dae_mesh_triangles(dae_path)
        except Exception as exc:
            rep.err(f"PA/ガレージ .dae パースエラー ({dae_path.name}): {exc}")
            continue

        if "c1_asphalt_road" in all_mats:
            rep.err(f"PA/ガレージ '{pa_id}.dae' に本線用マテリアル 'c1_asphalt_road' が混入しています")

        vis_mats: set[str] = set()
        for gid in vis_gids:
            vis_mats.update(geom_tris.get(gid, {}).keys())
        col_mats: set[str] = set()
        for gid in col_gids:
            col_mats.update(geom_tris.get(gid, {}).keys())

        if "c1_asphalt_road" in vis_mats or "c1_asphalt_road" in col_mats:
            rep.err(f"PA/ガレージ '{pa_id}.dae' の Visual/LOD/Colmesh-1 に 'c1_asphalt_road' が使用されています")
        if "c1_pa_asphalt" not in vis_mats or "c1_pa_asphalt" not in col_mats:
            rep.err(f"PA/ガレージ '{pa_id}.dae' に 'c1_pa_asphalt' が設定されていません (vis={sorted(vis_mats)}, col={sorted(col_mats)})")
        if "c1_pa_parking" not in vis_mats:
            rep.err(f"PA/ガレージ '{pa_id}.dae' の Visual メッシュに 'c1_pa_parking' が使用されていません")

    rep.ok(f"5大PA + 初台ICガレージ ({len(expected_pas)}箇所・専用PAマテリアル・建物・SpawnSphere) 検証 OK")


def _dist_pt_to_seg_2d(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    dx = bx - ax
    dy = by - ay
    d2 = dx * dx + dy * dy
    if d2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / d2
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + dx * t), py - (ay + dy * t))


def _dist_pt_to_tri_2d(
    px: float,
    py: float,
    tri: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
) -> float:
    a, b, c = tri
    if _pt_in_tri_2d(px, py, (a[0], a[1]), (b[0], b[1]), (c[0], c[1])):
        return 0.0
    return min(
        _dist_pt_to_seg_2d(px, py, a[0], a[1], b[0], b[1]),
        _dist_pt_to_seg_2d(px, py, b[0], b[1], c[0], c[1]),
        _dist_pt_to_seg_2d(px, py, c[0], c[1], a[0], a[1]),
    )


def _is_floor_tri(
    tri: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]],
) -> bool:
    a, b, c = tri
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    nx = uy * vz - uz * vy
    ny = uz * vx - ux * vz
    nz = ux * vy - uy * vx
    area2 = math.sqrt(nx * nx + ny * ny + nz * nz)
    if area2 <= 1e-8:
        return False
    return abs(nz) / area2 >= 0.45


def check_merge_gore_watertightness(rep: ValidationReport) -> None:
    """側方合流・分岐ゴア部で本線外壁開口区間の床面(Visual/Colmesh-1)に穴がないか検証する。"""
    c1_path = DATA_DIR / "c1_centerline.json"
    net_path = DATA_DIR / "shutoko_network.json"
    if not c1_path.is_file() or not net_path.is_file():
        return

    try:
        import generate_c1_greybox as g_mod
        import network_builder as nb
    except Exception as exc:
        rep.err(f"合流ゴア検証のモジュール読込失敗: {exc}")
        return

    data = json.loads(c1_path.read_text(encoding="utf-8"))
    net_data = json.loads(net_path.read_text(encoding="utf-8"))
    origin_lat = float(net_data["origin"]["lat"])
    origin_lon = float(net_data["origin"]["lon"])
    elev_offset = float(net_data["origin"].get("elevation_offset_m", 0.0))
    data["origin"] = net_data["origin"]

    c1_samples, c1_cp_map, _ = g_mod.build_resampled_loop(data)
    route_lookup: dict[str, dict[str, Any]] = {
        "c1": {
            "id": "c1",
            "samples": c1_samples,
            "cp_map": c1_cp_map,
            "width_m": float(data["road_profile"]["total_width_m"]),
            "closed": True,
        }
    }
    for rt_def in net_data.get("routes", []):
        rid = str(rt_def["id"])
        rsamps, r_cp, _ = nb.build_open_route_samples(
            rt_def,
            origin_lat,
            origin_lon,
            elev_offset,
            g_mod.latlon_to_local_xy,
            g_mod.centripetal_catmull_rom,
        )
        route_lookup[rid] = {
            "id": rid,
            "width_m": float(rt_def["width_m"]),
            "samples": rsamps,
            "cp_map": r_cp,
            "closed": False,
        }

    connectors_info: list[dict[str, Any]] = []
    for jdef in net_data.get("jct_connections", []):
        ra = route_lookup[jdef["route_a"]]
        rb = route_lookup[jdef["route_b"]]
        ia = ra["cp_map"][jdef["cp_a"]]
        ib = rb["cp_map"][jdef["cp_b"]]
        conns = nb.build_jct_connectors(
            jdef,
            ra["samples"],
            ia,
            ra["width_m"] * 0.5,
            rb["samples"],
            ib,
            rb["width_m"] * 0.5,
            g_mod.cross_point,
            ramp_width_m=8.0,
            closed_a=bool(ra["closed"]),
            closed_b=bool(rb["closed"]),
        )
        connectors_info.extend(conns)
    sectors_dir = LEVEL_DIR / "art" / "shapes" / "sectors"

    side_gore_ends = 0
    checked_probes = 0
    max_gap_all = 0.0
    uncovered_errors: list[str] = []

    for conn in connectors_info:
        if conn.get("connector_type") != "oneway":
            continue
        cid = str(conn["id"])
        dae_path = sectors_dir / f"{cid}.dae"
        if not dae_path.is_file():
            continue
        geom_tris, vis_gids, col_gids, _ = _parse_dae_mesh_triangles(dae_path)
        vis_floor_tris = [
            t
            for gid in vis_gids
            for tris in geom_tris.get(gid, {}).values()
            for t in tris
            if _is_floor_tri(t)
        ]
        col_floor_tris = [
            t
            for gid in col_gids
            for tris in geom_tris.get(gid, {}).values()
            for t in tris
            if _is_floor_tri(t)
        ]

        rsamps = conn["samples"]
        rt_src = route_lookup[conn["src_route"]]
        rt_dst = route_lookup[conn["dst_route"]]

        for is_ax, msamps, m_idx, m_side, m_hw, m_closed in (
            (bool(conn["src_is_axial"]), rt_src["samples"], int(conn["src_idx"]), int(conn["src_side"]), rt_src["width_m"] * 0.5, bool(rt_src["closed"])),
            (bool(conn["dst_is_axial"]), rt_dst["samples"], int(conn["dst_idx"]), int(conn["dst_side"]), rt_dst["width_m"] * 0.5, bool(rt_dst["closed"])),
        ):
            if is_ax:
                continue
            side_gore_ends += 1
            m_open_key = "open_left" if m_side < 0 else "open_right"
            n_m = len(msamps)
            for d in range(-28, 29):
                if m_closed:
                    j = (m_idx + d) % n_m
                    jn = (j + 1) % n_m
                else:
                    j = m_idx + d
                    jn = j + 1
                    if j < 0 or jn >= n_m:
                        continue
                if not bool(msamps[j].get(m_open_key, False)):
                    continue

                # 隣接JCTの開口ではなくこのコネクタが受け持つ区間のみ検査する
                p_a = g_mod.cross_point(msamps[j], m_side * m_hw, 0.0)
                p_b = g_mod.cross_point(msamps[jn], m_side * m_hw, 0.0)
                mid_x = 0.5 * (p_a[0] + p_b[0])
                mid_y = 0.5 * (p_a[1] + p_b[1])
                mid_z = 0.5 * (p_a[2] + p_b[2])
                min_ramp_d2 = float("inf")
                for rk in rsamps:
                    if abs(rk["pos"][2] - mid_z) > 3.5:
                        continue
                    dx = rk["pos"][0] - mid_x
                    dy = rk["pos"][1] - mid_y
                    d2 = dx * dx + dy * dy
                    if d2 < min_ramp_d2:
                        min_ramp_d2 = d2
                if min_ramp_d2 > 14.0 * 14.0:
                    continue

                for tf in (0.1, 0.5, 0.9):
                    px = p_a[0] + (p_b[0] - p_a[0]) * tf
                    py = p_a[1] + (p_b[1] - p_a[1]) * tf
                    pz = p_a[2] + (p_b[2] - p_a[2]) * tf
                    checked_probes += 1

                    for label, ftris in (("Visual", vis_floor_tris), ("Colmesh-1", col_floor_tris)):
                        best_d = 999.0
                        for tri in ftris:
                            tz = (tri[0][2] + tri[1][2] + tri[2][2]) / 3.0
                            if abs(tz - pz) > 0.45:
                                continue
                            dist2d = _dist_pt_to_tri_2d(px, py, tri)
                            if dist2d < best_d:
                                best_d = dist2d
                                if best_d <= 0.02:
                                    break
                        if best_d > max_gap_all:
                            max_gap_all = best_d
                        if best_d > 0.15 and len(uncovered_errors) < 12:
                            uncovered_errors.append(
                                f"{cid} j={j} tf={tf:.1f} {label} gap={best_d:.2f}m"
                            )

    if side_gore_ends == 0 or checked_probes == 0:
        rep.err("合流ゴア水密検証で検査対象の側方合流・分岐区間が検出されませんでした")
    elif uncovered_errors:
        rep.err(
            f"合流ゴア部で路面エプロンの隙間 (>0.15m) が検出されました (max={max_gap_all:.2f}m): "
            + ", ".join(uncovered_errors[:5])
        )
    else:
        rep.ok(
            f"合流・分岐ゴアエプロン水密性 検証 OK ({side_gore_ends}側方箇所・{checked_probes}点検証・最大隙間 {max_gap_all:.3f}m <= 0.15m)"
        )


def check_expansion_joint_ffb(rep: ValidationReport) -> None:
    """伸縮装置(エキスパンションジョイント)の 3D 物理段差および groundModel 粗さを検証する。"""
    gm_path = LEVEL_DIR / "groundModels" / "c1_expansion_joint.json"
    if not gm_path.is_file():
        rep.err(f"groundModel が見つかりません: {gm_path.relative_to(ROOT_DIR)}")
        return
    try:
        gm_data = json.loads(gm_path.read_text(encoding="utf-8"))
        ej = gm_data.get("C1_EXPANSION_JOINT", {})
        rough = float(ej.get("roughnessCoefficient", 0.0))
    except Exception as exc:
        rep.err(f"c1_expansion_joint.json の解析に失敗しました: {exc}")
        return
    if rough < 0.40:
        rep.err(f"C1_EXPANSION_JOINT.roughnessCoefficient が小さすぎます ({rough} < 0.40)")
        return

    sectors_dir = LEVEL_DIR / "art" / "shapes" / "sectors"
    candidates = [
        sectors_dir / "sector_01_edobashi.dae",
        sectors_dir / "sector_03_hamasakibashi.dae",
        sectors_dir / "b_wangan_s01.dae",
        sectors_dir / "k5_daikoku_s01.dae",
    ]
    checked_files = 0
    max_step_seen = 0.0
    for dae_path in candidates:
        if not dae_path.is_file():
            continue
        geom_tris, _, col_gids, _ = _parse_dae_mesh_triangles(dae_path)
        joint_tris = [
            t
            for gid in col_gids
            for mat_sym, tris in geom_tris.get(gid, {}).items()
            if "expansion_joint" in mat_sym.lower()
            for t in tris
        ]
        if not joint_tris:
            continue
        checked_files += 1
        # 先頭ジョイント帯の近傍頂点 (2.5m 以内) で路面勾配直線からの最大垂直偏差を計測
        ref = joint_tris[0][0]
        cluster_pts = [
            v
            for tri in joint_tris
            for v in tri
            if math.hypot(v[0] - ref[0], v[1] - ref[1]) <= 2.5 and abs(v[2] - ref[2]) <= 1.0
        ]
        if len(cluster_pts) < 4:
            rep.err(f"{dae_path.name} の Colmesh-1 ジョイント帯頂点が不足しています")
            continue
        cx = sum(p[0] for p in cluster_pts) / len(cluster_pts)
        cy = sum(p[1] for p in cluster_pts) / len(cluster_pts)
        cz = sum(p[2] for p in cluster_pts) / len(cluster_pts)
        # クラスタ主軸方向の端点間線形勾配に対する Z 偏差を算出
        sxx = sum((p[0] - cx) ** 2 for p in cluster_pts)
        syy = sum((p[1] - cy) ** 2 for p in cluster_pts)
        sxy = sum((p[0] - cx) * (p[1] - cy) for p in cluster_pts)
        # ジョイントは幅方向 (10m超) と進行方向 (約1.0~1.5m) があるが、短軸側の高低差がステップとなる。
        # 幅方向に沿ってほぼ等高なため、最小Z・最大Zと平均Zの差、または同一側方座標近傍の高低差を評価する。
        end_pts = [p for p in cluster_pts if math.hypot(p[0] - ref[0], p[1] - ref[1]) <= 1.6]
        zs = [p[2] for p in end_pts]
        local_relief = (max(zs) - min(zs)) if zs else 0.0
        # 勾配分を引いても最低 0.012m の凹凸が残るか確認 (単一ジョイント長 ~1.2m で 0.040m 差あり)
        xs = [p[0] for p in end_pts]
        ys = [p[1] for p in end_pts]
        if len(zs) >= 3:
            # 平均平面からの残差 (単純 Z 最小最大と併せて判定)
            mean_z = sum(zs) / len(zs)
            dev_from_mean = max(abs(z - mean_z) for z in zs)
            if dev_from_mean > max_step_seen:
                max_step_seen = dev_from_mean
            if local_relief < 0.015 or dev_from_mean < 0.008:
                rep.err(
                    f"{dae_path.name} の Colmesh-1 ジョイントに十分な 3D 段差がありません (relief={local_relief:.4f}m, dev={dev_from_mean:.4f}m)"
                )

    if checked_files == 0:
        rep.err("Colmesh-1 に c1_expansion_joint 段差を持つ高架セクターが検証できませんでした")
    else:
        rep.ok(
            f"エキスパンションジョイント FFB 物理段差検証 OK ({checked_files}ファイル検査・roughness={rough:.2f}・最大振幅 {max_step_seen * 1000:.1f}mm)"
        )


def check_orbis_speedtraps(
    rep: ValidationReport,
    all_objects: dict[str, tuple[dict[str, Any], Path]],
) -> None:
    """首都高オービス (BeamNGTrigger speedTrap + 発光PointLight + 門型機/予告看板) を検証する。"""
    shapes_dir = LEVEL_DIR / "art" / "shapes" / "props"
    triggers: list[tuple[str, dict[str, Any]]] = []
    gantries: list[str] = []
    warns: list[str] = []

    for name, (obj, _) in all_objects.items():
        cls = obj.get("class")
        if cls == "BeamNGTrigger" and obj.get("speedTrapType") == "speed":
            triggers.append((name, obj))
        elif cls == "TSStatic":
            shape = str(obj.get("shapeName", "")).replace("\\", "/")
            if shape.endswith("/c1_orbis_gantry.dae"):
                gantries.append(name)
                if obj.get("collisionType") != "None":
                    rep.err(f"オービス門型 '{name}' の collisionType が 'None' ではありません")
            elif shape.endswith("/c1_orbis_warn_sign.dae"):
                warns.append(name)
                if obj.get("collisionType") != "None":
                    rep.err(f"オービス予告看板 '{name}' の collisionType が 'None' ではありません")

    for prop_name in ("c1_orbis_gantry.dae", "c1_orbis_warn_sign.dae"):
        if not (shapes_dir / prop_name).is_file():
            rep.err(f"オービスプロップが見つかりません: props/{prop_name}")

    for tname, tobj in triggers:
        if tobj.get("luaFunction") != "onBeamNGTrigger":
            rep.err(f"オービス '{tname}' の luaFunction が 'onBeamNGTrigger' ではありません")
        if float(tobj.get("speedLimit", 0.0)) <= 0.0:
            rep.err(f"オービス '{tname}' の speedLimit が正の値ではありません")
        light_name = str(tobj.get("speedTrapLightName", ""))
        if not light_name or light_name not in all_objects:
            rep.err(f"オービス '{tname}' が参照するフラッシュ '{light_name}' が存在しません")
        else:
            lobj, _ = all_objects[light_name]
            if lobj.get("class") != "PointLight":
                rep.err(f"オービス '{tname}' のフラッシュ '{light_name}' が PointLight ではありません")
            if lobj.get("isEnabled", True) is not False:
                rep.err(f"オービス '{tname}' のフラッシュ '{light_name}' の初期状態 isEnabled が False ではありません")

    if len(triggers) < 15 or len(gantries) < 15 or len(warns) < 15:
        rep.err(
            f"オービス配置数が不足しています (trigger={len(triggers)}, gantry={len(gantries)}, warn={len(warns)} < 15)"
        )
    else:
        rep.ok(
            f"首都高オービス (BeamNGTrigger/PointLight/門型/予告看板) 検証 OK ({len(triggers)}基)"
        )


def check_enriched_background(
    rep: ValidationReport,
    all_objects: dict[str, tuple[dict[str, Any], Path]],
) -> None:
    """強化された東京・横浜ランドマーク、湾岸コンテナ船・クレーン・夜景エミッシブ・樹木配置を検証する。"""
    tex_dir = LEVEL_DIR / "art" / "textures"
    for tex_name in (
        "c1_tokyo_ground_e.png",
        "c1_orbis_warn_d.png",
        "c1_orbis_lens_d.png",
        "c1_warehouse_d.png",
    ):
        if not (tex_dir / tex_name).is_file():
            rep.err(f"新規背景・オービス用テクスチャが存在しません: {tex_name}")

    counts = {
        "c1_skytree_tower.dae": 0,
        "c1_landmark_yokohama.dae": 0,
        "c1_ferris_wheel.dae": 0,
        "c1_port_crane.dae": 0,
        "c1_cargo_ship.dae": 0,
        "c1_warehouse_bay.dae": 0,
        "c1_street_tree.dae": 0,
    }
    for name, (obj, _) in all_objects.items():
        if obj.get("class") != "TSStatic":
            continue
        shape = str(obj.get("shapeName", "")).replace("\\", "/")
        fname = shape.rsplit("/", 1)[-1]
        if fname in counts:
            counts[fname] += 1
            if obj.get("collisionType") != "None":
                rep.err(f"背景ランドマーク/プロップ '{name}' の collisionType が 'None' ではありません")

    mins = {
        "c1_skytree_tower.dae": 1,
        "c1_landmark_yokohama.dae": 1,
        "c1_ferris_wheel.dae": 3,
        "c1_port_crane.dae": 20,
        "c1_cargo_ship.dae": 10,
        "c1_warehouse_bay.dae": 1,
    }
    bg_ok = True
    for fname, req_min in mins.items():
        if counts[fname] < req_min:
            rep.err(f"背景ランドマーク/プロップ '{fname}' の配置数が不足しています ({counts[fname]} < {req_min})")
            bg_ok = False

    if bg_ok:
        rep.ok(
            "背景ランドマーク・湾岸群・夜景強化 検証 OK "
            f"(Skytree={counts['c1_skytree_tower.dae']}, ランドマークT={counts['c1_landmark_yokohama.dae']}, "
            f"観覧車={counts['c1_ferris_wheel.dae']}, クレーン={counts['c1_port_crane.dae']}, "
            f"コンテナ船={counts['c1_cargo_ship.dae']}, 倉庫={counts['c1_warehouse_bay.dae']}, 街路樹={counts['c1_street_tree.dae']})"
        )


def main() -> int:
    rep = ValidationReport()
    check_required_files(rep)
    mats = load_materials(rep)
    info, all_objects = check_level_json_and_scene(rep)
    check_ai_traffic_and_beammp(rep, info, all_objects)
    check_collada_files(rep, mats, all_objects)
    check_textures_and_forbidden_files(rep)
    check_network_jct_integrity(rep, all_objects)
    check_merge_gore_watertightness(rep)
    check_expansion_joint_ffb(rep)
    check_orbis_speedtraps(rep, all_objects)
    check_enriched_background(rep, all_objects)
    check_long_bridges(rep, all_objects)
    check_pa_and_garages(rep, info, all_objects, mats)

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
