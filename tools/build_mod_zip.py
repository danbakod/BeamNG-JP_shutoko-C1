#!/usr/bin/env python3
"""
BeamNG.drive 首都高C1マップMOD 配布用 ZIP ビルダー
出力: dist/beamng_jp_c1_loop.zip (ZIP内ルート: levels/c1_loop_jp/...)

オプション:
  --deploy <dir>    指定ディレクトリへ beamng_jp_c1_loop.zip を自動コピーし、
                    親フォルダ内の BeamNG .cdae キャッシュ (temp/levels/c1_loop_jp) をクリアする
                    (未指定時は環境変数 BEAMNG_MODS_DIR を参照)
  --deterministic   CI・ハッシュ比較用に ZIP エントリの更新日時を固定する
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import time
import zipfile

ROOT_DIR = Path(__file__).resolve().parent.parent
LEVEL_DIR = ROOT_DIR / "levels" / "c1_loop_jp"
DIST_ZIP = ROOT_DIR / "dist" / "beamng_jp_c1_loop.zip"
MAX_ZIP_BYTES = 220 * 1024 * 1024  # 220MB 上限 (目標200MB前後)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Build BeamNG C1 MOD ZIP and optionally deploy to mods folder.")
    parser.add_argument(
        "--deploy",
        type=str,
        default=os.environ.get("BEAMNG_MODS_DIR", ""),
        help="コピー先の BeamNG mods フォルダパス (または BEAMNG_MODS_DIR 環境変数)",
    )
    parser.add_argument(
        "--deterministic",
        action="store_true",
        help="再現性ハッシュ比較のため ZIP 内タイムスタンプを固定する",
    )
    return parser.parse_args()


def _zip_datetime_for_file(fpath: Path, deterministic: bool) -> tuple[int, int, int, int, int, int]:
    if deterministic:
        return (2026, 1, 1, 0, 0, 0)
    lt = time.localtime(fpath.stat().st_mtime)
    return (max(1980, lt.tm_year), lt.tm_mon, lt.tm_mday, lt.tm_hour, lt.tm_min, lt.tm_sec)


def main() -> int:
    args = parse_args()

    if not LEVEL_DIR.is_dir():
        print(f"[ERROR] レベルディレクトリが見つかりません: {LEVEL_DIR}")
        return 1

    DIST_ZIP.parent.mkdir(parents=True, exist_ok=True)
    files = sorted(p for p in LEVEL_DIR.rglob("*") if p.is_file())

    with zipfile.ZipFile(DIST_ZIP, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for fpath in files:
            arcname = fpath.relative_to(ROOT_DIR).as_posix()
            dt = _zip_datetime_for_file(fpath, args.deterministic)
            info = zipfile.ZipInfo(arcname, date_time=dt)
            info.compress_type = zipfile.ZIP_DEFLATED
            zf.writestr(info, fpath.read_bytes())

    zip_size = DIST_ZIP.stat().st_size
    print(f"[Build ZIP] 出力: {DIST_ZIP.relative_to(ROOT_DIR)}")
    print(f"[Build ZIP] 格納ファイル数: {len(files)}")
    print(f"[Build ZIP] 圧縮後サイズ: {zip_size / 1024:.1f} KB ({zip_size / (1024 * 1024):.3f} MB)")

    if zip_size > MAX_ZIP_BYTES:
        print(f"[ERROR] ZIP サイズが上限 ({MAX_ZIP_BYTES} bytes) を超過しています")
        return 1

    deploy_raw = (args.deploy or "").strip()
    if deploy_raw:
        deploy_dir = Path(deploy_raw)
        deploy_dir.mkdir(parents=True, exist_ok=True)

        # 古い .cdae メッシュキャッシュ残留による表示不整合を防ぐため temp キャッシュをクリア
        cache_dir = deploy_dir.parent / "temp" / "levels" / "c1_loop_jp"
        if cache_dir.exists():
            cached_files = sum(1 for p in cache_dir.rglob("*") if p.is_file())
            try:
                shutil.rmtree(cache_dir)
                print(f"[Deploy] 古い .cdae キャッシュを削除しました ({cached_files} ファイル): {cache_dir}")
            except PermissionError as exc:
                print(
                    f"[WARN] キャッシュディレクトリの一部がロックされており削除できませんでした: {cache_dir}\n"
                    f"       BeamNG.drive でマップを開いている場合は一度終了してから再実行してください。\n"
                    f"       詳細: {exc}"
                )

        dest_zip = deploy_dir / DIST_ZIP.name
        try:
            shutil.copy2(DIST_ZIP, dest_zip)
            print(f"[Deploy] コピー完了: {dest_zip}")
        except PermissionError as exc:
            print(
                f"[ERROR] デプロイ先ファイルがロックされており上書きできませんでした: {dest_zip}\n"
                f"        BeamNG.drive が同じマップをロード中の場合は一度マップから抜けるかゲームを終了して再実行してください。\n"
                f"        詳細: {exc}"
            )
            return 2

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
