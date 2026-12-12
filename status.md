# プロジェクト現在地 (`status.md`)

最終更新: 2026-12-11

## 概要
- **プロジェクト名**: BeamNG.drive 日本語非公式コミュニティ 首都高ネットワーク MOD (`c1_loop_jp`)
- **目的**: 完全クリーンルーム開発・軽量（200MB未満目標）・車両を食わない正しい物理コリジョン・AIトラフィック／BeamMP対応を備えた、2026年時点ベースの首都高ネットワークMODの構築・GitHub公開。
- **体制**:
  - 企画 / 原案: taku
  - 設計 / 主導: danbako
  - 協力: BeamNG日本語非公式
- **主要技術スタック**: Python 3 標準ライブラリのみによる手続き型マップ/Collada(`.dae`)/PNGテクスチャ/Level JSONジェネレータ (`tools/generate_c1_greybox.py`, `tools/network_builder.py`, `tools/scenery_builder.py`) + 自動品質検証 (`tools/validate_mod.py`) + 軽量ZIPビルダー (`tools/build_mod_zip.py`)。

## 現状
### 完了済み
- [x] **首都高フルネットワーク基盤（総延長 約160.93 km）**:
  - C1都心環状線 (`14.302 km`) + 9開区間路線 (`r1_haneda`, `k1_k3_yokohane_kariba`, `b_wangan`, `r11_daiba`, `k5_daikoku`, `r_tokai_branch`, `k6_kawasaki`, `r4_shinjuku`, `c2_central`)。
  - 全15 JCT・29コネクタ (`dual_axial=1`, `oneway=28`) の左側通行（LHT）車線完全分離・混在車線ゼロ・AIトラフィック対応 (`7,104 Waypoints`, `64 map.json segments`)。
  - 長大橋3橋（ベイブリッジ・鶴見つばさ橋・レインボーブリッジ風斜張/吊橋、主塔各2本計6基）と 5大PA（大黒・芝浦・辰巳・平和島・大井）＋初台ICガレージ実装。
  - 未収録分岐・終端 21箇所の「道路工事通行止め」バリケード、BeamMP対応 (`c1_loop_jp`)。
- [x] **合流・分岐ゴア部の底なし穴解消**:
  - `tools/network_builder.py` に `_add_gore_bridge_aprons` を実装し、側方合流・分岐30箇所の本線開口部に水密エプロン床（Visual + `Colmesh-1`）およびブルノーズクッション (`c1_chevron_sign` / `c1_col_wall`) を配置。
  - 検証結果: 30側方箇所・384点プローブで最大隙間 `0.014m`（許容 `<= 0.15m`、`odd_edges=0`）。
- [x] **背景・ランドマーク・夜景・沿岸景観の強化**:
  - `tools/scenery_builder.py` にてクリーンルーム製3Dプロップ・テクスチャを追加（東京スカイツリー=1、横浜ランドマークタワー風=1、観覧車=3、港湾ガントリークレーン=25、コンテナ船=11、大型倉庫=1,019、街路樹=695、沿道ビル=8,020、環境オブジェクト=191、全て `collisionType="None"`・道路非侵入配置）。
  - 地表面夜景エミッシブマップ (`c1_tokyo_ground_e.png`) 追加および描画距離 `visibleDistance = 5500` 拡張。
- [x] **エキスパンションジョイント FFB 物理段差の強化**:
  - `Colmesh-1` ジョイント帯を 3分割の物理3D段差 (`0.000 -> -0.024 -> +0.016 -> 0.000 m`) に変更（4高さ溶接で水密維持）し、`C1_EXPANSION_JOINT` の `roughnessCoefficient` を `0.48` へ強化。
  - 検証結果: 代表4ファイルで `roughness=0.48`、最大振幅 `22.2mm` を確認。
- [x] **首都高オービス（LHシステム風）15基実装**:
  - `Sector_Orbis` に15箇所の門型オービス (`c1_orbis_gantry.dae`)、250m手前予告看板 (`c1_orbis_warn_sign.dae`)、初期消灯の赤色発光 `PointLight`、BeamNG純正 `BeamNGTrigger` (`speedTrapType="speed"`, `luaFunction="onBeamNGTrigger"`) を配置。
- [x] **品質検証 & BeamNGデプロイ**:
  - `python tools/validate_mod.py`: **PASS=14, WARN=0, FAIL=0**
  - `python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`: `298 ファイル` / `32.257 MB`（目標200MB未満達成）、古い `.cdae` キャッシュ `133 ファイル` 削除・実機MODフォルダへ反映済み。

### 進行中・今後の TODO
- [ ] 実機（BeamNG.drive）でのテスト走行確認（合流ゴア部・FFBハンコンでのジョイント段差・オービス発報・夜景/ランドマーク視認性）
- [ ] コミュニティ募集メンバー合流後の詳細クレジット追記および看板/JCT実名風テクスチャ拡充
- [ ] ユーザー確認後の GitHub コミット／プッシュ（現時点は未コミット）

## 課題・懸念事項（TOP共有用）
- 現在 `validate_mod.py` 上のエラー・警告は 0 件（`PASS=14, WARN=0, FAIL=0`）。
- 実機でのハンコン（FFB）振動強度は車両サスペンション・タイヤ設定やユーザー側 FFB ゲインによって体感が変わるため、実走フィードバックを見て段差振幅（現在 `-24mm / +16mm`）や `roughnessCoefficient`（現在 `0.48`）の微調整を検討する余地あり。
- オービス `BeamNGTrigger` は純正 `gameplay/speedTraps.lua` の `onBeamNGTrigger` 準拠（許容誤差 `+30 km/h` ≒ `8.333 m/s`）で実装しているため、実機フリーローム上で制限速度超過時にフラッシュ＆通知が出るか最終確認推奨。
