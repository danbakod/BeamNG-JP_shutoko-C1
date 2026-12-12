# 作業ログ (walkthrough.md)

## 実施概要
実機確認のフィードバック（「初期リスが右車線（逆走向き）になっている」「道幅が狭い」）を受け、BeamNG 本体 `spawn.lua` の仕様確認および全1,430区間の幾何クリアランス調査を行った上で、**スポーン向き180度補正（左側車線・順走化）** と **道路全幅のワイド化（`17.0m` → `21.0m`）** を実施し、検証と実機デプロイを完了しました。

---

## 原因と修正内容

### 1. 初期リス右車線（逆走向き）の原因と修正
- **原因**: `D:\SteamLibrary\steamapps\common\BeamNG.drive\lua\ge\spawn.lua`（1001行目）が `options.rot = quat(spawnPoint:getRotation()) * quat(0,0,1,0)`（Z軸180度回転）を適用するため、これまで `SpawnSphere` を進行方向 `+T` に向けて設定すると車両が逆走向き `-T` でスポーンし、左車線のはずが逆向き（左に中央分離帯、右に外壁＝右車線）に見えていました。
- **修正**: [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py) にて `SpawnSphere` の基準方向を180度反転（外回りでは `fwd = -T, right = -R`、内回りでは `fwd = T, right = R`）させ、スポーン後に車両前方が正しい進行方向（外回り順走・左側車線、正面に緑の門型看板表面）を向くようにしました。

### 2. 道路全幅のワイド化（`17.0m` → `21.0m`）と圧迫感解消
- [data/c1_centerline.json](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/data/c1_centerline.json)
  - `total_width_m` を `17.0` → **`21.0`**（片側 `10.5m`）、`lane_width_m` を `3.25` → **`3.85`**、スポーン `lane_offset_m` を **`-5.25 / +5.25`** へ拡大。
- [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
  - `c1_asphalt_d.png` / `c1_asphalt_r.png` の白線・タイヤ轍座標を `21.0m` 幅へ再配置（中央白線 `0.62..0.84m`、車線境界破線 `4.80..5.02m`、路肩白線 `9.15..9.37m`）。
  - 急カーブシェブロンを壁上（`[half_w, half_w + 0.12]`）へ移設し、車道内への張り出しをゼロに。高架鋼箱桁も `[-8.8, +8.8]` へ拡幅、トンネル照明を `±5.0m`、AI Waypoints を `±4.90m` (`scale 4.1`) へ更新。
- [tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py)
  - `c1_streetlight.dae` のY字アーム（`±3.10m`）、`c1_gantry_sign.dae` の門型トラス支柱（`±11.2m`）＆看板中心（`±5.0m`）、`c1_viaduct_pier.dae` のT字梁（半幅 `6.8m`）を 21.0m 幅へ拡幅。
  - 沿道ビルの離隔距離（列オフセット `37m / 72m`、道路中心からの最小距離 `15.5m + ビル半径`）を引き上げ。

---

## 検証結果（すべて成功）
1. **`python tools/generate_c1_greybox.py`**:
   - 総延長 `14,295.4 m` / Visual 最大 `20,484 tris` / `Colmesh-1` 最大 `6,646 tris`（増加ゼロ）
   - 街灯 `304` 基、中央支柱防眩板 `715` 箇所、門型標識 `20` 基、橋脚 `193` 基、沿道ビル `1,441` 棟、AI Waypoints `716` 点
2. **`python tools/validate_mod.py`**:
   - **`PASS=6, WARN=0, FAIL=0`**（終了コード `0`）
3. **21m クリアランス＆ビル干渉検査**:
   - 全1,430サンプルで片側クリアランス `>= 9.9m` 確認 (`CLEARANCE_BAD=0`)
   - 全1,441棟のビルで道路中心 22m 以内への侵入ゼロ (`BLDG_INTRUSIONS(<22m)=0`)
4. **`python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`**:
   - 古い `.cdae` キャッシュ 20ファイルを削除し、`D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip`（62ファイル、`5.503 MB`）へデプロイ完了（`DEPLOY_RC=0`）。
5. **GitHub リモート設定・初回コミット＆プッシュ**:
   - リモート `origin` に `https://github.com/danbakod/BeamNG-JP_shutoko-C1.git` を設定し、`main` ブランチへ初回公開。


---

## 追記: 壁こすり時の乗り上げ・壁貫通・壁上/壁外走行バグの修正

### 現象と原因分析
実機スクリーンショット（掘割区間・高架区間付近で壁こすり中に車両が宙に浮き、壁の上面に乗って見た目壁を貫通・壁外走行できる現象）を調査した結果、以下の4点が複合していたことが判明しました。
1. **セクター境界の内部エンドキャップ**: 8セクターの接続部に進行方向と直交するキャップ面（`cap_start=is_first, cap_end=is_last`）が入っており、壁こすり時にタイヤ・バンパーが引っ掛かって跳ね上がる要因になっていた。
2. **壁面摩擦の過大設定**: BeamNG 本体の `art/groundmodels.json` において `CONCRETE` は `ASPHALT`（`static=0.98, sliding=0.70`）のエイリアスであり、壁に接触した回転タイヤがグリップして垂直壁を登っていた。
3. **`Colmesh-1` 外壁の高さ不足 (`1.30m`)**: 見た目の防音壁 (`1.48m`)・掘割擁壁 (`5.20m`)・トンネル壁 (`5.20m`) より `Colmesh-1` の外壁が低く上面が平坦だったため、1.30m に乗った車両が見た目壁を突き抜けて壁上・壁外を走行できた。
4. **断面ズレと T-junction**: 見た目 Wビームガードレール前面 (`±10.36m`) と `Colmesh-1` (`±10.50m`) の 14cm ズレ、および路面と壁下端の T字接合・未溶接頂点が存在していた。

### 変更対象ファイルと修正内容
1. [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
   - `MeshBuilder` に `weld_vertices=True` モード（0.1mm 精度の重複頂点結合）を追加し、`Colmesh-1` 生成へ適用。
   - `add_colmesh_profile_segment` を新規実装し、内部キャップ無し・T-junctionゼロの **12辺水密マニフォールド断面**（`24 tris/seg`）へ刷新。
   - 衝突壁内面を見た目ガードレール前面 `±10.36m` (`half_w - 0.14`) に一致させ、壁高さを高架 **`2.8m`** / 掘割 (`trench`)・トンネル (`tunnel`) **`5.2m`**（トンネル天井含む） / 中央分離帯 **`1.45m`** へ引き上げ。
   - 衝突壁専用マテリアル `c1_col_wall` (`groundType: "C1_GUARDRAIL"`) を `main.materials.json` へ追加し、`levels/c1_loop_jp/groundModels/c1_guardrail.json`（`staticFrictionCoefficient: 0.25`, `slidingFrictionCoefficient: 0.14`, `collisiontype: "METAL"`）を生成。
2. [tools/validate_mod.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/validate_mod.py)
   - `groundModels/c1_guardrail.json` の必須存在チェック、および `c1_col_wall` の `groundType == "C1_GUARDRAIL"` と摩擦係数上限（`static <= 0.4`, `sliding <= 0.25`）検査を追加。
3. [docs/PHYSICS_AND_OPTIMIZATION.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/docs/PHYSICS_AND_OPTIMIZATION.md)
   - ルール P2 / P3 / P5 を水密12辺マニフォールド・高さ仕様・`C1_GUARDRAIL` 低摩擦仕様に合わせて更新。

### 検証結果
1. `python tools/generate_c1_greybox.py`
   - 全セクター正常生成。`Colmesh-1` は全セクター 24 tris/seg（最大 `sector_03_hamasakibashi` で **`6,120 tris`** / 溶接後 `3,072 vertices`、予算 `8,000 tris` 以下）。
2. `python tools/validate_mod.py`
   - **`PASS=6, WARN=0, FAIL=0`**（25 マテリアル、25 PNG、道路セクター 8、景観プロップ 12、退化三角形 0、法線反転 0）。
3. `.dae` `Colmesh-1` 単体検査
   - 全8セクターの `Colmesh-1` 使用マテリアルが `['c1_asphalt_road', 'c1_col_wall']` のみであることを確認。
4. `python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`
   - 古い `.cdae` キャッシュ 20 ファイルを削除し、`D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip`（63 ファイル、`5.295 MB`）へデプロイ完了。


---

## 追記: 正式クレジット表記＆全体要件・ロードマップ仕様書の策定

### 変更対象ファイルと作業内容
1. [CREDITS.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/CREDITS.md) / [README.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/README.md) / [levels/c1_loop_jp/info.json](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/levels/c1_loop_jp/info.json) / [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
   - プロジェクト体制クレジット（**企画 / 原案**: `taku`、**設計 / 主導**: `danbako`、**協力**: `BeamNG日本語非公式`）を正式に明記。詳細表記はコミュニティ募集後に決定する方針を記載。
2. [docs/ROADMAP_AND_SPEC.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/docs/ROADMAP_AND_SPEC.md)（新規作成）
   - 原案者 `taku` 氏からの全要件（2026年時点設計、C1/C2/湾岸B/K3/K1/台場11/K5大黒/4号新宿/1号羽田＋羽田連絡道、大黒・芝浦・辰巳・平和島・大井PA＋初台ガレージのスポナー、200MB前後目標・軽量化・エキスパンション・夜景・AI・ナビUI・未収録分岐の工事通行止め演出、類似標識方針）をマスター仕様書として整理。
   - 設計・主導向けの要確認論点（C2大井〜葛西の経由ルート、広域32km×18km化に伴うワールド原点の大井〜平和島付近再配置、羽田連絡道＆辰巳PAの扱い）およびフェーズ計画を明記。
3. [status.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/status.md)
   - 上記体制クレジットと次期フェーズ・要確認事項を反映。


---

## 追記: 制作メンバー募集要項の README.md 反映

### 変更対象ファイルと作業内容
1. [README.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/README.md)
   - プロジェクト体制の重複を整理し、冒頭へ正式な **「【首都高MOD作成メンバー募集中】」** セクションを追加（全体構想・200MB目標・収録路線/PA・5つの募集ロール・クリーンルーム必須ルール・体制/連絡案内）。
2. [status.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/status.md)
   - 完了事項へメンバー募集要項の `README.md` 反映を記録。


---

## 追記: フェーズ3先行4大機能の実装（エキスパンション・JCT工事通行止め・夜景PointLight・ナビUIミニマップ）

### 変更対象ファイルと実装内容
1. [tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py)
   - エキスパンション（`c1_joint_d.png`）・工事バリケード（`c1_roadwork_barricade_d.png`）・LED電光矢印板（`c1_roadwork_arrow_d.png` / `_e.png`）・工事通行止め看板（`c1_roadwork_sign_d.png`）のプロシージャルPNGを追加。
   - 共有プロップ `c1_roadwork_closed_set.dae`（カラーコーン6本・紅白バリケード2基・工事通行止め看板・LED電光矢印板・アンバー警告灯、幅 ±0.45m）を生成。
   - C1上の未収録分岐となる主要8箇所（江戸橋・京橋・汐留・浜崎橋・一ノ橋・谷町・霞が関ランプ・竹橋）の路肩安全帯（`u = ±9.85m`, `collisionType: "None"`）へ工事規制キット＋アンバー警告灯を配置。
   - 夜景対応として、影なし軽量 `PointLight` 231灯（街灯80m毎の暖白灯・トンネル30m毎のナトリウム灯・工事箇所アンバー灯）を追加。
2. [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
   - 高架区間 50m 毎（橋脚スパン）に補間サンプル `lerp_sample` を用いて 0.6m 幅のエキスパンションジョイント帯を分割生成（Visual 路面 ＋ 12辺水密 `Colmesh-1` 両対応、段差・T-junction ゼロ）。
   - 専用物理モデル `levels/c1_loop_jp/groundModels/c1_expansion_joint.json`（`C1_EXPANSION_JOINT`: `collisiontype: "RUMBLE_STRIP"`, `roughnessCoefficient: 0.22`）と 4 種の新規マテリアル（`c1_expansion_joint`, `c1_roadwork_barricade`, `c1_roadwork_arrow`, `c1_roadwork_sign`）を追加し、ビル窓 `emissiveFactor` を夜間向けに強化。
   - ナビゲーションUI用ミニマップ `levels/c1_loop_jp/minimap/c1_minimap.png` (1024×1024 px) を生成し、`info.json` に `"minimap"` 配列（`size: [8000, 8000], offset: [-4000, 4000]`）を定義。
3. [tools/validate_mod.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/validate_mod.py)
   - `groundModels/c1_expansion_joint.json`、`minimap/c1_minimap.png`、`c1_expansion_joint` マテリアルおよび `info.json` `"minimap"` 定義の実在チェックを追加。

### 検証・デプロイ結果
- `python tools/generate_c1_greybox.py`: 全8セクター正常生成（`Colmesh-1` 最大 `sector_03` = `7,344 tris <= 8,000`、`PointLight` 231灯、工事通行止め 8箇所）
- `python tools/validate_mod.py`: **`PASS=6, WARN=0, FAIL=0`**（29 マテリアル、3,691 オブジェクト、景観プロップ 13、31 PNG）
- `python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`: 71 ファイル、`5.509 MB` の ZIP を生成し実機 mods フォルダへデプロイ完了


---

## 追記: Phase 4 首都高フルネットワーク一括実装（全10路線・15 JCTランプ・5大PA・初台ガレージ）

### 変更対象ファイルと実装内容
1. [data/shutoko_network.json](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/data/shutoko_network.json)（新規作成）& [data/c1_centerline.json](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/data/c1_centerline.json)
   - 共通ワールド原点を東京湾/大井・平和島付近（`35.6000, 139.7500`）へ統一（全エリアを原点 ±20km 以内に収め32bit浮動小数点ジッターを防止）。
   - 拡張9路線（1号羽田、K1横羽＆K3狩場、湾岸線B、11号台場、K5大黒、東海JCT分岐、K6川崎、4号新宿、C2中央環状 大井〜山手トンネル〜葛西）、15 JCT立体ランプ、6拠点（大黒PA・初台ICガレージ・芝浦PA・辰巳PA・平和島PA・大井PA）、未収録分岐工事規制15箇所を定義。
2. [tools/network_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/network_builder.py)（新規作成）
   - 開区間スプライン生成、3次エルミート JCTランプ生成＆本線壁自動開口（`open_left` / `open_right`）、壁開口対応の12辺水密 `Colmesh-1`（`add_colmesh_profile_ex`）、PA/ガレージ水密広場生成（`build_pa_garage_meshes`）を実装。
3. [tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py)
   - 50km×50km 東京〜横浜地面・東京湾・皇居座標追従、共有プロップ3種（`c1_bridge_pylon.dae` / `c1_pa_building.dae` / `c1_garage_building.dae`）追加、全路線道路点回避グリッド（40mハッシュ）＆路線密度切り替えに対応。
4. [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py) / [tools/validate_mod.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/validate_mod.py) / [tools/build_mod_zip.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/build_mod_zip.py)
   - C1＋全拡張路線＋JCTランプ＋PA/ガレージの一括生成・44km×44km全域カラーミニマップ＆プレビュー生成・全域 AI/GPS グラフ連結（`6,395` Waypoints, `49` セグメント）を統合。

### 検証結果
- `python tools/generate_c1_greybox.py`: 総延長 **約 `142.50 km`**（C1 `14.30km` + R1 `12.57km` + K1/K3 `18.02km` + 湾岸B `34.26km` + 台場 `2.57km` + K5 `3.14km` + 東海分岐 `1.25km` + K6 `2.70km` + 新宿 `5.12km` + C2 `41.80km` + JCTランプ15本）、全96セクター/プロップ生成成功（`Colmesh-1` 最大 `7,248 tris <= 8,000`）。
- `python tools/validate_mod.py`: **`PASS=6, WARN=0, FAIL=0`**（83 NDJSONファイル、16,707 オブジェクト、6,395 Waypoints、道路セクター=96、景観プロップ=16、31 PNG）。
- `python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`: 231 ファイル、**`24.516 MB`**（目標 200MB 以内を大きく下回る超軽量サイズ）を生成し、古い `.cdae` キャッシュ 21 ファイルを削除して実機デプロイ完了。


---

## 追記 (2026-12-10): R1〜R4 JCT空中ブツ切れ＆V字合流罠の根治・長大橋2主塔化・5大PA/初台ガレージ刷新・AI連結＆検証強化

### 背景と課題
Phase 4 実機テストおよびスクリーンショット検証により、以下の4領域（R1〜R4）の構造的課題が特定されました。
1. **R1（JCT空中ブツ切れ＆V字合流罠）**: `data/shutoko_network.json` の10箇所で `side_a`/`side_b` フラグが反転してランプが本線中央を横断していたほか、開区間の終端（18箇所）に `Colmesh-1` 終端壁がなく空中転落する箇所、ランプ側の壁が開かず本線内に `-2.2m` めり込んで V字衝突壁を形成する箇所、`mark_open` の `n_s > 800` 誤判定によるラップアラウンド開口、`tunnel` 開口時の天井欠落、および `jct_kasai`/`jct_honmoku` の急屈曲（最小半径 `5.9m`/`9.4m`）が存在していました。
2. **R2（長大橋主塔乱立＆垂直ポールケーブル）**: `idx % 20 == 10` ループにより鶴見つばさ橋・横浜ベイブリッジ・レインボーブリッジに主塔が3〜7基乱立し、ケーブルが垂直角柱で描画されていました。
3. **R3（5大PA・初台ICガレージの床マテリアル＆隙間/はみ出し）**: 駐車場床に本線白線付き `c1_asphalt_road` が使われており、直線2点押し出しにより湾曲PA（芝浦PA等）で最大 `4.10m` の隙間や `0.14m` のZファイティング、初台ガレージの始点 `-47.5m` はみ出しが発生していました。
4. **R4（AI連結欠落・自動検証不足）**: `map.json` のランプ接続が片側1点のみのため全Waypointsの約1/3しか連結されておらず、`validate_mod.py` にも上記幾何・水密性・長大橋・PA・AI連結の直接検査が未実装でした。

### 変更対象ファイルと根本修正内容

#### 1. R1: JCT空中ブツ切れ＆V字合流罠の根治
- [data/shutoko_network.json](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/data/shutoko_network.json)
  - 反転していた10箇所（`jct_shibaura`, `jct_ariake`, `jct_showajima`, `jct_tokai`, `jct_daishi_k6`, `jct_ukishima`, `jct_namamugi`, `jct_daikoku`, `jct_oi`, `jct_nishishinjuku`）の `side_a` / `side_b` フラグを修正。
  - `b_wangan` を葛西東 (`b_kasai_east`) および本牧南 (`b_honmoku_south`) へ延伸し、`jct_kasai` / `jct_honmoku` を緩やかな `end_to_side` 合流へ変更。
  - `jct_daishi_k6`・`jct_shibaura`・`jct_miyakezaka` へ適切なオフセットを設定。
  - `r4_hatsudai_garage` を追加して初台ガレージ（`garage_hatsudai`）の路線端はみ出しを解消し、`roadwork_closures` の重複エントリを整理。
- [tools/network_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/network_builder.py)
  - `build_open_route_samples` の区間 `structure` 伝播を修正し、橋梁・掘割・高架の境界を正確化。
  - `mark_open` の閉ループ誤判定（`n_s > 800`）を廃止し、明示的な `closed` フラグ制御へ移行。
  - `45m` 接線一致ゴアフレア＋可変幅（`half_w_l`, `half_w_r`）補間を実装し、全15 JCTで **`minR >= 36.9m`・接続角 `0.00°`** を達成。
  - 幾何クリアランス判定により本線側・ランプ側双方の壁を自動開口し、本線車道内へのランプ壁侵入を完全に根絶。
  - `tunnel` 区間開口時（`jct_miyakezaka`, `jct_nishishinjuku` 等）に `Colmesh-1` 天井（`5.2..5.8m`）および対向壁を保持しつつ T-junction を解消し、開口遷移断面・未接続終端壁を完全水密化（**奇数境界エッジ `0`・本線車道侵入 `0`**）。

#### 2. R2: 長大橋2主塔＋斜めケーブル刷新
- [tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py)
  - 旧 `idx % 20 == 10` による主塔乱立ループを廃止。
  - `_add_slanted_beam` および曲線桁3D座標から各主塔ローカル座標系（`(R_h, T_h, Z_UP)`）への逆変換を実装し、垂直ポールケーブルを完全排除。
  - **鶴見つばさ橋**（中央1面A型タワー）、**横浜ベイブリッジ**（H型ツインタワー＋2面斜張ケーブル）、**レインボーブリッジ**（H型ツインタワー＋懸垂メインケーブル＆補助ステイ）を各橋 **2基・計6基**（`scale: [1, 1, 1]`、主塔間隔 `250..600m`）で出力するよう刷新。

#### 3. R3: 5大PA・初台ICガレージ刷新
- [tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py) / [tools/network_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/network_builder.py) / [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
  - 専用プロシージャルPNGおよびマテリアル **`c1_pa_asphalt`**・**`c1_pa_parking`** を新設し、本線白線を含む `c1_asphalt_road` を全6 PA/ガレージ（大黒・芝浦・辰巳・平和島・大井・初台ICガレージ）から完全排除。
  - 曲線本線サンプル追従押し出し＋面一シーム（`Visual`: `main_half_w` / `Colmesh-1`: `main_half_w - 0.14`）により、湾曲PAの隙間・Zファイティングを解消。
  - PA棟・3連ガレージ棟および出入口案内灯（12灯）を刷新。

#### 4. R4: 統合配線・AI連結修正・`validate_mod.py` 強化・ビルド/デプロイ
- [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
  - 分割セクター（`sector_03`, `sector_06` の `_p2.dae`）を含め全セクターで `Colmesh-1 <= 8,000 tris` を維持。
  - `map.json` のランプ接続ロジックを双方向・クロスレーン接続へ修正し、**`6,461 / 6,461` Waypoints 単一連結成分 & 全線双方向C1到達** を達成。
- [tools/validate_mod.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/validate_mod.py)
  - 全15 JCT・全18路線終端・`Colmesh-1` 水密性（奇数境界エッジ `0`）＆本線車道非侵入（侵入 `0`）の `.dae` 直接検証、長大橋3橋（各2基＋斜めケーブル＋`scale: [1,1,1]`）、全6 PA/ガレージ専用マテリアル（`c1_asphalt_road` 排除）、および AI 単一連結成分・双方向C1到達検証を追加。

### 最新検証・デプロイ結果（Python 3 標準ライブラリのみ・外部依存ゼロ）
1. **`python tools/generate_c1_greybox.py`**:
   - 終了コード `0`（総延長 約 **`143.77 km`**、道路セクター **`98`**、景観プロップ **`22`**、Waypoints **`6,461`**、`map.json` セグメント **`106`**）。
2. **`python tools/validate_mod.py`**:
   - **`PASS=9, WARN=0, FAIL=0`**（終了コード `0`）。
3. **`python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`**:
   - `245` ファイル、**`27.881 MB`**（`28,550.4 KB` / `29,235,645 bytes`）の ZIP パッケージを生成し、古い `.cdae` キャッシュ **`112` ファイル** を自動パージして実機 mods フォルダへデプロイ完了。

---

## 追記 (2026-12-10): 全15 JCT 左車線(+T)/右車線(-T) 完全分離＆混在車線自動検知の実装

### 変更背景
実機スクリーンショットにて、片側・双方向が1本の非分離ランプ (`12m`, `has_median=False`) に混在して接続されている箇所や、狭いゴアテーパ上で4車線用テクスチャ (`c1_asphalt_road`) の白線・黄色線が縞状に圧縮される問題が確認されました。そのため、JCTの道路接続に集中し、LHT（左側通行）で **左車線 (`LEFT`: `u < 0`, `+T`) と右車線 (`RIGHT`: `u > 0`, `-T`) を物理メッシュ・テクスチャ・AIナビのすべてで厳密分離** し、混在車線を自動検知する仕組みを実装しました。

### 変更対象ファイルと修正内容
1. [data/shutoko_network.json](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/data/shutoko_network.json)
   - `jct_daishi_k6` の `offset_a_m` を `-90.0` → **`-240.0`** へ調整し、`r1_haneda` 終端側での分岐・オーバーパスクリアランスを確保。
2. [tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py)
   - 片方向2車線ランプ専用テクスチャ `c1_ramp_asphalt_d.png`（512×512: 黄色センターラインなし、両外側白実線＋中央白破線）と、ゴア部専用無地テクスチャ `c1_asphalt_plain_d.png`（256×256: 白線なし）を追加。
3. [tools/network_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/network_builder.py)
   - `lane_flow_vector` / `lane_outer_side` および `build_jct_connectors` を新規実装し、全15 JCT を `dual_axial` 1本 (`jct_daishi_yokohane`, `21m`, `has_median=True`) ＋ `oneway` **28本**（各 `8.0m`, `has_median=False`）＝ **計29コネクタ** として生成。
   - `END_TO_SIDE` 13箇所は終端側 Y字ノーズ分離（28m直線スタブ）＋側方本線への同サイド平面ゴア接続＋反対サイド **3スパンC1連続立体オーバーパス**（`+6.8m..+7.6m` 跨線橋、非対称ハンドル＋早期上昇対応）を構築し、全ランプでペアランプ間のネイティブ3D離隔（`dxy >= 8.5m` または `|dz| >= 5.2m`）を達成（`minR >= 35.2m`, `maxG <= 5.13%`）。
   - `SIDE_TO_SIDE` (`jct_nishishinjuku`) を `r4.RIGHT -> c2.RIGHT`（C2東側迂回 `minR=35.2m, maxG=1.92%`）と `c2.LEFT -> r4.LEFT`（C2西側〜R4[18]高架下10m通過〜R4北側合流 `minR=43.3m, maxG=1.63%`）の2系統へ分離し、本線干渉ゼロ・ペア干渉ゼロ・初台〜C2〜C1 のAI有向閉路確立を実現。
   - `_apply_oneway_side_openings` で側方合流・分岐部の壁開口と `col_ext=0.35`（トンネル天井ボウタイ法線反転防止）を適用し、`build_route_segment_meshes`（Visual / LOD / `Colmesh-1`）が `is_gore` に `c1_asphalt_plain`、片方向ランプ本線に `c1_ramp_asphalt` を割り当て `c1_asphalt_road` を完全に使わないよう改修。
4. [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py)
   - `main.materials.json` に `c1_ramp_asphalt` / `c1_asphalt_plain` を登録。
   - JCT生成を `network_builder.build_jct_connectors` に切り替え、AI `map.json` の全 `shutoko_ramp_*` セグメントを `oneWay: true, autoLanes: false, lanesLeft: 2, lanesRight: 0` とし、`LEFT` (`wp_outer_` / `wp_*_fwd_`)・`RIGHT` (`wp_inner_` / `wp_*_rev_`) を厳密に連結。
5. [tools/validate_mod.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/validate_mod.py)
   - `check_network_jct_integrity` を29コネクタ・Y字ノーズ分離対応へ更新し、**6項目の車線分離・混在車線自動検知テスト（`check_lane_separation_integrity`）** を追加（非分離双方向ゼロ、LHT始終端方向一致 `dot >= 0.95`、逆車線空間侵入ゼロ、ペアランプ3Dクリアランス、専用舗装・`c1_asphalt_road` 排除、AI `map.json` LHT車線一致）。

### 検証・デプロイ結果（実測値）
1. **`python tools/generate_c1_greybox.py`**（終了コード `0`）:
   - 総延長 約 **`160.93 km`**、道路セクター **`112`**（`dual_axial=1`, `oneway=28`）、AI Waypoints **`7,104`**、`map.json` セグメント **`64`**。
2. **`python tools/validate_mod.py`**（終了コード `0`）:
   - **`PASS=10, WARN=0, FAIL=0`**（全10テスト合格、混在車線 `0` 件、全112 `.dae` `Colmesh-1` 奇数境界エッジ `0`、本線壁侵入 `0`）。
3. **`python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`**（終了コード `0`）:
   - 格納ファイル **`261`**、サイズ **`30.084 MB`**（`30,805.6 KB` / 目標200MB以下）、古い `.cdae` キャッシュ **`119` ファイル** を自動削除し `D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip` へデプロイ完了。




---

## 2026-12-11: 合流ゴア穴塞ぎ・背景強化・ジョイントFFB段差・オービス15基実装 & 検証 (PASS=14, WARN=0, FAIL=0)

ユーザーからの4件のフィードバック（合流部の穴、背景の寂しさ、ジョイント通過時のハンコンFFB振動、オービス追加）に対応しました。

### 変更内容と修正意図

1. **合流・分岐ゴア部の床/壁穴塞ぎ ([tools/network_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/network_builder.py), [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py))**
   - **背景**: 一方通行ランプ (`oneway`) が本線側壁を開口した箇所で、本線外縁とランプ床外縁の間に最大 `0.54m..1.95m` の隙間が生じていた。
   - **実装**: `_apply_oneway_side_openings` で記録した開口区間をもとに、新規ヘルパー `_add_gore_bridge_aprons` を `build_route_segment_meshes` 末尾に組み込み、本線外縁を跨ぐ水密エプロン箱 (`v = -0.60..-0.004m`, `c1_asphalt_plain`) とゼブラクッション/ブルノーズ (`c1_chevron_sign` / `c1_col_wall`) を Visual・`Colmesh-1` 両方へ生成。
   - **溶接拡張**: `add_colmesh_profile_ex` に `road_v_a` / `road_v_b` と4高さ `add_strip` を導入し、段差付きジョイント接続でも `odd_edges == 0` の完全水密を維持。

2. **背景・ランドマーク・夜景強化 ([tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py), [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py))**
   - **新規テクスチャ/プロップ**: `c1_tokyo_ground_e.png`（地表面夜景グリッド発光）、`c1_warehouse_d.png`、`c1_skytree_tower.dae`、`c1_landmark_yokohama.dae`、`c1_ferris_wheel.dae`、`c1_port_crane.dae`、`c1_cargo_ship.dae`、`c1_warehouse_bay.dae`、`c1_street_tree.dae` をクリーンルーム手続き生成。
   - **景観配置**: `40m` 道路非侵入グリッド判定のもとで都市スカイライン群（新宿・丸の内・汐留/六本木・品川・みなとみらい・お台場）、埠頭クレーン・倉庫群・東京湾/横浜港コンテナ船・羽田ターミナル群を配置。沿道ビル密度も強化し、`theLevelInfo` の `visibleDistance` / `visibleDistanceTeleport` を `5500` へ引き上げ（全背景物は `collisionType="None"`）。

3. **エキスパンションジョイント FFB 物理段差 ([tools/network_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/network_builder.py), [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py))**
   - **実装**: ジョイント帯の `Colmesh-1` を 3分割の 3D 物理段差（`0.000m -> -0.024m -> +0.016m -> 0.000m`）に変更し、`groundModels/c1_expansion_joint.json` の `C1_EXPANSION_JOINT.roughnessCoefficient` を `0.48`（`staticFrictionCoefficient=0.80`, `slidingFrictionCoefficient=0.56`）へ設定。`Colmesh-1` ポリゴン予算 (`<= 8,000 tris`) 内に収めるため拡張路線チャンク長を `130 -> 110` へ調整。

4. **首都高オービス15基実装 ([tools/scenery_builder.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/scenery_builder.py), [tools/generate_c1_greybox.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/generate_c1_greybox.py))**
   - **実装**: `Sector_Orbis` SimGroup に15箇所（C1/湾岸/横羽/1号羽田/4号新宿等）の門型オービス (`c1_orbis_gantry.dae`)、250m上流の警告看板 (`c1_orbis_warn_sign.dae`, `c1_orbis_warn_d.png`)、初期消灯の赤色発光 `PointLight`、および BeamNG 標準 `gameplay/speedTraps.lua` 対応の `BeamNGTrigger` (`speedTrapType="speed"`, `luaFunction="onBeamNGTrigger"`, `speedLimitTolerance=8.333`) を配置。

5. **自動検証拡充・再生成・ZIPデプロイ ([tools/validate_mod.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/validate_mod.py), [tools/build_mod_zip.py](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/tools/build_mod_zip.py))**
   - `check_merge_gore_watertightness`, `check_expansion_joint_ffb`, `check_orbis_speedtraps`, `check_enriched_background` の4項目を追加。

### 検証結果
- **生成 (`python tools/generate_c1_greybox.py`)**: 正常終了（総延長 約 `160.93 km`、沿道ビル `8,020`、環境オブジェクト `191`、AI `7,104 Waypoints` / `64 map.json segments`）。
- **品質検証 (`python tools/validate_mod.py`)**: **`PASS=14, WARN=0, FAIL=0`**
  - 合流・分岐ゴアエプロン水密性: 30側方箇所・384点検証・最大隙間 `0.014m <= 0.15m`
  - エキスパンションジョイント FFB 物理段差検証: 4ファイル検査・`roughness=0.48`・最大振幅 `22.2mm`
  - 首都高オービス: `15基` (`BeamNGTrigger` / `PointLight` / 門型 / 予告看板)
  - 背景ランドマーク・湾岸群・夜景強化: `Skytree=1, ランドマークT=1, 観覧車=3, クレーン=25, コンテナ船=11, 倉庫=1019, 街路樹=695`
  - 道路セクター `.dae = 124`, 景観プロップ `.dae = 31`, PNG `= 43`, シーンオブジェクト `= 23,307` (`TSStatic=14,912`)
- **パッケージング & デプロイ (`python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`)**:
  - 出力: `dist/beamng_jp_c1_loop.zip` (`298 ファイル`, `32.257 MB` / `33030.7 KB`)
  - 古い `.cdae` キャッシュ (`133 ファイル`) を削除し、`D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip` へ反映完了。
