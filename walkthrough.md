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
