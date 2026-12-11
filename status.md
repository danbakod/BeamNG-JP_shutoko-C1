# プロジェクト現在地 (status.md)

## 1. 概要
- **プロジェクト名**: BeamNG.drive 首都高C1＆首都圏ネットワークマップMOD（BeamNG日本語非公式コミュニティ版 / 現行MVPレベルID: `c1_loop_jp`）
- **体制・クレジット**:
  - **企画 / 原案**: `taku`
  - **設計 / 主導**: `danbako`
  - **協力**: `BeamNG日本語非公式`（詳細なクレジット表記はメンバー募集後に確定）
- **全体構想・時代設計**: **2026年時点** 基準（C1、C2大井〜葛西、湾岸線 葛西〜本牧、K3狩場線＆K1横羽線、11号台場線、K5大黒線、4号新宿線 初台〜三宅坂、1号羽田線＆羽田連絡道、PA5箇所＋初台ガレージ、容量200MB前後目標、未接続分岐は工事通行止め）。詳細は [docs/ROADMAP_AND_SPEC.md](file:///d:/Antigravity_Workspace/Development/BeamNG_JP/C1/docs/ROADMAP_AND_SPEC.md) 参照。
- **目的**: Assetto Corsa「SRP」コンバート版等の課題（重い処理・ガードレールが車を食う物理バグ・権利関係の不透明さ）を解決し、**軽量・クリーンな権利関係・正しい物理判定**を備えた日本コミュニティ主導のオープンソース首都高マップMODを GitHub で共同開発・公開すること。
- **技術スタック**:
  - **マップ / エンジン仕様**: BeamNG.drive ネイティブレベル構造（`info.json`, `map.json`, Materials v1.5 `main.materials.json`, NDJSON形式 `items.level.json`, Collada 1.4.1 `.dae` + `base00`/`start01`/`Colmesh-1`）
  - **景観・プロップ生成**: `tools/scenery_builder.py`（共有プロップ22種 + PBR Normal/Roughness/Emissive プロシージャルPNG + `collisionType: "None"` 自動配置）
  - **AI / マルチプレイ**: 左側通行（`roadRules.rightHandDrive: true`）＋ `BeamNGWaypoint`（`7,104` 点、単一連結成分 `7,104 / 7,104`）& `map.json`（`64` セグメント、全線双方向C1到達）、BeamMPサーバー設定テンプレート（`beammp/ServerConfig.example.toml`）
  - **ビルド・検証ツール**: Python 3 標準ライブラリのみ（外部依存ゼロ）
  - **CI/CD**: GitHub Actions (`.github/workflows/ci.yml`)
  - **ライセンス**: デュアルライセンス（コード・ツール類: MIT / 3D・マップ・テクスチャアセット: CC BY-NC-SA 4.0）

---

## 2. 現状 (完了事項 / TODOリスト)

### 完了事項（最新 2026-12-10: 全15 JCT 左車線(+T)/右車線(-T) 完全分離＆混在車線自動検知）
- [x] **全15 JCT の片方向2本ランプ分離＋立体オーバーパス構造**（`data/shutoko_network.json`, `tools/network_builder.py`, `tools/generate_c1_greybox.py`）
  - LHT基準（`LEFT`: `u < 0` / `+T` / `open_left`、`RIGHT`: `u > 0` / `-T` / `open_right`）を厳密化し、13箇所の `END_TO_SIDE` JCT＋`jct_nishishinjuku`（`SIDE_TO_SIDE`）を **28本の独立片方向 8.0m ランプ（`_out` / `_in`）＋ `jct_daishi_yokohane`（直結1本、`has_median=True`）＝計29コネクタ** へ分離。
  - `END_TO_SIDE` 終端側は 28m Y字ノーズ分離、`M` 側方は同サイド平面ゴア＋反対サイド **3スパンC1連続立体オーバーパス（`+6.8m..+7.6m` 跨線橋）** を構築（全ランプ `minR >= 35.2m`, `maxG <= 5.13%`）。
  - `jct_nishishinjuku` は `_out` (`r4.RIGHT -> c2.RIGHT`, C2東側経由 `minR=35.2m, maxG=1.92%`) と `_in` (`c2.LEFT -> r4.LEFT`, R4高架下10m通過〜北側経由 `minR=43.3m, maxG=1.63%`) に分離し、初台IC〜C2〜C1 のAI有向閉路および両ランプ3D離隔を完全に確保。
  - 街並み・高速本線への車道侵入およびペアランプ間の同一高度干渉（`<8.5m` & `|Δz|<5.2m`）をゼロ化。
- [x] **片方向ランプ・ゴア専用テクスチャ追加**（`tools/scenery_builder.py`, `tools/generate_c1_greybox.py`, `tools/network_builder.py`）
  - `c1_ramp_asphalt`（`c1_ramp_asphalt_d.png` 512x512: 黄色センターラインなし・両外側白実線＋中央白破線）と `c1_asphalt_plain`（`c1_asphalt_plain_d.png` 256x256: 無地アスファルト）を追加し、全28本の片方向ランプ Visual / LOD / `Colmesh-1` から `c1_asphalt_road` を完全排除。
- [x] **混在車線自動検知6項目（`check_lane_separation_integrity`）＆ AI `map.json` 完全一致リンク**（`tools/validate_mod.py`, `tools/generate_c1_greybox.py`）
  - AI `map.json` の全 `shutoko_ramp_*` セグメントを `oneWay=true, autoLanes=false, lanesLeft=2, lanesRight=0` に統一し、`LEFT` (`wp_outer_` / `wp_*_fwd_`) と `RIGHT` (`wp_inner_` / `wp_*_rev_`) を厳密に連結。
  - `validate_mod.py` に6項目の車線分離・混在車線自動検知テストを追加し、**`PASS=10, WARN=0, FAIL=0`** を達成。
  - **最新ビルド＆デプロイ実測**: `python tools/generate_c1_greybox.py`（総延長 約 `160.93 km`, 道路セクター `112`, Waypoints `7,104`, `map.json` セグメント `64`）→ `python tools/validate_mod.py`（`PASS=10, WARN=0, FAIL=0`）→ `python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`（`261` ファイル、**`30.084 MB`**、`.cdae` キャッシュ `119` ファイル削除済み）。

### 完了事項（過去 2026-12-10: R1〜R4 JCT・長大橋・PA/ガレージ・AI連結・品質検証 抜本改修）
- [x] **R1: JCT空中ブツ切れ＆V字合流罠の根治**（`data/shutoko_network.json`, `tools/network_builder.py`）
  - `data/shutoko_network.json`: 反転していた10箇所の `side_a`/`side_b` フラグ修正、`b_wangan` の葛西東 (`b_kasai_east`)・本牧南 (`b_honmoku_south`) 延伸による `jct_kasai` / `jct_honmoku` の緩曲線 `end_to_side` 合流化、`jct_daishi_k6`・`jct_shibaura`・`jct_miyakezaka` のオフセット設定、`r4_hatsudai_garage` 追加による初台ガレージの端はみ出し解消、`roadwork_closures` 重複整理。
  - `tools/network_builder.py`: `build_open_route_samples` 構造伝播修正、`mark_open` 閉ループ誤判定廃止、45m接線一致ゴアフレア＋可変幅補間（`minR >= 36.9m`, 接続角 `0.00°`）、幾何クリアランス判定による本線＆ランプ双方の壁開口、`tunnel` 開口時の `Colmesh-1` 天井保持・T-junction解消、遷移断面・終端壁の完全水密化（奇数境界エッジ `0`、本線車道侵入 `0`）。
- [x] **R2: 長大橋2主塔＋斜めケーブル刷新**（`tools/scenery_builder.py`）
  - 旧 `idx % 20 == 10` 主塔乱立ループを廃止し、`_add_slanted_beam` ＋ 曲線桁3D座標逆変換により鶴見つばさ橋（中央1面A型タワー）、横浜ベイブリッジ（H型ツインタワー＋2面斜張）、レインボーブリッジ（H型ツインタワー＋懸垂＆補助ステイ）を各橋2基・計6基（`scale: [1,1,1]`, 間隔 `250..600m`）で出力。垂直ポールケーブルを完全排除。
- [x] **R3: 5大PA・初台ICガレージ刷新**（`tools/scenery_builder.py`, `tools/network_builder.py`, `tools/generate_c1_greybox.py`）
  - 専用プロシージャルPNG・マテリアル `c1_pa_asphalt`・`c1_pa_parking` を新設し、`c1_asphalt_road` を全6 PA/ガレージから完全排除。曲線本線サンプル追従押し出し＋面一シームにより湾曲PAの隙間・Zファイティングを解消し、PA棟・3連ガレージ棟・案内灯（12灯）を刷新。
- [x] **R4: 統合配線・AI連結修正・`validate_mod.py` 強化・実機デプロイ**（`tools/generate_c1_greybox.py`, `tools/validate_mod.py`, `tools/build_mod_zip.py`）
  - `tools/generate_c1_greybox.py`: 分割セクター（`sector_03`, `sector_06` の `_p2.dae`）含む `Colmesh-1 <= 8,000 tris` を維持し、`map.json` の双方向/クロスレーンランプ接続を修正（**`6,461 / 6,461` Waypoints 単一連結成分 & 全線双方向C1到達**）。
  - `tools/validate_mod.py`: 全15 JCT・全18路線終端・`Colmesh-1` 水密性＆壁非侵入直接検証、長大橋3橋（各2基＋斜めケーブル）、6 PA専用マテリアル、AI単一連結成分検証を追加。
  - **最新ビルド＆検証結果**（Python 3 標準ライブラリのみ・外部依存ゼロ）:
    - `python tools/generate_c1_greybox.py`: 終了コード `0`（総延長約 `143.77 km`, 道路セクター `98`, 景観プロップ `22`, Waypoints `6,461`, `map.json` セグメント `106`）
    - `python tools/validate_mod.py`: **`PASS=9, WARN=0, FAIL=0`**（終了コード `0`）
    - `python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"`: `245` ファイル、**`27.881 MB`**（`28,550.4 KB` / `29,235,645 bytes`）、古い `.cdae` キャッシュ `112` ファイルを自動パージして実機デプロイ完了。

### 完了事項 (Phase 4 首都高フルネットワーク初期構築・全路線/PA/ガレージ統合)
- [x] **首都高全路線ネットワーク（2026年時点構想・総延長 約142.50km）の一括実装**（`data/shutoko_network.json`, `tools/network_builder.py`, `tools/generate_c1_greybox.py`）
  - **収録路線（10路線・道路セクター96・15 JCT立体接続ランプ）**: C1都心環状線 (`14.30km`) + 1号羽田線 (`12.57km`) + K1横羽＆K3狩場線 (`18.02km`) + B湾岸線 (`34.26km`, 3+3車線 25m幅・羽田海底トンネル・鶴見つばさ橋・横浜ベイブリッジ) + 11号台場線 (`2.57km`, レインボーブリッジ) + K5大黒線 (`3.14km`) + 東海JCT湾岸分岐線 (`1.25km`) + K6川崎線 (`2.70km`) + 4号新宿線 (`5.12km`) + C2中央環状線 大井JCT〜葛西JCT (`41.80km`, 山手トンネル含む)
  - **5大PA ＋ 初台ICガレージ収録（計6拠点＋C1既存6スポーン＝全12スポーン）**: 大黒PA（初期デフォルト）、初台ICガレージ、芝浦PA、辰巳PA、平和島PA、大井PA。PA/ガレージ棟・夜間照明・本線壁自動開口＋水密駐車広場を実装
  - **壁開口 JCT 接続・50km東京〜横浜ベース・大型長大橋主塔**: JCT/PA接続部は前後外壁を自動開口し、3次エルミート曲線ランプで段差・壁塞ぎゼロ接続（最大勾配 `1.74%`）。レインボー/つばさ/ベイブリッジへ主塔ゲートタワー (`c1_bridge_pylon.dae`) 配置
  - **全域AIトラフィック・ナビゲーションUI**: `6,395` Waypoints / `49` `map.json` セグメント（JCTランプ連結済み）、44km×44kmカラーミニマップ (`minimap/c1_minimap.png`) ＆ `c1_preview.png` 更新
  - **情景＆夜間＆物理**: 街灯 `1,649` 基、影なし `PointLight` `1,149` 灯、工事通行止め `14` 箇所、沿道ビル `2,445` 棟、全セクター `Colmesh-1` 最大 `7,248 tris <= 8,000`
- [x] Gitリポジトリ初期化 (`main` ブランチ) ＆ リモート登録 (`https://github.com/danbakod/BeamNG-JP_shutoko-C1.git`) および公開プッシュ済み
- [x] **壁こすり時の乗り上げ・壁貫通・壁上/壁外走行バグの根本修正**（`tools/generate_c1_greybox.py`, `tools/validate_mod.py`, `docs/PHYSICS_AND_OPTIMIZATION.md`）
  - **水密12辺マニフォールド `Colmesh-1` 化 + 頂点溶接**: 路面・中央分離帯・左右壁・外殻をT-junctionゼロの12辺連続閉断面（24 tris/seg）へ再構成し、セクター境界の内部エンドキャップを全廃
  - **壁コリジョン高さ＆位置整合**: 見た目Wビームガードレール前面（`±10.36m`）にコリジョン内面を揃え、外壁高さを高架 **`2.8m`**・掘割(`trench`)/トンネル(`tunnel`) **`5.2m`**（天井含む）・中央 **`1.45m`** へ引き上げ（`Colmesh-1` 最大 `6,120 tris`）
  - **壁登り防止・低摩擦 groundModel (`C1_GUARDRAIL`) 導入**: 高摩擦な `CONCRETE`（`ASPHALT` エイリアス, 摩擦 `0.98`）を衝突壁から外し、`levels/c1_loop_jp/groundModels/c1_guardrail.json`（静止摩擦 `0.25` / 動摩擦 `0.14` / `collisiontype: "METAL"`）＋専用マテリアル `c1_col_wall` を適用
- [x] デュアルライセンス（`LICENSE-CODE`, `LICENSE-ASSETS`）および出典管理（`CREDITS.md`）整備
- [x] コミュニティ開発ドキュメント（`README.md`, `CONTRIBUTING.md`, `docs/PHYSICS_AND_OPTIMIZATION.md`, `docs/LICENSING_AND_RIGHTS.md`, `docs/BEAMMP_SETUP.md`）および GitHub テンプレート整備
- [x] 実寸・実標高ベース C1 閉ループ中心線データ作成（`data/c1_centerline.json`、総延長 `14,295.4 m`、8セクター分割、**全幅 `21.0m` / 1車線 `3.85m` × 2＋路肩**、スポーン地点6箇所）
- [x] **スポーン向き（左車線・順走）修正**（`tools/generate_c1_greybox.py`）: `spawn.lua` 側のZ軸180度反転 (`* quat(0,0,1,0)`) を相殺するよう `SpawnSphere` 向きを補正し、外回り/内回りとも左側車線から正方向へ発進するよう修正
- [x] **21.0m ワイド道路対応 & PBR リアリティ刷新**（`tools/generate_c1_greybox.py`, `tools/scenery_builder.py`）
  - `Colmesh-1` は従来の滑らか連続ソリッド壁・路面厚0.6mのまま完全維持
  - 中央分離帯を **低い縁石 (`0.24m`) ＋ 2段金属ガードレール ＋ 支柱・スリム防眩板・オレンジ反射デリネータ** へ刷新
  - 外側壁を **下部コンクリート地覆 ＋ 立体金属Wビームガードレール（Normal/Roughness PBR）＋ アルミ防音壁パネル＆金属笠木** へ刷新、シェブロンは壁上へ移設し車道はみ出しゼロ
  - 街灯・門型案内標識ガントリー・高架T字橋脚・路面白線・AI Waypoint (`±4.90m`, `scale 4.1`)・沿道ビル離隔（`>= 22m`）をすべて 21.0m 幅へ整合
- [x] **正式クレジット＆全体要件・ロードマップ仕様書 (`docs/ROADMAP_AND_SPEC.md`) 整備**
  - 企画/原案: `taku`、設計/主導: `danbako`、協力: `BeamNG日本語非公式` を `CREDITS.md`・`README.md`・`info.json`・`generate_c1_greybox.py` へ明記
  - 2026年時点ベース・収録対象路線・5PA＋初台ガレージ・200MB目標・工事通行止め・エキスパンション・夜景・AI/ナビUI要件を仕様書化
- [x] **メンバー募集要項を `README.md` へ反映・公開準備完了**（2D/テクスチャ・3Dモデラー・WE(F11)担当・首都高考証＆テスター・技術/スクリプト担当の5ロールおよびクリーンルーム規約を明記）
- [x] **フェーズ3先行4大機能（エキスパンションジョイント・JCT工事通行止め・夜景PointLight・ナビUIミニマップ）の実装**
  - **エキスパンションジョイント**: 高架区間 50m 毎（橋脚スパン）に見た目（鋼製くし型プレート）＋専用 `C1_EXPANSION_JOINT` groundModel（`collisiontype: "RUMBLE_STRIP"`, `roughnessCoefficient: 0.22`）を段差ゼロの水密連続メッシュで実装
  - **JCT分岐「道路工事により通行止め」キット**: `c1_roadwork_closed_set.dae`（紅白バリケード・LED電光矢印板・工事通行止め看板・カラーコーン・アンバー警告灯）を未接続分岐となる主要8箇所の路肩帯（`u = ±9.85m`, 非衝突）へ配置
  - **夜景対応強化**: 影なし軽量 `PointLight` 231灯（街灯80m毎・トンネルナトリウム灯30m毎・工事アンバー灯）を追加し、ビル窓 `emissiveFactor` を夜間向けに調整
  - **ナビゲーションUIミニマップ**: `levels/c1_loop_jp/minimap/c1_minimap.png`（1024×1024）および `info.json` `"minimap"` 定義を追加
- [x] **実機キャッシュ自動パージ付きデプロイ**: `build_mod_zip.py --deploy` で古い `.cdae` キャッシュ 21ファイルを削除し `D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip`（231ファイル, **`24.516 MB`**）を配置完了
- [x] 自動品質検証スクリプト合格（`tools/validate_mod.py` → `PASS=6, WARN=0, FAIL=0`）

### 今後のTODO（次フェーズ）
- [ ] **BeamNG.drive 実機テスト走行確認**: デプロイ済みの実機環境にて、JCT合流（V字合流罠・空中ブツ切れ解消、トンネル開口）、K5・大黒PAをはじめとする5大PA・初台ICガレージ、長大橋3橋（横浜ベイブリッジ・鶴見つばさ橋・レインボーブリッジ）の視認および走行感を検証する
- [ ] **GitHub (`origin/main`) へのコミット＆プッシュおよび GitHub Actions 確認**: 実機確認後に変更一式をコミット・プッシュし、CI (`Validate and Build C1 Mod`) が緑で完了することを確認する
- [ ] **JCT/IC ディテール磨き＆コミュニティ分担制作（`/teamwork` 活用可能フェーズ）**: 各路線・各PA・特徴的ランドマーク（新宿高層ビル群・お台場周辺・横浜周辺）や本物風看板テキストの個別ディテールアップ
- [ ] **原案者 (`taku`) フィードバックの反映**

---

## 3. 課題・懸念事項（TOP・ユーザー共有事項）
1. **GitHub 公開リポジトリ**:
   - `https://github.com/danbakod/BeamNG-JP_shutoko-C1` を `origin` として設定し初回コミット＆プッシュを実施。コミット署名はプライバシー保護のためローカル設定 `danbakod <danbakod@users.noreply.github.com>` を使用（必要に応じ `git config user.email` で変更可能）。
2. **World Editor (`F11`) での編集ルール**:
   - プロップ・看板・建物・街灯の配置や位置微調整は World Editor (`F11`) で直接編集可能。ただし道路本体は `.dae` メッシュであり、また WE 保存時に他セクターの JSON が書き換わる場合があるため、PR 前に `git diff` 確認と `python tools/generate_c1_greybox.py` の上書き関係への注意が必要。
