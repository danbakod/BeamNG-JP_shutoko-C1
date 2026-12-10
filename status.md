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
  - **景観・プロップ生成**: `tools/scenery_builder.py`（共有プロップ12種 + PBR Normal/Roughness/Emissive プロシージャルPNG + `collisionType: "None"` 自動配置）
  - **AI / マルチプレイ**: 左側通行（`roadRules.rightHandDrive: true`）＋ `BeamNGWaypoint`（716点）& `map.json`（16セグメント 2+2車線独立閉ループ）、BeamMPサーバー設定テンプレート（`beammp/ServerConfig.example.toml`）
  - **ビルド・検証ツール**: Python 3 標準ライブラリのみ（外部依存ゼロ）
  - **CI/CD**: GitHub Actions (`.github/workflows/ci.yml`)
  - **ライセンス**: デュアルライセンス（コード・ツール類: MIT / 3D・マップ・テクスチャアセット: CC BY-NC-SA 4.0）

---

## 2. 現状 (完了事項 / TODOリスト)

### 完了事項 (壁乗り上げ・貫通バグ修正 / ワイド21m化 / スポーン向き補正 / PBR刷新 / AI・BeamMP対応)
- [x] Gitリポジトリ初期化 (`main` ブランチ) ＆ リモート登録 (`https://github.com/danbakod/BeamNG-JP_shutoko-C1.git`) および初回プッシュ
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
- [x] **実機キャッシュ自動パージ付きデプロイ**: `build_mod_zip.py --deploy` で古い `.cdae` キャッシュ 20ファイルを削除し `D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip` (`5.295 MB`, 63ファイル) を配置完了
- [x] 自動品質検証スクリプト合格（`tools/validate_mod.py` → `PASS=6, WARN=0, FAIL=0`）

### 今後のTODO（次フェーズ）
- [ ] **原案者 (`taku`) との路線仕様すり合わせ**: 「C2（大井JCT〜葛西JCT）」の経由ルート（山手トンネル〜北回り全線か、湾岸連絡側か）・羽田連絡道範囲（東海分岐/K6）・ワールド原点の大井〜平和島付近への再配置判断を確定
- [ ] **壁乗り上げ・貫通修正版の実機再検証**: BeamNG.drive でマップを再ロードし、掘割・高架・セクター継ぎ目の壁こすり時に乗り上げや貫通が起きないことを確認する
- [ ] **今回の壁コリジョン修正＋仕様書一式を GitHub (`origin/main`) へコミット＆プッシュ**: Actions (`Validate and Build C1 Mod`) が緑で完了することを確認する
- [ ] **フェーズ3（共通キット＆C1 JCTランプ）**: 工事通行止めオブジェクト一式・エキスパンション・夜景調整・PA/初台ガレージプロトタイプ・C1各JCT分岐の実装
- [ ] **フェーズ4（広域路線拡張）**: 11号台場線・1号羽田線・湾岸線(B)・K5大黒線・K1横羽/K3狩場線・4号新宿線・C2の段階的追加

---

## 3. 課題・懸念事項（TOP・ユーザー共有事項）
1. **GitHub 公開リポジトリ**:
   - `https://github.com/danbakod/BeamNG-JP_shutoko-C1` を `origin` として設定し初回コミット＆プッシュを実施。コミット署名はプライバシー保護のためローカル設定 `danbakod <danbakod@users.noreply.github.com>` を使用（必要に応じ `git config user.email` で変更可能）。
2. **World Editor (`F11`) での編集ルール**:
   - プロップ・看板・建物・街灯の配置や位置微調整は World Editor (`F11`) で直接編集可能。ただし道路本体は `.dae` メッシュであり、また WE 保存時に他セクターの JSON が書き換わる場合があるため、PR 前に `git diff` 確認と `python tools/generate_c1_greybox.py` の上書き関係への注意が必要。
