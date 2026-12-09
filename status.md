# プロジェクト現在地 (status.md)

## 1. 概要
- **プロジェクト名**: BeamNG.drive 首都高C1マップMOD（BeamNG日本語非公式コミュニティ版 / レベルID: `c1_loop_jp`）
- **目的**: Assetto Corsa「SRP」コンバート版等の課題（重い処理・ガードレールが車を食う物理バグ・権利関係の不透明さ）を解決し、**軽量・クリーンな権利関係・正しい物理判定**を備えた日本コミュニティ主導のオープンソース首都高C1マップMODを GitHub で共同開発・公開すること。
- **技術スタック**:
  - **マップ / エンジン仕様**: BeamNG.drive ネイティブレベル構造（`info.json`, `map.json`, Materials v1.5 `main.materials.json`, NDJSON形式 `items.level.json`, Collada 1.4.1 `.dae` + `base00`/`start01`/`Colmesh-1`）
  - **景観・プロップ生成**: `tools/scenery_builder.py`（共有プロップ12種 + PBR Normal/Roughness/Emissive プロシージャルPNG + `collisionType: "None"` 自動配置）
  - **AI / マルチプレイ**: 左側通行（`roadRules.rightHandDrive: true`）＋ `BeamNGWaypoint`（716点）& `map.json`（16セグメント 2+2車線独立閉ループ）、BeamMPサーバー設定テンプレート（`beammp/ServerConfig.example.toml`）
  - **ビルド・検証ツール**: Python 3 標準ライブラリのみ（外部依存ゼロ）
  - **CI/CD**: GitHub Actions (`.github/workflows/ci.yml`)
  - **ライセンス**: デュアルライセンス（コード・ツール類: MIT / 3D・マップ・テクスチャアセット: CC BY-NC-SA 4.0）

---

## 2. 現状 (完了事項 / TODOリスト)

### 完了事項 (ワイド21m化・スポーン向き補正・PBR刷新・AIトラフィック・BeamMP対応)
- [x] Gitリポジトリ初期化 (`main` ブランチ) ＆ リモート登録 (`https://github.com/danbakod/BeamNG-JP_shutoko-C1.git`)
- [x] デュアルライセンス（`LICENSE-CODE`, `LICENSE-ASSETS`）および出典管理（`CREDITS.md`）整備
- [x] コミュニティ開発ドキュメント（`README.md`, `CONTRIBUTING.md`, `docs/PHYSICS_AND_OPTIMIZATION.md`, `docs/LICENSING_AND_RIGHTS.md`, `docs/BEAMMP_SETUP.md`）および GitHub テンプレート整備
- [x] 実寸・実標高ベース C1 閉ループ中心線データ作成（`data/c1_centerline.json`、総延長 `14,295.4 m`、8セクター分割、**全幅 `21.0m` / 1車線 `3.85m` × 2＋路肩**、スポーン地点6箇所）
- [x] **スポーン向き（左車線・順走）修正**（`tools/generate_c1_greybox.py`）: `spawn.lua` 側のZ軸180度反転 (`* quat(0,0,1,0)`) を相殺するよう `SpawnSphere` 向きを補正し、外回り/内回りとも左側車線から正方向へ発進するよう修正
- [x] **21.0m ワイド道路対応 & PBR リアリティ刷新**（`tools/generate_c1_greybox.py`, `tools/scenery_builder.py`）
  - `Colmesh-1` は従来の滑らか連続ソリッド壁・路面厚0.6mのまま完全維持
  - 中央分離帯を **低い縁石 (`0.24m`) ＋ 2段金属ガードレール ＋ 支柱・スリム防眩板・オレンジ反射デリネータ** へ刷新
  - 外側壁を **下部コンクリート地覆 ＋ 立体金属Wビームガードレール（Normal/Roughness PBR）＋ アルミ防音壁パネル＆金属笠木** へ刷新、シェブロンは壁上へ移設し車道はみ出しゼロ
  - 街灯・門型案内標識ガントリー・高架T字橋脚・路面白線・AI Waypoint (`±4.90m`, `scale 4.1`)・沿道ビル離隔（`>= 22m`）をすべて 21.0m 幅へ整合
- [x] **実機キャッシュ自動パージ付きデプロイ**: `build_mod_zip.py --deploy` で古い `.cdae` キャッシュ 20ファイルを削除し `D:\BeamNG.drive\current\mods\beamng_jp_c1_loop.zip` (`5.503 MB`) を配置完了
- [x] 自動品質検証スクリプト合格（`tools/validate_mod.py` → `PASS=6, WARN=0, FAIL=0`、全点クリアランス・ビル非干渉検証も `0` エラー）

### 今後のTODO（次フェーズ）
- [ ] **GitHub Actions CI ＆ リリース確認**: 初回プッシュ後、GitHub 上の Actions (`Validate and Build C1 Mod`) が緑で完了し Artifact ZIP がダウンロードできることを確認する
- [ ] **21mワイド版・スポーン向き補正版の実機確認**: BeamNG.drive でマップを再ロードし、初期スポーンが左車線・順走（正面に緑看板表面）であることと、全周の広い道幅を確認する
- [ ] **JCT分合流・ランプの追加（フェーズ3）**: 江戸橋・京橋・汐留・浜崎橋・一ノ橋・谷町・三宅坂・竹橋・神田橋のランプ分岐/合流および AI 分岐ノード拡張

---

## 3. 課題・懸念事項（TOP・ユーザー共有事項）
1. **GitHub 公開リポジトリ**:
   - `https://github.com/danbakod/BeamNG-JP_shutoko-C1` を `origin` として設定し初回コミット＆プッシュを実施。コミット署名はプライバシー保護のためローカル設定 `danbakod <danbakod@users.noreply.github.com>` を使用（必要に応じ `git config user.email` で変更可能）。
2. **World Editor (`F11`) での編集ルール**:
   - プロップ・看板・建物・街灯の配置や位置微調整は World Editor (`F11`) で直接編集可能。ただし道路本体は `.dae` メッシュであり、また WE 保存時に他セクターの JSON が書き換わる場合があるため、PR 前に `git diff` 確認と `python tools/generate_c1_greybox.py` の上書き関係への注意が必要。
