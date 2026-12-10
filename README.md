# BeamNG.drive 首都高C1＆首都圏ネットワークマップMOD（BeamNG日本語非公式コミュニティ版）

首都高速道路（C1都心環状線から湾岸線・横羽線・C2・新宿線・羽田線等へ段階拡張予定、2026年時点ベース）を題材に、**軽量・クリーンな権利関係・車を食わない正確な物理判定**を最優先に設計された、BeamNG.drive 向けオープンソースのコミュニティ開発マップMODです。
現在のC1都心環状線は、広域首都高ネットワーク構想における先行MVP基盤として開発されています。

### プロジェクト体制・クレジット
- **企画 / 原案**: `taku`
- **設計 / 主導**: `danbako`
- **協力**: `BeamNG日本語非公式`
> 収録路線・PA・スポナー・時代設定（2026年時点）などの全体構想およびフェーズ計画は [全体要件・ロードマップ仕様書 (docs/ROADMAP_AND_SPEC.md)](docs/ROADMAP_AND_SPEC.md) をご参照ください。

## プロジェクトの目的（なぜゼロから作るのか）
Assetto Corsa の名作 MOD「Shutoko Revival Project (SRP)」のコンバート版等には、BeamNG.drive 環境において以下の課題がありました。
1. **重い**: 大規模アセットの一括読み込みや過剰なポリゴン・高解像度テクスチャにより、VRAMやCPU負荷が高くなりやすい。
2. **ガードレールが車を食う**: 見た目用の薄いポリゴンやガードレール支柱の凹凸に、BeamNG特有の軟体物理ノード（node）が引っ掛かり（Sticky Wall / Snagging）、壁に擦っただけで車両が吸い込まれて大破する。
3. **権利関係の不透明さ**: コンバート元の許諾や商用看板・他ゲーム由来アセットの扱いが曖昧で、公開・共同改良しづらい。

本プロジェクトはこれらを根本から解決するため、**完全クリーンルーム開発**で 1から BeamNG ネイティブ仕様で構築します。

---

## 現在のステータス（MVP段階）
- **状態**: フェーズ2相当（PBRリアリティ刷新・首都高ガードレール＆防眩板・門型標識・東京背景街並み・AIトラフィック・BeamMP対応済み）
- **実装済み**:
  - 皇居中心原点・実寸/実標高ベースのC1一周閉ループ中心線（約14.30km、全8セクター）
  - セクター単位のコンフリクト回避シーン構造（`MissionGroup/Sectors/Sector_XX_*`）
  - 見た目（Visual / LOD）と物理判定（`Colmesh-1`）の完全分離・連続ソリッド壁の自動生成
  - **首都高ディテール＆PBR質感**: 1024px舗装（Normal/Roughness・伸縮継手・タイヤ轍）、低いコンクリート縁石＋2段金属ガードレール＋10m間隔鋼製支柱・防眩板・オレンジデリネータ、アルミ防音壁＋金属笠木、急カーブシェブロン、Y字ツイン街灯（304基）、首都高グリーン門型案内標識ガントリー（20基）、高架鋼箱桁＋T字橋脚（193基）、トンネルナトリウム照明帯
  - **東京背景街並み（100%プロシージャル＆超軽量）**: 16km×16km 東京地面・東京湾・皇居緑地（31ブロック）、建築グリッド＆PBRガラス反射対応の都心ビル群5種（1,440棟・自然な夜間窓発光＆控えめ商業サイン）、芝公園赤白333mランドマークタワー（全装飾プロップ `collisionType: "None"`）
  - **AIトラフィック対応**: 日本の左側通行（`roadRules.rightHandDrive: true`）＋ `BeamNGWaypoint` ＆ `map.json` による外回り2車線・内回り2車線の独立閉ループ（トンネル屋根吸着バグを構造的に回避）
  - **BeamMP マルチプレイ対応**: 内回り・外回り計6箇所のスポーン地点、`ServerConfig.example.toml`、軽量（約5.5MB）ZIP配布対応
  - 自動品質検証スクリプト（`tools/validate_mod.py`）および MOD ZIP ビルダー（`tools/build_mod_zip.py`）
  - GitHub Actions による PR 時自動検証・ビルドパイプライン

---

## 8セクター構成（時計回り＝外回り順）
共同開発時のコンフリクトを防ぐため、C1全体を以下の8セクターに分割しています。

| セクターID | 区間 | 主な構造 |
| :--- | :--- | :--- |
| `sector_01_edobashi` | 江戸橋JCT 〜 宝町 〜 京橋JCT | 高架 → 掘割入口 |
| `sector_02_ginza_shiodome` | 京橋JCT 〜 銀座 〜 汐留JCT | 掘割・半地下区間 |
| `sector_03_hamasakibashi` | 汐留JCT 〜 浜崎橋JCT 〜 芝公園 | 高架・大カーブ |
| `sector_04_ichinohashi` | 芝公園 〜 一ノ橋JCT 〜 谷町JCT | 高架・登坂＆連続カーブ |
| `sector_05_tanimachi_kasumigaseki` | 谷町JCT 〜 霞が関 | 下り 〜 トンネル入口 |
| `sector_06_miyakezaka` | 霞が関 〜 三宅坂JCT 〜 代官町 | 千代田トンネル区間 |
| `sector_07_takebashi` | 代官町 〜 北の丸 〜 竹橋JCT | 高架・S字 |
| `sector_08_kandabashi` | 竹橋JCT 〜 神田橋 〜 江戸橋JCT | 高架・タイトコーナー |

---

## MODのビルドと BeamNG.drive への導入手順

### 前提環境
- **Python 3.10 以上**（標準ライブラリのみで動作するため追加の `pip install` は不要です）

### 1. バリデーション＆ZIPビルド
リポジトリのルートディレクトリで以下を実行します（Windows PowerShell の例）：

```powershell
# 品質検証（JSON構文・Colmesh分離・AIナヴィグラフ閉ループ・BeamMP互換・禁止ファイル検査）
python tools/validate_mod.py

# 配布用MOD ZIPの生成 (dist/beamng_jp_c1_loop.zip)
python tools/build_mod_zip.py

# ビルドと同時にローカルの BeamNG mods フォルダへ自動配置する場合
python tools/build_mod_zip.py --deploy "D:\BeamNG.drive\current\mods"
```

*(任意) 中心線データ `data/c1_centerline.json` からグレーボックスを再生成する場合：*
```powershell
python tools/generate_c1_greybox.py
```

### 2. BeamNG.drive / トラフィック / BeamMP への導入
1. 生成された `dist/beamng_jp_c1_loop.zip` を、BeamNG のユーザーフォルダ内 `mods` ディレクトリへコピーします（上記 `--deploy` でも自動化できます）。
   - 典型的なパス: `%LOCALAPPDATA%\BeamNG.drive\<バージョン>\mods\`（またはカスタムユーザーパス内の `mods\`）
   - ランチャーの「Manage User Folder」→「Open in Explorer」で確実に開けます。
2. BeamNG.drive を起動し、**Freeroam** から **「Tokyo Shutoko C1 Loop (JP Community WIP)」** を選択してロードします。
3. スポーン地点は外回り（江戸橋・銀座・芝公園）および内回り（江戸橋・芝公園・霞が関）の計6箇所が用意されています。
4. **AI トラフィック**: Radial Menu (`Esc` / `E`) → **AI / Traffic** → **Spawn Normal** で外回り・内回りの左側通行2車線にトラフィックを流せます。
5. **BeamMP マルチプレイ**: サーバー導入手順は [BeamMP 導入ガイド (docs/BEAMMP_SETUP.md)](docs/BEAMMP_SETUP.md) をご参照ください。

---

## コントリビュート方法
セクター単位で担当を分担し、Pull Request を通じて少しずつ高精細化していく方針です。
詳しくは以下のドキュメントをご参照ください：
- [コントリビュートガイド (CONTRIBUTING.md)](CONTRIBUTING.md)
- [全体要件・ロードマップ仕様書 (docs/ROADMAP_AND_SPEC.md)](docs/ROADMAP_AND_SPEC.md)
- [物理判定・軽量化規約 (docs/PHYSICS_AND_OPTIMIZATION.md)](docs/PHYSICS_AND_OPTIMIZATION.md)
- [権利関係・クリーンルーム規約 (docs/LICENSING_AND_RIGHTS.md)](docs/LICENSING_AND_RIGHTS.md)

## ライセンス
- **スクリプト・ツール (`tools/`, `.github/`)**: MIT License (`LICENSE-CODE`)
- **3Dモデル・マップ・テクスチャ (`levels/`, `data/`)**: CC BY-NC-SA 4.0 (`LICENSE-ASSETS`)
