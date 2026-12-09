# コントリビュートガイド (CONTRIBUTING)

BeamNG日本語非公式コミュニティ C1プロジェクトへの参加を歓迎します！
複数人が同時に別区間の作業を進めても Git コンフリクトが起きないよう、以下のルールを守って開発してください。

---

## 1. セクター担当制とファイル分離ルール（最重要）
本マップでは `MissionGroup` をセクターごとのフォルダに分割しています。
作業時は原則として **自分が担当するセクターのフォルダのみ** を編集してください。

- シーン配置ファイル:
  `levels/c1_loop_jp/main/MissionGroup/Sectors/Sector_XX_<Name>/items.level.json`
- 3Dメッシュ (`.dae`):
  `levels/c1_loop_jp/art/shapes/sectors/sector_XX_<name>.dae`
  （または `levels/c1_loop_jp/art/shapes/props/<your_prop>.dae`）
- 新しい共有プロップやマテリアルを追加する場合は、名前が他のセクターと衝突しないようプレフィックスを付けてください（例: `s02_ginza_sign_01`）。

> **注意**: 他の人が担当しているセクターの `items.level.json` や `data/c1_centerline.json`（全セクター共通の基準線）を変更したい場合は、先に Issue で合意を取ってください。

---

## 2. GitHub 開発フロー
1. **Issue で宣言**: `.github/ISSUE_TEMPLATE/sector_claim.md` を使い、担当したいセクターや作業内容（例：「Sector 02 銀座区間の壁面・照明追加」）を宣言します。
2. **Fork & Branch**: リポジトリを Fork し、`main` から作業ブランチを作成します。
   - ブランチ名例: `feat/sector02-ginza-lighting`, `fix/sector08-barrier-gap`
3. **作成・編集**:
   - BeamNG ワールドエディタで配置して保存した場合、エディタが関係ないファイルまで書き換えることがあります。`git status` / `git diff` を確認し、**担当外のファイル変更は `git checkout -- <path>` で戻してください**。
   - `items.level.json` は **NDJSON形式（1行1オブジェクト、配列の `[` `]` なし）**、改行コードは **LF** を維持してください。
4. **ローカル検証（必須）**:
   PR を出す前に必ず以下の検証スクリプトを実行し、エラーゼロを確認してください。
   ```powershell
   python tools/validate_mod.py
   python tools/build_mod_zip.py
   ```
5. **Pull Request 作成**: `.github/PULL_REQUEST_TEMPLATE.md` に沿って記載し、PR を送信します。GitHub Actions の CI が全項目 PASS するとレビューに進みます。

---

## 3. Blender からの `.dae` エクスポート規約
手作業で 3D モデルを置き換える・装飾を追加する場合は、以下を厳守してください。

1. **階層構造**:
   - ルート Empty: `base00`
     - 子 Empty: `start01`
       - 見た目用メッシュ（LOD推奨: `_a1000`, `_a100` 等）
     - 子 メッシュ: **`Colmesh-1`**（`base00` の直下に置くこと！ `start01` の中に入れない）
2. **スペル注意**: `Colmesh-1` です（`Collmesh-1` ではありません）。
3. **Transform 適用**: エクスポート前に全オブジェクトの Scale / Rotation を適用（`Ctrl + A` → Rotation & Scale）し、単位はメートル（`1.0`）、Z-Up としてください。
4. **ワールドエディタ設定**: `TSStatic` として配置する際、必ず `collisionType` を **`"Collision Mesh"`** に設定してください（`"Visible Mesh"` は CI でエラーになります）。

詳細は [物理判定・軽量化規約](docs/PHYSICS_AND_OPTIMIZATION.md) を必ず確認してください。
