# BeamMP マルチプレイサーバー構築・導入ガイド

本MOD（`c1_loop_jp`）は、ファイルサイズが非常に軽量（約 2〜3 MB）かつ標準の BeamNG レベル階層で構築されているため、**BeamMP サーバーへそのまま導入して高速にクライアント配布**できます。

---

## 1. サーバー側のセットアップ手順

1. **MOD ZIP をビルド（またはリリース版をダウンロード）**:
   ```powershell
   python tools/validate_mod.py
   python tools/build_mod_zip.py
   ```
   `dist/beamng_jp_c1_loop.zip` が生成されます。

2. **サーバーの `Resources/Client/` に配置**:
   BeamMP Server フォルダ内の `Resources/Client/` に **ZIP のまま（解凍せずに）** コピーします。
   ```text
   BeamMP-Server/
   ├── BeamMP-Server.exe
   ├── ServerConfig.toml
   └── Resources/
       └── Client/
           └── beamng_jp_c1_loop.zip
   ```

3. **`ServerConfig.toml` の `Map` を指定**:
   [beammp/ServerConfig.example.toml](../beammp/ServerConfig.example.toml) を参考に、`ServerConfig.toml` の `[General]` セクションを以下のように設定します。
   ```toml
   [General]
   Map = "/levels/c1_loop_jp/info.json"
   ResourceFolder = "Resources"
   MaxPlayers = 16
   MaxCars = 2
   ```
   > **注意**: `Map` のパスは `/levels/c1_loop_jp/info.json`（すべて小文字・スラッシュ区切り）で正確に指定してください。

4. **サーバーを起動**:
   クライアントが接続すると、BeamMP が `beamng_jp_c1_loop.zip` を自動同期します。

---

## 2. スポーン地点について（マルチプレイ向け）
複数人が同時に接続しても車両同士が重なりにくいよう、`radius = 3.5m` の `SpawnSphere` を外回り・内回りに計6箇所用意しています。
- `spawn_edobashi_outer` / `spawn_edobashi_inner`（江戸橋JCT付近）
- `spawn_ginza_outer`（銀座東・掘割）
- `spawn_shibakoen_outer` / `spawn_shibakoen_inner`（芝公園付近）
- `spawn_kasumigaseki_inner`（霞が関付近）

---

## 3. マルチプレイ時の AI トラフィックに関する注意
- 本マップは `map.json` と `BeamNGWaypoint`（計2+2車線・日本の左側通行）による AI トラフィックに対応しています。
- ただし BeamMP の仕様上、クライアント個別にスポーンさせた AI 車両は他プレイヤーと同期しない（またはサーバー負荷が高くなる）ため、**マルチプレイサーバーでは通常 AI トラフィックを無効にするか、サーバー側の専用 AI 管理プラグインを使用**してください。シングルプレイの Freeroam では Radial Menu の「Traffic」からそのまま通常通りスポーンできます。

---

## 4. クライアント側での事前確認方法
BeamMP にアップロードする前に、ローカルのシングルプレイで以下を確認できます：
```powershell
python tools/build_mod_zip.py --deploy "<あなたのBeamNGユーザーフォルダ>\mods"
```
BeamNG の `mods/multiplayer/` と重複する同名の古い ZIP がないか注意してください。
