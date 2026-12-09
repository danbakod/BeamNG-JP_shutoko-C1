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
