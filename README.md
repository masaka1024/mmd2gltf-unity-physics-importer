# mmd2gltf-unity-physics-importer

**日本語 | [English](README.en.md)**

<!-- mmd2gltf-ecosystem:start -->
> **mmd2gltf エコシステム** — MMD モデル(PMX/VMD)を一度 `.glb` に変換すれば、**Unity・Unreal Engine 5・Blender** のどれにも、物理(揺れ物)と材質(トゥーン/スフィア)つきでそのまま持ち込めます。glTF で表現できない MMD 固有データは `extras.mmd` に元の値のまま残り、各インポーターがそれを読んでエンジン側で再構築します。
>
> ```
> PMX / VMD
>    │  変換 (mmd2gltf-gui または mmd2gltf-cs)
>    ▼
> .glb + extras.mmd   ← 変換はこの 1 回だけ
>    │
>    ├─▶ Unity   … mmd2gltf-unity-physics-importer
>    ├─▶ UE5     … mmd2gltf-ue5-physics-importer
>    └─▶ Blender … mmd2gltf-blender-physics-importer
> ```
>
> | 目的 | 使うもの |
> |---|---|
> | まず変換する(Windows EXE あり) | [mmd2gltf-gui](https://github.com/masaka1024/mmd2gltf-gui) — Python 版。GUI / CLI |
> | 変換する(C# 版、物理ベイク内蔵) | [mmd2gltf-cs](https://github.com/masaka1024/mmd2gltf-cs) — 出力形式は gui と同一。揺れ物を自作エンジンでベイク |
> | Unity で動かす | [mmd2gltf-unity-physics-importer](https://github.com/masaka1024/mmd2gltf-unity-physics-importer) — Editor 拡張。Bullet 互換エンジン同梱(PhysX 不使用) |
> | Unreal Engine 5 で動かす | [mmd2gltf-ue5-physics-importer](https://github.com/masaka1024/mmd2gltf-ue5-physics-importer) — C++ プラグイン。同じエンジンの C++ 移植(Chaos 不使用) |
> | Blender で動かす | [mmd2gltf-blender-physics-importer](https://github.com/masaka1024/mmd2gltf-blender-physics-importer) — アドオン。同じエンジンの C++ 版を同梱(Blender 内蔵の Bullet 方式も選択可) |
> | ブラウザ / デスクトップで見る | [FacetGL](https://github.com/masaka1024/facetgl) — ビューア(Web 版あり)。`extras.mmd` 付きの `.glb` を MMD 表示で開き、物理(試験機能)も同じエンジンで動かす |
> | (ライブラリ)物理エンジン本体 | [mmd2gltf-cs-physics](https://github.com/masaka1024/mmd2gltf-cs-physics) — cs / Unity が使う Bullet 2.75 互換エンジン(UE5・Blender・FacetGL はその移植)。直接は使いません |
>
> 揺れ物の挙動は、Unity・UE5・Blender(既定の自作エンジン)が同じエンジンを使うため一致します。ただし Blender の自作エンジンは Windows x64 / macOS arm64 のみで、それ以外(Intel Mac・Linux など)では自動で Blender 内蔵の Bullet 方式になります。Bullet 方式では、動きは近いものの完全には一致しません。
>
> 全体図(データの流れ・物理エンジンの移植関係・各リポジトリが対応するスキーマの版): [ECOSYSTEM.md](https://github.com/masaka1024/mmd2gltf-gui/blob/main/ECOSYSTEM.md)
>
> **このリポジトリ**: `.glb` を **Unity** に持ち込む側です。
<!-- mmd2gltf-ecosystem:end -->

`mmd2gltf-gui` が出力した glTF（`.glb`）を Unity に取り込んだ後、モデルの `extras` 領域に保存されている MMD 固有データ（物理演算設定・トゥーン/スフィアマテリアル設定）を読み取り、Unity 上で実際に動く形へ自動変換する Editor 拡張です。

> **注意**：このツールは `mmd2gltf-gui` が出力する特定の GLB 形式（`extras.mmd` にスネークケース/キャメルケースで温存された独自データ）に依存しています。一般的な glTF エクスポーターの出力では動作しません。

> **本プロジェクトは非公式・独立の個人プロジェクトです。**
> MikuMikuDance (樋口優氏)、PmxEditor (極北P氏)、Bullet Physics、およびモデル・モーションの
> 各作者とは、いかなる提携・承認・支援関係もありません。「MMD」「PMX」等は仕様や比較対象を
> 指すための名称として用いています。挙動の一致は目標であって保証ではありません。

---

## できること

### 物理演算

MMD の剛体・ジョイント設定を読み取り、**自作の Bullet 互換物理エンジン**（`Assets/MMD_Scripts/MmdPhysics/`、同梱）で駆動します。ボタン1つで配線が終わり、揺れ物（髪・スカート・リボン等）が動きます。
MMD の挙動を目標に作っていますが、**同等ではありません**（「既知の制限事項」参照）。

- PMX の剛体・ジョイント・物理モード（ボーン追従 / 物理演算 / 物理+ボーン位置合わせ）を再現
- 外部ネイティブライブラリ（BulletSharp 等）に依存しない純 C# 実装
- Unity の PhysX は使いません（下記「PhysX からの移行」参照）

### マテリアル

- [lilToon](https://github.com/lilxyzw/lilToon) への自動変換（URP 対応）
- MMD のトゥーンテクスチャ・スフィアマップ（加算/乗算）・輪郭線（アウトライン）を復元
- UniGLTF が取り込まないトゥーン/スフィア用テクスチャを GLB バイナリから直接抽出
- MMD 標準の共有トゥーン（`toon01`〜`toon10`）にも対応（別途ユーザー側で用意した画像を使用）
- 変換結果は独立した `.mat` アセットとして保存され、プロジェクトの再インポートでも消えない

### ゲーム内の当たり判定（ヒットボックス）

PMX の剛体定義から **判定専用のコライダー**を生成します。物理演算とは別物で、シューティングやアクションでの被弾判定に使えます。

- 生成範囲を選べる（体パーツのみ / 髪・スカートのみ / すべて）
- `isTrigger` のコライダーのみを作り、**Rigidbody は付けません**。ボーンの子に置くだけなので物理計算は一切増えず、アニメでも物理でもボーンに追従します
- 当たった部位は `MmdHitbox.PartName`（`頭` / `上半身2` / `右ひざ` など）で判別できます

```csharp
void OnTriggerEnter(Collider other) {
    var hit = other.GetComponent<MmdHitbox>();
    if (hit == null) return;
    damage *= hit.PartName == "頭" ? 2f : 1f;   // 部位別ダメージ
}
```

### 診断ツール

- **クリップ診断** — AnimationClip が揺れ物ボーンのカーブを持っていないか検査し、除去した複製を作る
- **スキン結線検査** — SkinnedMeshRenderer の参照ボーンと揺れ物ボーンの結線を突き合わせる
- GLB の生 JSON ダンプ（ジョイント / 材質 / テクスチャ対応 / ボーン回転）

### UI

- 日本語 / English の切り替えボタン

---

## 必要なもの

- Unity（Universal Render Pipeline を使用しているプロジェクト。想定は Unity 6）
- [UniGLTF](https://github.com/vrm-c/UniVRM)（glTF のインポートに推奨。Unity 標準の glTF インポーターでも物理は動きます）
- [lilToon](https://github.com/lilxyzw/lilToon)（マテリアル変換に使用。物理演算のみを使う場合は不要）
- `mmd2gltf-gui` で変換した `.glb` ファイル

### `.glb` の取り込みは UniGLTF を推奨（他のインポーターでも物理は動きます）

推奨は **UniGLTF** です。マテリアル変換（トゥーン/スフィア）の動作確認は UniGLTF で行っています。
Unity 標準の glTF インポーター（Package Manager の **glTFast**）で取り込んだ場合も、物理は正しく動きます。

**背景** — 取り込み時の軸変換がインポーターによって違います。`mmd2gltf` は PMX→glTF で **Z を反転**し、
UniGLTF は glTF→Unity で **再び Z を反転**するので相殺し、「Unity のボーン座標 = PMX ネイティブ座標」に
なります。glTFast は代わりに **X を反転**するため、スケルトンは PMX に対して Y 軸 180° 回った状態になります。
以前はこの違いを吸収できず、glTFast では髪やスカートが体の正面へ回り込んでいました。

現在は【1】**物理を配線** のときにボーンの配置から取り込み経路を判定し、`MmdPhysicsBehaviour` の
`Import Axis` に保存します（`一致` = UniGLTF、`Y軸180°` = glTFast など）。物理エンジンとの境界の座標変換は
この値に合わせて切り替わります。どの規約も Y 軸（重力の向き）を保つので、**物理の計算結果は UniGLTF の
ときと変わりません**。ボーンの対応付けも名前ではなくスキンの並び順で行うので、glTFast が重複したボーン名に
付ける連番の影響も受けません。

**glTFast で取り込んだときの違い**

- モデル全体が Y 軸 180° 回って（後ろ向きに）見えます。物理は整合しているので、必要ならモデルのルートを
  回してください。
- マテリアル変換は glTFast では未検証です。見た目が崩れる場合は UniGLTF をお使いください。
- UniGLTF には sparse 形式のモーフを正しく読めない不具合があります（「既知の制限」参照）。この点は
  glTFast では起きませんが、エクスポートは引き続き `morph_mode="dense"` を推奨します。

**使っているインポーターの確認方法** — `.glb` を選択して Inspector の見出しを見てください。

| 見出し | インポーター |
|---|---|
| `<名前> Import Settings (Glb Scripted Importer)` | UniGLTF |
| `<名前> Import Settings (Gltf Importer)` など | 別のインポーター（glTFast など） |

`.glb` を別のインポーターで取り込み直したときは、**物理の配線をやり直してください**（判定し直して保存します）。

UniGLTF の軸設定は **PC ごとの設定**（`Edit > Preferences > UniGLTF > Default Invert axis`）で、
プロジェクトには保存されません。`.glb` の Inspector の `Reverse Axis` が `Default` のときはこの PC 設定が
使われます（既定は **`Z`**）。設定が変わっていても配線時の判定で吸収されますが、別の PC で作業を始めたときは
物理の配線をやり直すと確実です。

> `MmdPhysicsBehaviour` は起動時にもボーン配置を検査します（`Check Import Convention`、既定 ON）。
> 保存されている `Import Axis` と食い違っていれば Console に警告を出します。`Import Axis` が `Auto` の
> ままなら、起動時の判定結果をそのまま使います。

---

## セットアップ

**`Assets/` フォルダの中身をそのままプロジェクトの `Assets/` へコピー**してください。

```
Assets/
  Editor/                     エディタ拡張（インポーター本体・診断ツール）
  MMD_Scripts/
    MmdHitbox.cs              当たり判定のマーカー（ランタイム）
    FreeCameraController.cs   確認用フリーカメラ
    MmdPhysics/               物理エンジン本体（Core / Pmx / Unity）
```

> `Editor/` 配下はエディタ専用です。`MMD_Scripts/` 配下は実行時に必要なので **`Editor` フォルダの外**に置いてください（中に入れると実行時に missing 参照になります）。

共有トゥーンを復元したい場合は、MMD 本体に同梱されている `toon01.bmp`〜`toon10.bmp`（計10枚）を `Assets` 内の任意の場所に配置してください（ファイル名で自動検索されるため、場所は問いません）。

---

## 別の PC で作業を始める

Unity プロジェクトそのものは配布していません（モデルが再配布不可・容量も大きいため）。
別の PC では**プロジェクトを新規に作り、このリポジトリを入れ、モデルを手で運ぶ**形になります。

**このリポジトリだけで足ります。** 物理エンジンを同梱しているので、エンジン側リポジトリを
別途 clone する必要はありません（エンジンを改造する場合のみ、正本のほうを clone してください）。

### 手順

1. **Unity プロジェクトを新規作成**（URP テンプレート / Unity 6）
2. **UniGLTF** と **lilToon** を導入する（「必要なもの」参照）
3. **このリポジトリを clone し、`Assets/` の中身をプロジェクトの `Assets/` へコピー**

   ```bash
   git clone https://github.com/masaka1024/mmd2gltf-unity-physics-importer.git
   ```

4. **モデル（`.glb`）を手で運ぶ**（USB / クラウド / 元の PMX から再変換）
5. GLB を import してシーンに置き、**【1】物理を配線 →【2】材質 →【3】当たり判定** を実行

### 手で運ぶ必要があるもの

git には含まれないので、別途コピーするか作り直してください。

| | 備考 |
|---|---|
| モデルの `.glb` | 再配布不可。元の `.pmx` があれば `mmd2gltf-gui` で再変換できます |
| 共有トゥーン `toon01`〜`toon10.bmp` | MMD 本体の配布物 |
| シーン・変換済みマテリアル | 手順 5 をやり直せば再生成されます |
| ProjectSettings のレイヤー | `MMDHitbox` レイヤーは【3】実行時に自動作成されます |

> モデルを同じ相対パスに置けば、シーンごと持ち込んでも参照が復活します（シーンを持ち運ぶ場合）。

### 逆方向（別 PC で直したものを戻す）

`Assets/Editor/` と `Assets/MMD_Scripts/` を**このリポジトリへコピーしてコミット**してください。
Unity プロジェクトは git 管理外なので、リポジトリ側が唯一の共有経路です。

**エンジン（`Assets/MMD_Scripts/MmdPhysics/`）を直した場合は、正本
（https://github.com/masaka1024/mmd2gltf-cs-physics ）にも同じ修正を入れてください。**

---

## 使い方

1. `.glb` を Unity に import し、Scene に配置する
2. メニューから **`MMD Physics > インポーター`** を開く
3. Scene 上の対象モデルを「対象モデル」欄にセット
4. **【1】物理を配線 / 再配線** — これだけで物理が動きます
5. **【2】マテリアルを lilToon へ変換** — 物理とは独立していつでも実行可
   - 袖など筒状の半透明が2段階の濃さに見えるときは、Project でその `.mat` を選び **「選択中の半透明マテリアルを「重なり1段階」にして固定」** を押します（外側からは1枚分の濃さ、内側からは内面が見える描き方になります）。ラベル `MmdKeepRender` が付き、【2】を再実行しても描き方（透過方式・両面・描画順）が維持されます。「固定を解除」で元の判定に戻ります。
6. **【3】当たり判定を生成**（必要な場合のみ）

物理の細かい設定（刻み・貫入対策など）は、配線後にモデルへ付く `MmdPhysicsBehaviour` の Inspector にあります。

### アプリとしてビルドするとき（APK / exe）

**ビルドの前に必ず【1】物理を配線 / 再配線 を実行してください。** 配置しているモデルすべてに対して必要です。

【1】は GLB から物理に必要な部分（JSON チャンク = `extras.mmd` とボーン階層）だけを取り出し、
`Assets/MmdPhysicsData/<モデル名>.mmdphys.bytes` として保存して、`MmdPhysicsBehaviour` の
**`Physics Data`** 欄へ割り当てます。このアセットはビルドに同梱されるので、Android 端末でも読めます。
サイズは元 GLB の 1〜3%（実測 0.3〜1.7MB）です。中身は元 GLB のバイト列そのままなので、
エディタで `.glb` を直接読んだときと挙動は同一です。

> **2026-09-04 より前に配線したシーンは、必ず再配線してください。**
> 以前は `.glb` の絶対パス（`Glb Path`）だけを保存していました。Unity のビルドに `.glb` の
> **ソースファイルは含まれず**、エディタで解決した絶対パスも端末には存在しないため、
> **エディタでは動くのに APK では揺れ物がまったく動きません**（これが Android で物理が
> 反映されない症状の原因です）。`Physics Data` が空のままビルドした場合は、実行時に原因と
> 手順を LogError で出します。`adb logcat -s Unity` で確認できます。

### 揺れ物の鎖が伸び縮みするとき

節数の多い揺れ物（しっぽ・長い髪・腰ベルトなど）では、ボーンと親ボーンの距離が
参照ポーズより伸びたり縮んだりすることがあります。原因と対処は 3 つあります。

| 症状 | 原因 | 対処 |
|---|---|---|
| 鎖の**末端 1 節だけ**が縮む／浮く（静止していても出る） | 書き戻しで mode1 と mode2 の基準がずれていた | **修正済み**（更新してください） |
| 鎖が**全体にたわむ**（動きが速いほど大きい） | ソルバの反復がジョイントの節数に足りない | `MmdPhysicsBehaviour` の `Solver Iterations` ではなくエンジン側の `JointVelocityIterations`。既定 0（無効）。すり抜けが増える代償があるため、必要なときだけ 12 前後から上げる |
| アニメが**ループした瞬間**に大きく暴れる | 最終フレーム→先頭のポーズの飛びが駆動剛体の速度になる | `Teleport Reset Threshold`（既定 3 = 24cm/フレーム）と `Teleport Reset Min Fraction`（既定 0.25）。飛びを検出したら起動時と同じ再整合をやり直します。0 で無効 |

3 つとも UE5 移植版からの不具合報告を受けて確認したものです。詳しい実測値は
物理エンジン側のリポジトリ（`masaka1024/mmd2gltf-cs-physics`）の README にあります。

---

## PhysX からの移行（2026-08-10）

以前のバージョンは Unity の `Rigidbody` + `ConfigurableJoint`（PhysX）で揺れ物を動かし、
GUI に 49 個の調整スライダー（ばね・減衰・ソフトリミット・部位別ダイヤル等）がありました。

自作の Bullet 互換エンジンが**実用上 PhysX 版よりMMDに近い挙動**を出せるようになったため、
二重メンテを避けて **PhysX 経路は撤去**しました。

> 「MMDと同等になった」という意味ではありません。数値での忠実度検証は モデルA 1 モデルでしか
> 行っておらず、その数値も直近の修正より前のものです。静止時の微振動など**MMDより劣る点も
> 残っています**（下記「既知の制限事項」）。

| | 旧 | 現行 |
|---|---|---|
| 物理 | Unity PhysX | 自作 Bullet 互換エンジン |
| 手順 | 剛体配置 → ジョイント結合 → 材質 | 物理を配線 → 材質 |
| 調整スライダー | 49 個 | 0 個（物理側の設定は `MmdPhysicsBehaviour` へ） |
| インポーター本体 | 3,541 行 | 1,160 行 |

**旧版から更新する場合**、シーンに残っている `Rigidbody` / `ConfigurableJoint` と、削除された補助スクリプト（`MmdGravity` / `MmdPhysicsWarmup` / `MmdCollisionMask` 等）は手動で取り除いてください。放置すると `Missing (Mono Script)` と孤児コンポーネントが残ります。

---

## 物理エンジンについて

同梱の `Assets/MMD_Scripts/MmdPhysics/` は、独立したリポジトリで開発している自作エンジンの複製です。

**正本: https://github.com/masaka1024/mmd2gltf-cs-physics**

> ⚠ **同じ修正を両リポジトリへ入れる必要があります。** エンジン側を直したら、こちらの
> `Assets/MMD_Scripts/MmdPhysics/` へも反映してください（ファイル単位で完全一致させる運用）。
> 設計判断・実測データ・「試して失敗した記録」はエンジン側リポジトリの `docs/` にあります。

**2026-12-26〜27 の更新** — 同梱エンジンの接触の扱いを 2 か所直しました（[mmd2gltf-cs-physics Issue #4](https://github.com/masaka1024/mmd2gltf-cs-physics/issues/4)）。

- 前のステップから残した接触点の距離の符号が逆で、「すき間」と「重なり」が入れ替わっていたのを直しました
- 接触点を捨てる独自設定 `SymmetricBreakingDistance` の既定を OFF にしました（ON だと、床に置いた箱が沈むため）

**髪・スカート・ケープの揺れ方が、更新前と変わることがあります。** スカートと髪の比較値は、まだ測り直していません。

エンジン側の配置は `Assets/MmdPhysics/{Core,Pmx,Unity,DevTools}`、こちらは
`Assets/MMD_Scripts/MmdPhysics/{Core,Pmx,Unity}` です（`DevTools` の 2 ファイルは `Unity/` に置いています。内容は同一）。

---

## 既知の制限事項

- **静止時の微振動**：ほとんど静止した状態でも揺れ物がMMDより細かく震えます。エンジン側の未解決課題です（位置補正が実速度へエネルギーを注入し続ける構造の問題）。詳細はエンジン側 README の「静止時のジッタ」節。
- **スカートの物理**：単純な球/箱/カプセルのコライダーによる近似のため、髪と比べると衝突・めり込みの挙動が完全に自然ではありません。
- **`ambient` / `specular` マテリアル設定**：lilToon には MMD の色付きハイライトに相当するプロパティが無いため未対応です。
- **共有トゥーン**：画像そのものはこのリポジトリに含まれていません（MMD 本体の配布物のため）。利用者側で別途用意する必要があります。
- **UniGLTF のモーフインポート**：`mmd2gltf-gui` 側で `morph_mode="sparse"`（差分圧縮）を使ってエクスポートしたモデルで、モーフの見た目が崩れる場合があります。UniGLTF が sparse 形式のモーフターゲットを正しく読み込めないことが原因と特定済みです。エクスポート時は `morph_mode="dense"` を推奨します。

---

## 設計上の背景

当初は「揺れる剛体を専用オブジェクトとして作り、毎フレームその姿勢をボーンへ書き戻す」方式で、次に [mmd-for-unity](https://github.com/ousttrue/mmd-for-unity) を参考にした「Rigidbody をボーン自体に直接付与する」PhysX 方式へ作り直しました。現行は物理そのものを自作エンジンに置き換えています。

物理結果のボーンへの書き戻しは **`LateUpdate`** で行います。`FixedUpdate` で書くと、揺れ物ボーンにカーブを持つ AnimationClip では Animator に毎フレーム上書きされ、物理が一切見えなくなるためです（レストポーズの定数キーだけでも起きます）。

`extras.mmd` は [スキーマ V1.2.0](https://github.com/masaka1024/mmd2gltf-gui/blob/V1.2.0/mmd2gltf/extrasMmd_schema.md) を実装しています（V1.3.0 で増えた `bones` は使いません。V1.3.0 の出力もそのまま読めます）。

---

## クレジット

- 物理演算の設計は当初 [mmd-for-unity](https://github.com/ousttrue/mmd-for-unity) を参考にしています
- マテリアル変換には [lilToon](https://github.com/lilxyzw/lilToon) を使用します
- 入力となる `.glb` は自作ツール `mmd2gltf-gui`（PMX/VMD → glTF 2.0 変換ツール）が生成したものを想定しています

## ライセンス

MIT License / Copyright (c) 2026 masaka1024 — 全文は [LICENSE](LICENSE) を参照してください。
