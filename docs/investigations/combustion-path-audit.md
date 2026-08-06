# `--combustion --engine b18c5` 経路の監査 — 引き継ぎと作業プロンプト

## なぜこの監査が要るのか

2026-08-06、ユーザーからの問い「`--combustion --engine b18c5` で出すエンジン音に
今回の取り組みは反映されているのか」に対して**実測で「反映されていない」と
判明した**。

`--combustion` は [`main.rs:801`](../../crates/app/src/main.rs#L801) 付近で
`IceAdditiveSynth::tick_combustion_direct` に分岐する**別のコードパス**であり、
調和スタックもパルス包絡も存在しない。

実測（`psychoacoustics_test --source engine --rpm 2500 --load 0.5`、
プロキシ値、小数第 6 位まで一致）：

| 構成 | R | S |
|---|---|---|
| comb + phase off | 0.161945 | 0.6597 |
| comb + schroeder-pos | **0.161945** | **0.6597** |
| comb + schroeder-neg | **0.161945** | **0.6597** |
| comb + `--pulse-floor` | **0.161945** | **0.6597** |
| additive + phase off | 0.143562 | 1.3633 |
| additive + schroeder-pos | 0.088202 | 1.6703 |

**T3-b（パルス包絡）も T3-c（Schroeder 位相）も、この経路には一切効かない。**

### 判明している欠落

| 項目 | この経路で | 理由 |
|---|---|---|
| W2 波形整形オーバーサンプリング | 効く | `asymmetric_tanh` は通る。むしろ高ドライブ（`pressure_ac * 15.0`）でこの経路こそ本命 |
| W3 マスターリミッター | 効く | L/R 合成後なので経路非依存 |
| W4 / W5 / W6a | 効く | road / wind は別音源 |
| **T3-b パルス包絡フロア** | **効かない** | この経路に `E(φ)` が無い |
| **T3-c Schroeder 位相** | **効かない** | この経路に調和スタックが無い |
| **§6.3 キャビン wet** | **効かない** | [`main.rs:318`](../../crates/app/src/main.rs#L318) が `use_combustion_sim` 時にキャビンフィルタを丸ごとバイパスしている |

### 測定側の欠落（より深刻）

- **[`noise-graininess-target-values.md`](noise-graininess-target-values.md) §7
  以降の MOSQITO 測定はすべて加算合成パスのもの。** 標準構成は一度も規格準拠で
  測定されていない
- [`psychoacoustics_test.rs`](../../crates/app/src/bin/psychoacoustics_test.rs) は
  `EngineConfig::i4_2l_na()` を**ハードコード**しており、`--engine` に相当する
  切り替えが無い。**b18c5 は測定対象ですらない**
- CPU コストの差が大きい（同条件・engine 単体）：
  加算合成 約 357 ns/sample に対し **combustion 約 3096 ns/sample**
  （256 サンプルブロック換算 792 µs、RT 予算 5333 µs の約 15%）

### 決定事項

> **標準構成は `--combustion --engine b18c5`。** 以降のチューニングと測定は
> この構成を対象とする。[`CLAUDE.md`](../../CLAUDE.md) にも記載済み。

---

## 作業プロンプト — 標準構成の全体監査

```
このリポジトリは走行シミュレータ向けの車室内音リアルタイム合成系です。
標準構成は `--combustion --engine b18c5`（物理燃焼シミュレーション +
Honda B18C5 VTEC 1.8L I4）です。CLAUDE.md にも記載してあります。

まず読んでください:
  docs/investigations/combustion-path-audit.md   ← 本ファイル。経緯と既知の欠落
  CLAUDE.md
  docs/investigations/ 配下の他のドキュメント（一覧を見て必要なものを選ぶ）

## 背景

直近まで数か月ぶんのチューニング（W1-W6、B1-B4、T3-b、T3-c、CF-1）を
行ってきましたが、その多くが **加算合成パス（--combustion なし）** を
対象にしており、標準構成には効いていないことが判明しました。上記
ドキュメントに実測の証拠があります。

同じ間違いを繰り返さないために、**標準構成を対象に、システム全体を
一度きちんと監査してほしい**というのが今回の依頼です。

## 依頼内容

特定の不具合を直すのではなく、**より広い観点から、まだ見つかっていない
大きな穴や問題を洗い出してください。** 以下は着眼点の例であり、
網羅リストではありません。ここに無い問題を見つけることこそが目的です。

### (a) 適用状況の完全な棚卸し
これまでの全作業項目について、標準構成で実際に効くのかを
**コードを読むのではなく実測で**確認してください。上の表は部分的なものです。
効かない項目、二重に効いている項目、意図せず効いている項目を洗い出すこと。

### (b) 信号チェーンの全体像
標準構成における信号の流れを、音源から出力まで端から端まで図示してください。
tick と tick_combustion_direct の差分、どのボイスがどちらに存在するか、
main.rs でのバイパス、リミッターの適用箇所（内蔵とマスターの二重掛けを含む）。
**二つの並行実装が乖離していないか**が重要な観点です。
片方にしか無い機能、設定フィールドはあるが片方では読まれていないもの、
デッドコードなど。

### (c) 燃焼シミュレーション自体の健全性
crates/combustion が物理的に妥当か、そして音響的に妥当か。
COMBUSTION_SIM_RATE から音声レートへの補間（エイリアシングは出ていないか）、
pressure_ac * 15.0 というゲイン、DC 除去、数値安定性、RT セーフティ。
b18c5 プリセット固有の要素（VTEC 切替、firing_offsets）が音として
現れているのか。

### (d) 測定インフラの妥当性
psychoacoustics_test / crest_sweep が標準構成を測れるようになっていない
（--engine が無い、i4_2l_na ハードコード）。監査のために必要なら
**計測系の変更は行って構いません**。

### (e) テストカバレッジ
tick_combustion_direct を通るテストが存在するか。既存の powertrain テストが
実は加算合成パスしか見ていないのではないか。標準構成が回帰なしに変更
できる状態か。

### (f) デフォルト値と標準構成の乖離
main.rs をフラグ無しで起動したときの構成と、標準構成が違います。
**標準構成をデフォルトにすべきか**を検討し、根拠とともに提案してください
（テストと測定が自動的に正しい対象を向くという利点があります）。

### (g) 性能
combustion パスは engine 単体で 256 サンプルブロックあたり約 792 µs、
RT 予算の約 15% を使っています。road / wind / other-vehicles / spatializer /
cabin を足した全体の予算を実測し、余裕がどれだけあるか、
どこがボトルネックかを報告してください。

### (h) ドキュメントの正確性
docs/investigations/ の記述のうち、標準構成に当てはまらないのに
当てはまるかのように書かれているものを指摘してください。
特に engine-order-am-roughness-t3.md は加算合成パス前提で書かれています。

## 進め方の指示

- ★ **これは監査です。挙動を変える修正は行わないでください。**
  計測・可観測性のための追加（--engine フラグ、ログ、テスト）は可。
  「直したくなった」ものは所見として報告するに留めること
- ★ **主張は必ず実測で裏付けてください。** 今回の問題は「コードを読んで
  効くはずと考えた」ことから生まれています。効く/効かないは A/B の
  数値で示すこと
- 既知の欠落（本ファイル冒頭の表）の再確認に時間を使いすぎないこと。
  **まだ誰も気づいていない問題を見つけるのが目的**です
- 深刻度と、対処にかかるコストの見積もりを付けて優先順位を示すこと

## 成果物

docs/investigations/combustion-path-audit.md に「§2 監査結果」として追記:

1. 標準構成の信号チェーン全体図
2. 全作業項目の適用状況マトリクス（実測値付き）
3. 発見した問題の一覧（深刻度・コスト・根拠つき、優先度順）
4. 「これは想定どおりで問題ない」と確認できた項目のリスト
   （次の人が同じ場所を掘らないように）
5. 推奨する次の作業項目（プロンプト形式で書けるとなお良い）

cargo test --workspace / cargo fmt --all -- --check / cargo clippy は
最後に通しておくこと。
```

---

## 付録. 監査対象になる主なファイル

| 対象 | 場所 |
|---|---|
| 分岐点 | [`powertrain/src/synth.rs`](../../crates/powertrain/src/synth.rs) `tick` / `tick_combustion_direct` |
| 燃焼シミュレーション | [`crates/combustion/`](../../crates/combustion/) |
| b18c5 プリセット | [`combustion/src/config.rs`](../../crates/combustion/src/config.rs) `b18c5_vtec()` |
| キャビンバイパス | [`app/src/main.rs`](../../crates/app/src/main.rs) `use_combustion_sim` の分岐 |
| 測定ハーネス | [`app/src/bin/psychoacoustics_test.rs`](../../crates/app/src/bin/psychoacoustics_test.rs), [`crest_sweep.rs`](../../crates/app/src/bin/crest_sweep.rs) |
| MOSQITO | [`tools/psychoacoustics/`](../../tools/psychoacoustics/) |
