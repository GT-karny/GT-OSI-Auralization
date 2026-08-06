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

---

# §2 監査結果

監査日: 2026-08-06。標準構成 `--combustion --engine b18c5` を対象に、複数エージェントが
分担して実測ベースで監査した結果を統合する。ユーザーからの途中方針指示により、
**実装の細部監査(§2.6〜§2.8)よりも、構造としての不足点・音響ロジックと現実との
不整合(§2.2, §2.4)、およびエンジン音の合成音感の原因・対策(§2.3)を主軸とする**。
コードは一切変更していない(測定インフラへの変更2件のみ、§2.8 参照)。

## §2.0 既存記載(冒頭 §1 相当)の訂正

本監査により、この文書の冒頭部分に3点の誤りが判明した。以降を読む際は訂正後の
数値・記述を正としてほしい。

1. **CPU コスト「combustion 約 3096 ns/sample・792µs・RT 予算の約 15%」は測定
   アーティファクトだった。** `psychoacoustics_test` の `synthesize()` は
   `--source` に関係なく無条件に road×4 / wind×2 の発生器を構築しており、既定の
   `--noise-mode lfn` では LFN テーブル生成に約270〜350msの一括コストがかかる。
   これが短い `--seconds` の計測区間に混入し per-sample 値を最大10倍以上
   水増ししていた(`--seconds 3` で当時の値がほぼ再現できることを確認)。
   2点回帰法(`--seconds 3` と `40` から一括コストを分離)による実効値は
   **engine combustion b18c5 = 260.1 ns/sample(256サンプルブロック 66.6µs、
   RT予算 5333µs 比 1.25%)**。参考として engine additive = 255.4 ns/sample
   (65.4µs, 1.23%)。RT 予算リスクは実質存在しない(詳細 §2.7)。
2. **冒頭表の基準値 `R=0.161945 / S=0.6597`(comb + phase off 等)は、現 HEAD の
   どのフラグ組合せでも再現できない。** `git diff 8db6c20 HEAD -- crates/` は
   完全に空(T3-c実装コミットから crates 配下は無変更)、同一コマンドの5回連続
   実行は bit-identical であり、転記または測定条件の記録ミスの可能性が高い
   （コード変更が原因ではない）。**T3-b/T3-cが comb 経路に一切効かないという
   定性的結論そのものは今回も完全に再確認**している(pulse-floor / schroeder は
   ベースラインと bit-identical)。訂正後の正しい基準値(`--rpm 2500 --load 0.5`、
   `psychoacoustics_test.rs` の redline_rpm/cylinders 同期修正後):

   | 構成 | R | S | F | N | PA | IC |
   |---|---|---|---|---|---|---|
   | engine (comb b18c5) | 0.113108 | 0.6080 | 0.007355 | 0.031587 | 0.038099 | 1.0000 |
   | mix (comb b18c5, 25m/s) | 0.192024 | 0.4736 | — | — | — | — |

   ※ (a) 監査(§2.6)が測定した中間基準値(`R=0.113128, S=0.6308`)は
   redline_rpm/cylinders 同期修正の適用順序の関係で上表よりわずかに古い
   working tree に対するものであり、上表がこの文書全体での最終確定値である。
   両者の差(S で約4%)は同期修正そのものに起因し、コードの `crates/` 配下は
   本監査全体を通して無変更である。
3. **「`psychoacoustics_test.rs` は `i4_2l_na()` ハードコードで b18c5 は測定対象
   ですらない」は本監査中に解消済み。** `--engine` フラグを追加し(未コミット)、
   `main.rs:716-720` / `ice_test.rs:133-137` と同一の alias table
   (`b18c5|vtec|honda`→`b18c5_vtec()`、`m52|m52b28|bmw`→`m52b28()`、それ以外→
   `i4_2l_na()`)で切替可能にした。ただし `main.rs:443-446` が行う
   `cylinders`/`redline_rpm` のプリセット同期は当初漏れており、これが
   redline_rpm 未同期バグ(§2.7)として実際に発見の契機になった。同バグは
   `fix-redline-sync` 側で修正済み(未コミット)。

## §2.1 総括

最重要発見をランキング形式で示す(詳細は各節)。

| 順位 | 発見 | 節 | 一言でいうと |
|---|---|---|---|
| 1 | **キャビン伝達関数が標準構成では全音源に対して無効** | §2.2 (1-1) | road/wind はそもそも設計当初からキャビンを通っておらず、engineも `--combustion` 時はバイパス。車内音響モデルが実質存在しない |
| 2 | **合成音感の最大要因は「広帯域ノイズボイスの欠落」、HNR 32〜54dB** | §2.3 | 標準構成では次数スペクトルが谷を持たない静かすぎるノイズフロアの上に浮いており、これが「デジタル合成臭さ」の主因。低コストで直る見込みが高い |
| 3 | **マスターリミッターが速度依存の音圧則を実質無効化** | §2.2 (1-2) | road の理論 +8.4dB/2倍速がリミッタ飽和で +0.7〜1.4dB に頭打ち。加速しても車内音量が伸びない |
| 4 | **設計トレイト(`SoundSource`/`PowertrainModel`)・EVモーター・VBAPが未実装** | §2.4 | design.md の抽象化層は Phase 10 からほぼ手つかず。新規音源追加のたび `main.rs` に直書きが増える構造的負債 |
| 5 | **エンジン音が常時 IC=1.0(完全定位)** | §2.2 (1-3) | 実車の低域エンジン音は車体を介してほぼ無指向になるのに、実装は正反対の「頭の中の一点」 |
| 6 | **実車で常時聞こえる音源の半数以上が不在**(ギヤ鳴り、サス突き上げ、HVAC、雨音、EV) | §2.4 | OSI が既に持っているデータ(acceleration, torque, gear, precipitation 等)の大半が未配線 |
| 7 | **サイクル間変動の欠如(決定論的燃焼)** | §2.3 | c2c相関 0.94〜0.999(加算合成 0.81〜0.93)。人間味付け機構が combustion 経路に一つも到達しない |
| 8 | **タイヤ空洞共鳴(220Hz)が実装されているのに聴感上検出不能** | §2.2 (1-4) | 設計は文献準拠だが実効レベルバランスが崩れており埋没している |
| 9 | **redline_rpm 未同期バグにより測定ハーネスが7000rpm超を誤測定していた** | §2.7 | 発見・修正済み(未コミット)。過去の高rpm実測ドキュメントは要再検証 |
| 10 | **性能アーティファクト「combustion 15%」は誤り、実際は 1.25%** | §2.0/§2.7 | RT予算に懸念なし。実際のワーストケースでも予算の10.5%程度、余裕89.5% |

裏付けとなる実装監査(§2.6〜§2.8)では、致命的なバグは redline_rpm 同期漏れの
1件のみで、他は「効くはずの機構が届いていない」「片方の実装にしかない」という
既知パターンの延長線上にある。**問題の本質はバグではなく、構造(§2.4)と
音響物理の作り込み(§2.2, §2.3)の不足である。**

## §2.2 音響ロジックと現実の不整合(★メイン軸)

測定手法: `psychoacoustics_test.exe`(`--wav-dir`/`--calibrate`/IC出力)+
numpy/scipy による Welch PSD・帯域別 IC 解析。全て `--seconds 3〜5`。

### 1-1. [重大] キャビン伝達関数が標準構成では一切機能していない

実車の車室音響は構造体経由の強い帯域整形(特に高域減衰)を必ず受けるが、
`main.rs` で `CabinFilter::process` の呼出は**1箇所のみ・エンジン音のみ**。
**road/wind は非combustion構成でも設計当初から一度もキャビンを通っていない。**
さらに `--combustion` 時はエンジン唯一の適用箇所すら
`cabin_enabled && !use_combustion_sim`([`main.rs:463`](../../crates/app/src/main.rs#L463))
の条件でバイパスされる。**結果、標準構成では全音源がキャビン音響モデルを
一切経由せず HRTF へ渡っている。** 車内らしい「こもり」「高域ロールオフ」が
全音源から欠落している。確度: 高(コード直読で確定)。対処: road/wind 用の
軽量キャビンパス、または combustion 時のキャビン経路の作り直し。コスト: 中
(cabin の EQ 部自体は再利用可能)。**キャビン設計思想そのもの**
(design.md §4.5「車内は残響ではなくフィルタ+短い早期反射が支配的」、
4-line Hadamard FDN RT60~150ms)は正しい方向であり、問題は
「その正しい設計が標準構成では呼ばれてすらいない」こと(§2.9参照)。

なお §2.3 で後述する反証があり、**キャビンを掛けるだけでは合成音感は改善しない**
(comb + `--cabin` 強制適用で HNR 41.1→43.0dB とむしろ悪化)。1-1 の対処は
§2.3 の対策1(広帯域ノイズボイス接続)と併用が前提になる。

### 1-2. [重大] マスターバスリミッターが速度依存の音圧則を実質無効化(実測)

| speed (m/s) | road単体 dBFS(A) | Δ | mix dBFS(A) | Δ |
|---|---|---|---|---|
| 10 | -28.78 | — | -27.00 | — |
| 20 | -23.50 | +5.28 | -23.62 | +3.38 |
| 30 | -22.14 | +1.36 | -22.16 | +1.46 |
| 40 | -21.42 | +0.72 | -21.30 | +0.86 |

road の `speed_exponent=1.4` なら2倍速で理論 +8.4dB のところ、実測 mix は
+2.3dB程度で頭打ち。spd=40 の road WAV ピークは 0.9938 で閾値 0.95 を超え、
W6(a) トレッドトランジェントのピークが高速域で常時ゲインリダクションを
誘発している。影響: 加速しても車内音が頭打ちになり**速度感が失われる**。
speed 則を丁寧に実装した意図を下流のリミッタが台無しにしている。確度: 高
(プロダクションと同一のリミッタ設定で実測)。対処: (a) 合成側ゲインを下げ
ヘッドルーム確保、(b) トランジェントの別途ソフトクリップ、(c) リミッタの
再設計。コスト: 中。

### 1-3. [高] 全音源が完全定位の点音源、特にエンジンは常時 IC=1.0

実測: Engine=1.0000(全rpm/load)、Road=0.17〜0.25、Wind=0.53〜0.56、
Mix=0.27。実車のエンジン音は低域(<500Hz)がマウント経由で車体全体を振動
させるためほぼ定位しないが、実装は正反対。影響: エンジン音がヘッドホン上で
「頭の中の一点」に張り付く。対処: エンジン低域(~500Hz以下)のデコリレート、
または構造伝搬 dry ミックスの復活(1-1 と一体で)。コスト: 低〜中。

### 1-4. [高] タイヤ空洞共鳴(220Hz)が実装されているのに聴感上ほぼ検出不能

road crate は 220Hz/Q6/mix0.35 のキャビティ共鳴+ホイールハウス共鳴を文献準拠で
実装しているが、実測 PSD では 150〜300Hz が単調減少で 220Hz 近傍にピーク無し
(10/40 m/s 両方)。ブラウンバックボーン + W6(c) サブベースシェルフに埋没して
おり、「設計思想は正しいが実効性がない」。対処: `tire_cavity_mix` の再バランス。
コスト: 低(パラメータのみ)。

### 1-5. [中〜高] エンジン音量が rpm に対して非単調(VTEC切替付近で急変)

b18c5, load=0.3: 1000→7000rpm で -33.0/-32.2/**-25.0**/-30.7/-31.5/**-19.4**/
-27.0 dBFS(A)。3000→4000で-5.6dBのディップ、6000で+12dB弱のスパイク。実車の
VTECは主に音色変化であり、この極端な音圧の非単調は物理的に不自然。root cause
は燃焼シム内部の可能性がある(§2.7 の燃焼健全性監査と関連付けて次の監査者は
掘ってよい)。確度: 高(複数エージェントの独立測定で追認)。

### 1-6. [中] キャリブレーション基準が加算合成パスで導出されている

`FULL_SCALE_DB_SPL=88.03` は非combustion の基準条件で導出。同一条件を標準構成
で測ると `a_weighted_dbfs=-22.49 vs -20.03` → 標準構成の100km/h巡航は
65.5dB(A)相当で、仮定68.0dB(A)から**経路差だけで2.5dBの系統誤差**が生じている。
対処: 標準構成で `--calibrate` 再実行・再導出。コスト: 低。

### 1-7. [中] イベント音(ギアシフト・ブレーキ・継ぎ目インパクト)が皆無

[`docs/investigations/drivetrain-brake-tire-transients.md`](drivetrain-brake-tire-transients.md)
の既存指摘が現在も有効。gear/brake はログ出力のみ
([`main.rs:978,980`](../../crates/app/src/main.rs#L978))、acceleration は
参照ゼロを再確認。実車の存在感は断続イベント音に依るところが大きく、欠如は
「作り物っぽさ」の直接要因。§2.4(構造的不足)の R1 と対応する。

### 1-8. [中] エアボーン/ストラクチャボーンの2経路区別が存在しない

実測スペクトル傾斜(50-8000Hz)は idle -8.7 / cruise -8.3 / VTEC後 -5.5 /
WOT -6.7 dB/oct で、ファイアウォール越しエアボーン経路の急峻な高域減衰には
遠く及ばない。「フィルタなしの排気圧信号そのもの」が耳に届いている。確度: 中。
1-1 と一体で解決すべき。

### 1-9. [低〜中] 帯域別 IC の傾向は正しい方向だが低域コヒーレンスが理論に届かない

road帯域別IC: 50-200Hz=0.49、200-500Hz=0.25、500-1500Hz=0.30。方向性
(低域で高い)は実車と定性一致するが、波長≫頭部サイズの200-300Hz以下では
IC≈1.0に近づくのが物理で、0.49は低すぎる。W6(b)デコリレータが周波数非依存
なことが原因。対処: クロスオーバー付き周波数依存デコリレーション。コスト: 中。

### 1-10/1-11. [低] スペクトル傾斜・speed_exponent

mix全体のスペクトル傾斜 -10.3dB/octは目安(-6dB/oct)よりやや急峻(低域偏重・
高域不足)。road単体は -17.3〜-14.9dB/oct。road の `speed_exponent=1.4` は
文献レンジ(1.5〜2.0)のやや下限寄り。ただし1-2のリミッタ問題が支配的なため
優先度は低い(1-2是正後に再評価すべき)。

### スケーリング則まとめ(実測)

| 音源 | 物理則 | 予測 dB/2倍速 | 実測 | 一致度 |
|---|---|---|---|---|
| Wind (U^3, Curle) | amplitude_exponent=3.0 | 18.06dB | 19.77dB(10→20)、終始1.7dB以内 | **良好** |
| Road | speed_exponent=1.4 | 8.43dB | 5.28→1.36→0.72dBと頭打ち | **リミッタ飽和で崩壊** |
| Mix 標準構成 | 合成 | — | +3.38→+1.46→+0.86dB | 同上 |
| Engine rpm(load0.3) | 単調増加期待 | — | 非単調(1-5) | **不自然** |
| Engine load(rpm3000) | 単調増加期待 | — | -26.7→-21.4dB単調 | 妥当 |

スペクトル傾斜(Welch PSD, 50–8000Hz): engine idle -8.8 / cruise -8.3
(82,164,252,498,750Hzの点火次数系列) / WOT -6.7、road -17.3〜-14.9
(220Hzピーク検出されず)、wind -8.9〜-4.1(ブロードバンド)、mix cruise100
-10.3(engine次数はroad/windに埋没)。wind スペクトル重心: 10m/s→323Hz、
40m/s→756Hz(Strouhal的高域シフト、定性一致)。

### 対処の優先順位(§2.2内)

| 優先 | 項目 | 深刻度 | コスト |
|---|---|---|---|
| 1 | 1-2 リミッタによる速度則崩壊 | 高 | 中 |
| 2 | 1-1 キャビン未接続/バイパス | 重大 | 中〜大 |
| 3 | 1-4 タイヤ空洞共鳴の再バランス | 高 | 低 |
| 4 | 1-3 エンジンIC=1.0(低域デコリレート/構造伝搬ミックス) | 高 | 低〜中 |
| 5 | 1-6 標準構成でキャリブレーション再導出 | 中 | 低 |
| 6 | 1-5 rpm非単調(§2.7の燃焼監査と統合して原因究明) | 中〜高 | — |
| 7 | 1-7 イベント音の欠如(既存docに設計あり) | 中 | 中〜大 |
| 8 | 1-9 デコリレータの周波数依存化 | 低〜中 | 中 |
| 9 | 1-10/1-11 スペクトル傾斜・speed_exponent(1-2是正後に再評価) | 低 | 低 |

## §2.3 合成音感の原因と対策(★メイン軸)

対象: 標準構成 `--combustion --engine b18c5`(および比較対象として加算合成
パス `tick`)。realism_metrics.py(crest/flatness/サイクル間相関/HNR/高域
自己相関/包絡変調スペクトル)による定量測定、Python 3.8 + scipy 1.10.1。

### 要約

両経路とも原因を実測で特定した。**最大の単一要因は標準構成固有の
「広帯域ノイズボイスの欠落」**: 次数ライン対谷間比(HNR相当)が加算合成パスの
4〜10dBに対し標準構成では**32〜54dB**と桁違いに次数スペクトルが「浮いて」
いる。コード上も `tick_combustion_direct` は「combustion roar」広帯域ノイズ
ボイス(`combustion_bp`/`combustion_env`、既定mix=0.18)を一切使わず、
intake/mechも固定係数0.08/0.05(既定cfg値0.22/0.15の約1/3)に置き換わって
いる。第二要因は**サイクル間変動の欠如**: サイクル間相関 r=0.94〜0.999
(加算合成は0.81〜0.93)。人間味付け機構(Phase 7a/7c/9/10, T3-b, T3-c)は
`tick_combustion_direct` に一つも到達しない。

### 原因一覧(経路別・寄与度順)

**標準構成(`tick_combustion_direct`)**

| 順位 | 原因 | 実測根拠 | 確度 |
|---|---|---|---|
| **1(最大)** | **広帯域ノイズボイスの欠落・過小** — HNR 32〜54dB(全rpm帯一貫)、加算合成は4.5〜9.5dB | `combustion_bp`/`combustion_env` は direct 内 grep 0件。intake/mech は 0.08/0.05 ハードコード(cfgの約1/3)。flatness(200–8kHz)も comb 0.0002〜0.006 vs add 0.004〜0.035 | **高** |
| **2(大)** | **サイクル間変動の欠如(決定論的燃焼)** — 連続発火サイクルの正規化相関 r=0.94〜0.999 | combustion crate の確率要素は `combustion_efficiency` の±15%スプレッド1個のみ(`fuel.rs: efficiency_randomness=0.15`)。点火・バルブ・燃焼速度形状は完全決定論的、per-cycleタイミングジッター無し。cyl_bias/jitter/injector_click/modal/DFCO/crackle/idle_hunt/slow_amはdirect内grepすべて0件 | **高** |
| **3(中)** | **高負荷でのクレストファクタ崩壊** — WOTでCF 1.79(加算合成同条件3.76) | `pressure_ac * 15.0` → `asymmetric_tanh` のセルフクリッピング([`synth.rs:1632,1677-1689`](../../crates/powertrain/src/synth.rs#L1632))。「デジタル歪みシンセ」的質感 | 高(実測)/聴感寄与は中 |
| 4(小〜中、**反証あり**) | キャビン無響 — ただし `--cabin` を強制適用してもHNR 41.08→42.99dB、flatness悪化と**改善しない** | リバーブで谷を埋めるには元々拡散させる広帯域成分が必要で、原因1により無い。**キャビンを掛けるだけでは合成音感は改善しない**(実測に基づく反証、§2.2の1-1と併せて解釈すること) | 中 |
| 5(未確証) | rpm掃引時のフォルマント追従 | 簡易手法では判定不能(LPC解析が必要) | 低 |

**加算合成パス(`tick`、参考)**

- HNR 4.5〜9.5dB / flatness 0.004〜0.035 とcombより大幅に良いが、実録音基準が
  無いため絶対評価は不能。
- **固定位相の調波加算**: `--harmonic-phase schroeder-pos` でHNR 9.93→3.82dB、
  flatness 0.0071→0.0143に改善(本監査での新規実測)。ただし過去のMOSQITO
  測定ではラフネス悪化(2.98→3.19 asper) — **ライン性とラフネスは別軸で
  トレードオフ**であり、片方だけを見て良し悪しを判断しないこと。
- idle-hunt(0.7Hz)/slow-am(2.5Hz)の規則的LFOが「機械的」に聞こえる可能性 →
  変調スペクトルではcomb/add間に差を検出できず**未裏付け**(推測に留まる)。

### 実測統計指標(両経路比較)

コア条件(engine単体、5秒):

| 条件 | crest | flatness | c2c相関 | HNR (dB) |
|---|---:|---:|---:|---:|
| add idle (900/0.10) | 4.63 | 0.0134 | 0.814 | 8.51 |
| **comb idle** | 3.79 | 0.0047 | **0.995** | **33.6** |
| add cruise (2500/0.50) | 4.54 | 0.0071 | 0.833 | 9.93 |
| **comb cruise** | 4.05 | 0.0011 | **0.988** | **41.1** |
| add WOT (6000/1.00) | 3.76 | 0.0319 | 0.934 | 6.88 |
| **comb WOT** | **1.79** | 0.0002 | **0.999** | **52.5** |

rpm掃引(1200〜6000、load0.5、6点)でも同傾向が一貫(comb HNR 32〜54dB、
c2c 0.937〜0.999)。

位相・キャビンA/B(cruise):
- add schroeder-pos: HNR 9.93→3.82、flatness 0.0071→0.0143
- add cabin on(wet0.45): crest 4.54→3.32、HNR 9.93→9.06(微減)
- comb cabin on: HNR 41.1→**43.0(悪化)**

高域(2–8kHz)非周期性: 両経路とも自己相関(1サイクル遅延)0.0007〜0.11と低く、
経路間で顕著差なし — 単独の主要因ではない。

### 対策の優先順位

| 優先 | 対策 | 対象 | コスト | 期待効果 |
|---|---|---|---|---|
| **1** | direct に既存の combustion roar ノイズボイス(`combustion_bp`/`combustion_env`)を接続し、intake/mech gainをcfgベース(約3倍)に揃える | 標準構成 | **低**(既存コードの配線のみ) | **大**(HNRを一桁台へ = 最大要因に直接効く) |
| **2** | direct にper-cylinderタイミング/振幅ジッター導入(powertrain側配線 or CylinderSimに燃焼確率要素追加) | 標準構成 | 中 | 中〜大(c2c 0.94-0.999→0.8台へ。対策1と併用評価) |
| **3** | 高負荷クレストファクタ崩壊の緩和(15.0固定ゲインのload依存化 or 4xOS既定適用) | 標準構成 | 低〜中 | 中 |
| 4 | 加算合成パスの部分Schroeder/弱ランダム位相の検討 | additive | 低 | 中(ラフネスとのトレードオフ判断要) |
| 5 | キャビンバイパス解除 | 標準構成 | 低〜中 | 小〜中(**単独では逆効果の実測あり、対策1と併用が前提**) |
| 6 | rpm掃引フォルマント挙動のLPC再調査 | 両経路 | 中 | 不明 |

未解決: 実録音基準の欠如(市販車の車内録音1本でも入手し同指標で閾値較正
すべき)、フォルマント追従性はLPC/ノッチ残差解析での再測定が必要。**対策1は
`synth.rs` の配線変更のみで実現可能な見込みで、コスト対効果最大 — 次作業の
最優先候補**(§2.10 参照)。

## §2.4 構造的不足(★メイン軸)

対象: リポジトリ全体。挙動修正は一切なし(読み取り専用の構造監査)。

### 総評

「音源DSPの作り込み」には数か月分の投資があるが、**「車内で本当に聞こえる音を
網羅する」「OSIの状態を音に結びつける」「トレイトで拡張可能にする」という
構造面はPhase 10からほぼ動いていない**。

- 実車の車内で常時聞こえる音源のうち**半分以上が存在しない**(トランス
  ミッション/ギヤノイズ、サスペンション突き上げ、ブレーキ鳴き、HVAC、雨音、
  EVモーター等)
- OSIが提供するデータのうち**音響に使えるものの大半が未読/未使用**(ホイール
  スリップ、ギア段、トルク、ステアリング角、天候、他車分類の詳細等)
- 設計書の3トレイトのうち**`SoundSource`と`PowertrainModel`はコード上に
  一切存在しない**。`main.rs`に全音源が直書き
- **EVモーター音源が存在しない**(`EvMotorSynth` grep 0件)
- **VBAPが存在しない**。`Spatializer`トレイトはステレオ`(f32,f32)`固定で、
  多ch拡張にはtrait再設計が要る
- egoの音源プリセットは**常にCLI固定**(`compact_car`/`i4_na`)。OSIのego
  車種分類は一切参照されない(他車には車種分岐があるのにegoには無い非対称)

### 構造的不足の一覧(重要度×コスト)

**1-A. 【最優先】アーキテクチャ的負債**

| 項目 | 現状(根拠) | 重要度 | コスト | 依存 |
|---|---|---|---|---|
| `SoundSource`トレイト不在 | design.md §3.4定義、grep 0件。`main.rs`の`AudioBridge::start`(596–620)が型を書き並べて直列に呼ぶ | 高(全追加コストに波及) | 中 | なし |
| `PowertrainModel`トレイト不在 | design.md §3.4/§7明記、未実装 | 高 | 小〜中 | EvMotorSynthの前提 |
| `EvMotorSynth`不在 | design.md §4.2に設計、実体grep 0件 | 高(EVシナリオ再生不能) | 大 | PowertrainModel trait |
| `Vbap`不在 | `spatializer::lib.rs`にNull/SyntheticBinauralHrtfのみ。traitがステレオ固定、`channel_count()`未実装 | 中 | 大 | 実機多ch環境待ち |
| `dsp-core`未抽出 | Biquad/ノイズ生成器が**9ファイルに重複**(road/wind/cabin/powertrain/spatializer/psychoacoustics/lfn/other-vehicles×2、grep実測) | 中 | 中 | なし |
| egoの車種プリセット固定 | `scene::Kinematics`はegoのvehicle_classificationを保持しない。他車には`VehicleType::from_osi_vehicle_type`分岐があるのにegoに無い | 中 | 小〜中 | scene拡張 |
| 制御ループが固定レートでない | 設計書は「~200Hz control loop」だが`main.rs::run()`は`tokio::select!`のストリーム到着駆動のみで専用タイマ無し。パラメータ更新はesmini配信レート依存 | 中 | 小 | なし |

**1-B. 【音源網羅性】実車で聞こえるが存在しない音**

| 音源 | 現状 | 巡航 | 加速 | アイドル | コスト |
|---|---|---|---|---|---|
| ギヤ/トランスミッション/デフ唸り | grep 0件。`gear`はscene取得のみ、AudioBridgeに未配線(ログ出力のみ) | 中 | **高**(変速ショックは加速時の主要キュー) | 低 | 中 |
| サスペンション突き上げ/段差 | grep 0件。road crateコメント(56行)「No attempt is made to model surface type, slip, or cornering」 | 低 | 低 | ― | 中 |
| ブレーキ鳴き/ABS | `brake`はscene取得のみ、AudioBridge未配線。design.md §5.4は用途明記 | ― | 低 | ― | 中〜大 |
| HVAC送風音 | grep 0件、design.mdにも無し | 中(常時ノイズフロア) | ― | 高 | **小** |
| 雨音・路面濡れ | `Precipitation`(8段階)はproto完備だがsceneは`GroundTruth.environment`を一切読まない | 中 | 中 | ― | 中 |
| ウインカー/操作音 | grep 0件 | 低 | 低 | 低 | 小 |
| ターボ過給/ウェイストゲート | 言及なし | ― | 中〜高 | ― | 大 |
| タイヤスキール | design.md §4.3「応用」、未実装 | 低 | 中 | ― | 中〜大 |
| 排気テールパイプ別音源 | エンジンは単一空間点。管共鳴はスペクトル整形のみで、車体後方からの空間放射は無し | 中 | 中 | 低 | 中 |
| EVモーター音 | 1-A参照 | 高 | 高 | 高 | 大 |

実装済みで質が高いもの(参考): 4輪ロードノイズ、風切り音(Curle則+Strouhal)、
他車Doppler(遅延線、ユニットテスト付き)、DFCO crackle、燃焼シミュレーション。

**1-C. OSI未活用の橋渡し(重要抜粋)**

| 欠落 | 重要度 | コスト |
|---|---|---|
| `WheelData.slip`(直接値)未使用 — スキール音の最短経路 | 高 | 小〜中 |
| `WheelData.rotation_rate`未使用、4輪とも単一speed駆動 | 中 | 中 |
| `vehicle_motion.acceleration`がAudioBridge未配線(design.md自身が「ブースト音」を謳う) | 中 | 小 |
| `Motor.torque`未取得(throttleを負荷の代理に使用) | 中 | 小 |
| `pedal_position_clutch`/`VehicleSteeringWheel`未使用 | 低〜中 | 中 |
| `EnvironmentalConditions`(温度/湿度/風速風向/降水/霧)をsceneが一切読まない | 中 | 中 |
| `wind.speed`/`origin_direction`未使用 — 風切り音が車速のみ依存で、追い風/向かい風の相対風速差(空力音の支配要因)を無視。物理的に不正確 | 中 | 中 |
| `lane_boundary`分類(路面タイプ推定)未使用 | 低 | 中 |

**1-D. 動的挙動**
- 負荷指標がthrottleペダル位置のみ(torque未取得)— 勾配などで誤差
- シフトチェンジ表現が構造上不可能(gear未配線、RPMフレア・変速ショック無し)
- 他車ドップラーは実装済みで良好
- ego急加減速の音響表現が構造的に欠落(acceleration未配線)

**1-E. 状態管理・ジッパーノイズ**
- egoのrpm/throttle/speedは1-pole IIRスムージング済み — 良好
- **他車の空間パラメータはスムージング無し**: `pool.rs::tick()`がOSIフレーム
  到着ごとの生値で`set_source_position`→`SyntheticBinauralHrtf::recompute()`
  がITD/ILD/ゲインを瞬時再計算。更新レートが低いとステップ状クリック/
  ジッパーノイズの構造的リスク
- `SyntheticBinauralHrtf`は`elevation_rad`を無視("Elevation is ignored for
  now")— 高低差シナリオで垂直定位喪失

**1-F. 再生系**
- 事実上バイノーラル専用。trait戻り値`(f32,f32)`固定でVBAP追加にはtrait
  再設計が必要
- 頭部トラッキングgrep 0件(design.mdの非ゴールにも明示なし=未決定事項)

### OSI未活用フィールド一覧(全走査)

HostVehicleData: curb_weight, pedal_position_clutch, gear_transmission(取得
のみ), motor[].torque, pedal_position_brake(取得のみ), vehicle_steering_wheel,
wheel_data[].rotation_rate, wheel_data[].slip, current_curvature,
orientation_rate, acceleration(取得のみ・未配線), VehicleAutomatedDrivingFunction。

GroundTruth/Environment: precipitation, wind.speed/origin_direction,
temperature/pressure/humidity(以上未使用)、fog/illumination/sun/clouds
(意図的除外、妥当)。

MovingObject: egoのvehicle_classification未適用(他車のみ使用)。lane_boundary
分類未使用。

### 設計書との乖離

| design.md/CLAUDE.mdの記述 | 実態 |
|---|---|
| `trait SoundSource`が抽象化の核 | 存在しない(grep 0件)、main.rs直書き |
| `trait PowertrainModel`、`EvMotorSynth` | 存在しない |
| `Vbap(SpeakerLayout)` | 存在しない、trait自体ステレオ固定 |
| `dsp-core` | 存在しない、9ファイル重複 |
| control loop ~200Hz | 固定タイマ無し、gRPC到着駆動 |
| `rtrb`ロックフリーキュー | 未使用(`Arc<AtomicU32>`スロットで代替。設計として妥当だが記述と不一致) |
| §5.4 OSI活用表の「ブースト音」「4輪モジュレーション」「雨天変化」「ブレーキ鳴き」 | いずれも未配線/未実装 |
| Phase 11以降・VBAP・HUTUBS・dsp-core | design.md自身が「未着手」と明記(正確) |

**design.md自体が古い**: 「開発休止」明記後もPhase 7a〜7f・W1〜W6・T3系の
チューニングが続いており、Phase一覧・現状サマリが実態を反映していない。

### 推奨ロードマップ

**R1(最優先・小コスト): 配線漏れの解消** — 新規DSP不要
1. `acceleration`をAudioBridgeに配線
2. `Motor.torque`をsceneに追加取得し直接負荷指標に
3. `gear`/`brake`を音響パラメータとして配線(簡易シフトショック/エンブレ音)
4. egoのvehicle_classificationをsceneに保持しOSI駆動でプリセット選択

**R2(中コスト・高インパクト): トレイト抽象化とdsp-core抽出** — 新規音源を
1つ追加する前に着手すべき
5. dsp-core抽出(9箇所重複の統一)
6. `SoundSource` trait導入、main.rs直書き配線の置換
7. `PowertrainModel` trait導入(EVの前提)
8. 制御ループに専用~200Hzタイマ
9. 他車空間パラメータにego同様の一次スムージング(ジッパーノイズ対策)

**R3(中〜大): 未活用OSIフィールドの音響化**
10. `WheelData.slip`によるスキール音トリガ
11. `rotation_rate`の4輪個別反映
12. `precipitation`→road noise変調+雨音レイヤ
13. 相対風速(wind.speed/direction)の組み込み

**R4(大): 新規音源**
14. EVモーター音(PowertrainModel実装として)
15. トランスミッション/ギヤノイズ、ターボ過給音
16. VBAP(trait再設計とセット、実機多ch環境が使える段階で)
17. ブレーキ鳴き、HVAC、雨音打撃音など

補足: R1・R2は「聞こえ方を変えない」配線・リファクタでMOSQITO測定資産を
壊さない。design.mdのPhase表・現状サマリ更新も並行推奨。

## §2.5 標準構成の信号チェーン全体図

コード編集なし、`target\release\psychoacoustics_test.exe`による実測とソース
読解のみで検証。

### 2.5.1 主要発見

1. `tick_combustion_direct`([`synth.rs:1582-1741`](../../crates/powertrain/src/synth.rs#L1582))
   は`tick`([`synth.rs:786-1564`](../../crates/powertrain/src/synth.rs#L786))
   と比べて調和スタック・DFCO・クラックル・パルスバースト・インジェクター
   クリック・排気フォルマント・燃焼ロアノイズ・シリンダ間ジッター・synth内蔵
   リミッターを一切持たない、大幅に簡略化された別実装。`exhaust_comb`・
   `body_resonators`・waveshaper・`output_gain`のみ共有。
2. **ハーネスの`--cabin`フラグは`--combustion`時のキャビンバイパスを再現
   しない** — main.rsは`cabin_enabled && !use_combustion_sim`
   ([`main.rs:463`](../../crates/app/src/main.rs#L463))で無条件バイパス
   するが、`psychoacoustics_test.rs`の`synthesize()`にはこの条件が無い。
   実測でSが0.6308→0.3117に激変することを確認(重大。§2.6のcabin行と対応)。
3. **main.rsの実行パスにVelvetDecorrelator(W6b脱相関)が存在しない** —
   main.rsはimportすらしていないが、ハーネスは既定で有効。過去のW6(b)投稿は
   実機に存在しない処理を測定した可能性がある。
4. combustionパスでリミッターの二重掛けは無い(synth内蔵は呼ばれず、main.rs
   もマスター1箇所のみ)。二重掛けは加算合成パス(`tick`)側の既知の別問題で、
   標準構成には無関係。

### 2.5.2 main.rs(実機・RTオーディオコールバック)

```
                          [制御スレッド ~200Hz]
                          rpm/throttle/speed
                                 │ (Arc<AtomicU32> 経由, ロックフリー)
                                 ▼
┌─────────────────────────── RTオーディオコールバック (main.rs:573-621) ───────────────────────────┐
│                                                                                                    │
│  IceAdditiveSynth::tick(rpm, load)  ── synth.rs:786                                               │
│    └─ combustion_sim.is_some() ⇒ 分岐 ── synth.rs:800-802                                         │
│         └─ tick_combustion_direct(rpm, load) ── synth.rs:1582                                     │
│              [combustion sim 10kHz → 48kHz補間 → DC除去 → ×15ゲイン+微分                          │
│               → exhaust comb → asymmetric_tanh(±4x OS) → body resonator bank                     │
│               → intake/mech ノイズ(定数レベル) → sub_bass → ×output_gain]                         │
│              ※ synth内蔵 PeakLimiter は呼ばれない (§2.7 参照)                                     │
│                                 │ engine_mono (f32, mono)                                         │
│                                 ▼                                                                 │
│  cabin: Option<CabinFilter> ── main.rs:463                                                        │
│    if cabin_enabled && !use_combustion_sim { Some(...) } else { None }                            │
│    ⇒ --combustion 指定時は常に None ⇒ ★キャビンフィルタ完全バイパス★                              │
│                                 │ engine_coloured == engine_mono (バイパス時)                     │
│                                 ▼                                                                 │
│  engine_spatial: SyntheticBinauralHrtf ── main.rs:470-480                                         │
│    .process(engine_coloured) → (l, r)                                                             │
│                                 │                                                                  │
│    ┌────────────────────────────┼────────────────────────────────────────┐                       │
│    │ road (4輪, 各ホイール位置)   │ wind (2ヶ所Aピラー)      │ other_vehicles       │             │
│    │  road_sources[i].tick()     │  wind_sources[i].tick()  │  pool.tick()         │             │
│    │  × road_gain (既定1.0)      │  × wind_gain (既定1.0)   │  × other_vehicle_gain│             │
│    │  → road_spatials[i]         │  → wind_spatials[i]      │  (座標のみ、専用     │             │
│    │  .process() → (wl,wr)       │  .process() → (wl,wr)    │   スパシャライザ無)  │             │
│    │  l+=wl; r+=wr (main.rs:592) │ l+=wl;r+=wr (main.rs:602)│ l+=ol*g;r+=or*g      │             │
│    └────────────────────────────┴────────────────────────────────────────┘                       │
│                                 │ l, r (engine+road+wind+other_vehicles 合算後)                    │
│                                 ▼                                                                  │
│  master_limiter: StereoPeakLimiter ── main.rs:570-571, 620                                        │
│    threshold=0.95, attack=DEFAULT_LIMITER_ATTACK_S(50µs), release=50ms, linked=true (既定)        │
│    .process(l, r)  ← ★リミッターはここ1箇所のみ★                                                  │
│                                 ▼                                                                  │
│                        cpal 出力 (48kHz, L/R)                                                     │
└────────────────────────────────────────────────────────────────────────────────────────────────┘
```

road/wind に VelvetDecorrelator は無い(2.5.4節参照)。

### 2.5.3 psychoacoustics_test.exe(測定ハーネス、`--source mix`)

```
IceAdditiveSynth::tick() → (cabin: --combustionバイパス非対応、後述) → engine_spatial
  → road×4(+VelvetDecorrelator) → wind×2(+VelvetDecorrelator) → master StereoPeakLimiter
  → frames → mono_sum → psychoacoustics::analyze()
```
other_vehicles は存在しない。

### 2.5.4 main.rs とハーネスの配線差

| 項目 | main.rs | ハーネス | 影響 |
|---|---|---|---|
| キャビンバイパス | `--combustion`時は無条件`cabin=None`(main.rs:463) | **再現していない**。`--cabin`を渡すと`--combustion`の有無に関わらず適用(psychoacoustics_test.rs:592-601のコメントでも明記) | **重大**。実測で確認(下記) |
| road/wind VelvetDecorrelator | main.rsはimportすらしていない(16-35行に`VelvetDecorrelator`無し、audio callback内にも呼出無し) | 既定で有効(`no_decorrelator`既定false) | **中**。W6(b)関連の既存投稿は実機に存在しない処理を測った可能性 |
| other_vehicles | 実装あり(main.rs:609-617) | 存在しない | 中。標準構成(1台)では影響小 |
| road_gain / wind_gain | CLIフラグあり、既定1.0、乗算あり | フラグ自体が無く無乗算 | 低(既定値1.0なので数値上無害) |
| `ice_cfg.cylinders`のcombustion_config同期 | 明示的に同期(main.rs:445) | 同期していない | 低(現状`cylinders`はdirect側で無音響影響。将来参照されれば潜在バグ) |
| マスターリミッター | StereoPeakLimiter(main.rs:570-571,620) | 同一パラメータ・同一意味論 | 一致 |
| synth→cabin→spatializerの順序 | 同順序 | 同順序 | 一致 |

**実測(キャビンバイパス再現の欠落を裏付け)**:
`--source engine --rpm 2500 --load 0.5 --combustion --engine b18c5`

| 構成 | R | S |
|---|---|---|
| ハーネス既定(cabin無し、main.rs相当) | 0.113128 | 0.6308 |
| `--cabin`(main.rsなら発生しない状態) | 0.101883 | **0.3117** |
| `--cabin --cabin-wet 0.30` | 0.114743 | 0.3663 |

`--cabin`の有無でSがほぼ半減する差が出る。もし誰かが「combustion + cabin」の
組で測定してしまうと、実機に存在しない音を測っていることになる。既存投稿は
`--cabin`を付けずに測っているため実害は無いが、フラグ組合せ自体が罠。

### 2.5.5 `tick`と`tick_combustion_direct`のボイス構成差分

| ボイス/機構 | `tick` | `tick_combustion_direct` | 根拠 |
|---|---|---|---|
| 調和サイン・スタック | ○ | ✕ | synth.rs:1258-1284 |
| 半整数次数スタック | ○ | ✕ | synth.rs:1216-1221/1294-1301 |
| Phase10 モーダルバンク | ○(opt-in) | ✕ | synth.rs:940-978, 1178-1230 |
| Phase7b 圧力パルス包絡E(φ) | ○ | ✕(物理シム圧力が直接信号) | synth.rs:1142-1147のみtick内 |
| T3-c Schroeder位相 | ○(opt-in) | ✕ | 実測確認済み |
| DFCO/オーバーラン検出 | ○ | ✕ 全く無い | synth.rs:804-835のみtick |
| クラックルボイス | ○ | ✕ | synth.rs:1451-1458 |
| Phase7c パルスバースト(900Hz "pop") | ○ | ✕(構築のみ・未呼出) | tick:1394-1413 |
| Phase7f インジェクタークリック | ○ | ✕(構築のみ・未呼出) | tick:1430-1440 |
| 排気フォルマントバンク | ○ | ✕(構築のみ・未反復) | tick:1313-1319 |
| 燃焼ロアノイズ | ○ | ✕(未呼出) | tick:1500-1504 |
| Phase9 アイドルハント/slow-AM LFO | ○ | ✕ | synth.rs:892-923,1520-1530 |
| Phase9 AR(1)振幅ジッター | ○ | ✕(状態は構築のみ) | 1198-1200等 |
| 排気コム(exhaust_comb) | ○ | ○ 共有インスタンス | tick:1311/direct:1668 |
| ボディレゾネーターバンク | ○ | ○ 共有インスタンス | tick:1370-1377/direct:1698-1705 |
| 非対称waveshaper(±4xOS) | ○ | ○ 共有ロジック | tick:1531-1547/direct:1677-1689 |
| intake/mechノイズ | ○(cfg値でスケール) | ○だが**レベルはハードコード**(0.08/0.05) | tick:1477,1493/direct:1713,1717 |
| synth内蔵PeakLimiter | ○呼出あり | ✕**呼ばれない**(意図的) | tick:1563/direct: コメント1733-1737で明記 |
| 構造伝播サブベース | ✕ | ○ direct専用の追加項 | synth.rs:1719-1731 |

**リミッター二重掛けについて**: `tick_combustion_direct`は`self.limiter`を
呼ばない(意図的、コメント明記済み)。main.rsもマスターリミッター1箇所のみ。
**標準構成では二重掛けは発生しない**。加算合成パス(`tick`)は内蔵+マスターの
二段掛けが存在するが、これはcombustionパス固有の問題ではない(§2.9参照、
次の監査者は再確認不要)。

### 2.5.6 デッドコード・未読フィールド一覧(`tick_combustion_direct`専用)

構築だけされ、`tick_combustion_direct`の実行パス上は一度も`process`/読取が
呼ばれないもの: `combustion_bp: Biquad`, `combustion_env: AttackReleaseEnv`
(元: `combustion_noise_center_hz/q`, `combustion_attack_s/release_s`)、
`pulse_burst_bp`, `pulse_burst_rng`, `pulse_burst_decay_coef`(元:
`pulse_burst_*`一式)、`injector_click_bp`, `injector_click_rng`,
`injector_click_decay_coef`, `injector_click_env`(元: `injector_click_*`
一式)、`exhaust_formants: Vec<Biquad>`(元: `IceConfig::exhaust_formants`)、
`crackle_bp`, `crackle_rng`, `crackle_env`等Phase 7c一式、`self.limiter:
PeakLimiter`(意図的、バグではない)、`cyl_bias`, `cyl_freq_mult`,
`cyl_amp_mult`, `cyl_pulse_env`, `cyl_rng`, `cyl_amp_ar1_state`等
per-cylinder状態配列全体、`modal_harmonic_bank`, `modal_ctrl_tick`,
`modal_wobble_phase`。RT予算への影響は無い(`new()`一回限りの構築)が、
コードの見通しを損ねている(§2.3の合成音感対策1で、このうち
`combustion_bp`/`combustion_env`を実際に配線することを推奨)。

## §2.6 全作業項目の適用状況マトリクス

測定日: 2026-08-06 / 測定ツール: `target\release\psychoacoustics_test.exe`
(working treeに`psychoacoustics_test.rs`の未コミット差分あり — `--engine`
フラグの追加のみで、デフォルト値の挙動には影響しないことを`git diff`で確認済み)

この節の基準値(`R=0.113128, S=0.6308`)は redline_rpm/cylinders 同期修正の
適用タイミングの関係で §2.0 の最終確定値(`R=0.113108, S=0.6080`)よりわずかに
古い working tree に対するものである(差は数%、いずれも `crates/` 配下は無
変更)。**本節の相対的なA/B判定(効く/効かない、変化率)自体は影響を受けない**。

標準構成ベースライン(この節内基準):
```
engine: --source engine --rpm 2500 --load 0.5 --combustion --engine b18c5
  → R=0.113128 S=0.6308 F=0.007355 N=0.031603 PA=0.038354 IC=1.0000

mix:    --source mix --rpm 2500 --load 0.5 --speed 25 --combustion --engine b18c5
  → R=0.192028 S=0.4744 F=0.005891 N=0.072433 PA=0.084791 IC=0.3001
```

### 2.6.1 適用状況マトリクス

| # | 項目 | フラグ | 判定 | engine単体 A/B | mix(またはroad/wind単体) A/B |
|---|---|---|---|---|---|
| W2 | 波形整形4xオーバーサンプル | `--waveshaper-oversample-4x` | **効く(engine)/mixでは希釈かつ逆転** | R 0.113128→0.111048(-1.8%), S 0.6308→**0.5431(-13.9%)** | mix: Rほぼ不変(0.192028→0.192035), S **0.4744→0.4930(+3.9%、逆方向)** |
| W3 | リミッター平滑化+L/Rリンク | `--limiter-legacy`(反転) | **engineでは事実上効かない/mixでは明確に効く** | R 0.113128→0.113064(誤差内) | mix: R **0.192028→0.203473(+6.0%)**, N/PA も+7〜8% |
| W4 | Windローパス係数修正+傾斜 | `--wind-lpf-mode legacy\|corrected\|steep` | **効く(wind単体・mix双方)** | (engineへの影響なし=想定通り) | wind単体: legacy→steep S **4.7119→2.2017(-53%)**, R不変。mix: S **0.8179→0.4744(-42%)**, R不変 |
| W5 | 白色→LFN低変動ノイズ | `--noise-mode white\|lfn` | **効く(road/wind単体)/mixでは希釈も方向一致** | (影響なし) | road: R **0.183688→0.179672(-2.2%)**。wind: R **0.013566→0.012201(-10.1%)**。mix: R -0.73%。★work-items文書自身が生成器バグ("最後の着色で平坦化が復活")を記録済みで、この数値も未修正の同じ生成器 |
| W6a | トレッドボイス多重化 | `--tread-voice-count 1\|3` | **flagは効くがRへの影響は僅少(想定通り)** | (影響なし) | road: R+0.05%、mix: R+0.1% — ともにほぼ不変 |
| W6b | 両耳デコリレータ | `--no-decorrelator` | **強く効く。IC以外にRも大きく動く(想定外)** | (engineには不適用=IC=1.0で確認) | road: ON→OFF R **0.179672→0.220238(+22.6%)**, IC0.2465→0.9035。mix: R **0.192028→0.233050(+21.4%)**, IC0.3001→0.9192, N/PA+23% |
| W6c | Road低域シェルフ | `--road-sub-bass-gain-db 0\|3` | **効く。road単体でもNが逆方向に動く(work-items記載の再現)** | (影響なし) | road: 0→3dB R**+5.2%**, N**-7.9%(逆方向)**。mix: R+2.1%, S**-4.9%(逆方向)**, N-6.8% |
| T3-b | パルス包絡フロア | `--pulse-floor` | **効かない(comb経路, bit-identical)** | 完全一致 | mixも完全一致 |
| T3-c | Schroeder位相 | `--harmonic-phase schroeder-pos\|neg` | **効かない(comb経路, bit-identical)** | pos/negとも完全一致 | mix(pos)も完全一致 |
| §6.3 | キャビンwet | `--cabin`[`--cabin-wet`] | **ハーネス上は強烈に効くが実機(main.rs)では無効** | R **0.113128→0.101883(-9.9%)**, S **0.6308→0.3117(-50.6%)** | mix: ほぼ不変(engine寄与がroad/windに希釈) |
| — | pulse-burst-mix | `--pulse-burst-mix 0.8` | **効かない(comb経路, bit-identical)** | 完全一致 | — |
| — | injector-click-mix | `--injector-click-mix 0.8` | **効かない(comb経路, bit-identical)** | 完全一致 | — |
| B1–B4 | WAV書出/校正 | `--wav-dir`,`--calibrate`等 | **対象外**(測定インフラでありA/B判定になじまない) | — | — |
| CF-1 | クレストファクタ回転数特性 | (専用フラグなし。分析結果) | **対象外**(分析であり合成コードのA/Bではない。ただし`--pulse-floor`の"counterproductive"判定の根拠) | — | — |

§6.3 cabinの重要な注記(ツール自身のhelp文言より): `--cabin`のhelpに「この
ハーネスは`--combustion`が実際にはmain.rsでキャビンフィルタを丸ごとバイパス
することを意図的に再現していない」と明記されている。つまり上表のcabin行の
効果は**測定ハーネス内でのみ観測できる**もので、実際の`--combustion --engine
b18c5`実行バイナリではmain.rsのバイパスにより一切聞こえない。§2.5.2の裏付け
であると同時に、「ハーネスでは効くように見えるのに実機では効かない」という
より危険な形の不一致が定量的に確認された。

### 2.6.2 R=0.161945/S=0.6597 の乖離調査(§2.0の訂正の根拠)

**結論: 現HEADのどのフラグ組合せでも再現不可。最有力の説明は監査ドキュメント
執筆時の転記・測定ミスであり、コード変更によるものではない。**

根拠:
1. `git diff 8db6c20 HEAD -- crates/`は完全に空 — T3-c実装コミット
   (`8db6c20`、docs記録`18770c0`)からHEADまで`crates/`配下のコードは一切
   変更されていない。
2. 未コミット差分(`psychoacoustics_test.rs`)は`--engine`フラグ追加のみで、
   デフォルト値の挙動は旧来のハードコード`i4_2l_na()`と完全同一。
3. 同一コマンドを5回連続実行してbit-identicalを確認 — 非決定性は原因ではない。
4. `git reflog`に発見したdangling commit `5aaa691 TEMP: staged
   publish-readiness fixes`を確認したが、LICENSE/README/.gitignore/vendored
   protoのみで`crates/`配下の変更はゼロ。無関係と判明。
5. `--limiter-legacy`, `--waveshaper-oversample-4x`, `--harmonic-phase
   schroeder-pos/neg`, `--pulse-floor`(+`--pulse-floor-max 1.0`),
   `--harmonic-level-scale 0.5/2.0`, `--cabin`(+`--cabin-wet 0.30`)を単独・
   組合せで試したが、いずれも`0.161945/0.6597`に一致しない。
6. additive(非combustion)経路でも同様の小さな乖離(0.4〜0.6%)を確認したが、
   comb側の乖離(7.6%/7.7%)より1桁小さく性質が異なる可能性が高い(浮動小数点
   累積誤差やビルド環境差で説明可能な範囲)。

### 2.6.3 想定外の発見

1. **W6b(`--no-decorrelator`)はICだけでなくRproxyも約+22%動かす。**「定位」
   のための項目として分類されていたが、デコリレータOFFでroad単体・mix双方で
   ラフネスプロキシが20%超動く。モノサム(L+R)に対するコムフィルタ的干渉が
   15-300Hz帯の包絡変動を変えている可能性が高い。W6bの主観評価時はラフネス
   変化も同時に起きていることに注意すべき。
2. **W2(`--waveshaper-oversample-4x`)はmixでSが逆方向に動く。** engine単体
   でS-13.9%(意図通り)だがmixでは+3.9%と逆転。マスターリミッターとの
   相互作用が疑われる。engine単体の数値だけでmixでの効果を早合点しないこと。
3. **W6c(`--road-sub-bass-gain-db`)はroad単体でもNが逆方向に動く。**
   work-items文書はmix限定の説明だったが、`--source road`単体でも同じ逆転
   (N-7.9%)が再現され、単体測定でもマスターリミッターが作動していることが
   確認できた。
4. **§6.3 cabinはハーネスと実機で判定が食い違う唯一の項目**(上記参照)—
   今後誰かが`--cabin`の実測を根拠に効果を主張するリスクがある。
5. **T3-b/T3-c/pulse-burst-mix/injector-click-mixはcomb経路で完全にbit-
   identical。**「効果が小さい」のではなく出力バッファが1ビットも変わらない
   — これら4フラグはcomb経路のコードパスに到達すらしていないことを数値的に
   確認した。

## §2.7 燃焼シミュレーション健全性・性能

対象: 標準構成`--combustion --engine b18c5`(Honda B18C5 VTEC, `crates/combustion`
+ `powertrain::synth::tick_combustion_direct`)。

### 2.7.1 最重要の発見: 測定ハーネスのredline_rpm未同期バグ(深刻度: 高、修正済)

実バイナリで`--engine b18c5 --rpm`を7000〜10000まで振ったところ、
**7000rpm以上の出力が完全にビット同一**になった(`cmp`で差分ゼロ、複数RPM値で
再現)。スペクトルの基本周波数を見ると`--rpm 8000`指定でも実際の発火周波数は
233.4Hz≈7000rpm相当のまま(8000rpmの期待値は266.7Hz)。

原因: `psychoacoustics_test.rs`の`synthesize()`は`--engine b18c5`時に
`ice_cfg.combustion_config = Some(EngineConfig::b18c5_vtec())`(redline 8400)
をセットするが、**`ice_cfg.redline_rpm`を同期していない**。デフォルトの
`IceConfig::redline_rpm = 7000.0`が残ったまま。`tick()`は
`tick_combustion_direct`へ分岐する前に`rpm.clamp(0.0, self.cfg.redline_rpm)`
するため(synth.rs:787,801)、常に7000rpm相当で鳴っていた。

対照的に`main.rs`(実行時本体)は`ice_cfg.redline_rpm = ecfg.redline_rpm as
f32;`([`main.rs:446`](../../crates/app/src/main.rs#L446))を正しく実行して
おり、**このバグはmain.rsには無い**。

スタンドアロン検証ハーネスで再現・修正版と並べて確認:
```
   rpm    f_buggy    f_fixed | f_expect
  6990     233.01     233.01 |    233.00   (7000rpm未満は一致=正常)
  7500     233.01     250.00 |    250.00   ← buggyがここから凍結
  8400     233.01     280.70 |    280.00
  9000     233.01     280.70 |    300.00   (fixedもクランプ=意図通り)
```

影響: b18c5/m52を7000rpm超で測定したあらゆる`psychoacoustics_test`実測値は、
実際より低いRPMの挙動を計測していた。§2.2の1-5(rpm非単調)の実測値のうち
7000rpm付近の点は本バグの影響下にあった可能性があるため、次の監査者は
修正後の値で再確認するとよい。修正コストは低く(`main.rs:446`と同一の1行)、
本監査中に修正済み(未コミット)。`crest_sweep.rs`に同種の穴が無いかは未確認。

### 2.7.2 観点別結果

1. **補間/エイリアシング** — 線形補間自体に階段状アーティファクトなし。実WAV
   (2500/5900/6500rpm)の0–24kHzスペクトルは折り返しイメージのバンプが無く
   単調減衰。理論的懸念(未確証): 10kHzは物理シミュレーションの積分刻みでも
   あり、blowdownパルスの実時間幅はrpmに反比例して縮む(2500rpmで~27サンプル/
   イベント、redlineで~8サンプル)。高回転ほどアンダーサンプリングに不利と
   いう理屈は成立するが実測で直接の証拠は見つからず。**判定: 実測範囲内で
   問題なし、高回転エイリアシングは未確証の理論的懸念として残す**。
2. **`pressure_ac * 15.0`ゲイン** — near_rail(|sample|>0.94)は通常条件で
   0.1–1.0%、NaN/Inf無し、ハードクリップの痕跡無し。一部WAVでピークが
   0.96–0.99に達しマスターリミッタの公称0.95をわずかに超えたが、これは
   L/R独立リミット後のモノダウンミックスに起因する測定上のアーティファクト。
   **判定: 問題なし**。
3. **DC除去** — `Biquad::highpass(10.0, 0.707, sr)`が生圧力信号のDCを除去。
   実WAV平均値は0.003〜0.028(ピーク振幅比0.3%〜2.9%)。原因はHPFより後段の
   非対称処理(`asymmetric_tanh`、body-bankのピンクノイズ励振)がDCを再付与
   するため。**判定: 軽微な残留DCあり(低深刻度)、HPF自体は機能している**。
4. **数値安定性** — redline_rpm修正済み条件で`rpm∈{0..50000}` ×
   `load∈{-1.0..2.0}`全組合せ、および明示的NaN投入を確認。有限入力では
   NaN/Inf/非正規化数は一切発生せず、absurd rpmでもクラッシュしない。
   `rpm=NaN`を持続的に与えると出力もNaNになるが、**単発NaN混入は次サンプル
   で即座に自己回復**(理由: Rustの`f64::min/max`のIEEE754準拠仕様が偶然
   安全網として機能。意図した防御ではなく脆い)。**深刻度: 低**。加えて
   `redline_rpm`(8400)が「表示用redline」と「tick()のハードクランプ」を
   兼務しており、実車の8400–9400rpmレブリミッタ域を再現できない
   (深刻度: 低)。
5. **RTセーフティ**(コード監査) — `tick_combustion_direct`の呼出経路
   (`EngineSim::step`, `CylinderSim::step`, `CombustionChamber::step`,
   `GasSystem::*`, `flow::compressible_flow`)を確認。allocは構築時のみ、
   Mutex/RwLock/Arc無し、I/O無し。`while combustion_phase >= 1.0`ループは
   phase_incが定数のため高々1回。**判定: 問題なし**。
6. **b18c5固有要素** — VTEC切替(5800rpm)は固定RPM比較でRMS +66%の明確な
   段差。連続RPMランプ(5000→6500rpm/2秒)でサンプル間deltaを測定した結果、
   クロスオーバー付近のdelta(0.007–0.018)はランプ全体の最大値(0.044、通常の
   発火エッジ由来)の範囲内で突出した不連続は無い。**判定: VTECは音に明確に
   現れ、クリック等のアーティファクトは無い**。firing_offsetsは全気筒同時
   点火とのA/Bで、発火周波数が理論通り1/4(83.3Hz→20.8Hz@2500rpm)、振幅が
   約3.3倍に変化。**判定: firing_offsetsは出力に明確に効いている**。

### 2.7.3 発見した問題一覧(優先度順)

| # | 内容 | 深刻度 | 該当箇所 | 修正コスト |
|---|---|---|---|---|
| 1 | `psychoacoustics_test.rs`が`--engine`指定時に`IceConfig::redline_rpm`を同期していない。7000rpm超のcombustion測定が誤った(低い)RPMを計測 | **高**(修正済) | `synthesize()` | 低(1行、main.rs:446と同一パターン) |
| 2 | `redline_rpm`が表示用redlineとハードクランプを兼務し、8400–9400rpmのレブリミッタ域を再現不可 | 低 | `combustion/src/config.rs`, `synth.rs:787` | 中 |
| 3 | rpm/loadへのNaN混入に明示ガードが無い(単発は自己回復するが偶然の依存) | 低 | `synth.rs:786` | 低 |
| 4 | 残留DC(ピークの0.3–2.9%)。HPF後段の非対称処理が原因 | 低 | `combustion_dc_hp`以降 | 低〜中 |
| 5 | 高回転ほど10kHz固定シミュレーションレートがblowdownパルスをアンダーサンプルする理論的リスク(未確証) | 低(未確証) | 積分刻み全体 | 高 |

### 2.7.4 全体性能予算(実測)

環境: AMD Ryzen 5 5600、release(thin LTO, codegen-units=1)。

**重大な方法論上の発見(§2.0の訂正1の根拠)**: `psychoacoustics_test`の
`synthesize()`は`--source`に関係なく無条件にroad×4/wind×2の発生器を構築する。
既定の`--noise-mode lfn`ではLFNテーブル生成に**約270〜350msの一括コスト**が
かかり、計測区間に混入する。短い`--seconds`ほどper_sample_nsが水増しされる:

| 条件(engine comb i4) | synth_wall_ms | per_sample_ns |
|---|---|---|
| --seconds 1, lfn(既定) | ~310 | **~6470** |
| --seconds 1, white | ~41 | ~855 |
| --seconds 3, lfn | ~315 | 2128~2240 |
| --seconds 30, lfn | ~654 | ~454 |

→ 旧記載の「combustion約3096 ns/sample・792µs(予算15%)」は、ほぼ全量が
この起動時LFN生成コストの混入だったと考えられる(--seconds 3で当時の値を
再現できた)。以降は2点回帰法(--seconds 3と40を各3回、`wall = C + c×n`を
解いて一括コストCを分離)による実効RTコスト:

| コンポーネント | c (ns/sample) | 256block (µs) | 予算比 |
|---|---:|---:|---:|
| engine (additive参考) | 255.4 | 65.4 | 1.23% |
| **engine (combustion b18c5)** | 260.1 | 66.6 | **1.25%** |
| road (4輪) | 488.5 | 125.1 | 2.35% |
| wind (2ボイス) | 240.4 | 61.5 | 1.15% |
| **mix (標準構成一式)** | 1023.3 | 262.0 | **4.91%** |
| mixワースト(8000rpm/load1.0/40m/s) | 1205.4 | 308.6 | 5.79% |
| other-vehicles ×1 | 137.0 | 35.1 | 0.66% |
| other-vehicles ×8 (MAX) | 973.7 | 249.3 | **4.67%** |

整合性: engine+road+wind = 989.0 vs mix実測1023.3(差3.5%≈リミッタ+誤差)。
ハーネス非対象: cabinは標準構成でバイパスされるためコストゼロ。other-vehicles
はハーネスに無いためperfbenchで単独計測(上表)。gRPC/シーン正規化は別スレッドで
RT予算外。

**ボトルネック分析**: combustionパス内訳(sim step vs後段DSP)は、コストの
**約71〜75%は物理燃焼シミュレーション自体**(`EngineSim::step`)。後段DSP
(comb/waveshaper/body resonator/noise)は25〜29%。RPM依存性は小さい(±9%、
10kHz simレート固定のため理論どおり)。VTEC切替(5800rpm)をまたいでもコストの
不連続なし。全体で見た支配的コンポーネント: (1) road 4輪488.5ns、(2)
other-vehicles 8台973.7ns(engine combustionの約3.7倍 — 従来の性能監査から
抜け落ちていた最大の見落とし)、(3) engine combustionは最も軽い部類。

**ワーストケース見積り**: redline(8000rpm)+load1.0+40m/s+他車8台:
mix 308.6µs + OV 249.3µs = **557.9µs = 予算の10.46%、余裕89.5%**。→
**実際のRT予算リスクは現状ない。**「combustion単体15%」の懸念は測定
アーティファクト。

### 2.7.5 発見した性能問題

| # | 深刻度 | 内容 | 対処コスト |
|---|---|---|---|
| 1 | **高(測定インフラ)** | psychoacoustics_testの性能計測は--sourceを問わずroad/wind発生器を無条件構築し、LFN一括生成~300msを計測区間に混入。既定--seconds 3ではper-sample値を最大10倍以上水増し。**過去の「combustion=792µs/15%」はこのアーティファクト起因の可能性が高い** | 小(周知)〜中(構築とtick計測の分離) |
| 2 | 中 | 性能監査にother-vehiclesプールが一度も含まれていなかった(最大8台で予算4.67%の無視できない規模) | 小 |
| 3 | 低 | combustionパスの7割超がEngineSim::step。最適化するならまずここだが、現状予算に対し十分小さく緊急性なし | — |
| 4 | 情報 | audit docの「約3096 ns/sample」は--seconds/--noise-mode等の計測条件が未記載で再現性に難 | 小 |

### 推奨する次の作業(§2.7)

**A(優先・低コスト)**: `crest_sweep.rs`にredline_rpm同期の同種の穴が無いか
確認。修正済みの`psychoacoustics_test.rs`で7000rpm超を再測定し、既存docの
記述を洗い直す(§2.2の1-5含む)。

**B**: COMBUSTION_SIM_RATEを20kHz/40kHzに上げた場合とredline付近
(8000-8400rpm)でMOSQITO値がどれだけ変わるかA/B測定し、10kHzが音響的に
十分か判定。

**C(低優先)**: `tick()`冒頭にrpm/loadのNaN/Infガードを追加(保険)。

## §2.8 測定基盤・テスト・デフォルト化

対象: `--combustion --engine b18c5`(標準構成)。挙動を変える変更なし。
実施した変更はテスト追加のみ:
- `crates/powertrain/src/tests/combustion_path.rs`(新規)
- `crates/powertrain/src/tests/mod.rs`(1行追加: `mod combustion_path;`)
- `crates/app/src/bin/psychoacoustics_test.rs`への`--engine`フラグ追加
  (未コミット。§2.0訂正3、§2.7.1のredline_rpm同期バグ発見の契機)

### 2.8.1 測定インフラの妥当性

**`--engine`フラグの実装レビュー** — 未コミットの`psychoacoustics_test.rs`
diffのalias tableは`main.rs:716-720`および既にコミット済みの
`ice_test.rs:133-137`(`f42eb8d`)と完全一致(`b18c5|vtec|honda`→b18c5_vtec、
`m52|m52b28|bmw`→m52b28、それ以外→i4_2l_na())。ただし`psychoacoustics_test.rs`
は`main.rs:443-446`/`ice_test.rs:150-152`が行う`cylinders`/`redline_rpm`の
プリセット合わせ上書きを当初行っていなかった(→§2.7.1のバグとして発見・
修正)。b18c5は4気筒でi4_naのデフォルトと同じため`cylinders`側の実害は
小さいが、`--engine m52`(6気筒)使用時は要確認として記録する。

**マニフェストの`"engine"`フィールド — 実機で確認済み**
1. `cargo build --release -p app --bin psychoacoustics_test` → 成功
2. `--source engine --rpm 2500 --load 0.5 --combustion --engine b18c5
   --seconds 1 --wav-dir <tmp>`を実行し、`"engine": "b18c5"`を含むmanifest
   JSONを実際に出力させた
3. 既存のvenv(`tools/psychoacoustics/.venv`)のpythonで`mosqito_analyze.py`を
   実行 → **正常終了**、`R=0.5317 asper, S=0.579 acum, N=11.27 sone,
   dB(A)=58.4`を含むテーブル/CSVを出力、エラーなし

壊れない理由: `mosqito_analyze.py`の`load_manifest()`/`analyze_wav()`は全て
`manifest.get(key, default)`でアクセスしており、未知キーは無視される。`Row`
dataclassに`engine`列は無いためCSVには出ないが、クラッシュもしない。任意
改善案(未実施): `Row.engine`を追加すればCSV上でadditive/combustionを
区別できる。

**`crest_sweep`は標準構成を測れない(見積りのみ)** `crest_sweep.rs`には
`--combustion`/`--engine`フラグが存在しない。`Leg::config()`
(crest_sweep.rs:125-176)は常に`IceConfig::i4_na()`から始まり
`use_combustion_sim`/`combustion_config`に触れない。ただし`tick()`は
`combustion_sim.is_some()`なら内部で`tick_combustion_direct`に自動分岐する
(`synth.rs:799-801`)ので、`Leg::config()`に設定を足すだけで動く見込み。
**見積り: 1〜2時間。** 注意: `Leg::TonalOnly`/`Leg::HarmonicOnly`は調和
スタックのアブレーションだがcombustionパスには調和スタック自体が無いため、
名前と実体が食い違う。他の6レグはcombustionパスでも意味を保つ。

**その他の測定バイナリ対応状況**

| バイナリ | --combustion | --engine | 備考 |
|---|---|---|---|
| `ice_test.rs` | あり | あり(コミット済み`f42eb8d`) | main.rsと同一alias table |
| `psychoacoustics_test.rs` | あり | あり(未コミット) | 上記参照 |
| `crest_sweep.rs` | なし | なし | 上記参照 |
| `spatial_test.rs` | なし | なし | `IceConfig::i4_na()`ハードコード(spatial_test.rs:69)。spatializer検証用なので優先度低 |
| `audio_test.rs`/`road_test.rs`/`wind_test.rs` | 該当なし | 該当なし | powertrainを参照せず対象外 |

### 2.8.2 テストカバレッジ

**監査前の状態**: `tick_combustion_direct`を通るテストは監査前**0件**
(`crates/powertrain/src/tests/*`11ファイルのいずれも`use_combustion_sim`/
`combustion_config`を設定していない)。

**既存テストが検証するパスの一覧**
- `crates/powertrain/src/tests/*`(監査前61件、全てadditiveパスのみ):
  base.rs(発火数/無音/finite-bounded/load応答)、crest_factor.rs(CF-1)、
  dfco.rs、exhaust_body.rs、harmonic_phase.rs(T3-c、additive限定で正しい)、
  limiter.rs、modal.rs、noise_voices.rs、phase9.rs、primitives.rs、
  roughness_floor.rs(T3-b、additive限定で正しい)。
- `crates/combustion/src/*.rs`(31件): 物理シム自体の単体テスト。
  `EngineSim::step`を直接叩き圧力波形を検証するが`IceAdditiveSynth`を経由
  しない — 48kHz補間、エキゾーストコム、ボディレゾネータ、ノイズボイス合成、
  出力ゲインという「音になるまでの後段」は未検証だった。

**追加した特性テスト**
`crates/powertrain/src/tests/combustion_path.rs`(新規)。標準構成の
`IceConfig`(`use_combustion_sim: true` + `b18c5_vtec()`、`cylinders`/
`redline_rpm`もプリセットに合わせて上書き — main.rs/ice_test.rsと同じ組み
立て)を`rpm=2500, load=0.5`で駆動する2テスト:
1. `standard_config_produces_finite_nonzero_output` — 0.5秒ウォームアップ後
   2秒間、全サンプルfinite、非ゼロ存在、RMS ∈ [0.01, 3.0]、ピーク < 20.0
   (combustionパスにはサンプル単位リミッタが無いため上限は緩め)。
2. `standard_config_first_samples_match_recorded_snapshot` — 先頭16サンプル
   を絶対誤差1e-6で既知値と比較(全RNG固定シード・EngineSim決定的。先頭
   サンプル -0.080124885等)。

目的は標準構成のリグレッション検知(無音化・NaN/Inf化・意図しない出力変化)
であることをdoc commentに明記。

**`cargo test --workspace`結果(監査中)**: 全テスト通過。powertrain: 61 →
**63 passed**。他クレート変更なく全pass(combustion 31, cabin 18, road 13,
wind 10, spatializer 13+1 ignored, other-vehicles 9, audio-engine 5,
osi-client 18, scene 1)。`cargo fmt --all -- --check`差分なし。
`cargo clippy --workspace`の警告は全て既存(combustionのnew_without_default等、
audio-engineのclone_on_copy)で新規警告ゼロ。最終確認は本文書末尾参照。

### 2.8.3 デフォルト値と標準構成の乖離

**フラグ無し起動時の実効構成 vs 標準構成**

| フラグ | デフォルト(フラグ無し) | 標準構成での値 | 効果の差 |
|---|---|---|---|
| `--combustion` | `false`(`main.rs:185`) | `true` | **決定的差。** `false`は`IceAdditiveSynth::tick`(加算合成)、`true`は`tick_combustion_direct`(燃焼シミュレーション直結)という別のコードパス(`synth.rs:786` vs `:1582`) |
| `--engine` | `"i4"`(`main.rs:192`)だが`--combustion`がfalseのときは読まれない(`main.rs:714-721`) | `"b18c5"` → `EngineConfig::b18c5_vtec()` | デフォルトのままだと`--engine`を指定しても無意味 |
| キャビン適用 | 適用される(`cabin_enabled && !use_combustion_sim`、`main.rs:463-465`) | **常にバイパス。** `use_combustion_sim==true`の時点で`cabin`が`None`になり、`--no-cabin`の値に関係なく無効化される | 標準構成では`--no-cabin`フラグ自体が無意味になる(doc comment未記載) |
| `--cabin-wet` | `0.45`(T3 §6.3)が有効 | 無視される(cabinが`None`) | `main.rs:343-344`のdoc commentはこの制約を正しく明記している数少ない例 |
| `--harmonic-phase`(T3-c Schroeder位相) | `"off"`、有効化すると`tick()`の調和スタックに効く | **常に無効**(`tick_combustion_direct`は調和スタックを持たない) | `main.rs:313-321`のdoc commentに制約の記載なし |
| `--pulse-floor`/`--pulse-floor-max`/`--pulse-beta-rough-scale`(T3-b) | `false`/`0.15`/`0.6` | **常に無効**(`E(φ)`が存在しない) | doc commentに記載なし |
| `--pulse-burst-mix`/`--injector-click-mix`(T3-c §9.5補償) | プリセット値or指定値、`tick()`内で使用 | 両フィールドの参照は`tick()`内のみで`tick_combustion_direct`側に無い → **標準構成では無効** | 未記載。T3-cの「調和スタック平坦化の埋め合わせ」という設計意図が標準構成では成立しない |
| `--modal`(`use_modal_harmonic_bank`) | `false` | `tick_combustion_direct`にこのフィールドへの参照は無い → **標準構成では無効** | 未記載 |
| `--waveshaper-oversample-4x`(W2) | `false`(既定経路ではほぼ無音の差) | 有効化すると`pressure_ac * 15.0`の高ドライブ経路にこそ効く(roughness-sharpness.md:460-469: engine `--combustion`でR −2.2%〜−4.8%) | フラグの既定値自体は共通で`false`。標準構成でこそ有効化を検討すべきだが既定は変わらない |
| `--limiter-legacy`(W3) | `false` | 同じ(L/R合成後・経路非依存) | 差なし |
| road/wind系フラグ | 各デフォルト | 同一(別音源) | 差なし |
| CPUコスト(engine単体) | 約255ns/sample | 約260ns/sample(§2.0訂正後) | ほぼ同等(旧記載「約8.7倍」は測定アーティファクトによる誤り、§2.7.4) |

**要点**: フラグ無し起動は標準構成の劣化版ではなく、コードパスから測定
意味論まで一貫して別物。T3-b・T3-cが調整対象にした変調機構は標準構成には
存在しない。

**標準構成をデフォルトにすべきか — 提案。結論: 段階的に標準構成へ寄せる
方向を推奨。一括切り替えは避ける。**

賛成根拠: (1) 本監査の発端自体が「数か月分のチューニングが標準構成に効いて
いなかった」事故 — デフォルトを揃えれば構造的に再発を防げる。(2)
`psychoacoustics_test.rs`が長らく`i4_2l_na()`をハードコードしていた「隠れた
デフォルト」問題の再発防止。(3) `CLAUDE.md`は既に標準構成を明記済みで、
デフォルト値との乖離自体が矛盾。

反対根拠: (1) 既存のpowertrain回帰テスト(`pressure_release_pulse_starts_
at_zero_and_decays_by_end_of_cycle`等)は加算合成パス前提で書かれており、
デフォルトの意味を変えると暗黙に対象が変わる。(2) CPUコスト差(§2.0訂正後は
ほぼ同等と判明したため、この根拠は当初想定より弱い)。(3) 外部呼び出し元の
暗黙依存の可能性(未調査)。

移行手順(段階的):
- **フェーズ1(低リスク・即実施可)**: `psychoacoustics_test.rs`/
  `crest_sweep.rs`等の測定ハーネス側のデフォルトだけを標準構成に倒す。
  RT本体・`main.rs`には触れない。(本セッションで`--engine`フラグは追加
  済み・未コミット)
- **フェーズ2(中期)**: `main.rs`の`--combustion`デフォルトを`true`に反転し、
  現行加算合成パスは明示的なオプトアウトフラグ(`--legacy-additive`等、
  既存の`--limiter-legacy`命名慣習に倣う)として残す。§2.8.2のテスト
  カバレッジ結果(`tick_combustion_direct`の回帰テストが2件追加済み)を
  踏まえて着手してよい段階にある。
- **フェーズ3(任意)**: 標準構成下でno-opになるフラグ(`--no-cabin`,
  `--harmonic-phase`, `--pulse-floor*`, `--modal`等)に起動時警告ログを追加。

### 2.8.4 ドキュメントの正確性

**加算合成パス限定なのに標準構成にも当てはまるかのように読める箇所**

`noise-graininess-target-values.md`(全文で「combustion」への言及ゼロ件):
- §7.5(450–453行)「エンジン単体のRは1.0〜3.8 asper…文献値の10〜19倍」—
  測定対象は加算合成パス(当時の`psychoacoustics_test.rs`はハードコード)だが
  経路の限定がない。
- §7.8(586行)T3目標「engine単体のRを≤0.5 asperに」—「現状2.86 asper」は
  加算合成パスの値。この目標値がその後`engine-order-am-roughness-t3.md`
  全体の合否基準として使われ続けるが、標準構成での基準値は一度も測定されて
  いない。
- §7.4条件マトリクス(415–446行)— 表に対象コードパスの注記なし。

`engine-order-am-roughness-t3.md`(全1827行中、`--combustion`への言及は
303行目の1箇所のみ、しかも「試すべきでは」という問いかけで、その後回答
された形跡なし):
- §1出発点の測定値(17–35行)— rpm×R表に経路限定なし。
- §3.1(96–113行)「調和スタックは点火位相φで全体がゲートされる」— この
  機構(E(φ))は`tick_combustion_direct`に存在しない。「現行実装」がどちらの
  経路かの限定なし。
- §6対策候補全体(210–276行)— `pulse_floor_max`/`pulse_beta_rough_scale`/
  `cabin_wet`/半次数制御、いずれも`tick()`専用フィールド。標準構成に適用
  不可であることの明記なし。
- §8 T3-b実装と測定結果(365–525行)— 測定条件に`--combustion`の言及なし。
- §9 T3-c設計(528–706行)— 2026-08-06訂正ボックス(530–545行)は技術的前提の
  誤りを訂正しているが「標準構成には適用されない」という最上位の限定に
  触れていない。
- §10作業プロンプトT3-c(744–825行)、§11.1 CF-1プロンプト(833–898行)—
  そのまま新セッションに渡すと標準構成に無関係な前提だと気づかないまま
  着手しうる。

**`engine-order-am-roughness-t3.md` — 節ごとに必要な但し書き**

| 節 | 提案する但し書き |
|---|---|
| 文書冒頭 | 「★本文書の測定・実装は全て加算合成パス(`--combustion`なし)限定。標準構成にはここで述べる機構(調和スタック、E(φ)、Schroeder位相)が存在しない。詳細は`combustion-path-audit.md`参照」 |
| §1 | 表キャプションに「(加算合成パス、`IceConfig::i4_na()`)」 |
| §3 | 節冒頭に「本節の『現行実装』は`tick()`(加算合成パス)を指し、`tick_combustion_direct`(標準構成)には該当しない」 |
| §6(6.1–6.4) | 節冒頭に「本節の対策は全て加算合成パス限定。標準構成には効果なし」 |
| §6.3 | 「`--combustion`時はキャビンフィルタ自体が丸ごとバイパスされるため本項は無関係」を追記 |
| §8 | 測定条件一覧に「対象: 加算合成パス」を明記 |
| §9 | 訂正ボックス末尾に「本節の対策は標準構成には一切適用されない」を追加 |
| §10 | プロンプト冒頭に「★この作業は加算合成パス限定。標準構成には影響しない」 |
| §11.1、§12、§13 | 各節冒頭に「標準構成では未検証」の一行 |

**`CLAUDE.md`およびドキュメント間の矛盾**
1. `CLAUDE.md`は`combustion-path-audit.md`を参照して標準構成を定義している
   が、逆方向(`engine-order-am-roughness-t3.md`等の個別investigationから
   `combustion-path-audit.md`への参照リンク)が存在しない。読者が個別
   ドキュメントから読み始めると標準構成に無関係という情報に到達できない。
2. `main.rs`内のdoc comment間の非対称: `--cabin-wet`(`:343-344`)は
   「combustionがcabinをバイパスする際は無効」と明記しているが、同様に
   重要な`--harmonic-phase`(`:313-321`)と`--pulse-floor`(`:276-293`)には
   同種の注記がない。読者は「注記なし=両経路に効く」と誤読しうる。
3. 本文書冒頭(§1相当)の記述誤り3点は§2.0で訂正済み。

**まとめ**: フラグ無し起動と標準構成はコードパスから測定意味論まで別物で
あり、`--harmonic-phase`, `--pulse-floor*`, `--modal`, `--pulse-burst-mix`
等10個以上のフラグが標準構成ではno-opになる。デフォルトの標準構成化は推奨
するが一括切替は避け、測定ハーネス(フェーズ1)→`main.rs`本体(フェーズ2)の
順で段階的に進めるべき。`noise-graininess-target-values.md`§7以降と
`engine-order-am-roughness-t3.md`全体(`--combustion`への言及は実質1箇所
のみ)は加算合成パス限定の測定・設計だが、その旨の明示が文書内にほぼなく、
標準構成にも無限定に適用可能であるかのように読める。

## §2.9 「想定どおりで問題ない」と確認できた項目

次の監査者が同じ場所を掘り直さないための一覧。各所見の出典節を付す。

**信号チェーン・実装(§2.5〜§2.8)**
1. 線形補間(10kHz→48kHz)に階段状アーティファクトや明確な折り返しイメージ
   なし(§2.7.2-1)
2. `pressure_ac*15.0`ゲイン段はtanh系waveshaperで綺麗に圧縮、NaN/Inf/
   ハードクリップなし(§2.7.2-2)
3. DC除去用10Hz HPFは機能している(残留DCは後段由来で小さい)(§2.7.2-3)
4. `tick_combustion_direct`の呼出経路はRTセーフ(alloc/lock/syscallなし)
   (§2.7.2-5)
5. 極端RPM(0〜50000)・範囲外load(-1.0, 2.0)でクラッシュやNaN/Inf/
   非正規化数なし(§2.7.2-4)
6. 単発NaN混入からの自己回復を確認(ただし意図した防御ではなく脆い点は
   §2.7.3 #3として記録)(§2.7.2-4)
7. VTEC切替は音に明確に現れ、連続RPM変化下でクリックを生まない(§2.7.2-6)
8. firing_offsetsは発火周波数・振幅に理論通り明確に効いている(§2.7.2-6)
9. 標準構成ではリミッターの二重掛けは発生しない(synth内蔵は呼ばれず、
   マスター1箇所のみ)。二重掛けは加算合成パス側の既知の別問題で標準構成
   には無関係(§2.5.5)
10. `mosqito_analyze.py`は未知のmanifestキー(`engine`)があってもクラッシュ
    しない(`manifest.get(key, default)`方式)(§2.8.1)
11. W6a(トレッドボイス多重化)はflagとして正しく効くがRへの影響は僅少
    — これは設計上想定通り(§2.6.1)
12. RT予算に実質的なリスクはない。ワーストケース(redline+load1.0+40m/s+
    他車8台)でも予算の10.46%、余裕89.5%(§2.7.4)

**音響物理(§2.2〜§2.3)**
13. Windの Curle U^3振幅則は実測1.7dB以内で理論と一致(§2.2)
14. Windのスペクトル重心の速度依存(Strouhal的高域シフト)は定性一致(§2.2)
15. 4輪ロードノイズの個別配置・個別距離は正しく機能(§2.2)
16. タイヤ空洞・ホイールハウス共鳴の**パラメータ値自体**は文献準拠(ただし
    レベルバランスでマスクされ聴感上検出不能な点は§2.2の1-4として別途記録)
17. エンジンloadスイープの単調性は妥当(-26.7→-21.4dB単調)(§2.2)
18. **キャビン設計思想そのもの**(design.md §4.5、4-line Hadamard FDN
    RT60~150ms)は正しい方向。問題は「その設計が標準構成では呼ばれてすら
    いない」という接続の欠落であり、設計自体の妥当性ではない(§2.2の1-1)
19. キャリブレーション定数の不確実性が文書内で自己申告されている(good
    practice)(§2.2の1-6)
20. road/windデコリレータの存在自体は妥当な設計判断(残る課題は周波数
    非依存な点。§2.2の1-9)
21. 他車Doppler(遅延線、ユニットテスト付き)は実装済みで良好(§2.4)
22. egoのrpm/throttle/speedのスムージング(1-pole IIR)は良好(§2.4)

## §2.10 推奨する次の作業項目(優先度順)

優先度は「合成音感・現実整合性への効果」と「コスト」の両面から判断した。
1〜3は低コスト・高インパクトで即着手を推奨する。

### 優先1: combustion roarノイズボイスの接続(合成音感対策1)

```
crates/powertrain/src/synth.rs の tick_combustion_direct
(synth.rs:1582-1741)に、new() では構築済みだが呼ばれていない
combustion_bp / combustion_env(combustion roarノイズボイス、既定mix=0.18)
を接続してください。あわせて intake_mix / mech_mix が direct 側でハード
コード(0.08 / 0.05)になっている箇所(synth.rs:1713,1717)を、tick() と
同様に IceConfig の値(既定 0.22 / 0.15)を参照するように変更してください。

背景: 監査(findings-j / combustion-path-audit.md §2.3)により、標準構成の
「合成音感」の最大要因はHNR(次数ライン対谷間比)が32〜54dBと桁違いに高い
こと(加算合成パスは4〜10dB)だと判明しています。原因はこの広帯域ノイズ
ボイスの欠落と intake/mech レベルの過小です。配線のみで新規DSP不要のため
コストは低く、効果は大きい見込みです。

作業後、psychoacoustics_test --source engine --combustion --engine b18c5
で HNR・flatness を before/after 比較し、実測で効果を確認してください。
target/release/psychoacoustics_test.exe --wav-dir でWAVを書き出し、
realism_metrics.py 相当の指標(crest/flatness/c2c相関/HNR)で評価すること。
```

### 優先2: リミッタ/ゲインステージングの是正

```
crates/app/src/main.rs のマスターリミッター(main.rs:570-571,620、
StereoPeakLimiter threshold=0.95)が、road音源の速度依存音圧則
(speed_exponent=1.4、2倍速で理論+8.4dB)をほぼ無効化していることが実測で
判明しています(combustion-path-audit.md §2.2 の1-2)。speed 10→40m/sで
理論なら大きく音量が伸びるはずが、実測は+2.3dB程度で頭打ちです。

対策候補(いずれか、または組合せ)を検討してください:
(a) 合成側のゲインを下げてヘッドルームを確保する
(b) road のトレッドトランジェントに個別のソフトクリップ/コンプレッサを
    入れてからマスターに渡す
(c) マスターリミッタのアタック/リリース/thresholdを再設計する

speed 10/20/30/40 m/sでの --calibrate 実測(dBFS(A))をbefore/afterで
比較し、理論値(8.43dB/2倍速)にどれだけ近づいたかを報告してください。
```

### 優先3: タイヤ空洞共鳴の再バランス

`crates/road`の`tire_cavity_mix`(220Hz/Q6/mix0.35)を、ブラウンバックボーン
とW6(c)サブベースシェルフに埋没しないよう再チューニングする。Welch PSDで
220Hz近傍にピークが検出できるようになるまでパラメータ調整。コスト低
(§2.2の1-4)。

### 優先4: キャビン経路の再設計(合成音感対策1と併用が前提)

`--combustion`時にバイパスされているキャビンフィルタ(§2.2の1-1、§2.5.2)を
どう扱うか設計する。ただし**キャビンだけを掛けても合成音感は改善しない
という反証(§2.3)があるため、優先1の対策と併用することが前提**。加えて
road/windがそもそもキャビンを一度も通っていない非対称も合わせて解消する
設計にすること。コスト中〜大。

### 優先5: サイクル間ジッター導入(合成音感対策2)

`combustion` crate または `powertrain` 側でper-cylinderのタイミング/振幅
ジッターを`tick_combustion_direct`に配線する。目的は決定論的燃焼による
サイクル間相関(r=0.94〜0.999)を加算合成パス相当(0.81〜0.93)へ近づける
こと。優先1(ノイズボイス接続)と併用評価すること(§2.3)。コスト中。

### 優先6: エンジン低域デコリレート/構造伝搬ミックスの復活

エンジンIC=1.0(常時完全定位)を解消する。低域(~500Hz以下)のデコリレート、
または構造伝搬dry ミックスの復活を検討。1-1(キャビン)と一体で設計すると
効率的(§2.2の1-3)。コスト低〜中。

### 優先7: R1配線漏れの解消(構造監査より)

```
以下4項目はいずれも既存のOSIデータを使うだけで新規DSPが不要な「配線漏れ」
です。docs/investigations/combustion-path-audit.md §2.4 のR1として提案
されています。挙動を大きく変えない範囲で着手してください:

1. HostVehicleData の acceleration を AudioBridge (main.rs) に配線する
2. Motor.torque を scene::Kinematics に追加取得し、throttle の代わりに
   (または併用して)エンジン負荷指標として使えるようにする
3. gear / brake を音響パラメータとして配線する(簡易シフトショック音・
   エンブレ音の土台になれば十分、フル実装は別タスク)
4. ego の vehicle_classification を scene に保持し、他車と同様に
   OSI駆動でプリセット選択できるようにする(現状はCLI固定)

各項目についてOSIのどのフィールドをどこで読み、どこに渡すかをコードで
示し、既存のMOSQITO測定資産(psychoacoustics_test等)を壊していないことを
cargo test --workspace で確認してください。
```

### 優先8: crest_sweepの標準構成対応

`crest_sweep.rs`の`Leg::config()`(crest_sweep.rs:125-176)に`--combustion`/
`--engine`フラグを追加する。見積り1〜2時間(§2.8.1)。`Leg::TonalOnly`/
`Leg::HarmonicOnly`は名前と実体が食い違う点に注意。

### 優先9: 標準構成でのキャリブレーション再導出

`FULL_SCALE_DB_SPL`を標準構成(`--combustion --engine b18c5`)の
`--calibrate`で再導出する。経路差による2.5dBの系統誤差を解消(§2.2の1-6)。
コスト低。

### 優先10: rpm非単調性の原因究明

§2.7.1のredline_rpm同期修正後の値でVTEC切替付近(3000〜7000rpm、load0.3)を
再測定し、§2.2の1-5の非単調挙動(音量ディップ・スパイク)が燃焼シム内部の
どの機構に起因するか特定する。`crates/combustion`の物理シムとの統合調査。

### 中期(R2以降・トレイト抽象化)

`SoundSource`/`PowertrainModel`トレイト導入、`dsp-core`抽出(9箇所重複)、
EVモーター音源、VBAP対応は、新規音源をこれ以上`main.rs`に直書きする前に
着手すべき構造的投資(§2.4のR2〜R4)。ただし即効性のある音響改善(優先1〜6)
より後回しでよい。

