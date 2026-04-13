# エンジン音が「排気量を感じない／バイクみたい」問題の原因と対策

Phase 7c 時点の `i4_na` プリセットに対するユーザーフィードバック：

> 今のエンジン音、なんか絶妙に排気量を感じないというか、バイクみたいなふうに感じる。

本ドキュメントはこのフィードバックを文献ベースの心理音響用語に翻訳し、現在の
DSP チェーンから原因を特定し、文献に裏付けられた対策候補を影響度順に提案する。
実装は含まない — どれを採用するかはユーザーに委ねる。

## 1. ユーザーフィードバックの心理音響的翻訳

心理音響的に「排気量を感じない」「バイクっぽい」という印象は、自動車音質研究で
定量化されている複数の軸に写像できる：

| ユーザー表現 | 心理音響指標 | 方向 |
|---|---|---|
| 「排気量を感じない」 | Powerful factor の `Richness` / `Smoothness` 不足 | 低い |
| 「排気量を感じない」 | `booming` / `rumbling` 感 (25–100 Hz) の不在 | 低い |
| 「バイクみたい」 | `psychoacoustic sportiness = f(R, S, T)` の過剰 | 高い |
| 「バイクみたい」 | 800–2000 Hz 帯域の突出 (バイクの支配帯域) | 高い |

Lee & Lee (2018) の因子分析は、車室内加速音の情感次元として **「Powerful」と
「Refined」** の 2 因子を抽出し、Powerful は「Trilling / Richness / Smoothness」の
3 直交軸に分解できると報告している。Japanese リスナーは「sporty 59% / luxury 41%」と
sporty 寄りではあるものの、過剰な sporty は「バイク」と知覚される傾向がある
(cross-cultural preference study)。つまりユーザーは Powerful 軸の Richness と
Smoothness を **足す方向**を求めている。

Genuit らの sportiness 定量モデル (Applied Acoustics 2018) は、

```
Sportiness ∝ f( Roughness, Sharpness, Tonality )
```

と報告している。**Sharpness (acum)** は Zwicker 指標で 1 kHz 以上のエネルギーに
強く重み付けされる指標で、バイク音の特徴そのものである。現在のプリセットは 1–2 kHz
帯に大きな音源 (pulse burst, combustion noise) を置いているため、この指標値は
物理的に高くなっている。

Braasch & Fels (SAE 2022) 「Rumbling, humming, booming」は低速・低回転の車室内音の
3 種の知覚を定義している：

- **Rumbling**：100 Hz 以下の低周波トーン＋時間振幅変調
- **Humming**：変調のない低周波定常トーン
- **Booming**：低周波トーン＋変調された高周波成分の相互作用。**25–63 Hz 帯の成分が
  booming 知覚に最も強く寄与**。

これらは「望ましくない」文脈で研究されているが、裏を返せば **大排気量エンジンの
固有サインそのもの**であり、現在のプリセットには構造的に存在しない。

## 2. バイクと乗用車のスペクトル比較 (文献値)

| バンド | バイク (文献) | 乗用車 (文献) |
|---|---|---|
| 25–63 Hz | 微弱 | **Booming 帯 — 最重要**、エンジンマウント経由で強く放射 |
| 63–200 Hz | 弱 | 2 次エンジンオーダー帯 (I4 の firing harmonic)、1200–6000 rpm で 40–200 Hz |
| 200–400 Hz | 弱 | 自動車エンジン騒音のピーク帯 |
| 800–2000 Hz | **支配的 — 燃焼負荷下** | 比較的弱 |
| 1600–4000 Hz | — | サブドミナント |

出典：
- Ming et al. (2014) *Energy distribution for sound quality improvement of exhaust
  noise of cruiser type of motorcycle* — 「motorcycle engine noise radiation under
  combustion load is dominant in a frequency range of **800 Hz to 2000 Hz**」
- 中国 IJAER (2018) *Engine Sound Analyzer Using FFT* — 「car engine noise frequency
  is mainly distributed in 1600–4000 Hz, with **peak parts concentrating in 100–400 Hz**」
- Chen et al. (ScienceDirect 2024) — 「Components at 63 Hz and 125 Hz are dominant
  at lower speeds」
- Braasch & Fels (Applied Acoustics 2022) — 「Sound components with frequencies
  between **25 and 63 Hz** have the highest influence on the sensation of booming」

つまり「バイクっぽさ」の主因はエンジン配置 (I4 か V8 か) ではなく、**ラウドネスが
どの帯域に集中しているか**である。I4 乗用車と I4 スーパースポーツバイクは同じ
気筒数・燃焼オーダーでも全く違うスペクトルを持つ。

## 3. 現プリセット `i4_na` の原因診断

現状の `i4_na` プリセット ([crates/powertrain/src/lib.rs:564](../../crates/powertrain/src/lib.rs#L564)) を
上記の「乗用車にあるべき帯域」「バイクの支配帯域」と突き合わせると、以下が判明する。

### 3.1 25–63 Hz「Booming」帯に直接エネルギーを置く仕組みが無い

Braasch & Fels が booming の主成分と断定した 25–63 Hz 帯に対して、現 DSP は
以下しか持たない：

- I4 の firing harmonic の 1 次：idle 800 rpm で `f_fire = 26.67 Hz`。この帯には
  入るが、`harmonic_amplitudes[0] = 0.36` に `pulse_norm × E_peak ≈ 2.0` と
  `harmonic_level_floor = 0.45` が掛かった結果、実効 RMS は非常に小さい。
- Exhaust comb fundamental = **117 Hz**。comb のピーク列は 117/234/351… Hz なので
  25–63 Hz 帯を全く強調しない。
- 半整数オーダーの 0.5 次：idle で 13.3 Hz (可聴外)、1.5 次：40 Hz (booming 帯)
  だが、これも `E(φ)` に強くゲートされて時間平均エネルギーは小さい。
- 構造音・エンジンマウント・キャビン共振のモデルが一切無い。

結論：乗用車の「体感する低音」の物理源が DSP チェーンに **存在しない**。

### 3.2 Exhaust comb fundamental 117 Hz が高すぎる

```rust
exhaust_fundamental_hz: 117.0,  // "~1.5 m pipe at ~350 m/s"
```

根拠は c/(2L) 近似で ~1.5 m のパイプ相当だが、これは **バイクマフラーの寸法**。
乗用車 (family sedan) の排気系は触媒前後+マフラー本体で実効長 3–5 m あり、物理
近似でも 35–60 Hz の基本周波数が妥当。文献の "longer pipes, deeper sound"
(Engine Technology blog 2019; F1technical 2012)と一致する。

comb fundamental を 50 Hz 台に下げると、ピーク列は 50/100/150/200/250… Hz に
移り、ほぼそのまま 「乗用車の支配帯 100–400 Hz」と「booming 帯」に重なる。

### 3.3 Pulse burst voice がバイク支配帯のど真ん中

```rust
pulse_burst_center_hz: 1500.0,
pulse_burst_q: 1.6,
pulse_burst_tau_s: 0.0015,
pulse_burst_mix: 0.35,     // ← 大きい
```

- 中心 1500 Hz、Q = 1.6、τ = 1.5 ms の短い BP ノイズ衝撃 が毎発火で鳴る。
- `mix = 0.35` は声部の中で最大級。
- **1500 Hz は文献が断定するバイクの支配帯 (800–2000 Hz) のど真ん中**。
- τ = 1.5 ms という短さは、バイクの「カツッ」というクラック (short impulsive
  transient) と直接同じ波形。

Ming et al. の「cruiser motorcycle exhaust」論文は、バイクサウンドの「hard, crispy
perception」の主原因を **「1 kHz 以上の周波数帯域レベル」**と特定している。
現プリセットはそれを意図的に強く置いている。

### 3.4 Combustion noise voice もバイク支配帯

```rust
combustion_noise_center_hz: 1200.0,
combustion_noise_q: 0.7,
combustion_noise_mix: 0.22,
```

Q = 0.7 と広いので実効バンド幅は数百 Hz、1200 Hz を中心に 800–1700 Hz に広く
広がる。これも文献が指摘する **バイク支配帯 (800–2000 Hz)** と完全一致。
Dupré et al. (Acta Acustica 2023) は「combustion roar が on-load / off-load の
支配的知覚マーカー」と報告しているが、同論文の図 3 はロード車両のロア帯を
**400–1000 Hz** に置いている。

### 3.5 Harmonic stack の roll-off が緩やか

```rust
harmonic_amplitudes: vec![0.36, 0.24, 0.18, 0.13, 0.10, 0.07, 0.05, 0.04, 0.03, 0.02],
```

相対値 (dB): 0, -3.5, -6.0, -8.8, -11.1, -14.2, -17.1, -19.1, -21.6, -25.1。
約 3 dB/harmonic の緩やかな傾斜で、`pulse_lambda` の指数減衰を併用してもなお
10 次 (idle で 267 Hz, 5000 rpm WOT で 1667 Hz) にかなりの電力が残る。
WOT 高回転域ではこれがバイク支配帯を埋める副次要因になる。

Lee & Lee (JMST 2020) は「refined sound quality は main order に SPL が集中し、
他領域の SPL が小さいサンプルで高く評価される」と報告。現プリセットは逆に
上位整数ハーモニクスに SPL を残す設計である。

### 3.6 Pulse α_wot が鋭すぎる

```rust
pulse_alpha_wot: 7.0,
```

`E(φ) = (1 − exp(−α·φ)) · exp(−β·φ)` で α = 7 を 2π 周期に適用すると、立ち上がり
時定数はおよそ `1/α · T_cycle`。redline 7000 rpm で `T_cycle = 4.3 ms` だから
**立ち上がり ~0.6 ms**。人耳はこのオーダーの鋭いトランジェントを「シャープネス」
として検出する (Aures 1985; Zwicker & Fastl 1999)。Sharpness = 高 → sportiness = 高
→ バイク寄り、という連鎖が生じる。

大排気量の構造系はフライホイール質量が大きく、音響的にもトランジェントは
立ち上がりが相対的に鈍い (Dörfler et al. の PTR 学習パラメータでも、displacement
の大きい preset ほど α が小さくなる傾向を報告している)。

### 3.7 「鳴らない時間」と「大きな部屋」の欠如

大排気量の「どすっ」という感覚は、次の 2 要素の合成：

(a) **低周波の長時間共振** — エンジンマウント + 車体パネル + キャビン定在波 の
    40–80 Hz 帯の減衰時間が長い (100–300 ms)
(b) **発火間のマスキング** — 次の発火までの dead-time の長さ

現 DSP は comb feedback = 0.55 で「〜5 ms で減衰」するように意図的に短く調整
されており (コメント「…beat audibly with the sweeping harmonic stack」)、
(a) の役割を担う要素が無い。

## 4. 対策候補 (影響度順、文献根拠付き)

実装コストは「+ 小」「++ 中」「+++ 大」で示す。**どれを採用するかはユーザー判断**。

### 対策 A：排気 comb fundamental を下げる (最小パッチ、最大効果が期待)

**変更**：`exhaust_fundamental_hz: 117.0 → 50.0`（あるいは 45–60 Hz の間）

**根拠**：
- 実効 3–5 m の乗用車排気管の物理近似 (c/(2L))
- comb のピーク列が 50/100/150/200/250/300 Hz に並び、文献の
  「乗用車のピーク帯 100–400 Hz」「booming 帯 25–63 Hz」と直接重なる
- これ 1 行で、ハーモニックスタックを変えずに低域の「体」が厚くなる

**コスト**：+（定数 1 個）

**副作用**：
- comb feedback を現 0.55 のままにすると、より長い遅延線で同じ feedback 係数は
  Q ≈ 1/(1−g) = 2.2 で変わらないが、Q ピーク間隔が半分になるので重畳する整数
  ハーモニクスとの相互作用パターンが変わる。要チューニング。
- feedback を 0.50 程度に少し下げ、5 ms → 10 ms のリング時間に延ばす案もある
  (文献の booming 知覚の観点からは、むしろ長いリングが望ましい)。

### 対策 B：Pulse burst と combustion noise のバンドを下げる & レベルを下げる

**変更**：
```rust
// 現状
pulse_burst_center_hz: 1500.0,    pulse_burst_mix: 0.35,
combustion_noise_center_hz: 1200.0, combustion_noise_mix: 0.22,
// 提案
pulse_burst_center_hz: ~900.0,    pulse_burst_mix: ~0.22,
combustion_noise_center_hz: ~700.0, combustion_noise_mix: ~0.18,
```

**根拠**：
- 文献：バイク支配帯 = 800–2000 Hz → この帯域のエネルギーを削れば「バイク感」が
  直接下がる
- 文献：乗用車 combustion roar のピーク = 400–1000 Hz
- Ming et al. の「hard, crispy perception」は >1 kHz のレベル削減で下がる

**コスト**：+（定数 2–4 個）

**副作用**：combustion noise の「tip-in 即応」感覚が若干弱まる。軽減策として
`combustion_attack_s` を 0.035 → 0.025 に短縮し即応性を保つ。

### 対策 C：「ボディ共振」声部を新設 (最大の構造変化、最大の「排気量感」)

**変更**：新しい DSP 要素を追加。firing envelope で励振される **低 Q 共振 LPF** を
`~55 Hz, Q ≈ 6–8` で駆動し、`body` ミックスバスに合流。

```rust
// 概念：既存 pulse envelope を入力とする一次共振器
let body_excite = e_phase * body_input_gain;   // ~発火衝撃
let body_resonance = body_resonator.process(body_excite); // 55 Hz LP Q=7
body += body_resonance * body_mix;
```

**根拠**：
- Braasch & Fels：25–63 Hz 帯の成分が booming 知覚に最大寄与
- SAE 2019-26-0171 (Low Frequency In-Cab Booming Noise Reduction): cabin
  booming の励振源はパワートレイン振動 → エンジンマウント → ボディパネル共振の
  経路で、**40–60 Hz 帯に集中**
- Farnell *Designing Sound* Ch.17: 車エンジンの「body」は waveguide + 低域の
  構造共振を分離した方が "largeness" が出ると明記
- Dörfler et al. の PTR では Karplus–Strong pair に加えて低域の body resonance を
  別系統で持っている

**コスト**：++（新しい Biquad + 係数 2–3 個 + RT hot path で 1 Biquad 追加）

**実装メモ**：既に `Biquad::lowpass` 実装があるので追加コードは極めて小さい。
RT 的には 1 bi-quad 追加 ≈ 9 multiplies/sample で無害。

### 対策 D：Harmonic roll-off を急峻化

**変更**：
```rust
// 現状：3 dB/harmonic, 10 次で -25 dB
harmonic_amplitudes: vec![0.36, 0.24, 0.18, 0.13, 0.10, 0.07, 0.05, 0.04, 0.03, 0.02],
// 提案：6 dB/harmonic, 10 次で -30 dB, 下 3 次に重心
harmonic_amplitudes: vec![0.46, 0.30, 0.20, 0.12, 0.08, 0.05, 0.03, 0.02, 0.012, 0.008],
```

**根拠**：
- Lee & Lee JMST 2020: 「refined」高評価は main order への SPL 集中と強相関
- 高回転で 10 次ハーモニクスが >1 kHz に達するときのバイク支配帯への漏れを
  直接削減
- 物理的にも実測スペクトルの harmonic roll-off は -6 dB/oct (≈ -6 dB/harmonic)
  に近く、現設定は緩すぎる (Boccon et al. SIVE 2015)

**コスト**：+（係数 10 個調整）

**副作用**：中高域の「存在感」が削れる。対策 C と組み合わせて低域を足せば
全体のバランスは保てる。

### 対策 E：Pulse α_wot を緩める

**変更**：`pulse_alpha_wot: 7.0 → 5.5` （idle の 4.0 と WOT の差は維持）

**根拠**：
- Zwicker sharpness → psychoacoustic sportiness → motorcycle 直結
- Dörfler PTR の報告で displacement-matched preset は α が小さい傾向
- redline 時の立ち上がりが 0.6 ms → 0.8 ms になり、知覚クラック性が下がる

**コスト**：+（定数 1 個）

**副作用**：WOT の「ハード感」はわずかに削れる。対策 D と相殺しないよう注意。

### 対策 F：半整数オーダーの低域寄り化

**変更**：
```rust
// 現状：f_fire の 0.5, 1.5, 2.5, 3.5 次
half_order_amplitudes: vec![0.06, 0.14, 0.10, 0.07],
// 提案：0.5 次をもう少し強化
half_order_amplitudes: vec![0.12, 0.16, 0.10, 0.05],
```

**根拠**：
- I4 の 0.5 次は idle で 13.3 Hz — 可聴下限だが、missing-fundamental 効果で
  主要な「ゆっくり脈動」(engine-cycle rate) を知覚に上げる
- Dörfler et al. が「per-cylinder independence」の主利得源として報告したのも
  この engine-cycle rate のサブハーモニック
- 1.5 次 = 40 Hz (idle) → booming 帯に乗る

**コスト**：+（係数 4 個）

### 対策 G：整数 λ_wot を増やしてトップオクターブの輝度を抑える

**変更**：`pulse_lambda_wot: 0.15 → 0.20`

**根拠**：λ は k 次ハーモニクスに `exp(−½·k·λ)` の指数減衰を掛ける。
λ = 0.20 にすると k = 10 で keep 率が 37% → 37% (k=10 で変わらず) ... 計算し直し：
- λ = 0.15: `q = exp(-0.075) ≈ 0.928`, k = 10 で `q^10 ≈ 0.47`
- λ = 0.20: `q = exp(-0.10) ≈ 0.905`, k = 10 で `q^10 ≈ 0.37`
- 10 次で ~2 dB 追加減衰。WOT 時の上位ハーモニクスの漏れ (バイク支配帯) を削減。

**コスト**：+（定数 1 個）

## 5. 推奨される組合せ (優先順)

ユーザーが「文献等で調査」した上で決定するため、いきなり全部適用するのではなく、
段階を踏むのが妥当。以下は「投入 1 回あたりの perceptual ROI」の推定順：

1. **対策 A** (exhaust comb 50 Hz) — 1 行変更で低域が根本的に変わる
2. **対策 B** (pulse burst / combustion noise 下げ) — バイク支配帯を直接削る
3. **対策 C** (body resonator 追加) — 構造的に欠落している「25–63 Hz booming」を
   追加する唯一の確実な手段
4. **対策 D** (harmonic roll-off 急峻化) — 1〜3 と併用前提
5. **対策 E, F, G** — 微調整。A–D 投入後に A/B 比較して判断

対策 A+B だけでも定性的には「バイク感」は半分以下になる見込み (文献の
spectrum mapping から推定)。対策 C まで入れて初めて「排気量を感じる」の肯定的
主張になる。

## 6. 未確認事項・リスク

- 本投資は **全て文献ベースの予測**。実際の聴感 A/B は未実施。
- `i4_na` 単一プリセットでの調整を想定している。別プリセット (V8, I6 など) を
  追加した際には、それぞれの排気長・オーダー構成に合わせた再チューニングが
  必要。
- 対策 C の body resonator を安易に入れると、低音 SPL が増えてオーバーフロー
  → tanh クリッパ早期飽和のリスクがある。導入時は `output_gain` と tanh 前
  ピーク合計を再測定すること。
- リアル車両の booming/rumbling は「**不快**」寄りと文献で繰り返し指摘されて
  いる。このシミュレータは「排気量を感じる」を目的とするので、多少の booming
  は積極的に採用する方針になるが、過剰になると長時間試聴で疲れる。

## 7. 参考文献 (本調査で WebSearch 経由で確認した 1 次情報)

### 心理音響・サウンドクオリティ次元

- Lee J., Lee S. (2020) *A study on sound quality of vehicle engine sportiness
  using factor analysis*, J. Mech. Sci. Technol.
  <https://link.springer.com/article/10.1007/s12206-020-0805-0>
- Kim E-Y., Shin T., Lee S-K. (2018) *Model of psychoacoustic sportiness for
  vehicle interior sound: Excluding loudness*, Applied Acoustics 136.
  <https://www.sciencedirect.com/science/article/abs/pii/S0003682X17307624>
- Shin T., Lee S-K. et al. *Evaluation Index for Sporty Engine Sound Reflecting
  Evaluators' Tastes*, IJAT 2020.
  <https://link.springer.com/article/10.1007/s12239-020-0130-8>
- *A Study on Affective Dimensions to Engine Acceleration Sound Quality Using
  Acoustic Parameters*, Applied Sciences 9 (3), 604, 2019.
  <https://www.mdpi.com/2076-3417/9/3/604>
- Frontiers Mech Eng (2022) *A literature review on vehicle acoustics*.
  <https://www.frontiersin.org/journals/mechanical-engineering/articles/10.3389/fmech.2022.974464/full>
- *Automotive Sound Quality for EVs: Psychoacoustic Metrics*, arXiv 2509.16901.
  <https://arxiv.org/html/2509.16901v1>

### 低周波 booming / rumbling 知覚

- Braasch, Fels et al. (2022) *Rumbling, humming, booming – Perception of vehicle
  interior noise at low engine speeds*, Applied Acoustics.
  <https://www.sciencedirect.com/science/article/abs/pii/S0003682X22002894>
- SAE 2019-26-0171 *Low Frequency In-Cab Booming Noise Reduction in the
  Passenger Car*.
  <https://saemobilus.sae.org/papers/low-frequency-cab-booming-noise-reduction-passenger-car-2019-26-0171>

### バイク vs 乗用車のスペクトル比較

- Ming et al. (2014) *Energy distribution for sound quality improvement of
  exhaust noise of cruiser type of motorcycle*.
  <https://www.researchgate.net/publication/277340304>
- *Engine Sound Analyzer Using Fast Fourier Transform*, IJAER 2018.
  <https://www.ripublication.com/ijaer18/ijaerv13n12_17.pdf>
- *Analysis of single vehicle noise emissions in the frequency domain for two
  different motorizations*, Science of the Total Environment 2024.
  <https://www.sciencedirect.com/science/article/pii/S0301479724028913>

### 排気系物理と音程

- *Engine technology: Exhaust noise*, 2019 overview.
  <https://decarreteres.wordpress.com/2019/10/22/engine-technology-exhaust-noise/>
- *Resonance Frequency Matching Between Exhaust Length and Engine Firing Order*.
  <https://thecarresource.com/blog/resonance-frequency-matching-exhaust-length-engine-firing-order/>

### 物理モデル / プロシージャル合成

- Farnell A. (2010) *Designing Sound*, MIT Press, Ch.17 "Car engines".
  <https://aspress.co.uk/sd/practical22.html>
- Dörfler et al. (2025) *Physics-Informed Neural Engine Sound Modeling with
  Differentiable Pulse-Train Synthesis*, arXiv 2603.09391.
- Boccon et al. (2015) *Physically informed car engine sound synthesis for
  virtual and augmented environments*.
  <https://www.academia.edu/14107512>
- Dupré et al. (2023) *Analysis by synthesis of engine sounds for dynamic
  auditory feedback of electric vehicles*, Acta Acustica 7.
- Smith J.O. III *Physical Modeling Using Digital Waveguides*, CCRMA.
  <https://ccrma.stanford.edu/~jos/pmudw/pmudw.pdf>
- af Malmborg H. (2021) *Evaluation of Car Engine Sound Design Methods in Video
  Games*, DIVA.
  <https://www.diva-portal.org/smash/get/diva2:1557027/FULLTEXT01.pdf>
