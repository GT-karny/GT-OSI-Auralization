# ノイズ由来の「ザラザラ感」を取る — 心理音響的分解と対策候補

Phase 11 時点（master bus limiter 導入後）の全体ミックスに対するユーザー
フィードバック：

> なんというか、やっぱり全体的に、ノイズ由来特有のザラザラ感みたいなものが
> あるんだよなぁ。実際の最近の車って、もっと全体的にトゲのない音になっている
> ような気がする。ただフィルターを掛けただけだと、籠るだけだし、何かうまい
> やり方無いものかな。

本ドキュメントは「ザラザラ」「トゲ」という主観語が心理音響上のどの量に対応
するのかを文献ベースで同定し、**なぜローパスだけでは解決しないのか**を説明
した上で、現在の合成チェーンの診断と優先度順の対策候補を提示する。実装は
含まない。

作業プロンプトは [`noise-graininess-work-items.md`](noise-graininess-work-items.md) に分離してある。

---

## 1. 「ザラザラ」は 2 つの独立した量に分解される

製品音の音質評価では、Zwicker/Fastl 系の心理音響評価指標が事実上の標準に
なっている（高田 2019, 日本音響学会誌; ISO 532-1/2）。本件に関係するのは
次の 2 つで、**これらは互いに独立**である。

| 指標 | 単位 | 何で決まるか | 主観語 |
|---|---|---|---|
| **ラフネス** (roughness, 粗さ) | asper | 振幅包絡の変調。感度は **15–300 Hz、70 Hz 付近で最大**。変調度 m の **2 乗**に比例 | ザラザラ、ガサガサ、harsh |
| **シャープネス** (sharpness, 鋭さ) | acum | スペクトルの高域重み（≈ ラウドネス重み付きスペクトル重心） | トゲトゲ、金属的、bright |

参考として、より遅い変調は別指標になる：

| 指標 | 単位 | 帯域 | 主観語 |
|---|---|---|---|
| **変動強度** (fluctuation strength) | vacil | 変調 20 Hz 以下、**4–5 Hz で最大** | ウネウネ、脈動 |

定義式（Zwicker/Fastl 系, 高田 2019 式(2)(3)(4)）：

```
S = 0.11 · ∫₀²⁴ N'(z)·g(z)·z dz            [acum]
R = 0.3 · f_mod · ∫₀²⁴ ΔL(z) dz            [asper]
F = 0.008 · ∫₀²⁴ ΔL(z) dz / (f_mod/4 + 4/f_mod)   [vacil]
```

`ΔL(z)` は臨界帯域ごとの興奮レベルの山と谷の落差（＝実効変調度）。
基準点は「1 kHz 搬送波・変調周波数 70 Hz・変調度 1 の AM 音 = 1 asper」。

総合不快度は Zwicker の psychoacoustic annoyance でまとめられる：

```
PA = N · [ 1 + √( (S−S₀)² + (R−R₀)² + (F−F₀)² ) / 3 ]
```

### 1.1 なぜフィルタだけでは駄目なのか

**ローパスを掛けると S（acum）は下がるが、R（asper）はほとんど下がらない。**
そして S を下げ過ぎたときの主観が「籠る」である。つまり現状のアプローチは
S 軸だけを動かしており、ザラザラの本体である R 軸には触れていない。

「うまいやり方」の定義はこうなる：

> **帯域幅（＝明るさ、S）を保ったまま、包絡変動（＝R）だけを下げる。**

以降の対策候補はすべてこの分離を実現するための手段として並べてある。

---

## 2. 決定的事実 — ガウス性ノイズは構造的にラフネスを内蔵している

ここが本調査で最も重要な発見。

白色ガウス（および一様）ノイズを帯域 B で帯域制限すると、その振幅包絡は
Rayleigh 分布のランダム変動を持ち、**その変調スペクトルは 0〜B Hz に広がる**。
帯域を広げれば明るくなるが、同時に 15–300 Hz の変調成分が必ず載る。
Hall et al. (JASA 2016) の表現：

> "another factor that differs between random noise and LFN bands is
> **the maximum fluctuation rate that can be carried at a given noise
> bandwidth**. For very narrow bandwidths, the upper limit of fluctuation
> rate is low ... the fluctuations are slow and perceptually salient."

つまり **`rng.next_white()` を帯域フィルタに通した瞬間、定義上ラフネスが
生まれる**。これはチューニングの問題ではなく、信号の統計そのものの問題。

実車のキャビンノイズも物理的にはガウス性なので同じ変動を持つが、後述
（§5.5）のとおり低域優勢なスペクトルによる上方マスキングと、拡散音場に
よる両耳相関の低さで、この変動が知覚上目立たない状態になっている。

### 2.1 逆に「ラフネスが消える」条件

高田 2019 §2.3 が Terhardt の知見としてまとめている条件は、設計指針として
そのまま使える：

- 変調周波数が **臨界帯域幅を超えると粗さの感覚は消失**する
- 搬送波 1 kHz 以下では、変調周波数が臨界帯域幅 Δf_G の **1/2** のときに最大
- 搬送波 2 kHz 以上では、変調周波数 **70 Hz 付近**で最大、**250 Hz 付近で消失**
- 変調周波数が **20 Hz を下回ると粗さは生じない**（変動強度側に移る）
- 音圧レベルの寄与は小さい（**20 dB 増でラフネス 2 倍**にしかならない）

最後の項は重要で、**単純に音量を下げてもラフネスはほとんど減らない**。

---

## 3. 文献マップ

### 3.1 心理音響指標

- **高田正幸 (2019). 「音質評価指標の計算法と適用事例」**, 日本音響学会誌 75(10), 582–589.
  — ラウドネス/シャープネス/ラフネス/変動強度の計算法と適用例。日本語で最も
  まとまっている。Terhardt, Aures, Fastl の各ラフネスモデルの差異も整理。
- **Goswami, M. (2025). "Automotive Sound Quality for EVs: Psychoacoustic
  Metrics with Reproducible AI/ML Baselines"**, arXiv:2509.16901.
  — ISO 532-1/2, DIN 45681 準拠の指標と、**標準実装なしで回せる簡易プロキシ**
  （§4）を提示。本件の計測ハーネスはこれを土台にできる。
- **Zwicker, E. & Fastl, H. — _Psychoacoustics: Facts and Models_** — 分野の canon。

### 3.2 低変動ノイズ（Low-Fluctuation Noise / Low-Noise Noise）

- **Pumplin, J. (1985). "Low-noise noise"**, JASA 78(1), 100–104.
  — 発案論文。与えたスペクトルを保ったまま時間方向のパワー分散を最小化する
  周期信号の作り方。
- **Hartmann, W.M. & Pumplin, J. (1988). "Noise power fluctuations and the
  masking of sine signals"**, JASA 83, 2277–2289.
  — 1 kHz・100 Hz 幅で、ガウスノイズと LNN のマスキング閾値差 **5.5 dB**。
- **Kohlrausch, A. et al. (1997)** — 反復的な生成手法。Hall et al. 2016 の
  Methods に手順が完全な形で引用されている（§5.1 に転記）。
- **Hall, J.W. III et al. (2016). "The effect of noise fluctuation and spectral
  bandwidth on gap detection"**, JASA 139(4), 1601–1610.
  — LFN 生成手順と、帯域幅依存性の実験データ。
- **Brennan, M. et al. (2023). "Inherent envelope fluctuations in forward
  masking"** — GN と LFN の差が知覚・生理両面で確認できることを示す最近の例。

### 3.3 ベルベットノイズ（疎インパルス列）

- **Karjalainen, M. & Järveläinen, H. (2007). "Reverberation modeling using
  velvet noise"**, AES 30th Int. Conf. — 発案論文。
- **Välimäki, V., Lehtonen, H.-M. & Takanen, M. (2013). "A Perceptual Study on
  Velvet Noise and Its Variants at Different Pulse Densities"**, IEEE TASLP
  21(7), 1481–1488. — 「ガウス白色ノイズより滑らかに聞こえる」ことを聴取実験
  で検証した論文。
- **Fagerström, J. et al. (2024). "Non-Exponential Reverberation Modeling Using
  Dark Velvet Noise"**, arXiv:2403.20090 / JAES.
  — 密度条件の明示：*"velvet noise, which becomes smooth broadband noise with a
  pulse density of **1500 to 2000 pulses/s**"*。加えて重要な注意：
  *"the random assignment of the pulses of a sparse noise sequence can be
  interpreted as **pseudo-random amplitude modulation**"* — つまり密度不足の
  疎ノイズは逆にラフネス源になる。
- **Schlecht, S.J., Alary, B., Välimäki, V. & Habets, E.A.P. (2018).
  "Optimized Velvet-Noise Decorrelator"**, DAFx-18, 87–94.
  — 疎 FIR による遅延ゼロ・低コストの相関除去。
- **Kawahara, H. et al. (2018). "Frequency domain variants of velvet noise"**,
  arXiv:1806.06812. — 周波数領域版（FVN）。VOCODER の "buzzy" 感の低減。

### 3.4 非線形処理のエイリアシング

- **Parker, J.D., Zavalishin, V. & Le Bivic, E. (2016). "Reducing the aliasing
  of nonlinear waveshaping using continuous-time convolution"**, DAFx-16.
  — ADAA（原始関数による反エイリアス）の基礎論文。`x·tanh(x)` の原始関数も
  §5 に掲載。同論文冒頭の指摘：*"Aliasing distortion ... is generally perceived
  to be disturbing or unpleasant"*。
- **Bilbao, S., Esqueda, F., Parker, J.D. & Välimäki, V. (2017). "Antiderivative
  antialiasing for memoryless nonlinearities"**, IEEE SPL.
- **Holters, M. (2019). "Antiderivative Antialiasing for Stateful Systems"**, DAFx-19.

### 3.5 空間・マスキング

- **Gößling, N., Marquardt, D. & Doclo, S. (2020). "Perceptual Evaluation of
  Binaural MVDR-Based Algorithms to Preserve the Interaural Coherence of
  Diffuse Noise Fields"**, Trends in Hearing 24.
  — 両耳間コヒーレンス（IC）が高い音は "compact or focused"、低い音は
  "more diffuse" と知覚される。
- 車室内音場の実測では**後席の方が両耳間相関が低い**（＝より拡散的）と報告
  されている。
- **上方マスキング (upward spread of masking)** — マスキングパターンは低域側が
  約 100 dB/oct と急峻、高域側は緩やか。強い低域は上の帯域を広くマスクする。
  arXiv:2509.16901 が EV について指摘する
  *"traditional combustion masking is reduced, exposing high-frequency tonal
  components"* は、同じ現象の逆向き。

---

## 4. 現行実装の診断

### 4.1 ウィンドノイズ — シャープネスの主要因

[`crates/wind/src/lib.rs`](../../crates/wind/src/lib.rs) の
`WindNoiseSource::tick` は 1 極ローパスを次の係数で構成している：

```rust
let alpha = (TAU * cutoff * self.inv_sample_rate).min(1.0);   // L238
self.lpf_state += (pink - self.lpf_state) * alpha;            // L242
```

`alpha = 2πf_c/f_s` は **f_c ≪ f_s のときだけ成り立つ近似**であり、
`cutoff_at_reference_hz = 6000.0`（L173）・48 kHz では破綻している：

| ratio | 設定 cutoff | alpha | 実際の −3 dB 点 |
|---|---|---|---|
| 0.5 (54 km/h) | 3150 Hz | 0.412 | ≈ 5.0 kHz |
| **1.0 (108 km/h)** | **6000 Hz** | **0.785** | **≈ 15.5 kHz** |
| ≥ 2.0 (216 km/h) | 11700 Hz | 1.0 にクランプ | **フィルタ無効（素通し）** |

つまり高速域では**ほぼ素のピンクノイズが 20 kHz まで出ている**。ピンクノイズ
のスペクトル重心は数 kHz 帯にあるため、S（acum）はマスター全体でこの経路が
支配している可能性が高い。road 側は 2 極 RBJ バイクワッド（適切にプリワープ
済み）で 500 Hz に落としている（[`road/src/lib.rs:420`](../../crates/road/src/lib.rs#L420)）
ので、ミックスの明るさはほぼウィンドが決めている。

実車の閉窓キャビンはガラス・シールの透過損失で 1 kHz 以上がはるかに急峻に
落ちる。**カットオフを下げる（＝籠る）のではなく、傾きを −6 から −12〜−15
dB/oct に変える**のが正しい方向。

### 4.2 白色ノイズ源 — ラフネスの構造的要因

- [`wind/src/lib.rs:69-77`](../../crates/wind/src/lib.rs#L69-L77) `XorShift32::next_white`
- [`road/src/lib.rs:173-182`](../../crates/road/src/lib.rs#L173-L182) 同上
- [`powertrain/src/dsp.rs:178-182`](../../crates/powertrain/src/dsp.rs#L178-L182) 同上

いずれも一様乱数 → 帯域フィルタ。§2 のとおり、この構成は帯域幅に応じた包絡
変動を必ず持つ。ここが R 軸の本丸。

### 4.3 トレッドインパクト列 — 密度不足の疎ノイズ

[`road/src/lib.rs:589-601`](../../crates/road/src/lib.rs#L589-L601) の実装は
構造的にはベルベットノイズと同型（ランダム位置・ランダム振幅のインパルス列）
だが、密度が足りない：

| 車速 | 打撃レート = v / 0.030 m |
|---|---|
| 30 km/h | **278 pulses/s** |
| 60 km/h | **555 pulses/s** |
| 100 km/h | **926 pulses/s** |

Fagerström et al. の滑らかさ閾値 **1500–2000 pulses/s** に対し、常時下回って
いる。同論文の *"pseudo-random amplitude modulation"* の指摘どおり、この帯域
（15–300 Hz の変調成分を含む）では粒感＝ラフネスとして知覚される。
低速ほど粒立つはずで、これは物理的にも正しい挙動ではあるが、量が過剰な可能性
がある。1 輪あたり複数の位相オフセット列を重ねれば、平均打撃レートを保った
まま実効密度を上げられる。

### 4.4 非線形段 — 実車には存在しない「デジタル臭さ」

これらは実車のノイズには**原理的に含まれない**成分なので、除去は純粋な改善に
なる（トレードオフが無い）。

**(a) 波形整形のエイリアシング**

[`dsp.rs:233-237`](../../crates/powertrain/src/dsp.rs#L233-L237) の
`asymmetric_tanh` を [`synth.rs:1229-1231`](../../crates/powertrain/src/synth.rs#L1229-L1231)
および [`1364-1366`](../../crates/powertrain/src/synth.rs#L1364-L1366) で高ドライブ
適用している（[`synth.rs:1314`](../../crates/powertrain/src/synth.rs#L1314) のコメント
には「15×」とある）。`tanh` は無限次の高調波を生成するため、48 kHz のまま
掛ければ非調和なエイリアスが折り返す。

Parker et al. (DAFx-16) Table 1 の実測値（入力ゲイン 10 のハードクリッパで
同等のエイリアス量になる Fs）：

| カーネル | Fs | 44.1 kHz 比 | SNR |
|---|---|---|---|
| なし（素の波形整形） | 529.2 kHz | **12×** | 46.7 dB |
| 矩形カーネル ADAA | 176.4 kHz | 4× | 46.3 dB |
| 三角カーネル ADAA | 132.3 kHz | **3×** | 46.6 dB |

同論文 §4 の副作用の注意：ナイキスト以下に軽いローパスが掛かること、
0.5〜1 サンプルの遅延が入ること。

**(b) マスターリミッターの瞬時アタック**

[`dsp.rs:305-317`](../../crates/powertrain/src/dsp.rs#L305-L317) の `PeakLimiter`
はルックアヘッド無し・アタック瞬時：

```rust
if abs_x * self.gain > self.threshold {
    self.gain = self.threshold / abs_x.max(1e-9);   // 1 サンプルでゲインが飛ぶ
}
```

ゲイン系列がサンプル単位で不連続に変化する＝広帯域の相互変調（IMD）を生む。
さらに [`main.rs:346-347`](../../crates/app/src/main.rs#L346-L347) で **L/R が
完全に独立**に動作しているため、片チャンネルだけゲインが落ちて像が微妙に
揺れる。

なお、このリミッターを選んだ経緯（`tanh` がクレストファクタを潰す問題）は
[`engine-sound-visceral-heft-crest-factor.md`](engine-sound-visceral-heft-crest-factor.md)
にある。その要件（閾値以下は完全リニア）は維持したまま、ゲイン系列だけを
平滑化する必要がある。

### 4.5 空間レンダリング — 両耳間コヒーレンスが高すぎる

road 4 基 + wind 2 基を、すべて `SyntheticBinauralHrtf`（Woodworth ITD +
1 極ヘッドシャドウ）で**点音源として**定位させている
（[`main.rs:365-382`](../../crates/app/src/main.rs#L365-L382)）。各音源の左右
信号は遅延と減衰だけの関係なので IC がほぼ 1 に張り付く。実車のキャビン
ノイズは拡散音場で IC は低い。Gößling et al. の言う "compact or focused" 対
"diffuse" の差であり、「頭の中でジリジリする」感じの一因になり得る。

---

## 5. 対策候補

### 5.1 【本命】低変動ノイズ (LFN) テーブル

**スペクトルを一切変えずに包絡変動だけを最小化する**手法。S を保ったまま
R だけを下げるという §1.1 の要件を直接満たす唯一の手段。

生成アルゴリズム（Hall et al. 2016, Methods より原文）：

> "Stimulus generation began with a sample of Gaussian noise that was passed
> through a boxcar finite impulse response (FIR) filter. This sample was
> **divided by its Hilbert envelope** and then FIR filtered again, a process
> that was **repeated ten times**, similar to a process introduced by
> Kohlrausch et al. (1997). The result was a LFN."

擬似コード：

```
x = gaussian_noise(N)
for i in 0..10:
    x = bandpass_fir(x)          # 目標スペクトルに整形
    e = hilbert_envelope(x)
    x = x / max(e, eps)          # 包絡を平坦化（スペクトルは崩れる）
                                 # → 次のループの帯域フィルタで戻す
x = bandpass_fir(x)              # 最後に一度整形して終了
```

**RT コントラクトとの相性が良い**：FFT/ヒルベルトが必要なので RT コールバック
では回せないが、**起動時に数秒ぶんのテーブルを 1 回生成してループ再生**すれば
よい。`next_white()` をテーブル読み出し（ソースごとに独立したオフセットと
読み出し方向）に差し替えるだけで済み、CPU はむしろ減る。

注意点：

- ループ長は 2 秒以上取る（短いと周期性が「うねり」として聞こえる）
- 目標スペクトルごとに 1 テーブル必要（road の brown 用、wind の pink 用）
- テーブル境界のクロスフェード、または連続になるよう周期信号として生成する
- 予測される効果：R が下がり S は不変。**「明るいまま滑らか」になるはず**

### 5.2 波形整形のオーバーサンプリング / ADAA

トレードオフが無い純粋な改善なので、優先度は高い。まずは**波形整形段だけを
4 倍オーバーサンプリング**して A/B するのが判断が速い（Table 1 より、素の
処理には 12× 相当が必要なので 4× では不十分だが、差は明確に出るはず）。
効果が確認できてから ADAA（三角カーネルで 3× 相当）に置き換える。

### 5.3 リミッターのゲイン系列平滑化と L/R リンク

- ゲイン低減側にも短い時定数（0.1–1 ms 程度）を入れる、または数サンプルの
  ルックアヘッドを持たせてゲイン系列を平滑化する
- L/R のゲイン低減を **min でリンク**して像の揺れを止める
- 閾値以下が完全リニアであるという既存の要件は維持する

### 5.4 ウィンドのスペクトル傾斜

1. まず [`wind/src/lib.rs:238`](../../crates/wind/src/lib.rs#L238) の係数近似を
   修正する（プリワープ付きの正しい 1 極、または既存の RBJ バイクワッドを流用）。
   これだけで実効カットオフが 15.5 kHz → 6 kHz になる
2. その上で、傾きを −6 dB/oct から **−12 dB/oct 級**に変える。重心は下がるが
   「開放感」は残る。カットオフ周波数は下げない

### 5.5 低域補強（上方マスキングを効かせる）

実車キャビンは低域が圧倒的に優勢で、中高域のザラつきは物理的にマスクされて
いる。デスクトップスピーカー／ヘッドホンの中程度の音量で聴くと、実車にある
低域が再生されずマスキングが外れ、高域だけが裸で出てくる。
**高域を削るより低域を足す方が、明るさを失わずにザラつきが減る**可能性がある。

### 5.6 トレッドインパクト密度の引き上げ

1 輪あたり 2–3 本の位相オフセット列を重ね、平均打撃レートを保ったまま実効
密度を 1500 pulses/s 以上に上げる（§4.3）。

### 5.7 両耳相関の低減

Schlecht et al. (DAFx-18) の velvet-noise decorrelator を、ノイズ系ソースの
左右に別々の短い疎 FIR として適用する。密度 1000 程度、遅延ゼロ、低コスト。
エンジン（定位を保ちたい）には掛けない。

---

## 6. 効果を数値で見る — 計測プロキシ

耳だけでチューニングすると S 軸と R 軸を混同して堂々巡りになる。
arXiv:2509.16901 §4 に、標準実装なしで回せるプロキシが載っている。既存の
テスト／dev バイナリにそのまま追加できる：

| 指標 | プロキシ実装 |
|---|---|
| ラフネス R | ヒルベルト包絡 → **15–300 Hz バンドパス** → RMS |
| シャープネス S | スペクトル重心 / 1000 ≈ acum |
| 変動強度 F | 包絡 → 20 Hz ローパス → 分散 |
| 総合 PA | `N·[1 + √((S−S₀)²+(R−R₀)²+(F−F₀)²)/3]` |

これがあると「LFN に差し替えたら R が n % 下がって S は変わらない」と定量的に
言える。**他の対策より先に入れるべき。**

---

## 7. 優先度

| # | 対策 | 効く軸 | リスク | 節 |
|---|---|---|---|---|
| 1 | 計測プロキシの追加 | — | なし | §6 |
| 2 | 波形整形のエイリアス除去 | R（非調和成分） | なし（純改善） | §5.2 |
| 3 | リミッターのゲイン平滑化 + L/R リンク | R（IMD）、定位 | 既存クレストファクタ要件との整合 | §5.3 |
| 4 | ウィンドの係数修正 + 傾斜変更 | **S** | 「籠り」に振れ過ぎないこと | §5.4 |
| 5 | 白色ノイズ → LFN テーブル | **R** | ループ周期の可聴性 | §5.1 |
| 6 | トレッド密度 / 両耳相関 / 低域補強 | R, 空間, マスキング | — | §5.5–5.7 |

---

## 8. 実装後の実測 — 文献の主張がどこまで当てはまったか

W1〜W6 を実装した結果の記録。**予想どおりだった項目より、外れた項目の方が
情報価値が高い**ので、外れた方を厚く書いてある。作業単位ごとの詳細は
[`noise-graininess-work-items.md`](noise-graininess-work-items.md) の表を参照。

計測条件はすべて rpm=2500 / load=0.5 / speed=25 m/s / 3 秒、
`crates/app/src/bin/psychoacoustics_test.rs`（W1 のプロキシ）による。

### 8.1 予想どおりだった項目

**§5.4 ウィンドのスペクトル傾斜（W4）— 本調査で最も明確な成功**

| 段階 | wind 単体 R | wind 単体 S | mix S |
|---|---|---|---|
| legacy（§4.1 のバグ入り係数） | 0.01342 | 4.7525 | 0.9383 |
| 係数修正のみ（−6 dB/oct） | 0.01360 | 3.0088 | 0.6902 |
| 係数修正＋2 極バターワース（−12 dB/oct） | 0.01357 | **2.2125** | **0.6276** |

S が wind 単体で **−53.5 %**、mix で **−33.1 %** 下がり、**R は +1 % 以内で不変**。
§1.1 が要求した「帯域幅（明るさ）を保ったまま R だけを触らない形で S を下げる」が
数値で成立した。§4.1 の診断（実効カットオフ 15.5 kHz、ratio ≥ 2.0 で素通し）も
テストで再現・固定済み。

**§5.3 リミッターのゲイン平滑化（W3）**

副次的に重要な発見があった。**マスターバスリミッターは「稀に働く安全網」ではなく
常時作動していた**（pre-limiter ピークが実測 1.66、WOT で 1.96。閾値は 0.95）。
つまり §4.4(b) が指摘した 1 サンプルでのゲイン跳躍による IMD は、
例外的な事象ではなく定常的に発生していた。

クレストファクタは劣化するどころか改善した（瞬時ブリックウォールをやめた分、
ピークが残るため）:

| 条件 | legacy | 平滑化＋L/R リンク |
|---|---|---|
| mix 2500/0.5/25 | 7.13 dB | **7.76 dB** |
| mix WOT 6500/1.0/25 | 8.03 dB | **9.46 dB** |
| mix WOT 6500/1.0/40 | 5.70 dB | **7.16 dB** |

[`engine-sound-visceral-heft-crest-factor.md`](engine-sound-visceral-heft-crest-factor.md)
の「閾値以下は完全リニア」要件は維持されている。なお**ルックアヘッドはこの要件と
原理的に衝突する**（未来のピークに備えて、閾値を超えていないサンプルまで先行して
減衰させてしまう）ため採用せず、アタック側の短い時定数（0.05 ms）を選んだ。

### 8.2 外れた項目

**§4.4(a) の「15 倍ドライブ」は既定経路には存在しなかった（W2）**

§4.4(a) が引用した `synth.rs` の「15×」は `tick_combustion_direct()` の
`pressure_ac * 15.0` であり、これは `--combustion` 指定時のみ通る経路だった。
既定プリセットが通る継続バス経路は `sat_drive = 0.25` で、tanh をほとんど
飽和させていない。したがってエイリアス量も小さい:

| 条件 | R（4x OS: OFF → ON） |
|---|---|
| engine 既定 | 0.142676 → 0.142650（ほぼ無変化） |
| engine `--combustion` | 0.149517 → 0.146222（−2.2 %） |
| engine `--combustion` WOT | 0.078307 → 0.074560（−4.8 %） |
| mix 既定 | 0.220614 → 0.218893（−0.78 %） |

「トレードオフの無い純改善」という §5.2 の位置づけ自体は正しい（CPU は
2.2 倍だが RT 予算の 4 % 未満）。ただし**既定経路での費用対効果が低いため
既定 OFF** とした。ADAA への移行も、この効果量では見合わないと判断して見送り。

> 教訓: 診断で行番号とドライブ量を引用するときは、**その経路が既定で通るのか**
> を確認すること。§4.4(a) はこれを取り違えていた。

**§5.6 トレッド密度の引き上げは R を下げなかった（W6a）**

密度目標自体は達成した（1 輪 3 列、`1/√N` 振幅スケーリングで平均打撃レートと
総パワーを保存）:

| 車速 | 変更前 | 変更後 |
|---|---|---|
| 30 km/h | 276.6 pps | 831.2 pps |
| 60 km/h | 551.2 pps | **1655.8 pps** |
| 100 km/h | 916.6 pps | **2752.4 pps** |

60 km/h 以上で Fagerström et al. の 1500–2000 pulses/s 閾値を超えた。
**にもかかわらず R は下がらなかった**（road 単体 0.206634 → 0.207242、
トレッド単独抽出でも 0.0143 → 0.0148 と僅かに上昇）。

理由: 総パワーを保存する `1/√N` スケーリングは、ショットノイズの PSD を
周波数について平坦に保つ。したがって 15–300 Hz 帯の取り分もパワー総量に
比例したまま変わらない。**Fagerström らの「滑らかなブロードバンドノイズになる」は
個々のクリックが知覚上分離できなくなるという時間分解能／聴覚的融合の話であり、
本プロキシが測る包絡変調パワーとは別の構成概念**だった。加えてトレッド成分は
road 全体の R の 7 % 程度しかなく、希釈されてほぼ見えない。

> §4.3 の「今の実装は粒感を生んでいる側」という診断は、**pulses/s の絶対値としては
> 正しいが、それが R プロキシに現れるとは限らない**。密度閾値と R は直交する軸として
> 扱うべきだった。聴感評価が別途必要。

**§5.5 低域補強はこのプロキシでは判定できなかった（W6c）**

brown 成分への低シェルフ（+3 dB / 80 Hz）を入れたが、想定（S は重心移動で下がる、
ラウドネス N は上がる）に反して **N も下がった**（road 単体 0.092107 → 0.086311）。

原因はシェルフではなく**下流のマスターリミッターとの相互作用**だった。brown の
ピークが上がるとリミッターが深くかかり、engine / wind / cavity / tread を含む
全帯域が一律に押し下げられる。A 特性 RMS（N の代用）はその中高域の減少だけを拾う。

さらに根本的な問題として、**W1 のプロキシは上方マスキングをモデル化していない**
（S は単純なスペクトル重心、R はヒルベルト包絡ベース）。§5.5 の効果は
「低域が中高域のザラつきをマスクする」という**マスキングそのもの**なので、
マスキングを持たない指標では原理的に測れない。**この項目の可否判定には
WAV 書き出しによる実聴か、ISO 532-1 準拠実装（MOSQITO 等）が必要。**

**§5.1 LFN は「効かなかった」のではなく「実装が機能していなかった」（W5）**

当初の実装は R を road −1.66 % / wind −6.87 % しか下げず、包絡分散比も
wind 0.96 / **road 1.02**（＝白色ノイズより悪い）だった。当初これは
「road の brown backbone の占有帯域がラフネス感度帯と重なる構造的限界」と
説明されたが、**この説明は誤りだった**。

決定的な切り分けは、**文献が効果を実証している狭帯域条件
（1 kHz 中心・100 Hz 幅、Hartmann & Pumplin 1988 が 5.5 dB のマスキング差を
報告した刺激そのもの）で測ること**だった:

| 実装 | var_lfn / var_white（1 kHz・100 Hz 幅） |
|---|---|
| 当時の実装 | **1.0487**（白色より悪い） |
| 文献どおりの反復 | **0.0108**（−99 %） |

真因は、広帯域での重心崩壊を避けるために入れた回避策
（「白色スペクトルの段階で包絡を 10 回平坦化し、最後に一度だけ着色する」）
そのものだった。**最後の着色 1 回で、10 回分の平坦化が ×12〜14 倍に復活する**
（narrowband ×14.47、brown ×14.26、pink ×12.41）。平坦なスペクトル用に
最適化された位相配置は、マグニチュードを塗り替えた瞬間に最適でなくなるため。
これは帯域を問わず起きるので、road 固有の現象ではなかった。

> 教訓 1: **文献が効果を実証している条件を再現するコントロール実験を最初に置く。**
> 広帯域の目標スペクトルでいきなり評価していたため、「効果が小さい」と
> 「機能していない」を 2 セッション分にわたって区別できなかった。
>
> 教訓 2: 交互射影においてスペクトル制約の射影は「位相を保ったままマグニチュードを
> 目標値で**置換**する」であって「目標マグニチュードを**乗算**する」ではない。
> ボックスカー（ゲイン 0/1）の目標では乗算が冪等なので破綻しないが、
> pink（∝1/√f）のような滑らかな目標では K 回の反復で実効的に
> `target^K` になり重心が DC へ崩壊する。§5.1 に転記した擬似コードの
> `bandpass_fir` は、原論文の文脈ではボックスカー FIR を指すため乗算で
> 問題にならなかったが、**任意のスペクトルへ一般化する際は置換でなければ
> ならない**。この点は擬似コードからは読み取れない。

### 8.3 現時点で分かっていないこと

- **残るザラつきの正体は特定できていない。** 判明しているのは
  road の R ≈ 0.21 が mix 全体の R を支配しているという事実だけで、
  その内訳（brown backbone / cavity 共振 / tread のどれが主か）は未分解。
- W1 のプロキシは**上方マスキングと臨界帯域を持たない**。§5.5 のような
  マスキング依存の対策、および絶対的な「うるささ」の評価には使えない。
  ISO 532-1 準拠実装との併用が要る。
- R プロキシの低下幅がどこから知覚できるかの閾値
  （[`noise-graininess-target-values.md`](noise-graininess-target-values.md)
  によれば変調度 10 % 相当が JND）に対し、W2/W5/W6a で得られた
  数 % の低下は**知覚閾値以下の可能性が高い**。数値が動いたことと
  聴こえが変わることは別物。

---

## 付録 A. 文献の精読状況

全文を入手して精読したもの：

- Parker et al., DAFx-16（ADAA）
- Holters, DAFx-19（stateful ADAA）
- Schlecht et al., DAFx-18（optimized velvet-noise decorrelator）
- Fagerström et al., arXiv:2403.20090（dark velvet noise）
- Kawahara et al., arXiv:1806.06812（FVN）
- Goswami, arXiv:2509.16901（EV psychoacoustics）
- Hall et al., JASA 2016（LFN gap detection — LFN 生成手順の出典）
- Brennan et al., 2023（inherent envelope fluctuations）
- 高田, 日本音響学会誌 2019（音質評価指標）

**全文を入手できなかったもの**（有料）：

- Pumplin (1985) — LFN の発案論文。アルゴリズムは Hall et al. 2016 の Methods
  に完全な形で引用されているため、実装には支障がない
- Välimäki et al. (2013) IEEE TASLP — ベルベットノイズの聴取実験。滑らかさの
  結論と密度条件は Fagerström et al. (2024) 経由で確認済み
- Hartmann & Pumplin (1988) — 5.5 dB の数値は二次引用（PubMed 抄録）による

## 付録 B. 未検証の関連規格

以下は本調査では踏み込んでいないが、追う価値がある：

- **ECMA-418-2**（Sottek Hearing Model）— ラフネス／トーナリティのより新しい
  標準化。Zwicker/Daniel-Weber 系より実測との相関が良いとされる
- **ISO 532-3**（Moore-Glasberg 系ラウドネス）
