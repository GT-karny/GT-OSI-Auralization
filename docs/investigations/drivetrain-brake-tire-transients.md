# 変速・ブレーキ・タイヤスキール — 機構と実装設計

[`noise-graininess-roughness-sharpness.md`](noise-graininess-roughness-sharpness.md)
の音源棚卸しで判明した欠落のうち、**「入力信号は既に来ているのに音になって
いない」**もの。

現状の合成音には**イベント音が一つも無い**。すべて定常ノイズである。実車の
車内で存在感があるのはむしろ断続的な出来事の音であり、これが皆無なことが
「作り物感」の一因になっている可能性が高い。

---

## 1. 使える入力信号 — すべて既に来ている

[`crates/scene/src/lib.rs`](../../crates/scene/src/lib.rs) の `HostState` が
持っているもの：

| 信号 | 現状 | 本ドキュメントでの用途 |
|---|---|---|
| `powertrain.rpm` | 使用中 | ギア鳴りの噛み合い周波数 |
| `powertrain.throttle` | 使用中 | トルク反転（バックラッシュ）検出 |
| `powertrain.gear` | **ログのみ** | ギア比、変速イベント検出 |
| `powertrain.brake` | **ログのみ** | ブレーキ鳴き、ローター擦れ |
| `kinematics.acceleration`（3 軸） | **未使用** | タイヤスキール（横 G）、荷重移動 |
| `kinematics.orientation`（yaw/pitch/roll） | **未使用** | ロール速度 → 荷重移動 |
| `kinematics.speed` | 使用中 | 全項目の速度依存 |

[`main.rs`](../../crates/app/src/main.rs) が音に変換しているのは
**rpm / throttle / speed の 3 つだけ**。gear・brake・acceleration は
[`main.rs:801-803`](../../crates/app/src/main.rs#L801) でログ出力されている
だけで、それ以外どこでも使われていない。

---

## 2. タイヤスキール

**優先度：この 3 つの中で最も高い。** 理由は (1) 誰でも一瞬で「あ、実車だ」と
分かる強い識別音である、(2) 入力（横加速度）が既に来ている、(3) 既存の
road crate に自然に載る。

### 2.1 機構

トレッドブロックの**スティックスリップ**。ブロックが路面を掴んで（stick）
弾性エネルギーを溜め、限界で滑って（slip）解放する周期振動。

> "The stick/slip mechanism is due to the **tread block holding and releasing
> the road surface alternately**. Increased tread block stiffness and reduced
> friction coefficient could **increase the squeal frequency**."

これは [`road-noise-rolling-rubber-character.md`](road-noise-rolling-rubber-character.md)
の分類でいう **A3 (stick-slip)** で、未実装のまま残っていた機構である。
本項目はその実装にあたる。

### 2.2 周波数構造 ← 実装の核

> "When a squealing noise is generated due to a large slip angle, a large
> vibration in a frequency band of **500 to 1,500 Hz** is caused between the
> tire and a road surface. Under a condition in which no squeal sound is
> generated, **there is no significant spectrum peak within the frequency
> range of 500 Hz–1500 Hz**."

> "**The amplitudes around 1000 Hz directly relate to the slip angles.**
> Additionally, when the slip angle is **larger than 6 degrees**, spikes also
> happen at around **2000 Hz and 3000 Hz** respectively."

実装に落とすと：

| スリップ角 | スペクトル |
|---|---|
| 小（グリップ内） | 500–1500 Hz に有意なピーク**なし**（＝完全に無音でよい） |
| 中 | **1000 Hz 付近**のピーク。振幅がスリップ角に直接比例 |
| 大（> 6°） | 上に加えて **2000 Hz と 3000 Hz** にもピーク |

**「スリップ角に直接比例」という記述が非常に扱いやすい。** 振幅マップを
推測で作る必要がなく、線形でよい。

### 2.3 スリップ角が入力に無い問題と、その回避

OSI の HostVehicleData にスリップ角は含まれていない。しかし
**横加速度から実用的な代理量が作れる**。

タイヤのグリップ限界を `μ·g`（乾燥アスファルトで μ ≈ 0.9）とすると、

```
grip_utilization = |a_lat| / (μ · g)          … 0〜1+
```

スリップ角はグリップ利用率が 1 に近づくほど急激に増える（タイヤの
コーナリングフォース特性の飽和）。したがって

```
squeal_severity = max(0, (grip_utilization − onset) / (1 − onset))
```

`onset ≈ 0.75` 程度（限界の 75% から鳴き始める）。この `squeal_severity` を
そのまま §2.2 の振幅に使う。6° 相当は `squeal_severity ≈ 0.6` 付近に割り当てる。

**縦方向も同じ機構**なので、合成スリップとして扱うのが物理的に正しい：

```
grip_utilization = sqrt(a_lat² + a_lon²) / (μ · g)
```

これで急ブレーキ・急加速時のスキールも同じコードで出る。μ は設定値に
出しておく（雨天・雪の再現に使える）。

**★ ただし `μ = 0.9` と `onset = 0.75` は推定値である。** 文献から取れた
のは周波数構造とスリップ角への線形性だけ。コメントに明記すること。

### 2.4 実装

`crates/road/` に載せる（タイヤの機構なので）。輪ごとに独立させると、
コーナリング時に外輪だけ鳴くという実車どおりの挙動になる — ただし
輪ごとの荷重が入力に無いので、第一版では 4 輪共通で構わない。

```
励振 = LFN テーブル（既存）
  → 3 本の並列バンドパス（1000 / 2000 / 3000 Hz、Q は高め 15–30）
  → 各バンドの mix は squeal_severity で決まる
       1000 Hz : severity に線形比例
       2000 Hz : severity > 0.6 から立ち上がる
       3000 Hz : 同上
  → 全体を severity でゲート（severity = 0 で完全無音）
  → スティックスリップの周期変動を模す軽い AM（後述）
```

スティックスリップは本質的に非定常なので、**バンドパス中心周波数に
低速のランダムウォークを入れる**（±5% 程度、数 Hz のレート）と実車らしい
「ギャーッ」の揺らぎが出る。定常な純音になると玩具っぽくなる。

なお §2.2 のとおり **severity が閾値以下では完全に無音でよい**（文献が
「鳴かない条件ではピークが存在しない」と明示している）。フェードイン
だけ短時間かければよく、常時薄く鳴らす必要はない。

---

## 3. ギア鳴り（ギアホイン）

**優先度：条件付き。** §5 の注意を先に読むこと。

### 3.1 機構

> "The source of gear whine noise is a dynamic excitation at the loaded gear
> meshes caused by **transmission error (TE)**. The vibrations excited by the
> TE are transmitted through the gears and shafts to the main bearings, where
> they are coupled to the housing and produce acoustic radiation."

歯形誤差・たわみによる回転伝達の誤差が、噛み合いごとに周期的な力を生む。
**負荷（トルク）依存**で、TE は荷重で増える。

### 3.2 周波数構造

```
f_mesh = Z · n_shaft / 60        [Hz]
```

- `Z` = 歯数
- `n_shaft` = その軸の回転数 [rpm]

高調波（2·f_mesh, 3·f_mesh …）も出る。さらに

> "Because of frequency modulation, there are **sidebands around each harmonic
> of the mesh frequency**. A gear whine problem combined with gear misalignment
> will classically lead to modulation phenomena in the spectrum."

**側帯波の間隔は軸の回転周波数**（`n_shaft/60`）である。偏心・ミスアライン
メントが 1 回転周期の変調を与えるため。

### 3.3 実装に必要な諸元と、その出所

OSI には歯数もギア比も無い。**設定テーブルとして持つ必要がある。**

| 経路 | 軸回転数 | 常時噛み合いか |
|---|---|---|
| 変速段のギア対 | エンジン回転数（入力軸） | 選択段のみ |
| **ファイナルドライブ / デフ** | **車輪回転数** | **常時** |

**ファイナルドライブは常に噛み合っている**ので、こちらの方が実装価値が
高いかもしれない。車速から直接計算でき、`gear` 信号すら要らない。

```
n_wheel [rpm] = speed [m/s] / (2π·r_wheel) · 60
f_mesh_final  = Z_ring · n_wheel / 60
```

タイヤ半径 0.31 m、リングギア歯数 40 枚とすると 100 km/h で
`n_wheel ≈ 856 rpm`、`f_mesh ≈ 570 Hz`。可聴域のど真ん中で、
実車でも「ヒュー」として聞こえる帯域。

### 3.4 信号チェーン

```
f_mesh の正弦 + 2次・3次高調波（各々レベル可変）
  → 各成分に軸回転周波数の側帯波（AM 変調、変調度 5–15%）
  → 負荷依存のレベル（throttle で TE が増える）
  → ギアケース／車体の伝達関数を模す固定フォルマント
  → 定位: 前方下（FF なら足元前方）
```

側帯波は**わざと入れること**。純粋な正弦だけだと電子的になる。これは
§3.2 の文献記述どおりの物理でもある。

---

## 4. ブレーキ

**優先度：3 つの中では最も低い。** 実車でも常時鳴るものではなく、
出現が確率的だから。ただし「鳴くときは強烈に印象に残る」ので、
リアリティへの寄与は大きい。

### 4.1 周波数帯による分類

| 名称 | 周波数 | 条件 |
|---|---|---|
| **honk（ホンク）** | **400–500 Hz** | **極低速・低ブレーキ圧** |
| 低周波ブレーキ騒音 | < 1000 Hz | 一般 |
| **squeal（スキール）** | **1 kHz 〜 10 kHz 超** | 一般 |
| 高周波スキール | **4–16 kHz** | — |

出典（検索結果の要約、原典未取得）：*"Below 1000 Hz, we talk about
low-frequency brake noise, and above 1000 Hz, they are defined as
high-frequency brake noise or squeal. The term **honk** noise describes a
low-frequency brake noise from approximately **400 Hz to 500 Hz** which
arises at **extremely low speeds and low brake pressures**."*

**honk の条件（極低速・低圧）が具体的なので、実装で真っ先に使える。**
交差点で止まる直前の「ボーッ」がこれ。

### 4.2 機構 — モード連成不安定

> "Brake squeal is caused by **mode coupling instability**, where two or more
> structural modes of the brake system merge, leading to a sustained
> oscillatory response. Instabilities in a brake system arise from friction
> drawing the vibration modes to coalesce between brake disc and brake pads."

実装上の含意が 2 つある：

1. **鳴くか鳴かないかは離散的**（不安定になるかどうか）。連続的に音量が
   変わるのではなく、条件が揃うと**急に立ち上がって持続する**
2. **周波数はブレーキ系の構造モードで決まる**ので、速度や圧力ではほとんど
   動かない。**車速に依存しない固定周波数**が正しい

これは実装が楽になる方向の性質である。「速度に応じて周波数が変わる」
モデルにしてはいけない。

### 4.3 実装

```
状態機械:
  条件 = f(brake_pedal, speed, ランダム)
  不安定判定に成功 → 固定周波数の高Q共振が立ち上がる（数十ms）
                     → 持続 → 条件が外れたら減衰
  
  honk    : speed < 3 m/s かつ 0 < brake < 0.3  → 450 Hz 付近
  squeal  : speed < 15 m/s かつ brake > 0.2     → 2–8 kHz からランダムに1本

  ★ 確率的ゲート: 条件を満たしても毎回は鳴らない。
     鳴く確率を設定値（0.1–0.3 程度）で持つこと。
     毎回鳴くと極めて不自然になる
```

加えて**常時成分**として：

- **パッドの引きずり／ローター擦れ** — ブレーキ中の低レベル広帯域。
  `brake` と `speed` の積に比例。これは確率的ではなく常に鳴る
- **ABS 作動音** — 10–20 Hz の断続。ただし ABS 作動フラグが入力に無いので、
  `brake` が高く減速度が頭打ちになった状態から推定するしかない。第一版では
  見送ってよい

---

## 5. ★ 実装順序に関する重要な注意

**ギア鳴りとブレーキスキールは、どちらも強いトーン成分を追加する。**

[`engine-order-am-roughness-t3.md`](engine-order-am-roughness-t3.md) §4 で
指摘したとおり、「エンジンの合成音感」の最有力の未検証仮説は
**トナリティ（純音性）が高すぎること**である。まだ測定していない。

> **もしトナリティが主因だった場合、ギア鳴りの追加は問題を悪化させる。**

したがって推奨順序は：

1. **T3-a（トナリティ測定）** — [`engine-order-am-roughness-t3.md`](engine-order-am-roughness-t3.md) §7
2. **タイヤスキール** — 広帯域寄り（高Qバンドパスノイズ）でトナリティへの
   影響が小さく、効果が最も分かりやすい
3. **ブレーキ（honk / 引きずり）** — 出現頻度が低いので影響が限定的
4. **ギア鳴り** — トナリティの測定結果を見てから判断

---

## 6. 作業プロンプト

### 6.1 タイヤスキール（最優先）

```
docs/investigations/drivetrain-brake-tire-transients.md を読んでください。
§2 を実装します。

背景: 現状の合成音にはイベント音が一つも無く、すべて定常ノイズです。
タイヤスキールは (1) 誰でも一瞬で実車だと分かる識別音、(2) 入力（横加速度）
が既に scene::HostState に来ている、(3) 既存の road crate に自然に載る、
の 3 点で最も費用対効果が高い。

これは docs/investigations/road-noise-rolling-rubber-character.md の分類で
A3 (stick-slip) にあたり、未実装のまま残っていた機構です。

周波数構造は文献から確定しています（§2.2）:
- スリップ角が小さいと 500-1500 Hz に有意なピークは「存在しない」
  → 鳴かない条件では完全に無音でよい
- 1000 Hz 付近の振幅がスリップ角に「直接比例」する
- スリップ角 > 6 度で 2000 Hz と 3000 Hz にもピークが出る

スリップ角は入力に無いので、§2.3 の合成グリップ利用率で代理します:
  grip_utilization = sqrt(a_lat^2 + a_lon^2) / (mu * g)
  squeal_severity  = max(0, (grip_utilization - onset) / (1 - onset))
★ mu = 0.9、onset = 0.75 は推定値です。設定値として出し、コメントに
   推定である旨を明記すること。文献裏付けがあるのは周波数構造と
   スリップ角への線形性だけです。

実装:
- crates/road/ に載せる（タイヤの機構なので）
- 励振は crates/lfn/ の LFN テーブルを使う（白色ノイズを新規に作らない）
- 1000 / 2000 / 3000 Hz の並列バンドパス（Q 15-30）
- severity = 0 で完全無音。短いフェードインのみ
- ★ バンドパス中心周波数に低速ランダムウォーク（±5%、数 Hz レート）を
  入れること。定常な純音になると玩具っぽくなる。スティックスリップは
  本質的に非定常です
- 第一版は 4 輪共通で構わない（輪ごとの荷重が入力に無いため）

main.rs 側:
- scene::HostState の kinematics.acceleration は現在まったく使われて
  いません。これを road 経路に渡す配線を追加してください
- 制御レートから audio レートへの受け渡しは rpm_slot / throttle_slot と
  同じアトミックスロット方式で。急変時のジッパーノイズを避けるため
  平滑化を入れること

受け入れ条件:
- RT セーフ（確保はコンストラクタのみ）
- 単体テスト: severity=0 で完全無音、severity に対して 1kHz 帯の
  振幅が単調増加、severity > 0.6 で 2k/3k 帯が立ち上がること
- crates/app/src/bin/road_test.rs に横 G を掃引するモードを足して
  聴感確認できるようにすること
- MOSQITO でスキール中の S（シャープネス）が跳ね上がることを確認。
  跳ね上がるのが正常です（高域の狭帯域ピークなので）。
  ただし巡航時（severity=0）の値が変化していないことも確認すること
- CLI で on/off できること
```

### 6.2 ブレーキ

```
docs/investigations/drivetrain-brake-tire-transients.md の §4 を実装します。

★ 実装の肝は「鳴くか鳴かないかが離散的で、周波数が速度に依存しない」こと。
モード連成不安定という機構がそうさせています（§4.2）。速度に応じて
周波数が変わるモデルにしてはいけません。

3 つの成分:
1. honk  : speed < 3 m/s かつ 0 < brake < 0.3 → 450 Hz 付近の高Q共振
           （交差点で止まる直前の「ボーッ」）
2. squeal: speed < 15 m/s かつ brake > 0.2 → 2-8 kHz から1本ランダム選択
3. 引きずり: brake × speed に比例する低レベル広帯域（常時、確率的でない）

★ 確率的ゲート必須: 条件を満たしても毎回は鳴らないこと。鳴く確率を
設定値（0.1-0.3）で持つ。毎回鳴くと極めて不自然になります。
一度鳴き始めたら条件が外れるまで持続すること（不安定振動なので）。

入力の brake は scene::HostState::powertrain.brake に既に来ていますが
現在ログ出力にしか使われていません（main.rs:803）。配線を追加してください。

ABS 作動音は入力にフラグが無いので今回は見送り。コメントに残すこと。

受け入れ条件はタイヤスキールと同様。加えて:
- 確率的ゲートのシードを固定して再現性のあるテストが書けること
- 鳴き始め／鳴き終わりにクリックが出ないこと
```

### 6.3 ギア鳴り（トナリティ測定の後で判断）

```
docs/investigations/drivetrain-brake-tire-transients.md の §3 を実装します。

★ 着手前に §5 を読むこと。engine-order-am-roughness-t3.md §4 の
トナリティ測定（T3-a）の結果を確認してから判断してください。
トナリティが「合成音感」の主因だった場合、ギア鳴りの追加は
問題を悪化させます。

まず ファイナルドライブ／デフ から作ることを勧めます。理由:
- 常時噛み合っているので gear 信号すら不要、車速だけで決まる
- 100 km/h で f_mesh ≈ 570 Hz（タイヤ半径 0.31m、リングギア 40 枚）と
  可聴域のど真ん中で、実車でも「ヒュー」として聞こえる

  n_wheel [rpm] = speed / (2π·r_wheel) · 60
  f_mesh        = Z_ring · n_wheel / 60

★ 側帯波を必ず入れること（§3.2）。軸回転周波数間隔の AM 変調、
変調度 5-15%。偏心・ミスアラインメントによる実際の物理であり、
これが無いと電子的な純音になります。

歯数・ギア比は OSI に無いので設定テーブルとして持つこと。
変速段側のギア鳴りは第二版。gear 信号（現在ログのみ）の配線が要ります。

受け入れ条件:
- ★ MOSQITO の tone_to_noise_ecma / prominence_ratio_ecma で、
  追加前後の mix のトナリティを比較して報告すること。
  T3-a で得た閾値を超えるなら、レベルを下げるか見送る判断をすること
- 他はタイヤスキールと同様
```

---

## 付録. 参考文献

本ドキュメントの根拠は**大半が検索結果の要約による二次情報**である。
原典 PDF を取得できたものは以下のとおり少ない。実装時に数値を詰める段階で
裏取りが必要になる可能性がある。

原典を取得したもの：

- なし（下記いずれも原典 PDF の取得に失敗、または有償）

二次情報として使ったもの（検索結果の要約）：

- タイヤスキールの 500–1500 Hz 帯、1000 Hz 振幅とスリップ角の線形関係、
  6° 超で 2000/3000 Hz にピーク — 特許文献および
  "Tire Braking/Cornering Noise Analysis: Stick/Slip Mechanism" の要約から
- ブレーキ騒音の帯域分類（honk 400–500 Hz、低周波 <1 kHz、
  スキール 1–16 kHz）、モード連成不安定 — ScienceDirect Topics
  "Brake Squeal" / "Squeal Noise" の要約から
- ギアホインの TE 起源、噛み合い周波数、側帯波構造 —
  Hindawi *Shock and Vibration* 2020 の survey および Siemens の
  技術資料の要約から。**いずれも PDF 取得に失敗**（HTML が返る）

取得に失敗した原典（再挑戦の価値あり）：

- Hindawi, "Classifying, Predicting, and Reducing Strategies of the Mesh
  Excitations of Gear Whine Noise: A Survey", *Shock and Vibration* 2020,
  9834939 — オープンアクセスのはずだが `downloads.hindawi.com` が HTML を返す
- Siemens, "Transmission error: the metric for gearbox NVH quality"
- MDPI *Acoustics* 7(4), 61, "Bifurcation in Stick–Slip-Induced Low-Frequency
  Brake Noises" — MDPI は 403
