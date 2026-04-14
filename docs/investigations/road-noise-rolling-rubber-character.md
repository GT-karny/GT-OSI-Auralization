# 路面ノイズに「ゴムが転がる」感を足す — 機構論と対策候補

Phase 9 + cabin TL 追加後の `RoadNoiseConfig::compact_car()` プリセットに対する
ユーザーフィードバック：

> ロードノイズはもっとタイヤのゴムが転がる感が欲しい。そこら辺はなにか
> 文献とか無いの？

本ドキュメントはタイヤ/路面騒音の発生機構を文献ベースで整理し、「転がる感」の
知覚がどの機構に対応するのかを同定した上で、現在の `road` 合成に何が欠けて
いるのかを診断し、優先度順の対策候補を提示する。実装は含まない — どれを
採用するかはユーザーに委ねる。

## 1. タイヤ/路面騒音の発生機構 — 文献マップ

タイヤ/路面騒音は単一のメカニズムではなく、**10 近い独立した発生機構の重畳**
として理解されているというのが 1970 年代以降の研究者の共通認識である。最も
網羅的な分類は Sandberg & Ejsmont (2002) の専門書で、これがこの分野の事実上の
canon。同書は機構を (A) 構造振動起源、(B) 空気流動起源、(C) 音響増幅に大別し、
それぞれ以下のサブ機構を列挙している：

### (A) 構造振動起源 — 「ラバーの固体接触音」

| # | 機構 | 支配帯域 | 物理 |
|---|---|---|---|
| A1 | **Tread block impact** — トレッドブロックが路面を打撃 | 300–1500 Hz | 個々のトレッドブロックが接地パッチに入るとき弾性衝撃。打撃率 = 車速 / トレッドピッチ長 |
| A2 | **Road impact** — 路面アスペリティがトレッドを打撃 | 100–800 Hz | 路面側の凹凸がトレッドを叩く。粗い舗装で優勢 |
| A3 | **Stick-slip** — 接地面での接線方向粘着–滑り振動 | 500–2000 Hz | ゴムの摩擦周期振動 |
| A4 | **Stick-snap** — 剥離瞬間の急放出 | 500–3000 Hz | ブロック後端がリリースされる瞬間の高周波パルス |
| A5 | **Sidewall radial modes** — サイドウォール構造振動 | 80–400 Hz | トレッド衝撃で励起される低次モード |

### (B) 空気流動起源 — 「シュー / ヒス」

| # | 機構 | 支配帯域 | 物理 |
|---|---|---|---|
| B1 | **Air pumping** — トレッド溝内の空気圧縮/放出 | 1–3 kHz | 接地パッチ進入時に空気が押し出され、離脱時に吸入される |
| B2 | **Helmholtz resonance** — トレッド穴のヘルムホルツ共鳴 | 1–2 kHz | 溝形状が小キャビティとして共鳴 |
| B3 | **Air turbulence** — タイヤ周囲の乱流放射 | 広帯域 1–5 kHz | 高速で支配的 |

### (C) 音響増幅

| # | 機構 | 支配帯域 | 物理 |
|---|---|---|---|
| C1 | **Horn effect** — タイヤ/路面間のくさび状空間による増幅 | 700–2000 Hz | くさび形状が音響ホーンとして作用。Graf et al. (2002) の JSV 論文で最大 **+20 dB** の増幅が実測されている |
| C2 | **Tire cavity resonance** — トーラス内部の定在波 | 200–240 Hz | タイヤ内部空気の周方向モード。一次ピークはほぼ車両に依存せず 215–235 Hz |
| C3 | **Pipe resonance** — トレッド溝のパイプ共鳴 | 1.5–3 kHz | 溝を開管として扱ったモード |

### 主要文献

- **Sandberg, U. & Ejsmont, J.A. (2002). _Tyre/Road Noise Reference Book_**, INFORMEX, Kisa, Sweden. — 分野の canon。上記分類と各機構の定式化を網羅している。
- **Hayden, R.E. (1971). "Roadside noise from the interaction of a rolling tire with the road surface"**, Purdue Noise Conference Proceedings. — Tread impact の最初の定量化。打撃率 × 平均衝撃エネルギー × タイヤ放射効率の三項モデル。
- **Heckl, M. (1986). "Tyre noise generation"**, _Wear_ 113, 157–170. — 振動起源と空気起源を系統的に分離した古典。
- **Ronneberger, D. (1982). "Towards a quantitative prediction of tyre/road noise"**, INTER-NOISE. — Horn effect の発見論文。
- **Graf, R.A.G., Kuo, C.-Y., Dowling, A.P., Graham, W.R. (2002). "On the horn effect of a tyre/road interface — Part I: Experiment and computation"**, _Journal of Sound and Vibration_ 256(3), 417–431. — 2D BEM と実測で horn effect が 1–2 kHz で +15〜+20 dB あることを示した決定打。
- **Iwao, K. & Yamazaki, I. (1996). "A study on the mechanism of tire/road noise"**, _JSAE Review_ 17, 139–144. — 乗用車側からの機構レビュー。
- **Andersson, P.B.U. & Kropp, W. (2008). "Time domain contact model for tyre/road interaction including nonlinear contact stiffness due to small-scale roughness"**, _Journal of Sound and Vibration_ 318(1–2), 296–312. — 時間領域接触モデル。個々のブロック衝撃を直接シミュレートしており、「粒状感」の発生を微視的に説明できる唯一の文献。
- **Kropp, W., Sabiniarz, P., Brick, H., Beckenbauer, T. (2012). "On the sound radiation of a rolling tyre"**, _Journal of Sound and Vibration_ 331, 1789–1805. — 接触モデルと放射モデルの連成。
- **Li, T. (2018). "Literature review of tire-pavement interaction noise and reduction approaches"**, _Journal of Vibroengineering_ 20(6), 2424–2452. — 最新のサーベイ。

## 2. 「ゴムが転がる感」は文献上の何に対応するか

ユーザーが求める「ゴムが転がる」「ラバーが路面を踏みしめる」という感覚は、
上記分類のどれに対応するのか。Sandberg & Ejsmont の心理音響章と Andersson &
Kropp (2008) の時間領域シミュレーションを突き合わせると、**A1 Tread block
impact の粒状時間構造**に一意に帰着する。

具体的には次の 3 点が揃うと「ゴムが転がる」と知覚される：

### 2-1. ブロック打撃率の速度依存

典型的な乗用車用タイヤのトレッドピッチ長は **25–35 mm** (Sandberg 表 4.2, 一般
の夏タイヤ)。車速 `v [m/s]` とピッチ長 `L_p [m]` からブロック打撃率は：

```
f_impact = v / L_p
```

60 km/h (16.67 m/s) で `L_p = 0.030 m` なら **555 Hz**、
30 km/h なら 278 Hz、100 km/h なら 926 Hz。

この周波数は車速に線形追従する ("rolling pitch" と呼ばれる)。リスナーは無意識に
**音程が速度とともに上がるかどうか**で「転がっている」か「こすれている」かを
判別する。Genuit (2018) の車両サウンド研究は「rolling character」を「低〜中域の
スペクトルピークが `v` に比例して上昇する成分の有無」と操作定義している。

### 2-2. ピッチランダマイゼーションによる帯域化

実タイヤは同じピッチ長を周方向に並べると鋭いトナール (単一ピーク) になり、
ブランド固有の "whine" が出るため、メーカーは **5〜8 種類の異なるブロック
長を擬似乱数列**で配置する (Sandberg §4.4, "pitch sequence optimization")。
これにより打撃音のスペクトルは `f_impact` 周辺の数百 Hz の帯域に拡散し、
**粒状のブロードバンド**になる。

知覚的には「粒が見える」「ざらつき」「roughness」という属性に対応し、Zwicker
の roughness (asper) で 2–8 Hz のゆっくりした振幅変動成分として測れる。本
プロジェクトの `road` 合成にはこの粒状性が完全に欠けている。

### 2-3. 個々の打撃のパルス形状

Andersson & Kropp (2008) の時間領域接触シミュレーションは、一回のブロック
接地は **1–2 ms の急峻な立ち上がり + 5–20 ms の減衰リング**という形状を
持つことを示している。立ち上がりは弾性衝撃そのもの (広帯域 200–2000 Hz)、
減衰リングはタイヤの第 1 次ラジアルモード (≈200–500 Hz) が励起されて鳴る
ものである。

60 km/h では打撃周期 1.8 ms < 5–20 ms ring time なので、**隣接するリングが
重なって擬似的に定常音**になる — ここでユーザーが現在聴いている「ホワーッ」
という鳴り方に近い。ただし速度が落ちると (30 km/h, 打撃周期 3.6 ms) リングの
隙間が露出し始め、**個々の粒が聴こえる「ぺたぺた感」**が出る。つまり速度
依存的に粒状性が露出する — これこそが "rolling rubber" の本体である。

## 3. 現在の `road` 合成の診断

[crates/road/src/lib.rs:185](../../crates/road/src/lib.rs#L185) の
`RoadNoiseConfig::compact_car()` は以下の 3 ボイスを並列加算している：

1. **Brown-noise rumble** — 白色ノイズを漏れ積分 → −6 dB/oct の低域傾斜。
   これは機構分類で言えば A5 (サイドウォール radial modes) の低域裾に近い
   ものの、**時間構造を持たない定常フィルタ済みノイズ**にすぎない。
2. **Tire cavity BPF** — 220 Hz, Q=6 の bandpass on white noise。機構 C2 の
   静的な tonal 成分として妥当。
3. **"Tread band" BPF** — 900 Hz, Q=2.5 の bandpass on white noise。名前は
   A1 Tread impact だが **実装は BPF on 白色ノイズ**であり、A1 の本質である
   「打撃率の速度依存」「ピッチランダム性」「個々のパルス形状」のすべてが
   欠落している。これでは単なる色付きヒスである。

つまり現プリセットは A1 Tread impact と A5 Sidewall vibration をスペクトル
形状でしか捉えておらず、**時間領域のブロック構造を一切シミュレートしていない**。
ここが「ゴムが転がる感」が出ない直接の原因である。

追加で欠けている機構：

- **A2 Road impact** (粗い舗装の凹凸によるトレッド打撃) — 粗面感の源
- **A3 Stick-slip / A4 Stick-snap** — 乾燥路面の「キュッ」とした高域成分
- **B1 Air pumping** — 1–3 kHz の「シュー」成分 (cabin TL 越しにわずかに残る)
- **C1 Horn effect** — タイヤ近傍での 1–2 kHz 増幅 (現行の `cabin_tl_cutoff_hz: 500` が
  削ってしまっている。horn effect は cabin 透過損失と独立に効くべき)

## 4. 対策候補 — 優先度順

影響度と実装コストで重み付けした対策を、上から順に採用を検討すべき候補として
並べる。**(★) 印は「転がる感」に直接寄与する最優先項目**。

### 4-1. ★ Tread block impact pulse train ボイスの追加

**これが本命**。現在の "tread band" BPF を破棄し、以下の時間領域生成器に置換する：

```
sample 毎に:
  phase += (v / L_p) * inv_sr   # 打撃位相 ∈ [0, 1)
  if phase wraps:
    # ピッチシーケンスから次のブロック長を選ぶ (5-8 種の擬似乱数列)
    # 振幅を ±30% ランダマイズ (Sandberg §4.5)
    # タイミングジッタ ±5% (製造公差 + 路面不均一)
    emit_impact(amp, jitter)

emit_impact は 1-pole 減衰 IIR (τ ≈ 1 ms) にインパルスを打ち込むか、
BPF 共振器 (300–500 Hz, Q=5–8) を ping するだけで良い。
```

文献パラメータ (Sandberg 表 4.2, Hayden 1971, Andersson & Kropp 2008):
- トレッドピッチ長 `L_p`: 乗用車夏タイヤ 0.025–0.035 m
- ピッチシーケンス: 5–8 本の長さを擬似乱数配置 (実装簡略化なら ±15% の一様
  乱数でも可)
- 一回の打撃エネルギー: ±30% の振幅分散 (ブロック間の個体差 + 接地圧変動)
- パルス時定数 `τ_impact`: 0.5–1.5 ms (弾性衝撃のラウドネス立ち上がり)
- リング周波数: 250–450 Hz (タイヤ radial mode 第 1 次、サイズと空気圧に依存)
- リング減衰 (Q): 5–10 (乗用車タイヤ)

**期待される知覚効果**：
- 速度が上がると音程 (打撃率) が上がる rolling character が出る
- 低速では個々の粒が聴こえる「ぺたぺた感」が出る
- 高速では定常ノイズ化するが、ランダムピッチ由来の 2–10 Hz roughness が残る

### 4-2. Road impact (粗面性) ボイスの追加

Hayden 1971 と Sandberg §5.2 によれば、粗い舗装の A2 road impact は road-block
sequence とは独立に、**路面アスペリティ周波数 ≈ v × k_roughness** に比例する
成分を生む (k_roughness は舗装粒度に応じて 50–200 m⁻¹)。60 km/h, 粒度 100 m⁻¹ で
1.7 kHz 付近のブロードバンド。cabin TL で大きく削られるので、削られた後で
audible な 300–800 Hz の裾だけ残る。

実装は「白色ノイズ → 広帯域 BPF (500 Hz 中心, Q=1) → 速度比例ゲイン」でも
十分それっぽくなる。優先度は中。

### 4-3. Horn effect のハイブリッド補正

Graf et al. (2002) の horn effect は 1–2 kHz で +15〜20 dB の増幅を与えるが、
**これはタイヤ/路面の幾何が作る音響増幅であり、cabin 透過損失よりも前段で
効いている**。つまり cabin TL の外側に horn effect を置けば、tread impact に
1–2 kHz のピークを加えつつ cabin TL の 500 Hz LP で適切に削られる、という
物理的に正しい信号経路になる。

実装案：tread impact pulse を BPF 共振器 (1500 Hz, Q=1.5, +6 dB peak) に
通してから cabin TL へ。horn effect の空間増幅 +20 dB をまるごと入れると
cabin TL 越しでもまだ聴こえすぎるので、+6 dB 程度に控える。優先度は中。

### 4-4. 高速時の air pumping hiss

Sandberg §6.1, Heckl 1986。現在の cabin TL (500 Hz) が抑えてしまっているが、
本来 air pumping は 1.5–3 kHz に固有の「シュー」を持つ。cabin TL の外側で
bandpass white 1500–3000 Hz, 速度の 2 乗ゲイン (v² スケーリングは乱流の
古典) を入れ、cabin TL 越しに薄く聴こえる程度で混ぜる。優先度は低 — 「転がる
感」には直接寄与しないので 4-1 を先にやってから検討。

### 4-5. Tire rotation rate AM (極低周波変調)

実タイヤはわずかな out-of-round と接地圧変動により、タイヤ回転周期での
振幅変調を持つ。60 km/h, タイヤ外径 0.6 m でタイヤ周長 ≈ 1.88 m → 回転率
≈ 8.9 Hz。8–10 Hz 帯の AM は roughness として聴こえる。

実装は 4-1 の pulse train 出力に `1.0 + 0.05 * sin(2π * f_rot * t)` を掛ける
だけ。優先度は最低 — 4-1 のランダム振幅でほぼ同じ roughness が出るので
冗長。

## 5. 採用判断の論点

- **4-1 は必須**。これ以外は 4-1 の土台があって初めて意味を持つ。
- **4-3 Horn effect** は 4-1 と同時にやると筋が良い (信号経路として一緒に組み込む)。
- **4-2 Road impact** は「路面の粗さ感」が次に欲しくなったら追加する程度で良い。
- **4-4, 4-5** は付加的な "salt"。必須ではない。

4-1 を実装する場合に決めておくべきこと：

1. ピッチシーケンスを **静的配列** (5–8 要素) にするか、**RNG で毎回生成**するか。
   静的配列の方がタイヤ個体のキャラクターが出る (同じタイヤの同じ場所が毎回
   通る)。RNG は実装が軽い。Sandberg §4.4 は実タイヤは静的配列を推奨している。

2. パルス整形を **単一 1-pole 減衰** にするか、**ラジアルモード共振器** (BPF)
   にするか。後者の方が物理的だが、共振周波数 (250–450 Hz) を preset に
   露出することになる。

3. cabin TL の前後どちらに置くか。前に置けば horn effect と一緒に 500 Hz LP で
   削られる (より物理的、現実の cabin 音に近い)。後ろに置けば pulse の高域が
   生で聴こえて粒感が強調される (誇張気味、ゲーム / シミュレータ的)。

実装作業に入るかどうかはユーザー次第。上記のうちどの組合せで進めるか、
Sandberg & Ejsmont や Andersson & Kropp の元論文に先に目を通しておきたいか、
どちらでも対応できる。
