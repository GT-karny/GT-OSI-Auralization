# 設計ドキュメント — OSI Acoustic Scene Simulator

## 1. 概要

ASAM OSI (Open Simulation Interface) v3.7.0 の `GroundTruth` と `HostVehicleData` を gRPC のサーバーストリーミング RPC で受信し、受信した車両状態・環境情報からリアルタイムに車内音響シーンを合成するクライアントアプリケーション。

ドライバー着座位置を原点とした音響空間を再構築し、エンジン／モーター音、4輪のロードノイズ、風切り音、他車・環境音を物理インスパイアな合成モデルで生成、最終段でヘッドホン向けバイノーラル (HRTF) または 8.1ch 等のスピーカー向け VBAP に空間化して出力する。

## 2. ゴール / 非ゴール

### ゴール

- OSI の実データ駆動で、車内で聴いているような音響体験をリアルタイム再現する
- ICE (NA / 過給)・EV・車種を差し替え可能な抽象化を持つ
- 加算合成・物理インスパイアな音源モデルで "ゲーム音っぽさ" を避ける
- ヘッドホン／マルチchスピーカーを同じ抽象で切替可能にする
- オーディオコールバックのドロップアウトが発生しないRTセーフ設計

### 非ゴール（当面）

- gRPC サーバー側（esmini ラッパー等）の実装。本リポジトリはクライアント専業
- 車外視点での音響シミュレーション（バイスタンダー視点）
- 振動（触覚）フィードバック
- プラグイン (VST / AU / CLAP) 化

## 3. アーキテクチャ

### 3.1 高レベルデータフロー

```
┌─────────────────┐         ┌──────────────────┐         ┌───────────────┐
│  esmini / 他    │         │ osi-client       │         │ scene         │
│  (別プロセス,   │ gRPC    │  GroundTruthSvc  │  mpsc   │  HostState    │
│   別マシンでも  │────────▶│  HostVehicleSvc  │────────▶│  正規化・補間  │
│   よい)         │         │  (tonic async)   │         │               │
└─────────────────┘         └──────────────────┘         └──────┬────────┘
                                                                │
                                                                ▼ ParameterUpdate
                                                      ┌────────────────────┐
                                                      │ audio-engine (RT)  │
                                                      │  ┌──────────────┐  │
                                                      │  │ powertrain   │  │
                                                      │  ├──────────────┤  │
                                                      │  │ road noise×4 │  │
                                                      │  ├──────────────┤  │
                                                      │  │ wind         │  │
                                                      │  ├──────────────┤  │
                                                      │  │ other vehs   │  │
                                                      │  └──────┬───────┘  │
                                                      │         ▼          │
                                                      │  ┌──────────────┐  │
                                                      │  │ cabin        │  │
                                                      │  │ (EQ + FDN)   │  │
                                                      │  └──────┬───────┘  │
                                                      │         ▼          │
                                                      │  ┌──────────────┐  │
                                                      │  │ spatializer  │  │
                                                      │  │  Binaural /  │  │
                                                      │  │  VBAP        │  │
                                                      │  └──────┬───────┘  │
                                                      └─────────┼──────────┘
                                                                ▼
                                                           cpal output
                                                       (headphone / 8.1ch)
```

### 3.2 クレート構成（ワークスペース）

| クレート | 役割 | 状態 |
|---|---|---|
| `osi-client` | gRPC クライアント＆サーバースタブ、OSI protoバインディング、ストリーム受信 | Phase 1 完了（統合テスト付き） |
| `scene` | OSI → 正規化 `HostState` / `Kinematics` / `Powertrain`、ego heuristic、時刻同期 | Phase 2 完了（5 unit tests） |
| `dsp-core` | 汎用 DSP プリミティブ（オシレータ、IIR/FIR、FFT畳込み、ノイズ） | 未着手 |
| `powertrain` | ICE/EV 音源モデル、`IceConfig`、`IceAdditiveSynth`（harmonic stack + exhaust comb/formants + intake/mech noise） | Phase 5 完了（I4 プリセット） |
| `road` | タイヤ／ロードノイズ音源、`RoadNoiseConfig`、`RoadNoiseSource`（ブラウン backbone + 220 Hz cavity + 900 Hz tread） | Phase 9 完了（compact_car プリセット、チューニング余地あり） |
| `wind` | 空力由来の風切り音、`WindNoiseConfig`、`WindNoiseSource`（Voss/Kellet pink + Strouhal LPF sweep + Curle `V^3` 振幅則） | Phase 10 完了（compact_car プリセット） |
| `cabin` | キャビン伝達関数、FDN残響、構造伝搬ミックス | Phase 7 完了（compact_car プリセット） |
| `spatializer` | `trait Spatializer` ＋ バイノーラル (HRTF) / VBAP 実装 | Phase 8a 完了（合成 HRTF）、8b で HUTUBS 実装予定 |
| `audio-engine` | cpal 駆動、RTスレッド、パラメータ補間、音源オーケストレーション | Phase 3 スケルトン（sine tone 出力） |
| `app` | main バイナリ (`osi-acoustic`)、CLI、（後期）egui GUI | Phase 6 完了（OSI 駆動エンジン音） |

### 3.3 スレッディングモデル

```
┌─────────────────┐    ┌──────────────────┐    ┌─────────────────────┐
│ tokio runtime   │    │ control loop     │    │ audio callback      │
│ (tonic async)   │    │ (~200 Hz)        │    │ (RTスレッド)         │
│                 │    │                  │    │                     │
│ StreamGT        │──▶│ latest OSI pull  │──▶│ 48kHz / buf=256     │
│ StreamHV        │ mpsc │ HostState update │ rtrb│ alloc/lock 禁止   │
│ 2 並行タスク     │    │ ParameterUpdate  │ SPSC│ 補間→合成→空間化  │
└─────────────────┘    └──────────────────┘    └─────────┬───────────┘
                                                         ▼
                                                     cpal output
```

- **tokio タスク** ×2: `StreamGroundTruth` と `StreamHostVehicleData` を並行購読、mpsc で control loop に流す
- **control loop** (~200 Hz): 最新 OSI をpull、`HostState` / `WorldState` を更新、`ParameterUpdate` をロックフリーキュー (`rtrb`) 経由で RT スレッドへ投入
- **audio callback (RT)**: alloc・lock・syscall・ログ出力を禁止。ringbuf からパラメータを取り出し→補間→音源合成→空間化→出力バッファ書き込みのみ

この分離により「gRPC が詰まっても音は途切れない／音がドロップしてもシーン更新は続く」を担保する。

### 3.4 主要 trait（抽象化の核）

```rust
pub trait SoundSource: Send {
    fn render(&mut self, state: &HostState, out: &mut [f32], sr: f32);
    fn position(&self) -> SourcePosition;  // ドライバー基準のローカル座標
}

pub trait Spatializer: Send {
    fn process(&mut self, srcs: &[RenderedSource], out: &mut [f32]);
    fn channel_count(&self) -> usize;
}
// impl: BinauralHrtf, Vbap(SpeakerLayout)

pub trait PowertrainModel: Send {
    fn tick(&mut self, state: &HostState, out: &mut [f32], sr: f32);
}
// impl: IceAdditiveSynth, EvMotorSynth
```

## 4. 音響 DSP 設計

### 4.1 ICE エンジン音 — 点火パルスベース加算合成

純粋なサイン波スタックではなく、**点火パルス列 → 燃焼パルス整形 → 排気管共鳴** のチェーンで生成する。これにより気筒数・バンク角・点火順序を物理パラメータとして表現でき、V8 クロスプレーンの "ドロドロ" や フラットプレーン V8 の甲高さ、フラット4のビート感が自動的に再現される。

```
┌────────────────┐   ┌────────────────┐   ┌────────────────┐
│ クランク角積分 │──▶│ 点火イベント   │──▶│ 燃焼パルス整形 │
│ (RPM→ω積分)    │   │ (気筒順+位相)  │   │ (減衰正弦/FIR) │
└────────────────┘   └────────────────┘   └────────┬───────┘
                                                    ▼
                                           ┌────────────────┐
                                           │ 排気管共鳴     │
                                           │ (並列BP+コム)  │
                                           └────────┬───────┘
                                                    ▼
                                          +吸気ノイズ +メカノイズ
                                          +微小RPMジッタ
```

**`PowertrainConfig` パラメータ（抜粋）**

```rust
pub struct PowertrainConfig {
    pub kind: PowertrainKind,  // ICE | EV
    // ICE
    pub cylinders: u8,
    pub firing_order: Vec<u8>,
    pub bank_angle_deg: f32,    // 0:直, 90:V8, 180:フラット
    pub cross_plane: bool,
    pub exhaust_length_m: f32,
    pub harmonic_profile: Vec<f32>,
    pub idle_rpm: u32,
    pub redline_rpm: u32,
    // EV
    pub pole_pairs: u8,
    pub pwm_carrier_hz: f32,
}
```

プリセット: `I4_NA`, `I6_NA`, `V6`, `V8_CROSSPLANE`, `V8_FLATPLANE`, `FLAT6`, `EV_4POLE` 他。TOML で記述し実行時切替。

### 4.2 EV モーター音

- モーター極対数 × 回転数 → 基本周波数（ポール通過周波数）
- インバーター PWM キャリア（5–20 kHz）のサイドバンド生成 → 特徴的な "ヒューン" 音
- リダクションギア音（高次のサイン＋ノイズ変調）

### 4.3 ロードノイズ

- **4 輪独立** の音源。各輪位置にドライバー基準座標で配置
- 速度依存のフィルタードノイズ（ブラウン／ピンク）
- **タイヤキャビティ共鳴**: ~220 Hz 付近のナローQピーク（車種・タイヤサイズで可変）
- 路面タイプ依存のスペクトル整形（アスファルト／コンクリート／荒面／ウェット）
- OSI の `HostVehicleData.vehicle_wheels[*].rotation_rate` からスリップ率を推定し、スキール音をモジュレート（応用）

### 4.4 風切り音

- 速度² でレベル増（空気力学）
- 速度上昇でスペクトル重心が高域へ
- 低域のバフェッティング（境界層剥離由来の揺らぎ）
- A ピラー／ミラー付近から発生する複数音源として扱う

### 4.5 キャビン伝達関数

車内は残響ではなく「フィルタ＋短い早期反射」が支配的。

- **パラメトリック EQ**: 50–200 Hz 盛り（こもり）、500 Hz–1 kHz ディップ、4 kHz 以上ロールオフ
- **短残響 FDN**: RT60 ~0.1 秒の Feedback Delay Network（8 ライン程度）
- **構造伝搬ミックス**: エンジン低域の一部を HRTF をバイパスして LPF 経由で加算（"全方向から来る" 感）

### 4.6 空間化

#### バイノーラル（ヘッドホン）

- SOFA 形式 HRIR をロード（MIT KEMAR 等）
- Partitioned convolution（FFT ブロック畳込み）で per-source に適用
- ±2° のマイクロジッタを乗せて「頭に張り付く感」を回避
- 初期実装は正面固定、後で音源方位に応じた動的選択

#### マルチチャンネル（スピーカー）

- **VBAP (Vector-Based Amplitude Panning)** を自前実装
- 任意のスピーカー配置 (7.1 / 8.1 / 独自) に対応
- ユーザーが所有するハードウェアに合わせて後期フェーズで検証

`trait Spatializer` により動的切替可能。

## 5. OSI 統合

### 5.1 vendoring

- `third_party/osi/` に OSI v3.7.0 を vendored（`open-simulation-interface` リポジトリ `v3.7.0` タグ）
- proto ファイルは `third_party/osi/osi3/*.proto` に再配置
- 内部 import を `import "osi3/..."` 形式にリライト（ユーザーサービス proto のスタイルに合わせて統一）
- `osi_version.proto.in` を `VERSION` ファイルの値 (`3.7.0`) で展開して `osi3/osi_version.proto` を生成

### 5.2 サービス定義

`proto/` 配下にユーザー定義の gRPC サーバーストリーミング RPC が 2 つ:

```proto
service GroundTruthService {
    rpc StreamGroundTruth(google.protobuf.Empty) returns (stream osi3.GroundTruth);
}

service HostVehicleDataService {
    rpc StreamHostVehicleData(google.protobuf.Empty) returns (stream osi3.HostVehicleData);
}
```

### 5.3 ビルド時生成

- `tonic-build 0.12` が `prost-build` 経由で Rust コード生成
- `protoc` は `protoc-bin-vendored` crate が build.rs でバイナリパスを解決、システムインストール不要
- include path: `proto/` と `third_party/osi/`
- 生成物は `osi_client::osi3::*`（OSI メッセージ群）と `osi_client::osi::server::*`（サービスクライアント）

### 5.4 音源駆動に使う主要フィールド

**`HostVehicleData`**

| フィールド | 用途 |
|---|---|
| `vehicle_powertrain.engine_rpm` | ICE エンジン音の基本周波数 |
| `vehicle_powertrain.gear_transmission` | ギアレシオ推定（速度との整合） |
| `vehicle_powertrain.pedal_position_acceleration` | 負荷・ON/OFF throttle 判定 |
| `vehicle_powertrain.pedal_position_brake` | エンブレ／減速音 |
| `vehicle_wheels[i].rotation_rate` | 4 輪ロードノイズのモジュレーション |
| `vehicle_brake_system.*` | ブレーキ鳴き、ABS鳴動 |
| `vehicle_motion.velocity` | 風切り音、速度依存ノイズ |
| `vehicle_motion.acceleration` | ブースト音、加速時のスペクトル変化 |

**`GroundTruth`**

| フィールド | 用途 |
|---|---|
| `moving_object[]` (ego 以外) | 他車音源の空間配置 |
| `environment.precipitation` | 雨天時のロードノイズ変化 |
| `environment.ambient_illumination` | （参考、音源には未使用） |
| `lane_boundary[].classification.type` | 路面タイプ推定（応用） |

## 6. 技術スタック

| 用途 | クレート | 備考 |
|---|---|---|
| gRPC | `tonic 0.12` + `tonic-build` | tokio ベース async |
| Protobuf | `prost 0.13` + `prost-types` | well-known types 含む |
| Protoc 供給 | `protoc-bin-vendored 3` | build-dependency |
| async ランタイム | `tokio 1` | rt-multi-thread |
| 音声 I/O | `cpal`（予定） | WASAPI/ALSA/CoreAudio |
| ロックフリーキュー | `rtrb`（予定） | SPSC、RT-safe |
| FFT | `realfft` + `rustfft`（予定） | partitioned convolution |
| 数値 | `nalgebra`（予定） | VBAP の幾何計算 |
| SOFA 読込 | `netcdf`（予定） | HRIR ファイル読込 |
| 設定 | `serde` + `toml`（予定） | プリセット定義 |
| ロギング | `tracing` + `tracing-subscriber` | RTスレッド外のみ |
| GUI（後期） | `egui` + `eframe`（予定） | シーン鳥瞰図・計器 |

## 7. フェーズ計画

| # | フェーズ | 目的 / 成果物 |
|---|---|---|
| **0** | 足回り | ✅ Cargo ワークスペース、OSI vendoring、tonic-build 疎通、`cargo check` 緑 |
| **1** | OSI 受信 | ✅ `app` バイナリ (`osi-acoustic`) で両 gRPC ストリームに並行接続、先頭 N フレームを `tracing` ダンプ、`cargo test -p osi-client` 用のインプロセスモックサーバー統合テスト付き |
| **2** | Scene 正規化 | ✅ `scene` crate、`HostState` / `Kinematics` / `Powertrain`、`update_from_ground_truth` / `update_from_host_vehicle`、ego 識別ヒューリスティック（`host_vehicle_id.value` 優先、未設定時は `id.value` が唯一 unset の moving_object を ego と判定）、`stream_skew_seconds` で GT/HV タイムスタンプ差を提供。5 unit tests、実 esmini 接続で検証済 |
| **3** | cpal 疎通 | ✅ `audio-engine` crate、`AudioEngine::start_sine`、`audio_test` バイナリで既定デバイスに対し f32 ストリームを開き 440 Hz サインを再生。`build_output_stream` の error callback 経由で stream error を `tracing::warn` + atomic counter にカウント、callback 件数・フレーム数・観測バッファ長を `AudioEngine` 側から polling 可能 |
| **4** | 点火パルス合成 | ✅ `powertrain` crate、`IceAdditiveSynth` は点火周波数 `f_fire = cylinders × rpm / 120` を位相累算し、その上に harmonic stack（amplitude 配列で各倍音を指定）を積んで生成。低域グリッド用に 1-pole LP 白色ノイズを少量ミックス、`tanh` で soft-clip 後に出力ゲイン。I4 プリセットで idle(800)→redline(7000) スイープを実機で確認、cargo test 5 本緑 |
| **5** | 排気管共鳴＋吸気＋メカノイズ | ✅ `powertrain` に RBJ biquad (LP/HP/BP) と feedback comb を追加。エンジンチェーンは `harmonic_stack → feedback_comb (exhaust_fundamental_hz から delay 計算、feedback 0.72) → 並列 BP formants → dry/wet mix` + 正規化 RPM でレベル変調される LP 吸気ノイズ + HP メカノイズ、最後に `tanh` soft-clip と output gain。I4 プリセットで音の違いを実機確認、cargo test 6 本緑（exhaust_chain_meaningfully_changes_output 含む） |
| **6** | OSI→音源駆動 | ✅ `osi-acoustic` バイナリは Phase 2 の `SceneState.host().powertrain.rpm` を取り出し、`Arc<AtomicU32>` (f32 bitcast) を control スレッドから audio スレッドに貼って per-sample LP 平滑（20 ms tau）の上で `IceAdditiveSynth::tick` に流す。RPM 欠損時は最後の target を保持、`--no-audio` でヘッドレスモード、`--idle-rpm` / `--smoothing-tau-ms` / `--log-every` を追加 |
| **7** | キャビン伝達関数 | ✅ `cabin` crate、`CabinFilter` は parametric EQ chain（peak + lowpass）→ 4-line Hadamard FDN reverb (RT60 ~150ms) → 構造伝搬 dry LP ミックスの順で処理。`compact_car` プリセットは 100 Hz +6 dB boost / 700 Hz -5 dB dip / 1.5 kHz -3 dB / 3 kHz LPF / 30% reverb wet / 80 Hz 構造伝搬 30% mix。`osi-acoustic --no-cabin` で A/B 比較可能、cargo test 4 本緑 |
| **8a** | 合成 HRTF バイノーラル | ✅ `spatializer` crate、`trait Spatializer` と `NullSpatializer` / `SyntheticBinauralHrtf` を実装。Woodworth ITD（球状頭モデルでの `(r/c)·(|θ|+sin|θ|)`）を fractional delay line で、頭部シャドウ ILD を対側耳の 1-pole LP で、1/r 距離減衰を gain で表現。`audio-engine` を mono → stereo 出力に拡張（generator が `(f32, f32)` を返す）。`osi-acoustic` は engine → cabin → spatializer の順に直列、`--no-spatial` と `--engine-azimuth-deg` を追加 |
| **8b** | HUTUBS HRIR 実データ | Phase 8b 予定: HUTUBS 1 subject を Python で独自バイナリに変換して vendoring、partitioned convolution で畳み込み |
| **9** | 4 輪ロードノイズ | ✅ `road` crate、`RoadNoiseSource` はブラウン (leaky integrator) バックボーン + 220 Hz cavity BP + 900 Hz tread BP を speed^1.4 でレベル変調。`osi-acoustic` に 4 輪分の `RoadNoiseSource` と `SyntheticBinauralHrtf` (各輪位置は FL -20° / FR +35° / RL -150° / RR +145°) を実装、scene.kinematics.speed を `Arc<AtomicU32>` で audio スレッドに渡す。CLI に `--no-road` / `--road-gain`、単独再生は `road_test` バイナリ。音色は "海っぽさ" が残るので将来的にチューニング対象 |
| **10** | 風切り音 | ✅ `wind` crate、`WindNoiseSource` は Voss/Kellet pink noise → 速度比例の 1-pole LPF (Strouhal scaling) → Curle 1955 の `U^3` 振幅則 → ごく控えめな 18 Hz buffeting LFO (depth 0.05、窓閉め想定)。compact_car プリセット (onset 3 m/s、reference 30 m/s、cutoff 300 → 6000 Hz)。`osi-acoustic` に L/R A-ピラー 2 音源を個別 spatializer 経由で混合、`--no-wind` / `--wind-gain` を追加、単独再生は `wind_test` バイナリ |
| **11** | プリセット切替 | **未着手**。`powertrain` に `trait PowertrainModel` を導入し、`IceAdditiveSynth` と新設 `EvMotorSynth` を `Box<dyn PowertrainModel>` で扱えるようにする。ICE 側は I4 / I6 / V6 / V8 flat-plane / Flat-6 の均等発火プリセットを `IceConfig` 定数関数で追加、CLI に `--powertrain <preset>` を新設。V8 cross-plane の "ドロドロ" は個別の不均等発火モデル（気筒別 firing angle 配列と per-sample crank tracking）が必要なので Phase 11b として別立て |
| **11b** | V8 cross-plane 不均等発火 | **未着手**。Phase 4 初版で準備した crank-angle 積分 + 気筒別 firing offset の仕組みを復活させ、左右バンク収束による半次数成分を再現。Phase 5 の排気管共鳴と合成して "American V8 burble" を目指す |
| **12** | GUI | **未着手**。`egui` + `eframe` でシーン鳥瞰図（ego + 他 moving_object を 2D にプロット）、RPM メーター / ゲージ、出力スペクトル表示（`realfft` ベース）、プリセット選択ドロップダウン、`--no-*` フラグ群の live toggle を実装。GUI からの操作は scene 同様 `Arc<AtomicU32>` / `ArcSwap` 経由で audio スレッドに伝える |
| **後続** | VBAP マルチ ch | **未着手**。`trait Spatializer` の実装として `Vbap(SpeakerLayout)` を追加。任意スピーカー配置（7.1 / 8.1 / カスタム）に対応。8.1ch 実機が利用可能になり次第に実装・検証 |
| **後続** | 他車・環境音 | **未着手**。`GroundTruth.moving_object[]` 連動で他車（エンジン音 or タイヤ音の遠方版）を個別 spatializer で配置。`environment.precipitation` で雨天ロードノイズ、クラクション等の SFX 資産管理も含む |
| **後続** | HUTUBS 実 HRIR | **未着手 (Phase 8b)**。CC BY 4.0 の HUTUBS database から 1 subject をダウンロードし、Python スクリプト (`scripts/convert_hutubs.py` 予定) で SOFA (NetCDF-4) を独自のシンプルなバイナリ形式に前処理、Rust 側で mmap + partitioned overlap-save で畳み込む。`spatializer` に `HutubsHrtf` impl を追加して合成 HRTF と差し替え可能に。データ 1 subject でおよそ 5–10 MB |
| **後続** | road / wind チューニング | **未着手**。Phase 9 の road noise は "深めの海" character が残る、tread 含有率・ブラウンのスロープ・BPF Q の再調整余地あり。Phase 10 の wind noise は文献ベース初版を実装済みだが、実車の IR 測定との比較による検証と微調整は未実施 |
| **後続** | `dsp-core` crate 抽出 | **未着手**。`powertrain` / `cabin` / `road` / `wind` の 4 crate に `Biquad` / `XorShift32` のローカルコピーが重複している。shared crate に移して単一化 |

## 8. 開発環境

- Rust 1.82+ (stable)
- Windows の場合: MSVC toolchain (`x86_64-pc-windows-msvc`) + VS Build Tools (C++ workload)
- protoc 不要（`protoc-bin-vendored` が自動解決）
- git

### ビルド

```bash
cargo check                   # 型検査（全クレート）
cargo check -p osi-client     # 単一クレート
cargo build --release
cargo run -p app              # Phase 2 以降
```

## 9. ライセンス

- 本プロジェクト: TBD
- OSI (vendored): MPL-2.0 — [third_party/osi/LICENSE](../third_party/osi/LICENSE)

## 10. 現状サマリ

**完了**
- Phase 0（2026-04-12）: Rust 1.94.1 (MSVC) 導入、OSI v3.7.0 vendoring、`osi-client` crate で tonic-build + protoc-bin-vendored による proto 生成疎通、`cargo check` 緑
- Phase 1（2026-04-12）: `app` crate 追加、`osi-acoustic` バイナリで両 gRPC ストリームを tokio で並行購読、`tracing` でフレーム要約ダンプ。`osi-client` 側は `build_server(true)` 化して tonic 生成サーバートレイトを公開、インプロセスモックサーバーを用いた統合テスト（`tests/stream_smoke.rs`）で 100 フレームのラウンドトリップを検証。実 esmini 接続確認で `host_vehicle_id.value` 未設定問題を発見、[docs/investigations/esmini-host-vehicle-id-missing.md](investigations/esmini-host-vehicle-id-missing.md) に調査依頼をまとめ、クライアント側は ego heuristic で回避する方針に
- Phase 2（2026-04-12）: `scene` crate 追加、`HostState { kinematics, powertrain }` 正規化、`Kinematics` は GroundTruth.moving_object[ego] から、`Powertrain` は HostVehicleData.vehicle_powertrain + vehicle_brake_system から抽出してマージ。Ego 識別は `host_vehicle_id.value` 優先、未設定なら "id.value が唯一 unset の moving_object" を ego と判定（曖昧時は更新しない）。`stream_skew_seconds` で GT/HV タイムスタンプ差を公開。`app` バイナリは `tokio::select!` で両ストリームを単一タスクで消費、毎フレーム merged `HostState` を `tracing` ダンプ。単体テスト 5 本（explicit id / heuristic / ambiguous / powertrain-only / merged）緑、実 esmini で position=(1.80, -355.80), yaw=1.57, rpm=700, gear=1, others=2 を取得できることを確認
- Phase 3（2026-04-12）: `audio-engine` crate 追加、`AudioEngine::start_sine(freq, amplitude)` で既定出力デバイスを開き f32 ステレオサインを再生。cpal の buffer size は `SupportedBufferSize::Range` 時に `Fixed(256)` を要求、Range が Unknown なら backend 任せ。RT コールバックは alloc/lock/syscall なし、`AtomicU64` による callbacks / samples_out / errors 計数と `AtomicU32` による `observed_frames_per_callback` のみ書き込み。`audio_test` バイナリ（`src/bin/audio_test.rs`）で `--freq / --seconds / --amplitude` 指定可能。実機 (Steinberg UR22C) で 440 Hz を amplitude=0.05 で 1 秒再生、sample_rate=44100、observed_frames_per_callback=441 (WASAPI shared mode 既定 ~10 ms)、errors=0 を確認
- Phase 4（2026-04-13）: `powertrain` crate 追加、`IceConfig` プリセットと `IceAdditiveSynth` を実装。`audio-engine` の `start` API を factory 形式に汎用化（`FnOnce(ResolvedConfig) -> impl FnMut() -> f32`）して任意のサンプル生成器を差し替え可能に、`start_sine` はその薄いラッパーに格下げ。`IceAdditiveSynth::tick(rpm)` は点火周波数 `f_fire = cylinders × rpm / 120` の位相を累算、`Σ a_k · sin(k · phase)` で harmonic stack を合成、xorshift32 由来の白色ノイズを 1-pole LP した上で `noise_mix` 分だけミックス、最後に `tanh()` で soft-clip してから `output_gain` を掛ける。I4 プリセット（10 harmonics、idle 800 / redline 7000 rpm）、`ice_test` バイナリ（`src/bin/ice_test.rs`）で `--rpm` 固定モードと `--sweep --sweep-period N` 三角波モード。単体テスト 5 本（harmonics 形、firings/cycle、firings/sec at 6000rpm、silent below threshold、sweep bounded + RMS audibility floor）全緑、実機 (Steinberg UR22C) で 6 秒 idle→redline スイープを再生・確認
- Phase 5（2026-04-13）: `powertrain` に RBJ biquad (LP/HP/BP 0 dB peak) と heap 確保済みの `FeedbackComb` を追加。`IceAdditiveSynth` のチェーンを `harmonic_stack → feedback_comb (delay = sample_rate / exhaust_fundamental_hz) → 並列 BP formant bank → dry/wet mix` に拡張し、低周波 LP 吸気ノイズ（`sqrt(rpm_norm)` レベル）と高周波 HP メカノイズ（`rpm_norm²` レベル）を XorShift32 白色から生成して加算。最終段で `tanh` soft-clip と `output_gain`。I4 プリセットは exhaust_fundamental 117 Hz（~1.5m 管）・feedback 0.72・3 本の formants (180/340/700 Hz) に更新。単体テスト 6 本（既存 5 + `exhaust_chain_meaningfully_changes_output_vs_dry_harmonic_stack` で wet と dry の RMS 差分エネルギーを検証）緑、実機 6 秒 idle→redline スイープで Phase 4 との差異を可聴で確認
- Phase 6（2026-04-13）: `osi-acoustic` メインバイナリを全面書き換え、Phase 2 の `SceneState` と Phase 5 の `IceAdditiveSynth` を結合。`AudioBridge` が `Arc<AtomicU32>` (f32 bitcast) を握り、control スレッド（tokio `select!` で GT/HV を交互消費）が毎フレーム `scene.host().powertrain.rpm` を書き、audio スレッド側のクロージャが毎サンプル `Relaxed` ロードして 20 ms tau の 1-pole IIR 平滑経由で `IceAdditiveSynth::tick` を駆動。RPM 欠損時は最後の target を保持する設計で急変なし。CLI に `--no-audio`（ヘッドレス）、`--idle-rpm`（初期／フォールバック値）、`--smoothing-tau-ms`、`--log-every` を追加、`app/Cargo.toml` に `default-run = "osi-acoustic"` を設定。実 esmini 接続で ego_id=Some(14)（esmini 側の `host_vehicle_id.value` も現状では populate されていることを確認）、speed 21.3→23.8→14.5 m/s と rpm 6234→6500→2605 の加速→フル加速→リミット→スロットル抜き→ブレーキング→低回転のシナリオを追従して音が変化、callbacks 570 / errors 0 で完走
- Phase 7（2026-04-13）: `cabin` crate 追加、`CabinFilter` を `osi-acoustic` の audio closure で engine synth 出力に直列接続。処理チェーンは parametric EQ（100 Hz +6 dB peak / 700 Hz -5 dB peak / 1.5 kHz -3 dB peak / 3 kHz Butterworth LPF）→ 4-line Hadamard FDN reverb (delays 7/11/13/19 ms、feedback 0.68、per-line 2.5 kHz damping、wet 0.30) → 80 Hz Butterworth LPF を通した構造伝搬 dry mix 30% を加算、という順。`compact_car` プリセットは "窓閉め・カーペット" 方向の muffled character。`--no-cabin` フラグで bypass してリアルタイム A/B 可能。`Biquad`（LP + peaking EQ）/`DelayLine`/`OnePoleLpf`/`FdnReverb` は全てヒープ割り当てを `new` に局所化、`process` は RT-safe 分岐のみ。単体テスト 4 本（zero-input silence / sweep bounded / impulse tail detectable / broadband passes vs no-effects passthrough RMS差）緑、実機 esmini で Phase 6 との音色差を確認
- Phase 8a（2026-04-13）: `spatializer` crate 追加、`trait Spatializer` と二実装（`NullSpatializer` / `SyntheticBinauralHrtf`）。`SyntheticBinauralHrtf` は Woodworth 球状頭 ITD `(r/c)·(|θ|+sin|θ|)` を線形補間の fractional delay line で再現し、頭部シャドウ ILD を対側耳の 1-pole LP（20 kHz → 900 Hz を `|sin θ|` で補間）で近似、1/r 距離減衰を gain で重ねる。`audio-engine` の generator 契約を `FnMut() -> (f32, f32)` に変更し、RT コールバックは L/R を channel 0/1 に配置（mono 出力は downmix、3ch+ は余剰を 0 埋め）。`osi-acoustic` は engine → cabin → spatializer の順に直列、`--no-spatial` と `--engine-azimuth-deg` (度指定) を追加。`spatial_test` バイナリ（`src/bin/spatial_test.rs`）を追加し、固定 RPM の I4 を -90°↔+90° の三角波スイープで再生。単体テスト 4 本（null pass-through / front-center near-symmetric / right source delays left / distance attenuation）緑。実機 Steinberg UR22C で左右スイープの定位感を確認（ライセンスは合成式のみなので CC BY/BY-NC 系 HRIR データへの依存なし）。`docs/licenses.md` を追加し、全直接依存が Apache-2.0 / MIT、vendored OSI v3.7.0 は MPL-2.0、予定の HUTUBS は CC BY 4.0 であることを記録
- Phase 9（2026-04-13）: `road` crate 追加、`RoadNoiseSource` を4輪並列で `osi-acoustic` に統合。音源は leaky-integrator ブラウンノイズ backbone + 220 Hz tire cavity BP + 900 Hz tread band BP の 3 voice を `speed^1.4` でレベル変調し、onset 速度 0.8 m/s 以下は無音。`RoadNoiseConfig::compact_car` プリセットと、別シード 4 本で決定論的に非相関な 4 車輪ストリームを生成。`AudioBridge` に `speed: Arc<AtomicU32>` を追加、control ループが毎フレーム `scene.host().kinematics.speed` を書き込み、audio スレッドは 20 ms tau 平滑してから全 4 ソースを tick。4 車輪は `SyntheticBinauralHrtf` を個別インスタンス化して FL -20°/1.0 m, FR +35°/1.6 m, RL -150°/1.4 m, RR +145°/1.8 m に配置 (LHD 想定)。`--no-road` / `--road-gain` CLI フラグと、単独再生用 `road_test` バイナリ（triangle speed sweep 0 → `--max-speed` → 0）を追加。単体テスト 4 本（onset silence / reference-speed audibility / monotonic speed→RMS / decorrelated seeds）緑、実 esmini で engine + road ミックスを確認。音色は "深めの海" と評されるレベルに留まっており、将来 tread 含有率・ブラウンのスロープ・BPF Q の再調整余地あり
- Phase 10（2026-04-13）: `wind` crate 追加、文献ベースの車内風切り音源として `WindNoiseSource` を実装。物理的根拠は (1) Curle, *The Influence of Solid Boundaries Upon Aerodynamic Sound* (Proc. R. Soc. A, 1955) の表面境界型乱流放射の `U^6` パワー（圧力 `U^3`）則、(2) Strouhal scaling による特徴周波数 `f ∝ U` からの LPF 動的カットオフ、(3) Blake, *Mechanics of Flow-Induced Sound and Vibration* (1986) ほかの実測スペクトルが 100 Hz〜2 kHz 帯で概ね 1/f (pink) であること。実装は Voss/Kellet の parallel-one-pole pink noise → 速度線形 1-pole LPF (300 Hz @ 0 m/s, 6000 Hz @ 30 m/s) → `(U/Uref)^3` 振幅則。窓閉め状態の弱い buffeting として 18 Hz depth 0.05 の LFO を残留。`osi-acoustic` に L -45° / R +45° / 0.6 m の A-ピラー 2 音源を追加 (個別 `SyntheticBinauralHrtf` 経由で spatialize)、CLI に `--no-wind` / `--wind-gain`、単独再生は `wind_test` バイナリ（triangle speed sweep 0 → max → 0）。単体テスト 4 本（onset silence / reference-speed audibility / Curle-like cubic growth / decorrelated seeds）緑

**ここで一旦実装は休止**。Phase 10 までで「esmini の実データから engine + cabin + 4輪 road + 2音源 wind の全音源が HRTF 空間化経由で stereo 出力される」最小動作系は揃った。Phase 11 以降の具体的な作業内容は直前の Phase 11 / 11b / 12 / 後続 行に記載済み。

**未着手の優先候補**
- Phase 11: プリセット切替（`trait PowertrainModel` 抽象化、I6 / V6 / V8 flat-plane / Flat-6 / EV 追加、CLI 切替）
- Phase 12: egui GUI（シーン鳥瞰図、メーター、プリセット UI、live toggle）
- Phase 11b: V8 cross-plane の不均等発火（crank-angle 積分復活）
- Phase 8b: HUTUBS 実測 HRIR 取り込み（合成 HRTF の差し替え）
- road / wind 音色のチューニング（実車測定との比較、tread 含有率、brown slope、BPF Q）
- `dsp-core` crate 抽出（`Biquad` / `XorShift32` の 4 crate 重複を解消）
