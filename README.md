# OSI Acoustic Scene Simulator

ASAM OSI (Open Simulation Interface) v3.7.0 の `GroundTruth` / `HostVehicleData` ストリームを gRPC で受信し、リアルタイムに車内音響シーンを合成するクライアントアプリケーション。

エンジン / モーター音、ロードノイズ、風切り音、他車環境音を、車両の実状態に追従して合成し、ヘッドホン向けバイノーラル (HRTF) あるいはマルチチャンネルスピーカー (VBAP) へ出力する。

## ドキュメント

- [設計ドキュメント](docs/design.md) — アーキテクチャ、DSP設計、フェーズ計画

## ステータス

- [x] Phase 0 — 足回り（Cargoワークスペース、OSI vendoring、tonic-build疎通）
- [x] Phase 1 — OSI gRPCストリーム受信（`app` クライアント + 統合テスト、ダミーサーバー example）
- [x] Phase 2 — Scene 正規化（`scene` crate、`HostState` / `Kinematics` / `Powertrain`、ego heuristic、単体テスト、実 esmini 接続確認済）
- [x] Phase 3 — cpal 疎通（`audio-engine` crate、`audio_test` バイナリ、440Hz サイン再生で実機確認済）
- [x] Phase 4 — 点火パルス合成（`powertrain` crate、I4 additive synth、`ice_test` バイナリで idle〜redline スイープ実機確認済）
- [x] Phase 5 — 排気管共鳴＋吸気＋メカノイズ（feedback comb + RBJ 並列 BP formants + rpm 駆動 LP 吸気ノイズ + HP メカノイズ）
- [x] Phase 6 — OSI→音源駆動（`osi-acoustic` バイナリで esmini の実時間 RPM を `Arc<AtomicU32>` 経由で audio スレッドへ、20ms tau の 1-pole 平滑で実機エンジン音を鳴らす）
- [x] Phase 7 — キャビン伝達関数（`cabin` crate、parametric EQ + 4-line FDN reverb + 構造伝搬 dry mix、`osi-acoustic --no-cabin` で A/B 可能）
- [x] Phase 8a — 合成 HRTF binaural（`spatializer` crate、Woodworth ITD + 頭部シャドウ ILD + 1/r 減衰、`audio-engine` は stereo 対応、`spatial_test` で sweep demo、`osi-acoustic --no-spatial --engine-azimuth-deg` 付き）
- [ ] Phase 8b — HUTUBS HRIR 実データ畳み込み（後回し）
- [x] Phase 9 — 4輪ロードノイズ（`road` crate、ブラウン backbone + 220 Hz cavity + 900 Hz tread band、各輪独立シード + 個別 spatializer、`road_test` 単独再生と `osi-acoustic` の esmini 駆動で動作確認。音色のチューニングは追加調整の余地あり）
- [x] Phase 10 — 風切り音（`wind` crate、Curle 1955 / Strouhal / Blake 1986 文献ベース、Voss/Kellet pink noise + 速度比例 LPF sweep + V^3 振幅則、A-ピラー 2 音源を個別 spatializer 経由で混合）
- [ ] Phase 11 〜

## 開発環境

- Rust 1.82+ (stable, Windows は MSVC toolchain)
- `protoc` 不要（`protoc-bin-vendored` crate で自動解決）
- OSI v3.7.0 は `third_party/osi/` に vendored

## ビルド

```bash
cargo check
cargo build --release
```

## ライセンス

本プロジェクトは **MIT** または **Apache-2.0** のデュアルライセンス（利用者がどちらかを選択）。

- [LICENSE-MIT](LICENSE-MIT) / [LICENSE-APACHE](LICENSE-APACHE)
- OSI (vendored): MPL-2.0 — [third_party/osi/LICENSE](third_party/osi/LICENSE)
- 依存ライブラリを含む詳細な棚卸しは [docs/licenses.md](docs/licenses.md)

明示的な別段の表明がない限り、本プロジェクトへ意図的に提出されたコントリビューションは、
Apache-2.0 の定義に従い上記デュアルライセンスの下でライセンスされるものとします。
