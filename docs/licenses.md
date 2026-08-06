# ライセンス監査 — OSI Acoustic Scene Simulator

本プロジェクトで使用している外部コード・データの**ライセンス棚卸し**と、商用配布を前提としたときの扱いの覚書。コミット時点のスナップショットなので、依存を追加・更新したときはこの表も同時に更新すること。

- 本プロジェクトの成果物: `MIT OR Apache-2.0`（`Cargo.toml` の `workspace.package.license`）
- 方針: **強い copyleft（GPL / AGPL / LGPL）の依存を取り込まない**。商用利用可能な permissive / CC BY 系のみ。

## 1. 直接依存 crate（workspace.dependencies）

| crate | バージョン | ライセンス | 備考 |
|---|---|---|---|
| `tonic` / `tonic-build` | 0.12 | Apache-2.0 / MIT | gRPC ランタイム＆コード生成 |
| `prost` / `prost-types` | 0.13 | Apache-2.0 | protobuf 実装 |
| `tokio` | 1.x | MIT | async ランタイム |
| `tokio-stream` | 0.1 | MIT | Stream 補助、`net` feature 使用 |
| `tracing` / `tracing-subscriber` | 0.1 / 0.3 | MIT | 構造化ロギング |
| `anyhow` / `thiserror` | 1.x | MIT / Apache-2.0 | エラー取り扱い |
| `clap` | 4.x | MIT / Apache-2.0 | CLI パーサ |
| `cpal` | 0.15 | Apache-2.0 | クロスプラットフォームオーディオ I/O |
| `protoc-bin-vendored` | 3.x | Apache-2.0 / MIT | `protoc` バイナリ同梱（build 時のみ） |

**内訳**: Apache-2.0 / MIT の二択ばかり。いずれも商用配布に対して追加の義務を課さない（帰属表示のみ）。

### protoc-bin-vendored が同梱する protoc バイナリ

`protoc-bin-vendored` は Google の `protoc` コンパイラ本体を vendored でバンドルしている:

| 項目 | 値 |
|---|---|
| `protoc` upstream | https://github.com/protocolbuffers/protobuf |
| ライセンス | BSD-3-Clause |
| 使用タイミング | **ビルド時のみ**（`build.rs` から呼ばれる。最終バイナリにはリンクされない） |

BSD-3-Clause は商用配布問題なし。リリースバイナリには protoc は含まれないので、ランタイム配布義務もなし。

## 2. 注目すべき間接依存

以下は `cargo tree -p <crate>` で確認できる主要な推移的依存のうち、ライセンスが特異、または確認しておく価値のあるもの。

| crate | 親 | ライセンス | 備考 |
|---|---|---|---|
| `h2` | `tonic` | MIT | HTTP/2 |
| `hyper` | `tonic` | MIT | HTTP ランタイム |
| `tower` | `tonic` | MIT | サービス抽象 |
| `windows` / `windows-sys` / `windows-core` | `cpal` / 他 | Apache-2.0 / MIT | Windows SDK バインディング |
| `dasp_sample` | `cpal` | Apache-2.0 / MIT-0 | サンプル型 |

すべて permissive。`MIT-0`（MIT No Attribution）は帰属表示すら不要、最弱の義務。

### 推奨: 配布前に `cargo deny` でチェック

正確な推移的 license 一覧は `cargo deny check licenses` で取得できる。CI に組み込む場合、以下を許可リストにするのが簡明:

```toml
# deny.toml (将来作成する場合)
[licenses]
allow = [
    "MIT",
    "Apache-2.0",
    "BSD-3-Clause",
    "BSD-2-Clause",
    "ISC",
    "Unicode-3.0",    # ICU など
    "MIT-0",
    "Zlib",
]
# MPL-2.0 は下の 3. のとおり個別扱い
```

## 3. Vendored された外部ソース資産

### 3.1 OSI v3.7.0 （`third_party/osi/`）

| 項目 | 値 |
|---|---|
| upstream | https://github.com/OpenSimulationInterface/open-simulation-interface |
| バージョン | タグ `v3.7.0` |
| ライセンス | **MPL-2.0**（Mozilla Public License 2.0） |
| LICENSE ファイル | `third_party/osi/LICENSE` |
| 取り込みタイミング | Phase 0 (`0b2e744`) |

**MPL-2.0 の性質 — ファイル単位の weak copyleft**:
- リンク・使用・商用配布 OK（LGPL と違い、静的リンク制限もなし）
- **MPL ファイルを変更した場合、その変更後のファイル自身は MPL のまま**公開する必要がある（「ファイル単位」なので、プロジェクト全体には伝播しない）
- vendoring しているのは `third_party/osi/osi3/*.proto`、すなわち upstream の **`setup.py` が生成するパッケージレイアウト**である。upstream は `.proto` をリポジトリ直下に置き、ビルド時に `import "osi_` → `import "osi3/osi_` と書き換えながら `osi3/` へコピーする（`third_party/osi/setup.py` の `ProtobufGenerator.generate()`）。upstream の `.gitignore` が `osi3/` を除外しているのはこのためで、当該ディレクトリは upstream 視点ではビルド出力にあたる
- したがって import プレフィックスは**本プロジェクトによる改変ではなく upstream 由来の生成結果**。`osi_version.proto` も同様に `osi_version.proto.in` からバージョン番号を埋めて生成されたもの
- いずれにせよ MPL-2.0 の義務は変わらない: これらは MPL 下の Covered Software であり、元ファイルのライセンス表示を維持したままソースとして配布物に含める
- なお本リポジトリの vendored コピーは **`osi3/*.proto` と付随ファイルのみ**で、upstream 直下の `.proto` ソースおよび `doc/`（約16 MB のドキュメント・画像）は含めていない

**商用配布するときの実務**:
- バイナリ配布物と共に、vendored OSI ソース（= `third_party/osi/` 全体）を提供できる状態にしておけば OK。
- tonic-build が生成する Rust コード（`osi_client` crate の出力）は MPL-2.0 Covered Software の「コンパイル成果物」に該当すると解釈するのが一般的。厳密な legal review をするなら、社内法務に確認すること。

### 3.2 HUTUBS HRTF Database（Phase 8b で vendoring 予定）

| 項目 | 値 |
|---|---|
| upstream | https://depositonce.tu-berlin.de/items/dc2a3076-a291-417e-97f0-7697e332c960 |
| 発行元 | Technische Universität Berlin, Audio Communication Group |
| ライセンス | **Creative Commons Attribution 4.0 (CC BY 4.0)** |
| 商用利用 | **可** |
| 帰属要件 | 適切なクレジット表示（creator 名、ライセンス名、出典 URL） |
| 取り込み予定 | Phase 8b |

**取り込み方針**:
- 単一被験者（例: `pp1_HRIRs_measured.sofa`）のみを vendoring して repo サイズを抑える
- SOFA（NetCDF-4 / HDF5）形式を Python 前処理スクリプト（`scripts/convert_hutubs.py`, 予定）で独自のシンプルなバイナリ形式に変換し、変換結果を repo に入れる
- NetCDF-4 / HDF5 の C ライブラリ依存を**本プロジェクトには持ち込まない**（`netcdf` / `hdf5` crate は使わない）
- HUTUBS のライセンス文（CC BY 4.0）と帰属表示を `third_party/hutubs/LICENSE-CC-BY-4.0` と `third_party/hutubs/README.md` に配置する予定

## 4. ビルドツール（ランタイムには含まれない）

| ツール | ライセンス | 用途 |
|---|---|---|
| `rustc` / `cargo` | Apache-2.0 / MIT | Rust ツールチェーン |
| `protoc`（`protoc-bin-vendored` 同梱） | BSD-3-Clause | `.proto` → Rust コード生成 |
| Python 3.x + `numpy`（予定） | PSF / BSD | Phase 8b の HUTUBS 前処理スクリプト |

ビルドツールは最終バイナリに含まれないので、配布の際にライセンス表示義務は通常発生しない。ただし**依存バージョンとライセンスはこのドキュメントで継続的に記録する**。

## 5. 配布物に含める NOTICE / ATTRIBUTIONS

本プロジェクトのバイナリ・ソース配布物には、少なくとも以下の帰属を `NOTICE` または `LICENSE-THIRD-PARTY` ファイルとして同梱することを推奨:

1. 本プロジェクト自身: `MIT OR Apache-2.0`
2. Rust crate 依存: `cargo bundle-licenses` / `cargo about` で自動生成したサードパーティライセンス一覧
3. OSI v3.7.0: MPL-2.0 の全文と upstream URL（`third_party/osi/LICENSE` がこれに該当）
4. HUTUBS（Phase 8b 以降）: CC BY 4.0 の全文と帰属文
   - 推奨帰属文: "HRTF data from the HUTUBS Database, Technische Universität Berlin, licensed under CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/)"

## 6. 更新履歴

| 日付 | 変更 |
|---|---|
| 2026-04-13 | 初版。Phase 0〜7 までの依存を監査。HUTUBS を Phase 8b 取り込み候補として記載 |
| 2026-08-06 | 公開前監査。§3.1 の「import プレフィックスは本プロジェクトの改変」という記述を訂正（upstream `setup.py` の生成結果）。`third_party/osi/doc/` を vendored 対象から除外 |
