# 調査依頼 — esmini OSI 出力における ego 識別子の未設定問題

作成日: 2026-04-12
依頼元: OSI Acoustic Scene Simulator (Rust client) 開発
対象: esmini 側 gRPC OSI ストリーム出力実装

## 1. 概要

esmini の gRPC OSI ストリーム出力において、**ego (host) vehicle の `Identifier.value` が常に未設定のまま送信されている**。このため受信側で ego vehicle を一意に識別できず、ego の速度・位置・姿勢・パワートレイン状態を GroundTruth 側と HostVehicleData 側で突合することができない。

一方、他車両 (non-ego moving_object) の Identifier は正しく設定されていることを確認しており、問題は **ego vehicle 向けの Identifier 設定ロジックに局所化** していると推測される。

## 2. 環境

| 項目 | 値 |
|---|---|
| 受信側 OSI バージョン | v3.7.0 (vendored, `proto2`) |
| 送信側 OSI バージョン | 不明（確認依頼） |
| 送信側 proto syntax | proto2（ユーザー申告） |
| 受信側ライブラリ | Rust / `tonic 0.12` + `prost 0.13` |
| gRPC サービス | `osi.server.GroundTruthService.StreamGroundTruth`<br>`osi.server.HostVehicleDataService.StreamHostVehicleData` |
| 送信側 | esmini（バージョン確認依頼）+ カスタム gRPC wrapper |

## 3. 観察された受信内容

以下は Rust/tonic クライアントで単一フレームを受信してダンプした実データ（`Option::Debug` 形式）。

### 3.1 GroundTruth (1 frame)

```
frame=1 t_s=7 t_ns=850000409
moving=3 stationary=0 signs=0 lights=0 lanes=0
host_vehicle_id = Some(Identifier { value: None })
moving_ids = [None, Some(1), Some(2)]
```

### 3.2 HostVehicleData (同時刻の 1 frame)

```
frame=1 t_s=7 t_ns=850000409
host_vehicle_id = Some(Identifier { value: None })
rpm = Some(2166.67)
gear = Some(1)
throttle = Some(1.0)
brake = None
speed_mps = None
wheels = 0
```

### 3.3 重要なポイント

| 事実 | 示唆 |
|---|---|
| `host_vehicle_id` が `Some(Identifier { ... })` である | Identifier **サブメッセージ自体は** ワイヤーに乗っている（フィールドタグ present） |
| `host_vehicle_id.value` が `None` である | **内側の `optional uint64 value = 1;` だけが未設定** |
| `moving_ids = [None, Some(1), Some(2)]` | 1 台だけ id 未設定、残り 2 台は正しく設定されている |
| 未設定の `moving_object[0]` と `host_vehicle_id` の状態が一致 | **同じバグが 2 箇所（ego の id と host_vehicle_id）で発生している** 可能性が高い |

## 4. 期待値

OSI 3.7.0 `osi_common.proto`:

```proto
message Identifier {
    // The value of the identifier.
    // \rules
    //   is_greater_than_or_equal_to: 0
    // \endrules
    optional uint64 value = 1;
}
```

Ego vehicle を含むすべての Identifier インスタンスで `value` が設定されるべき。0 以上の uint64 が合法（0 自体も有効値）。

受信側で期待される姿:

```
GroundTruth.host_vehicle_id.value                == Some(<ego_id>)
GroundTruth.moving_object[ego_idx].id.value      == Some(<ego_id>)   // 同値であること
HostVehicleData.host_vehicle_id.value            == Some(<ego_id>)   // 同値であること
```

## 5. 原因の仮説（★優先度：高）

proto2 で観察される **「サブメッセージは present だが内部フィールドが None」** というパターンは、C++ proto2 で以下のように書かれたコードのシグネチャそのもの:

```cpp
// バグパターン: mutable_* を呼ぶだけで set_value を忘れる
auto* id_msg = msg->mutable_host_vehicle_id();
// id_msg は Identifier{} インスタンスとして確保される（has_host_vehicle_id() は true）
// しかし id_msg->set_value(...) が呼ばれていないため、
// Identifier.value は未設定のままシリアライズされる
```

本来の期待コード:

```cpp
msg->mutable_host_vehicle_id()->set_value(ego_id);
// または
osi3::Identifier id;
id.set_value(ego_id);
*msg->mutable_host_vehicle_id() = id;
```

### 5.1 なぜ ego だけ？

他車両 (`moving_object[1]`, `moving_object[2]`) の `id.value` は正しく設定されているため、通常の `add_moving_object` → `mutable_id()->set_value(...)` パスは機能している。問題は **ego vehicle 向けの別パス** にある可能性が高い。考えられる原因:

1. Ego vehicle を `moving_object` に追加する処理が他車両とは別関数・別条件分岐になっており、そちらで `set_value` を呼び忘れている
2. `GroundTruth.mutable_host_vehicle_id()` を呼ぶ箇所が別にあり、そこで `set_value` を呼び忘れている（2 箇所ある ego Identifier が **両方** 未設定になる説明として整合的）
3. Ego id を取得する関数（`GetEgoId()` 相当）が空の Identifier を返しており、`set_value(0)` も呼ばれていない

## 6. 調査依頼事項

esmini 側のソースで以下を検索し、ego vehicle の Identifier 設定がどのように行われているか確認してほしい:

### 6.1 Grep 候補

```bash
# ego vehicle 向けの Identifier 設定箇所を特定
grep -rn "mutable_host_vehicle_id" <esmini-source>
grep -rn "host_vehicle_id" <esmini-source>
grep -rn "mutable_id" <esmini-source> | grep -iE "ego|host"

# OSI 出力全般
grep -rn "StreamGroundTruth\|StreamHostVehicleData" <gRPC-wrapper-source>
grep -rn "add_moving_object" <esmini-source>
```

### 6.2 確認してほしい点

1. **esmini が使っている OSI バージョン**（`osi_version.proto` の `VERSION_*` 値または vendoring のタグ）
2. **ego vehicle 向けの `moving_object` を `GroundTruth` に追加する処理の場所**
3. その処理内で `moving_object.mutable_id()->set_value(...)` が呼ばれているか
4. `GroundTruth.mutable_host_vehicle_id()->set_value(...)` および `HostVehicleData.mutable_host_vehicle_id()->set_value(...)` が呼ばれているか
5. Ego id の ground truth 上の値（仕様として何番を使っているのか）

## 7. 検証手順（修正後）

esmini 側を修正した後、本クライアントで再度フレームを dump して以下を満たすことを確認:

```
host_vehicle_id = Some(Identifier { value: Some(<N>) })
moving_ids      = [Some(<N>), Some(1), Some(2)]  // <N> が ego の ID
```

再現コマンド（受信側）:

```bash
cargo run -p app -- --endpoint http://127.0.0.1:50051 --max-frames 5
```

本リポジトリの診断ログ実装は `crates/app/src/main.rs` の `log_ground_truth` / `log_host_vehicle` にある。`moving_ids` 欄と `host_vehicle_id` 欄を直接確認すれば OK。

## 8. 参考：同時に観察された他の欠落フィールド

ego 識別子問題とは別の可能性もあるが、送信側の proto 書き出しロジックを総点検するときの参考情報として記載。

| フィールド | 観察状態 | 備考 |
|---|---|---|
| `HostVehicleData.vehicle_motion.velocity` | 常に `None` | GroundTruth.moving_object[host].base_moving.velocity で代替可能かもしれない |
| `HostVehicleData.vehicle_wheels.wheel_data` | 常に空配列 | WheelData が 1 本も追加されていない |
| `HostVehicleData.vehicle_brake_system.pedal_position_brake` | 常に `None` | ブレーキ未踏状態で set_value が呼ばれない実装の可能性あり |
| `HostVehicleData.vehicle_powertrain.pedal_position_acceleration` | ときどき `Some(1.0)`、ときどき `None` | 0 値のときに未設定で送られている可能性（proto2 `optional` の意味論的には問題ないが、受信側から見ると「踏んでない」か「未実装」かの区別がつかない） |

`pedal_position_*` の間欠的な `None` は、**「値が 0 のときに `set_value(0)` を呼ばない」** 実装であれば proto2 としては合法だが、受信側から見ると解釈に困る。esmini 側で「0 も明示的に set する」運用に揃えるか、プロトコルドキュメントで「未設定 = 0」と明記してもらえると、クライアント実装が簡潔になる。

---

**この調査依頼書の所在:** `docs/investigations/esmini-host-vehicle-id-missing.md`
**関連コミット:** Phase 1 (`83a6393`) で受信・診断まわりの実装が完了、本問題を発見した
