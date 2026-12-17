# スマホ ⇔ Raspberry Pi インターフェース仕様（v0.10）

Pixel 6a アプリ（Android 側セッション）と Raspberry Pi 5（ROS 2 Jazzy 側セッション）の取り決めです。
**両セッションはこのファイルだけを共通の前提とします。** 変更したらバージョンを上げ、末尾の変更履歴に書いてください。

- 状態: Android 側は実装済みで、実機（Pixel 6a）とテスト用サーバーで通信を確認済み。Pi 側は `phone_interfaces` と `phone_bridge` を実装し、ダミーのスマホと実機（研究室の Wi-Fi 経由）で確認済み。`geo_mapper` は実装済み（RTK の軌跡、障害物・マーカーの地図。障害物・マーカーはダミーのスマホでのみ確認）。Wi-Fi アクセスポイントへの切り替えはまだ（9章）
- 対象: Pixel 6a アプリ（ARCore Depth / ArUco / 床障害物マップ）、Pi 5（Ubuntu 24.04、ROS 2 Jazzy、simpleRTK2B = u-blox ZED-F9P）
- 利用環境: 屋外の砂地。スマホは地面から約 0.40 m の高さに固定

---

## 1. 役割分担

| 担当 | スマホ | Pi |
|---|---|---|
| 深度、床推定、障害物検出 | ○ | |
| ArUco 検出と、ローカル地図への登録 | ○ | |
| ローカル座標の自己位置（ARCore VIO） | ○ | |
| 方位（初期段階） | ○ スマホのコンパスを送る | 受け取って使う |
| 方位（後期） | | ○ 6軸コンパスモジュール、または RTK 軌跡との合わせ込み |
| RTK 測位と補正データ（NTRIP） | | ○ |
| 緯度経度への変換と、地図の統合・保存 | | ○ |

**方針:** スマホは「ローカル座標系での観測」だけを送ります。緯度経度への変換（ジオリファレンス）は Pi 側に集約します。
スマホ側の GPS 処理（`GeoEnvironmentRecorder`）は単体での記録用として残しますが、この仕様では使いません。
    
---

## 2. 通信

- **方式:** WebSocket、テキストフレーム、1メッセージ = 1 JSON オブジェクト（UTF-8）
- **サーバ:** Pi 側の ROS 2 ノード `phone_bridge`
- **URL:** `ws://192.168.50.1:8765/phone`（Pi 5 を Wi-Fi アクセスポイントにした場合。IP はアプリの設定で変更可能にする）
  - v0.5 までは `192.168.4.1` でしたが、研究室の Wi-Fi（`icee-ds-student`）が `192.168.4.0/24` で、ルーター自体が `192.168.4.1` のため変更しました。Pi が有線などで研究室にもつながっているときにアドレスが重なるのを避けるためです
  - AP の SSID は `rover-d-link`。パスワードはリポジトリに入れず、Pi の `~/.config/pixeldepth-rover/wifi_ap.env` にだけ置きます
  - AP にはインターネットへの出口がありません（スマホ側は Wi-Fi のネットワークにソケットを結び付けて送る）
- **クライアント:** スマホ。切断されたら 1 → 2 → 4 秒…（最大 10 秒）の間隔で自動再接続する
- **相手の生存確認:** スマホは最低 1 Hz で `pose` を送る。Pi は 3 秒受信がなければ「スマホ切断」と判断する
- **前方互換:** 受信側は、知らないフィールドや `type` を無視する（エラーにしない）

> Android 側: 平文の `ws://` を使うため、`INTERNET` 権限と、ネットワークセキュリティ設定での cleartext 許可を入れています。Pi のアドレスが未確定でアプリから変更できるため、今は全ホストで許可しています（このアプリは Pi 以外と通信しない）。アドレスが決まったら、そのホストだけに絞ります。
>
> アプリでの操作: 画面下の「Pi連携」をタップで ON/OFF、長押しで接続先 URL を変更（設定は保存される）。アプリが画面から外れると切断し、戻ると再接続します。

---

## 3. 共通ルール

### 3.1 単位と表記
- 長さは m、角度は **度**、時刻は下記の通り
- 方位と yaw は **上から見て時計回りを正**（コンパスの方位と同じ向き）
- 値がない場合は `null`。フィールドを省略しない

### 3.2 全メッセージ共通のフィールド
```json
{
  "v": 1,
  "type": "pose",
  "seq": 1234,
  "t_unix_ms": 1764835200123,
  "t_mono_ns": 987654321000,
  "map_epoch": 3
}
```
| フィールド | 意味 |
|---|---|
| `v` | プロトコルのバージョン（この案では 1） |
| `type` | メッセージの種類（4章） |
| `seq` | 送信側の通し番号。接続ごとに 0 から始める |
| `t_unix_ms` | 観測時刻（スマホの `System.currentTimeMillis()`） |
| `t_mono_ns` | 観測時刻（スマホの `SystemClock.elapsedRealtimeNanos()`）。時刻同期（5章）にはこちらを使う |
| `arcore_ts_ns` | （`pose` のみ）ARCore のフレームのタイムスタンプ（生の値） |
| `t_source` | （`pose` のみ）`t_mono_ns` の出どころ。`"arcore"` = ARCore の撮影時刻、`"update"` = `Session.update()` が返った時刻（代用） |
| `map_epoch` | ローカル地図の世代番号。原点が変わったら（ARCore セッションの再開、マップのリセット）1 増やす |

**観測時刻とは:** 元になった ARCore フレームの撮影時刻のことで、送信時刻ではありません。
ARCore の仕様ではフレームのタイムスタンプの時計の基準は決まっていません。ただ、Pixel 6a で実測したところ（2026-12-04）`elapsedRealtimeNanos` と同じ時計で、`Session.update()` が返る **150〜180 ms 前**の値でした。
そこでスマホは、`update()` 直後の時刻との差が 0〜1 秒に収まるときは ARCore の値を `t_mono_ns` に使います（`t_source: "arcore"`）。収まらないときは `update()` 直後の時刻を使います（`"update"`）。`t_unix_ms` も同じだけずらしてあります。
`pose` の `t_mono_ns` は接続中は必ず増え続けます。`"update"` から `"arcore"` に切り替わる瞬間は時刻が戻るため、時刻が前の `pose` 以下になるフレームは送りません。
`obstacles` と `markers` の観測時刻は、その地図スナップショットを作ったフレームの時刻です（同じ規則）。

---

## 4. メッセージ

### 4.1 `hello`（スマホ → Pi、接続直後に1回）
```json
{
  "v": 1, "type": "hello", "seq": 0, "t_unix_ms": 0, "t_mono_ns": 0, "map_epoch": 0,
  "device": "Pixel 6a",
  "app_version": "2.x",
  "config": {
    "mount_height_m": 0.40,
    "map_cell_m": 0.10,
    "aruco_dictionary": "DICT_7X7_1000",
    "aruco_side_m": 0.20,
    "max_mapping_range_m": 3.5
  }
}
```

### 4.2 `pose`（スマホ → Pi、約 10 Hz）
```json
{
  "v": 1, "type": "pose", "seq": 101, "t_unix_ms": 0, "t_mono_ns": 0, "map_epoch": 0,
  "arcore_ts_ns": 0,
  "tracking": true,
  "local": { "x_m": 0.12, "forward_m": 3.40, "height_m": 0.40, "yaw_deg": 12.5 },
  "compass": {
    "true_heading_deg": 87.0,
    "magnetic_heading_deg": 94.5,
    "declination_deg": -7.5,
    "accuracy_deg": 10.0,
    "status": 3,
    "pitch_deg": -15.0
  },
  "ground": { "fit_valid": true, "camera_height_m": 0.41, "slope_deg": 1.2, "fit_age_ms": 120, "source": "RANSAC" }
}
```
- `tracking` が false のときは `local` と `ground` が `null` になる
- `local`: `LocalCameraPose` そのもの。`yaw_deg` は、ローカル地図の前方向に対するカメラ視線の水平方位（時計回りが正）
- `compass`: **カメラの視線方向**の方位（`GeoEnvironmentRecorder` と同じ定義）。`status` は Android の `SENSOR_STATUS_*`（0〜3）。コンパスが使えないときは `compass: null`
- 偏角の補正（磁北→真北）にはスマホ側の位置が必要です。スマホは位置権限があれば端末の最終位置で偏角を計算し、なければ `declination_deg` と `true_heading_deg` を `null` にします。その場合は Pi 側が RTK の位置から計算します
- コンパスは `CompassTracker`（`GeoEnvironmentRecorder` と同じ定義のカメラ視線方位）から取り、GPS 記録ボタンの ON/OFF とは関係なく動く
- `ground`: `GroundEstimate` から抜粋。`source` は床推定の方法で、`"RANSAC"`（床を推定できている。`fit_valid: true`）か `"MOUNT_PRIOR"`（推定できず、取り付け高さ `mount_height_m` を仮定）のどちらか

### 4.3 `obstacles`（スマホ → Pi、2 Hz）
```json
{
  "v": 1, "type": "obstacles", "seq": 55, "t_unix_ms": 0, "t_mono_ns": 0, "map_epoch": 0,
  "camera": { "x_m": 0.12, "forward_m": 3.40, "yaw_deg": 12.5 },
  "items": [
    { "x_m": 0.30, "forward_m": 4.80, "width_m": 0.20, "length_m": 0.30, "height_m": 0.08,
      "cells": 5, "distance_m": 1.35, "bearing_deg": -3.0 }
  ]
}
```
- `items` は `OccupancyMapSnapshot.obstacles`（`GroundObstacle`）そのもの。座標は**ローカル地図座標**
- **注意:** スマホ側の障害物 `id` はスナップショットごとに距離順で振り直されるため、同じ物体でも ID が変わります。そのため送信しません。同じ物体かどうかの判定（クラスタリング）は Pi 側で行います
- `camera` は、このスナップショットを作った時点でのカメラ位置（`pose` との対応づけを不要にするため）
- 新しいスナップショットができたときだけ送る（最大 2 Hz）。障害物が 0 個でも `items: []` で送る（その範囲に障害物がないという情報になる）

### 4.4 `markers`（スマホ → Pi、2 Hz、ArUco が1つ以上登録されているとき）
```json
{
  "v": 1, "type": "markers", "seq": 20, "t_unix_ms": 0, "t_mono_ns": 0, "map_epoch": 0,
  "camera": { "x_m": 0.12, "forward_m": 3.40, "yaw_deg": 12.5 },
  "items": [
    { "id": 17, "x_m": -0.50, "forward_m": 5.10, "height_m": 0.02,
      "observations": 34, "spread_m": 0.03, "last_seen_ago_ms": 400 }
  ]
}
```
- `MarkerLandmark` そのもの（ArUco の `id` は物理的に固定なので、そのまま一意の ID として使える）
- 位置は、スマホ側で距離の二乗の逆数で重み付けした平均。`spread_m` が品質の目安になる

### 4.5 `map_reset`（スマホ → Pi、イベント）
```json
{ "v": 1, "type": "map_reset", "seq": 0, "t_unix_ms": 0, "t_mono_ns": 0, "map_epoch": 4, "reason": "arcore_session_resumed" }
```
- 送信のきっかけ: 地図リセットボタン（`map_reset_by_user`）、アプリが画面に戻ったときの ARCore セッション再開（`arcore_session_resumed`）
- 接続直後は `hello` の `map_epoch` が現在の世代を表すので、通常は `map_reset` を送らない。ただしアプリ再開時は、接続が ARCore の再開より先に済むことがあり、`hello`（古い世代）の直後に `map_reset`（新しい世代）が来る。Pi は、どちらの順番でも最後に受け取った `map_epoch` に従えばよい
- これを受けたら、Pi は新しい `map_epoch` について、ローカル地図から世界座標への変換を推定し直す
- それまでに確定した障害物やマーカーの地図（緯度経度）は Pi 側にそのまま残す

### 4.6 `time_sync_req` / `time_sync_resp`（Pi ⇔ スマホ）
```json
{ "v": 1, "type": "time_sync_req", "id": 9, "pi_t1_ns": 1764835200123000000 }
{ "v": 1, "type": "time_sync_resp", "id": 9, "pi_t1_ns": 1764835200123000000, "phone_mono_ns": 987654321000, "phone_unix_ms": 1764835200130 }
```
- Pi が 1 Hz で送り、スマホは受信後すぐに返す。`phone_mono_ns` はスマホが受信した瞬間の値
- `id` と `pi_t1_ns` はそのまま返すので、Pi 側は自分の時計の値をそのまま入れてよい

### 4.7 `pi_status`（Pi → スマホ、1 Hz、任意）
```json
{ "v": 1, "type": "pi_status", "rtk": "fixed", "h_acc_m": 0.014, "sats": 24, "heading_source": "phone_compass", "mapped_obstacles": 12, "mapped_markers": 3 }
```
- スマホの画面に「RTK FIX」などを表示するためのもの。`rtk` の値は `none` / `single` / `float` / `fixed`

---

## 5. 時刻同期

- Pi のシステム時計は GNSS で合わせる（chrony。可能なら ZED-F9P の PPS 信号も使う）
- Pi は `time_sync_resp` を使い、往復時間（RTT）が最も小さかった直近 N 回のサンプルから、次の式でオフセットを推定する：
  `offset_ns = (pi_t1 + pi_t2) / 2 − phone_mono_ns`（`pi_t2` は受信時刻）
- スマホの観測時刻を Pi の時刻に直すときは `t_pi = t_mono_ns + offset_ns`
- 推定したオフセットのばらつきを `/phone/time_offset` に出し、目標は ±10 ms 以内とする

---

## 6. 座標系とジオリファレンス（Pi 側）

### 6.1 スマホのローカル地図座標（`phone_map`）
- 原点: マップ開始時のカメラ位置（の水平面への投影）
- `forward`: 開始時のカメラ視線を水平面に投影した方向
- `x`: forward に対して右方向
- 重力方向がそろっており、高さは推定した床からの値
- ROS 上では REP-103 に合わせて `x_ros = forward`、`y_ros = −x`、`z_ros = 上` に変換して `phone_map` フレームとして出す

### 6.2 世界座標
- ENU（東・北・上）のローカル直交座標。原点（`datum`）は `localizer` のパラメータ `datum`（緯度・経度・楕円体高）で与える。与えなければ、Pi 起動後に最初に得られた GNSS の位置（v0.8 までは「最初の RTK FIX」。屋内や FIX 前でも動かせるように変更。原点は `/localization/datum` に出すので、緯度経度の出力には影響しない）
- 出力は緯度経度（WGS84）と ENU の両方

### 6.3 `phone_map` → ENU の変換（`map_epoch` ごとに推定）
1. **方位オフセット** `θ = 真北基準のカメラ方位 − yaw_deg`
   - 初期段階: スマホのコンパスと VIO の yaw の差を、ゆっくり平均して求める（`status ≥ 2` のサンプルだけ使う。スマホ側の既存処理と同じ考え方）
   - 後期: RTK の軌跡と VIO の軌跡の2次元の位置合わせ（数 m 以上移動した後）。コンパスより安定する見込み。6軸モジュールは補助に使う
2. **平行移動**: 観測時刻のアンテナの ENU 位置にレバーアームの補正を加えて、カメラの ENU 位置を求め、`phone_map` 上のカメラ位置と一致させる
3. 障害物とマーカーの座標を `ENU = R(θ) · (p_local − cam_local) + cam_enu` で変換する

### 6.4 レバーアーム（Pi 側のパラメータ）
- `antenna_to_camera`: RTK アンテナからカメラまでのオフセット（車体の前方・右・上、m）。実測して `phone_bridge` の ROS パラメータで与える

---

## 7. Pi 側の ROS 2 構成（案）

| ノード | 役割 |
|---|---|
| `ublox_dgnss`（既存パッケージ） | ZED-F9P から `/fix` などを出す |
| `ntrip_client`（既存パッケージ） | RTCM 補正データを F9P に送る |
| `phone_bridge`（自作、Python） | WebSocket サーバ、時刻同期、JSON → ROS メッセージ変換 |
| `rover_localization`（自作、Python） | 6.3 の変換の推定（自己位置推定）。`f9p_gnss`（ZED-F9P のシリアル読み取りと NTRIP。`ublox_dgnss` の代わりにも使える）、`witmotion_compass`（6軸ではなく WitMotion の地磁気で方位）、`localizer`。詳細は `pi/README.md` |
| `geo_mapper`（自作、Python） | `localizer` の変換（tf `enu` → `phone_map`）を使った障害物・マーカーの変換、クラスタリング、地図の保存（GeoJSON / CSV） |

主なトピック:
- `/phone/pose`（`geometry_msgs/PoseStamped`、`phone_map`）
- `/phone/obstacles`、`/phone/markers`（自作メッセージパッケージ `phone_interfaces`）
- `/phone/compass_heading`（`std_msgs/Float64` または自作）
- `/map/obstacles_geo`、`/map/markers_geo`（緯度経度付き、自作）
- 地図の保存先: `~/maps/<日時>/obstacles.geojson`、`markers.geojson`
- `phone_bridge` が実際に出しているトピックと型の一覧は `pi/README.md` にあります（上の3つのほか、`/phone/ground`、`/phone/time_offset`、`/phone/hello`、`/phone/map_epoch`、`/phone/connected` と、`pi_status` の元にする `/pi/status`）

障害物のクラスタリングは、スマホ側の既存処理（半径 0.5 m、3回以上観測されたら確定）を出発点にし、RTK 精度に合わせて調整します。

---

## 8. スマホ側の改修項目（Android セッション向け）

- [x] `PiLink.kt`（OkHttp 4.12 の WebSocket、1→10 秒の自動再接続、2 秒ごとの ping で切断検知）。送信キューが 256 KB を超えたら `pose` を捨てる（障害物とマーカーは捨てない）
- [x] `INTERNET` 権限と `network_security_config.xml`（2章の注記を参照）
- [x] `DistanceRenderer` が GL スレッドから約 10 Hz で `LinkSample` を渡す（`onLinkSample`）
- [x] `CompassTracker.kt`（Pi 連携用のコンパス。記録機能からは独立）
- [x] `map_epoch`（地図リセットと ARCore セッション再開で増やす）と `map_reset`
- [x] 画面に接続状態と `pi_status` を表示。「Pi連携」ボタン（長押しで URL 設定）
- [x] 実機で `tools/fake_pi_server.py` と通信テスト（2026-12-04、USB 経由の `adb reverse`）: pose 10.0 Hz、obstacles 約 1.7 Hz、時刻同期の往復 2〜5 ms、アプリ再開時の `map_reset`、サーバー再起動後の自動再接続を確認
- [x] ArUco マーカー（ID 334、810）を映して `markers` を確認（2026-12-05）: 約 1.5 Hz（obstacles と同じ）、ID は正しく、位置はもっともらしい値。`observations` 2→198 の間で位置の動きは 1 cm 以内、`spread_m` 0.015 m
- [x] `PiLink.DEFAULT_URL` を `ws://192.168.50.1:8765/phone` に変える（v0.6）。保存済みの URL があるアプリは、長押しの画面で既定値に戻す
- [x] Pi 連携の通信は Wi-Fi に固定（AP にインターネットがなくても、モバイルデータ側に流れない）。研究室の Wi-Fi で確認済み、AP での確認はまだ
- [ ] Pi のアドレスが決まったら cleartext の許可をそのホストに絞る（v0.6 で AP 側は `192.168.50.1` に決定。研究室の Wi-Fi で試すときのアドレスも考慮する）

**Pi なしでのテスト:** `pip install websockets` を入れて `python tools/fake_pi_server.py` を PC で起動します。
- USB 接続なら `adb reverse tcp:8765 tcp:8765` を実行し、アプリの接続先を `ws://127.0.0.1:8765/phone` にする（Wi-Fi やファイアウォールの影響を受けない）
- Wi-Fi なら接続先を `ws://<PC の IP>:8765/phone` にする（Windows のファイアウォールで 8765 番の受信を許可する）

受信したメッセージ、送信レート、自己位置の送信間隔、時刻のずれが表示されます。

## 9. Pi 側の作業項目（Pi セッション向け）

1. `phone_interfaces`（メッセージ定義）、`phone_bridge`、`geo_mapper` のパッケージを作る
   - [x] `phone_interfaces`、`phone_bridge`（2026-12-05。`pi/ros2_ws/src/`）
   - [x] `rover_localization`（自己位置推定。6.3 の変換）（2026-12-10）。単体テスト 20 件、実機の GNSS とコンパス＋ダミーのスマホで動作確認。屋外での RTK FIX は確認済み（2026-12-17）。**実機のスマホでの確認はまだ**
   - [ ] `geo_mapper`
     - [x] RTK の軌跡の記録（2026-12-17）。`~/maps/<日時>/` に `track.csv`・`track.geojson`・`info.json`。モニターから記録の開始・停止
     - [x] 障害物とマーカーの変換、クラスタリング、保存（`obstacles.geojson`、`markers.geojson`、`observations.csv`）（2026-12-17）。ダミーのスマホで確認。**実機のスマホではまだ**
2. ダミーのスマホクライアント（このファイルの JSON 例を送る Python スクリプト）でテストする。スマホなしで開発を進めるため
   - [x] `ros2 run phone_bridge dummy_phone`（2026-12-05）。pose 10 Hz、obstacles 2 Hz、時刻同期（localhost で往復 1 ms 以下）、`map_reset`、トラッキング喪失、3 秒のタイムアウトと再接続を確認。自動テストは `colcon test --packages-select phone_bridge`
   - [x] 実機のスマホと `phone_bridge` の接続（2026-12-05、研究室の Wi-Fi 経由。Pi のログで確認）: pose 10.0 Hz、obstacles・markers 約 1.7 Hz、時刻同期の往復 約 5 ms、オフセットのばらつき 1〜2 ms、`map_reset` も反映
3. [ ] `ublox_dgnss` と `ntrip_client` の起動用 launch ファイルを作る
   - [x] `ros2 launch rover_gnss gnss.launch.py [ntrip:=true]`（2026-12-10。`pi/ros2_ws/src/rover_gnss/`）。NTRIP クライアントは `ublox_dgnss` 一式の `ntrip_client_node` を使う。接続先は Pi の `~/.config/pixeldepth-rover/ntrip.yaml`（リポジトリに入れない）
   - [ ] 受信機での動作確認（`ros-jazzy-ublox-dgnss` のインストールと udev ルールが先。`pi/README.md`）
4. [ ] chrony と GNSS による時刻同期を設定する
5. [ ] Pi を Wi-Fi アクセスポイントにする（192.168.50.1、v0.6 で変更）
   - [x] NetworkManager で切り替えるスクリプト `pi/network/wifi_ap.sh` と、元に戻す手順（`pi/README.md`）を用意（2026-12-05）
   - [ ] 実際に切り替える。内蔵 Wi-Fi を AP にすると研究室の Wi-Fi から外れるので、先に有線 LAN か USB Wi-Fi アダプターで別の経路を確保する（2026-12-05 時点ではどちらもなし）

`phone_bridge` の実行には `sudo apt install python3-websockets`（Ubuntu 24.04 では 10.4）が必要です。

### 9.1 リポジトリの共有（Pi が決まったら）
共有リポジトリは GitHub の private リポジトリ `MBARA-NO1/pixeldepth-rover` です。Android と Pi の両方のコードを1つのリポジトリで管理します（Pi 側は `pi/` 以下）。
```bash
sudo apt install gh            # Ubuntu 24.04 の公式リポジトリにある
gh auth login                  # GitHub.com → HTTPS → ブラウザまたはワンタイムコード
gh repo clone MBARA-NO1/pixeldepth-rover ~/pixeldepth-rover
mkdir -p ~/ros2_ws/src && ln -s ~/pixeldepth-rover/pi/ros2_ws/src/* ~/ros2_ws/src/   # パッケージができてから
```
- 仕様を変えたら、このファイルを更新してコミットし push する。もう一方のセッションは作業を始める前に `git pull` する
- Android 側と Pi 側の変更は、同じコミットに混ぜない

---

## 10. 未決事項

- [ ] 自作の地図の保存形式（GeoJSON のみか、ROS bag も残すか）
- [ ] 深度点群や占有グリッドそのものも Pi に送るか（v1 では送らない。帯域と必要性を見て判断）
- [ ] Wi-Fi の構成：Pi を AP にするか、別のルーターを使うか
- [ ] NTRIP の補正データの入手元（自前の基地局か、配信サービスか）
- [ ] 砂地で `MOUNT_HEIGHT_M` の事前値と床推定がそのまま通用するか（車体が沈んだり傾いたりする）
- [ ] 6軸コンパスモジュールの機種と、Pi への接続方法

---

## 変更履歴
- v0.10（2026-12-17）: Pi 側の進捗（屋外の RTK FIX を確認、`geo_mapper` の RTK の軌跡と、障害物・マーカーの地図を実装）。JSON の形式は変更なし
- v0.9（2026-12-10）: Pi 側に自己位置推定 `rover_localization` を追加（7章、9章）。ENU の原点の決め方を変更（6.2）。JSON の形式は変更なし
- v0.8（2026-12-10）: Pi 側の進捗（GNSS と NTRIP の launch ファイル `rover_gnss`）。JSON の形式は変更なし
- v0.7（2026-12-05）: Android 側の進捗（既定の接続先を `192.168.50.1` に変更、Pi 連携の通信を Wi-Fi に固定）。JSON の形式は変更なし
- v0.6（2026-12-05）: Pi の AP のアドレスを `192.168.4.1` から `192.168.50.1` に変更（研究室の Wi-Fi と重なるため）。SSID。実機のスマホと `phone_bridge` の接続確認の結果。JSON の形式は変更なし
- v0.5（2026-12-05）: `ground.source` を英字の固定値（`RANSAC` / `MOUNT_PRIOR`）に変更。`pose` の観測時刻が増え続けることを保証。`markers` の実機確認の結果
- v0.4（2026-12-05）: Pi 側の進捗を反映（`phone_interfaces`・`phone_bridge` を実装し、ダミーのスマホで確認）。ROS トピック一覧の参照先を追記。プロトコル（JSON の形式）は変更なし
- v0.3（2026-12-04）: 実機テストの結果を反映。観測時刻を ARCore の撮影時刻に変更し `t_source` を追加。再開時の `hello` と `map_reset` の順番、テスト手順
- v0.2（2026-12-04）: Android 側の実装に合わせて更新。`t_mono_ns` の定義（`Session.update()` 直後の時刻）、`pose.arcore_ts_ns` と `ground.source` の追加、cleartext 許可の範囲、`map_reset` を送るきっかけ、テスト用サーバー `tools/fake_pi_server.py`
- v0.1（2026-12-04）: 初案。既存コード（`OccupancyGridMapper`、`ArucoVerifier`、`GeoEnvironmentRecorder`）の出力をもとに作成
