# スマホ ⇔ Raspberry Pi インターフェース仕様（v0.15）

Pixel 6a アプリ（Android 側セッション）と Raspberry Pi 5（ROS 2 Jazzy 側セッション）の取り決めです。
**両セッションはこのファイルだけを共通の前提とします。** 変更したらバージョンを上げ、末尾の変更履歴に書いてください。

- 状態: 通信は ROS 2（スマホ側は jros2）。実機（Pixel 6a）と Pi（rover-d）を研究室の Wi-Fi でつないで確認済み（2026-12-10）。Pi 側の `rover_localization` と `geo_mapper` は実装済み（RTK の軌跡は屋外で確認。障害物・マーカーの地図は、ROS 2 版のダミーのスマホと模擬 GNSS で確認、2026-12-24）。実機のアプリ（Pixel 10a）・GNSS・コンパスとの統合は、静止状態で動作を確認（2026-12-24）。**走行での精度と、実機での障害物・マーカーの地図の確認はまだ**。Wi-Fi アクセスポイントへの切り替えもまだ（9章）
- 対象: Pixel 6a アプリ（ARCore Depth / ArUco / 床障害物マップ）、Pi 5（Ubuntu 24.04、ROS 2 Jazzy、simpleRTK2B = u-blox ZED-F9P）
- 利用環境: 屋外の砂地。スマホは地面から約 0.80 m の高さに固定（2026-12-24 に 0.40 m から変更。実測値が決まったら直す）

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

- **方式:** ROS 2（DDS）。スマホのアプリ自身が ROS 2 ノード（`pixel_phone`）になり、`/phone/...` のトピックを直接 publish する（v0.8 から。v0.7 までは WebSocket + JSON で、Pi の `phone_bridge` が ROS メッセージに変換していた）
  - スマホ側は [jros2](https://github.com/ihmcrobotics/jros2)（IHMC、Apache-2.0）。Fast-DDS 3.6 を Java から使うライブラリで、ROS 2 のインストールは要らない。Pi 側は ROS 2 Jazzy の既定（`rmw_fastrtps_cpp`）のままでつながる
  - メッセージの型は `phone_interfaces`（`pi/ros2_ws/src/phone_interfaces`）。Android 側はビルド時にここの `.msg` から Java クラスを生成する（`rosmsgs` モジュール）。**型を変えたら、Pi の再ビルドとアプリの再ビルドを両方行う**
- **ROS_DOMAIN_ID:** 既定は 0。アプリの「メニュー」で変えられる（Pi 側と同じ値にする）
- **ネットワーク:** Pi の AP（`192.168.50.1`、SSID `rover-d-link`）か研究室の Wi-Fi。DDS の相手探し（discovery）は UDP マルチキャスト（239.255.0.1、7400 番台のポート）を使う
  - v0.5 までは `192.168.4.1` でしたが、研究室の Wi-Fi（`icee-ds-student`）が `192.168.4.0/24` で、ルーター自体が `192.168.4.1` のため変更しました。Pi が有線などで研究室にもつながっているときにアドレスが重なるのを避けるためです
  - AP の SSID は `rover-d-link`。パスワードはリポジトリに入れず、Pi の `~/.config/pixeldepth-rover/wifi_ap.env` にだけ置きます
  - AP にはインターネットへの出口がありません。Android はモバイル回線を既定の経路のままにするので、スマホ側は Pi 連携中だけアプリ全体を Wi-Fi に結び付け（`bindProcessToNetwork`）、DDS も Wi-Fi のアドレスだけを使う。マルチキャストを受けるため `MulticastLock` も取る
  - 研究室の Wi-Fi ではマルチキャストが通ることを確認済み（2026-12-10）
- **再接続:** DDS が自動で行う。Wi-Fi のネットワークやアドレスが変わったときは、スマホがノードを作り直す
- **相手の生存確認:** Pi の `phone_bridge` が 1 Hz で `/phone/time_sync_req` を送り、スマホが答える。Pi は 3 秒答えがなければ「スマホ切断」（`/phone/connected` が false）、スマホは 3 秒要求が来なければ「Pi応答なし」と表示する
- **前方互換:** メッセージの型にフィールドを足すと型が変わり、古い側とは通信できなくなる（DDS の型の一致）。型を変えるときはこのファイルの版を上げ、両側を同時に更新する

> Android 側: `INTERNET`、`ACCESS_NETWORK_STATE`、`CHANGE_WIFI_MULTICAST_STATE` 権限。HTTP や WebSocket の通信はなくなったので、cleartext は禁止に戻した（`network_security_config.xml`）。
>
> アプリでの操作: 「メニュー」で Pi連携の ON/OFF と ROS_DOMAIN_ID を変更（設定は保存される）。アプリが画面から外れるとノードを閉じ、戻ると作り直します。

---

## 3. 共通ルール

### 3.1 単位と表記
- 長さは m、角度は **度**、時刻は下記の通り
- 方位と yaw は **上から見て時計回りを正**（コンパスの方位と同じ向き）
- 値がない場合、実数は NaN、個数や時間などの整数は -1（ROS のメッセージには null がないため）

### 3.2 観測メッセージ共通のフィールド
観測を運ぶメッセージ（`CompassHeading`、`GroundEstimate`、`ObstacleArray`、`MarkerArray`、`PhoneHello`）は `header` と `phone`（`PhoneStamp`）を持ちます。`PoseStamped` は標準の型なので `header` だけです（同じフレームの `CompassHeading` と `header.stamp` が一致します）。

| フィールド | 意味 |
|---|---|
| `header.stamp` | 観測時刻。時刻同期済みなら Pi の時計（`phone_mono_ns + offset_ns`）、まだならスマホの壁時計 |
| `header.frame_id` | `phone_map`（`PhoneHello` と `MapEpoch` は空） |
| `phone.map_epoch` | ローカル地図の世代番号。原点が変わったら（ARCore セッションの再開、マップのリセット）1 増やす |
| `phone.seq` | 観測の通し番号。同じフレームから作ったメッセージ（pose・compass・ground）は同じ番号。リンク開始ごとに 0 から |
| `phone.phone_mono_ns` | 観測時刻（スマホの `SystemClock.elapsedRealtimeNanos()`） |
| `phone.phone_unix_ms` | 観測時刻（スマホの `System.currentTimeMillis()`） |
| `phone.time_synced` | `header.stamp` が Pi の時計かどうか |

v0.7 まであった `v`、`type`、`arcore_ts_ns`、`t_source` はなくなりました（型と トピック名で区別できるため。ARCore の生の時刻はスマホの記録 CSV に残ります）。

**観測時刻とは:** 元になった ARCore フレームの撮影時刻のことで、送信時刻ではありません。
ARCore の仕様ではフレームのタイムスタンプの時計の基準は決まっていません。ただ、Pixel 6a で実測したところ（2026-12-04）`elapsedRealtimeNanos` と同じ時計で、`Session.update()` が返る **150〜180 ms 前**の値でした。
そこでスマホは、`update()` 直後の時刻との差が 0〜1 秒に収まるときは ARCore の値を観測時刻に使います。収まらないときは `update()` 直後の時刻を使います。`phone_unix_ms` も同じだけずらしてあります。
`/phone/pose` の観測時刻は必ず増え続けます。`update()` の時刻から ARCore の時刻に切り替わる瞬間は時刻が戻るため、時刻が前の pose 以下になるフレームは送りません。
`/phone/obstacles` と `/phone/markers` の観測時刻は、その地図スナップショットを作ったフレームの時刻です（同じ規則）。

---

## 4. トピック

QoS は特記がなければ RELIABLE・VOLATILE・KEEP_LAST 10（rclpy の既定と同じ）。「ラッチ」は TRANSIENT_LOCAL・深さ 1 で、後から購読したノードにも最後の1件が届く。

| トピック | 型 | 向き | 頻度 |
|---|---|---|---|
| `/phone/hello` | `phone_interfaces/PhoneHello` | スマホ → Pi | リンク開始時（ラッチ） |
| `/phone/map_epoch` | `phone_interfaces/MapEpoch` | スマホ → Pi | リンク開始時と変化時（ラッチ） |
| `/phone/pose` | `geometry_msgs/PoseStamped` | スマホ → Pi | 約 10 Hz、トラッキング中だけ |
| `/phone/compass_heading` | `phone_interfaces/CompassHeading` | スマホ → Pi | 約 10 Hz、コンパスが使えるとき |
| `/phone/ground` | `phone_interfaces/GroundEstimate` | スマホ → Pi | 約 10 Hz、トラッキング中だけ |
| `/phone/obstacles` | `phone_interfaces/ObstacleArray` | スマホ → Pi | 最大 2 Hz |
| `/phone/markers` | `phone_interfaces/MarkerArray` | スマホ → Pi | 最大 2 Hz、ArUco が1つ以上登録されているとき |
| `/phone/time_sync_req` | `phone_interfaces/TimeSyncRequest` | Pi → スマホ | 1 Hz |
| `/phone/time_sync_resp` | `phone_interfaces/TimeSyncResponse` | スマホ → Pi | 要求ごと |
| `/phone/time_offset` | `phone_interfaces/TimeOffset` | Pi → スマホ（ほかのノードも使う） | 応答ごと |
| `/phone/geo_transform` | `phone_interfaces/GeoTransform` | Pi → スマホ | 2 Hz（`localizer` が出す） |
| `/phone/connected` | `std_msgs/Bool` | Pi | 変化時（ラッチ） |
| `/pi/status` | `phone_interfaces/PiStatus` | Pi → スマホ | 約 1 Hz（`geo_mapper` などが出す） |
| `/pi/monitor_url` | `std_msgs/String` | Pi → スマホ | latched。Pi の Web モニターの URL（Pi の IPv4 アドレスごとに 1 行）。スマホは自分に近いアドレスを選んで、アプリの中で開く |

座標はすべて `phone_map`（6.1、REP-103: x = 前、y = 左、z = 上）。スマホのローカル座標（x = 右、forward）からの変換はスマホが行う（`x_ros = forward`、`y_ros = −x`。yaw は時計回り → 反時計回り）。

### 4.1 `/phone/hello`
- `device`（`Build.MODEL`）、`app_version`、`mount_height_m`（0.80）、`map_cell_m`（0.10）、`aruco_dictionary`（`DICT_7X7_1000`）、`aruco_side_m`（0.20）、`max_mapping_range_m`（3.5）
- `config_json`: 同じ設定の JSON。型を変えずに設定を足すときはここに入れる

### 4.2 `/phone/pose`、`/phone/compass_heading`、`/phone/ground`
- `pose`: カメラの位置（`z` = 床からの高さ）と向き（yaw だけ）。トラッキングを失っている間は出さない
- `compass_heading`: **カメラの視線方向**の方位（`GeoEnvironmentRecorder` と同じ定義、時計回りが正の度）と、同じフレームの VIO の yaw（`vio_yaw_deg`）。`status` は Android の `SENSOR_STATUS_*`（0〜3）。カメラが真上・真下を向いてコンパスが使えないときは出さない。トラッキングを失っている間は `tracking: false`、`vio_yaw_deg` は NaN
- 偏角の補正（磁北→真北）にはスマホ側の位置が必要です。スマホは位置権限があれば端末の最終位置で偏角を計算し、なければ `declination_deg` と `true_heading_deg` を NaN にします。その場合は Pi 側が RTK の位置から計算します
- コンパスは `CompassTracker` から取り、GPS 記録ボタンの ON/OFF とは関係なく動く
- `ground`: `GroundEstimate` から抜粋。`source` は床推定の方法で、`RANSAC`（床を推定できている。`fit_valid: true`）か `MOUNT_PRIOR`（推定できず、取り付け高さを仮定）のどちらか

### 4.3 `/phone/obstacles`
- `obstacles` は `OccupancyMapSnapshot.obstacles`（`GroundObstacle`）。`position` は床の上（z = 0）
- **注意:** スマホ側の障害物 `id` はスナップショットごとに距離順で振り直されるため、同じ物体でも ID が変わります。そのため送信しません。同じ物体かどうかの判定（クラスタリング）は Pi 側で行います
- `camera` は、このスナップショットを作った時点でのカメラ位置（pose との対応づけを不要にするため）
- 新しいスナップショットができたときだけ送る（最大 2 Hz）。障害物が 0 個でも空の配列で送る（その範囲に障害物がないという情報になる）

### 4.4 `/phone/markers`
- `MarkerLandmark`（ArUco の `id` は物理的に固定なので、そのまま一意の ID として使える）。`position.z` はマーカーの高さ
- 位置は、スマホ側で距離の二乗の逆数で重み付けした平均。`spread_m` が品質の目安になる

### 4.5 `/phone/map_epoch`
- `reason`: 地図リセットボタン（`map_reset_by_user`）、アプリが画面に戻ったときの ARCore セッション再開（`arcore_session_resumed`）、リンク開始時（`hello`）
- アプリ再開時は、リンク開始が ARCore の再開より先に済むことがあり、`hello`（古い世代）の直後に新しい世代が来る。Pi は最後に受け取った `map_epoch` に従えばよい
- これを受けたら、Pi は新しい `map_epoch` について、ローカル地図から世界座標への変換を推定し直す
- それまでに確定した障害物やマーカーの地図（緯度経度）は Pi 側にそのまま残す

### 4.6 `/phone/time_sync_req` / `/phone/time_sync_resp`
- Pi（`phone_bridge`）が 1 Hz で `id` と `pi_t1_ns`（送信直前の Pi の時計）を送り、スマホは受信後すぐに同じ `id` と `pi_t1_ns`、受信した瞬間の `phone_mono_ns` と `phone_unix_ms` を返す
- Pi はオフセットを推定して `/phone/time_offset` に出す（5章）。スマホはそれを購読し、`valid` な最新の値（30 秒以内）で `header.stamp` を Pi の時計に直す

### 4.7 `/pi/status`
- スマホの画面に「RTK FIX」などを表示するためのもの。スマホが直接購読する（v0.7 までは `phone_bridge` が `pi_status` として転送していた）
- `rtk` の値は `none` / `single` / `float` / `fixed`。値がないときは `h_acc_m` が NaN、整数は -1
- 3 秒更新がなければ、スマホは「Pi状態 受信なし」と表示する

### 4.8 `/phone/geo_transform`
- スマホの画面の地図を、GPS の位置と方位で表示するためのもの。`phone_map` → ENU の変換（`theta_deg`、`east_m`、`north_m`）を `localizer` が出す
- 方位は、RTK の軌跡から求めたもの（`trajectory`）があればそれだけを使い、なければ GNSS の進行方向と VIO の移動の向きの差（`course`、FIX 不要）を使う（どちらも `heading_from_gnss: true`）。まだなければコンパスの値を仮に使い（`false`）、スマホは「仮:コンパス」と表示する。**止まったままでは GPS から方位は求まらない**（RTK FIX なら 2 m 以上、FIX なしなら 0.3 m/s 以上で数秒の移動が必要。6.3）
- スマホは、`valid` で、3 秒以内に届き、`map_epoch` が今の世代と同じときだけ使う。地図は北が上になり、GPS の軌跡（精度 1.0 m 以内の点）も描く。使えないときは、ローカル座標（起動時の正面が上）の表示に戻る
- 変わるのは画面の表示だけ。スマホが送る観測とスマホ内の記録ファイルは、これまでどおりローカル座標

---

## 5. 時刻同期

- Pi のシステム時計は GNSS で合わせる（chrony。可能なら ZED-F9P の PPS 信号も使う）
- Pi は `/phone/time_sync_resp` を使い、往復時間（RTT）が最も小さかった直近 N 回のサンプルから、次の式でオフセットを推定する：
  `offset_ns = (pi_t1 + pi_t2) / 2 − phone_mono_ns`（`pi_t2` は受信時刻）
- スマホの観測時刻を Pi の時刻に直すときは `t_pi = phone_mono_ns + offset_ns`。v0.8 からはスマホが `/phone/time_offset` を購読して自分で直し、`header.stamp` に入れる
- 統合は Pi 側で、観測時刻どうしを合わせて行う。GNSS は受信時刻ではなく受信機の測位時刻（iTOW）を Pi の時計に直して使う。スマホのデータは約 0.12 秒遅れて届くので、GNSS とコンパスは、同じ時刻の VIO が届くまで待って組み合わせる
- 推定したオフセットとばらつきを `/phone/time_offset` に出し、目標は ±10 ms 以内とする。実測は研究室の Wi-Fi で ±1〜5 ms（2026-12-10）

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
2. **平行移動**: 観測時刻のアンテナの ENU 位置にレバーアームの補正を加えて、カメラの ENU 位置を求め、`phone_map` 上のカメラ位置と一致させる。すぐに合わせるのは RTK FIX のときだけ。FIX 以外の GNSS は止まっていても流れるので、動きは VIO を優先する。軌跡合わせ（1.）にも FIX だけを使う
3. 障害物とマーカーの座標を `ENU = R(θ) · (p_local − cam_local) + cam_enu` で変換する

### 6.4 レバーアーム（Pi 側のパラメータ）
- `antenna_to_camera`: RTK アンテナからカメラまでのオフセット（車体の前方・右・上、m）。実測して `localizer`（`rover_localization`）の ROS パラメータで与える

---

## 7. Pi 側の ROS 2 構成（案）

| ノード | 役割 |
|---|---|
| `ublox_dgnss`（既存パッケージ） | ZED-F9P から `/fix` などを出す |
| `ntrip_client`（既存パッケージ） | RTCM 補正データを F9P に送る |
| `phone_bridge`（自作、Python） | 時刻同期（`/phone/time_offset`）とスマホの生存確認（`/phone/connected`）。v0.8 で WebSocket と JSON の変換はなくなった |
| `rover_localization`（自作、Python） | 6.3 の変換の推定（自己位置推定）。`f9p_gnss`（ZED-F9P のシリアル読み取りと NTRIP。`ublox_dgnss` の代わりにも使える）、`witmotion_compass`（6軸ではなく WitMotion の地磁気で方位）、`localizer`。詳細は `pi/README.md` |
| `geo_mapper`（自作、Python） | `localizer` の変換（tf `enu` → `phone_map`）を使った障害物・マーカーの変換、クラスタリング、地図の保存（GeoJSON / CSV） |

主なトピック:
- `/phone/pose`（`geometry_msgs/PoseStamped`、`phone_map`）
- `/phone/obstacles`、`/phone/markers`（自作メッセージパッケージ `phone_interfaces`）
- `/phone/compass_heading`（自作 `CompassHeading`）
- `/map/obstacles_geo`、`/map/markers_geo`（緯度経度付き、自作）
- 地図の保存先: `~/maps/<日時>/obstacles.geojson`、`markers.geojson`
- スマホと `phone_bridge` が出すトピックの一覧は 4章にあります

障害物のクラスタリングは、スマホ側の既存処理（半径 0.5 m、3回以上観測されたら確定）を出発点にし、RTK 精度に合わせて調整します。

---

## 8. スマホ側の改修項目（Android セッション向け）

- [x] `PiLink.kt`（v0.7 まで: OkHttp 4.12 の WebSocket）。実機で `tools/fake_pi_server.py` と通信テスト（2026-12-04）、ArUco の `markers` も確認（2026-12-05、ID 334・810、`observations` 2→198 で位置の動きは 1 cm 以内、`spread_m` 0.015 m）
- [x] `DistanceRenderer` が GL スレッドから約 10 Hz で `LinkSample` を渡す（`onLinkSample`）
- [x] `CompassTracker.kt`（Pi 連携用のコンパス。記録機能からは独立）
- [x] `map_epoch`（地図リセットと ARCore セッション再開で増やす）
- [x] v0.8: `PiLink.kt` を jros2（`us.ihmc:jros2-android:1.5.1`）に置き換え（2026-12-10）
  - `rosmsgs` モジュールが `pi/ros2_ws/src/phone_interfaces` から Java クラスを生成する（jros2 の Gradle プラグイン）
  - Wi-Fi のネットワークとアドレスを監視し、変わったらノードを作り直す。Pi 連携中はアプリ全体を Wi-Fi に結び付け、DDS も Wi-Fi のアドレスだけを使う。`MulticastLock` を取る
  - `minSdk` を 24 から 26 に上げ、core library desugaring を有効にした（jros2 の要件）。ABI は arm64-v8a のみ（OpenCV が arm64 のみのため）
  - `libc++_shared.so` は jros2 にも入っているが、アプリ側の新しいもの（clang 21）を使う（`pickFirsts`）
  - 「Pi連携」ボタンの長押しは ROS_DOMAIN_ID の設定に変更
  - cleartext は禁止に戻した（HTTP と WebSocket の通信がなくなったため）
- [x] v0.8: 実機で rover-d と通信（2026-12-10、研究室の Wi-Fi）。4章の全トピックと、`/pi/status` の表示を確認
  - 時刻の実測（30 秒、Pi で受信時刻 − `header.stamp`）: pose 10.0 Hz で 150〜292 ms（中央 175 ms）、obstacles 1.7 Hz で 161〜335 ms（中央 247 ms）。うち 150〜180 ms は ARCore の撮影から `update()` までの遅れ（3.2）なので、通信と送信処理の分は中央で 10 ms 程度。全件 `time_synced = true`、`header.stamp` は `phone_mono_ns + offset_ns` と一致。オフセットのばらつき 0.7 ms、往復 3.4 ms
- [ ] Pi の AP（`rover-d-link`）で確認する
- [ ] Android 17 がデバッグ版の起動時に「16 KB アライメントではありません」と警告する（jros2 のネイティブライブラリ）。Pixel 6a は 4 KB ページなので動作には影響しない。16 KB ページの端末に載せるときは jros2 側の対応を確認する

**Pi なしでのテスト:** ROS 2 Jazzy の入った PC か Pi で `ros2 launch phone_bridge phone_bridge.launch.py` を起動し、同じネットワークにスマホをつなぐ。`ros2 topic echo /phone/pose` などで中身を確認できる。v0.7 までの `tools/fake_pi_server.py`（WebSocket）は削除した。
- jros2 だけを確かめる小さなアプリが `prototypes/jros2_probe/` にある（README に手順と結果）

## 9. Pi 側の作業項目（Pi セッション向け）

1. `phone_interfaces`（メッセージ定義）、`phone_bridge`、`geo_mapper` のパッケージを作る
   - [x] `phone_interfaces`、`phone_bridge`（2026-12-05。`pi/ros2_ws/src/`）
   - [x] `rover_localization`（自己位置推定。6.3 の変換）（2026-12-10）。単体テスト 20 件、実機の GNSS とコンパス＋ダミーのスマホで動作確認。屋外での RTK FIX は確認済み（2026-12-17）。**実機のスマホでの確認はまだ**
   - [ ] `geo_mapper`
     - [x] RTK の軌跡の記録（2026-12-17）。`~/maps/<日時>/` に `track.csv`・`track.geojson`・`info.json`。モニターから記録の開始・停止
     - [x] 障害物とマーカーの変換、クラスタリング、保存（`obstacles.geojson`、`markers.geojson`、`observations.csv`）（2026-12-17）。ダミーのスマホで確認。**実機のスマホではまだ**
2. ダミーのスマホ（アプリと同じトピックを出す ROS 2 ノード）でテストする。スマホなしで開発を進めるため
   - [x] `ros2 run phone_bridge dummy_phone`（2026-12-05）。pose 10 Hz、obstacles 2 Hz、時刻同期（localhost で往復 1 ms 以下）、`map_reset`、トラッキング喪失、3 秒のタイムアウトと再接続を確認。自動テストは `colcon test --packages-select phone_bridge`。v0.8 で ROS 2 ノードに書き換えた（2026-12-10）
   - [x] 実機のスマホと `phone_bridge` の接続（2026-12-05、研究室の Wi-Fi 経由。Pi のログで確認）: pose 10.0 Hz、obstacles・markers 約 1.7 Hz、時刻同期の往復 約 5 ms、オフセットのばらつき 1〜2 ms、`map_reset` も反映
   - [x] jros2 のアプリと `phone_bridge` の接続（2026-12-10、研究室の Wi-Fi 経由。結果は 8章）
   - [x] ROS 2 版の `dummy_phone` と `rover_localization`・`geo_mapper` の通し確認（2026-12-24、rover-d、GNSS はノイズのない模擬信号）: 静止（途中で地図リセット）と約 12 m の走行で、障害物とマーカーが正しい位置に出た。座標変換とデータの受け渡しの確認で、精度の確認ではない
   - [x] 実機の jros2 のアプリ（Pixel 10a）・GNSS・コンパスと `localizer` の同時動作（2026-12-24、静止、RTK は float）。方位は ±30° で、`geo_mapper` は精度不足のデータを捨てるため地図は空。記録は `docs/field_tests/2026-12-24.md`
   - [ ] 同じ構成で、RTK FIX での走行と、障害物・マーカーの地図
3. [ ] `ublox_dgnss` と `ntrip_client` の起動用 launch ファイルを作る
   - [x] `ros2 launch rover_gnss gnss.launch.py [ntrip:=true]`（2026-12-10。`pi/ros2_ws/src/rover_gnss/`）。NTRIP クライアントは `ublox_dgnss` 一式の `ntrip_client_node` を使う。接続先は Pi の `~/.config/pixeldepth-rover/ntrip.yaml`（リポジトリに入れない）
   - [ ] 受信機での動作確認（`ros-jazzy-ublox-dgnss` のインストールと udev ルールが先。`pi/README.md`）
4. [ ] chrony と GNSS による時刻同期を設定する
5. [ ] Pi を Wi-Fi アクセスポイントにする（192.168.50.1、v0.6 で変更）
   - [x] NetworkManager で切り替えるスクリプト `pi/network/wifi_ap.sh` と、元に戻す手順（`pi/README.md`）を用意（2026-12-05）
   - [ ] 実際に切り替える。内蔵 Wi-Fi を AP にすると研究室の Wi-Fi から外れるので、先に有線 LAN か USB Wi-Fi アダプターで別の経路を確保する（2026-12-05 時点ではどちらもなし）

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
- v0.15（2026-12-24）: `/pi/monitor_url` を追加し、Pi の Web モニターをアプリの中で開けるようにした。既存の型は変更なし
- v0.14（2026-12-24）: 移動の向きから方位を求める `course` を追加し、軌跡合わせを 2 m から使う（4.8）。`heading_source` の値が 1 つ増えるだけで、型は変更なし
- v0.13（2026-12-24）: `/phone/geo_transform`（`GeoTransform`）を追加し、スマホの地図を GPS の位置と方位で表示する（4.8）。既存の型は変更なし
- v0.12（2026-12-24）: スマホの取り付け高さを 0.40 m から約 0.80 m に変更（`hello` の `mount_height_m`、アプリの床推定が受け付ける高さ 0.65〜1.00 m）。実機の統合の結果を追記。メッセージの型は変更なし
- v0.11（2026-12-24）: 2 つに分かれていた仕様を統合。スマホ側の v0.8（ROS 2 / jros2）と、Pi 側の v0.8〜v0.10（`rover_gnss`、`rover_localization`、`geo_mapper`）をまとめた。メッセージの型は jros2 側の v0.8 から変更なし。スマホ側の v0.8 で抜けていた 9章を戻し、WebSocket の記述を外した。`antenna_to_camera` は `localizer` のパラメータに訂正（6.4）
- v0.10（2026-12-17）: Pi 側の進捗（屋外の RTK FIX を確認、`geo_mapper` の RTK の軌跡と、障害物・マーカーの地図を実装）。JSON の形式は変更なし
- v0.9（2026-12-10）: Pi 側に自己位置推定 `rover_localization` を追加（7章、9章）。ENU の原点の決め方を変更（6.2）。JSON の形式は変更なし
- v0.8・Pi 側（2026-12-10）: Pi 側の進捗（GNSS と NTRIP の launch ファイル `rover_gnss`）。JSON の形式は変更なし
- v0.8・スマホ側（2026-12-10）: 通信を WebSocket + JSON から ROS 2（DDS）に変更。スマホが jros2 で `/phone/...` を直接 publish し、`/pi/status` と `/phone/time_offset` を直接購読する。時刻同期は `TimeSyncRequest` / `TimeSyncResponse` のトピックで行い、`header.stamp` の時刻合わせはスマホ側に移した。`phone_bridge` は時刻同期と生存確認だけになった。接続先の設定は URL から ROS_DOMAIN_ID に変更。値がないときは null ではなく NaN / -1
- v0.7（2026-12-05）: Android 側の進捗（既定の接続先を `192.168.50.1` に変更、Pi 連携の通信を Wi-Fi に固定）。JSON の形式は変更なし
- v0.6（2026-12-05）: Pi の AP のアドレスを `192.168.4.1` から `192.168.50.1` に変更（研究室の Wi-Fi と重なるため）。SSID。実機のスマホと `phone_bridge` の接続確認の結果。JSON の形式は変更なし
- v0.5（2026-12-05）: `ground.source` を英字の固定値（`RANSAC` / `MOUNT_PRIOR`）に変更。`pose` の観測時刻が増え続けることを保証。`markers` の実機確認の結果
- v0.4（2026-12-05）: Pi 側の進捗を反映（`phone_interfaces`・`phone_bridge` を実装し、ダミーのスマホで確認）。ROS トピック一覧の参照先を追記。プロトコル（JSON の形式）は変更なし
- v0.3（2026-12-04）: 実機テストの結果を反映。観測時刻を ARCore の撮影時刻に変更し `t_source` を追加。再開時の `hello` と `map_reset` の順番、テスト手順
- v0.2（2026-12-04）: Android 側の実装に合わせて更新。`t_mono_ns` の定義（`Session.update()` 直後の時刻）、`pose.arcore_ts_ns` と `ground.source` の追加、cleartext 許可の範囲、`map_reset` を送るきっかけ、テスト用サーバー `tools/fake_pi_server.py`
- v0.1（2026-12-04）: 初案。既存コード（`OccupancyGridMapper`、`ArucoVerifier`、`GeoEnvironmentRecorder`）の出力をもとに作成
