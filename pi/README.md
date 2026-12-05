# Pi 側（Raspberry Pi 5 / Ubuntu 24.04 / ROS 2 Jazzy）

スマホとの取り決めは `../PHONE_PI_INTERFACE.md` だけです。この下は、その 9 章の作業項目の実装です。

## 進捗（2026-12-05 時点、仕様書 9 章）

| 項目 | 内容 | 状態 |
|---|---|---|
| 1. `phone_interfaces` | メッセージ定義 | 実装済み |
| 1. `phone_bridge` | WebSocket サーバ（`ws://<Pi>:8765/phone`）、時刻同期、JSON → ROS 2 メッセージ | 実装済み。ダミーのスマホで確認済み。**実機のスマホとは未接続** |
| 1. `geo_mapper` | 6 章の変換、障害物のクラスタリング、地図の保存 | 未着手 |
| 2. ダミーのスマホ | `ros2 run phone_bridge dummy_phone` と自動テスト（8 件） | 済 |
| 3. `ublox_dgnss`・`ntrip_client` の launch | | 未着手 |
| 4. chrony と GNSS による時刻同期 | | 未着手 |
| 5. Pi の Wi-Fi アクセスポイント化（192.168.4.1） | | 未着手 |

- この Pi（`rover-d`）には `python3-websockets` がまだ入っていません。下の「準備」の `apt install` をしてから起動してください（テストは同じ 10.4 で実施）
- `antenna_to_camera`（6.4）は `phone_bridge` のパラメータとして宣言してあるだけで、使うのは `geo_mapper`（未着手）です

## 準備とビルド

```bash
sudo apt install python3-websockets     # Ubuntu 24.04 の 10.4。phone_bridge の実行に必要
cd ~/pixeldepth-rover/pi/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
（ビルド方法を `--symlink-install` の有無で切り替えたときは、`build/ install/ log/` を消してからビルドし直す）

## 起動

```bash
ros2 launch phone_bridge phone_bridge.launch.py          # 設定: phone_bridge/config/phone_bridge.yaml
```

## スマホなしでのテスト（9 章 項目 2）

```bash
# 別の端末で。仕様の JSON 例の形で hello / pose 10 Hz / obstacles 2 Hz / markers 2 Hz を送り、time_sync に答える
ros2 run phone_bridge dummy_phone --duration 30
# 事象を起こす: 地図リセット、トラッキング喪失、無通信（3 秒でタイムアウト → 再接続）、コンパスなし
ros2 run phone_bridge dummy_phone --map-reset-at 10 --tracking-loss 5:2 --silence 15:5 --no-compass
```
`dummy_phone` は websockets だけで動くので、PC から `--url ws://<Pi の IP>:8765/phone` でもつなげます。

自動テスト（プロトコル部分の単体テストと、ブリッジとダミーのスマホを 1 プロセスでつなぐ結合テスト）:
```bash
colcon test --packages-select phone_bridge --event-handlers console_direct+
colcon test-result --verbose
```

## トピック

| トピック | 型 | 内容 |
|---|---|---|
| `/phone/pose` | `geometry_msgs/PoseStamped` | `phone_map`（REP-103: x 前、y 左、z 上）。tracking 中だけ |
| `/phone/compass_heading` | `phone_interfaces/CompassHeading` | コンパス（度、時計回り）と同じフレームの VIO yaw |
| `/phone/ground` | `phone_interfaces/GroundEstimate` | 床推定 |
| `/phone/obstacles` | `phone_interfaces/ObstacleArray` | 障害物スナップショット（0 個でも出る） |
| `/phone/markers` | `phone_interfaces/MarkerArray` | ArUco ランドマーク |
| `/phone/time_offset` | `phone_interfaces/TimeOffset` | スマホ時計 → Pi 時計のオフセットとばらつき |
| `/phone/hello` | `phone_interfaces/PhoneHello` | latched |
| `/phone/map_epoch` | `phone_interfaces/MapEpoch` | latched、変わったときだけ |
| `/phone/connected` | `std_msgs/Bool` | latched、3 秒受信がなければ false |
| `/pi/status`（購読） | `phone_interfaces/PiStatus` | これを `pi_status` としてスマホに 1 Hz で送る。3 秒以上古いときは `rtk: "none"` |

- `header.stamp` は観測時刻を Pi の時計に直したもの（`t_mono_ns + offset`）。時刻同期がまだのとき（接続後の数秒）は Pi の受信時刻で、`phone.time_synced = false`
- 値がない（JSON の `null`）ときは、実数は NaN、整数は -1
- 接続は 1 本だけ。新しい接続が来たら古い接続を閉じる（再接続が古い接続のタイムアウトより先に来ることがあるため）
