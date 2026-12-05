# Pi 側（Raspberry Pi 5 / Ubuntu 24.04 / ROS 2 Jazzy）

スマホとの取り決めは `../PHONE_PI_INTERFACE.md` だけです。この下は、その 9 章の作業項目の実装です。

## 進捗（2026-12-05 時点、仕様書 v0.6 の 9 章）

| 項目 | 内容 | 状態 |
|---|---|---|
| 1. `phone_interfaces` | メッセージ定義 | 実装済み |
| 1. `phone_bridge` | WebSocket サーバ（`ws://<Pi>:8765/phone`）、時刻同期、JSON → ROS 2 メッセージ | 実装済み。ダミーのスマホと、実機の Pixel 6a（研究室の Wi-Fi 経由）で確認済み |
| 1. `geo_mapper` | 6 章の変換、障害物のクラスタリング、地図の保存 | 未着手 |
| 2. ダミーのスマホ | `ros2 run phone_bridge dummy_phone` と自動テスト（8 件） | 済 |
| 3. `ublox_dgnss`・`ntrip_client` の launch | | 未着手 |
| 4. chrony と GNSS による時刻同期 | | 未着手 |
| 5. Pi の Wi-Fi アクセスポイント化（**192.168.50.1**） | `network/wifi_ap.sh`（下の「Wi-Fi アクセスポイント」） | 準備済み。**まだ切り替えていない**（研究室の Wi-Fi 以外の経路がないため） |

- 実機のスマホとの接続（2026-12-05、Pi のログより）: pose 10.0 Hz、obstacles・markers 約 1.7 Hz、時刻同期の往復 約 5 ms、オフセットのばらつき 1〜2 ms（再接続直後の数秒は 20 ms 程度）、`map_reset` も反映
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

## Wi-Fi アクセスポイント（仕様書 2 章、9 章 項目 5）

| 項目 | 値 |
|---|---|
| SSID | `rover-d-link` |
| パスワード | Pi の `~/.config/pixeldepth-rover/wifi_ap.env` だけに置く（パーミッション 600。**リポジトリに入れない**） |
| Pi のアドレス | `192.168.50.1/24`。スマホには DHCP で `192.168.50.x` が配られる（NetworkManager の `shared`） |
| 周波数 | 2.4 GHz、チャンネル 6（屋外での届く距離を優先） |
| スマホの接続先 | `ws://192.168.50.1:8765/phone` |
| NetworkManager の接続名 | `rover-ap`（研究室の Wi-Fi は `icee-ds-student`） |

**なぜ 192.168.4.1 ではないか:** 研究室の Wi-Fi が `192.168.4.0/24` で、ルーター自体が `192.168.4.1` です。
Pi が有線 LAN などで研究室にもつながっているとアドレスが重なり、通信も ssh もおかしくなります。

### 注意: 切り替えると研究室の Wi-Fi から外れる
Pi 5 の内蔵 Wi-Fi（`wlan0`）は、AP と研究室の Wi-Fi のどちらか一方にしかなれません。AP にしている間は、`wlan0` 経由の ssh は切れ、`git pull` や `apt` も使えません。
**先に別の経路を用意してから切り替えます。**
- 有線 LAN（`eth0`）を研究室のネットワークにつなぐ。または USB Wi-Fi アダプターで研究室の Wi-Fi につなぐ
- その経路で ssh できることを確かめてから、その ssh から切り替える
- `wifi_ap.sh ap` は、`wlan0` 以外に IPv4 アドレスを持つインターフェースがないと切り替えを拒否します。`192.168.50.x` がほかのインターフェースにある（サブネットが重なる）ときも拒否します

最後の手段: 別の経路がなくても、AP に PC をつないで `ssh student@192.168.50.1` で入れます（`--force` で切り替えた場合）。

### 手順
```bash
cd ~/pixeldepth-rover
sudo pi/network/wifi_ap.sh create    # 初回だけ。接続プロファイル rover-ap と、ufw の許可（wlan0 の DHCP・DNS・8765・22）
sudo pi/network/wifi_ap.sh ap        # wlan0 を AP に切り替える（上の確認つき）
pi/network/wifi_ap.sh status
```
現地で、電源を入れたら AP で起動させたいとき（研究室に戻ったら必ず `boot-lab` に戻す）:
```bash
sudo pi/network/wifi_ap.sh boot-ap   # 再起動後は AP（rover-ap を自動接続、icee-ds-student は自動接続しない）
sudo pi/network/wifi_ap.sh boot-lab  # 再起動後は研究室の Wi-Fi（元の設定）
```

### 研究室の Wi-Fi に戻す
```bash
sudo pi/network/wifi_ap.sh lab       # rover-ap を止めて icee-ds-student につなぐ
sudo pi/network/wifi_ap.sh boot-lab  # boot-ap にしていた場合
```
スクリプトが使えないときは、同じことを nmcli で直接実行します:
```bash
sudo nmcli connection down rover-ap
sudo nmcli connection up icee-ds-student ifname wlan0
sudo nmcli connection modify rover-ap connection.autoconnect no
sudo nmcli connection modify icee-ds-student connection.autoconnect yes
```
AP をやめて設定ごと消す場合: `sudo nmcli connection delete rover-ap`（ufw の許可は `sudo ufw status numbered` で確認し、`sudo ufw delete <番号>` で消す）。
ssh で入れなくなったときは、Pi にキーボードとモニターをつないでログインし、上のコマンドを実行します。
