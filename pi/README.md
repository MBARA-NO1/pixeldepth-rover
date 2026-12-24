# Pi 側（Raspberry Pi 5 / Ubuntu 24.04 / ROS 2 Jazzy）

スマホとの取り決めは `../PHONE_PI_INTERFACE.md` だけです。この下は、その 9 章の作業項目の実装です。

## 進捗（2026-12-24 時点、仕様書 v0.13 の 9 章）

| 項目 | 内容 | 状態 |
|---|---|---|
| 1. `phone_interfaces` | メッセージ定義（スマホのアプリもここから Java クラスを生成する） | 実装済み |
| 1. `phone_bridge` | 時刻同期（`/phone/time_offset`）とスマホの生存確認（`/phone/connected`）。v0.8 からスマホ自身が ROS 2 ノードとして `/phone/...` を出すので、WebSocket と変換はなくなった | 実装済み。ダミーのスマホと、実機の Pixel 6a（研究室の Wi-Fi 経由、2026-12-10）で確認済み |
| 自己位置推定 `rover_localization` | 6.3 の変換の推定（スマホの VIO＋RTK＋コンパス 2 種類）、GNSS とコンパスのシリアル読み取り（sudo 不要） | 実装済み（2026-12-10）。単体テストと、実機の GNSS・コンパス＋ダミーのスマホで確認。**屋外の RTK FIX は確認済み（2026-12-17）**。**実機のスマホと、屋外でのコンパスの向きの確認（`mount_yaw_deg`）はまだ** |
| 1. `geo_mapper` | 変換した障害物とマーカーの地図化、障害物のクラスタリング、地図の保存 | **実装済み**（2026-12-17）。RTK の軌跡（屋外で確認）と、障害物・マーカーの変換・クラスタリング・保存（ダミーのスマホで確認）。モニターから記録の開始・停止、`~/maps/` に CSV・GeoJSON で保存。**実機のスマホではまだ** |
| 2. ダミーのスマホ | `ros2 run phone_bridge dummy_phone`（ROS 2 ノード）と自動テスト（7 件） | 済 |
| 3. `ublox_dgnss`・`ntrip_client` の launch | `rover_gnss`（下の「GNSS と NTRIP」） | launch は作成済み。**受信機での動作確認はまだ**（ドライバの apt インストールと udev ルールが必要） |
| 4. chrony と GNSS による時刻同期 | | 未着手 |
| 5. Pi の Wi-Fi アクセスポイント化（**192.168.50.1**） | `network/wifi_ap.sh`（下の「Wi-Fi アクセスポイント」） | 準備済み。**まだ切り替えていない**（研究室の Wi-Fi 以外の経路がないため） |

- 実機のスマホとの接続（2026-12-10、v0.8、Pi のログより）: pose・compass・ground 10.0 Hz、obstacles 1.6〜1.8 Hz、時刻同期の往復 4〜8 ms、オフセットのばらつき 1.6〜7 ms。スマホの画面に `/pi/status` の内容が出ることも確認
- v0.11 の通し確認（2026-12-24、rover-d）: ROS 2 版のダミーのスマホ → `phone_bridge` → `localizer` → `geo_mapper` を、ノイズのない模擬 GNSS で確認。静止（途中で地図リセット）と約 12 m の走行で、障害物とマーカーが正しい位置に出た。実機のスマホ・GNSS・コンパスを同時に動かす確認も、静止状態で済み（`docs/field_tests/2026-12-24.md`）。**走行での確認はまだ**
- `antenna_to_camera`（6.4）は `localizer` のパラメータ（今は 0）。障害物・マーカーの位置の精度に直接効くので、実機のスマホで試す前に巻尺で測る
- 屋外の RTK（2026-12-17、鳥取大の TTRU-RTCM3、`f9p_gnss`）: アンテナだけを外に置くと、補正データを流して約 1 分で RTK FIX（水平精度 1〜2 cm、衛星 13〜15 機）。ローバーに載せて**手で押して動かすと FIX が外れて** Float や single になり、止まって人が離れると FIX に戻った。人の体が近いと電波がさえぎられるため。走行テストはラジコンで操作するか、人が 2〜3 m 以上離れて行う
- Float のときの表示の精度は楽観的: 2026-12-17 の記録では、表示 0.2 m 前後の Float から FIX に戻ったとき、位置が 1.0 m、高さが 1.1 m 跳んだ。精度が要る用途では FIX の点だけを使う

## 準備とビルド

```bash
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
# 別の端末で。アプリと同じトピック（hello / pose 10 Hz / obstacles 2 Hz / markers 2 Hz ...）を出し、
# /phone/time_sync_req に答え、/phone/time_offset で時刻を直す
ros2 run phone_bridge dummy_phone --duration 30
# 事象を起こす: 地図リセット、トラッキング喪失、無通信（3 秒で connected = false → 復帰）、コンパスなし
ros2 run phone_bridge dummy_phone --map-reset-at 10 --tracking-loss 5:2 --silence 15:5 --no-compass
```
実機のスマホと同時に動かすと同じトピックに2台分が混ざるので、そのときは `ROS_DOMAIN_ID` を変えて動かす（`phone_bridge` も同じドメインで）。

自動テスト（変換と時刻同期の単体テストと、ブリッジとダミーのスマホを 1 プロセスでつなぐ結合テスト）。ほかのノードと混ざらないよう、空いているドメインで:
```bash
ROS_DOMAIN_ID=77 colcon test --packages-select phone_bridge --event-handlers console_direct+
colcon test-result --verbose
```

## 自己位置推定（`rover_localization`）

スマホの VIO（ARCore の自己位置）、RTK GNSS、コンパスから、カメラの位置（ENU と緯度経度）と方位を出します。仕様書 6.3 の `phone_map` → ENU の変換を、`map_epoch` ごとに推定します。

```bash
ros2 launch rover_localization localization.launch.py           # GPS＋コンパスだけ（スマホなし、既定）
ros2 launch phone_bridge phone_bridge.launch.py                 # スマホも使う場合（別の端末）
ros2 launch rover_localization localization.launch.py mode:=phone   # GNSS＋NTRIP、WitMotion、localizer
ros2 launch rover_localization localization.launch.py ntrip:=false
ros2 launch rover_localization localization.launch.py gnss:=false   # GNSS は rover_gnss（ublox_dgnss）で出す場合
```
設定は `rover_localization/config/localization.yaml`。NTRIP の接続先は `~/.config/pixeldepth-rover/ntrip.yaml`（`rover_gnss` と共用。鳥取大学の TTRU-RTCM3、認証なし）。

| ノード | 内容 |
|---|---|
| `f9p_gnss` | `/dev/ttyACM0` の UBX NAV-PVT（今の受信機設定では 1 Hz）→ `/fix`、`/gnss/status`。NTRIP の RTCM を受信機に書き込む。**apt や udev の設定は不要**（受信機の設定も変えない） |
| `witmotion_compass` | `/dev/ttyUSB0` の WitMotion。校正（`~/compass_calib/mag_calib_20261210.json`）、傾き補正、偏角（-8.4°）→ `/compass/reading`。磁場の大きさや伏角が校正時とずれたら `disturbed` |
| `localizer` | 下の方法で変換を推定し、スマホの pose ごとに出力 |
| `geo_mapper` | RTK の軌跡を `~/maps/` に記録（下の「GPS マッピング」） |

**まとめて起動・停止（rover-d のテスト用）:** `pi/tools/pixeldepth-test.sh start | stop | status | log`。端末を閉じても動き続ける（Pi を再起動したら `start` し直す）。`localizer` と `monitor` は、GPS マッピングの記録を続けたままそのノードだけを入れ替える。

**今の値を見る:** 起動すると、Web のモニター（`monitor` ノード）も動きます。同じネットワークのスマホや PC のブラウザで `http://<Pi の IP>:8080/`（研究室の Wi-Fi では今 `http://192.168.4.110:8080/`、AP にしたら `http://192.168.50.1:8080/`）を開くと、自己位置・GPS・コンパスの値と軌跡が 0.5 秒ごとに更新されます。3 秒以上更新がない値は薄く表示します。開けないときは Pi のファイアウォールで `sudo ufw allow 8080/tcp`。止めるときは `monitor:=false`。
- **コンパスの向きの確認**（ページの下）: 基板の決めた辺（X の矢印など）を北・東・南・西に向けてボタンを押すと、方角ごとのずれ、平均のずれ、`mount_yaw_deg` の候補が出ます。記録はモニターを止めると消えます。**建物の中では磁気が乱れて当てにならない**（2026-12-10 の室内の確認では、同じ方角で 50〜107° ずれた）ので、屋外の建物や車から離れた場所で使います

**GPS＋コンパスだけのモード（`mode:=gnss_compass`、既定）:** `gnss_compass_localizer` が、GNSS の位置と WitMotion の方位から、ローバーの位置と向きを出します（`/localization/pose`、`/localization/fix`、tf `enu` → `base_link`、状態は `/localization/gnss_compass_status`）。
- 方位はコンパス。RTK（`h_acc` ≤ 0.10 m）でまっすぐ 1 m 以上走るたびに、走った方向とコンパスの差（取り付けのずれ＋周りの磁気の影響）を測り、平均して差し引きます（`heading_source: compass-bias`）。曲がっているとき、バックしているときは測りません
- コンパスが乱れている（`disturbed`）ときは、直前に走った方向を使い、それも古くなったら最後の方位を保ちます（不確かさは 1°/秒ずつ増やす）
- ログの `-> witmotion_compass.mount_yaw_deg += x` の値を設定に入れると、次からは最初から補正された方位になります
- `antenna_offset`: ローバーの基準点から見たアンテナの位置（前・右・上、m）

**スマホも使うモード（`mode:=phone`）の方位（θ = `phone_map` の前方向の真北からの方位）の決め方**
1. コンパス: Pi につないだ WitMotion（車体の方位）を使う。スマホのコンパスは既定で使わない（2026-12-24 から。使うときは `use_phone_compass: true`）。WitMotion が `disturbed` のときも捨てず、不確かさを 20°（`witmotion_disturbed_sigma_deg`）にして使う。取り付け向き（`mount_yaw_deg`）を測るまでは、乱れていないときも 20°（`witmotion_sigma_deg`。測ったら 5° に戻す）。この間は `geo_mapper` の上限 15° を超えるので、軌跡合わせが効くまで障害物とマーカーは記録されない。それぞれ「方位 − VIO の yaw」を 10 秒の時定数で平均
2. 軌跡合わせ: RTK の精度が良い（`h_acc` ≤ 0.20 m）位置が、VIO 上で 2 m 以上の広がりになったら、RTK の軌跡と VIO の軌跡を 2 次元で重ね合わせて θ を求める。いちばん正確なので、これが使えるときは、大きく食い違うコンパスは使わない。止まっても直前の値を保つ（不確かさは 1°/分ずつ増やす）
3. 進行方向（`course`）: 軌跡合わせができる前や FIX しないとき、GNSS の速度の向きと、同じ 1 秒間に VIO が動いた向きの差から θ を求める。0.3 m/s 以上でほぼまっすぐ動いた測位が 3 回あれば決まる。差を取るので、スマホが進行方向を向いていなくても、横移動でも後退でもよい。GNSS と VIO の速さが合わないときは使わない
4. 使える値を不確かさの逆数の 2 乗で重み付けして合成

**時刻:** すべて Pi の時計の観測時刻で組み合わせます。スマホは時刻同期で換算済み、GNSS は測位時刻（iTOW）から換算、WitMotion は受信時刻から転送時間 0.05 秒を引いた値です（センサー内部の遅れは未測定）。GNSS と WitMotion は、同じ時刻の VIO が届くまで待ちます。

**位置:** θ が決まったら、GNSS（アンテナ位置＋レバーアーム = カメラ位置）で最初の位置を決め、その後は VIO の動きで進めます。RTK FIX ならすぐ補正します。FIX 以外は、止まっていても数 m ゆっくり流れ、`h_acc` が 5 cm と出ることもある（2026-12-24 に実測）ので、不確かさを 1.5 m 以上とみなし（`unfixed_min_sigma_m`）、今の推定より明らかに精度が良いときか、1 m 以上動いたときだけ弱く補正します。10 m 以上のずれが 30 回続いたら GNSS から決め直します。GNSS が途切れたら、その値を保って VIO だけで進みます（`state: vio_only`）。

| 出力 | 型 | 内容 |
|---|---|---|
| `/localization/pose` | `geometry_msgs/PoseStamped` | カメラの位置と向き（`enu`: x 東、y 北、z 上） |
| `/localization/fix` | `sensor_msgs/NavSatFix` | カメラの緯度経度 |
| `/localization/status` | `rover_interfaces/LocalizationStatus` | 状態、方位の出どころ（`heading_source`）、各方位の値、不確かさ |
| `/localization/datum` | `sensor_msgs/NavSatFix` | ENU の原点（latched） |
| `/pi/status` | `phone_interfaces/PiStatus` | スマホの画面に出す RTK の状態など |
| `/phone/geo_transform` | `phone_interfaces/GeoTransform` | スマホの地図を GPS の位置と方位で表示するための変換（仕様書 4.8、2 Hz） |
| tf `enu` → `phone_map` | | `geo_mapper` で障害物やマーカーを変換するときに使う |

`state`: `waiting_phone`（スマホの pose が来ない）→ `waiting_gnss` → `waiting_heading` → `ok`（GNSS が 3 秒以内）/ `vio_only`

**現地で決めるパラメータ（今は 0 のまま）**
- `localizer.antenna_to_camera`: アンテナからカメラまで（前・右・上、m）。巻尺で測る
- `witmotion_compass.mount_yaw_deg`: 車体の前方向と WitMotion の X 軸のずれ。RTK FIX で 5 m 以上走ると、`localizer` のログに `witmotion-trajectory=+x.x` が出るので、その符号を反対にした値を入れる（スマホのコンパスも `phone_compass-trajectory` で同じように確かめられる）

### GPS マッピング（`geo_mapper`）

RTK の走行軌跡と、スマホが見つけた障害物・ArUco マーカーを、緯度経度の地図ファイルにします（仕様書 7 章の `geo_mapper`）。障害物とマーカーはスマホ併用モード（`mode:=phone`）のときだけ記録されます。`localization.launch.py` で一緒に起動します（止めるときは `mapper:=false`）。

- **使い方:** モニター（`http://<Pi の IP>:8080/`）のいちばん上の「GPS マッピング」で **● 記録開始** → 走る → **■ 停止して保存**。記録中は、軌跡が RTK の状態で色分けされて描かれます（緑 FIX、橙 Float、赤 それ以外）。もう一度「記録開始」を押すと、今の記録を保存して新しいフォルダで始めます。launch を Ctrl-C で止めたときも保存します（2026-12-24 までは最後の保存が中断され、`info.json` が `recording: true` のまま残ることがあった。修正済み）
- **位置の出どころ:** `/gnss/status`（受信機の測位結果そのもの、アンテナの位置、1 Hz）。コンパスを使わないので、コンパスが乱れていても記録できます
- **間引き:** 前の点から `min_step_m`（5 cm）以上動いたときだけ記録（止まっている間は増えない）。RTK の状態が変わったときは動いていなくても記録。`h_acc` が `max_hacc_m`（1.0 m）より悪い測位は捨てる（モニターに件数を表示）
- **保存先:** `~/maps/<YYYYmmdd_HHMMSS>/`

| ファイル | 内容 |
|---|---|
| `track.csv` | 1 点 1 行（届くたびに書き足す）: 時刻、緯度経度、楕円体高・標高、最初の点からの東・北・上（m）、RTK 状態、衛星数、水平・垂直精度、速度、進行方向、補正データの古さ |
| `track.geojson` | 軌跡の線（RTK の状態が変わるところ、3 秒以上途切れたところで分ける。`rtk` と色 `stroke` の属性つき）。QGIS、Google Earth、geojson.io などで開ける |
| `info.json` | 開始時刻、記録時間、距離、点の数（FIX / Float / それ以外）、除外した数、原点、設定 |

GeoJSON と info.json は 5 秒ごとに書き直し、CSV と一緒に SD カードへ確実に書き込みます（`fsync`。電源が急に切れても、それまでの分は残る）。
**障害物と ArUco マーカー**（`/phone/obstacles`、`/phone/markers` → `localizer` の tf `enu` → `phone_map` で ENU と緯度経度に変換）
- 使うのは、変換が信用できるときだけ: `localization/status` の `map_epoch` がスマホのデータと同じ、`state` が `ok` か `vio_only`、方位の不確かさ ≤ `max_theta_sigma_deg`（15°）、位置の不確かさ ≤ `max_position_sigma_m`（1.0 m）。使わなかったスナップショットは理由ごとに数えて、モニターと `info.json` に出す。**GPS が単独測位（精度数 m）のときは、障害物もマーカーも記録されない**
- 障害物: スマホ側の ID は毎回振り直されるので位置でまとめる。`obstacle_radius_m`（0.5 m）以内なら同じ障害物、`obstacle_min_observations`（3 回）見えたら確定。1 回のスナップショットでは、1 つの障害物に 1 つの観測だけ（近いものから）
- マーカー: ArUco の ID ごとにまとめる
- 位置は、観測ごとの不確かさ（カメラの位置の不確かさ＋距離 × 方位の不確かさ）の逆数の 2 乗で重み付けした平均
- 保存: 軌跡と同じフォルダに `obstacles.geojson`（確定した障害物、大きさ・観測回数つき）、`markers.geojson`（ID つき）、`observations.csv`（変換した観測をすべて）。`info.json` の `objects` に件数と、使わなかった理由
- モニターの地図に ■（障害物）と ◆（マーカー、ID つき）で描く
- 確認（2026-12-17、ダミーのスマホを止めた状態で送信）: カメラから見た障害物とマーカーの位置が、期待値（東 2.5・北 1.0 m、東 3.1・北 0.5 m）と約 0.16 m 以内で一致（差は同じ向きで、GPS の単独測位のふらつき）。実機のスマホではまだ

- サービスでも操作できます: `ros2 service call /map/start std_srvs/srv/Trigger`、`/map/stop`。状態は `/map/status`（`std_msgs/String` の JSON、latched）
- 緯度経度の分解能は NAV-PVT の 1e-7°（約 1 cm）

テスト: `cd src/rover_localization && python3 -m pytest test`（ROS なしで動く 60 件）

## GNSS と NTRIP（仕様書 9 章 項目 3）

受信機は USB の ZED-F9P（`1546:01a9`）。simpleRTK2B は、**「USB GPS」と書かれたポート**で Pi につなぐ（もう一方の「USB XBee」では `/dev/ttyACM0` が出てこない）。ドライバは apt の `ublox_dgnss` 0.7.4（NTRIP クライアント `ntrip_client_node` も同じ一式に入っている）。

### 初回の準備
```bash
sudo apt install ros-jazzy-ublox-dgnss    # ublox_dgnss_node、ublox_nav_sat_fix_hp_node、ntrip_client_node など
# ublox_dgnss は libusb で受信機を直接開くので、一般ユーザーに書き込み権限を与える（plugdev グループ）
sudo cp ~/pixeldepth-rover/pi/ros2_ws/src/rover_gnss/config/99-ublox-gnss.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
```

### 起動
```bash
ros2 launch rover_gnss gnss.launch.py                # GNSS だけ（RTK 補正なし）
ros2 launch rover_gnss gnss.launch.py ntrip:=true    # NTRIP の補正も受ける
```
- 受信機の設定は `rover_gnss/config/ublox_f9p.yaml`（航法解 5 Hz。HPPOSLLH・PVT・COV は毎回、STATUS は 1 Hz）
- NTRIP の接続先は `~/.config/pixeldepth-rover/ntrip.yaml`（パーミッション 600。**リポジトリに入れない**）。書式は `rover_gnss/config/ntrip.example.yaml`。ファイルがないのに `ntrip:=true` にすると、起動時にエラーで止まる
- 補正データの入手元は未決（仕様書 10 章）。`ntrip_client_node` は GGA を送らないので、VRS 方式（受信機の位置を要求する配信）には使えない。単独の基地局のマウントポイントを使う
- 3 つのノードを 1 つのコンテナ（`gnss_container`）で動かす。`/ntrip_client/rtcm` を `ublox_dgnss` が購読して F9P に送る

| トピック | 型 | 内容 |
|---|---|---|
| `/fix` | `sensor_msgs/NavSatFix` | 高精度の緯度経度と共分散。`frame_id` は `gnss_antenna` |
| `/ubx_nav_hp_pos_llh` | `ublox_ubx_msgs/UBXNavHPPosLLH` | 水平・垂直の精度（`h_acc`、`v_acc`） |
| `/ubx_nav_pvt` | `ublox_ubx_msgs/UBXNavPVT` | fix の種類、RTK の状態（`carr_soln`: float / fixed）、衛星数、時刻 |
| `/ubx_nav_status` | `ublox_ubx_msgs/UBXNavStatus` | 1 Hz |
| `/ntrip_client/rtcm` | `rtcm_msgs/Message` | `ntrip:=true` のとき |

## トピック

一覧と QoS は仕様書の 4 章にあります。`phone_bridge` が関わるのは次のものです。

| トピック | 型 | 内容 |
|---|---|---|
| `/phone/time_sync_req`（出す） | `phone_interfaces/TimeSyncRequest` | 1 Hz。スマホがすぐに `/phone/time_sync_resp` で答える |
| `/phone/time_sync_resp`（購読） | `phone_interfaces/TimeSyncResponse` | ここからオフセットを推定する |
| `/phone/time_offset`（出す） | `phone_interfaces/TimeOffset` | スマホ時計 → Pi 時計のオフセットとばらつき。スマホはこれで `header.stamp` を Pi の時計に直す |
| `/phone/connected`（出す） | `std_msgs/Bool` | latched。3 秒答えがなければ false（オフセットの推定もやり直す） |
| `/phone/hello`、`/phone/map_epoch`（購読） | | ログに出すだけ |
| `/phone/pose` など（購読） | | 10 秒ごとに受信レートをログに出すだけ |

- スマホが出すトピック（`/phone/pose`、`/phone/compass_heading`、`/phone/ground`、`/phone/obstacles`、`/phone/markers`、`/phone/hello`、`/phone/map_epoch`）は、v0.7 まで `phone_bridge` が出していたものと同じ名前・型・座標系（`phone_map`、REP-103）
- `header.stamp` は観測時刻を Pi の時計に直したもの（`phone_mono_ns + offset`）。時刻同期がまだのとき（接続後の数秒）はスマホの壁時計で、`phone.time_synced = false`
- 値がないときは、実数は NaN、整数は -1
- `/pi/status` はスマホが直接購読する（`geo_mapper` などが約 1 Hz で出す）
- `ros2 node list` にスマホのノードは出ない（jros2 は ROS のノード情報を出さないため）。`ros2 topic info -v /phone/pose` ではノード名が `_CREATED_BY_BARE_DDS_APP_` と出る

## Wi-Fi アクセスポイント（仕様書 2 章、9 章 項目 5）

| 項目 | 値 |
|---|---|
| SSID | `rover-d-link` |
| パスワード | Pi の `~/.config/pixeldepth-rover/wifi_ap.env` だけに置く（パーミッション 600。**リポジトリに入れない**） |
| Pi のアドレス | `192.168.50.1/24`。スマホには DHCP で `192.168.50.x` が配られる（NetworkManager の `shared`） |
| 周波数 | 2.4 GHz、チャンネル 6（屋外での届く距離を優先） |
| スマホとの通信 | ROS 2（DDS）、`ROS_DOMAIN_ID` 0。UDP 7400〜7700 番とマルチキャスト |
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
sudo pi/network/wifi_ap.sh create    # 初回だけ。接続プロファイル rover-ap と、ufw の許可（wlan0 の DHCP・DNS・DDS の UDP 7400〜7700・22）
# v0.7 までに create した場合は、DDS の許可を足す: sudo ufw allow in on wlan0 to any port 7400:7700 proto udp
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
