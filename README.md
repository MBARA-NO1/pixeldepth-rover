# 砂地障害物・ArUcoマーカー RTKマッピングシステム（開発計画）

屋外の砂地で、**石などの地面障害物**と**ArUcoマーカー**を検出し、RTK GPSで緯度経度付きの地図を作るシステムの開発計画です。

| 構成要素 | 役割 |
|---|---|
| Pixel 6a（このリポジトリのAndroidアプリ） | カメラ、ARCore VIO・深度、障害物検出、ArUco検出（PnP）、コンパス |
| Raspberry Pi 5（Ubuntu 24.04 + ROS 2 Jazzy） | RTK受信、センサー統合、地図作成、記録 |
| ArduSimple simpleRTK2B（u-blox ZED-F9P） | cm級の測位（RTK） |
| 方位センサー | 当面はスマホのコンパスで試験し、後で6軸コンパスを搭載（将来的にはアンテナ2本によるRTK方位も検討） |

> 今あるAndroidアプリの説明は、末尾の「[現在のAndroidアプリ（実装済み）](#現在のandroidアプリ実装済み)」にまとめています。

> **スマホとPiの通信は [PHONE_PI_INTERFACE.md](PHONE_PI_INTERFACE.md) で取り決め直しました**（2026-12-04、v0.8 で 2026-12-10 に再変更）。rosbridge（9090番）ではなく、スマホのアプリ自身が [jros2](https://github.com/ihmcrobotics/jros2) で ROS 2 ノードになり、`/phone/pose` などを直接出します（v0.7 までは Pi の `phone_bridge` が WebSocket で受けていました）。時刻のオフセットは Pi 側の `phone_bridge` が推定します。この README の1〜4章にある rosbridge、`/phone/odom`・`/phone/imu`、`sand_mapper_*` の記述は当初の案です。通信と座標の決まりは仕様書が優先します。

### 進捗（2026-12-24 時点、仕様 v0.15）

| 項目 | 状態 |
|---|---|
| Androidアプリ：Pi連携（仕様書 8章） | 実装済み。v0.8 で jros2（ROS 2）に置き換え、実機と Pi（rover-d、研究室の Wi-Fi）で確認済み（2026-12-10） |
| Pi：`phone_interfaces`・`phone_bridge`（仕様書 9章 項目1の一部） | 実装済み。v0.8 で `phone_bridge` は時刻同期と生存確認だけになった。ダミーのスマホ（9章 項目2）、自動テスト、実機のスマホ（研究室の Wi-Fi 経由）で確認済み。詳細は [pi/README.md](pi/README.md) |
| Pi：`rover_localization`・`geo_mapper`（9章 項目1の残り） | 実装済み。RTK の軌跡は屋外で確認。障害物・マーカーの地図は、ROS 2 版のダミーのスマホと模擬 GNSS で確認。実機（Pixel 10a・GNSS・コンパス）の統合は静止状態で動作を確認（2026-12-24、[記録](docs/field_tests/2026-12-24.md)）。**走行での精度と、実機での障害物の地図は未確認** |
| Pi：Wi-Fiアクセスポイント（9章 項目5、`192.168.50.1`） | 切り替えスクリプトと戻す手順は用意済み。**まだ切り替えていません**（研究室の Wi-Fi 以外の経路がないため） |
| Pi：RTK（9章 項目3） | `f9p_gnss`（`rover_localization`）で屋外の RTK FIX を確認済み（2026-12-17）。`ublox_dgnss` 用の launch は作成済みで、受信機での確認はまだ |
| Pi：chrony（9章 項目4） | 未着手 |

---

## 1. システム構成

```
[Pixel 6a アプリ]                              [Raspberry Pi 5 / ROS 2 Jazzy]
 ARCore VIO ──────────┐                        simpleRTK2B ─USB→ ublox_dgnss ─→ /gnss/fix
 回転ベクトル(コンパス) ─┤                                          ↑ RTCM
 石・障害物の検出 ──────┼─ WebSocket(JSON) ──→  rosbridge_server   ntrip_client ← NTRIP補正情報
 ArUco (PnP) ─────────┤                         │
 時刻同期プローブ ──────┘                         ├→ /phone/odom  /phone/imu
                                                 ├→ /phone/obstacles  /phone/aruco
                                                 ↓
                                  robot_localization（EKF ×2 + navsat_transform）
                                                 ↓ map座標系の位置・姿勢
                                  landmark_mapper（自作）：石とArUcoを地図に登録・統合
                                                 ↓
                                  GeoJSON出力 / RViz2・Foxglove表示 / rosbag2(mcap)記録
```

**方針**
- 画像処理（深度・検出・ArUco）は**スマホで行い、検出結果だけをPiに送ります**。映像を送らないので、Wi-Fiの帯域が足りなくなる心配がありません。
- Piは「測位・統合・地図」に専念します。ROSの標準パッケージを使い、自作するのはランドマーク地図と時刻同期の部分だけにします。
- 現地では**必ずrosbag2で記録**し、持ち帰ってから再生してパラメータを調整します。

### 使用するパッケージ

| 役割 | パッケージ | 補足 |
|---|---|---|
| RTKドライバ | `ublox_dgnss`（aussierobots） | ZED-F9P対応。高精度の位置（HPPOSLLH）を `sensor_msgs/NavSatFix` に変換するノードを含みます。代わりに `ublox`（KumarRobotics）も使えます |
| 補正情報 | `ntrip_client`（ROS 2版） | RTCMをF9Pに送ります。トピック名はドライバ側に合わせてリマップします（要確認） |
| スマホとの通信 | `rosbridge_suite` | WebSocket（9090番ポート）。スマホにROSを入れる必要はありません |
| センサー統合 | `robot_localization` | `ekf_node` ×2 + `navsat_transform_node` |
| 表示 | `foxglove_bridge`、RViz2 | PCのFoxglove Studioから、WebSocketで接続して表示します。**既定の8765番は `phone_bridge` が使うので、`port:=8766` などに変えて起動します** |
| 記録 | `rosbag2`（mcap形式） | `ros-jazzy-rosbag2-storage-mcap` |
| 座標変換・出力 | `pyproj`、`geopandas` | map座標系・UTMを緯度経度に変換し、GeoJSONで出力します（QGISで表示） |
| 受信機の設定 | u-center（Windows） | 初回だけ使います |

---

## 2. 開発環境（SSHでPiに接続して開発する）

**SSHでPiに接続した状態で開発することを推奨します。** スマホのアプリはWindows PCでビルドし、ROS 2側は実機のPi 5の上でビルド・実行します。Claude CodeをWindowsで動かし、`ssh` 経由でPi上のコマンドを実行すれば、1つのセッションでスマホ（adb）とPi（ROS 2）の両方を扱えます。

### 2.1 開発時の構成

```
                 同じWi-Fi（机上ではルーター、現地ではPiのアクセスポイント）
 ┌──────────────── Windows PC ────────────────┐        ┌──── Raspberry Pi 5 ────┐
 │ Android Studio / Gradle（アプリのビルド）     │        │ Ubuntu 24.04 Server     │
 │ adb（USB、またはWi-Fi接続） ──→ Pixel 6a      │  SSH   │ ROS 2 Jazzy             │
 │ Claude Code / VS Code Remote-SSH ──────────┼──────→ │ ~/ros2_ws（colconビルド） │
 │ Foxglove Studio ──(8765)───────────────────┼──────→ │ foxglove_bridge         │
 │ u-center（初回の受信機設定のみ）               │        │ simpleRTK2B（USB）       │
 └─────────────────────────────────────────────┘        └─────────────────────────┘
          Pixel 6a ──(WebSocket 9090)──→ Pi の rosbridge_server
```

### 2.2 Pi 5のセットアップ

1. Raspberry Pi Imagerで **Ubuntu Server 24.04 LTS（64bit）** を書き込みます。Imagerの設定で、ホスト名（例：`rtkpi`）、ユーザー、Wi-Fi、**SSH（公開鍵認証）** を有効にしておきます。
2. ROS 2 Jazzyを入れます（`ros-jazzy-ros-base` で十分です。RVizはPC側で使います）。
3. 必要なパッケージを入れます。
   ```bash
   sudo apt install ros-jazzy-robot-localization ros-jazzy-rosbridge-suite \
     ros-jazzy-foxglove-bridge ros-jazzy-rosbag2-storage-mcap \
     ros-jazzy-ublox-dgnss ros-jazzy-ntrip-client python3-pyproj chrony git
   # aptに無いものは ~/ros2_ws/src にソースを置いてビルドします
   ```
4. simpleRTK2BをUSBで接続し、`/dev/ttyACM0` として認識されるか確認します。ユーザーを `dialout` グループに追加し、udevルールで `/dev/simplertk` などの固定名を付けます。
5. `~/.bashrc` に次を追加します。
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/ros2_ws/install/setup.bash 2>/dev/null
   export ROS_DOMAIN_ID=42   # 他のROS機器と混ざらないように固定
   ```

### 2.3 Windows PC側のSSH設定

`C:\Users\<ユーザー>\.ssh\config` に次を書きます。

```
Host rtkpi
    HostName rtkpi.local        # mDNSで名前解決できない場合は固定IPを書く
    User ubuntu
    IdentityFile ~/.ssh/id_ed25519
    ServerAliveInterval 30
```

- `ssh-keygen -t ed25519` で鍵を作り、公開鍵をPiの `~/.ssh/authorized_keys` に登録します。
- **パスワードを聞かれずに `ssh rtkpi "ros2 topic list"` が通る状態にしてください。** Claude Codeは対話的な入力ができないため、パスワード認証だとSSH経由のコマンドを実行できません。
- 長時間動かすノード（launch）は、SSHが切れても止まらないように `tmux` の中で起動します（例：`ssh rtkpi "tmux new -d -s rtk 'ros2 launch ...'"`）。

### 2.4 コードの管理

gitで管理しています（GitHubのprivateリポジトリ `MBARA-NO1/pixeldepth-rover`。手順は PHONE_PI_INTERFACE.md 9.1）。Pi側のコードは `pi/ros2_ws/src/` 以下に置いています（`phone_interfaces`、`phone_bridge`）。下の構成図は当初の案です。

```
（リポジトリのルート）
├── app/                      # 既存のAndroidアプリ（場所は変えない）
├── ros2_ws/src/
│   ├── sand_mapper_bringup/  # launch・設定YAML（ublox, ntrip, ekf, navsat, rosbridge）
│   ├── sand_mapper_msgs/     # 独自メッセージ（障害物・ArUcoの観測）
│   └── sand_mapper/          # landmark_mapper, time_sync, geojson_exporter（Python）
├── docs/                     # 既存の README_*.md を順次ここへ移動
└── README.md
```

- Piでは `ros2_ws` だけを使います。PCで編集してGitHubなどの非公開リポジトリにpushし、Piでpullする方法か、VS Code Remote-SSHでPi上のファイルを直接編集する方法のどちらかにします。
- `local.properties`、NTRIPの認証情報、`*.mcap` はコミットしません（`.gitignore` に追加し、認証情報は `~/.config/sand_mapper/ntrip.env` などPi上だけに置きます）。
- `backup_before_*` フォルダーは、gitで管理を始めたら削除して構いません。

### 2.5 ネットワーク

| 場面 | 構成 |
|---|---|
| 机上での開発 | PC・Pi・スマホを同じルーターに接続します |
| 現地 | **PiをWi-Fiアクセスポイントにします**（`192.168.50.1`。手順と、研究室の Wi-Fi に戻す方法は [pi/README.md](pi/README.md)）。スマホとPCはそこに接続し、補正情報（NTRIP）は、スマホのテザリングやUSBドングルなど別の回線で取ります。基準局を自分で立てる場合は、無線機でRTCMを受け取る方法もあります |

スマホと Pi は ROS 2（DDS）でつながるので、接続先のアドレスは設定しません（同じネットワークにいれば自動で見つかります）。アプリでは `ROS_DOMAIN_ID`（既定 0）を「メニュー」の「Pi連携のドメイン番号」で変えられます。

アプリの画面（v0.3.0）: 上に Pi・GPS・方位の状態と、次にすることの案内。下に地図（タップで全画面）。「モニター」で Pi の Web モニター（GPS マッピングの記録開始・停止も）をアプリの中で開きます。Pi連携の ON/OFF、`ROS_DOMAIN_ID`、地図の向き、校正、詳細表示、地図リセットは「メニュー」にあります。

---

## 3. 座標系と約束ごと

| フレーム | 内容 |
|---|---|
| `map` | ENU（x=東、y=北、z=上）。原点は `navsat_transform` のdatum（最初のRTK Fix位置、または固定値） |
| `odom` | VIOとコンパスで連続的に動く、局所的な座標系 |
| `base_link` | 車体（スマホの固定台）。x=前、y=左、z=上 |
| `camera_link` | スマホのカメラ |
| `gnss_link` | simpleRTK2Bのアンテナの位相中心 |

- **ARCoreからROSへの変換**：ARCoreのworld座標はy上・カメラの向きが−Zです。`x_ros = −z_ar`、`y_ros = −x_ar`、`z_ros = y_ar` に変換します。
- **方位**：ROSのyawはENU基準で、**東が0、反時計回りが正**です。スマホの方位（真北が0、時計回り）は `yaw = 90° − heading` に変換します。
- **磁気偏角**：アプリが偏角を補正して真北基準で送る場合、`navsat_transform` の `magnetic_declination_radians` は **0** にします（二重に補正しないため）。
- **レバーアーム**：`base_link` から `camera_link` と `gnss_link` までの距離（前後・左右・高さ）を実測し、`static_transform_publisher` で設定します。**数十cmのずれがあると、そのまま地図の誤差になります。**
- カメラの高さは約0.80m（`GroundConfig.MOUNT_HEIGHT_M`。2026-12-24 に 0.40m から変更）。台を変えたら、ここと上のTFの両方を直します。

### スマホ → Pi のメッセージ（rosbridge）

| トピック | 型 | 送信レート | 内容 |
|---|---|---|---|
| `/phone/odom` | `nav_msgs/msg/Odometry` | 10〜30Hz | ARCore VIOの姿勢（ROS座標に変換したもの） |
| `/phone/imu` | `sensor_msgs/msg/Imu` | 10〜30Hz | 回転ベクトルから求めた姿勢（ENU基準のyaw、真北で補正済み）。yawの共分散は (5〜10°)² |
| `/phone/obstacles` | `sand_mapper_msgs/msg/ObstacleArray` | 2〜5Hz | 障害物ごとの位置（`base_link` 基準）、高さ、幅、奥行き、信頼度、検出方法（幾何／DL） |
| `/phone/aruco` | `sand_mapper_msgs/msg/ArucoArray` | 検出したとき | マーカーID、`camera_link` 基準の姿勢、再投影誤差 |
| `/phone/time_probe` ↔ `/phone/time_reply` | 独自 | 1Hz | 時刻同期用（次の節を参照） |

rosbridgeでの送り方：最初に `{"op":"advertise","topic":"/phone/imu","type":"sensor_msgs/msg/Imu"}` を送り、その後は `{"op":"publish","topic":"/phone/imu","msg":{...}}` を送ります。

### 時刻同期

Androidでは、時刻合わせに使うNTPサーバーを自由に指定できません。そのため、アプリ側で**Piの時計とのずれ（オフセット）を推定**し、すべてのメッセージに**Piの時計に換算した時刻**を付けて送ります。

1. Piは chrony でGNSSの時刻に同期させます（ZED-F9PのNMEA／PPSを使う。現地でインターネットに繋がらないときの対策も兼ねます）。
2. スマホは1Hzで `t1` を送り、Piは受信した時刻 `t2` と返信した時刻 `t3` を返します。スマホが受信した時刻を `t4` とすると、オフセットは `((t2−t1)+(t3−t4))/2` です。往復時間が短かったものを優先し、移動中央値で平滑化します。
3. ARCoreのフレームのtimestampと `SystemClock.elapsedRealtimeNanos()` の関係は、**実機で確認する**必要があります（ずれていれば換算処理を入れます）。

---

## 4. 開発フェーズ

各フェーズの完了条件を満たしてから次に進みます。

### Phase 0：開発環境
- [x] gitで管理を始め、`.gitignore` を整える
- [ ] Pi 5にUbuntu 24.04とROS 2 Jazzyを入れ、SSH（鍵認証）とtmuxを設定する（2026-12-05：Ubuntu 24.04とJazzyは導入済み。SSHサーバーは動作中だが鍵は未登録、tmuxは未導入）
- [ ] PCから `ssh rtkpi "ros2 doctor"` がパスワードなしで通る
- [ ] Foxglove StudioからPiの `foxglove_bridge` に接続できる

**完了条件**：PCから、SSH経由でPiのROS 2のビルド・起動・停止ができる。

### Phase 1：RTK測位（Piのみ）
- [ ] u-centerでsimpleRTK2Bを設定する（Rover、測位レート5〜10Hz、UBX-NAV-PVT／HPPOSLLHを出力、USBでRTCM3を受け付ける、設定をフラッシュに保存）
- [ ] 補正情報の取り方を決める（simpleRTK2Bをもう1台使って基準局を立てる／ICHIMILLなどの配信サービス／RTK2goなどの公開されている基準局）
- [ ] `ublox_dgnss` と `ntrip_client` のlaunchを `sand_mapper_bringup` にまとめる
- [ ] Fixの状態（Fix／Float／単独測位）を確認するコマンド、またはFoxgloveのパネルを用意する

**完了条件**：屋外で数分以内にRTK Fixになり、静止しているときの水平方向のばらつきが2cm以内に収まる。

### Phase 2：スマホとPiの通信
当初の rosbridge 案は PHONE_PI_INTERFACE.md に置き換えたので、項目もそれに合わせています。
- [x] アプリに、Pi連携のクライアント（OkHttpのWebSocket、自動で再接続）と接続先の設定を追加する（`PiLink.kt`）
- [x] アプリから `hello`／`pose`／`obstacles`／`markers`／`map_reset` を送り、`time_sync_req` に答える（実機とテスト用サーバーで確認）
- [x] Pi側のメッセージ定義 `phone_interfaces` と、WebSocketサーバー `phone_bridge`（時刻同期、JSON → ROS 2）を作る（ダミーのスマホで確認）
- [x] 実機のスマホとPiの `phone_bridge` をつないで確認する（2026-12-05、研究室の Wi-Fi 経由）
- [ ] `/phone/pose` の座標変換が正しいか確認する（RViz2で `phone_map` 上の向きを確認）

**完了条件**：スマホを回すと、RViz2で `camera_link` が同じ向きに回る。時刻のずれが10ms以内で安定している。

### Phase 3：センサー統合
当初の `robot_localization` の案は、自作の `rover_localization` に置き換えました（スマホの VIO が連続した自己位置を出すので、`phone_map` → ENU の変換だけを推定します。仕様書 6.3）。
- [x] `localizer`：スマホの VIO、GNSS、コンパス 2 種類を統合する（実機 3 つの同時動作は静止状態で確認、2026-12-24）
- [x] スマホの地図を、GPS の位置と方位（北が上）で表示する（仕様書 4.8。方位が決まった後の表示は模擬信号で確認）
- [ ] RTK FIX で 5 m 以上走り、軌跡合わせ（`trajectory`）で方位が決まることを実機で確かめる
- [ ] WitMotion が `disturbed` になる原因を調べる（2026-12-24 は磁場の大きさが校正時の 1.24 倍。ローバーに載せた状態で校正し直すか、置き場所を変える）
- [ ] `antenna_to_camera`、`mount_yaw_deg`、カメラの高さを実測して設定する
- [ ] **スマホのコンパスを検証する**：直進しているときのRTKの進行方向とコンパスの方位を比べ、ずれの平均と標準偏差を記録する
- [ ] Pi・バッテリー・モーターの近くで磁気が乱れないか確認し、スマホの設置位置を決める

**完了条件**：10m程度の直線を往復したとき、`map` 座標系の軌跡がRTKの軌跡と10cm以内で一致し、方位のずれが±5°以内に収まる。

### Phase 4：ランドマーク地図（石・ArUco）
- [x] `landmark_mapper` ノードを作る（`geo_mapper` として実装。実機での確認はまだ）：観測をTFで `map` 座標系に変換し、近い観測同士をまとめる（今のアプリにある「0.5m以内を統合」「3回以上観測したら確定」と同じ考え方）
- [ ] ArUcoはIDごとに、1/距離² で重み付けした平均を取り、外れ値を除く（`ArucoVerifier.kt` の処理を移植する）
- [x] `geojson_exporter`（`geo_mapper` に含めた）：石（Point：高さ・幅・観測回数）、ArUco（Point：ID・ばらつき）、軌跡（LineString）を、WGS84の緯度経度で出力する
- [x] 現地での操作手順（起動 → Fixを待つ → 記録開始 → 走行 → 保存）を `docs/` にまとめる（[docs/field_procedure.md](docs/field_procedure.md)。屋外ではまだ試していない）

**完了条件**：ArUcoマーカーをRTKで直接測った位置と、地図上の推定位置の差が**15cm以内**に収まる（距離2m以内で観測した場合）。

### Phase 5：深層学習による石の検出
- [ ] 現地の砂地で画像を集める（石の大きさ・色、天候、時間帯、影の向きをいろいろ変える）
- [ ] 事前学習に使うデータを用意する：**AI4Mars**（NASA/JPL、soil・sand・big rockの画素ラベル）、Roboflow Universeの rock／stone データセット
- [ ] **自動ラベル付け**：近距離（1.5m以内）で幾何ベースの判定（`ground_obstacle`）が確定した石を、画像上のラベル候補として出力する機能をアプリに追加し、人がそれを修正する
- [ ] **Ultralytics YOLO11n**（物体検出、または `-seg` のセグメンテーション）を学習させ、**LiteRT（TFLite）** に書き出してスマホのGPUで動かす（入力は320px前後、2〜5Hz）
- [ ] 幾何ベースとDLの結果を `/phone/obstacles` の `method` で区別して送り、`landmark_mapper` で組み合わせる（両方で検出されたものは信頼度を上げる）
- [ ] 評価：位置がわかっている石を並べて、見逃し率・誤検出率・位置誤差を距離ごとに測る

**完了条件**：幾何ベースだけの場合と比べて、2m以遠での見逃しが減っている。誤検出は増えていない。

参考：PiでDLを動かしたくなった場合は、Raspberry Pi AI HAT+（Hailo）が選択肢です。ただしカメラはスマホにあるので、当面はスマホで推論します。

### Phase 6：方位センサーの強化
- [ ] 6軸コンパス（加速度＋地磁気）をPiに接続し、ROS 2のドライバを用意して `/compass/imu` として出力する
- [ ] 傾きを補正した方位の計算と、取り付けた状態でのハードアイアン／ソフトアイアン校正を行う
- [ ] Phase 3と同じ方法で、スマホのコンパスと比べる
- [ ] 精度が足りなければ、**simpleRTK2Bを2台使ったheading構成**（アンテナ2本、moving base）を検討する。磁気の影響を受けず、止まっていても方位を測れます

---

## 5. リスクと対策

| リスク | 対策 |
|---|---|
| スマホのコンパスが磁気の影響でずれる | Phase 3で数値を測って確認する。走行中はRTKの進行方向で補正する。最終的にはアンテナ2本によるRTK方位を使う |
| RTKがFixにならない（建物や木の近く、補正情報が届かない） | Fixの状態を地図データに記録し、Float以下の時間帯の観測は重みを下げるか、捨てる |
| ARCoreのトラッキングが砂地で失敗する（模様の少ない砂、強い日差し、影） | トラッキングの状態を送信し、失敗している間の観測は使わない。カメラの角度（地面がしっかり写る角度）を試験で決める |
| スマホの発熱で処理が遅くなる、止まる | 推論のレートを下げる。日除けを付ける。温度をログに残す |
| 時刻のずれで地図上の位置がずれる | 時刻同期の誤差を常に表示する。移動速度×時刻のずれで、影響の大きさを見積もる |

---

## 6. 作業の分担（Claude Codeで進める場合）

1. Phase 0は手作業が中心です（OSの書き込み、鍵の登録など）。`ssh rtkpi` がパスワードなしで通るようになったら、以降のフェーズはClaude CodeからSSH経由で進められます。
2. 1回のセッションでは、**1つのフェーズ（または、その中のチェック項目いくつか）だけ**に取り組みます。完了したら、このREADMEのチェックボックスを更新します。
3. 実機での試験結果（Fixになるまでの時間、方位のずれ、ArUcoの位置誤差など）は `docs/field_tests/日付.md` に記録し、次のセッションで参照します。

---

## 現在のAndroidアプリ（実装済み）

Pixel 6aの背面カメラとARCore Depth APIを使い、照準位置の表面までの距離、カメラのローカルな6自由度の姿勢、疎な点群、2Dの占有格子を同時に取得するAndroidアプリです。

- 詳しい機能・座標系・出力CSV・実機での検証手順：[`README_V2_SYSTEM.md`](README_V2_SYSTEM.md)
- 地面障害物の検出（固定マウント約0.80m、RANSACによる床推定）：[`README_GROUND_OBSTACLE.md`](README_GROUND_OBSTACLE.md)
- GPS・コンパスによる記録（RTKを導入するまでの暫定機能）：[`README_GPS_COMPASS.md`](README_GPS_COMPASS.md)

### クイックスタート

- Android Studioでこのフォルダーを開く
- JDK 17 と Android SDK Platform 35 を用意する
- Gradle Syncを実行する
- Pixel 6aをUSBで接続し、USBデバッグとカメラ権限を許可する
- `Run` を押す。またはWindows PowerShellで `.\gradlew.bat :app:assembleDebug` を実行する

Gradle Wrapper 8.11.1とWrapperのJARは同梱しています。`local.properties` は同梱せず、Android Studioに端末ごとのSDKのパスを設定させます。

### 主な機能

- ARCore Raw Depthとconfidenceによる、照準一点の距離推定
- DepthPointのhit-testによる、別系統のフォールバック
- ArUcoマーカーの自動検出と、PnPで求めた距離による校正（任意）
- ARCore Visual-Inertial Odometry（VIO）によるローカルな姿勢推定
- 重力に対して水平なローカル座標で作る、10cm解像度の占有格子（地面障害物と高い物の2層、障害物リストを出力）
- MP4、距離CSV、点群CSV、占有格子CSV/PNG、位置の軌跡CSVの同時保存

### 重要な注意

- このアプリは、APKのビルドとPixel 6a実機での検証がまだ完了していません。Android StudioでGradle SyncとBuildを行った後、必ず実機で検証してください。
- 距離は物体の中心や輪郭までの距離ではなく、照準の方向にある表面までの距離です。
- ARCore VIOはローカルな推定で、GPS座標ではありません。長時間の軌跡にはドリフトがあり、5cmの精度は保証しません（RTKとの統合はPhase 3で行います）。
- 録画したMP4はARCoreのセッション録画で、一般的なカメラアプリの4K動画とは違います。

### 技術スタック

- Android Gradle Plugin 8.9.2 / Gradle 8.11.1
- Kotlin 2.0.21 / Java 17
- ARCore 1.57.0
- OpenCV 5.0.0（ArUco / PnP）
