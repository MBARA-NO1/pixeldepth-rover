# jros2 試作（スマホを ROS 2 ノードにできるか）

[ihmcrobotics/jros2](https://github.com/ihmcrobotics/jros2)（Fast-DDS 3.6.2 の Java ラッパー、Apache-2.0）を使い、
Pixel 6a から Pi の ROS 2 Jazzy へ **WebSocket と phone_bridge を通さず直接** publish できるかを確かめるための、独立した Android アプリです。
本体のアプリ（`../../app`）と `PHONE_PI_INTERFACE.md` は変えていません。

## 中身

- `msgs/`: jros2 のジェネレーターで `pi/ros2_ws/src/phone_interfaces` の `.msg` から Java クラスを生成（11 種類すべて生成できた）
- `app/`: ボタン1つのアプリ。ROS_DOMAIN_ID を入れて Start

| トピック | 型 | 向き | 頻度 |
|---|---|---|---|
| `/probe/counter` | `std_msgs/msg/Int32` | スマホ → Pi | 2 Hz |
| `/probe/obstacles` | `phone_interfaces/msg/ObstacleArray`（ダミー障害物 2 個） | スマホ → Pi | 2 Hz |
| `/probe/hello` | `phone_interfaces/msg/PhoneHello` | スマホ → Pi | 5 秒ごと |
| `/probe/echo` | `std_msgs/msg/String` | Pi → スマホ | Pi から送る |

Pi の AP はインターネットに出られないため、Android は既定の通信をモバイル回線のままにします。
Fast-DDS はネイティブコードでソケットを開くので、`bindProcessToNetwork()` でプロセス全体を Wi-Fi に結び付け、
`fastdds.interface.whitelist` に Wi-Fi の IPv4 アドレスを指定しています。DDS の発見（discovery）用にマルチキャストロックも取ります。

## ビルドとインストール（PC）

```bash
cd prototypes/jros2_probe
./gradlew :app:installDebug      # Pixel 6a を USB でつないで
```

## Pi 側での確認

```bash
source /opt/ros/jazzy/setup.bash
source ~/pixeldepth-rover/pi/ros2_ws/install/setup.bash   # phone_interfaces の型を読むため
ros2 topic list                       # /probe/* が見えれば discovery は成功
ros2 topic hz /probe/counter          # 約 2 Hz
ros2 topic echo /probe/obstacles      # 自作メッセージの中身（障害物 2 個）が読めるか
ros2 topic echo --once /probe/hello
ros2 topic pub -r 1 /probe/echo std_msgs/msg/String "{data: hello from pi}"   # スマホの画面に出れば逆方向も OK
```

## 確かめること（結果をここに追記）

- [ ] 研究室の Wi-Fi（`icee-ds-student`）で `/probe/*` が見えるか（大学の Wi-Fi はマルチキャストを止めていることがある）
- [ ] Pi の AP（`rover-d-link`、192.168.50.1）で見えるか
- [ ] `phone_interfaces` の型が Pi 側でそのまま読めるか（型の一致）
- [ ] Pi → スマホ（`/probe/echo`）が届くか
- [ ] Wi-Fi を切って戻したとき、ノードを作り直さずに復帰するか
- [ ] 本体アプリに入れるときの `libc++_shared.so` の重複（下記）

## 分かっていること

- APK は約 14 MB。arm64 のネイティブライブラリ `libfastdds.so`（11 MB）、`libfastcdr.so`、`libjnifastddsjava.so`、`libc++_shared.so` が入る
- 本体アプリは `jniLibs/arm64-v8a/libc++_shared.so` を自前で持っているため、組み込むときは `packaging.jniLibs.pickFirsts` でどちらかに決める必要がある（NDK のバージョン差に注意）
- jros2 の要件: minSdk 26 以上（本体は 24）、Java 17、core library desugaring
- jros2 1.5.1 時点で services / actions は未対応。時刻同期（4.6）を移すなら req / resp の 2 トピックで作る
