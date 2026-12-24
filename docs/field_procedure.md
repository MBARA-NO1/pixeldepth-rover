# 現地での操作手順（地図の記録）

起動 → FIX を待つ → 方位を合わせる → 記録 → 保存。詳しい説明は [pi/README.md](../pi/README.md)。**この手順を屋外で通しで試したことは、まだありません。**

## 出発前に決めておく値
| 値 | 場所 | 今の値 |
|---|---|---|
| カメラの高さ | アプリの `GroundConfig.MOUNT_HEIGHT_M`（変えたらアプリを再ビルド） | 0.80 m（概算） |
| アンテナ → カメラ（前・右・上、m） | `localization.yaml` の `localizer.antenna_to_camera` | 0, 0, 0（未測定） |
| コンパスの取り付け角 | 同 `witmotion_compass.mount_yaw_deg` | 0（未測定） |

## 手順
1. スマホと Pi を同じネットワークにつなぎ、`ROS_DOMAIN_ID` をそろえる（アプリの既定は 0）。`rover-d` でほかの ROS 2 が別のドメインで動いていてもよい
2. Pi で起動する（端末を 2 つ、または `tmux`）
   ```bash
   cd ~/pixeldepth-rover/pi/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
   export ROS_DOMAIN_ID=0
   ros2 launch phone_bridge phone_bridge.launch.py
   ros2 launch rover_localization localization.launch.py mode:=phone    # もう一方の端末
   ```
3. アプリを開き、「メニュー」の「Pi連携」を ON にする。画面の上に「Pi 接続中」と GPS の状態が出る。記録の開始・停止は、アプリの「モニター」からもできる
4. ブラウザで `http://<Pi の IP>:8080/` を開き、次を確かめる
   - RTK が FIX（人はアンテナから 2〜3 m 離れる）
   - コンパス（WitMotion）が乱れていない（`disturbed` でない）。乱れていても方位の表示には使われるが、不確かさは 20° になる。金属・モーター・建物から離す
5. 「記録開始」を押す前に、FIX のまま **5 m 以上走る**。軌跡合わせで方位が決まり、`heading_source` に `trajectory` が入る（スマホの地図の右上が「北 (仮:コンパス)」から「北 (GPS)」に変わる）。方位の不確かさが 15° より大きい間は、障害物もマーカーも記録されない
6. 「● 記録開始」→ 走る。途中でアプリを閉じたり、地図をリセットしたりすると、方位の推定がやり直しになる（5 に戻る）
7. 「■ 停止して保存」。保存先は `~/maps/<日時>/`
8. `info.json` で、点の数、`fixed_ratio`、`rejected_snapshots`（使わなかった理由）を確かめ、結果を `docs/field_tests/<日付>.md` に書く
