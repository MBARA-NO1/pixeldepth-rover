# Pixel Depth + VIO + Occupancy Map (Pixel 6a)

この版は、既存のARCore距離計測・点群・占有格子プロジェクトをベースに、位置軌跡の記録と地図座標系を強化したものです。

## 追加・変更点

- **6DoF位置推定**: ARCoreのVisual-Inertial Odometry (VIO) が返すカメラ姿勢を利用。Androidの方位センサー値を地図のyawとして上書きせず、ARCoreの姿勢に統一。
- **重力水平の地図座標**: 初期カメラ姿勢のyawだけを地図基準に採用。初期のpitch/rollを地図軸へ持ち込まない。
- **床高さ補正**: ARCoreの上向き水平Planeが十分な面積で検出された場合、床高さを採用し地図を再生成。未検出時はカメラ高から約1m下を暫定床として使う。
- **時系列の重複排除**: Raw Depth画像のtimestampが変化したときだけ安定化履歴に追加。同じ深度画像が再投影されているだけのフレームを、独立測定サンプルとして数えない。
- **軌跡CSV**: 録画中の各ARCoreフレームについて、マップ相対X/前方/高さ/yaw、ARCore world XYZ、姿勢quaternion、tracking状態、tracking失敗理由を記録。
- **ArUco非同期処理の安全性**: ARCoreの座標変換をGLスレッドで先に取得し、OpenCVワーカースレッドへARCore `Frame` を渡さない。古いマーカー検出と現在のDepth画像を組み合わせないよう、画像timestamp差が80msを超える測定ペアは破棄。

## 構成

1. 背面カメラ映像: ARCore camera textureをOpenGL ESで表示。
2. 照準距離: Raw Depth 16-bit + confidenceを5×5近傍で採取。confidence 96/255以上の画素を優先し、中央値を距離として使用。confidenceが足りない場合はARCore DepthPoint hit-testを別系統の補完値として表示。
3. 深度点群: 約4Hz、10画素間隔でRaw Depthを点群化し、ARCore camera poseでworld座標へ変換。
4. 位置推定: ARCore VIOによるローカル6DoF pose。位置の原点はセッション開始時の追跡原点であり、GPSのような地理座標ではない。
5. 障害物マップ: 10cm/cell、120×120セル。初期カメラの水平headingを基準に、床より5cm以上・1.8m以下の点を障害物候補としてlog-odds更新。

## 録画出力

録画停止時に以下を共有します。

- `*.mp4`: ARCoreセッション録画。一般的なカメラアプリの4K/高解像度動画ではありません。
- `*.csv`: 照準距離、confidence、DepthPoint/Raw Depthの方式、点群統計など。
- `*_pointcloud.csv`: およそ1秒ごとのRaw Depth点群サンプル。pixel、camera XYZ、world XYZ、confidenceを含む。
- `*_occupancy.csv`: 占有格子のセル単位log-oddsと状態。
- `*_occupancy_map.png`: 上面図。黒=occupied、白=free evidence、灰=unknown。
- `*_trajectory.csv`: ARCore pose軌跡。timestampはナノ秒、位置はメートル、姿勢はquaternion。

## Pixel 6aでの動作

Pixel 6aはGoogleのARCore対応端末一覧に掲載され、Depth API対応です。Depth APIはToFセンサーを必須とせず、端末を異なる視点へ動かすことで得るdepth-from-motionも利用します。

深度情報の品質が出やすいのは概ね0.5〜5mです。ゆっくり横方向へ動かし、特徴のある面（模様のある壁、家具の角、箱など）を複数視点から撮影してください。白一色の壁、透明・鏡面、暗所、高速移動、動く物体では欠測・誤差が増えます。

## ビルド

- Android Studio
- JDK 17
- Android SDK Platform 35
- Gradle Wrapper 8.11.1 / Android Gradle Plugin 8.9.2

Windows PowerShell:

```powershell
.\gradlew.bat :app:assembleDebug
```

`local.properties` は同梱していません。Android Studioが自分のSDKパスで生成します。

## 重要な制約

- **まだPixel 6a実機でビルド・計測検証していません。** Android SDK/実機がない作業環境でソースを更新しています。Android StudioでGradle Sync / Buildし、実機で最初に検証してください。
- ARCore VIOはローカル追跡です。長時間移動でドリフトし、再訪問しても地図全体を閉じるloop closureは本実装にありません。位置精度5cmを保証しません。
- 床Planeが取れなければカメラ高さ-1mを暫定床とします。スマホを高く/低く持つと障害物の高さゲートがずれます。
- 占有格子はRaw Depthの疎な点群から作る実験的マップです。床面・通行可能領域を安全認証するものではなく、薄い物体や低信頼面を見落とします。
- Depthのconfidence値は推定の品質指標であり、距離が正しい確率やcm単位の保証ではありません。
- ArUco補正は補助の実験機能です。印刷した20cmマーカーと独立した実測距離で、Raw DepthとPnPの両方を別々に検証するまで自動補正値を真値扱いしないでください。

## 最低限の実機検証

1. 平らな板/箱を0.5m、1m、2m、3m、5mへ置く。
2. 各距離で照準を中央へ合わせ、10回以上計測。
3. 距離ごとの平均誤差、MAE、RMSE、最大絶対誤差、欠測率を記録。
4. マット面、白壁、木材、金属、透明材を分けて記録。
5. 位置は床に1m間隔のテープ格子を貼り、直線・90°旋回・閉ループ歩行を行い、終点誤差と軌跡ドリフトを比較。
6. 平面検出が働かない場合は、床高さ推定の前提（カメラ高1m）を必ず再確認。

## 座標の定義

- `map_x_m`: 初期カメラ右方向を正。
- `forward_m`: 初期カメラの水平前方を正。
- `height_m`: 検出床面からカメラ中心までの高さ。床Plane未検出時は暫定床基準。
- `yaw_deg`: 初期水平前方に対するカメラheading。
- `world_x/y/z_m`: ARCoreセッション内world座標。別セッション間で同じ原点・方位を保証しない。
