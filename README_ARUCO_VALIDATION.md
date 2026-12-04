# ArUco検証機能追加版

## 機能
- ARCore Raw Depthの低信頼画素を捨てずに診断値として抽出。
- 第1段階の信頼度判定はRaw Depthだけを参照（ArUco値は一切使わない）。
- 第1段階に合格すればRaw Depth値を採用。
- 不合格の場合、校正モードで集めたRaw Depth/ArUco同時観測ペアから線形補正を作成し、補正値を第2段階で再検証。
- ArUcoが測距対象中心から90 view-pixel以内にある場合だけ、校正ペアに追加。マーカーは20cm、DICT_7X7_1000。
- 補正校正ペアは最低10組。時系列先頭70%をfit、後半30%を検証用としてRMS/最大誤差を評価。第2段階の基準はtest RMS <= 0.12m、最大誤差 <= 0.25m、検証ペア>=3、補正履歴5フレーム、時間標準偏差<=0.12m。
- Raw Depth第1段階は strict confidence >=96の画素3個以上、平均confidence>=0.50、履歴5フレーム、時間標準偏差<=0.12m。
- 既存Depth Point fallbackは残すが、Raw Depth/ArUco検証と別の「補完」として明示。
- CSVにraw、corrected、stage1/stage2、ArUco、補正係数、検証RMS、sector、状態を出力。

## マーカー画像の生成
`python tools/generate_aruco_marker.py`（OpenCV contrib対応のPython環境が必要）。IDと出力名は `--id` / `--output` で変更可能。

## マーカー画像の生成
`python tools/generate_aruco_marker.py`（OpenCV contrib対応のPython環境が必要）。IDと出力名は `--id` / `--output` で変更可能。

## 校正の使い方
1. `tools/generate_aruco_marker.py` でID 0のDICT_7X7_1000を生成。印刷時にマーカー本体の黒白領域外周間が20cmになるよう倍率を調整し、余白は寸法に含めない。
2. アプリで「ArUco補正校正を開始」を押す。
3. マーカー中心を画面の照準に合わせ、距離を変えながら10組以上の観測ペアを集める。90px以内の中心一致条件により、位置が離れたRaw DepthとArUcoを混ぜない。
4. 校正モードを停止。係数が表示され、CSV録画を開始すると観測/検証結果が記録される。
5. 校正後の性能評価は、校正時に使っていない距離・角度・環境で追加測定し、結果を確認する。画面に出るtest RMSは校正データ内の時系列holdoutであり、完全に独立した外部試験ではない。

## 注意
- OpenCV依存はMaven Centralから取得するため、初回Gradle Sync時はネット接続が必要。
- OpenCV 5.0のJava API/ネイティブライブラリ構成を使用。`arm64-v8a`向け配布物。
- この環境ではAndroid SDK/Gradle依存を完全に取得できないため、ビルドとPixel実機テストは未検証。Android StudioでSync/Buildし、エラーが出たらそのログを送ってください。
- カメラ画像に対して歪み係数をゼロと仮定してPnPを実行。ARCore image intrinsicsを使い、Marker distanceはtvecのユークリッド距離、Z距離も併記。補正モデルが利用可能になる前はArUco距離をRaw Depth値に代入しない。
- Stage1閾値は初期値。実験データに基づいて調整すること。

## OpenCV/ArUco 初期化診断版

本版ではOpenCV初期化時の例外を隠さず、画面上のArUco状態とLogcatの `ArucoVerifier` タグに記録します。
- `OpenCVLoader.initLocal() が false` : native OpenCVライブラリのロード段階
- `UnsatisfiedLinkError` : native library/ABI/JNIの不整合の可能性
- `NoClassDefFoundError` / `ClassNotFoundException` : AAR内のJavaクラス/モジュール不足
- `検出処理正常 · WxH` なのにマーカー未検出 : 初期化は成功しているため、入力画像・マーカー辞書・画像向き/品質などを調べます
- `Aruco detection failed` : 検出処理中に発生した例外の詳細がLogcatに出ます

Logcatの検索欄に `ArucoVerifier` を入力してログを確認してください。

## 画角内の全マーカー自動検出（今回の改修）

- ArUco検出は照準位置に依存せず、カメラ画像全体から `DICT_7X7_1000` を検出します。
- 検出された各マーカーのID・四隅・中心を取得し、画面上に枠を描画します。
- 各マーカーについて、既知の20cm四方サイズを使ったPnP距離推定と、マーカー中心付近のRaw Depth測定を別々に表示します。
- Raw Depthは各マーカー中心の5×5画素領域から取得し、confidence画素数と平均confidenceを併記します。Raw Depthが取れなくてもIDとPnP距離（成功時）は表示します。
- 既存の画面中央／タップ移動照準によるRaw Depth単独の第1段階検証は維持しています。マーカー検出はこの第1段階判定に混ぜません。
- ArUco補正校正モードでは、照準中央に合わせる条件を撤廃し、画角内の各マーカー中心から取得したRaw DepthとPnP距離をペアにします。IDごとに0.8秒の間隔を設け、Raw Depth側に5画素以上・strict confidence 3画素以上・平均confidence 0.50以上の条件を適用します。
- 録画CSVには検出マーカー数と、各IDのPnP距離・Z距離・Raw Depth・confidence・有効画素数を追加します。

## 今回の変更の確認項目

1. マーカーを画面端に置いても検出枠が表示されるか。
2. 画角内に複数のマーカーを置いたとき、それぞれ別のIDと枠が表示されるか。
3. 各マーカーにPnP距離とRaw Depthが個別に表示されるか（Depthが取得できない場合はRaw `--`、ID/PnPは維持されるか）。
4. 校正モードで照準をマーカーに合わせなくても校正ペア数が増えるか。
5. 中央照準のRaw Depth第1段階判定が、ArUco検出によって合格／不合格を変えられていないか。
