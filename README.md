# タスク完了通知による帰還（追加仕様）

デフォルトでは指定位置への開ループ移動終了後、WAIT 状態で速度ゼロを配信し続けます。外部タスクノードは `/mission/state` (std_msgs/msg/String の JSON) の state が WAIT になってからタスクを実行し、成功時に `/mission/task_done` (std_srvs/srv/Trigger) を呼び出してください。

```bash
ros2 service call /mission/task_done std_srvs/srv/Trigger '{}'
```

WAIT の場合のみ success=true, message="Return request accepted" を返し、帰還を開始します。WAIT 以外では success=false と現在の状態を返します。応答は帰還開始の受理であり、帰還完了は /mission/state の DONE で確認してください。旧 Topic は購読しません。WAIT 中の新規ゴールも拒否します。通知がなければ無期限に停止待機します。WAIT は実測到着を保証せず、予定移動時間の終了を意味します。通知にはタスクIDがないため、外部側で古い通知や重複呼び出しを防いでください。停止指示 `/mission/command` に `stop` を送ると ABORT になります。独立した非常停止は別途必要です。

旧来の時間待ち自動帰還を使う場合は `auto_return:=true wait_seconds:=2.0` を launch に指定します（実機・シミュレーション共通）。以下の旧説明の WAIT 時間はこのモードに対応します。

---

# omni_return_sim v0.3.0 (ROS 2 Humble)

カメラのみをセンサーとして使用する全方位移動ロボットの帰還実験。既存 pillar_camera_sim の2柱の画像幾何（距離・横ずれ）を参考にした独立パッケージです。既存リポジトリの変更は不要です。

## 起動
Ubuntu 22.04 / ROS 2 Humble を想定。
```bash
sudo apt install -y python3-colcon-common-extensions python3-opencv python3-numpy python3-pytest ros-humble-rviz2 ros-humble-std-srvs
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
# src/ に omni_return_sim フォルダを配置してから
colcon build --symlink-install --packages-select omni_return_sim
source install/setup.bash
ros2 launch omni_return_sim demo.launch.py
```
旧版から更新する場合は src/ で差分ZIPを unzip -o し、再ビルド・再起動する。

## 動作
1. 起動直後は INITIALIZING。停止した状態で連続5件の有効な画像推定値を集め、中央値からの最大偏差が2cm以内なら中央値を固定基準として保存する。無効画像や長い受信間隔ではサンプルを取り直す。基準が取れるまで動かない。
2. READY 後、RViz2 の 2D Pose Estimate または 2D Goal Pose で移動先を指定する。Fixed Frame は home。矢印の向きは無視する。初期化中の指示も最新1件を保存する。
3. OUTBOUND: 起動時基準からのカメラ推定変位を考慮し、移動先への一定速度と継続時間を計算する。実際の移動量は測らない。
4. WAIT: 完了サービスの呼び出しまで停止（auto_return=true の場合は既定2秒）。RETURN: 同じ時間だけ逆方向の速度を指令。
5. SETTLE: 0.15秒停止。CORRECT: 新しい画像推定値と固定基準の差を比例制御で補正。許容誤差8mm以内の新規推定値3件で DONE。
6. 次の指示でも同じ起動時基準を使う。ABORT 後は意図した初期位置に戻して launch を再起動する。基準は再起動まで更新しない。

`home` は操作者の相対目標入力用座標系（起動位置を原点とする）で、制御はTFや真値を参照しない。旧 odom フレーム名も入力互換のため受理するが、同じ相対座標として解釈する。/odom は配信・購読しない。青は真値（評価表示専用）、緑は開始位置、橙は速度指令の積算（評価表示専用）。橙と青が一致する必要はない。plant の負方向移動に20%のスリップを再現する。カメラ画像の生成にのみ真値を使う（RViz表示にも使用）。

## 確認
```bash
ros2 topic echo /mission/state
ros2 node info /return_mission
ros2 topic echo /camera/estimate
```
reference は起動時に固定、reference_samples は採用サンプル数、camera_error_m は画像に基づく残留誤差、travel_duration_s は往路・復路それぞれの指令時間。camera_ready は受信からの鮮度。画像推定が無効な補正中は停止し、20秒で ABORT。移動開始前に画像が無効なら最大5秒待ち、READY に戻る。初期化は有効画像が得られるまで停止して待つ。非常停止（ソフトウェア）:
```bash
ros2 topic pub --once /mission/command std_msgs/msg/String '{data: stop}'
```

## 設定例
```bash
ros2 launch omni_return_sim demo.launch.py reference_frames:=5 auto_return:=true wait_seconds:=0.5 camera_tolerance:=0.008 camera_gain:=2.8 camera_speed:=0.35 travel_speed:=0.5
```
カメラは既定20Hz、移動速度0.5m/s、最大目標距離2m。速度上限は plant に合わせ0.5m/s以下。実機では安全な低速度から調整する。

## Florence-2 / 実機
```bash
ros2 launch omni_return_sim demo.launch.py local_vision:=false estimate_topic:=/florence2/estimate
```
外部推定ノードは /camera/image_raw を購読し、JSON String {"valid":true,"range_m":3.0,"offset_m":0.0} を配信する。offset_m は画像右方向正。低速推論の場合 camera_max_age、camera_gain、camera_speed を調整する。鮮度は受信時刻基準で、外部推論の内部遅延は検出できない。実機では plant を起動せず mission と vision を個別起動し、実機画像と安全な速度制御インターフェースを接続する。焦点距離と柱間隔は vision のパラメータ（既定700px、0.66m）。

## 制約・検証
旋回なし・平坦床・固定カメラ、障害物回避なし。往復は開ループなので指定位置への到達精度は保証しない。帰還時に両柱が見える必要がある。8mmはシミュレーションの観測誤差目標で実機精度の保証ではない。速度指令の通信・タイマーの遅延も誤差要因。実機では独立した非常停止と障害物対策が必要。ROS 2 / RViz2 の実起動は未検証。
