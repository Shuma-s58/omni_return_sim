# omni_return_sim: 停止時の1枚撮影による帰還補正

ROS 2 Humble のシミュレーションと実機向けの帰還実験です。mission は停止・静定後に撮影を要求し、対応する有効な柱観測が届くまで移動しません。移動中は画像で速度を更新せず、固定速度と時間で往路・復路・補正を行います。オドメトリ、TF、旋回、障害物回避は制御に使いません。

## 起動

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select omni_return_sim
source install/setup.bash
ros2 launch omni_return_sim demo.launch.py local_vision:=true
```

実機では外部のカメラ・モータードライバが必要です。Florence-2 側は [README_xavior.md](https://github.com/Shuma-s58/florence2_work/blob/feat/xavior-readme/README_xavior.md) の要求駆動コマンドを使います。

```bash
ros2 launch omni_return_sim real_robot.launch.py \
  local_vision:=false \
  estimate_topic:=/florence2/estimate \
  capture_request_topic:=/florence2/capture_request
```

## 状態遷移

1. INITIALIZING: 停止して基準画像を1枚要求。成功すると固定基準を保存して READY。
2. 目標受理後 WAIT_OUTBOUND_IMAGE: 新しい画像を要求し、成功後に OUTBOUND。往路は目標と基準からの差分で固定指令を計算。
3. WAIT: 停止してタスク完了を待つ。成功通知後 WAIT_RETURN_IMAGE で新しい画像を要求し、RETURN は保存した往路指令を反転。
4. SETTLE → WAIT_CORRECTION_IMAGE: 停止後の1枚と固定基準から補正量を計算。許容誤差外なら CORRECT_MOVE で固定指令を実行します。停止・静定後に新しい画像を取得し、2回目の補正量を計算します。各回で既に許容誤差内なら、その回の移動は省略します。
5. VERIFY_SETTLE → WAIT_VERIFY_IMAGE: 2回の補正判定後、最後の1枚で評価。許容誤差内なら DONE、外なら ABORT。3回目の自動補正はしません。

初期化中の目標は最新1件を保留します。タスク完了サービスは WAIT 中のみ受理します。サービス成功は帰還要求の受理で、帰還完了ではありません。ABORT 後は意図した初期位置に戻して再起動してください。
2回目の補正移動が終わっても、最終確認画像の判定が終わるまではミッション継続中です。この間に送った次の 2D Goal は最新1件を保留し、最終確認が成功した場合に新しい往路画像を要求します。最終確認が失敗して ABORT になった場合は保留した Goal を破棄します。DONE 後に送った Goal はそのまま受理します。`/mission/state` の `state` と `reason` で判定結果を確認してください。
Goal の往路予定時間が `max_leg_seconds` を超えた場合は移動せず READY に戻ります。短い 2D Goal を再送できます。予定時間は `|goal + correction(reference, new_observation)| / travel_speed` で計算されるため、Goal 自体が `max_goal_distance` 内でも超過する場合があります。長い移動を試す場合は `max_leg_seconds` と `max_goal_distance` の両方を確認してください。

```bash
ros2 service call /mission/task_done std_srvs/srv/Trigger '{}'
ros2 topic pub --once /mission/command std_msgs/msg/String '{data: stop}'
```

`auto_return:=true` の場合も WAIT の待機後に帰還画像を取得してから復路を開始します。

## 撮影要求と応答

要求: `/florence2/capture_request`、応答: `/florence2/estimate`。どちらも `std_msgs/msg/String` の JSON、Reliable / Volatile / Keep Last 10 です。launch 引数で Topic 名を変更できます。

```json
{"request_id":"UUID","purpose":"correction","requested_stamp_ns":1797219000000000000}
```

```json
{"request_id":"UUID","source_id":"camera-session-UUID","valid":true,"range_m":3.0,"offset_px":-23.0,"offset_m":-0.0985714286,"capture_stamp_ns":1797219000100000000,"frame_id":42,"inference_time_s":2.5}
```

失敗応答は同じ ID、`valid:false`、`reason` を含みます。mission は現在の要求 ID と撮影時刻を照合し、古い応答を採用しません。各試行の再送では ID を変えず、タイムアウト後の再試行では新 ID を使います。同一プロセスの `source_id` が変わったら ABORT します。画像右方向が `offset_m` の正方向です。

```bash
ros2 topic echo /florence2/capture_request
ros2 topic echo /florence2/estimate
ros2 topic echo /mission/state
ros2 topic echo /cmd_vel
```

## 主なパラメータ

| 引数 | 既定値 |
| --- | ---: |
| `settle_seconds` | 0.5 s |
| `recognition_timeout` | 30 s / 試行 |
| `max_recognition_attempts` | 3 |
| `observation_total_timeout` | 90 s / 観測段階 |
| `travel_speed` | 0.15 m/s |
| `max_goal_distance` | 0.5 m |
| `max_leg_seconds` | 10 s |
| `correction_speed` | 0.05 m/s |
| `max_correction_distance` | 0.30 m |
| `max_correction_move_seconds` | 8 s |
| `camera_tolerance` | 0.03 m |

各待機中は20 Hzでゼロ Twist を送り続けます。認識処理に数秒かかっても `camera_max_age` は使いません。同一ホストの時刻で撮影順を検証するため、別PCに分ける場合は時刻同期が必要です。実機カメラのバッファ遅延と推論時間は実測してください。

## 制約

往路・復路・補正は指令時間に基づく開ループ移動です。車輪スリップ、姿勢変化、カメラ誤認識で実際の位置はずれます。タスク位置からも2本の柱が見える必要があります。2回の補正後も許容誤差外なら ABORT します。実機では車輪を浮かせた状態から `/cmd_vel` と状態を確認し、独立した非常停止と障害物対策を用意してください。
