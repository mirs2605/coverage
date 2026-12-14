# coverage (ROS 2 Package)

BLEで受信した清掃範囲ポリゴン (`/cleaning_zone`, `geometry_msgs/PolygonStamped`)
を、Nav2の完全カバレージ機能 ([opennav_coverage](https://github.com/open-navigation/opennav_coverage))
に引き渡すブリッジパッケージです。

詳細な設計は [DESIGN.md](./DESIGN.md) を参照してください。

## 構成

```
coverage/
├── coverage/
│   ├── zone_field.py       # ROS非依存の検証・正規化(pytest対象)
│   ├── zone_map.py         # ROS非依存の地図占有率計算(pytest対象)
│   ├── retry_policy.py     # ROS非依存の再送計数・待機判定(pytest対象)
│   └── coverage_bridge.py  # ROSノード(購読・NavigateCompleteCoverage投入・状態通知)
├── behavior_trees/navigate_coverage_w_recovery.xml # 既定BT(開始点接近+追従回復)
├── launch/production.launch.py # 本番一発起動(hardware+Nav2+coverage_server+BLE+bridge+RViz)
├── launch/coverage.launch.py   # 最小起動(coverage_server+bridge+RViz)
├── rviz/coverage.rviz          # /cleaning_zone + coverage_server可視化の確認用設定
├── test/test_zone_field.py
├── DESIGN.md
└── README.md
```

## 依存の導入

```bash
cd ~/ws  # ワークスペースのルート
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`fields2cover` は `package.xml` で宣言しており、rosdepが導入する。
`opennav_coverage` 関連パッケージは、利用するROS 2環境にあらかじめ導入されていることを前提とする。

## 実行方法

```bash
# 本番一発起動 (RViz付き)
ros2 launch coverage production.launch.py
# RVizなし / BLEなし(手動テスト)
ros2 launch coverage production.launch.py use_rviz:=false enable_ble:=false
# 手動でゾーン投入
ros2 topic pub --once /cleaning_zone geometry_msgs/msg/PolygonStamped "{...}"
ros2 topic echo /coverage/state
```

RVizでは地図・Global Costmap・LaserScan・清掃範囲 (`/cleaning_zone`, オレンジ)・
計画境界 (`/coverage_server/field_boundary`, 緑)・カバレッジ経路
(`/coverage_server/coverage_plan`, 緑)・swath (`/coverage_server/swaths`, 青)・
Nav2計画 (`/plan`, 赤)を確認できます。

## トピック

| 方向 | トピック | 型 |
|-----|---------|----|
| 購読 | `/cleaning_zone` | `geometry_msgs/PolygonStamped` |
| 購読 | `/map` | `nav_msgs/OccupancyGrid`（静的障害物の事前検証用） |
| 公開 | `/coverage/state` | `std_msgs/String` |
| 送出 | `navigate_complete_coverage` | `opennav_coverage_msgs/NavigateCompleteCoverage` アクション |

### 診断トピック

`coverage.launch.py` と `production.launch.py` は既定で `coverage_monitor` を起動する。
`coverage_3d.launch.py` は3D点群の監視を追加する。

| トピック | 型 | 内容 |
|---|---|---|
| `/coverage/phase` | `std_msgs/String` | bridgeの最新段階。transient localなので後から購読しても取得できる |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `coverage/bridge` の占有率・goal ID・feedback・再試行理由、`coverage/topic/*` の実時間Hz・最終受信からの秒数・ゾーン受信後の件数、TFとシミュレーション速度 |

`/diagnostics` は1.0s周期で更新する。`NO_PUBLISHER` は発行元なし、
`NO_MESSAGE` は発行元があるが未受信、`STALE` は連続入力の途絶、
`NON_MONOTONIC_STAMP` は直近30秒以内にヘッダー時刻の重複または逆行、
`MULTIPLE_PUBLISHERS` はセンサー系トピックに複数の発行元を検出したことを表す。
経路と速度指令はイベント型なので、未受信を異常扱いせず `messages_since_zone` で投入後の流れを確認する。
Foxgloveでは `/diagnostics` を Diagnostics – Summary (ROS) パネルに指定し、
`/coverage/phase.data` を State Transitions パネルに指定する。

```bash
ROS_DOMAIN_ID=91 ros2 topic echo /coverage/phase --qos-durability transient_local --once
ROS_DOMAIN_ID=91 ros2 topic echo /diagnostics
```

3Dシミュレーションでbridgeと監視ノードだけを別途起動する場合は
`monitor_profile:=3d` を指定する。監視を止める場合は `enable_monitor:=false` を指定する。

## テスト

```bash
# ワークスペースルートから
python3 -m pytest src/original/coverage/test/ -v
# パッケージディレクトリから
cd src/original/coverage && python3 -m pytest test/ -v
```


実機のproduction起動では、EKFと`base_link → imu_link`の取付TFを有効にします。
車体モデルを別途起動して同じTFを配信する場合は、`enable_static_base_link_to_imu_link_tf:=false`を指定し、配信元を一つにしてください。
シミュレーションは`enable_mirs:=false`で呼び出し、実機のTF・センサ・EKFを追加しません。

## 実機のGLIMによる3D地図作成

起動入口とJSON設定はcoverageが管理し、車体・EKF・首振りLiDARは
nodding_lidarのbringupを通じて起動します。mirsにGLIM固有設定は置きません。
別の車体launchやproduction.launch.pyと同時に起動しないでください。
この入口はNav2、BLE清掃、RTAB-Mapを起動しません。

GLIMの導入は[公式手順](https://koide3.github.io/glim/installation.html)を参照してください。
依存パッケージはrosdepで管理します。GLIMの配布元を導入し、
`config/rosdep.yaml`をrosdepのローカル定義として登録した環境で依存を解決してください。
GLIM配布パッケージの設定は編集せず、一時ディレクトリへコピーした設定に
coverageの`config/glim/*.json`を重ねて使用します。

```bash
cd /home/developer/ws
rosdep install --from-paths src/original/coverage --ignore-src -r -y
colcon build --symlink-install --packages-select coverage
source install/setup.bash
ros2 launch coverage slam_3d_glim.launch.py \
  esp_port:=/dev/ttyUSB1 lidar_port:=/dev/ttyUSB0 \
  servo_angle_port:=/dev/ttyACM0
```

ワークスペースのパスは環境に合わせて変更してください。mirsとnodding_lidarも
ビルド・source済みである必要があります。起動すると実機ドライバとサーボ通信が有効になります。
ROS_DOMAIN_IDは90、use_sim_timeはfalseが既定です。

`/points`をEKFの`odom`で移動補償し、`imu_link`座標へ変換した点群を
`/glim/input_points`へ送ります。蓄積時間は`cloud_assembling_time`（既定2.0 s）、
間引き幅は0.05 mです。IMU入力は`/imu/data_raw`（加速度m/s²、角速度rad/s）です。
機体のIMU取付TFとメッセージの軸・原点が一致することが前提です。
IMU原点へ変換するため`T_lidar_imu`は単位変換を指定しています。
首振り点群は移動補償済みとして扱い、GLIMの点ごとの時刻推定は無効です。
実機センサの雑音・時刻ずれ・蓄積時間は計測して調整してください。

出力TFは`glim_map → glim_odom → glim_base`で、glim_baseはIMU原点の推定座標です。
車体EKFのTFと分離しており、Nav2のmap→odomや2D占有地図には接続しません。
点群・IMU・必要なTFが届かない場合は地図更新を保証しません。
`ros2 topic hz /glim/odom`等で更新を確認してください。実機の推定精度は未検証です。

`enable_glim_viewer:=true`でビューアを起動します。
`glim_config_path:=/絶対パス/設定ディレクトリ`で設定を変更できます。
終了時の保存先は`dump_path`（既定`~/mirs_maps/glim_dump`）です。
セッションごとに別の保存先を指定してください。保存形式・閲覧方法は
[GLIM公式ガイド](https://koide3.github.io/glim/quickstart.html)を参照してください。

## 定時清掃

`cleaning_scheduler` が削除記録を含む最大32件の週次予約をSQLiteに保存する。PCとBLE受信ノードは
`/cleaning_schedule/manage` の `GET`、`SET`、`DELETE` を使う。GETはID順のindexで取得する。変更には予約ID、取得時のexpected_revisionとそれより大きいnew_revisionが
必要で、競合時は変更を拒否する。同時刻はID順に判定し、開始要求は1件までとする。既定の保存先は
`~/.local/share/mirs/cleaning_schedule.sqlite3`、タイムゾーンは `Asia/Tokyo`。
ノードの `database_path` と `timezone` パラメータで変更できる。

| 起動引数 | 既定値 | 動作 |
|---|---|---|
| `enable_schedule` | `false` | 予約管理ノードを起動し、bridgeから地図の識別子を通知する |
| `enable_schedule_ble` | `false` | BLE越しの予約操作を公開し、GATTの読み書きに認証付き暗号化を要求する |
| `enable_scheduled_start` | `false` | スケジューラから開始要求を送信し、bridgeで実行許可を確認する |

`production.launch.py` と `coverage.launch.py` が上記の引数を受け付ける。
走行させずにPCから保存状態を確認する例。

```sh
ros2 launch coverage coverage.launch.py enable_schedule:=true enable_ble:=false enable_coverage_server:=false use_rviz:=false
ros2 service call /cleaning_schedule/manage mirs_msgs/srv/ManageCleaningSchedule '{operation: 0}'
```

登録には有効な地図の識別子と `map` 座標系の清掃範囲 [m] が必要。
bridgeが `/map` の寸法、原点、占有セルから識別子を作り、
`/coverage/map_revision` に通知する。清掃範囲は予約時点の地図に紐づけ、
地図の内容が変わると再登録が必要になる。

定刻の開始要求は `/coverage/start_scheduled` へ送る。実機の開始には
`/coverage/scheduled_start_allowed` を発行する機体側の監督処理が必要で、
既定の起動構成にはその発行元を含まない。監督処理は非常停止、手動操作、バッテリーなど
機体の開始条件を確認し、許可中だけ `std_msgs/Bool` の `true` を2.0 s未満の間隔で発行する。
bridgeは許可失効または地図変更を対象ゴールに記録する。Nav2からの受理応答を待っている
場合も、受理後に取消を要求する。対象ゴールの取消は許可が復帰した後も継続する。
取消が拒否された場合や応答が途絶えた場合は2.0 s間隔で再送し、ゴールの終了を確認する。
取消を要するゴールの終了が確認できるまで、`/coverage/phase` に `CANCELING` を表示する。
予約走行中に受け取った手動の範囲は、予約ゴールの終了を確認してから送信する。
さらに地図一致、自己位置変換の鮮度、Nav2の受付可否、手動走行の保留・実行状態を確認する。
この許可トピックは機体側の非常停止やモーター安全制御と併用する。

開始期限は予定時刻から5 s。期限切れ、機体の停止中に過ぎた予定、実行中の別要求がある回は
持ち越さない。予約の削除は次回以降に適用し、受付済みの走行は既存の停止操作で扱う。
`last_result` は直近の受付結果で、走行中・完了などの状態は `/coverage/phase` で確認する。
`upcoming_days` は、次回予定 `next_run` の地方日付から7日間に実行する日付の差 [日] を返す。
実行時刻が存在しない日は一覧から外す。
