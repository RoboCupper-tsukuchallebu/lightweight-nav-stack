# lightnav_localization

LiDAR・車輪オドメトリ・GPSをGTSAMの固定長窓の姿勢グラフで融合し、`map` 座標の `base_footprint`
姿勢を出す自己位置推定パッケージ。lifecycle ノード（`localization_node`）が `mode` で 2 通りに動く。

- `localization`: 事前地図（`map.pcd`）と照合して、`map` 座標の姿勢を出す。
- `mapping`: 地図を作る。`~/save_map`（か deactivate / shutdown）で全キーフレームをバッチ再最適化し、
  保存した地図の置き場（`saved_maps_dir`、既定は `map_output_dir` の隣の `maps`）に新しく作るディレクトリ
  `map-YYYYMMDD-HHMM/` へ `map.pcd` / `map.yaml` / `trajectory.csv` を書く。`map_output_dir`（localization が読む地図）は
  上書きしない（Issue #134。下の「保存先」）。
  保存は 3 段階で、段階ごとに 3 つのファイルをそろえて置き換える。停止の制限時間で途中で打ち切られても、
  最後に終わった段階の地図が残る（どの段階まで進んだかはログの `map save: ...` と `map.yaml` の `batch_optimized` で分かる）。
  1. 仮の地図: オンライン推定の姿勢のまま書く（最適化を待たない。`batch_optimized: false`、`position_std_m` は `nan`）。
  2. 最適化後: バッチ再最適化の結果で書く（`batch_optimized: true`、`position_std_m` は `nan`）。
  3. 最終: ループ閉じ込み（行う場合）のあと、標準偏差つきで書く（`save_stage: final`）。ループ閉じ込みを行ったときだけ `loop_closure_count: <本数>` も書く。

  | 保存のきっかけ | `loop_closure_enabled: false`（既定） | `loop_closure_enabled: true` |
  |---|---|---|
  | `~/save_map` の呼び出し | 段階 1 → 2 → 3（ループなし） | 段階 1 → 2 → **ループ閉じ込み** → 3 |
  | 停止（deactivate / shutdown。`docker compose stop`） | 段階 1 → 2 → 3（ループなし） | 段階 1 → 2 → 3（**ループなし**） |

  `map.yaml` の `save_stage`（`preliminary` / `optimized` / `final`）と `loop_closure_count` は、無くても読める（古い地図）。
  - 最適化（段階 2）が失敗したら、保存は失敗を返し、段階 1 の地図が残る。ループ閉じ込みか段階 3 が失敗したら、失敗を返し、段階 2 の地図が残る。
  - ループ閉じ込みか段階 3 が失敗したら、その呼び出しで足したループの拘束をすべて外し、姿勢グラフを段階 2 の状態に戻す。`save_map` の失敗では記録を止めないので、そのあとの停止時の保存は、ループなしで段階 3 まで進める。
  - 前の保存が段階 2 以上まで書いていて、キーフレームが増えていなければ、次の保存は段階 1 を書かずに段階 2 から始める（進んだ地図を仮の地図で上書きしない）。
  - `save_map` が成功したあと、キーフレームが増えていなければ、もう一度呼んでも保存し直さずに成功を返す（`message` は `map already saved (no keyframe added since): <保存したディレクトリ>`）。成功の `message` は `saved <キーフレーム数> keyframes, <点の数> map points to <保存したディレクトリ>; loop closures: <本数 または off>; <秒> s`。
  - `~/save_map` が成功したあとは記録を止め、停止時の保存は飛ばす（ループを閉じた地図が上書きされない）。**屋外では「`save_map` を呼んでから止める ＝ ループを閉じた地図」「呼ばずに止める ＝ ループなしの地図」**。
  - ループ閉じ込みの間（Mac で 3 分強）、ノードはほかの処理をしない（位置も状態も出ない）。**機体を止めてから `save_map` を呼ぶ**。応答は終わるまで返らない。
  - **停止時の保存の制限時間は 45 秒**（`docker/compose.yaml` の `sigterm_timeout:=45`、そのあと `sigkill_timeout:=10`、全体は `stop_grace_period: 60s`）。超えるとノードは強制終了され、最後に終わった段階の地図が残る。ループ閉じ込みの途中で止められたときは段階 2 の地図。
  - ビューアのサービス画面から止めると `save_map` は呼ばれない（`docker compose stop` と同じ扱いで、ループなしの地図になる）。ループを閉じた地図が要るときは、止める前に `save_map` を呼ぶ。

### 保存先と「この地図を使う」（Issue #134）

- 今使う地図（active map）は 1 か所: mapping では `map_output_dir`、localization では `map_file` のディレクトリ（docker では両方 `/data/map`）。
- 保存した地図の置き場は `saved_maps_dir`（既定 `""` = active map のディレクトリの隣の `maps`。`/data/map` なら `/data/maps`。末尾の `/` は無視する）。保存 1 回で 1 ディレクトリ。
- `~/save_map` と停止時の保存: `<saved_maps_dir>/map-YYYYMMDD-HHMM/`（同じ分に 2 回目なら `-2`、`-3`）。日時はコンテナのローカル時刻（`TZ` が無ければ UTC）。
- `~/save_map_with_options`（`lightnav_msgs/SaveMap`。mapping だけ）:
  - `overwrite: false`: `name` が空なら上と同じ。`name` があれば `<saved_maps_dir>/<name>/`。既にある名前は拒否する（上書きしない）。
  - `overwrite: true`: `name` は空でなければ拒否する。まず `<saved_maps_dir>/.saving-<日時>/` に保存し、成功したら今の active map を `<saved_maps_dir>/<日時>-replaced/` に rename し、保存したものを active map に rename する。保存の途中（ループ閉じ込みで数分）で止められても active map は空にならない。
  - 名前: 英数字・`-`・`_` だけ、1〜64 文字。
  - 応答の `saved_directory` が地図の場所。
- 保存に成功すると記録を止める（今までどおり）。そのあとキーフレームが増えていないとき、`name` も `overwrite` も無い呼び出し（`~/save_map` を含む）は前の保存を報告するだけ。`name` か `overwrite` がある呼び出しは、前に保存したディレクトリをコピーする（もう一度最適化はしない。ループの拘束が二重に入るため）。
- 保存が途中で失敗したとき、何か書けていればそのディレクトリは残し（`message` に場所が出る）、空なら消す。
- `overwrite: true` で地図は書けたが active map との入れ替え（rename）だけ失敗したとき（例: `saved_maps_dir` が別のファイルシステムで `EXDEV`）: `success: false` で、`saved_directory` に `.saving-<日時>/` が入る。その地図を保存済みとして記録し、記録も止める（成功したときと同じ）。もう一度呼ぶとその地図のコピーで入れ替えを試し、停止時にも保存し直さない。`.saving-<日時>` は `use_map` の名前にできないので、使うときは手で別の名前に変えるか `data/map` にコピーする。
- `overwrite: true` と `use_map` は、入れ替えの rename の前に新しい地図のファイルとディレクトリを `fsync` する。機体の電源が入れ替えの直後に落ちても、`data/map/map.pcd` が長さ 0 にならない。
- `~/use_map`（`lightnav_msgs/UseMap`。localization モードで active のときだけ。mapping では拒否）: `<saved_maps_dir>/<name>/` の `map.pcd`（と `map.yaml`）を先に読んで確かめ、`<saved_maps_dir>/.using-<日時>/` にコピーし、今の active map を `<日時>-replaced/` に rename してから、コピーを active map に rename し、`~/reload_map` と同じく読み直す。位置合わせはやり直しになる（`set_initial_pose` か GNSS。走行中に呼ばない）。保存した地図はそのまま残る。
  - `map_yaml` が `map_file` と別のディレクトリにあるときは拒否する（新しい `map.pcd` と古い `map.yaml` の原点が組になるため）。
  - 読み直しに失敗したときは、ディスクは新しい地図、メモリは古い地図のままで失敗を返す（localization を起動し直す）。
  - `/data/map` がまだ無い機体では localization が起動できないので `use_map` も呼べない。最初の地図は `save_map_with_options` の `overwrite: true` で作るか、手でコピーする。
- 何も消さない。`-replaced` は溜まるので、要らなければ人が消す。
- `keyframes.bin`・`trajectory.csv`・`map.yaml` は、いつも `map.pcd` と同じディレクトリにそろう（コピーも退避もディレクトリごと）。

### `keyframes.bin` の書き方と古いファイル（Issue #127）

`keyframes.bin` は、地図 3 ファイル（`map.pcd`・`trajectory.csv`・`map.yaml`）を置いたあとに、次の順で書く。

1. 同じディレクトリに `keyframes.bin` が既にあれば、`keyframes.bin.stale-<UTC 日時>`（例: `keyframes.bin.stale-20261203T014500Z`。同じ名前があれば `-1`、`-2` を付ける）に名前を変える。古い `keyframes.bin` は新しい地図と食い違うので、新しい地図の横には置かない。消さず、上書きもしない。
2. 新しい `keyframes.bin` を `keyframes.bin.tmp` に書く。
3. `keyframes.bin.tmp` を `keyframes.bin` に rename する。

こうすると、書き込み中にプロセスが殺されても、古い `keyframes.bin` が新しい地図の横に残らない。

- `keyframes.bin` を書く設定（`true`）でも書かない設定（`false`、既定）でも、1 は行う。`false` のときは 2 と 3 を行わない。
- 1 の名前変更が失敗したら、`true` でも新しい `keyframes.bin` は書かない（古い実走データを上書きで失わないため）。地図は保存され、警告をログ（`map save: ...`）に出す。2 や 3 が失敗したときも同じで、地図は残り、`keyframes.bin` は外れて警告が出る。
- **`keyframes.bin.stale-*` は溜まる。ノードは消さない。要らなければ人が消す。**（1 回の保存は 84 MB ほどなので、SSD の空きに気をつける。）
- 保存の途中の段階（`Localizer::save_map` の 2 段階目以降）は、最初の段階が書いた `keyframes.bin` を名前変えもせず残す。
- 前回の保存が殺されて残った `keyframes.bin.tmp` は、次の保存が消す。
- 「アトミック」は、書き込み中にプロセスが死ぬ場合の話で、電源断は守らない（fsync をしていない）。

### `keyframes.bin` と `trajectory.csv` の突き合わせ（Issue #127）

`keyframes.bin`（`map_save_keyframe_clouds: true` のとき）は `LNKF1` 形式で、キーフレームごとに `node_index`・`stamp`・点（base 座標の float32 xyz）を持つ。`trajectory.csv` には `node_index` の列が無い。**行の順番をキーフレームの `node_index` や並びと同じとみなしてはいけない**:

- 姿勢を持たないキーフレームは `trajectory.csv` に行を作らない（`make_trajectory`）。
- mapping 中に姿勢グラフの最適化が失敗して窓が再起動されると、`node_index` が 1 つ飛ぶ。合成コースで 20 秒に失敗させて測ると、71 キーフレームのうち 51 で行番号と `node_index` が食い違った（再起動より後のすべて）。

`read_trajectory_csv` が返す `node_index` は行番号であり、そのまま `keyframes.bin` と組み合わせると、再起動より後のキーフレームが隣の行の姿勢で地図に置かれる。突き合わせには `match_trajectory_to_keyframes(keyframes, rows, stamp_tolerance_s)` を使う。

- `stamp` が許容差以内の組を 1 対 1 で対応づけ、`node_index` をキーフレームのものに直す。
- 対応しない行・キーフレームは一覧にして返す。近すぎて 1 つに決まらない組も、推測せず不一致にする。
- `loop_closure_probe` もこれを使い、不一致なら終了コード 1 で止まる。

`trajectory.csv` の `stamp_sec` は有効数字 12 桁で書かれる。

- Unix 時間の stamp（整数部 10 桁）は 0.01 s に丸められ、`keyframes.bin`（float64 のまま）との差は最大 0.005 s になる。double の表現誤差でわずかに超える（1764000000.125 で 0.0050001 s）ので、ちょうど 0.005 s の許容差では足りない。
- 許容差の既定は 0.01 s（`kDefaultStampToleranceSec`）。キーフレームは 1 s か 1 m 以上離れるので、近い 2 つを取り違えにくい。

## 起動

```bash
pixi run build
pixi run ros2 launch lightnav_localization localization.launch.py \
  map_file:=/absolute/path/map.pcd \
  map_yaml:=/absolute/path/map.yaml
```

launch は起動役（`lightnav_bringup` の `lifecycle_supervisor`）で lifecycle を `configure` → `activate` まで自動で進める。
起動役は `get_state` で状態を読んで足りない遷移を送り（`transition_event` の取りこぼしで `inactive` のまま残る競合を避ける。
Issue #82）、1 回で終わって見張らない。起動後に手で `deactivate` した（mapping では地図が保存される）ノードは `inactive` のまま残る。
失敗は ERROR ログと起動役の終了コード 1 で分かる（launch は止まらない）。`map_file` は localization
モードでは必須で、読めない・空の場合は `configure` が失敗する。`map_yaml` は任意で、無い
（または原点が無い）場合は GPS を無効化し `last_error` に残す。`params_file:=...` で
`config/localization.yaml` を差し替えられる。

現地で調整した値は `local_params_file:=...`（既定 `/config/robot.local.yaml`、ビューアが書く）から、`params_file` のあとに重ねて渡す（`params_file` が `robot.yaml` でも `localization_indoor.yaml` でも同じ）。同じパラメータは重ねファイルが勝つが、launch 引数の `mode`・`map_file`・`map_yaml` は重ねファイルにも勝つ。ファイルが無い・空・コメントだけのときは何もしない。重ねてよいのは `obstacle_monitor`・`controller_node`・`lightnav_mission`・`localization_node` だけで（`robot.launch.py` と同じ一覧。1 つのファイルが両方の launch に読まれ、ノードは自分以外の節を無視する。ユーザー確認待ち）、ほかのノード（`safety_gate_node`・`/**`・名前空間つきの名前など）があるとファイルのパスとノード名を示して起動を止める。値が `y`・`n`・`inf`・`1e3` のように rcl が bool や数として読みうる文字列のときも止める（引用符付きでも）。形の誤り・壊れた YAML・読めないときも止める。一度だけ読んで検査し、そのバイト列の一時コピーを渡し、sha256 と `node.parameter` を INFO で出す（`docker/README.md`）。室内用の `params_file` を選んでいても重ねファイルの `localization_node` の値が勝つ。

ノード単体で動かす場合:

```bash
pixi run ros2 run lightnav_localization localization_node --ros-args \
  -p map_file:=/absolute/path/map.pcd -p map_yaml:=/absolute/path/map.yaml
pixi run ros2 lifecycle set /localization_node configure
pixi run ros2 lifecycle set /localization_node activate
```

## フレームと外部パラメータ

TF の木は `map → odom → base_footprint → base_link → velodyne / gnss`。本ノードは
`map→odom` だけを配信し、`odom→base_footprint`（車輪オドメトリ）と
`base_footprint→base_link→velodyne / gnss`（`robot_state_publisher`）は出さない。

LiDAR の外部パラメータ（`base_frame→点群の frame_id`）と GPS アンテナの位置
（`base_frame→gps_frame`、既定 `gnss`）はパラメータではなく **TF から読む**。最初に必要に
なったとき（`on_activate` 後）に lookup し、取れるまでは `INITIALIZING` のまま
`last_error` を出す。`lidar_to_base_xyz_rpy` / `gps_antenna_xyz` パラメータは持たない。

LiDAR の取り付け（傾き）は、bag の `/tf_static` で確かめる。HDL-32E の最下ビームの角度（−30.67°）は LiDAR の傾きではない。
2026-11-28 と 11-29 の bag では、`base_link → velodyne` は xyz = (0, 0, 0.5665)・roll 0°・pitch 0°・yaw +90°（水平置き）で、`base_footprint → base_link` の z = 0.0935 と合わせて LiDAR は `base_footprint` の 0.66 m 上にある（Issue #127）。確かめ方（rosbag2_py のある環境で。`pixi run` の中で動く）:

```python
import math, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf_static"]))
while reader.has_next():
    _, data, _ = reader.read_next()
    for t in deserialize_message(data, get_message("tf2_msgs/msg/TFMessage")).transforms:
        q = t.transform.rotation
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
        print(t.header.frame_id, "->", t.child_frame_id, t.transform.translation, "pitch[deg]", pitch)
```

## トピック・サービス

| 名前 | 型 | QoS | 備考 |
|---|---|---|---|
| `/wheel/odom`（`wheel_odom_topic`） | `nav_msgs/Odometry` | reliable, depth 50 | `odom`→`base_footprint`、50 Hz |
| `/velodyne_points`（`points_topic`） | `sensor_msgs/PointCloud2` | reliable, depth 5 | organized / `is_dense: false` / NaN 可。`x,y,z,time` を読み、`time` が無ければ 0、非有限の点は捨てる |
| `/gps/fix`（`gps_topic`） | `sensor_msgs/NavSatFix` | reliable, depth 10 | ENU は `map.yaml` の原点基準 |
| `imu_topic`（既定 `""` = 購読しない。ロボットでは `/imu/data_raw`） | `sensor_msgs/Imu` | best effort, keep last 2000 | 外付けのジャイロ（「IMU（外付けのジャイロ）」の節） |
| `/lightnav/localization/odom` | `nav_msgs/Odometry` | reliable, depth 10 | `map`→`base_footprint`、共分散あり、stamp は入力 `/wheel/odom` と同一 |
| `/lightnav/localization/status` | `lightnav_msgs/LocalizationStatus` | reliable, transient_local, depth 1 | `status_rate_hz`（既定 2 Hz）+ 状態変化時 |
| `/lightnav/localization/aligned_scan` | `sensor_msgs/PointCloud2` | SensorDataQoS | デバッグ（`map` 座標） |
| `/lightnav/localization/map_cloud` | `sensor_msgs/PointCloud2` | reliable, transient_local, depth 1 | Foxglove 用のプレビュー（`map` 座標）。mapping: これまでのスキャンを `visualization_voxel_m` で間引いて積んだ点（オンライン推定の姿勢で置くので、保存される `map.pcd` とは少し違う）。localization: 事前地図。購読者がいて内容が変わったときだけ `visualization_rate_hz` で出す |
| `/lightnav/localization/path` | `nav_msgs/Path` | reliable, transient_local, depth 1 | これまでの `map`→`base_footprint` の軌跡（`path_min_step_m` ごと、最大 `path_max_poses` 個）。`map_cloud` と同じ条件で出す |
| `/tf` `map→odom` | TF | — | `publish_tf: false` で停止 |
| `~/set_initial_pose` | `lightnav_msgs/SetInitialPose` | 既定 | `frame_id=map`。orientation が単位元かつ `covariance[35] < 0` なら yaw 未指定 |
| `~/reload_map` | `std_srvs/Trigger` | 既定 | `map_file` / `map_yaml` を読み直して再初期化 |
| `~/save_map` | `std_srvs/Trigger` | 既定 | mapping モードだけ。3 段階で `<saved_maps_dir>/map-YYYYMMDD-HHMM/` に保存する（`map_output_dir` は上書きしない。`loop_closure_enabled` が真ならループ閉じ込みも行う。詳細は冒頭）。成功するとその後のキーフレームの記録を止める（続きを記録するには mapping を起動し直す）。応答はループ閉じ込みが終わるまで返らない |
| `~/save_map_with_options` | `lightnav_msgs/SaveMap` | 既定 | mapping モードだけ。`name` を付けて別に保存するか、`overwrite: true` で今の地図を退避してから `map_output_dir` に保存する（「保存先と『この地図を使う』」） |
| `~/use_map` | `lightnav_msgs/UseMap` | 既定 | localization モードだけ。保存した地図を `map_file` のディレクトリに入れて読み直す（今の地図は退避する） |
| `~/evaluate_initial_pose` | `lightnav_msgs/EvaluatePose` | 既定 | localization モードで active のときだけ。初期位置の候補 (x, y, yaw) を今のスキャンで地図に照合して評価する。状態は変えない（「初期位置の候補の評価」） |

## 初期位置合わせ（localization モード）

1. 位置: `~/set_initial_pose` があればその位置（ビューアで置いた姿勢が先）。無ければ、GNSS が RTK の Fix・Float（`NavSatStatus` 2・1）の
   fix を出したときに、その位置（アンテナ）のまわりの探索が決める（Issue #141。後述の「GNSS からの自動の初期化」）。単独測位（0）では決めず、
   初期位置を待つ。
2. 向き: service に yaw があればそれ。無ければ（位置だけ置いたとき）静止スキャンを `init_scan_count` 個ため、
   `init_yaw_step_deg` 刻みの粗照合 → 精照合を行い、`init_inlier_ratio_min` 以上で採用する。GNSS が決めるときは、探索が位置と向きを一度に決める
   （この yaw の粗照合は使わない）。
3. 失敗・TF 待ち・GPS 待ちの間は `INITIALIZING` のまま `last_error` を出す。odom は出さない。
4. `~/set_initial_pose` で置いた姿勢は、地図との探索でずらさない（Issue #138）。ただし `initial_pose_search_enabled: true`
   （既定）では、まず 5 の探索（Issue #141）をかける（正しく置いた姿勢は別の場所へ動かさず、外れて置いたときだけ動かす）。
   5 を切る（`false`）と、以下の #138 の動きになる。
   - yaw あり: 探索をせず、置いた姿勢から `ODOM_ONLY` で始める。そのあとは走行中と同じ、ゲート付きの地図照合
     （`map_gate_translation_m` / `map_gate_rotation_rad`）が局所で微調整する。照合が基準を満たさなければ、置いた姿勢のまま `ODOM_ONLY` で進む。
   - yaw 未指定: 向きが無いので 2 の探索で yaw を決める。`set_initial_pose_keeps_position: true`（既定）では
     **探索の yaw だけを使い、位置は置いた位置のまま**にする。false にすると、従来どおり探索の精照合で動いた位置も使う。
5. 置いた姿勢のまわりの探索（Issue #141、`~/set_initial_pose`）。後述の「置いた初期位置のまわりの探索」。
6. GNSS からの自動の初期化（Issue #141）は 5 と同じ探索を使う。後述の「GNSS からの自動の初期化」。以前の、GNSS の位置から yaw の粗照合をする方式は、
   localization モードでは使わない（失敗すると 2〜3 秒ごとにやり直して executor を止めていた）。

## GNSS からの自動の初期化（Issue #141）

`gnss_auto_init_enabled: true`（既定）のとき、初期位置を置かなくても、GNSS が RTK の Fix か Float を出していれば自動で決まる。

1. **対象は RTK の Fix・Float だけ**: `NavSatFix.status` が 2（`GBAS_FIX`、Fix）か 1（`SBAS_FIX`、Float）で、`gnss_auto_init_min_status`（既定 1）以上のとき。
   **単独測位（0）では決めない**（初期位置を待つ。下限は 1 か 2 しか設定できず、0 は configure で拒む）。X13 の `gps_topic` は `/gnss/merged`
   で、`gnss_merge_relay.py` が `/rtk/fix_all`（status 1 以上だけ）と `/fix_all`（単独測位。`datagnss_ma10p` の `fix_all` は 4・5 の CLAS 以外は `STATUS_FIX`=0）を
   まとめ、**status は元のまま**流す（`blend_seconds` > 0 の切り替えの間だけ 0 にする。compose は 0）ので、そのまま使える。
2. fix の位置（アンテナ）を「置いた位置」、yaw 無しとして、置いた初期位置のまわりの探索（半径 `initial_pose_search_radius_m`・向きは全周）を別スレッドで走らせる。
   使える fix（`init_gps_max_std_m` 以下、`init_gps_reported_std_max_m` の判定も従来どおり）と、新しいスキャン（deskew 済み、1 s 以内）が揃ってから始める
   （スキャンを待つだけで試しの回数と上限を使わない）。アンテナと base の差（レバーアーム）は半径の中に収まるので、探索が base の姿勢を直接決める。
   **fix の位置は「置いた姿勢」として扱う**（決定 (a')。PR #148 のレビュー H1）。RTK の fix は cm 級なので、数 m 動いた答えはほぼ誤りになる。
   似た場所が並ぶ地図（fit が 1 付近で飽和し、差が 0.01 以下の揺れに収まる）で、fit の最大だけで選ぶと、fix から離れた別の場所へ動いて始めてしまう。
   - **アンカー半径**（base の位置の fix からの距離）を status ごとに決める。**Fix: レバーアームの水平の長さ + `gnss_auto_init_fix_anchor_margin_m`（既定 0.5 m）**、
     **Float: `gnss_auto_init_float_anchor_radius_m`（既定 2.0 m、固定）**。どちらも仮の値で、実データで見直す。
   - 当たり（収束し、`inlier_ratio` が基準以上で、探索の半径の中）のうち、**アンカー半径の内側のものは「置いた姿勢と同じ」**。その中では fit が最大の姿勢を採る
     （yaw は未知なので、半径は「どこか」を決め、「どちら向きか」は fit で決まる）。
   - **アンカー半径の外側の当たりは、内側の最良の fit を `initial_pose_search_move_margin`（既定 0.10）を超えて上回ったときだけ**採る。
     内側に当たりが無いときは、外側の最良の当たりを採る（余裕なし）。
   - 精密化（GICP）は、半径の内側の姿勢と外側の姿勢を**別々に** `initial_pose_search_refinement_count`（既定 6）個ずつ取る（最大 12 個）。粗い fit が少し高い似た場所が枠を使い切って、
     fix の近くを一つも詰めない、ということが起きない。GICP が増える分の時間は X13 の `/diagnostics` の `initial_pose_search_seconds` で確かめる（Mac で 0.3〜0.5 s）。
3. **決まったら** その姿勢（スキャンの時刻から今までの車輪 odom の進みを掛けたもの）で始める。status の `last_error`・`/diagnostics`・ログに出る（下記）。
4. **決まらなかったら**（当たり無し・上限 `initial_pose_search_time_limit_s`・地図の外）**何も置かず**（置いた姿勢のまま始めない。yaw の粗照合にも落とさない）、
   `gnss_auto_init_retry_interval_s`（既定 10 s）を空けたあとの、次の RTK の fix で試す。時間の上限を超えたときは、「置いた位置で始める」のではなく、決まらなかった扱いで次を待つ
   （置いた位置が無いため）。探索は worker スレッドで走るので node は止まらない。
5. **ビューアで置いた姿勢（`~/set_initial_pose`）が先**: 置かれている間（探索中・始まるのを待っている間）は始めない。GNSS の探索が走っている間に置かれたら、その探索は取り消され、
   答えは捨てられる。`~/reload_map` / `~/use_map` でやり直しになる。始まったあと（TRACKING 以降）に GNSS が初期化し直すことはない。
6. `gnss_auto_init_enabled: false` のときは GNSS では決めず、ビューアで置くのを待つ。`initial_pose_search_enabled`（`~/set_initial_pose` の探索）とは別のスイッチで、
   どちらも同じ `initial_pose_search_*` の値（半径・刻み・基準・上限）を使う。

- **どこに出るか**（メッセージの型は変えない。`LocalizationStatus` に欄を足さず、`last_error` の文字列）:
  - `status.last_error`（30 秒）: 決まったとき `GNSS auto initial pose: decided from the RTK Fix fix; hit (inlier ratio 0.93, criterion 0.50, fit 0.981); moved 0.3 m from the antenna position, within the anchor radius 0.70 m (the fix was right)`
    （Fix は Float のことも。アンカー半径の外へ動いたときは `, outside the anchor radius 0.70 m (<理由>; best fit within the radius ..., margin 0.10)`）。決まらなかったとき `GNSS auto initial pose: not decided from the RTK Fix fix (<理由>); trying again at the first RTK fix after 10 s`。
    決まったことはエラーではないが、ビューアが表示できるよう、置いたまわりの探索の失敗と同じ `last_error` に出す（`errors` の diagnostics のレベルは変えない）。
  - `/diagnostics` の `localization_node: state`: `gnss_auto_init_enabled` / `gnss_auto_init_state`（`disabled`・`waiting_for_rtk_fix`・`searching`・`decided`・`retry_wait`・`not_needed`＝ビューアが置いた姿勢が先）/
    `gnss_auto_init_attempts` / `gnss_auto_init_fix`（`Fix`・`Float`）/ `gnss_auto_init_anchor_radius_m`（その試しのアンカー半径）/ `gnss_auto_init_moved_m`（決まったとき、fix の位置から動いた距離）/
    `gnss_auto_init_within_anchor`（決まったとき、答えがアンカー半径の内側＝fix が正しかったか）/ `gnss_auto_init_next_try_in_s`（決まらなかったとき）/
    `initial_pose_source`（`gnss`・`service`）。探索の値（`initial_pose_search_*`）も同じところにある。
  - ログ: INFO（始めた・決まった）と WARN（決まらなかった）。
- 単独測位だけのときは `INITIALIZING` のまま待つ（`gnss_auto_init_state` は `waiting_for_rtk_fix`）。ビューアで置けば始まる。
- 探索の途中で `deactivate` → `activate` したときは、GNSS が置いたアンテナの位置を捨てる（残すと、yaw の粗照合が勝手に走り、GNSS の試し直しも止まる。PR #148 のレビュー L1）。
  ビューアで置いた位置は捨てない。
- **X13 で切る（今夜）**: `docker/config/robot.yaml` は変えていない（既定で有効・Float 以上）。X13 のロボット PC の `~/lightnav/config/robot.local.yaml`
  （`robot.yaml` のあとに読まれ、値が勝つ。`deploy.sh` は触らない。`docker/README.md` の「Site tuning」）に次を書き、`docker compose restart localization` で読み直す
  （ビューアの書き込みの許可リストに `localization_node` は無いので、手で書く）。切ると GNSS では決めず、ビューアで置くのを待つ（`gnss_auto_init_state: disabled`）。
  ```yaml
  localization_node:
    ros__parameters:
      gnss_auto_init_enabled: false
  ```
  その場でパラメータを変えて試すなら、同じファイルに `gnss_auto_init_fix_anchor_margin_m` / `gnss_auto_init_float_anchor_radius_m` / `gnss_auto_init_min_status: 2`（Fix だけ）も書ける。
  元に戻すときは、その行を消して `docker compose restart localization`。恒久にするなら `docker/config/robot.yaml`（と `localization_outdoor_nognss.yaml`）を PR で変える。

## 置いた初期位置のまわりの探索（Issue #141）

rosbag の再生などで実際とまったく違う所にいるとき、ビューアで「だいたいこのへん」と置いた位置から、まわりを探して本当の
位置と向きを見つける。`initial_pose_search_enabled: true`（既定）のとき、`~/set_initial_pose` は次のように動く。

1. 置いた姿勢を**預かり**、最新の deskew 済みスキャンが来るのを待つ（初期化はこの間止める。状態は `INITIALIZING`、odom は出ない）。
2. 置いた位置から半径 `initial_pose_search_radius_m`（既定 10 m）、向きは**全周**を、別スレッドで探す。
   - 粗い格子: 位置 `initial_pose_search_position_step_m`（0.5 m）× 向き `initial_pose_search_yaw_step_deg`（5°）の全部を採点する。
     採点は、スキャンの「地面より 0.3 m 以上高い点」（構造物。地面は数えない。最大 500 点）を姿勢で地図の座標に移し、地図の点の
     0.3 m 以内（高さは 0.6 m 以内）にある割合（**fit**）。地図は 0.3 m の 3D の格子にして、点の周りを塗っておくので、1 点の判定は配列を
     1 回読むだけ（GICP より桁違いに軽い）。base の高さは、#140 の評価と同じ「地図の地面 − スキャンの地面」を 2 m の升ごとに決める
     （地図は置いた位置から半径 + 10 m だけ切り出して使う）。格子の高さの範囲は、地図の z の 1〜99 パーセンタイル（外れ値の点で段がずれない）。
   - **置いた姿勢そのもの**（yaw を置いたときだけ）を必ず、#140 の評価と同じ局所の GICP で詰める。詰めの反復は
     `initial_pose_search_max_iterations`（100）まで（走行中の照合の 30 回では、散らかった実環境で収束の判定に届かない）。
   - 粗い格子の上位から、**位置が離れた場所を 1 か所に 1 つ**（`distinct_translation_m` = 2 m 以上）、`initial_pose_search_refinement_count`（6）か所を同じ GICP で詰める
     （道に沿って広がった 1 つの山で 6 つとも埋まらない。場所が足りないときだけ、同じ場所の別の向きで埋める。採点が同じなら置いた位置に近いほう）。
3. 詰めた姿勢が**当たり**なのは、収束し、`inlier_ratio` が `initial_pose_search_inlier_ratio_min` 以上（0 = `map_inlier_ratio_min`、
   つまり TRACKING と同じ基準）で、置いた位置から半径以内にあるとき。GICP の `inlier_ratio` は対応距離が 1 m なので、散らかった地図では
   ほぼどこでも 1 に近く順位が付かない。**場所どうしの比べは fit（詰めた姿勢で粗い採点と同じ割合を測ったもの）で行う**。
   - **置いた姿勢が当たり**（詰めた姿勢が当たりで、かつ置いた姿勢と同じ山、つまり位置が `distinct_translation_m`（2 m）未満・向きが `distinct_yaw_rad`（20°）未満の範囲に留まったとき）:
     **置いた姿勢のまま**始める（詰めた姿勢は評価に使うだけ。実環境の道で、正しく置いた姿勢を GICP が 1.8 m 滑らせた例があるので、詰めた姿勢には動かさない）。
     ほかの場所（置いた姿勢と同じ山を除く）の当たりの fit が、置いた姿勢の fit を `initial_pose_search_move_margin`（0.10）より多く上回るときだけ、
     その場所へ動く。**正しく置いた姿勢は動かさない**（ユーザー決定。#141 のコメント）。
   - **置いた姿勢が当たりでない**（収束しない・基準に届かない、または GICP が置いた姿勢の山から 2 m・20° 以上滑った）: ほかの場所の当たり
     （滑った先の詰めた姿勢も、ほかの場所に数える）のうち fit が最大のものへ動く（余裕は付けない）。大きくずらして置いた姿勢を GICP が真値へ滑らせても、
     「置いた姿勢が当たり」とは見なさず、真値へ動く（PR #145 のレビュー H1。node の試験が 5 回中 3 回、置いたまま始めて落ちた）。
     逆に、向きが 180° 逆で GICP が置いた姿勢の山に留まる置き方は、置いた姿勢が当たりのままなので、余裕（0.10）を超えて真値が上回らない限り動かない（ユーザー決定）。
   - **yaw を置かなかった**: 置いた姿勢が無いので、ほかの場所の当たりのうち fit が最大のものへ動く（置いた位置からの近さは同点のときだけ効く）。
4. 当たりが無い・スキャンが来ない・地図の外、のときは**置いた姿勢のまま**始める（yaw 未指定のときは従来の yaw の探索）。
   - `initial_pose_search_time_limit_s`（8 s）は `~/set_initial_pose` を受けてから探索が終わるまでの上限で、スキャン待ちを含む。
     **超えたら、それまでに当たりがあっても、置いた姿勢のまま始める**（仕様どおり。粗い格子の途中・詰めの途中・最後の詰めが終わった後でも同じ）。
     走っている GICP と的の作成は途中で止められないので、実際に終わるのは上限より最大で 1 回の GICP の分だけ遅れうる。
5. 動かす姿勢は**スキャンの時刻**のものなので、その時刻から今までの車輪 odom の進みを掛けて今の姿勢にする（探索の間に
   bag が進んでいても、走っていても合う）。置いたまま始めるときも同じ（yaw があるとき）。

- **node は止まらない**: 探索は worker スレッドで、その間もスキャン・車輪・TF・status を処理する。重いのは粗い格子（地図を 1 回なめて
  壁の点を切り出す）と的の作成。評価（`~/evaluate_initial_pose`）と探索は同時に走らせず、探索中の評価は `busy`。
- **どこへ動かしたか**: INFO のログ（`initial pose search: moved the placed pose to another place that fits better, 4.2 m and 87 deg from the placed pose, to (x, y), yaw ...: fit ... (placed pose ..., best other place ...; margin ...)`、
  置いた姿勢が当たりで動かさなかったときは `kept the placed pose (no other place beats it)`）。置いたまま始めたとき（当たり無し・時間の上限・地図の外）は WARN のログ
  （`kept the placed pose (...)`）で、**同じ文は `status.last_error` に 30 秒出る**。成功（動かした・置いた姿勢が当たりで動かさなかった）はエラーではないので
  `last_error` に入れない（`tools/bag_replay` の `last_errors` にも入らない）。契約の `LocalizationStatus` は変えない。
  `/diagnostics` の `localization_node: state` に `initial_pose_search_enabled` / `_pending` / `_result`（`found`・`kept_placed`・`not_reached`・`time_limit`・
  `cannot_search`）/ `_inlier_ratio` / `_placed_pose_hit` / `_placed_fit_score` / `_best_other_fit_score` / `_fit_margin` / `_seconds` / `_coarse_poses` / `_refined_poses` と、
  動かしたときは `_moved_m` / `_turned_deg`（yaw を置いたとき）/ `_x` / `_y` / `_yaw_rad` が残る。
- **`~/evaluate_initial_pose` には同じ探索を頼めない**: `EvaluatePose.srv` に引数を足すと型が変わり、description の bridge が持つ型と合わなくなる
  ので、契約は変えていない。ビューアが探索の結果を見せるのは、`~/set_initial_pose` の後の status・diagnostics で行う。
- **試す**（X13 では `~/lightnav` で。service 名は `/localization_node/set_initial_pose`、状態は `/lightnav/localization/status`）:

  ```bash
  # 既定（半径 10 m・全周）。地図の中のだいたいの位置を置く。向き（yaw）は何でもよい（z は 0 でよい。探索が高さを決める）
  docker compose exec localization bash -lc "ros2 service call /localization_node/set_initial_pose lightnav_msgs/srv/SetInitialPose \
    \"{pose: {header: {frame_id: map}, pose: {pose: {position: {x: 10.0, y: 5.0, z: 0.0}, orientation: {w: 1.0}}}}}\""
  # 位置だけ置く（yaw 未指定は orientation が単位元で covariance[35] = -1。36 個を全部書く）
  docker compose exec localization bash -lc "ros2 service call /localization_node/set_initial_pose lightnav_msgs/srv/SetInitialPose \
    \"{pose: {header: {frame_id: map}, pose: {pose: {position: {x: 10.0, y: 5.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,-1]}}}\""
  # 結果（last_error に 30 秒出る。ログは docker compose logs localization）
  docker compose exec localization bash -lc "ros2 topic echo --once --field last_error /lightnav/localization/status"
  ```

  既定値は `config/localization.yaml` とコードにあり、`docker/config/robot.yaml` は変えていない（変えるときは `localization_node.ros__parameters` に PR で書く。
  現地の `config/robot.yaml` は変えない。パラメータは configure で読むので、実行中の `ros2 param set` は効かない）。
  数字の目安: 粗い格子は 1257 位置 × 72 向き ≈ 9 万姿勢。Mac（M 系）で、実環境の 16 万点の地図と 4 万点のスキャンで、GICP 7 個（置いた姿勢 + 6 か所）を含めて
  合計 0.3〜0.5 s（実機 PC の X13 は CPU が弱いので数倍かかる見込み。**X13 での実測はまだ**。`/diagnostics` の `initial_pose_search_seconds` で測ること）。
  **探索の間は `INITIALIZING` で odom が出ない**（その間ロボットは止まっている扱い。走行中・LOST 中に置き直しても同じで、以前の「yaw つきなら即 `ODOM_ONLY`」とは違う）。
- **`move_margin` の根拠**（実環境の bag の 120 秒分から作った 16 万点の地図、Mac。差 = ほかの場所の最良の fit − 置いた姿勢の fit）:
  真値に正しく置いた 4 か所は、置いた姿勢の fit が 0.994〜1.000 で、差は −0.008・+0.004・0.000・0.000（最大 +0.004）。真値から 4〜5 m ずらして置いて、
  なお当たりになった 4 か所も、差は −0.002・0.000・+0.002・+0.008（最大 +0.008）。つまり実データの fit は 1 付近で飽和し、差は 500 点の割合の揺れ（0.01 以下）の範囲に収まる。
  0.01 を超える値ならこの 8 件の結果は変わらず、0.10 は揺れの 10 倍以上の余裕（正しく置いた姿勢は、揺れでは動かない）。
  その代わり、当たりになる置き方での 4〜5 m の位置ずれは、この指標では見分けがつかないので直らず、置いたまま始まる（置く位置はなるべく近くに）。
  今の判定（詰めた姿勢が 2 m・20° 以上滑ったら、置いた姿勢の当たりには数えない。PR #145 のレビュー H1 の直し）で同じ 15 か所（正しく置いた 4・4〜5 m ずらして当たりだった 4・当たりでなかった 7）を測り直した（同じ bag・地図）:
  正しく置いた 4 か所は 4 か所とも置いたまま（変わらず）。4〜5 m ずらして当たりだった 4 か所のうち、p215y（置いた姿勢の fit 0.996 が、GICP で 2 m 以上滑った）は
  真値の近く（誤差 0.2 m）へ動くようになり、残る 3 か所（GICP が 2 m 未満で留まる）は置いたまま。置いた姿勢が当たりでなかった 7 か所は変わらない。
- **限界**: 置いた姿勢が当たりでないとき（向きを大きく外した置き方など）は、ほかの場所の当たりのうち fit 最大へ動くが、fit は実環境で 1 付近に飽和して
  場所の見分けが弱い（`global_initialization` の `margin_min` のような曖昧さの判定は入れていない）。実環境の bag（散らかった屋外の道）で、置いた姿勢が当たりにならなかった 7 か所
  （真値から 5〜10 m・70〜130° ずらした 5 か所と、向きは合わせて 4〜5 m ずらした 2 か所）のうち、始めた位置が真値から 0.5 m 以内だったのは 3 か所、1.7 m が 1 か所、
  4.2 m・7.2 m・11 m が 1 か所ずつ（どれも道に沿った方向。向きは 4° 以内）。置いた位置はなるべく近くに、向きも置くこと。

## 初期位置の候補の評価（Issue #140）

`~/evaluate_initial_pose`（`/localization_node/evaluate_initial_pose`、`lightnav_msgs/EvaluatePose`）は、ビューアが
`set_initial_pose` を送る前に、置こうとしている位置・向きで照合が当たるかを返す。

- **読むだけ**: 状態・推定・odom・TF・地図を変えない。未初期化でも、`TRACKING` 中でも、LOST 中でも呼べる。
- **入力**: `x`・`y`（`map` 座標、m）・`yaw`（rad）。高さは要求に無いので、地図の (x, y) の周り 8 m の点の高さの
  低い方から 10 % の値（地面）から、最新のスキャンの base の周り 8 m の点の同じ値（base 座標で見た地面）を引いて決める
  （base が地面の上のどの高さにあっても合う。スキャンに近くの点が無ければ base は地面の上とみなす）。
- **照合**: 最新の deskew 済みスキャン（base 座標）を `voxel_size_m` で間引き、地図を (x, y) の周り 100 m で切り出した
  的に、走行中の地図照合と同じ `map_match_method` と `map_*` のパラメータで、その姿勢から局所の GICP / VGICP を 1 回かける。
  ゲート（`map_gate_*`）はかけない。
- **応答**:
  - `success: false` は「評価できなかった」（`message` に理由）。悪い姿勢という意味ではない。理由は `localization node is not active`・
    mapping モード・`busy`（直前の評価がまだ終わっていない）・非有限の入力・地図が無い・スキャンがまだ無い / 1 秒より古い・
    (x, y) の近くに地図の点が無い・評価中に地図が変わった（`reload_map` / `use_map`）・評価中に deactivate された、など。
  - `inlier_ratio`: `LocalizationStatus.last_inlier_ratio` と同じ定義（対応が取れたスキャン点の割合）。
  - `refined_dx`・`refined_dy`・`refined_dyaw`: 局所で合わせた結果 − 要求（`map` 座標。yaw は [-π, π]）。
    収束しなかったときは 0。
  - `would_track`: 収束し、`inlier_ratio` が `map_inlier_ratio_min` 以上（`TRACKING` の照合の基準）。
- **重さ**: 照合は別スレッドで走り、応答は終わってから返す（遅延応答）。その間もノードはスキャン・車輪・TF を処理し続ける。
  1 つ走っている間の次の要求は `busy` で断る。地図の切り出し（地図全体を 1 回なめる）だけはノードのスレッドで行う。
  的は切り出した中心から `map_submap_rebuild_distance_m` 以内の候補では使い回す（走行中の地図照合と同じ規則）。
- **呼び方**（例）:

  ```bash
  ros2 service call /localization_node/evaluate_initial_pose lightnav_msgs/srv/EvaluatePose "{x: 5.0, y: 0.0, yaw: 0.7}"
  ```

## LOST からの復帰（Issue #138）

`lost_recovery_enabled: true`（既定）では LOST をラッチしない。LOST の間も scan の処理と地図照合は続き、
照合は odom で進めた最後の推定の近くで行う。照合が TRACKING の基準を満たすと `TRACKING`、
GNSS の fix が受理されて GPS_ONLY の条件を満たすと `GPS_ONLY` に戻り、odom の出力を再開する。

LOST の間は、照合のゲートを位置の不確かさで広げない（`map_gate_translation_m` / `map_gate_rotation_rad` の 1 倍、
TRACKING と同じ）。ODOM_ONLY の間は `max(1, 3 × グラフの σ)` 倍に広げるが、LOST ではグラフの σ が増え続けるため、
同じ規則だと受理 1 回で、ゲートと同じだけ離れた場所の TRACKING に戻ってしまう。LOST に入った後は、
`TRACKING`・`GPS_ONLY`・`ODOM_ONLY` のどれかに戻るまでこの扱いを続ける（途中の `INPUT_STALE` でも広げない）。
odom のずれがゲートを超えていると照合では戻らず、従来どおり `~/set_initial_pose` で戻す。
戻ったときは INFO のログ（`left LOST for ...`）を出し、`/diagnostics` の state に `lost_recoveries_total` を数える。
LOST に入ったときは WARN のログを出す。`false` にすると従来どおり、`~/set_initial_pose`（`Localizer::initialize`）まで LOST のまま。

入力途絶はタイマで `Localizer::poll_state` を呼んで判定する。`/wheel/odom` が
`wheel_timeout_s` 途絶すると odom の出版を止め、status を `INPUT_STALE` にする。

## LiDAR（スキャン）だけが切れたとき（Issue #146）

車輪と LiDAR で、途切れたときの扱いを分けている。

| 途切れた入力 | 状態 | odom の出力 | 戻ったとき |
|---|---|---|---|
| 車輪（`wheel_timeout_s` 超え） | `INPUT_STALE` | 止める（今までどおり） | 地図照合の受け入れ幅を広げない |
| スキャンだけ（`scan_timeout_s` 超え、車輪は来ている） | `ODOM_ONLY`（直前に受理した GNSS 因子が `gps_timeout_s` 以内なら `GPS_ONLY`） | 続ける。車輪と IMU の推測で位置を出す | 地図照合の受け入れ幅を広げない |

- スキャンが無い間は地図を照合できないので、直近 5 s 以内に照合が通っていても `TRACKING` にはしない。
- `GPS_ONLY` になるのは、途切れる直前に受理した GNSS 因子が `gps_timeout_s` 以内のときだけ。GNSS の因子は 1.2 s 以内の
  keyframe に付けるので、スキャンが無い間は新しい因子が増えず、`GPS_ONLY` はすぐ終わって `ODOM_ONLY` になる。
- 戻った最初のスキャンの LiDAR オドメトリは、元の幅（`lidar_odom_gate_translation_m` = 0.3 m）で見る。幅は
  0.3 m + 0.2 × 前のスキャンからの走行距離で広がるが、距離の起点を途切れる前に置いたままにすると、途切れていた間に
  進んだ分だけ幅が広がり、ずれた odom から大きな補正を受け入れてしまうため、起点を戻った時点の odom に置き直す。
- 制限は通常の `ODOM_ONLY` と同じ（`odom_only_max_distance_m`・`odom_only_max_s`・`lost_position_std_m` を超えると `LOST`）。
  スキャンが無いと keyframe が増えないので、グラフの σ は戻るまで増えない。距離・時間の上限と、`drift_rate` で距離に比例して
  増やす σ（`lost_position_std_m` との比較）が効く。
- `mode: mapping` はこの扱いにしない。スキャンが切れたら今までどおり `INPUT_STALE`。
- LiDAR が切れている間の走行は、このノードでは止めない。点群（`/velodyne_points`）が `points_timeout_s` を超えて来ないと
  obstacle_monitor が `is_input_stale=true` を出し、controller と safety_gate が止める
  （`lightnav_obstacle_monitor` / `lightnav_safety_gate` の README）。odom は出続けるので、pose の鮮度では止まらない。

### 戻った直後の地図照合

`ODOM_ONLY` の間、照合の受け入れ幅（`map_gate_translation_m` / `map_gate_rotation_rad`）は `max(1, 3 × グラフの σ)` 倍に広がる。
入力が途切れたあとは、この広がりを止めて元の幅（1 倍）で照合する。odom で進めた位置が良いときに、戻った直後の照合が
元の幅を超える補正を入れて位置を変えないようにするため（LOST からの復帰と同じ守り）。

- **「戻った直後」とみなす条件**（どれか）: 車輪が `wheel_timeout_s` を超えて空いた／スキャンが `scan_timeout_s` を超えて空いた
  （状態が `INPUT_STALE` になった、またはスキャンの時間切れを見た）。
- **通常に戻す条件**（どれか）:
  - 地図照合が 1 回受理されたとき。
  - 守りの中で、地図照合が続けて `map_gate_widen_after_rejections` 回（既定 10。地図照合はキーフレーム（1 m か 1 s ごと）でしか走らないので、約 1 Hz で約 10 s）棄却されたとき。
    棄却の理由（収束しない・inlier 率・並進ゲート・回転ゲート）は区別せず数える。受理されれば解けるので「続けて」は
    受理が無いまま、という意味。入力が再び途切れたら数え直す。odom が元の幅を超えてずれていると、照合は並進ゲートで
    棄却され続け、受理で解ける道が無い。この回数で解けば、広げた幅（`max(1, 3σ)` 倍）で照合できる。
  - `~/set_initial_pose`（`Localizer::initialize`）。
- **mapping モードでは守りを立てない**: mapping には地図照合が無く、守りを解く道が無いので、今までどおり（LiDAR オドメトリの幅も、途切れていた間の走行で広がる）。
- **今までの広げ方との区別**: 入力は途切れず、照合だけが長く失敗して `ODOM_ONLY` が続いた場合は、守りが立たず今までどおり広げる。
  区別の根拠は入力の時間切れだけで、照合の失敗や σ の大きさでは区別しない。
- 守りが解けたあとも受理されないまま `ODOM_ONLY` の上限（距離・時間）を超えると `LOST` になり、LOST からの復帰も元の幅で照合する。

## 室内（GNSS 無し）

GNSS を使わず、LiDAR と車輪だけで mapping と localization を行う（Issue #43 §12）。ノードのコードは屋外と同じで、
params ファイル `docker/config/localization_indoor.yaml` で切り替える
（compose では `.env` の `LIGHTNAV_LOCALIZATION_PARAMS`。compose の 1 行は 1c-3 の後に足す）。

- `gps_topic` を**誰も出していない topic 名**（`/lightnav/gnss_disabled`）にする。`allow_mapping_without_gps: true` だけでは
  GNSS の購読は止まらず、初期化の前に使える fix が 1 つでも届くとそこが GNSS の原点になる。室内の Float（σ 1.0 m）は
  `init_gps_max_std_m` を通る。topic 名を実在のものに間違えると、黙って GNSS に戻る。
- `map.yaml` が `has_gps_origin: false` であれば、localization は GNSS を `gps_topic` に関係なく無効にする。status の
  `last_error` に `map has no GPS origin: GPS disabled` が出るが、知らせのためのもの。
- 状態は mapping 中ずっと `ODOM_ONLY` と出る。事前地図も GNSS も無いためで、正常（mapping 中は LOST にならない）。

手順:

1. 床の目印（テープで十字を描き、車体の前方向も印す）に、車体の中心と向きを合わせて置く。
2. mapping を起動したら、**state が `INITIALIZING` を抜けるまで目印の上で静止する**（activate から `gps_timeout_s`
   3 s の間）。目印の位置が map の原点 (0, 0, 0)、そのときの**車体の前方が +x**、yaw 0 になる。抜けたら**まっすぐ前進して
   走り始める**。パッドでティーチ走行し、`save_map` を呼ぶ（`data/maps/map-YYYYMMDD-HHMM/` に保存される）。localization で
   使うには、`save_map` の代わりに `save_map_with_options` を `overwrite: true` で呼ぶか、localization で `use_map` を呼ぶ。
3. localization を起動し、目印に同じ向きで置いて、`set_initial_pose` で (0, 0, 0)・yaw 0 を与える。`covariance[35]` は 0 のまま
   にする（yaw を指定したことになる。負にすると yaw 未指定で、静止スキャンの照合で yaw を決める）。`TRACKING` になることを確かめる。

   ```bash
   ros2 service call /localization_node/set_initial_pose lightnav_msgs/srv/SetInitialPose \
     "{pose: {header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}"
   ```

4. 走らせてから目印に戻し、`/lightnav/localization/odom`（`localization_node` の出力）の (x, y, yaw) と (0, 0, 0) の差を記録する
   （評価値。合否は Issue #43 §7-3 の 0.5 m）。`/lightnav/pose` は `lightnav_pose_adapter` が `/lightnav/localization/odom` から
   作る 2D の `PoseStamped` で、`localization_node` 単体の起動では出ない（`robot.launch.py` では出る）。

## パラメータ

W-1 は既定で無効。スリップ判定の根拠は LiDAR の照合だけなので、誤照合とスリップを区別できない。有効化には独立したスリップの根拠と検証用の bag が必要。

既定値は `config/localization.yaml`。主なもの:

| パラメータ | 既定 | 意味 |
|---|---:|---|
| `mode` | `localization` | `localization` / `mapping`。それ以外は `on_configure` が失敗 |
| `map_file` / `map_yaml` | `""` | 地図 PCD / 原点 yaml（`map_file` は必須） |
| `map_frame` / `odom_frame` / `base_frame` | `map` / `odom` / `base_footprint` | |
| `gps_frame` | `gnss` | GPS アンテナの frame |
| `imu_topic` ほか `imu_*` | `""`（無効）ほか | 外付け IMU。一覧は「IMU（外付けのジャイロ）」の節 |
| `wheel_timeout_s` / `scan_timeout_s` / `gps_timeout_s` | 0.2 / 0.5 / 3.0 | 入力の鮮度 |
| `init_gps_max_std_m` / `init_scan_count` / `init_yaw_step_deg` | 3.0 / 3 / 15 | 初期位置合わせ |
| `init_gps_reported_std_max_m` | 0.0（判定しない） | 地図の原点と初期位置合わせに使う測位の、**受信機が申告する誤差**の上限。申告 ＝ 測位に付いている誤差の、東と北の大きい方の平方根（型が「不明」以外で、値が正で有限のとき）。超える間は原点・初期化を待ち（localization では、自動で決める対象の RTK の fix だけがこの判定を受ける）、`last_error` に `waiting for a GPS fix with reported std <= <上限> m (latest <値> m)`（ログは WARN、2 秒に 1 回まで）を出す。使える測位が来たら消える。申告の無い測位は弾かない。走行中の姿勢グラフに入る標準偏差は変えない（状態ごとの表の値） |
| `init_coarse_corr_m` / `init_fine_corr_m` / `init_inlier_ratio_min` | 2.0 / 0.5 / 0.6 | 初期 yaw 照合 |
| `publish_tf` / `status_rate_hz` | true / 2.0 | |
| `wheel_yaw_slip_threshold_rad` / `wheel_sigma_yaw_per_rad` / `wheel_sigma_yaw_per_m` | 0.0 / 0.1 / 0.01 | 既定では無効。閾値を正の値にすると、受理された LiDAR 照合と車輪のキーフレーム間の相対 yaw の差が閾値を超えた場合に限り、車輪 yaw の標準偏差をその差以上に広げる。それ以外は従来の式を使う |
| `wheel_robust_kernel` / `wheel_robust_k` | huber / 8.0 | スリップと判定した車輪因子の白色化残差に適用する Huber または cauchy。地図・GPS の `huber_k` とは独立。σ を不一致の大きさまで広げるため白色化残差はおよそ 1σ 以下になり、カーネルは追加の保険で、現状ほぼ効かない。8.0 は暫定値 |
| `absolute_sigma_tilt_rad` / `absolute_sigma_z_m` | 0.0 / 0.0 | 既定では無効（0）。正の値にすると、すべてのノードに「車体は水平に近い」（`absolute_sigma_tilt_rad`。mapping と localization の両方）「高さは最初のノードに近い」（`absolute_sigma_z_m`。**mapping のときだけ**。localization では正の値でも入れない: 地図との照合で高さが決まり、出発点と違う場所で初期化すると「最初のノードの高さ」がその場所の高さになって、高低差のあるコースで照合を引っぱるため）という弱い絶対の拘束を入れる。負や非有限の値は configure で拒む。LiDAR オドメトリの roll / pitch / z は相対の拘束だけだと積み上がり、GNSS なしの 650 m の走行で高さが ±8 m 流れた（2026-11-25）。小さすぎると坂が潰れる: 0.05 rad では 10° の坂が平らになる。実走で試した値は 0.3 rad / 2.0 m（高さの流れ ±0.3 m。2 m 程度の高低差は残る） |
| `loop_closure_enabled` | false | 真のとき、**`~/save_map` の呼び出しのときだけ**（停止時の保存では行わない）、mapping の保存の段階 2 と 3 の間に、同じ場所へ戻ったキーフレームの組を探してバッチ最適化に入れる。候補は「推定上で近い組」と「見え方が似ている組（推定が大きく外れていても見つかる）」。照合は大域初期化と同じ 2D 探索 + 3D 検証。37 分の走行で数分かかる（Mac で 3 分強）。停止の制限時間（45 秒）内には終わらないので、停止時の保存では行わない |
| `loop_closure_min_path_gap_m` / `loop_closure_query_spacing_m` | 50.0 / 10.0 | 経路に沿ってこれ以上離れた組だけを候補にする / 経路に沿ってこの間隔で照合する |
| `loop_closure_search_radius_m` / `loop_closure_search_radius_per_m` / `loop_closure_max_search_radius_m` | 5.0 / 0.05 / 20.0 | 推定上で近い組を探す半径。基本 + 経路長 × 係数、上限つき |
| `loop_closure_max_rounds` | 3 | 検出と最適化を繰り返す最大回数（1 回目の補正で次の候補が見つかる） |
| `map_save_keyframe_clouds` | false | 保存時に `keyframes.bin`（全キーフレームの点群。37 分で約 84 MB）も書く。`loop_closure_probe` でループ検出を後から試すためのもの。書き方と古いファイルの扱いは「`keyframes.bin` の書き方と古いファイル」を見る |
| `lidar_odom_slip_gate_yaw_rad` | 0.0 | 既定では拡張ゲートは無効。既存ゲートより大きい値を設定すると有効になる。直進中・停止中とスリップを区別する独立の根拠がないため。有効にすると直進中に最大この値まで yaw の誤照合を通す。車輪 yaw レートが閾値未満の場合に既存ゲートとこの値の大きい方を使い、収束・inlier・並進ゲートも必要 |
| `lidar_odom_slip_wheel_yaw_rate_rad_s` / `lidar_odom_slip_wheel_rate_window_s` | 0.05 / 0.05 | 拡張ゲートの車輪 yaw レート閾値（rad/s）と、その計測窓（秒、有限かつ正） |
| `visualization_enabled` | true | `map_cloud` と `path` を出す。false で両方とも作らない |
| `visualization_rate_hz` / `visualization_voxel_m` / `visualization_max_points` | 0.5 / 0.2 / 1000000 | プレビューの出力周期（ノードの時計）、点の間引き、点数の上限（超えた分は積まない） |
| `path_min_step_m` / `path_max_poses` | 0.1 / 20000 | 軌跡に足す最小の移動量、最大の個数（超えたら古い方から捨てる） |
| `window_s` / `huber_k` | 30.0 / 1.0 | 姿勢グラフ |
| `voxel_size_m` / `keyframe_distance_m` / `keyframe_time_s` | 0.5 / 1.0 / 1.0 | LiDAR オドメトリ |
| `map_match_method` | `gicp` | 事前地図照合の方式（`gicp` / `vgicp`） |
| `map_vgicp_voxel_m` | 0.5 | VGICP の細段ボクセル幅（m） |
| `map_vgicp_two_stage` | false | VGICP の粗密 2 段階照合を有効にする。粗段が未収束なら元の予測から細段を開始 |
| `map_vgicp_coarse_voxel_m` / `map_vgicp_coarse_correspondence_m` | 2.0 / 2.0 | 粗段のボクセル幅 / 対応点距離の上限（m） |
| `map_max_correspondence_distance_m` / `map_max_iterations` | 1.0 / 30 | GICP または VGICP 細段の対応点距離上限（m） / 各段の反復回数上限 |
| `map_inlier_ratio_min` / `map_gate_translation_m` / `map_gate_rotation_rad` | 0.5 / 1.0 / 0.2 | 事前地図照合 |
| `map_gate_widen_after_rejections` | 10 | 入力が戻った直後の守り（受け入れ幅を広げない）の中で、地図照合が続けてこの回数棄却されたら守りを解く（Issue #146）。1 以上 |
| `gps_std_m_by_status` | `[2.0, 1.0, 0.3]` | GST 無しの FIX / SBAS / GBAS |
| `gps_min_status` | -1 | この `NavSatStatus` 未満の fix は `Localizer` に渡さない（-1 = 全部受ける）。`docker/config/robot.yaml` は 0（Single も因子・mapping の原点に使う。Issue #93 の決定）。この値が `gnss_auto_init_min_status`（初期位置を自動で決める下限）より大きければ、そちらが実質の下限になる |
| `gps_min_interval_s` | 0.0 | 前回 `Localizer` に渡した fix の `header.stamp` からこの秒数未満の fix を捨てる（0 = 間引かない）。`robot.yaml` は 1.0（受信機の 5 Hz を 1 Hz に） |
| `gps_gate_mahalanobis` / `gps_trusted_std_m` / `gps_absolute_gate_m` | 3.0 / 0.3 / 2.0 | GPS ゲート |
| `correction_slew_mps` / `correction_slew_rps` / `large_correction_threshold_m` | 0.2 / 0.1 / 1.0 | 補正の平滑化 |
| `tracking_window_s` / `lost_position_std_m` | 5.0 / 2.0 | 状態判定 |
| `lost_recovery_enabled` | true | LOST をラッチせず、地図照合か GNSS で戻る（「LOST からの復帰」）。false で従来の、再初期化まで LOST のまま |
| `set_initial_pose_keeps_position` | true | yaw 未指定の `~/set_initial_pose` で、探索の yaw だけを使い位置は置いたまま（「初期位置合わせ」の 4）。false で探索の位置も使う |
| `initial_pose_search_enabled` | true | `~/set_initial_pose` で、置いた姿勢のまわりを探す。置いた姿勢が当たりなら、ほかの場所が余裕をつけて上回るときだけ動き、当たりでないときは最良の当たりへ動く（「置いた初期位置のまわりの探索」）。探索の間は odom が出ない。false で #138 の動き（置いた姿勢のまま） |
| `initial_pose_search_radius_m` / `initial_pose_search_position_step_m` / `initial_pose_search_yaw_step_deg` | 10.0 / 0.5 / 5.0 | 探索の半径（向きは全周）と、粗い格子の位置・向きの刻み |
| `initial_pose_search_refinement_count` / `initial_pose_search_max_iterations` | 6 / 100 | 粗い格子の上位から GICP で詰める候補の数と、その反復回数の上限（探索の重さはほぼ積に比例） |
| `initial_pose_search_inlier_ratio_min` | 0.0 | 当たりに要る `inlier_ratio`。0 = `map_inlier_ratio_min`（TRACKING と同じ） |
| `initial_pose_search_move_margin` | 0.10 | 置いた姿勢が当たり（詰めた姿勢が置いた姿勢の山に留まる）のとき、ほかの場所の当たりの fit（0〜1。スキャンの構造物の点が地図に載る割合）が、置いた姿勢の詰めの fit をこれより多く上回るときだけ、その場所へ動く |
| `gnss_auto_init_enabled` | true | GNSS の RTK（Fix・Float）の fix から初期位置を自動で決める（「GNSS からの自動の初期化」）。false でビューアで置くのを待つ。`initial_pose_search_enabled` とは別 |
| `gnss_auto_init_min_status` | 1 | 自動で決める `NavSatStatus` の下限。1 = Float 以上、2 = Fix のみ。0（単独測位）以下は configure で拒む |
| `gnss_auto_init_retry_interval_s` | 10.0 | 決まらなかったとき、次を試すまでに空ける秒数（正で有限）。そのあとの次の RTK の fix で試す |
| `gnss_auto_init_fix_anchor_margin_m` | 0.5 | RTK Fix のアンカー半径 = アンテナのレバーアームの水平の長さ + この余裕（正で有限）。半径の内側の当たりは「置いた姿勢と同じ」、外側は `initial_pose_search_move_margin` を超えて上回ったときだけ採る。仮の値 |
| `gnss_auto_init_float_anchor_radius_m` | 2.0 | RTK Float のアンカー半径（m、固定。正で有限）。仮の値 |
| `initial_pose_search_time_limit_s` | 8.0 | `~/set_initial_pose` から探索が終わるまでの上限（スキャン待ちを含む）。超えたら、それまでに当たりがあっても置いた姿勢で始める |
| `odom_only_max_distance_m` / `odom_only_max_s` / `drift_rate` | 50 / 60 / 0.02 | ODOM_ONLY の上限。**`mode: mapping` では無効**（この 2 つで LOST にしない。D5） |

VGICP は対象点のボクセルと隣接する 26 ボクセルを探索するため、対応距離を大きくしても探索範囲はボクセル幅で制限される。VGICP のインライア率は距離条件を満たすボクセル対応がある入力点の割合で、GICP の点同士の対応率とは異なる。`map_inlier_ratio_min` は方式ごとに調整する。

## 診断とエラーの保持

`/diagnostics` には GNSS に加え、state、map match、errors、performance を同じ配列で 1 Hz に出す。
state は動作状態と位置の不確かさ、map match は一致率と棄却理由別の累計、errors はエラーと出来事の累計、
performance は直近のスキャン処理時間とプロセスの CPU・メモリを示す。CPU は複数コアのため 100 % を超える。
メモリは Linux の RSS で、他の OS では `unavailable` と表示する。

| パラメータ | 既定 | 意味 |
|---|---:|---|
| `diagnostics_cpu_warn_percent` | 200 | CPU 使用率の警告閾値 |
| `diagnostics_memory_warn_mb` | 2048 | RSS の警告閾値 |
| `last_error_hold_s` | 10 | 出来事のエラーを保持する秒数 |

`last_error` の状態エラーは条件が解消すると消える。最適化失敗、地図再構築失敗、車輪時刻の逆行は出来事として扱い、
最後に起きてからノードの時計で `last_error_hold_s` が経過すると消える。累計は `error_events_total` に残る。
これは従来の、再初期化まで出来事を保持する意味からの変更である。GNSS 原点なしと保存後の記録停止の注記は警告扱いにしない。

## GNSS の入力と `/diagnostics`

`gps_topic`（`robot.yaml` は `/fix`。CLAS 用ファームの受信機が出す Float / Fix。Issue #88）の fix は、購読コールバックで次の順に扱う: 最後に受けた fix の
`gps_status`・`gps_std_m`（status の表の σ）を記録 → `gps_min_status` 未満なら捨てる → 初期化・mapping の原点 →
`gps_min_interval_s` で間引く → `Localizer::on_gps`（Mahalanobis ゲート）。`LocalizationStatus` の
`gps_status`・`gps_std_m` は、落とす前に記録した**最後に受けた fix** の値（Float から Single に落ちたことが見える）。

`/diagnostics` に 1 Hz で `localization_node: GNSS`（`diagnostic_msgs/DiagnosticArray`）を出す。
`is_gps_conflict` が真のとき WARN、それ以外は OK。

| key | 中身 |
|---|---|
| `gate_rejected_total` | Mahalanobis ゲートで棄却した累計 |
| `time_gap_rejected_total` | 最寄りキーフレームとの時刻差が `gps_keyframe_max_gap_s` を超えて捨てた累計 |
| `conflict_window_rejects` | 直近 `gps_conflict_window` 個のうち、ゲートなら棄却した数（trusted 分岐で受理した分も含む） |
| `accepted_total` | 因子として入れた累計 |
| `gps_status` / `gps_std_m` | 最後に受けた fix の status（-1 は 255）と表の σ |
| `is_gps_conflict` | `true` / `false` |

`gps_min_status` で落とした分と `gps_min_interval_s` で間引いた分は棄却数に入れない（外れ値ではない）。
累計は `Localizer` を作り直す（初期化し直す）と 0 に戻る。

## 既知の限界

- **GPS が無く、地図が進行方向を拘束しない区間では、TRACKING のまま進行方向が車輪の
  スケール誤差どおりにずれる**（Issue #2 の決定 7）。v1 はこれを既知の限界として受け入れ、
  README に明記する（縮退した照合を絶対観測に数えない扱いのため、`position_std_m` を見て
  下流が信頼度を判断する）。
- GPS の高度は拘束しない。坂・段差の roll/pitch は LiDAR オドメトリ由来で、IMU は使わない（足し方は「IMU を後から足すとき」）。
- 初期 yaw の粗照合は 15° 刻み・静止スキャン前提。走行しながらの初期化は対象外。
- mapping モードの K/K2（合成コースの `test_mapping`）の基準は、GPS σ 1.0 m で K（バッチ後の
  `trajectory.csv` の最大誤差）0.45 m、K2（GPS を 100 m 欠測）1.0 m（計測値は pixi で 0.366 m・0.848 m、Docker（apt）で 0.410 m・0.847 m）。
  σ 0.2 m／0.1 m の CLAS 相当では従来どおり 0.2 m 未満。
- mapping 中は LOST にしない（odom_only の 50 m／60 s と、位置の不確かさ `lost_position_std_m` の両方を
  無効にする。`drift_rate` の項が GNSS 欠測の距離で増えるため、後者を残すと約 30 s で LOST になる）。
  localization モードは従来どおり。
- ループ閉じ込みは `~/save_map` のときだけで、誤検出しうる（見え方が似た別の場所を結ぶ。動きが経路長の 0.2 倍を超える見え方の候補は試さない）。動的物体除去・地図更新は v1 の非スコープ。
- 電源を入れてしばらくは受信機の申告する誤差が大きく、`init_gps_reported_std_max_m` が正のときは、その間は地図の原点と初期位置合わせに使われない（Issue #93 の bag では約 3.5 分）。待っている間に走った区間は地図に入らない。
- 申告の無い測位（誤差の型が「不明」）は `init_gps_reported_std_max_m` で弾かれない。ドライバの設定が変わって申告が出なくなると、この判定は黙って働かなくなる。
- `map.yaml` が `batch_optimized: false` の地図（保存が段階 1 で打ち切られた仮の地図）は、localization が読むと警告のログと `last_error` の注記（`map is a preliminary save (not batch optimized)`）を出す。読み込みは拒まない。

## IMU（外付けのジャイロ。Issue #92）

外付けの IMU のジャイロで yaw の変化を補う。車輪の yaw は滑ると大きくずれる（2026-11-25 の記録で 15〜40°）ので、向きの変化は**車輪よりジャイロを優先**する。
`imu_topic` が空（既定）なら、購読も TF の lookup も診断の項目も作らず、IMU が無いときと同じに動く。

> **起動の手順（必須）**: IMU を使うときは、ロボットを**平らな床に置いてから、起動して 3 秒は機体に触れず、動かさない**。
> 手で持ったまま、傾けたまま起動しない。この静止でジャイロのバイアスと上下軸を決めるため、最初の静止が坂や手の上だと上下軸が傾き、yaw の倍率がずれる（10° で約 1.5 %）。

### 動き

- **入力**: `imu_topic`（ロボットでは `/imu/data_raw`、約 966 Hz の生データ）の `sensor_msgs/Imu`。QoS は best effort、keep last 2000（スキャンの処理の間に届いたぶんを落とさないため）。時刻は `header.stamp` だけで判断し、ノードの時計と比べない（走行記録の再生でも同じに動く）。
- **バイアスと上下軸**: 車輪オドメトリが止まっている区間（並進 0.01 m/s 未満・回転 0.02 rad/s 未満）の 0.5 秒あとから `imu_stationary_window_s` の間の、角速度の平均をバイアス、加速度の平均の向き（重力の反対）を上下軸とする。最初のバイアスが決まるまでジャイロは使わない（車輪の yaw のまま）。
  TF（`base_frame`→IMU）は**照合にだけ**使い、重力で決めた上下軸との角度の差を診断に出す（`imu_up_axis_warn_deg` を超えたら警告）。TF が無くても動く。
- **車輪のコールバックの順**: IMU の購読にたまったメッセージを `take()` で空になるまで取り込む → 車輪の姿勢を渡す → 前の車輪のサンプルから今までの yaw の変化を積分 → `Localizer::on_wheel_odom` に渡す。スキャンの処理は車輪のコールバックの中で走るので、先に取り込まないと増分が「無し」になる。
- **整合を確かめてから使う、使い始めたら切らない（Issue #101）**: 届いているが誤っているジャイロ（符号が逆、別の軸、倍率の誤り）を使い始めないため、最初だけ確かめる。`unverified`（`on_configure` の直後。使わない）→ 車輪と LiDAR に合えば `active`（車輪の yaw の増分をジャイロで置き換え、キーフレームの間に yaw の回転係数を足す）。
  **基本的に IMU を信頼する**（2026-11-29 のユーザー決定）。一度 `active` になったら切らない。`active` のあと、車輪と LiDAR がそろってジャイロと違う区間（多数決の負け）が出ても、`suspended`・`disabled_inconsistent` にはしない。負けは `consistency_outvoted_total` に数え、直前の区間が負けだったあいだ診断を WARN にするだけ（`is_last_interval_outvoted`。次の区間で負けなければ消える）。
  `suspended`（LiDAR だけで戻る）と `disabled_inconsistent`（何もしない）は、`Localizer` の `initial_state` に渡したときのためだけに残してあり、負けではこの 2 つに入らない。状態と負けの累計は、`~/reload_map`（`Localizer` を作り直す）・`~/set_initial_pose`・LOST の復帰（`Localizer::initialize`）をまたいで持ち越し、`on_cleanup`→`on_configure` で `unverified`・0 に戻す。累計の大きさは状態を変えない。
  `unverified`・`suspended`・`disabled_inconsistent` の間は車輪の yaw のまま（IMU が無いときと同じ動き）。
- **車輪の記録の途切れは整合に数えない（Issue #101）**: キーフレームの区間に重なる車輪のサンプルのうち、`interval_sec` が最も長いものが 0.2 秒（`kMaximumWheelSampleGapSec`。車輪は約 50 Hz、ドライバは 0.1 秒応答が無いとオドメトリを止める）を超える区間は、車輪の yaw が当てにならないので、整合の判定に使わない。`active` では多数決に数えない（負けにならない）。`unverified`・`suspended` では確かめの区間を始め直す（ジャイロで覆われていない区間と同じ）。回転係数は途切れでは省かない（ジャイロが正しい区間なので、覆いだけで決める）。
- **この決定の根拠（2026-11-28 の屋外走行の記録、数値だけ）**: 走行中に `consistency` が `active` → `disabled_inconsistent`（確かめ 3・負け 3）になり、IMU を使わなくなったあと、地図の曲がり角から先がずれた。記録を調べると、ジャイロ z と車輪の yaw は走行全体で相関 0.95、比 1.006、時刻ずれ 0.05 s で、軸・符号・感度は正しかった。食い違った 1 秒の区間では、点群の 2D の総当たりの回転量はジャイロと一致し、車輪と合わなかった（例: 車輪 −1°、ジャイロ +20°、点群 +20°。車輪の空転・滑り）。車輪のフィードバックが 1.08 s 途切れ、その間にジャイロは約 −90° の旋回を記録していた。間違っていたのは車輪で、ノードの LiDAR の yaw は車輪の予測から始まる照合なので、滑りの間は車輪に引きずられうる。
- **途絶・遅延**: IMU が止まると車輪の yaw のまま（回転係数は足さない）。スキャンは IMU を待たない。戻れば次の車輪のサンプルから使う。状態は `LocalizationStatus` に出さず、`/diagnostics` だけに出す。
- **mapping**: 回転係数は `~/save_map` と停止時のバッチ再最適化にも効く。

### パラメータ

すべて `on_configure` で読む。雑音の 3 つが有限で正、秒数としきい値が有限で正でないと失敗する（`imu_topic` が空でも検査する）。

| パラメータ | 既定 | 意味 |
|---|---:|---|
| `imu_topic` | `""` | 空 = 無効。ロボットでは `/imu/data_raw` |
| `imu_yaw_prediction_enabled` | `true` | 車輪の yaw の増分をジャイロで置き換える。`false` なら回転係数だけ |
| `imu_gyro_noise_density_rad_s_sqrt_hz` | 1.0e-3 | ジャイロの白色雑音（振動のぶん大きく取る） |
| `imu_gyro_bias_sigma_rad_s` | 5.0e-4 | バイアスの推定の残り |
| `imu_gyro_scale_sigma` | 0.01 | 感度の誤差（回転量に比例） |
| `imu_max_gap_s` | 0.05 | サンプルの間がこれより空いた区間は「ジャイロで覆われていない」とする |
| `imu_max_rate_rad_s` | 10.0 | これを超える角速度のサンプルは捨てる |
| `imu_stationary_window_s` | 2.0 | バイアスと上下軸を求める静止区間の長さ（3 秒未満） |
| `imu_bias_max_abs_rad_s` / `imu_bias_max_std_rad_s` | 0.05 / 0.1 | 静止区間を捨てる条件（角速度の平均の大きさ / 標準偏差） |
| `imu_up_axis_warn_deg` | 10.0 | TF と重力の上下軸の差がこれを超えたら警告 |
| `imu_timeout_s` | 0.5 | 車輪の `header.stamp` が IMU の `header.stamp` よりこの秒数を超えて進むと「途絶」 |

コードの既定は無効。ロボットの設定（`docker/config/robot.yaml` と `localization_indoor.yaml`）は `imu_topic: /imu/data_raw` で有効にしてある（2026-11-29、ユーザー決定）。外すときは両方の行を消す。

### `/diagnostics` の `localization_node: IMU`

`imu_topic` が空でないときだけ出る。IMU が無くても推定は続くので、ERROR にはしない。WARN になるのは、`state` が `ready` 以外、`consistency` が `inconsistent`・`suspended`・`disabled_inconsistent`、直前の区間が多数決の負けだったとき（`message` は `gyro outvoted by wheel and LiDAR (kept: the gyro is trusted)`。`consistency` は `active` のまま）、TF との上下軸の差が上限超えのとき。`message` は `state` の警告、`consistency` の警告、多数決の負け、TF の差の順に選ぶ。
3 要素の値は `x,y,z` で、無いものは `unavailable`。

| key | 中身 |
|---|---|
| `state` | `waiting_for_data`（まだ 1 つも届かない）/ `waiting_for_stationary`（バイアス未定）/ `ready` / `stale`（途絶） |
| `consistency` | `unverified` / `inconsistent`（`unverified` のまま「外れ」が 3 回以上）/ `active` / `suspended` / `disabled_inconsistent`（この 2 つは多数決の負けでは入らない。`initial_state` で始めたときだけ） |
| `consistency_confirmed_total` / `consistency_outvoted_total` / `consistency_rejected_total` | 「通る」「多数決で負け」「外れ」の回数（負けは `on_configure` からの累計。負けても `active` のまま） |
| `last_yaw_deltas_rad` / `verification_sums_rad` | 最後のキーフレーム区間の車輪・ジャイロ・LiDAR の yaw の変化 / 確かめの区間の和 |
| `sample_rate_hz` / `last_sample_age_s` | 直近 1 秒の頻度 / 車輪の最後の時刻 − IMU の最後の時刻 |
| `gyro_bias_rad_s` / `yaw_bias_rad_s` / `bias_age_s` / `bias_updates_total` / `bias_rejected_total` | バイアス（3 軸）、上下軸の成分、更新からの秒数、採用・捨てた静止区間 |
| `up_axis_in_imu` / `tf_up_axis_disagreement_deg` | 重力から決めた上向きの単位ベクトル（IMU の座標）。TF との差（TF が無ければ `unavailable`） |
| `yaw_rate_rad_s` | 最新の、バイアスを引いた yaw の角速度 |
| `yaw_increments_gyro_total` / `yaw_increments_wheel_total` | `active` の間に、増分をジャイロで渡した / 「無し」だった車輪サンプルの数 |
| `rotation_factors_added_total` / `rotation_factors_skipped_total` | 足した回転係数 / 覆いが 95 % に届かず省いた回数 |
| `slip_detected_total` / `slip_max_rad` | 車輪とジャイロの yaw の差が 0.05 rad を超えたキーフレームの数 / 差の最大 |
| `dropped_samples_total` | 捨てたサンプル（有限でない値、角速度の上限、時刻の逆行） |

`Localizer` 側の累計は、`Localizer` を作り直すと 0 に戻る（`consistency_outvoted_total` だけは戻さない）。

### 整合の検査で止まったときの見方

- **`unverified` のまま `inconsistent`（WARN）**: 旋回してもジャイロが車輪・LiDAR と合わない。`verification_sums_rad`（W, G, L）と `last_yaw_deltas_rad` を見る。G の符号が W・L と逆なら取り付けの上下軸か、別のトピックを渡している。G が約 0 なら別の軸。倍率が合わないなら感度の誤り。
- **`up_axis_in_imu` が (0, 0, ±1) から大きく外れている**: 起動時の静止が傾いていた。TF の差（`tf_up_axis_disagreement_deg`）が 10° を超えるなら、URDF の IMU の roll・pitch が実機と違う。`up_axis_in_imu` がそのまま URDF に入れる値の手がかりになる。
- **`active` のまま WARN `gyro outvoted by wheel and LiDAR (kept: the gyro is trusted)`**: 直前の区間で車輪と LiDAR がそろってジャイロと違った。ジャイロは切らない。2026-11-28 の記録では、間違っていたのは車輪の滑りだった。`consistency_outvoted_total` が増え続けるなら、`last_yaw_deltas_rad`（車輪・ジャイロ・LiDAR）を記録して、どれが外れているかを見る。車輪の記録が 0.2 秒を超えて途切れた区間は、この数に入らない。
- **`suspended` / `disabled_inconsistent`**: 負けではこの 2 つに入らない。`Localizer` の `initial_state` に渡したときだけ出る。`disabled_inconsistent` は何もせず、`suspended` は LiDAR に合えば `active` に戻る。
- **`stale`**: IMU が止まった。ケーブルとドライバを見る。この間は車輪の yaw のまま。

### 分かっている限界

- `on_configure` のあと最初の旋回では、車輪が合わせて 0.2 rad 回ったあとの最初のキーフレーム（旋回の始まりから 1.5 秒以内）までは車輪の yaw のまま。そこで回転係数が入り、出力は毎秒 0.1 rad で追いつく。確かめが通るまで、直進が続いても車輪の yaw の偏りはそのまま入る。
- **LiDAR の照合が無いまま確かめが通ったときは、倍率の誤ったジャイロも通りうる**（車輪の報告との比が 0.6〜1.2 倍のとき）。通ったあとも LiDAR の照合が受け入れられなければ見つからず、mapping では曲がった地図がそのまま保存される。単位の誤り、符号の反転、別の軸は通らない。
- ゆっくりした旋回（1 区間あたりの差が 0.05 rad に届かない）での倍率の誤りと、止まらない長い走行でのバイアスのずれは、LiDAR との差が 1 区間で 0.05 rad を超えるまで見つからない。
- 「多数決で負け」が累計 3 回になると、`on_configure` し直すまで車輪の yaw に戻る（今と同じ動き）。
- `active` の途中でジャイロの符号だけが変わった場合、内部のオドメトリが大きくずれて LiDAR の照合が受け入れられず、「負け」が数えられない（LiDAR の値が無いと負けにならないため）。最初から反転したものは使わない。
  実機でジャイロが急に壊れた・つなぎ替えで符号が変わった疑いがあるときは、`slip_detected_total` と `slip_max_rad`（車輪とジャイロの yaw の差）が跳ねていないかを見る。
- 上下軸は最初の静止で決めて、その起動の間使う。静止は車輪で判定するので、手で持って傾けたまま落ち着いた区間も採用されうる。

### 次の段階: 完全な preintegration（`CombinedImuFactor`）が大きな変更になる理由

加速度計まで使い、速度とバイアスを状態に入れる方式。精度は上がりうるが、姿勢グラフが「`x` の鎖」である前提が多くの場所に入っているため、`PoseGraph` と `Localizer` の両方を作り直すことになる。

- **鍵が増える**。`key_of`（`pose_graph.cpp` 45 行目）は `'x'` 固定で、速度（`v`）とバイアス（`b`）の鍵が要る。ノード 1 個あたり 3 つの鍵になり、`Marginals`（`batch_optimize` の 300 行目）の計算も重くなる。
- **`pending_stamps` への登録**。`IncrementalFixedLagSmoother` は鍵ごとの stamp で窓から外す。今は `add_first_node`（103〜104 行目）、`restart_window`（135 行目）、`add_node_with_wheel_factor`（188 行目）が `x` の stamp だけを登録している。
  `v` と `b` の stamp も同じ 3 か所で登録しないと、窓から外れない鍵が残るおそれがある（GTSAM の挙動は実装時に確かめる）。
- **`x` 以外の鍵を知らない処理が多い**。`pose` / `position_and_yaw_std`（326〜348 行目）は `x` だけを返す。`optimize` の `history_values` の更新（248〜254 行目）は `history_stamps` を回して `key_of` だけを更新するので、
  `v` と `b` の初期値が作成時のまま残り、バッチ再最適化が遠い初期値から始まる。`BatchPose`（`pose_graph.hpp` の 34〜39 行目）にも速度とバイアスが無い。
- **窓の作り直し**。`restart_window`（119〜160 行目）は、新しいノードの prior と、前のノードへの弱い `BetweenFactor` だけを作る。`v` と `b` の prior と、前の `v` / `b` とのつなぎも要る。
  最適化に失敗した localization の復旧（`localizer.cpp` の `refresh_after_optimize`、185〜196 行目）は `PoseGraph` を作り直して `add_first_node` を呼ぶので、そこでも `v` と `b` を現在の推定から取り直す。
- **`Localizer` が `x` だけを持つ**。`NodeRecord`（43〜47 行目）、`pose_cache`、`lidar_nodes` は姿勢だけ。窓から出るときの後始末（210〜214 行目）に、`v` と `b` の推定値の持ち回りを足す。
- **重力の初期化**。今は `add_first_node` が roll・pitch を 0 ± 0.1 rad の prior（109 行目）で水平とみなしている。`CombinedImuFactor` は重力を引いて加速度を積分するので、傾きの初期値がずれると速度が重力のぶん流れる。
  静止中の加速度から roll・pitch を初期化し、初期速度 0 と初期バイアスの prior を置く。初期化の経路は `set_initial_pose`、GPS、mapping の開始（`maybe_start_mapping`）の 3 つで、すべてに入れる。
- **平面拘束との衝突**。車輪の係数は dz・droll・dpitch = 0 を sigma 0.05 で縛る（`add_node_with_wheel_factor`）。加速度を使うと roll・pitch が観測できるので、坂での重みを見直す。
  `LidarOdometryOverridesPlanarConstraintOnSlope`（`test_pose_graph.cpp`）と同じ種類の調整になる。
- **キーフレーム間の全サンプルが要る**。キーフレームは 1 m か 1 秒ごと（`keyframe_distance_m` / `keyframe_time_s`）で、その間の IMU（100〜200 Hz）をすべて積分器に順に入れる。
  キーフレームの stamp は IMU のサンプルの間に来るので補間する。窓の作り直しや LOST で積分器をリセットする。IMU と他のセンサの時刻のずれも較正する。
- **外部パラメータが回転だけでは足りない**。積分する加速度は IMU の位置のものなので、`base → imu` の並進（レバーアーム）も TF から読む。
- **ノイズの較正**。加速度・ジャイロのノイズ密度とバイアスのランダムウォークを Allan 分散などで求める。値を誤ると、係数が強すぎて地図の照合を押しのけるか、弱すぎて効かない。
- **ビルドの環境**。`CombinedImuFactor` は GTSAM の navigation モジュールにある。pixi と Docker（apt）で GTSAM の版が同じか、リンクできるかを先に確かめる。
- **既存の基準の再計測**。`test_mapping` の K / K2 の基準（0.45 m / 1.0 m）は鍵の追加で変わりうる。値に合わせて基準を動かさず、計測し直して理由を残す。

ジャイロの yaw（上の実装）を実機で測った結果、これだけでは足りない（坂の roll・pitch、速度の推定が要る）と分かった場合にだけ、この節の方式を別の Issue として起こす。

## 試験

```bash
pixi run build
pixi run test    # domain 44, localhost。test_pose_graph の既知 2 件は #24 の判断待ち
pixi run lint
```

`test_localization_node` は合成環境（`test/synthetic_world.hpp`）の地図・organized な
NaN 入り点群・`/wheel/odom`・`/gps/fix`・静的 TF を流し、GPS + 未知 yaw からの
`TRACKING`、`set_initial_pose`、入力途絶（G）、出力の契約（N）、地図ファイル無しの
configure 失敗に加え、室内（GNSS 無し）の mapping（`gps_topic` を別名にして `/gps/fix` に fix を流しても原点が
GNSS にならない、始点が原点・yaw 0・前進が +x・`has_gps_origin: false`）と、原点の無い地図 + `set_initial_pose`
での `TRACKING` の維持を確認する。`test_localization_node_pose_evaluation` が `~/evaluate_initial_pose` の拒否（非 active・mapping・スキャン無し・
非有限・`busy`・評価中の deactivate）、当たりの値、`TRACKING` 中に呼んでも状態と odom が変わらず odom が出続けることを、
`test_pose_evaluation` が高さの決め方と局所の照合の値を確認する。`test_initial_pose_search` が置いた初期位置のまわりの探索
（真の位置から数 m・90° ずらして置くと真値に戻る、正しく置くと置いたまま、同じ形が 4 m おきに続く通路で正しく置いても動かない、置いた姿勢が当たりのときは余裕を超えるまで動かない、
yaw 無し、外れ値の点、候補の選び方（1 か所に 1 つ）、停止の条件を数える形での時間の上限・キャンセルが粗い格子の途中・詰めの途中・最後の詰めの後のどれでも置いた姿勢のまま、
地図の外・点が少ない・不正なパラメータ）を、
`test_localization_node_initial_pose_search` が node の動き（外して置くと動く・正しく置くと置いたまま、上限・地図の外では置いた姿勢のまま、探索中も応答する、
新しい姿勢で置き換わる、スキャンから今までの車輪 odom の進みを掛ける、評価は `busy`、パラメータの範囲、既定の探索で TRACKING → LOST → `~/set_initial_pose` → 探索 → TRACKING）を確認する。`test_localization_node_gnss_auto_init` が GNSS からの自動の初期化（RTK Fix・Float で決まる、下限を Fix にすると Float では決めない、単独測位では決めず探索も始めない、
無効、決まらなかったら置かず間隔を空ける（当たり無し・時間の上限のどちらも）、worker が止まっている間も status を出す・間隔のあとに試し直す、ビューアで置いた姿勢が先で GNSS の探索は取り消される、探索の途中の deactivate → activate のあとに試し直す、アンカー半径（Fix・Float・パラメータ）、パラメータの既定と範囲）を確認する。
`test_initial_pose_search` の `InitialPoseSearchAnchorTest` が、似た場所が並ぶ地図で「fix の近くを選び、僅差の遠い場所へ動かない」「margin を超えて上回れば動く」「アンカー半径が無いと、同じ fix で位置と向きの真値から始まらない（fit の最大だけでは、同じ場所で向きが反転した姿勢が選ばれた）」を単体で確認する。
`test_initial_alignment` / `test_point_cloud_extraction` が
純ロジックと非有限点の除去を単体で確認する。

bag の再生で mapping するツールは [`tools/bag_replay`](../../tools/bag_replay/README.md)（`replay` Docker ターゲット）。
