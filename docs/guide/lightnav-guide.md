---
layout: default
title: lightnav 運用ガイド
---

# lightnav 運用ガイド

X13 の `~/lightnav/`（`origin/develop` の 59a5a9d 時点）で lightnav を動かすための、全体の流れ・アルゴリズム・使い方・パラメータのガイドです。

- §1 全体の流れ: ノードとトピックのつながり
- §2 アルゴリズム: 各ノードが何をしているか
- §3 使い方: 地図作り・自己位置推定・走行・現地の調整・デプロイ
- §4 パラメータ: ノードごとの表（既定値・X13 の値・意味・走行中に変更できるか）

パラメータの既定値は、コード（`declare_parameter`）と `config/*.yaml` を照合して書いています。X13 の値は `docker/config/robot.yaml` と、現地の上書き（`config/robot.local.yaml`）の値です。

---

## 1. 全体の流れ

### 1.1 フレーム（TF の木）
`map → odom → base_footprint → base_link → velodyne / gnss / imu_link / hokuyo_link`

| TF | 出すもの |
|---|---|
| `map→odom` | `localization_node`（`publish_tf: true`） |
| `odom→base_footprint` | drivers の `diff_drive_node`（`publish_tf: true`）。同時に `/wheel/odom` を約 50 Hz で出す |
| `base_footprint→base_link→velodyne` など | tsukuchalle_description の robot_state_publisher（URDF） |

- 寸法: `base_footprint → base_link` の z は 0.0935、`base_link → velodyne` は z 0.5665・yaw +90° で、LiDAR は地面から 0.66 m の高さです。地面が見えない範囲は LiDAR の真下から約 1.12 m です。
- `obstacle_monitor` と controller は `base_footprint` を格子のフレームに使います。この 2 つの値が一致していることは `test_robot_config_frames.py` が確かめます。

### 1.2 ノード・トピック・周期

```
[drivers]  velodyne-driver/transform ─ /velodyne_points (≈10 Hz, 600 rpm, frame velodyne)
           drive(diff_drive_node) ─ /wheel/odom (≈50 Hz) + TF odom→base_footprint ; 入力 /cmd_vel_mux
           joy ─ /joy (autorepeat 20 Hz) ; teleop(limited_teleop) ─ /cmd_vel_teleop (A=deadman)
           mux(twist_mux) ─ /cmd_vel_teleop(prio 100, 0.5 s) + /cmd_vel(prio 10, 0.5 s) → /cmd_vel_mux
[GNSS]     受信機 /fix_all (単独), RTKLIB /rtk/fix_all ─→ gnss_merge(relay) ─ /gnss/merged
[IMU]      spresense ─ /imu/data_raw (≈966 Hz)
[lightnav localization サービス]
           localization_node ─ /lightnav/localization/odom (車輪 1 サンプルごと ≈50 Hz, map→base_footprint)
                             ─ /lightnav/localization/status (2 Hz + 変化時, transient_local)
                             ─ TF map→odom, aligned_scan, map_cloud, path, /diagnostics(1 Hz)
                             サービス ~/set_initial_pose ~/evaluate_initial_pose ~/reload_map ~/save_map
                                      ~/save_map_with_options ~/use_map
[lightnav nav サービス]（robot.launch.py。6 つの lifecycle ノードと lifecycle_supervisor）
           pose_adapter_node: /lightnav/localization/odom → /lightnav/pose (PoseStamped, map)
           planner_node: サービス /lightnav/planner/plan_path (PlanPath)
           lightnav_mission: action /lightnav/mission/follow_waypoints,
                     サービス /lightnav/mission/{pause,resume,resume_manual},
                     購読 /lightnav/pose /lightnav/follow_status /lightnav/localization/status,
                     出版 /lightnav/path (PathWithId, transient_local), tick 10 Hz
           obstacle_monitor: /velodyne_points (+任意の scan) → /lightnav/local_grid (膨張済み OccupancyGrid,
                     base_footprint, LiDAR フレームごと) + /lightnav/obstacle_status (毎フレーム + 10 Hz watchdog)
                     サービス ~/clear_memory
           controller_node (20 Hz): /lightnav/path /lightnav/pose /lightnav/obstacle_status /lightnav/local_grid
                     → /lightnav/cmd_vel_raw (VelocityCommand) + /lightnav/follow_status
                     + /lightnav/controller/arc_candidates, /lightnav/controller/local_plan (MarkerArray, 2 Hz)
                     client /obstacle_monitor/clear_memory
           safety_gate_node (20 Hz): /lightnav/cmd_vel_raw + /lightnav/obstacle_status → /cmd_vel (Twist)
[lightnav 別サービス]
           gamepad-waypoints: /joy + /lightnav/localization/odom + status → ./data/waypoints/gamepad_*.yaml,
                     /lightnav/gamepad_waypoints (Path), /diagnostics
           gamepad-mission-buttons: /joy → /lightnav/mission/pause (Y), resume_manual (X), /diagnostics
[ビューア側]
           description: foxglove (8765, 閲覧専用) / foxglove_write (ローカルのみの 8766, サービスとパラメータは許可リストのものだけ)
           tsukuchalle_pointcloud: viewer-velodyne (/velodyne_points→/viewer/velodyne_points)
                     viewer-aligned-scan (aligned_scan→/viewer/aligned_scan)
                     viewer-map (map_cloud→/viewer/map_cloud, 0.4 m ボクセル)
           tsukuchalle_viewer: nginx :8080 (/ws→8765, /ws-control→8766), service_manager :8790
                     (docker compose の起動と停止、robot.local.yaml の書き込み)
```

- `/cmd_vel` に書くのは safety_gate だけです。`LIGHTNAV_SAFETY_GATE=false` のときは `/cmd_vel` の publisher がありません。
- 書き込み用の bridge（foxglove_write）で使えるもの: mission の action と pause / resume / resume_manual、`set_initial_pose`・`evaluate_initial_pose`、各ノードのパラメータ、teleop の速度の倍率。

### 1.3 起動役 `lifecycle_supervisor`（`src/lightnav_bringup/README.md`）
- 順番は obstacle_monitor → pose_adapter → planner → mission → controller → safety_gate（最後）です。
- `get_state` で状態を読み、configure / activate のうち足りない遷移だけを送ります。1 ノードにつき最大 15 回、待ちは 1 s です。
- 成功するとログに `all N nodes are active` が出て、終了コード 0 で終わります。失敗すると ERROR が出て終了コード 1 です。
- 起動役は 1 回で終わり、その後は見張りません。後から deactivate した gate は `inactive` のままです。

---

## 2. アルゴリズム

### 2.1 localization_node（GTSAM の固定長窓の姿勢グラフ）
処理の順番: deskew → LiDAR オドメトリ → 事前地図との照合 → GNSS → 姿勢グラフ → 補正を滑らかにかける（slew）。

- **deskew**: 点ごとの `time` と、odom のバッファの姿勢を使って、スキャンを `base_link` のスキャン時刻に揃えます。
- **キーフレーム**: 1 m か 1 s ごと（`keyframe_distance_m` / `keyframe_time_s`）に作ります。
- **因子**:
  - 車輪の相対移動（2D を 3D に持ち上げる）。平面の σ は z 0.05/m、傾き 0.05 rad です。yaw の σ は回転量と距離に比例し、スリップと判定したら σ を広げ、Huber をかけます。
  - LiDAR オドメトリ: スキャンを直近 10 キーフレームのサブマップに GICP で合わせます。ゲートは並進 0.3 m + 0.2×移動量、yaw 0.1 rad です。
  - ジャイロの yaw（回転だけの因子。整合を確かめたあとで使う）。
  - 事前地図: `match_rate_hz` 2 Hz で GICP（`map_match_method`、`vgicp` も選べる）。inlier 率 0.5 以上、ゲートは並進 1 m・回転 0.2 rad（ロボットでは 2.0 rad）。縮退した照合は絶対観測に数えません。
  - GNSS: xy のみ、Mahalanobis ゲート 3.0。σ は status ごとの表で決めます。
  - 水平・高さの弱い絶対拘束（`absolute_sigma_*`）。
- **窓**: `window_s` 30 s の IncrementalFixedLagSmoother で、`huber_k` は 1.0 です。最適化に失敗したら、今の推定から窓を作り直します。
- **地図のサブマップ**: 50 m 進むごとに、別スレッドで照合の対象を作り直します。
- **出力**: 補正は 0.2 m/s・0.1 rad/s で少しずつかけます（slew）。未適用の補正が 1 m を超えると `is_large_correction` を立て、mission はそれを見て経路を計画し直します。
- **初期位置合わせ**（localization モード）:
  - 位置は `set_initial_pose`（ビューアで置いた姿勢が先）か、GNSS が RTK の Fix・Float を出しているときはその fix の位置から取ります。単独測位では決めず、初期位置を待ちます。
  - 向きは、指定があればそれを使います。無ければ静止スキャン 3 つを 15° 刻みで粗く照合し、精照合で inlier 0.6 以上なら採用します。
  - `set_initial_pose` で姿勢を置くと、まず置いた姿勢のまわり（半径 10 m・向き全周）を探索します（#141、`initial_pose_search_enabled`、既定で有効）。置いた姿勢を GICP で詰めて評価し、
    照合の基準（TRACKING と同じ）に届き、しかも詰めた姿勢が置いた姿勢の近く（2 m・20° 未満）に留まれば、**置いた姿勢のまま始めます**（正しく置いた姿勢は動かしません。地図への当てはまりが `initial_pose_search_move_margin` より多くよくなる別の場所があるときだけ動きます）。
    置いた姿勢が基準に届かないとき、または GICP が置いた姿勢から 2 m・20° 以上滑ったとき（数 m・90° ずらして置いたときなど）は、基準に届く別の場所のうち当てはまりが最良のところへ動きます。
    向きが 180° 逆でも、GICP が置いた姿勢の近くに留まって基準に届くときは「正しく置いた」と同じ扱いで、余裕を超えて別の場所が上回らない限り動きません（向きはなるべく合わせて置いてください）。位置だけ置いて向きを置かなかったときも、最良の場所へ動きます。
    探索で当たりが無いとき・時間の上限（8 s、スキャン待ちを含む）を超えたときは、**それまでに何が見つかっていても、置いた姿勢のまま**始めます。
    **探索の間は INITIALIZING で、odom は出ません**（Mac・合成の地図で 0.1〜0.5 s。X13 での実測はまだ。`/diagnostics` の `initial_pose_search_seconds` を見てください）。走行中や LOST 中に置き直したときも同じです。
  - 探索を切る（`initial_pose_search_enabled: false`）と、置いた位置を照合でずらしません（#138）。
- **状態機械**（`state_machine.hpp`）:
  1. 車輪が 0.2 s 来ないと INPUT_STALE（odom を止める）。
  2. 位置の σ が `lost_position_std_m` を超えると LOST。
  3. 地図照合が 5 s 以内にあり、スキャンも来ていれば TRACKING。
  4. GNSS 因子が 3 s 以内にあれば GPS_ONLY。
  5. それ以外は ODOM_ONLY。距離か時間が上限を超えると LOST。
  - odom を出すのは TRACKING・GPS_ONLY・ODOM_ONLY のときだけです。
  - **スキャンだけが 0.5 s 来ないとき（車輪は来ている）は INPUT_STALE にしません。** 車輪と IMU の推測で、ODOM_ONLY のまま odom を出し続けます（途切れる直前に受理した GNSS 因子が 3 s 以内なら GPS_ONLY ですが、スキャンが無い間は新しい因子が付かないので、すぐ ODOM_ONLY になります）。スキャンが無いので TRACKING にはなりません。上限（距離・時間・σ）は通常の ODOM_ONLY と同じです（mapping モードは従来どおり INPUT_STALE）。
  - LiDAR が切れている間の走行は localization では止めません。点群が `points_timeout_s` 来ないと obstacle_monitor が `is_input_stale` を出し、controller と safety_gate が止めます。
  - **入力が戻った直後の地図照合は、受け入れ幅を広げません。** 車輪かスキャンが途切れたあとは、ODOM_ONLY でも `max(1, 3σ)` 倍に広げず元の幅（並進 1 m・回転は設定値）で照合します。odom で進めた位置が良いときに、戻った直後の照合で位置が変わらないようにするためです。LiDAR オドメトリも、戻った最初のスキャンは元の幅（0.3 m）で見ます。守りは、照合が 1 回受理されるか、照合が続けて `map_gate_widen_after_rejections` 回（既定 10。地図照合はキーフレームごとなので約 1 Hz で、約 10 s）棄却されると解け、通常の幅に戻ります（受理も棄却の回数も満たさないうちは、時間が経っても広げません）。途切れている間に odom が元の幅を超えてずれていたときは、照合が棄却され続けるので、この回数で守りを解いて広げた幅で照合します。入力は途切れず照合だけが長く失敗した ODOM_ONLY は、今までどおり広げます。mapping モードでは守りを立てません（地図照合が無いため、今までどおり）。
  - `lost_recovery_enabled: true` なら LOST は固定されず、照合か GNSS で戻ります。LOST の間は照合のゲートを広げません。
  - mapping モードでは LOST にしません。
- **mapping モード**: 保存は 3 段階です（①仮の地図 → ②バッチ再最適化 → ③ループ閉じ込みと標準偏差つきの最終版）。
  - ループ閉じ込みは `~/save_map` を呼んだときだけ行い、数分かかります。
  - 候補は、推定上で近い組と、scan context に似た記述子で見え方が似ている組です。2D 探索のあと 3D で確かめます。

### 2.2 pose_adapter_node
- `T_map_odom · T_odom_body · T_body_base` を (x, y, yaw) に落として `/lightnav/pose` に出します。
- frame が `map` でない、値が有限でない、共分散 xx / yy が `max_position_variance_m2` を超える、のどれかなら捨てます。

### 2.3 planner_node
- 状態を持ちません。start と各 waypoint を**直線**で結び、`resolution_m` 0.2 m ごとに点を打って返します（waypoint の点そのものは必ず通ります）。
- 障害物は見ません。避けるのは controller の仕事です。

### 2.4 mission（`lightnav_mission`）
- 状態: IDLE → PLANNING → FOLLOWING ⇄ PAUSED。到着時の行動で ALIGNING / WAITING / MANUAL に入ります。
- 「止まる点」（PASS 以外の行動の点と、最後の点）までを 1 区間として planner に頼みます。controller は経路の終わりでしか減速しないためです。
- 到達の判定: 距離が半径未満（既定 1.0 m、区間の終わりは 0.5 m）か、controller の `closest_index` が waypoint の経路 index + `pass_index_margin`（5）を超えたら到達です。最後の点と区間の終わりは距離だけで判定します。
- 到着時の行動: PASS / STOP / WAIT（最大 600 s）/ PAUSE / MANUAL と、`align_heading` があります。最後の点の PASS は STOP に読み替えます。`profile` は未対応で、空でないと送ったときに拒否されます。
- 異常の扱い:
  - FollowStatus が `plan_timeout_s` 来ないと経路を 1 回出し直し、それでも来なければ abort します。
  - 姿勢が途絶えている間は到達の判定を保留します（abort しません）。
  - 指令しているのに 5 s で 0.1 m 未満しか動かないと WARN を出します（abort はしません）。

### 2.5 controller_node（20 Hz）
- **調停**（`arbitrate.cpp`）:
  - 姿勢が古いと POSE_STALE、ObstacleStatus が古いと OBSTACLE_STALE で、どちらも停止です。
  - 避け層が働いていて格子が新しければ、避け層の指令を使います（避け層が待っているときは理由つきで停止）。
  - それ以外は追従層の指令を使い、追従層も何も出さなければ NO_PATH です。
  - 優先度 0 の非常停止は safety_gate の仕事です。
- **追従層（pure pursuit）**:
  - 前方 `lookahead_m` 1.0 m の点を狙います。最寄り点は `search_window_m` 5 m の中を前向きにだけ探し、進行方向と 2.0 rad 以上違う点は飛ばします。
  - 速度 v = min(max(min(v_max, w_max/|κ|), v_min), k_end×残り距離) です。slow zone に何かあれば `v_slow` 以下にします。
  - 向きのずれが 1.2 rad を超えるとその場で回り（`w_rotate`）、0.96 rad 未満で戻ります。この回転は stop zone を見ません。
- **避け層（円弧の候補）**:
  - 経路の前方 2.5 m（`avoid_trigger_m`）が占有されると発動します。
  - 曲率 ±w_max/v_avoid の範囲に 15 本の円弧を引きます。ロボットでは 0.6/0.25 = 2.4 1/m（半径 0.42 m）です。
  - 円弧に沿って 0.1 m ごとに、占有セルに当たらないか、経路から `max_path_deviation_m` を超えて離れないかを確かめます。
  - 点数 = w_path×終点の経路からのずれ + w_heading×向きのずれ + w_smooth×曲率の変化。最小の円弧を `v_avoid` で走ります。
  - 経路の前方 3.0 m が空き、経路から 0.5 m 以内に戻り、それが 1 s 続いたら解除します。
  - 走れる円弧が無ければ BLOCKED、`stuck_timeout_s` 10 s で STUCK、さらに `stuck_rotate_after_s` 2 s でその場旋回です。旋回の向きは待ちのたびに交互にします。
- **局所計画層（A*、`local_plan_enabled: true`）**:
  - 局所の目標は、経路上で 2.5 m 先の点です。折り返し点は越えず、目標が占有されていれば 1.5 m 先まで空きを探します。
  - 格子上の 8 近傍 A* で、経路から `max_path_deviation_m` を超えるセルは禁止です。
  - 占有セルまでの距離が `local_plan_min_clearance_m` 0.25 未満のセルは通れません。0.5 m 未満のセルはコストを重くします（重み 5）。
  - 求めた経路は直線で間引き、0.6 m 先を pure pursuit で追います。
  - 速度は前方 1.0 m の最小距離で決めます。0.25 m 以下なら `v_avoid`、0.8 m 以上なら `v_max`、その間は直線で補間します。
  - 1 s ごと、または経路がふさがれたらすぐ計画し直します。
  - この層が指令を出している間、避け層は解除の判定だけをして指令は出しません。指令は「避けている間は避け層の出力として、そうでなければ追従層の出力として」調停に入ります。
- **向き合わせ層**: `is_turn_in_place` の経路が来たら、並進 0・角速度 ±min(w_rotate, w_max) で回ります。0.1 rad 以内になったら AT_PATH_END です。stop zone が占有されている間は止まります。時間切れはありません。
- **STUCK のとき**: `/obstacle_monitor/clear_memory` を呼びます（30 s に 1 回まで）。そのあと約 2 s は OBSTACLE_STALE で止まります。

### 2.6 obstacle_monitor
- **格子**: 8×8 m、0.1 m セル、原点 (−2, −4)（`base_footprint` で前に 6 m・後ろに 2 m・左右 4 m）、z の上限は 1.5 m です。
- **3D の占有判定**: 点が 2 つ以上あるセルで、セル内の高低差か、半径 0.5 m 以内の近傍セルの最小 z との段差が 0.15 m を超えたら占有です。10° の坂や 10 cm の縁石は占有になりません。2D スキャンを使うなら 4 m 以内の返りを占有にします。
- **膨張**: `inflation_radius_m` だけ膨らませたものが `local_grid` です。
- **stop / slow zone**:
  - 膨張**前**のセルで判定します。
  - 範囲は前方 0 ≤ x ≤ `*_x_m`、左右 |y| ≤ `*_y_half_m` です。
  - 2 セル以上が 2 フレーム続いたら「占有」、空いてから 1 s 保ったら「空き」に戻します。
- **記憶**:
  - 占有セルを `memory_frame` に保存し、今の車体の座標に戻して重ねます。
  - 地面が見えたセルは空きとして消します。見えないセルは `memory_unobserved_max_age_s` で消し、`memory_max_range_m` より遠いものも消します。
  - TF が 1 m か 0.785 rad 跳んだら全部消し、2 s は stale を報告します。
- **途絶**: 入力が途絶えるか TF が無いと `is_input_stale` を立て、`local_grid` を出しません。status は 10 Hz の watchdog で出し続けます。

### 2.7 safety_gate_node（20 Hz）
- **即 Twist 0**（`safety_gate_logic.cpp`）にする条件:
  - 自分が active でない。
  - ObstacleStatus が 0.5 s 来ない、stop zone が占有、`is_input_stale` のどれか。
  - cmd_vel_raw が 0.3 s 来ない、または `is_hard_stop`。
- それ以外のとき:
  - `v_max` / `w_max` で切ります。
  - 加速 0.5 m/s²・減速 1.0 m/s²、角加速 1.0 rad/s²・角減速 2.0 rad/s² で制限します。
  - 指令が 2 軸とも 0 なら制限を通さずすぐ 0 にします。符号が逆になるときは一度 0 を通ります。
- 受信時刻は steady clock で見ます。

### 2.8 その他
- **gnss_merge relay**: `/rtk/fix_all` の Float / Fix を優先して流します。3 s 来なければ `/fix_all`（単独測位）に切り替えます。compose では `blend_seconds: 0` で、つなぎをぼかさず単純に切り替えます。
- **gamepad_waypoints**: RB（5）で今の odom の姿勢を登録し、LB（4）で 1 つ取り消します。押すたびに fsync して書き直します。登録できるのは状態が TRACKING / ODOM_ONLY / GPS_ONLY のときだけです。
- **gamepad_mission_buttons**: Y（3）で pause、X（2）で resume_manual を呼びます。X は MANUAL のときだけ受け付けられ、受け付けるとロボットが自分で走り出します。

---

## 3. 使い方（X13、`~/lightnav/`）

### 3.0 前提
- 先に drivers（`--profile velodyne`）、description（foxglove）、pointcloud、viewer を起動しておきます。
- コンテナの中で確かめるときは `docker compose exec <svc> bash -lc '…'` を使います。daemon を使うコマンドには `--no-daemon` を付けます。

### 3.1 地図作り
```sh
LIGHTNAV_LOCALIZATION_MODE=mapping docker compose up -d localization   # gnss_merge も一緒に起動する
```
- 屋外: 原点が決まるまで待ちます（受信機の申告する誤差が 10 m 以下になるまで。電源を入れてから約 3.5 分かかることがあります）。
- 室内: `.env` に `LIGHTNAV_LOCALIZATION_PARAMS=/config/localization_indoor.yaml` を書きます。床の印の上で INITIALIZING を抜けるまで静止し、抜けたらまっすぐ前進して走り始めます。
- 走るのはパッドです（Start でモーター有効、A を押している間だけ動く）。waypoint も取るなら `docker compose up -d gamepad-waypoints` で RB / LB を使います。
- **機体を止めてから**保存します。ループ閉じ込みには数分かかり、その間は位置が出ません。
  ```sh
  docker compose exec localization bash -lc "ros2 service call /localization_node/save_map std_srvs/srv/Trigger"
  docker compose exec localization bash -lc "ros2 service call /localization_node/save_map_with_options lightnav_msgs/srv/SaveMap \"{name: course_A, overwrite: false}\""
  # 使う地図(./data/map)にもするとき:
  docker compose exec localization bash -lc "ros2 service call /localization_node/save_map_with_options lightnav_msgs/srv/SaveMap \"{name: '', overwrite: true}\""
  docker compose stop localization
  ```
- 保存せずに止めると、45 s の制限の中でループなしの地図が `./data/maps/map-…/` に保存されます。`./data/map` は変わりません。
- `save_map` を呼んで止めればループを閉じた地図、呼ばずに止めればループなしの地図、と覚えてください。
- 走行中に取った waypoint は、最適化前の座標です。保存後に直します:
  `ros2 run lightnav_mission refine_waypoints <gamepad_….yaml> /data/maps/<map>/trajectory.csv --output waypoints.yaml`
  終了コード 2 なら `flagged` の点を地図で確かめてください。
- 軌跡から作る場合: `ros2 run lightnav_mission trajectory_to_waypoints <trajectory.csv> --spacing-m 2.0`

### 3.2 自己位置推定
```sh
docker compose up -d localization            # 既定は mode localization。./data/map/map.pcd を読む
LIGHTNAV_LOCALIZATION_PARAMS=/config/localization_outdoor_nognss.yaml docker compose up -d localization  # GNSS 無しの屋外
```
- **初期位置（ビューア）**: 3D タブの「初期位置」から入れます（地図をクリックで位置、ドラッグで向き）。z は地図から自動で決まります。候補が決まると照合の当たり（良い / 注意 / 悪い）が出ます。書き込みのスイッチを ON にして送ると、探索（上限 8 s。X13 での所要時間は未測定）の間は INITIALIZING で odom が出ず、そのあと TRACKING になります。走行中や LOST 中に置き直したときも、探索の間は odom が出ません。探索の結果（動かした距離、置いた姿勢が基準に届いたか）は `/diagnostics` の `localization_node: state` の `initial_pose_search_*` とログにあります。探索で何も見つからず置いた姿勢のまま始めたときだけ、`last_error` に出ます。
- **初期位置（CLI）**: 屋外では z を必ず入れます。
  ```sh
  ros2 service call /localization_node/set_initial_pose lightnav_msgs/srv/SetInitialPose \
    "{pose: {header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}"
  ```
- **GNSS がある場合**: RTK の Fix か Float（`NavSatStatus` 2・1。`gnss_auto_init_min_status` で下限を変えられます。既定 1）の fix が出ると、その位置のまわり（半径 10 m・向き全周）を探索して自動で初期化します（#141。`gnss_auto_init_enabled`、既定で有効）。**単独測位では自動で決めません**。初期位置を待つので、ビューアで置いてください。
  - fix の位置は「置いた姿勢」として扱います。**アンカー半径**（Fix: アンテナのレバーアームの水平の長さ + 0.5 m、Float: 2.0 m。仮の値）の内側の当たりは「置いた姿勢と同じ」で、外側の当たりは、内側の fit を 0.10（`initial_pose_search_move_margin`）を超えて上回ったときだけ採ります。似た場所が並ぶ所で、数 m 離れた別の場所へ動いて始めないためです。
  - 決まったときは `status.last_error`（30 秒）・`/diagnostics` の `localization_node: state`（`gnss_auto_init_state: decided`、`gnss_auto_init_fix: Fix` か `Float`、`gnss_auto_init_moved_m`、`gnss_auto_init_within_anchor`、`gnss_auto_init_anchor_radius_m`、`initial_pose_source: gnss`）・ログに出ます。`gnss_auto_init_moved_m` が大きく、`gnss_auto_init_within_anchor: false` のときは、fix から離れた所で始めたので、真値と合っているか確かめてください。決まったことはエラーではありませんが、ビューアが表示できるよう `last_error` に出します。
  - 決まらなかったとき（当たり無し・上限 8 s・地図の外）は何も置かず、`gnss_auto_init_retry_interval_s`（既定 10 s）を空けて、次の RTK の fix で試します（`gnss_auto_init_state: retry_wait`）。探索は別スレッドで走るので、その間も node は止まりません。
  - ビューアで置いた姿勢が先です。置かれている間は GNSS は始めず、GNSS の探索の途中で置かれたら探索は取り消されます。
  - 以前の「GNSS の位置から静止スキャンで yaw 照合」は localization では使いません。
  - **X13 で切る方法**: `robot.yaml` は変えていません（既定で有効）。ロボット PC の `~/lightnav/config/robot.local.yaml`（`robot.yaml` のあとに読まれ、値が勝ちます。`deploy.sh` は触りません）に次を手で書き、`docker compose restart localization` で読み直します。切ると、ビューアで置くのを待ちます（`gnss_auto_init_state: disabled`）。戻すときはその行を消して、もう一度 `restart` します。
    ```yaml
    localization_node:
      ros__parameters:
        gnss_auto_init_enabled: false
    ```
  - 今夜は `/diagnostics` の `initial_pose_search_seconds`（X13 での探索の時間。GICP は最大 12 個）を記録してください。
- 保存した地図に切り替える: `use_map`（`{name: course_A}`）。走行中には呼ばないでください。
- 確かめる: `ros2 topic echo --once /lightnav/localization/status`

### 3.3 走らせる（毎回、人の承認が要る）
1. `docker compose up -d nav` → `docker compose logs nav | grep "all 6 nodes are active"` を確かめる。mission が `IDLE` であることも確かめる。
2. waypoint を送る:
   - ビューア: 書き込みのスイッチ → waypoint の一覧 → 確認画面。
   - CLI: `docker compose exec nav bash -lc 'ros2 run lightnav_mission send_waypoints /data/waypoints/waypoints.yaml [--start-index N]'`（Ctrl-C で goal を cancel）。
   - YAML の各点に書ける欄: `arrival_radius_m`、`arrival_action: pass|stop|wait|pause|manual`、`wait_s`、`align_heading`/`heading_rad`。`profile` は未対応です。
3. 一時停止と再開: ビューア、または `ros2 service call /lightnav/mission/pause std_srvs/srv/Trigger`（再開は `resume`）。パッドなら `docker compose up -d gamepad-mission-buttons` で Y = 一時停止、X = MANUAL から自動に戻す（A を離してから押す）。
4. **止める**:
   ```sh
   docker compose exec nav bash -lc 'ros2 lifecycle set /safety_gate_node deactivate'
   docker compose stop nav
   ```
   `stop` だけでは 0 は出ず、ドライバの 0.5 s のタイムアウトで止まります。
- ティーチ走行（`record_waypoints`）だけは `LIGHTNAV_SAFETY_GATE=false docker compose up -d nav` で起動します。この状態で `send_waypoints` は使わないでください。
- gate が動いている間はパッドで操縦しないでください。止める手段はパッドの Back と 24 V です。

### 3.4 現地での調整
- `~/lightnav/config/robot.local.yaml` に書きます。ビューアから書いても手で書いても構いません。
- 起動が受け付ける節は `obstacle_monitor`・`controller_node`・`lightnav_mission`・`localization_node` だけです（ビューアの許可リストに `localization_node` は無いので、その節は手で書きます）。
- 小数には小数点を付けます（`0.30`）。
- 書いたら `nav` / `localization` を再起動します。適用されたかは `docker compose logs nav | grep sha256` で確かめます。
- 走行中に変えるなら `ros2 param set` です（§4 の「走行中に変更」の列。safety の値は安全な向きにだけ動きます）。

### 3.5 デプロイ（Mac から）
```sh
LIGHTNAV_BUILD_HOST=<ssh 宛先> LIGHTNAV_ROBOT_HOST=<ssh 宛先> scripts/deploy.sh [git-ref]
```
- ビルド機に届かないときは、ロボット PC で直接ビルドします: `LIGHTNAV_BUILD_ON=robot LIGHTNAV_ROBOT_HOST=<ssh 宛先> scripts/deploy.sh [git-ref]`。ビルド中は走らせません。`nav` が動いていると deploy.sh が止まります。
- 動きだけ確かめるなら `--dry-run` を付けます（ssh と docker は使いません）。
- ロボット PC の `~/lightnav` には、`compose.yaml`・`config/`・`.env.example` と、このガイド（`docs/guide/`）が置かれます。`config/robot.yaml` が違うときは、上書きせずに差分を出して止まります。`config/robot.local.yaml` と `.env` には触りません。

---

## 4. パラメータ

### 4.1 表の読み方

- 「既定値」は、コードの `declare_parameter` と `src/*/config/*.yaml` の値です。
- 「X13 の値」は、X13 で実際に使っている値です。
  - `docker/config/robot.yaml`（develop）の値を基準にします。
  - 「（現地）」が付いた値は、X13 の `config/robot.local.yaml` で上書きされている値です（robot.yaml より後に読まれます）。リポジトリからは確かめられません。2026-12-04 の調べで X13 の設定として得た値を書いています。
  - 「既定と同じ」は、robot.yaml にも現地の上書きにも無く、既定値のまま動いているものです。
- 「走行中に変更」は、`ros2 param set` で動いている途中に変えられるかどうかです。
  - 「可（どちらの向きにも）」: 正の有限値なら上下どちらにも変えられます。
  - 「可（起動時の値以上にだけ）」「可（起動時の値以下にだけ）」: 安全な向きにだけ変えられます。起動時の値が基準になります。
  - 「不可（起動時のみ）」: read-only です。変えるには再起動が要ります。
  - 変更は保存されません。再起動すると起動時の値に戻ります。

### 4.2 現地の値についての注意

- **`inflation_radius_m` 0.1（現地）は、車体の半幅 0.15 m より小さいです。** 円弧の判定は、車体の中心が膨張後の格子に当たるかどうかしか見ません。そのため「通れる」とされた円弧で、車体の端が障害物をこすることがあります。A* は `local_plan_min_clearance_m` 0.25 が上乗せされるので、元のセルから約 0.35 m 離れます。
- **`stop_zone_y_half_m` 0.2（現地）** だと、車体の横の余裕は約 0.05 m です（robot.yaml の 0.25 なら約 0.10 m）。
- **`memory_frame: odom`（現地）** は、2026-11-30 の問題がまた起こりえる設定です。その場旋回で車輪が滑り、後ろの人が輪の形に記憶されて、BLOCKED のまま回り続けました。robot.yaml は `map` です。
- **`lost_position_std_m` 100・ODOM_ONLY 100 m / 600 s（現地）と、`pose_adapter_node` の 10000 m²** を組み合わせると、localization モードで地図照合も GNSS も無いまま、約 100 m か 10 分、推測航法で走れます。LOST になったときの止まり方は次のとおりです。
  1. localization が odom を出さなくなる。
  2. `/lightnav/pose` が古くなる。
  3. controller が POSE_STALE で 0 を出す。
  4. safety_gate は 0 の指令を受けて Twist 0 を出し、指令が途絶えても 0 を出す。

  mapping モードでは、そもそも LOST になりません。
- 上書きは起動時の値になります。安全側にだけ動かせる値（`inflation_radius_m` など）は、そこからしか動かせません。たとえば inflation は 0.1 から増やす向きだけです。

### controller_node

`src/lightnav_controller/README.md` と `controller_node.hpp` に対応します。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `v_max` | 0.6 | 0.6 | 巡航速度の上限（m/s）。上げると速くなるが、止まるまでの距離が延びる | 可（どちらの向きにも） |
| `v_min` | 0.1 | 既定と同じ | 曲線での速度の下限。終点付近では効かない | 可（起動時の値以下にだけ） |
| `v_slow` | 0.25 | 既定と同じ | slow zone に何かあるときの速度の上限 | 可（どちらの向きにも） |
| `w_max` | 0.4 | 0.6 | 角速度の上限（rad/s）。避けの曲率の上限 `w_max / v_avoid` も決める | 可（どちらの向きにも） |
| `w_rotate` | 0.3 | 既定と同じ | その場旋回の角速度 | 可（どちらの向きにも） |
| `k_end` | 0.5 | 既定と同じ | 終点での減速（v ≤ k × 残り距離）。大きいと終点まで速い | 可（どちらの向きにも） |
| `goal_tolerance_m` | 0.3 | 既定と同じ | AT_PATH_END と判定する残り距離 | 可（どちらの向きにも） |
| `rotate_in_place_heading_threshold_rad` | 1.2 | 1.2 | これを超える向きのずれでその場旋回する。0.8 倍未満で戻る | 可（どちらの向きにも） |
| `align_heading_tolerance_rad` | 0.1 | 既定と同じ | 向き合わせが完了とみなす誤差 | 可（どちらの向きにも） |
| `lookahead_m` | 1.0 | 既定と同じ | pure pursuit の注視距離。大きいと滑らかだが、角を内側に切る | 可（どちらの向きにも） |
| `search_window_m` | 5.0 | 既定と同じ | 最寄り点を探す範囲 | 可（どちらの向きにも） |
| `nearest_max_heading_difference_rad` | 2.0 | 既定と同じ | 経路の向きが車体と逆の点を飛ばす閾値。3.15 以上で無効 | 可（どちらの向きにも） |
| `pose_timeout_s` | 0.5 | 既定と同じ | 姿勢がこれより古いと停止する | 可（起動時の値以下にだけ） |
| `obstacle_status_timeout_s` | 0.5 | 既定と同じ | ObstacleStatus がこれより古いと停止する | 可（起動時の値以下にだけ） |
| `grid_timeout_s` | 0.5 | 既定と同じ | 格子がこれより古いと避けない | 可（起動時の値以下にだけ） |
| `v_avoid` | 0.25 | 既定と同じ | 避けているときの速度。下げると曲率の上限が上がる | 可（どちらの向きにも） |
| `arc_candidate_count` | 15 | 既定と同じ | 避けの円弧の本数 | 可（どちらの向きにも） |
| `arc_length_m` | 2.0 | 0.8 | 円弧の長さ。長いと、遠くの障害物で円弧が却下される | 可（起動時の値以上にだけ） |
| `arc_step_m` | 0.1 | 既定と同じ | 円弧に沿って当たりを確かめる間隔 | 可（起動時の値以下にだけ） |
| `max_path_deviation_m` | なし（必須。無いと configure が失敗する） | 1.5（暫定） | 経路から離れてよい距離。小さいと STUCK しやすい | 可（起動時の値以下にだけ） |
| `w_path` | 1.0 | 既定と同じ | 円弧の点数の重み（終点の経路からのずれ） | 可（どちらの向きにも） |
| `w_heading` | 0.5 | 既定と同じ | 円弧の点数の重み（向きのずれ） | 可（どちらの向きにも） |
| `w_smooth` | 0.2 | 既定と同じ | 円弧の点数の重み（曲率の変化） | 可（どちらの向きにも） |
| `avoid_trigger_m` | 2.5 | 既定と同じ | 経路のこの先が占有されたら避け始める。`avoid_release_m` より小さくする | 可（起動時の値以上にだけ） |
| `avoid_release_m` | 3.0 | 既定と同じ | 経路のこの先が空いたら避けを解除する | 可（起動時の値以上にだけ） |
| `rejoin_distance_m` | 0.5 | 既定と同じ | 解除するとき、経路にどこまで近づいていればよいか | 可（起動時の値以下にだけ） |
| `avoid_release_hold_s` | 1.0 | 既定と同じ | 解除の条件が続くべき時間 | 可（起動時の値以上にだけ） |
| `stuck_timeout_s` | 10.0 | 既定と同じ | BLOCKED から STUCK までの時間 | 可（どちらの向きにも） |
| `stuck_rotate_after_s` | 2.0 | 2.0 | STUCK からその場旋回までの時間 | 可（どちらの向きにも） |
| `local_plan_enabled` | false | true | 局所計画層（A*）を使うか。変えるには controller の再起動が要る | 不可（起動時のみ） |
| `local_goal_distance_m` | 2.5 | 既定と同じ | 局所目標までの経路長 | 可（どちらの向きにも） |
| `local_goal_search_ahead_m` | 1.5 | 既定と同じ | 目標が占有されていたとき、空きを探す距離 | 可（どちらの向きにも） |
| `local_plan_min_clearance_m` | 0.25 | 既定と同じ | 通れないとする距離（膨張後の格子から）。大きいと狭い所を通れない | 可（起動時の値以上にだけ） |
| `local_plan_clearance_m` | 0.5 | 既定と同じ | これより近いセルはコストを重くする | 可（どちらの向きにも） |
| `local_plan_clearance_weight` | 5.0 | 既定と同じ | そのコストの重み（0 で最短経路） | 可（どちらの向きにも） |
| `local_plan_lookahead_m` | 0.6 | 既定と同じ | 局所経路の注視距離 | 可（どちらの向きにも） |
| `local_plan_command_check_m` | 0.5 | 既定と同じ | 指令の弧が当たらないかを見る長さ | 可（起動時の値以上にだけ） |
| `local_plan_replan_period_s` | 1.0 | 既定と同じ | 局所経路を計画し直す周期 | 可（どちらの向きにも） |
| `local_plan_full_speed_clearance_m` | 0.8 | 既定と同じ | この距離以上空いていれば `v_max` で走る | 可（起動時の値以上にだけ） |
| `local_plan_speed_check_m` | 1.0 | 既定と同じ | 速度を決めるために前方を見る距離 | 可（どちらの向きにも） |
| `local_plan_max_expanded_cells` | 6400 | 既定と同じ | A* が展開するセルの上限 | 不可（起動時のみ） |
| `local_plan_publish_rate_hz` | 2.0 | 既定と同じ | 局所計画のマーカーを出す周期 | 不可（起動時のみ） |
| `arc_markers_rate_hz` | 2.0 | 既定と同じ | 円弧のマーカーを出す周期（0 で出さない） | 不可（起動時のみ） |
| `grid_frame` | base_link | base_footprint | 受け取る格子のフレーム。obstacle_monitor の `base_frame` と一致させる | 不可（起動時のみ） |
| `control_hz` | 20.0 | 既定と同じ | 制御の周期 | 不可（起動時のみ） |
| `clear_memory_on_stuck` | true | 既定と同じ | STUCK のとき obstacle_monitor の記憶を消すサービスを呼ぶか | 不可（起動時のみ） |
| `clear_memory_min_interval_s` | 30.0 | 既定と同じ | 記憶を消す呼び出しの最小の間隔 | 不可（起動時のみ） |
| `clear_memory_service` | `/obstacle_monitor/clear_memory` | 既定と同じ | 呼ぶサービスの名前 | 不可（起動時のみ） |
| `clear_memory_hold_s` | 3.0 | 既定と同じ | 呼んだあと、避け層が待ちを保つ時間 | 不可（起動時のみ） |

configure のときの制約: `v_min ≤ v_slow ≤ v_max`、`avoid_trigger_m < avoid_release_m`。

### obstacle_monitor

`src/lightnav_obstacle_monitor/README.md` に対応します。制約: stop zone ⊂ slow zone ⊂ 格子。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `base_frame` | base_link | base_footprint | 格子のフレーム | 不可（起動時のみ） |
| `points_topic` | `/velodyne_points` | 既定と同じ | 3D 点群の入力 | 不可（起動時のみ） |
| `scan_topic` | 空文字（使わない） | 既定と同じ | 2D スキャンの入力 | 不可（起動時のみ） |
| `points_qos_reliability` | reliable | 既定と同じ | 点群の QoS。best_effort だと共有メモリがあふれる | 不可（起動時のみ） |
| `scan_required` | true | 既定と同じ | scan の途絶を stale にするか | 可（`true` にだけ） |
| `grid_size_m` | 8.0 | 既定と同じ | 格子の一辺 | 不可（起動時のみ） |
| `cell_size_m` | 0.1 | 既定と同じ | セルの大きさ | 不可（起動時のみ） |
| `grid_origin_x_m` | -2.0 | 既定と同じ | 格子の原点の x（`base_footprint` の後ろ 2 m） | 不可（起動時のみ） |
| `grid_origin_y_m` | -4.0 | 既定と同じ | 格子の原点の y（左右 4 m） | 不可（起動時のみ） |
| `z_max_m` | 1.5 | 既定と同じ | これより高い点は捨てる | 可（起動時の値以上にだけ） |
| `height_diff_threshold_m` | 0.15 | 既定と同じ | 高低差・段差の閾値。下げると縁石や坂も占有になる | 可（起動時の値以下にだけ） |
| `step_neighbor_radius_m` | 0.5 | 既定と同じ | 段差判定の近傍半径（0 で無効） | 不可（起動時のみ） |
| `min_points_per_cell` | 2 | 既定と同じ | 占有判定に要るセルの最低点数 | 可（起動時の値以下にだけ） |
| `scan_max_use_range_m` | 4.0 | 既定と同じ | 2D の返りを使う距離 | 可（起動時の値以上にだけ） |
| `inflation_radius_m` | 0.5 | 0.2（robot.yaml）、0.1（現地） | 膨張半径。小さいと狭い所を通れるが、車体の端がこすれる | 可（起動時の値以上にだけ） |
| `stop_zone_x_m` | 1.0 | 0.5 | 停止区域の前方の長さ。大きいと早く止まる | 可（起動時の値以上にだけ） |
| `stop_zone_y_half_m` | 0.4 | 0.25（robot.yaml）、0.2（現地） | 停止区域の半幅 | 可（起動時の値以上にだけ） |
| `slow_zone_x_m` | 2.5 | 既定と同じ | 減速区域の前方の長さ | 可（起動時の値以上にだけ） |
| `slow_zone_y_half_m` | 0.6 | 既定と同じ | 減速区域の半幅 | 可（起動時の値以上にだけ） |
| `min_cell_count` | 2 | 既定と同じ | 区域が「占有」になるセル数 | 可（起動時の値以下にだけ） |
| `occupied_min_frames` | 2 | 既定と同じ | 何フレーム続いたら占有にするか | 可（起動時の値以下にだけ） |
| `clear_hold_s` | 1.0 | 既定と同じ | 空きに戻すまで保つ時間 | 可（起動時の値以上にだけ） |
| `memory_frame` | odom | map（robot.yaml）、odom（現地） | 記憶を置くフレーム | 不可（起動時のみ） |
| `blind_radius_m` | 0.6 | 0.0 | この半径内は、地面が見えても空きとして消さない | 可（起動時の値以上にだけ） |
| `memory_max_age_s` | 30.0 | 5.0 | 古い記憶を消すまでの時間 | 可（起動時の値以上にだけ） |
| `memory_unobserved_max_age_s` | 10.0 | 10.0 | 見えないセルを消すまでの時間 | 可（起動時の値以上にだけ） |
| `memory_max_range_m` | 10.0 | 3.0 | 記憶を保つ距離 | 不可（起動時のみ） |
| `tf_max_age_s` | 0.5 | 既定と同じ | TF の鮮度の上限 | 不可（起動時のみ） |
| `memory_reset_report_s` | 2.0 | 既定と同じ | 記憶を消したあと、stale を報告する時間 | 不可（起動時のみ） |
| `memory_jump_distance_m` | 1.0 | 既定と同じ | TF がこれだけ跳んだら記憶を全部消す（距離） | 不可（起動時のみ） |
| `memory_jump_angle_rad` | 0.7853981634 | 既定と同じ | TF がこれだけ跳んだら記憶を全部消す（角度） | 不可（起動時のみ） |
| `points_timeout_s` | 0.5 | 既定と同じ | 点群の途絶の判定 | 可（起動時の値以下にだけ） |
| `scan_timeout_s` | 0.5 | 既定と同じ | scan の途絶の判定 | 可（起動時の値以下にだけ） |
| `tf_timeout_s` | 0.1 | 既定と同じ | TF の待ち時間（今は使われていない） | 可（起動時の値以下にだけ） |
| `watchdog_hz` | 10.0 | 既定と同じ | 入力が途絶えても status を出し続ける周期 | 不可（起動時のみ） |
| `body_box_enabled` | false | 既定と同じ | 自車の点を除く箱を使うか | 不可（起動時のみ） |
| `body_box_min_x_m` | 0.0 | 既定と同じ | 箱の x の下限（`base_frame`） | 不可（起動時のみ） |
| `body_box_max_x_m` | 0.0 | 既定と同じ | 箱の x の上限 | 不可（起動時のみ） |
| `body_box_min_y_m` | 0.0 | 既定と同じ | 箱の y の下限 | 不可（起動時のみ） |
| `body_box_max_y_m` | 0.0 | 既定と同じ | 箱の y の上限 | 不可（起動時のみ） |
| `body_box_min_z_m` | 0.0 | 既定と同じ | 箱の z の下限 | 不可（起動時のみ） |
| `body_box_max_z_m` | 0.0 | 既定と同じ | 箱の z の上限 | 不可（起動時のみ） |

### safety_gate_node

`src/lightnav_safety_gate/README.md` に対応します。`/cmd_vel` に書く最後のノードです。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `v_max` | 0.8 | 既定と同じ | 並進の出力の上限（m/s） | 可（`v_max_ceiling` までなら上下どちらにも） |
| `w_max` | 0.6 | 既定と同じ | 角速度の出力の上限（rad/s） | 可（`w_max_ceiling` までなら上下どちらにも） |
| `v_max_ceiling` | 起動時の `v_max` | 0.8 | `v_max` の天井。`robot.local.yaml` には書けない | 不可（起動時のみ） |
| `w_max_ceiling` | 起動時の `w_max` | 0.6 | `w_max` の天井。`robot.local.yaml` には書けない | 不可（起動時のみ） |
| `publish_hz` | 20.0 | 既定と同じ | 出力の周期 | 不可（起動時のみ） |
| `command_timeout_s` | 0.3 | 既定と同じ | 指令がこれだけ来ないと Twist 0 を出す | 不可（起動時のみ） |
| `obstacle_status_timeout_s` | 0.5 | 既定と同じ | ObstacleStatus がこれだけ来ないと Twist 0 を出す | 不可（起動時のみ） |
| `acceleration_max_mps2` | 0.5 | 既定と同じ | 並進の加速の制限 | 不可（起動時のみ） |
| `deceleration_max_mps2` | 1.0 | 既定と同じ | 並進の減速の制限 | 不可（起動時のみ） |
| `angular_acceleration_max_rps2` | 1.0 | 既定と同じ | 回転の加速の制限 | 不可（起動時のみ） |
| `angular_deceleration_max_rps2` | 2.0 | 既定と同じ | 回転の減速の制限 | 不可（起動時のみ） |

### localization_node

`src/lightnav_localization/README.md` と `config/localization.yaml` に対応します。コードに実行中の変更を受け付ける処理が無いので、**すべて起動時だけ**です。変えるには `localization` を再起動します。`ros2 param set` は成功と返ることがありますが、ノードは configure のときに読んだ値のまま動きます（再起動するまで効きません）。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `mode` | localization | compose の `LIGHTNAV_LOCALIZATION_MODE`（地図作りは mapping） | localization / mapping | 不可（起動時のみ） |
| `map_file` | 空文字 | /data/map/map.pcd（compose が launch に渡す） | 事前地図の PCD。localization モードで必須。mapping は使わない | 不可（起動時のみ） |
| `map_yaml` | 空文字 | /data/map/map.yaml（compose が launch に渡す） | 事前地図の原点の yaml。無いと GNSS を使わない（localization モード） | 不可（起動時のみ） |
| `map_frame` | map | 既定と同じ | 地図のフレーム | 不可（起動時のみ） |
| `odom_frame` | odom | 既定と同じ | odom のフレーム | 不可（起動時のみ） |
| `base_frame` | base_footprint | base_footprint | 車体のフレーム | 不可（起動時のみ） |
| `gps_frame` | gnss | gnss | GNSS アンテナのフレーム | 不可（起動時のみ） |
| `wheel_odom_topic` | `/wheel/odom` | 既定と同じ | 車輪オドメトリの入力 | 不可（起動時のみ） |
| `points_topic` | `/velodyne_points` | 既定と同じ | LiDAR の入力 | 不可（起動時のみ） |
| `gps_topic` | `/gps/fix` | `/gnss/merged` | GNSS の入力（gnss_merge の出力） | 不可（起動時のみ） |
| `gps_min_status` | -1 | 0 | これ未満の status の fix は捨てる。0 は単独測位も使う | 不可（起動時のみ） |
| `gps_min_interval_s` | 0.0 | 1.0 | fix を間引く間隔（0 で間引かない） | 不可（起動時のみ） |
| `gps_std_m_by_status` | [2.0, 1.0, 0.3] | [15.0, 1.0, 0.3] | status 0（単独）/ 1 / 2 ごとの σ（m）。単独は非常に弱く、RTK は強く信じる | 不可（起動時のみ） |
| `gps_max_hdop` | 3.0 | 既定と同じ | これを超える HDOP の fix は捨てる | 不可（起動時のみ） |
| `gps_gate_mahalanobis` | 3.0 | 既定と同じ | GNSS の Mahalanobis ゲート | 不可（起動時のみ） |
| `gps_trusted_std_m` | 0.3 | 既定と同じ | 受信機が申告する σ がこの値以下の fix を「信頼できる fix」とみなし、Mahalanobis ゲートの代わりに `gps_absolute_gate_m` で判定する | 不可（起動時のみ） |
| `gps_absolute_gate_m` | 2.0 | 既定と同じ | 信頼できる fix に使う、水平距離のゲート（推定の σ が大きいときは Mahalanobis ゲート × σ まで広がる） | 不可（起動時のみ） |
| `gps_conflict_window` | 10 | 既定と同じ | GNSS の食い違い（`is_gps_conflict`）を見る、直近の fix の数 | 不可（起動時のみ） |
| `gps_conflict_ratio` | 0.5 | 既定と同じ | その窓の中で、ゲートが棄却する割合がこれ以上なら食い違いとみなす | 不可（起動時のみ） |
| `gps_altitude_sigma_scale` | 3.0 | 既定と同じ | 高さの σ を水平の σ の何倍にするか | 不可（起動時のみ） |
| `gps_altitude_sigma_floor_m` | 1.0 | 100.0 | 高さの σ の下限。100 で実質、高さを無視する | 不可（起動時のみ） |
| `gps_keyframe_max_gap_s` | 1.2 | 既定と同じ | 最寄りのキーフレームとの時刻差がこれを超える fix は捨てる | 不可（起動時のみ） |
| `imu_topic` | 空文字（使わない） | `/imu/data_raw` | 外付けのジャイロ。起動後 3 s は静止させる | 不可（起動時のみ） |
| `imu_yaw_prediction_enabled` | true | 既定と同じ | 車輪の yaw の増分をジャイロで置き換える | 不可（起動時のみ） |
| `imu_gyro_noise_density_rad_s_sqrt_hz` | 1.0e-3 | 既定と同じ | ジャイロの白色雑音 | 不可（起動時のみ） |
| `imu_gyro_bias_sigma_rad_s` | 5.0e-4 | 既定と同じ | バイアス推定の残り | 不可（起動時のみ） |
| `imu_gyro_scale_sigma` | 0.01 | 既定と同じ | 感度の誤差（回転量に比例） | 不可（起動時のみ） |
| `imu_max_gap_s` | 0.05 | 既定と同じ | サンプルの間がこれより空いた区間は、ジャイロで覆われていないとする | 不可（起動時のみ） |
| `imu_max_rate_rad_s` | 10.0 | 既定と同じ | これを超える角速度のサンプルは捨てる | 不可（起動時のみ） |
| `imu_stationary_window_s` | 2.0 | 既定と同じ | バイアスと上下軸を求める静止区間の長さ | 不可（起動時のみ） |
| `imu_bias_max_abs_rad_s` | 0.05 | 既定と同じ | 静止区間を捨てる条件（角速度の平均の大きさ） | 不可（起動時のみ） |
| `imu_bias_max_std_rad_s` | 0.1 | 既定と同じ | 静止区間を捨てる条件（標準偏差） | 不可（起動時のみ） |
| `imu_up_axis_warn_deg` | 10.0 | 既定と同じ | TF と重力の上下軸の差がこれを超えたら警告する | 不可（起動時のみ） |
| `imu_timeout_s` | 0.5 | 既定と同じ | IMU の途絶の判定 | 不可（起動時のみ） |
| `publish_tf` | true | 既定と同じ | TF `map→odom` を出すか | 不可（起動時のみ） |
| `status_rate_hz` | 2.0 | 既定と同じ | status を出す周期（変化時にも出す） | 不可（起動時のみ） |
| `diagnostics_cpu_warn_percent` | 200.0 | 既定と同じ | CPU 使用率の警告の閾値 | 不可（起動時のみ） |
| `diagnostics_memory_warn_mb` | 2048.0 | 既定と同じ | メモリ（RSS）の警告の閾値 | 不可（起動時のみ） |
| `last_error_hold_s` | 10.0 | 既定と同じ | 出来事のエラーを保持する時間 | 不可（起動時のみ） |
| `num_threads` | 4 | 既定と同じ | 計算のスレッド数 | 不可（起動時のみ） |
| `visualization_enabled` | true | 既定と同じ | `map_cloud` と `path` を出すか | 不可（起動時のみ） |
| `visualization_rate_hz` | 0.5 | 既定と同じ | プレビューを出す周期 | 不可（起動時のみ） |
| `visualization_voxel_m` | 0.2 | 既定と同じ | プレビューの点の間引き | 不可（起動時のみ） |
| `visualization_max_points` | 1000000 | 既定と同じ | プレビューの点数の上限 | 不可（起動時のみ） |
| `path_min_step_m` | 0.1 | 既定と同じ | 軌跡に足す最小の移動量 | 不可（起動時のみ） |
| `path_max_poses` | 20000 | 既定と同じ | 軌跡の最大の個数 | 不可（起動時のみ） |
| `init_gps_max_std_m` | 3.0 | 20.0 | 初期化に使える fix の σ の上限（自動で決めるのは RTK の Fix・Float だけ。単独測位は、この値を通っても初期化に使わない。#141） | 不可（起動時のみ） |
| `init_gps_reported_std_max_m` | 0.0（判定しない） | 10.0 | 受信機が申告する誤差の上限（原点と初期化）。超える間は待つ | 不可（起動時のみ） |
| `init_scan_count` | 3 | 既定と同じ | 初期 yaw 照合に使う静止スキャンの数 | 不可（起動時のみ） |
| `init_yaw_step_deg` | 15.0 | 既定と同じ | 初期 yaw 照合の粗い刻み | 不可（起動時のみ） |
| `init_coarse_corr_m` | 2.0 | 既定と同じ | 初期 yaw 照合の粗い照合の対応点距離 | 不可（起動時のみ） |
| `init_fine_corr_m` | 0.5 | 既定と同じ | 初期 yaw 照合の精照合の対応点距離 | 不可（起動時のみ） |
| `init_inlier_ratio_min` | 0.6 | 既定と同じ | 精照合で採用する inlier 率 | 不可（起動時のみ） |
| `init_travel_m` | 3.0 | 既定と同じ | mapping で原点を決めるために進む距離 | 不可（起動時のみ） |
| `set_initial_pose_keeps_position` | true | 既定と同じ | 探索を切ったとき（`initial_pose_search_enabled: false`）、yaw 未指定の `set_initial_pose` で、位置は置いたまま yaw だけ探す。探索が有効なときは、探索の結果が決める | 不可（起動時のみ） |
| `initial_pose_search_enabled` | true | 既定と同じ | `set_initial_pose` のあと、置いた姿勢のまわりを探索する（#141）。false で置いた姿勢のまま始める。探索の間は odom が出ない | 不可（起動時のみ） |
| `initial_pose_search_radius_m` | 10.0 | 既定と同じ | 探索の半径（置いた位置から。向きは全周） | 不可（起動時のみ） |
| `initial_pose_search_position_step_m` | 0.5 | 既定と同じ | 粗い格子の位置の刻み | 不可（起動時のみ） |
| `initial_pose_search_yaw_step_deg` | 5.0 | 既定と同じ | 粗い格子の向きの刻み | 不可（起動時のみ） |
| `initial_pose_search_refinement_count` | 6 | 既定と同じ | 置いた姿勢のほかに GICP で詰める場所の数（位置が離れた場所を 1 つずつ） | 不可（起動時のみ） |
| `initial_pose_search_max_iterations` | 100 | 既定と同じ | 探索の GICP 1 回の反復の上限 | 不可（起動時のみ） |
| `initial_pose_search_inlier_ratio_min` | 0.0（`map_inlier_ratio_min` と同じ） | 既定と同じ | 探索の当たりに要る inlier 率 | 不可（起動時のみ） |
| `initial_pose_search_move_margin` | 0.10 | 既定と同じ | 置いた姿勢が当たりのとき、別の場所の当てはまり（0〜1）が置いた姿勢よりこれより多くよくないと動かない | 不可（起動時のみ） |
| `initial_pose_search_time_limit_s` | 8.0 | 既定と同じ | 探索の時間の上限（スキャン待ちを含む）。超えたら置いた姿勢のまま始める | 不可（起動時のみ） |
| `gnss_auto_init_enabled` | true | 既定と同じ | GNSS の RTK（Fix・Float）の fix から初期位置を自動で決める（#141）。false でビューアで置くのを待つ | 不可（起動時のみ） |
| `gnss_auto_init_min_status` | 1 | 既定と同じ | 自動で決める `NavSatStatus` の下限。1 = Float 以上、2 = Fix のみ。0（単独測位）は設定できない | 不可（起動時のみ） |
| `gnss_auto_init_retry_interval_s` | 10.0 | 既定と同じ | 決まらなかったとき、次を試すまでに空ける秒数 | 不可（起動時のみ） |
| `gnss_auto_init_fix_anchor_margin_m` | 0.5 | 既定と同じ | RTK Fix のアンカー半径 = アンテナのレバーアームの水平の長さ + この値。内側の当たりは「置いた姿勢と同じ」、外側は margin を超えて上回ったときだけ採る（仮の値） | 不可（起動時のみ） |
| `gnss_auto_init_float_anchor_radius_m` | 2.0 | 既定と同じ | RTK Float のアンカー半径（m、固定。仮の値） | 不可（起動時のみ） |
| `allow_mapping_without_gps` | false | 既定と同じ | GNSS が無くても mapping を始めるか（室内用の設定が true にする） | 不可（起動時のみ） |
| `map_output_dir` | 空文字 | /data/map | 使う地図（active map）の置き場 | 不可（起動時のみ） |
| `saved_maps_dir` | 空文字（`map_output_dir` の隣の `maps`） | 既定と同じ（`/data/maps`） | 保存した地図の置き場 | 不可（起動時のみ） |
| `map_voxel_size_m` | 0.2 | 既定と同じ | 保存する地図のボクセル幅 | 不可（起動時のみ） |
| `keyframe_cloud_voxel_m` | 0.25 | 既定と同じ | キーフレームの点群のボクセル幅 | 不可（起動時のみ） |
| `batch_max_iterations` | 100 | 既定と同じ | 保存時のバッチ最適化の反復回数の上限 | 不可（起動時のみ） |
| `map_save_keyframe_clouds` | false | 既定と同じ | 保存時に `keyframes.bin` も書くか | 不可（起動時のみ） |
| `wheel_timeout_s` | 0.2 | 既定と同じ | 車輪の入力の鮮度 | 不可（起動時のみ） |
| `scan_timeout_s` | 0.5 | 既定と同じ | スキャンの入力の鮮度 | 不可（起動時のみ） |
| `gps_timeout_s` | 3.0 | 既定と同じ | GNSS の入力の鮮度 | 不可（起動時のみ） |
| `tracking_window_s` | 5.0 | 既定と同じ | 地図照合がこの時間内にあれば TRACKING | 不可（起動時のみ） |
| `lost_position_std_m` | 2.0 | 100（現地） | 位置の σ がこれを超えると LOST。大きいと LOST にならない | 不可（起動時のみ） |
| `odom_only_max_distance_m` | 50.0 | 100（現地） | ODOM_ONLY のままでいられる距離。mapping では無効 | 不可（起動時のみ） |
| `odom_only_max_s` | 60.0 | 600（現地） | ODOM_ONLY のままでいられる時間。mapping では無効 | 不可（起動時のみ） |
| `lost_recovery_enabled` | true | 既定と同じ | LOST から、地図照合か GNSS で戻れるか | 不可（起動時のみ） |
| `drift_rate` | 0.02 | 既定と同じ | GNSS が無い間に、移動 1 m あたり位置の σ へ足す量（LOST の判定に効く） | 不可（起動時のみ） |
| `voxel_size_m` | 0.5 | 既定と同じ | LiDAR オドメトリのボクセル幅 | 不可（起動時のみ） |
| `submap_keyframes` | 10 | 既定と同じ | LiDAR オドメトリのサブマップに使うキーフレームの数 | 不可（起動時のみ） |
| `submap_voxel_size_m` | 0.25 | 既定と同じ | サブマップのボクセル幅 | 不可（起動時のみ） |
| `lidar_odom_max_iterations` | 20 | 既定と同じ | LiDAR オドメトリの GICP の反復回数の上限 | 不可（起動時のみ） |
| `lidar_odom_inlier_ratio_min` | 0.6 | 既定と同じ | LiDAR オドメトリを受け入れる inlier 率 | 不可（起動時のみ） |
| `lidar_odom_gate_translation_m` | 0.3 | 既定と同じ | LiDAR オドメトリのゲート（並進の基本分） | 不可（起動時のみ） |
| `lidar_odom_gate_translation_ratio` | 0.2 | 既定と同じ | ゲートに足す、移動量に対する割合 | 不可（起動時のみ） |
| `lidar_odom_gate_yaw_rad` | 0.1 | 既定と同じ | LiDAR オドメトリのゲート（yaw） | 不可（起動時のみ） |
| `lidar_odom_slip_gate_yaw_rad` | 0.0 | 既定と同じ | スリップ中に通す yaw の拡張ゲート（0 で無効） | 不可（起動時のみ） |
| `lidar_odom_slip_wheel_yaw_rate_rad_s` | 0.05 | 既定と同じ | 拡張ゲートを使う、車輪の yaw レートの閾値 | 不可（起動時のみ） |
| `lidar_odom_slip_wheel_rate_window_s` | 0.05 | 既定と同じ | その yaw レートを測る窓 | 不可（起動時のみ） |
| `lidar_odom_covariance_scale` | 1.0 | 既定と同じ | LiDAR オドメトリの共分散の倍率 | 不可（起動時のみ） |
| `lidar_odom_sigma_floor_m` | 0.02 | 既定と同じ | LiDAR オドメトリの σ の下限（位置） | 不可（起動時のみ） |
| `lidar_odom_sigma_floor_rad` | 0.005 | 既定と同じ | LiDAR オドメトリの σ の下限（角度） | 不可（起動時のみ） |
| `wheel_sigma_translation_per_m` | 0.02 | 既定と同じ | 車輪の並進の σ（1 m あたり） | 不可（起動時のみ） |
| `wheel_sigma_yaw_per_rad` | 0.1 | 既定と同じ | 車輪の yaw の σ（回転量あたり） | 不可（起動時のみ） |
| `wheel_sigma_yaw_per_m` | 0.01 | 0.2 | 車輪の yaw の σ（距離あたり）。大きいほど車輪の yaw を信用しない | 不可（起動時のみ） |
| `wheel_yaw_slip_threshold_rad` | 0.0 | 0.05 | スリップの判定の閾値（0 で無効）。超えたら車輪の yaw の σ を広げる | 不可（起動時のみ） |
| `wheel_robust_kernel` | huber | 既定と同じ | スリップ時の車輪因子のロバスト核（huber / cauchy） | 不可（起動時のみ） |
| `wheel_robust_k` | 8.0 | 既定と同じ | そのロバスト核の定数（暫定値） | 不可（起動時のみ） |
| `planar_sigma_z_per_m` | 0.05 | 既定と同じ | 平面運動の仮定の σ（高さ、1 m あたり） | 不可（起動時のみ） |
| `planar_sigma_tilt_rad` | 0.05 | 既定と同じ | 平面運動の仮定の σ（傾き） | 不可（起動時のみ） |
| `absolute_sigma_tilt_rad` | 0.0 | 0.3 | 「車体は水平に近い」という弱い拘束の σ（0 で無効） | 不可（起動時のみ） |
| `absolute_sigma_z_m` | 0.0 | 2.0 | 「高さは最初のノードに近い」という弱い拘束の σ（mapping のみ。0 で無効） | 不可（起動時のみ） |
| `loop_closure_enabled` | false | true | `save_map` のときにループを閉じるか | 不可（起動時のみ） |
| `loop_closure_min_path_gap_m` | 50.0 | 既定と同じ | 経路に沿ってこれ以上離れた組だけを候補にする | 不可（起動時のみ） |
| `loop_closure_query_spacing_m` | 10.0 | 既定と同じ | 経路に沿ってこの間隔で照合する | 不可（起動時のみ） |
| `loop_closure_search_radius_m` | 5.0 | 既定と同じ | 推定上で近い組を探す半径（基本分） | 不可（起動時のみ） |
| `loop_closure_search_radius_per_m` | 0.05 | 既定と同じ | その半径に足す、経路長あたりの割合 | 不可（起動時のみ） |
| `loop_closure_max_search_radius_m` | 20.0 | 既定と同じ | その半径の上限 | 不可（起動時のみ） |
| `loop_closure_max_rounds` | 3 | 既定と同じ | 検出と最適化を繰り返す最大の回数 | 不可（起動時のみ） |
| `map_submap_rebuild_distance_m` | 50.0 | 既定と同じ | 地図照合の対象を作り直すまでに進む距離 | 不可（起動時のみ） |
| `keyframe_distance_m` | 1.0 | 既定と同じ | キーフレームを作る距離の間隔 | 不可（起動時のみ） |
| `keyframe_time_s` | 1.0 | 既定と同じ | キーフレームを作る時間の間隔 | 不可（起動時のみ） |
| `match_rate_hz` | 2.0 | 既定と同じ | 事前地図との照合の周期 | 不可（起動時のみ） |
| `map_match_method` | gicp | 既定と同じ | 地図照合の方式（gicp / vgicp） | 不可（起動時のみ） |
| `map_vgicp_voxel_m` | 0.5 | 既定と同じ | VGICP の細段のボクセル幅 | 不可（起動時のみ） |
| `map_vgicp_two_stage` | false | 既定と同じ | VGICP の粗密 2 段階の照合を使うか | 不可（起動時のみ） |
| `map_vgicp_coarse_voxel_m` | 2.0 | 既定と同じ | 粗段のボクセル幅 | 不可（起動時のみ） |
| `map_vgicp_coarse_correspondence_m` | 2.0 | 既定と同じ | 粗段の対応点距離の上限 | 不可（起動時のみ） |
| `map_max_correspondence_distance_m` | 1.0 | 既定と同じ | 地図照合の対応点距離の上限 | 不可（起動時のみ） |
| `map_max_iterations` | 30 | 既定と同じ | 地図照合の反復回数の上限 | 不可（起動時のみ） |
| `map_inlier_ratio_min` | 0.5 | 既定と同じ | 地図照合を受け入れる inlier 率 | 不可（起動時のみ） |
| `map_gate_translation_m` | 1.0 | 既定と同じ | 地図照合の補正を受け入れる並進の上限 | 不可（起動時のみ） |
| `map_gate_rotation_rad` | 0.2 | 2.0 | 地図照合の補正を受け入れる回転の上限。スリップのあとの正しい補正を捨てないよう広げている | 不可（起動時のみ） |
| `map_gate_widen_after_rejections` | 10 | 既定と同じ | 入力が戻った直後は照合の幅を広げない。その間に地図照合がこの回数続けて棄却されたら、守りを解いて通常の（広がる）幅に戻す。受理 1 回でも解ける | 不可（起動時のみ） |
| `map_covariance_scale` | 1.0 | 既定と同じ | 地図照合の共分散の倍率 | 不可（起動時のみ） |
| `map_sigma_floor_m` | 0.05 | 既定と同じ | 地図照合の σ の下限（位置） | 不可（起動時のみ） |
| `map_sigma_floor_rad` | 0.01 | 既定と同じ | 地図照合の σ の下限（角度） | 不可（起動時のみ） |
| `degeneracy_ratio` | 0.05 | 既定と同じ | 照合の情報行列で、最大の固有値のこの倍率を下回る並進の方向を縮退とみなし、その方向を信用しない | 不可（起動時のみ） |
| `window_s` | 30.0 | 既定と同じ | 姿勢グラフの固定長窓 | 不可（起動時のみ） |
| `huber_k` | 1.0 | 既定と同じ | 地図・GNSS 因子の Huber の定数 | 不可（起動時のみ） |
| `correction_slew_mps` | 0.2 | 既定と同じ | 補正を少しずつかける速さ（並進） | 不可（起動時のみ） |
| `correction_slew_rps` | 0.1 | 既定と同じ | 補正を少しずつかける速さ（回転） | 不可（起動時のみ） |
| `large_correction_threshold_m` | 1.0 | 既定と同じ | 未適用の補正がこれを超えたら mission が経路を計画し直す | 不可（起動時のみ） |

### lightnav_mission

`src/lightnav_mission/README.md` に対応します。`robot.yaml` に節はありません。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `default_arrival_radius_m` | 1.0 | 既定と同じ | 到達とみなす半径（m） | 可（どちらの向きにも） |
| `final_arrival_radius_m` | 0.5 | 既定と同じ | 区間の終わりと最後の点で到達とみなす半径 | 可（どちらの向きにも） |
| `pass_index_margin` | 5 | 既定と同じ | 通過とみなす経路 index の余裕（0 以上の整数） | 可（どちらの向きにも） |
| `plan_timeout_s` | 5.0 | 既定と同じ | 計画と FollowStatus を待つ時間 | 可（どちらの向きにも） |
| `v_progress_min` | 0.1 | 既定と同じ | 並進の指令がこの速度（m/s）を超えているのに動かないとき、「動いていない」の検知を始める | 可（どちらの向きにも） |
| `no_motion_timeout_s` | 5.0 | 既定と同じ | 動いていないことを検知する時間 | 可（どちらの向きにも） |
| `no_motion_distance_m` | 0.1 | 既定と同じ | その時間にこれ未満しか動かないと WARN | 可（どちらの向きにも） |
| `replan_on_large_correction` | true | 既定と同じ | 大きな補正のとき経路を計画し直すか | 可（どちらの向きにも） |
| `pose_timeout_s` | 0.5 | 既定と同じ | 姿勢の鮮度 | 可（起動時の値以下にだけ） |
| `pose_topic` | `/lightnav/pose` | 既定と同じ | 姿勢の入力 | 不可（起動時のみ） |
| `localization_status_topic` | `/lightnav/localization/status` | 既定と同じ | localization の status の入力 | 不可（起動時のみ） |
| `tick_hz` | 10.0 | 既定と同じ | mission の周期 | 不可（起動時のみ） |

### pose_adapter_node

`src/lightnav_pose_adapter/README.md` と `config/pose_adapter.yaml` に対応します。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `max_position_variance_m2` | 4.0 | 10000.0 | 位置の分散の上限（m²）。これを超える姿勢は捨てる。10000 は σ 100 m で、実質、捨てない | 不可（起動時のみ） |
| `odom_topic` | `/lightnav/localization/odom` | 既定と同じ | localization の odom の入力 | 不可（起動時のみ） |
| `output_topic` | `/lightnav/pose` | 既定と同じ | 姿勢の出力 | 不可（起動時のみ） |
| `expected_frame_id` | map | 既定と同じ | 入力の frame がこれでなければ捨てる | 不可（起動時のみ） |
| `body_to_base_xyz_rpy` | [0, 0, 0, 0, 0, 0] | 既定と同じ | 車体から base への補正（恒等） | 不可（起動時のみ） |
| `map_from_odom_xy_yaw` | [0, 0, 0] | 既定と同じ | map から odom への補正（恒等） | 不可（起動時のみ） |

### planner_node

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `resolution_m` | 0.2 | 既定と同じ | 経路に点を打つ間隔 | 不可（起動時のみ） |
| `global_frame` | map | 既定と同じ | 経路のフレーム | 不可（起動時のみ） |
| `max_path_points` | 100000 | 既定と同じ | 経路の点数の上限 | 不可（起動時のみ） |

### lightnav_lifecycle_supervisor

起動役です。ノード名は `lightnav_lifecycle_supervisor` です。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `node_names` | なし（launch が渡す） | 既定と同じ | configure と activate を送るノードの名前（順番どおり） | 不可（起動時のみ） |
| `max_attempts` | 15 | 既定と同じ | 1 ノードにつき遷移を試す最大の回数 | 不可（起動時のみ） |
| `retry_interval_seconds` | 1.0 | 既定と同じ | 試す間隔 | 不可（起動時のみ） |
| `service_timeout_seconds` | 1.0 | 既定と同じ | サービスの応答を待つ時間 | 不可（起動時のみ） |

### gamepad_waypoints

`src/lightnav_mission/README.md` に対応します。すべて read-only です。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `joy_topic` | `/joy` | 既定と同じ | パッドの入力 | 不可（起動時のみ） |
| `odometry_topic` | `/lightnav/localization/odom` | 既定と同じ | 登録する姿勢の入力 | 不可（起動時のみ） |
| `localization_status_topic` | `/lightnav/localization/status` | 既定と同じ | localization の status の入力 | 不可（起動時のみ） |
| `path_topic` | `/lightnav/gamepad_waypoints` | 既定と同じ | 登録した点を出す Path | 不可（起動時のみ） |
| `register_button` | 5 | 既定と同じ | 今の姿勢を登録するボタン（RB） | 不可（起動時のみ） |
| `undo_button` | 4 | 既定と同じ | 1 つ取り消すボタン（LB） | 不可（起動時のみ） |
| `reserved_buttons` | [0, 6, 7] | 既定と同じ | 登録・取り消しに使えないボタン（A・Back・Start） | 不可（起動時のみ） |
| `allowed_states` | [TRACKING, ODOM_ONLY, GPS_ONLY] | 既定と同じ | 登録できる localization の状態 | 不可（起動時のみ） |
| `pose_timeout_s` | 0.5 | 既定と同じ | 姿勢の鮮度 | 不可（起動時のみ） |
| `status_timeout_s` | 2.0 | 既定と同じ | status の鮮度 | 不可（起動時のみ） |
| `output_directory` | `/data/waypoints` | 既定と同じ | 保存先（無ければ作る） | 不可（起動時のみ） |
| `resume_file` | 空文字（新しいファイル） | 既定と同じ | 続きに書くファイル。compose の `LIGHTNAV_GAMEPAD_RESUME_FILE` で渡す | 不可（起動時のみ） |

### gamepad_mission_buttons

すべて read-only です。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `joy_topic` | `/joy` | 既定と同じ | パッドの入力 | 不可（起動時のみ） |
| `pause_button` | 3 | 既定と同じ | 一時停止のボタン（Y） | 不可（起動時のみ） |
| `resume_manual_button` | 2 | 既定と同じ | MANUAL から自動に戻すボタン（X） | 不可（起動時のみ） |
| `reserved_buttons` | [0, 4, 5, 6, 7] | 既定と同じ | 使えないボタン（A・LB・RB・Back・Start） | 不可（起動時のみ） |
| `pause_service` | `/lightnav/mission/pause` | 既定と同じ | 呼ぶサービス（一時停止） | 不可（起動時のみ） |
| `resume_manual_service` | `/lightnav/mission/resume_manual` | 既定と同じ | 呼ぶサービス（MANUAL から戻る） | 不可（起動時のみ） |
| `response_timeout_s` | 2.0 | 既定と同じ | サービスの応答を待つ時間 | 不可（起動時のみ） |

### gnss_merge

`docker/config/gnss_merge_relay.py` に対応します。パラメータは起動時に 1 回読むだけで、`ros2 param set` は成功と返っても効きません。`/rtk/fix_all` が Float / Fix の間はそれを流し、3 s 来なければ `/fix_all`（単独測位）に切り替えます。この 3 s はパラメータではなく、コードの定数です。

| パラメータ | 既定値 | X13 の値 | 意味 | 走行中に変更 |
|---|---|---|---|---|
| `blend_seconds` | 60.0 | 0.0（compose が渡す） | 切り替えの位置のずれをならす時間。0 で、ならさずに単純に切り替える | 不可（起動時のみ） |
