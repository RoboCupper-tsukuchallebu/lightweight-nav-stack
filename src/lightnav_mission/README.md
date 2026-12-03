# send_waypoints の中断

`send_waypoints` は SIGINT をフラグで受け取り、0.1 秒以下の spin ごとに確認します。
送信前の Ctrl-C では goal を送信せず、送信後は受理応答を最大 5 秒、
cancel 応答を最大 2 秒待って終了コード 1 で終了します。
確認中の追加の Ctrl-C も例外を発生させず、同じ期限まで確認を続けます。

cancel 応答の `goals_canceling` が空の場合や応答が期限に間に合わない場合は、
ロボットが走行中の可能性を stderr に表示します。
「goal を cancel した」は cancel 応答で対象が確認できたことを示し、実機停止の確認ではありません。

通信を伴う検証は `test/test_send_waypoints_interrupt.py` の 3 件で行います。
ROS_DOMAIN_ID=48 を使用し、実機用の domain 42 は使用しません。

### 実行時パラメータ

到着半径、通過判定、計画タイムアウト、移動検知と再計画の設定は実行中に変更でき、次の tick から使われます。計画の締め切りには計画開始時の `plan_timeout_s` を使い、姿勢の欠落中に期限を延長するときも同じ値を使います。`pose_timeout_s` は起動時の値を上限として、正の有限値にだけ変更できます。トピック名と `tick_hz`、`use_sim_time` は実行時には変更できません。変更は YAML に保存されず、再起動すると起動時の値に戻ります。正であるべき値や非負であるべき値が有限でない場合も configure は失敗します。


| 種類 | パラメータ | 既定値 | 実行時の変更 |
|---|---|---:|---|
| tuning | `default_arrival_radius_m` | 1.0 | 正の有限値 |
| tuning | `final_arrival_radius_m` | 0.5 | 正の有限値 |
| tuning | `pass_index_margin` | 5 | 0 以上の整数 |
| tuning | `plan_timeout_s` | 5.0 | 正の有限値 |
| tuning | `v_progress_min` | 0.1 | 0 以上の有限値 |
| tuning | `no_motion_timeout_s` | 5.0 | 正の有限値 |
| tuning | `no_motion_distance_m` | 0.1 | 正の有限値 |
| tuning | `replan_on_large_correction` | `true` | 真偽値 |
| safety | `pose_timeout_s` | 0.5 | 正の有限値で、起動時の値以下（↓） |
| structural (read_only) | `pose_topic` | `/lightnav/pose` | 不可 |
| structural (read_only) | `localization_status_topic` | `/lightnav/localization/status` | 不可 |
| structural (read_only) | `tick_hz` | 10.0 | 不可 |
| structural | `use_sim_time` | `false` | コンストラクタ後は不可 |

安全パラメータは起動時の値が有限でなければ変更をすべて拒否します。

## 点ごとの到着時の行動（`Waypoint.arrival_action`、Issue #108 PR 1・PR 3）

`Waypoint` の欄で、点に着いたときの行動を決めます。**新しい欄を書かなければ従来どおり**（中間点は PASS、最後の点は STOP）です。

| 欄 | 意味 |
|---|---|
| `arrival_action` | `PASS`(0) 止まらず、減速もしないで次の区間へ。`STOP`(1) 止まり、すぐ次の区間を計画する。`WAIT`(2) 止まって `wait_s` 秒待ってから次へ。`PAUSE`(3) 止まって PAUSED（resume で次へ）。`MANUAL`(4) 止まって手動区間（下の「手動区間」）。`resume_manual` で次へ |
| `wait_s` | `WAIT` の秒数。0 以上 600 以下（0 は STOP と同じ） |
| `align_heading` / `heading_rad` | 着いたあと、map 座標の `heading_rad` に向き合ってから行動する（下の「向き合わせ」）。`PASS` とは両立しない |
| `profile` | 区間の設定名。空でない値は未対応で、送信時に拒否する（PR 2） |

- **最後の点の PASS は STOP に読み替える**（ユーザー決定）。最後の点の WAIT・PAUSE は、待機・resume のあとで完了する。
- **送信時に拒否**（goal を reject。理由は mission のログ、`send_waypoints` は繋ぐ前に stderr）: 未知の `arrival_action`、PASS と `align_heading` の組み合わせ（最後の点でも）、`wait_s` が負・非有限・600 s 超、`heading_rad` が非有限（`align_heading` のとき）、空でない `profile`。
- feedback の `state` に `ALIGNING`（向き合わせ中）・`WAITING`（待機中）・`MANUAL`（手動区間）を足した。待機中の `current_waypoint_index` は着いた点の番号。`PAUSE` の行動で入った PAUSED は、次の目標の点の番号を出す（既存の pause と同じ）。`FollowStatus` が来ない停止中でも、途絶として abort しない。
- **PAUSE と resume**: 行動の PAUSE は既存の pause と同じ PAUSED で、既存の `/lightnav/mission/resume` で次の点へ進む（着いた点は到達済みで、今の位置から残りを計画し直す）。待機中にも pause サービスを受け付ける。pause は待機を止めるだけで（PAUSED の間は待機の時間が進まない）、resume で残りの秒数を待ってから次の点へ進む（最後の点なら、残りを待ってから完了する）。最後の点の PAUSE は resume で完了する。
- **止まる点で経路が終わる**: 止まる点（PASS 以外の行動の点。最後の点は必ず）までを 1 区間として PlanPath に渡す。controller の減速は経路の終わりにしか効かないので、止まる点を通り過ぎた先まで一続きに計画せず、最後の点と同じ動き（減速して経路の終わりに着く）にする。止まる点には最後の点と同じ到達判定（距離だけ。`arrival_radius_m` が 0 なら `final_arrival_radius_m`）を使う。行動が済んだら、今の位置から次の止まる点（または最後の点）までを計画し直す。全点が PASS の goal は 1 区間で、従来と同じ。
- **向き合わせ**（`align_heading`）: 点に着いて止まったら、mission は `PathWithId.is_turn_in_place = true` の経路（今の位置に 1 点、姿勢の向きが `heading_rad`）を出して `ALIGNING` に入る。controller は経路を追わず、並進 0・角速度だけ（`min(w_rotate, w_max)`、近い向きの方）でその場で回り、許容（controller の `align_heading_tolerance_rad`、既定 0.1 rad）内で止まって、その path_id の `FollowStatus` を `AT_PATH_END` にする。**合ったかどうかの判定は controller の 1 か所だけ**で、mission はその `AT_PATH_END` を受けたら向き合わせの指示を止め（停止経路）、次の行動（`WAIT` / `PAUSE` / 次の区間の計画。最後の点なら完了）へ進む。すでに合っていれば回らずにすぐ進む。
  - **時間切れは無い**（ユーザー決定 2026-12-03）。向きが合うまで回り続ける。障害物で controller・safety_gate が止めていても、勝手に次へ進まず、abort も PAUSED にもしない。その間は feedback の `state` が `ALIGNING` のまま、`follow_state` に controller の状態（`BLOCKED` など）が出る。controller の状態が変わったときに、mission がログに理由を出す。
  - pause・cancel・新しい goal ではただちに止まる（mission が新しい path_id の経路を出すので、controller の回転は置き換わる）。向き合わせ中の pause → resume は、向き合わせを飛ばさず、もう一度回る指示を出して `ALIGNING` に戻る。
  - 回る速さは controller の `w_rotate` を `w_max` で切った値で、safety_gate の上限（`w_max_ceiling`）が最後に効く。controller は stop zone が占有されている間は自分でも止める（`BLOCKED`。既存のその場旋回は controller では stop zone を見ず safety_gate に任せている）。

### 手動区間（`ARRIVAL_MANUAL`、Issue #108 PR 3）

その点から先をパッドで手で動かし、ボタンで次の点から自律に戻る区間です（ユーザー決定 2026-12-03: 戻すボタンはパッドの X）。

1. MANUAL の点に着いたら（止まる点なので、経路はその点で終わり、減速して着く）mission は停止経路（poses が空）を出して `MANUAL` に入る。向き合わせ（`align_heading`）があれば、回り終えてから入る。
2. `MANUAL` の間、mission は**経路を出さない**。nav の `/cmd_vel` は 0 のままで、safety_gate も動いたまま。人がパッドの A（デッドマン）を押して手で動かす（teleop が twist_mux の優先度 100 で nav の 10 に勝つ。どちらもタイムアウト 0.5 s）。FollowStatus の途絶を見張らず（abort しない）、到達判定もしない（手で次の点の近くを通っても進めない）。大きな補正での再計画もしない。
3. **自動に戻す**: `/lightnav/mission/resume_manual`（`std_srvs/Trigger`）。パッドの X（下の `gamepad_mission_buttons`）がこれを呼ぶ。受け付けると、今の位置から次の点（次の止まる点まで）を計画し直して走り出す。`MANUAL` の間は既存の `/lightnav/mission/resume`（ビューアの再開）も同じ検査で手動区間を抜ける（Issue #108 決定 2 の仮の決定「ビューアの再開でも戻せる」）。
4. **断る**（`success=false`、`message` に理由。mission のログにも出す）: `MANUAL` でない（`PAUSED` を含む。X は PAUSED からは再開しない）、自己位置の状態が `LOST`・`INPUT_STALE`・`INITIALIZING`・未受信、姿勢（`/lightnav/pose`）が `pose_timeout_s` より古い。`localization_status_topic` が空の設定では、状態は見ずに姿勢だけを見る。
5. **最後の点の MANUAL**: `resume_manual` で計画せずに goal が成功で終わる（次の点が無いので、自己位置は問わない）。

- feedback: `state = "MANUAL"`、`current_waypoint_index` は抜けたら向かう次の点（最後の点なら waypoint の数）、`distance_to_waypoint_m` はその点までの距離（最後の点なら 0）。
- `MANUAL` の pause は断る（`success=false`。止まっていて経路を出していないため。理由に resume_manual と cancel を書く）。ただし `resume_manual`（または resume）を受け付けて、まだ抜けていない（次の tick を待っている）ときは、その要求を取り消して `success=true` を返し、手動区間のまま止まる（X の直後の Y が効く）。要求の確認・取り消し・抜ける遷移は同じ lock の中で行い、取り消したのに走り出すことはない。cancel は停止経路を出して `CANCELED`、新しい goal は preempt、deactivate は停止経路を出して `IDLE`（どれも他の状態と同じ）。
- 着いた直後（手動区間に入る前の 1 tick）に pause が届いたときは、resume で手動区間に入り直す（手動区間を飛ばさない）。
- 受け付けた要求は、goal の受理・終了・deactivate・次の手動区間に入る瞬間に捨てる（前の要求で、次の MANUAL の点に着いた瞬間に勝手に自動へ戻らない）。

waypoint の YAML（`send_waypoints` が読み、`record_waypoints`・`gamepad_waypoints`・`refine_waypoints` が書き直しても残す）の各点に、省略可の欄を書ける。

```yaml
waypoints:
- {x: 0.0, y: 0.0}                                   # 既定: 中間点は PASS
- {x: 10.0, y: 0.0, arrival_radius_m: 0.3, arrival_action: wait, wait_s: 5.0}
- {x: 10.0, y: 5.0, arrival_action: stop}
- {x: 20.0, y: 5.0, arrival_action: pause}
- {x: 25.0, y: 5.0, arrival_action: manual}         # ここから手で動かし、X で次の点へ
- {x: 30.0, y: 5.0}                                  # 最後の PASS は STOP
```

`arrival_action` は `pass` / `stop` / `wait` / `pause` / `manual`（大文字小文字は問わない）か 0..4。`align_heading: true` のときは `heading_rad` が必要。契約に合わない値は読み込み時に `YAML 不正` で止まる。`profile` は読めるが、`send_waypoints` は送る前に止める（MANUAL は送れる）。`record_waypoints`・`gamepad_waypoints` は新しい欄を書かない（既定 = 従来の動き）。

## mapping の走行から waypoint を作る（`trajectory_to_waypoints`）

mapping（`lightnav_localization` の `mode: mapping`）が保存する `trajectory.csv` を間引いて、`send_waypoints` が読める
`waypoints.yaml` を書きます（Issue #86）。mapping の手動走行がそのままティーチ走行になり、`record_waypoints` と
`refine_waypoints` を別に走らせる必要がありません。ROS には依存しません。

```
ros2 run lightnav_mission trajectory_to_waypoints <trajectory.csv> [--spacing-m 2.0] [--output waypoints.yaml] [--overwrite]
```

- 間引きは `record_waypoints` と同じ規則です。最初の点は必ず使い、前に使った点から `--spacing-m` 以上離れるたびに使い、最後の点（停止位置）は必ず使います。`trajectory.csv` の行はキーフレームごと（既定で約 1 m または 1 秒）なので、点の間隔は `--spacing-m` より少し長くなります。
- 出力は `frame_id: map`、`recorded_with: trajectory`、`source_trajectory`（入力のパス）と、各点の `x`・`y`・`yaw`・`stamp` です。座標は、その `trajectory.csv` と一緒に保存された地図のものです。mapping をやり直したら、waypoint も作り直してください。
- 出力が既にあると書かずに終わります（上書きは `--overwrite`）。出力先が入力と同じファイルなら、`--overwrite` を付けても書きません。
- 終了コードは 0（書き出した）か 1（入力不正: 読めない、列が無い、データ行が無い、非有限値、引数の誤り、出力の問題）です。
- 走った軌跡をそのまま使うので、切り返しや後退をした場所も waypoint になります。走らせる前に中身を確かめてください。

## ゲームパッドで waypoint を登録・取り消しする（`gamepad_waypoints`）

走りながらパッドのボタンで、今いる場所を waypoint として登録し、直前の登録を取り消します（Issue #109）。
`send_waypoints` がそのまま読める YAML を、押すたびに書き直します。ノードは `/cmd_vel` も mission の action も使いません
（publisher は Path と `/diagnostics` だけ）。自律走行の途中に押しても、走っている mission は変わりません。

```
ros2 launch lightnav_mission gamepad_waypoints.launch.py output_directory:=/data/waypoints
# 前のファイルに追記するとき: resume_file:=/data/waypoints/gamepad_<...>.yaml を足す（`none` = 新しいファイル。省略と同じ）
```

launch の引数 `output_directory`（既定 `/data/waypoints`）と `resume_file`（既定は `none` = 新しいファイル）は、ノードの同名のパラメータに渡ります（`none` と空文字は渡さず、ノードの既定の空文字になります。`resume_file:=` のように値を空にして書くと、`ros2 launch` 自身が「malformed launch argument」で止まるため、空文字ではなく `none` を使います）。
ロボットでは compose の別サービス `gamepad-waypoints` で、この launch を起動します（docker/README.md）。compose の全サービスは `ros2 launch` で起動する決まり（CI が検査）なので、`ros2 run` や実行ファイルの直接起動にはしません。
`ros2 run` は自分のプロセスで SIGINT を無視するため、`docker compose stop`（SIGINT）がノードに届きません。launch は SIGINT をノードに渡すので、ノードは終了コード 0 で止まります。

| 入力 | 動き |
|---|---|
| ボタン 5（RB） | 押した瞬間に 1 回、`/lightnav/localization/odom` の今の位置・向き・stamp・位置の標準偏差を 1 点追加して保存 |
| ボタン 4（LB） | 押した瞬間に 1 回、直前の 1 点を消して保存（0 点まで戻せる） |
| 押しっぱなし・起動時に押していたボタン | 反応しない（離して押し直すまで）。2 つ同時に押すと、どちらも実行しない |

- 位置は `pose_adapter` の `/lightnav/pose` ではなく、localization の `/lightnav/localization/odom`（`nav_msgs/Odometry`、frame `map`）から直接取ります。GNSS なしの mapping では、約 100 m 走ると位置の分散が `pose_adapter` の上限（4 m²）を超えて `/lightnav/pose` が止まるためです。`nav`（`pose_adapter`・safety_gate）を起動しなくても、`localization` と drivers（`/joy`）だけで登録できます。位置の共分散が大きくても登録は拒みません。標準偏差（x・y の大きい方）を各点の `position_std_m` に残すので、あとで使う側が判断できます。odom の姿勢は車体（body）の位置で、`pose_adapter` の `body_to_base_xyz_rpy` による補正はしません（既定は恒等）。
- 押すたびに、一時ファイルに書いて `fsync` し、`os.replace` して、ディレクトリも `fsync` します。電源を切っても、直前の内容か新しい内容のどちらかが残り、空や半端なファイルにはなりません（電源断のときは直前の 1 回の登録が残らないことがあります）。書けなかったときは、メモリの点を変えず、`/diagnostics` を ERROR にし、次に保存できるまで ERROR のままにします（拒否や取り消しの断りで WARN に下がりません）。置き換えの後でディレクトリの `fsync` だけが失敗したときは、ファイルは新しい内容なのでメモリも合わせ、`/diagnostics` を WARN（確定を確かめられていない）にします。同じ `fsync` を `record_waypoints`・`trajectory_to_waypoints`・`refine_waypoints` の書き出しも使い、確定を確かめられなかったときは stderr に知らせて終了コードは変えません。
- ファイルは `<output_directory>/gamepad_<UTC の日時>.yaml`。**起動のときに `O_EXCL` で空のファイル（0 点）を作って名前を押さえる**ので、同じ秒に 2 つ起動しても同じファイルを書き合いません（`_2` を足した別の名前になります）。`send_waypoints` は 0 点のファイルを拒みます。
- 出力は `frame_id: map`、`recorded_with: gamepad`、各点の `x`・`y`・`yaw`・`stamp`。到達半径は書かない（0 = mission の既定）。**mapping の最中に取った点は、オンラインの推定値で、最適化前の座標です**（保存される地図は、バッチ最適化・ループ閉じ込みの後の結果なので、走行が長いほどずれます）。mapping の走行のあとで `save_map` した地図の `trajectory.csv` で、必ず `refine_waypoints` を通してください（点の `stamp` で軌跡を補間して座標を直します）。

  ```
  ros2 run lightnav_mission refine_waypoints /data/waypoints/gamepad_<...>.yaml /data/map/trajectory.csv --output waypoints.yaml
  ```

  補正が `--max-correction-m`（既定 2.0 m）を超えた点は `flagged: large_correction`（座標は直さず `correction_m` を付ける）、`stamp` が軌跡の範囲外・間隔が広い点は `flagged: no_trajectory` になり、終了コードは 2 です。flagged の点は、地図の上で位置を確かめて、消すか登録し直してから使ってください。`TRACKING` で（地図の座標系のまま）取った点は、この補正は要りません。
- 起動し直すと新しいファイルになります。前のファイルの続きに登録したいときは `resume_file` に前のファイルを渡します（点を読み込んで、その後ろに追記します。0 点のファイルも渡せます）。渡さずに起動し直したときは、2 つのファイルの `waypoints:` を手で 1 つにつなぎます（先に走った方を前に）。
- 登録できるのは、姿勢と自己位置の状態が新しく届いていて、状態が `allowed_states` に入っているときだけです。入らなかったときは、理由（状態・mode を含む）をログと `/diagnostics` に出します。取り消しは状態を問いません（0 点のときだけ断ります）。
- 通知: ログ、`/lightnav/gamepad_waypoints`（`nav_msgs/Path`、frame `map`、reliable + transient_local。登録済みの全点）、`/diagnostics` の `gamepad_waypoints: recorder`（1 Hz と押すたびに。OK = 登録できる、WARN = 今は登録できない・別の同名ノードが動いている、ERROR = 保存できない。値に `file`・`waypoint_count`・`localization`・`last_event` = `started` / `registered` / `undone` / `rejected` / `write_failed`・`last_event_detail`・`other_nodes`）。F310 は振動しないので、屋外ではビューアの「状態」タブを手元で開いておくか、ログを見てください。
- `resume_file` は `gamepad_*.yaml`（このノードが作ったファイル）専用です。書き直すときに、トップレベルの付加情報（`source_trajectory` など）は `recorded_with: gamepad` だけに置き換わります（各点の `flagged`・`correction_m` は残ります）。動いている別のノードのファイルを渡すと、2 つが書き合います。起動し直した直後に取り消すと、前回の起動で取った最後の点が消えます。
- ファイルは最初 0644 で作りますが、押すたびの置き換えで 0600 になります（全コンテナが同じ uid で動く前提）。
- 同じ名前のノードを 2 つ起動すると、同じ `/joy` を両方が読み、1 回押すと両方が登録します。2 つ目が動いていると、`/diagnostics` が WARN（`other_nodes`）になります。
- 取り消しは、もう `send_waypoints` で送った後の mission には効きません（走行中の mission は、送ったときの点で走り続けます）。
- `SIGKILL` で止めると `<output_directory>/*.tmp` が残ることがあります。害はないので消して構いません。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `register_button` / `undo_button` | 5 / 4 | 登録 / 取り消しのボタン番号 |
| `reserved_buttons` | `[0, 6, 7]` | 既存の操作が使う番号（A = デッドマン、Back、Start）。上の 2 つがここと重なると起動しない。tsukuchalle_drivers の `teleop_twist_joy.yaml`・`diff_drive.yaml` の値の写しで、ずれは自動では見つからない |
| `allowed_states` | `[TRACKING, ODOM_ONLY, GPS_ONLY]` | 登録してよい自己位置の状態。`LOST`・`INPUT_STALE`・`INITIALIZING` は既定で登録しない。地図作り（mapping）の最中は `ODOM_ONLY` なので、既定で登録できる。屋内・nognss の localization で `TRACKING` だけに絞るなら `[TRACKING]` |
| `pose_timeout_s` / `status_timeout_s` | 0.5 / 2.0 | odom・自己位置の状態がこの秒数より古いと登録しない（状態は既定 2 Hz で出る） |
| `output_directory` | `/data/waypoints` | 保存先（無ければ作る） |
| `resume_file` | `""` | 空でなければ、新しいファイルを作らずこのファイルを読んで追記する（無い・読めないと起動しない） |
| `joy_topic` / `odometry_topic` / `localization_status_topic` / `path_topic` | `/joy` / `/lightnav/localization/odom` / `/lightnav/localization/status` / `/lightnav/gamepad_waypoints` | トピック名 |

パラメータは起動時だけ指定できます（実行中は変えられません）。起動時に、番号の重なり・未知の状態名・負や非有限の秒数・
無い `resume_file` を見つけると、何も作らずに終了コード 1 で止まります。

## パッドの Y で一時停止・X で手動区間から戻す（`gamepad_mission_buttons`）

パッドのボタンで mission を一時停止し、手動区間から自動に戻します（Issue #108、ユーザー決定 2026-12-03）。
ボタンを押した瞬間に mission のサービスを呼ぶだけで、受け付けるかどうかは mission が決めます。ノードは `/cmd_vel` も mission の action も使いません
（client は pause と resume_manual の 2 つ、publisher は `/diagnostics` だけ）。

```
ros2 launch lightnav_mission gamepad_mission_buttons.launch.py
```

ロボットでは compose の別サービス `gamepad-mission-buttons` で、この launch を起動します（docker/README.md）。launch の引数はありません。

| 入力 | 動き |
|---|---|
| ボタン 3（Y） | 押した瞬間に 1 回、`/lightnav/mission/pause` を呼ぶ。X の状態に関係なく呼ぶ（X と同時に押しても、X を押したままでも）。mission は `FOLLOWING`・`PLANNING`・`ALIGNING`・`WAITING`（と `PAUSED` の念押し）で受け付ける。`MANUAL` では、X を受け付けてまだ抜けていなければ X を取り消し、そうでなければ断る。`IDLE` では断る |
| ボタン 2（X） | 押した瞬間に 1 回、`/lightnav/mission/resume_manual` を呼ぶ。`MANUAL` のときだけ受け付けられ、ロボットが次の点へ**自分で走り出す**。`PAUSED` からは再開しない（PAUSED からの再開はビューアの resume。走り出す操作をパッドの 1 ボタンにしない。統括の仮の決定） |
| 押しっぱなし（joy_node の autorepeat 20 Hz）・起動時に押していたボタン | 反応しない（離して押し直すまで）。最初の 1 通は基準にするだけ |
| Y と X を同時に押す、X を押したまま Y を押す | pause だけを呼ぶ（Y は操作者の一時停止なので捨てない） |
| Y を押したまま X を押す | どちらも呼ばない（走り出す X を実行しない。`ignored` として知らせる） |

- サービスが見えない（mission が動いていない）ときは呼ばずに知らせます。前に押した分の応答を待っている間に同じボタンを押しても、もう一度は呼びません。応答が `response_timeout_s` 以内に来なければ「受け付けられたかは分からない」と知らせます（遅れて来た応答は使いません）。
- 通知: ログと `/diagnostics` の `gamepad_mission_buttons: buttons`（1 Hz と押すたびに。OK = 使える、WARN = サービスが見えない・直前の押下が断られた・応答が来ない・無視した（Y を押したままの X、応答待ち中の再押下）・ボタン番号が `/joy` の配列に届かない）。値に `pause_button`・`resume_manual_button`・`last_event` = `started` / `requested` / `accepted` / `refused` / `unavailable` / `timed_out` / `ignored`・`last_button`・`last_event_detail`（mission が断った理由を含む）。F310 は振動しないので、ビューアの「状態」タブかログで結果を確かめてください。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `pause_button` / `resume_manual_button` | 3 / 2 | Y / X のボタン番号 |
| `reserved_buttons` | `[0, 4, 5, 6, 7]` | 既存の操作が使う番号（A = デッドマン、LB・RB = `gamepad_waypoints`、Back、Start）。上の 2 つがここと重なると起動しない。tsukuchalle_drivers の設定と `gamepad_waypoints` の既定の写しで、ずれは自動では見つからない |
| `pause_service` / `resume_manual_service` | `/lightnav/mission/pause` / `/lightnav/mission/resume_manual` | 呼ぶサービス |
| `response_timeout_s` | 2.0 | 応答を待つ秒数（正の有限値） |
| `joy_topic` | `/joy` | トピック名 |

パラメータは起動時だけ指定できます（read_only）。番号の重なり・負の番号・不正な秒数を見つけると、終了コード 1 で止まります。
