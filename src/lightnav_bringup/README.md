# lightnav_bringup

ロボット（Docker の `nav` サービス）で lightnav のノードを起動する launch と、lifecycle を通す起動役 `lifecycle_supervisor` のパッケージ。

```
ros2 launch lightnav_bringup robot.launch.py [safety_gate:=true|false] [robot_config:=/config/robot.yaml] [robot_local_config:=/config/robot.local.yaml]
```

起動するノードは 6 つで、すべて lifecycle ノード。launch がノードを起動し、起動役 `lifecycle_supervisor`（launch が一緒に起動する 7 つ目のプロセス）が `configure` → `activate` を通す。

| ノード名 | パッケージ |
|---|---|
| `obstacle_monitor` | `lightnav_obstacle_monitor` |
| `pose_adapter_node` | `lightnav_pose_adapter` |
| `planner_node` | `lightnav_planner` |
| `lightnav_mission` | `lightnav_mission` |
| `controller_node` | `lightnav_controller` |
| `safety_gate_node` | `lightnav_safety_gate`（`safety_gate:=true` のときだけ） |

- `safety_gate`（既定 `true`）: `/cmd_vel` に書くのは `safety_gate_node` だけ。`false` にするとこのノードを起動しない（`/cmd_vel` の publisher が無い）。パッドで操縦して `record_waypoints` を使うティーチ走行専用で、この状態で `send_waypoints` をしない。`true` / `false` 以外の値は起動を拒否する。
- `robot_config`: ノードのパラメータ。トップレベルのキーはノード名。既定は `/config/robot.yaml`（compose が `docker/config/robot.yaml` をマウントする）。ファイルが無ければ起動しない。速度上限などの値は `docker/config/robot.yaml` に置く（`safety_gate_node` の `v_max_ceiling` / `w_max_ceiling` もここ。変えるのは PR だけで、`robot.local.yaml` には書けない）。
- `robot_local_config`: 現地で調整した値（ビューアが書く。既定は `/config/robot.local.yaml`）。`robot_config` のあとに重ねて渡すので、同じパラメータは robot.local.yaml が勝つ。ファイルが無い・空・コメントだけのときは何もせず、今までと同じに起動する。重ねてよいノードは `obstacle_monitor`・`controller_node`・`lightnav_mission`（viewer #28 の許可リスト）と `localization_node` だけで、`localization.launch.py` と同じ一覧（1 つのファイルが両方の launch に読まれ、ノードは自分以外の節を無視する。ユーザー確認待ち）。`safety_gate_node`・`pose_adapter_node`・`planner_node`・`/**` などのワイルドカード・名前空間つきの名前・ほかのノードがあると、ファイルのパスとノード名を示して起動を止める。形（トップレベルが mapping、各ノードに空でない `ros__parameters` の mapping、値は有限のスカラーか同じ型の配列。`y`・`n`・`yes`・`inf`・`nan`・`1e3` のように rcl が bool や数として読みうる**文字列**は、引用符付きでも拒否する。PyYAML と rcl で読み方が違うため）が外れたとき・YAML として壊れているとき・読めないときも止める。launch は一度だけ読んで検査し、検査したバイト列の一時コピーを全ノードに渡す（読み直しの競合を避ける）。適用した sha256 と `node.parameter` の一覧を INFO で出す。compose が `config/` ディレクトリごと読み取り専用でマウントする（`docker/README.md`）。
- 止めるとき: `ros2 lifecycle set /safety_gate_node deactivate`（Twist 0）→ コンテナを止める。

## 起動役 `lifecycle_supervisor`

launch の `OnStateTransition`（`transition_event` を待って activate を送る）は使わない。`transition_event` は reliable・volatile のトピックで、launch の購読が相手とつながる前に流れたメッセージは再送されない。`change_state` サービスが見えても購読がつながったとは限らないので、configure は成功したのに「inactive に入った」知らせを launch が受け取れず、ノードが `inactive` のまま残ることがあった（Issue #82。実機で controller_node と planner_node が `inactive [2]` で残った）。

起動役はイベントに頼らず、状態を読んで足りない遷移だけを送る。

1. ノードを `NAV_NODES` の順（`safety_gate_node` は最後）に 1 つずつ処理する。ノードごとにサービスクライアントを 1 回だけ作り、使い回す。
2. 1 回の試行は `get_state` で状態を読み、状態に応じて 1 つだけ遷移を送る。
   - `unconfigured`: `configure` を送る
   - `inactive`: `activate` を送る
   - `active`: そのノードは完了
   - `get_state` が答えない・遷移の途中（configuring など）: 何も送らず待つ
   - `finalized`: 回復できないので、すぐ失敗にする
3. 遷移が通ったときはすぐ次の試行に進み、進まなかったときだけ `retry_interval_seconds` 待つ。`change_state` の応答は信用せず、次の試行で必ず状態を読み直す。
4. `max_attempts` 回で active にならなければ、そのノードを失敗として記録し、残りのノードの処理を続ける。1 つのノードの失敗で他を止めない（`safety_gate_node` は前のノードが失敗しても処理される）。
5. 全部が終わったら終了する（ノード自体は動き続ける）。

**起動役は 1 回で終わり、その後は見張らない。** 以前の launch は `inactive` に入るたびに activate を送り直していたので、`ros2 lifecycle set /safety_gate_node deactivate` で止めた gate が active に戻りうる状態だった。今は起動役が終わった後に deactivate したノード（gate）は `inactive` のまま残る（安全側の挙動変更）。止めた後に動かすには、手で `activate` を送るか `nav` を再起動する。

| パラメータ | 既定 | 意味 |
|---|---|---|
| `node_names` | （必須） | 処理する順のノード名（ルート名前空間） |
| `max_attempts` | 15 | 1 ノードあたりの試行回数（`>= 1`） |
| `retry_interval_seconds` | 1.0 | 進まなかった試行の後の待ち（`> 0`） |
| `service_timeout_seconds` | 1.0 | サービスが現れるのを待つ時間と応答を待つ時間（呼び出しごと、`> 0`） |

サービスが現れないノード 1 つで、約 `max_attempts × (retry_interval_seconds + service_timeout_seconds)` = 30 秒かけて諦める。サービスは見えるが応答が遅いときは、1 回の試行で `get_state` と `change_state` が最大 `service_timeout_seconds` を 2 回ずつ（現れるのを待つ・応答を待つ）使うので、さらに延びる。

終了コードと見え方:

| 終了コード | 意味 | ログ |
|---|---|---|
| 0 | 全ノードが active | `lightnav_lifecycle_supervisor: all N nodes are active` |
| 1 | active にならないノードがある | ERROR `<ノード名>: not active after N attempts, last: <最後の状態>` と ERROR `nodes not active: ...` |
| 2 | パラメータが不正 | ERROR `invalid parameters: ...` |

失敗しても launch 全体は止まらない（他のノードは動く）。`ros2 launch` のログに `[ERROR] [lifecycle_supervisor-N]: process has died [pid ..., exit code 1, ...]` が出たら、ERROR の行のノードを `ros2 lifecycle get /<ノード名>` で確かめ、`ros2 lifecycle set /<ノード名> configure` / `activate` で手で進めるか、`nav` を再起動する。

## 試験

`test/` に次を置く（`pixi run test` / CI の `docker` ジョブで走る）。

- `test_lifecycle_bringup.py`: 状態機械の模擬ノードで、各状態からの遷移・リトライ・上限・順序・終了コードを確かめる（ROS 不要）。
- `test_lifecycle_supervisor.py`: プロセス内の本物の rclpy lifecycle ノードで確かめる。他の誰かが configure して `inactive` のまま残ったノードを active にする試験が、Issue #82 の回帰試験。遅れて起動するノードを待つ試験、起動役が終わった後に deactivate したノードが `inactive` のまま残る試験と、`run_supervisor` の終了コードの試験もある。
- `test_robot_launch_structure.py`: `robot.launch.py` が `OnStateTransition` などのイベントハンドラーを登録せず、起動役が 1 つ付き、`safety_gate_node` が最後になることを確かめる。
- `test_robot_launch_with_gate.py`: `safety_gate:=true`（既定）で 6 ノードが active になり、起動役が終了コード 0 で終わること、その後 deactivate した gate が `inactive` のまま残ることを launch_testing で確かめる。
- `test_robot_launch_without_gate.py`: `safety_gate:=false` で `safety_gate_node` が起動せず `/cmd_vel` の publisher が無いことを launch_testing で確かめる。`docker/config/robot.yaml` を読む。
- `test_robot_config_frames.py`: `docker/config/robot.yaml` の frame の整合。
- `test_robot_launch_local_overlay.py` と、重ねファイル（`robot.local.yaml`）の引数の構造試験（有る・無い・空・許可外のノード・形の誤り・壊れている・読み直しの競合）: 重ねた値が起動したノードに効くことを確かめる。
