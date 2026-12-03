# lightnav_bringup

ロボット（Docker の `nav` サービス）で lightnav のノードを起動する launch だけのパッケージ。

```
ros2 launch lightnav_bringup robot.launch.py [safety_gate:=true|false] [robot_config:=/config/robot.yaml] [robot_local_config:=/config/robot.local.yaml]
```

起動するノードは 6 つで、すべて lifecycle ノード。launch が起動後に `configure` → `activate` を自動で通す。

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

試験（`test/`）は `docker/config/robot.yaml` を読み、`safety_gate:=false` で `safety_gate_node` が起動せず `/cmd_vel` の publisher が無いことを launch_testing で確かめる。重ねファイルは、渡す引数の構造（有る・無い・空・許可外のノード・形の誤り・壊れている・読み直しの競合）と、重ねた値が起動したノードに効くこと（`test_robot_launch_local_overlay.py`）を確かめる。
