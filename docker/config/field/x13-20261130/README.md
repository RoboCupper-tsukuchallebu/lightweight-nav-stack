# X13 の実機設定の記録（2026-11-30、屋外）

2026-11-30 に X13 で屋外の地図作り（mapping）と waypoint の自律走行をしたときの、**X13 ローカルの設定の写し**。
記録のために置くもので、`docker/config/robot.yaml`（既定の設定）は変えていない。ここに書いた変更を既定に入れるかは、
それぞれ Issue / PR で決める。

## ファイル

| ファイル | X13 での場所 | 中身 |
|---|---|---|
| `robot.yaml` | `~/lightnav/config/robot.yaml` | PR #98（屋外の GNSS 設定）を元に、下の変更を足したもの |
| `localization_outdoor_nognss.yaml` | `~/lightnav/config/` | `robot.yaml` から GNSS だけ外したもの（`gps_topic: /lightnav/gnss_disabled`、`allow_mapping_without_gps: true`）。自律走行の位置推定に使った |
| `compose.override.yaml` | `~/lightnav/compose.override.yaml` | `gnss_merge` サービス（下）と、`localization_outdoor_nognss.yaml` のマウントを足したもの。`gamepad-mission-buttons` への DDS profile のマウントは 2026-12-03 に足した（PR #135。11/30 の X13 には無い。X13 で Y・X を使う前に、X13 の写しにも足す） |
| `gnss_merge_relay.py` | `~/lightnav/config/gnss_merge_relay.py` | `/rtk/fix_all`（Float / Fix）がある間は RTK、3 秒途切れたら `/fix_all`（単独）を `/gnss/merged` に出す中継 |

## robot.yaml の X13 ローカルの変更（2026-11-30）

GNSS（地図作り）:
- `gps_topic: /gnss/merged`、`gps_std_m_by_status: [15.0, 1.0, 0.3]`、`gps_altitude_sigma_floor_m: 100.0`、
  `init_gps_max_std_m: 20.0`。11/29 の rosbag の再生で、GNSS の位置といちばん合った組み合わせ。
- `wheel_yaw_slip_threshold_rad: 0.05`（ユーザーの指示。車輪と LiDAR の向きが食い違ったら車輪の向きを信用しない）。
- 実機では、Float の位置が推定から約 3 m 離れた時点で、そのあとの GNSS をすべて捨て続けた（`is_gps_conflict`、ODOM_ONLY）。
  GNSS ゲートが、GNSS なしで走った距離による不確かさの増え方（`drift_rate`）を使っていないため（`localizer.cpp` の
  649 行と 674 行）。直すのは別の作業。

障害物の判定（`obstacle_monitor`）:
- `memory_frame: map`（既定 `odom`）。車輪の odom はその場旋回で滑り、後ろの人が車体を囲む輪として記憶され、
  BLOCKED → その場旋回 → STUCK になった。
- `memory_max_age_s: 5.0`、`blind_radius_m: 0.0`。
- `memory_max_range_m: 0.1`（既定 10 m）。記憶を実質的に使わない。車体から約 1.1 m 以内は LiDAR から地面が見えず、
  記憶が消えないため（README「障害物の記憶」）。記憶の期限切れを入れる修正は別の作業。

この設定で、地図作りのあとの位置推定（GNSS なし）と waypoint の走行（5 点、往復約 74 m）が 2 回とも全点到達した。

## 起動の注意（この日に見たこと）

- `nav` を起動し直したとき、1 回だけ `controller_node` が inactive のまま残った。`ros2 lifecycle set /controller_node activate` で動いた。
- GNSS なしの位置推定は、`set_initial_pose` に地図の中の高さ（`trajectory.csv` の z）を入れないと、向きの照合が合わなかった（inlier 0）。
