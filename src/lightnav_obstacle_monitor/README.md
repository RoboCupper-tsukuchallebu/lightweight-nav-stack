# lightnav_obstacle_monitor

3D LiDAR (`PointCloud2`) と任意の 2D LiDAR (`LaserScan`、`scan_topic` が空なら無効) から、
車体周りの局所グリッド `/lightnav/local_grid` と `/lightnav/obstacle_status` を出す lifecycle ノード。
仕様は Issue #1 の契約節が正。

- 3D: 点数が `min_points_per_cell` 以上で、セル内の z の最大 − 最小、または近傍との段差が `height_diff_threshold_m` を超えたセルを占有にする。段差は、中心間のユークリッド距離が `step_neighbor_radius_m` 以下の他セルのうち点数条件を満たすセルの最小 z を G とし、対象セルの最大 z − G で判定する。近傍がなければ段差判定では占有にしない。高い側だけを占有にする。既定値では 10 度の一様な坂や 10 cm の縁石は占有にしない。
- 2D: `scan_max_use_range_m` 以内の返りだけ占有。
- stop / slow zone は膨張前のセル数で判定し、`occupied_min_frames` 連続・`clear_hold_s` 保持でヒステリシスをかける。
- 入力途絶・TF 不在は `stale_sources` と `is_input_stale` に出し、10 Hz のウォッチドッグで status を出し続ける。2D LiDAR だけは `scan_required=false` で任意入力にできる（既定は `true`、下の「2D LiDAR の途絶の扱い」）。

## 点群の QoS

`points_topic` の購読は `points_qos_reliability` で選ぶ。深さ 5、volatile。`scan_topic`（`LaserScan`）は SensorDataQoS（best-effort）のまま。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `points_qos_reliability` | `reliable` | 点群購読の信頼性（`reliable` / `best_effort`）。それ以外の値は configure で拒否 |

1.5 MB の `/velodyne_points` を best-effort で受けると rmw_fastrtps の共有メモリ 512 KiB があふれてフレームが欠けるため、既定は reliable（tsukuchalle_drivers #19 が直れば best_effort に戻せる）。

## 2D LiDAR の途絶の扱い（`scan_required`）

`scan_topic` を指定したときに、2D LiDAR が途切れた場合の扱いを `scan_required` で選ぶ。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `scan_required` | `true` | `true`: scan が `scan_timeout_s` を超えて来ない・TF が無いと `stale_sources` に `scan`（または `tf:<frame>`）を入れ、`is_input_stale=true` にする（safety_gate と controller が止まる。従来どおり）。`false`: scan が使えない間は stale にせず、scan の占有を格子・zone に足さない（古いスキャンの点は使わない）。3D（`points`）だけで判定する。scan が戻れば自動でまた使う |

- `false` にしても 3D の扱いは変わらない。`points` の途絶・TF 不在は従来どおり stale にする。
- `ObstacleStatus` は契約（Issue #1）のため変えない。`false` のとき scan が使えない間、`is_input_stale` は立たないので、状態が変わったときだけ次のログを 1 回出す。
  - WARN `scan unavailable (<原因>): not marking the input stale because scan_required=false; deciding with points only`
  - INFO `scan recovered: using it again (scan_required=false)`
- 障害物の記憶（上記）は scan の占有も保存するので、scan が途切れても、記憶に入った scan 由来のセルは 3D が空きと観測するか車体から `memory_max_range_m` を超えるまで残る（止まる側）。
- `false` は安全側ではない（scan だけが見える障害物を見逃す）。実行時パラメータは、起動時が `true` なら `false` にできない（起動時が `false` の間は `true` と、起動時の値に戻すことだけできる）。
- `points_topic` が空（scan だけで運用）のときに `false` にすると、stale を出せる入力が無くなるので configure で拒否する。

## 3D 占有判定のパラメータ

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `height_diff_threshold_m` | 0.15 | セル内高低差と近傍段差の共通閾値（m、厳密に超えた場合） |
| `min_points_per_cell` | 2 | 対象セル・地面候補セルの最低点数 |
| `step_neighbor_radius_m` | 0.5 | 近傍探索の円の半径（m）。0 で段差判定を無効化。read_only。負・非有限値は lifecycle configure 時に拒否 |

## 処理時間の実測

合成点群（32 リング x 2160 方位 = 69,120 点、HDL-32E 相当、地面 + 円柱障害物）1 フレームについて、
TF 適用・投影・占有判定・膨張・zone 集計・`OccupancyGrid` 構築までの 200 回計測
（TF lookup・受信・publish を含まない純ロジック部分、`test_frame_processor`、Release ビルド）。
LiDAR 高さ 0.7 m、80×80 セル、`step_neighbor_radius_m = 0.5`。ctest の今回の出力:

```text
[ MEASURED ] points=69120 median_ms=1.11383 p99_ms=1.29408
```

| 環境 | 中央値 | p99 |
|---|---|---|
| Apple Silicon Mac (osx-arm64) | 1.11383 ms | 1.29408 ms |

目標（中央値 10 ms 未満、p99 20 ms 未満）を満たす。試験の失敗閾値は CI 向けに 100 ms。
ノード経由の受信から publish までの時間は `ObstacleStatus.processing_time_ms` に毎フレーム載る。

## 障害物の記憶

占有セルを `memory_frame`（既定 `odom`）に保存し、現在の車体座標へ戻して stop / slow zone、最近距離、local_grid に加える。再起動・再 configure で記憶は空になる。点群の地面高さ ±0.1 m に `min_points_per_cell` 個以上の点がある非占有セルだけを空きとみなし、センサーから `blind_radius_m` 未満では消さない。点がない方向や 2D スキャンだけでは空きと判断しない。`memory_max_age_s` は観測中のセルに残った古いキーの整理に使う。空きとして観測されたセルはその時点で消す。死角（`blind_radius_m` 未満）や測線のないセルは、最後に占有として見えてから `memory_unobserved_max_age_s` が経つと消す。占有として見え続けるセルは毎フレーム時刻が更新されるので消えない。消えた後に本当の障害物がまた見えれば、その時点で再び記録する。車体から `memory_max_range_m` を超えた記憶は削除する。世界座標のセル中心への丸めにより各軸で最大約半セルの位置誤差が生じる。TF の移動または回転が連続フレーム間の閾値を超えると全記憶を消す。TF が無い場合は入力を stale にし、グリッドを発行しない（`scan_required=false` のときの scan の TF・時刻の失敗は除く。その間 scan は使わないだけで stale にしない）。TF ジャンプは `obstacle_memory_reset` として一定時間 stale にする。サービス `~/clear_memory`（`std_srvs/Trigger`、configure から cleanup まで有効）は全記憶を消し、TF ジャンプと同じく `memory_reset_report_s` の間 `obstacle_memory_reset` で stale にする（消した直後に古い判定のまま走り出さず、新しいフレームで判定し直すため）。記憶用 TF はセンサー時刻で取得し、未来への外挿時は入力時刻より古く、`tf_max_age_s` 以内の最新 TF を使う。古い場合は stale とする。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `memory_frame` | `odom` | 固定座標の TF フレーム。実機の TF に合わせる |
| `blind_radius_m` | 0.6 | 空きとして消去しないセンサー周囲の水平半径 |
| `memory_max_age_s` | 30.0 | 観測中のセルに残った古いキーを整理する時間（秒） |
| `memory_unobserved_max_age_s` | 10.0 | 死角・測線のないセルを、最後に占有として見えてから消すまでの時間（秒）。正の有限値 |
| `memory_max_range_m` | 10.0 | 車体から記憶を保持する最大距離（m） |
| `tf_max_age_s` | 0.5 | 記憶用 TF と入力時刻の最大経過時間（秒） |
| `memory_reset_report_s` | 2.0 | TF ジャンプ後の stale 通知時間（秒） |
| `memory_jump_distance_m` | 1.0 | TF 移動の消去閾値（m） |
| `memory_jump_angle_rad` | 0.785 | TF 回転の消去閾値（rad） |

### `memory_unobserved_max_age_s` の既定値

この値は「見えない障害物の前で止まってから、記憶が消えて走り出せるようになるまでの時間」でもある。ドライバの min_range は 0.4 m（tsukuchalle_drivers PR #47、2026-12-03。前は 0.9 m でこの節は「0.9 m 以内には点が無く、止めた障害物はほぼ記憶だけで保たれる」を前提にしていた）。LiDAR から 0.4 m 以内の点、と、最下段の光線より下の地面の死角（約 1.1 m）の中にある低い障害物の点は無いので、`stop_zone_x_m: 0.5`（docker/config/robot.yaml）で止めた障害物のうちそういうものは記憶だけで保たれる。背の高い障害物（人を含む）が 0.4 m より遠くにあれば、上の光線が当たると考えられる（推定。実機では確かめていない）。期限が来れば記憶が消え、記憶だけで保たれていた障害物に向かって走り出し得る。

既定値 10.0 s は次の 2 つの間で決めた（2026-11-30）。この値は 2026-12-02 にユーザーが決め、2026-12-03 に明示して了承した（Issue #79 の 2026-12-03 のコメント、PR #105 の記録）。

- 下限: v_max 0.6 m/s（docker/config/robot.yaml、2026-12-02 から。前は 0.3）で地面の死角（約 1.1 m）を通り抜ける時間 `1.1 / 0.6 ≈ 1.8 s` の 2 倍以上（約 3.7 s。v_max 0.3 のときは 7.4 s）。走行中に横や前の死角へ入った障害物を、通り過ぎるまで覚えておく。
- 上限: controller の `stuck_timeout_s` 既定値 10.0 s。記憶の残りだけで経路がふさがれたとき（2026-11-30 の屋外試験。その場旋回で記憶がずれ、BLOCKED → STUCK になった）、STUCK の旋回が始まる頃（`stuck_timeout_s` + `stuck_rotate_after_s`）には消えている。

長くするほど安全側（実行時は増やす方向だけ変えられる）。以前の挙動（観測されるまで消さない）に近づけるには大きな値を設定する。

## 車体の箱

`body_box_enabled` が真のとき、`base_frame` での箱（境界を含む）の中にある 3D 点と 2D スキャンの点を、占有・地面のどちらの判定にも使わない（自車の点群対策）。既定は無効。箱を広げると本物の障害物を隠す方向に働き、保守方向を決められないので、すべて read_only。有効なのに各軸で min < max（有限値）でなければ configure で拒否する。

**LiDAR ドライバの `min_range` を下げたら、この箱を設定すること。** 今のドライバ（tsukuchalle_drivers）の `min_range` は 0.4 m（2026-12-03 に 0.9 m から下げた。PR #47）。実機の測定（PR #47）では、0.1 m で車体自身の点が全周に出て stop zone が埋まったままになり、0.5 m と 0.4 m では stop zone が空いた。ただし左側の塊（y +0.4〜0.6 m、z 0.4〜0.77 m）は 0.5 m でも 0.4 m でも残り、環境由来か車体由来かは未確定（PR #47 の残課題）。車体由来で stop zone を立てるようなら、`base_frame` 基準の車体寸法で `body_box_*` を robot.yaml に入れて有効にする。寸法は未定なので、既定は無効のままにしている。`min_range` を 0.4 m より下げるときも同じ。

| パラメータ | 既定値 | 意味 |
|---|---|---|
| `body_box_enabled` | false | 車体の箱で点を除くか |
| `body_box_min_x_m` / `body_box_max_x_m` | 0.0 / 0.0 | 箱の x の範囲（m、`base_frame`） |
| `body_box_min_y_m` / `body_box_max_y_m` | 0.0 / 0.0 | 箱の y の範囲（m、`base_frame`） |
| `body_box_min_z_m` / `body_box_max_z_m` | 0.0 / 0.0 | 箱の z の範囲（m、`base_frame`） |

## 既知の制限

水平な地面・水平搭載を仮定すると、LiDAR 高さ 0.66 m、下向き限界 −30.67° では、地面の点が得られる最短水平距離は `0.66 / tan(30.67°) ≈ 1.12 m`（LiDAR 直下から）となる。近傍段差判定は、半径内に点数条件を満たす地面セルがある場合だけ効く。半径 0.5 m では `0.66 / tan(30.67°) − 0.5 ≈ 0.62 m` より近い上面だけの障害物は、この段差判定では検出できない。これはセル中心と点位置の差を省いた概算であり、実際の境界はグリッドへの割り当てや遮蔽でも変わる。障害物の点自体がない場合も検出できず、近距離の死角は残る。地面の点が無い範囲を決めるのは下向き限界で、ドライバの `min_range`（0.4 m）ではない（1.12 m より近い地面には光線が当たらず、当たる地面は LiDAR から 0.66 m 以上離れていて 0.4 m より遠い）。記憶は一度も観測できなかった障害物や期限切れの障害物を検出できない。死角の中で止まったままの障害物は、`memory_unobserved_max_age_s` の後に忘れる（上の既定値の節）。`~/clear_memory` を呼ぶと、死角の中の本物の障害物も消える。車体の箱の中にある本物の障害物は見えない。

10° の一様な坂で、傾斜方向に中心間距離 0.5 m のセルの両端に点がある場合、高低差は最大 `(0.5 + 0.1) × tan(10°) ≈ 0.106 m`。閾値までの余裕は `0.15 − 0.106 ≈ 0.044 m`（約 4.4 cm）で、測距・姿勢の誤差はこの余裕を減らす。

近傍の最小 z を基準にするので、点数条件を満たす近傍セルの低い外れ値 1 点で半径内のセルが占有になり得る（止まる側の誤り）。

入力が途絶している間は `/lightnav/local_grid` を publish しない（controller の `grid_timeout_s` を発火させるため）。status だけを 10 Hz で出し続ける。

実行時パラメータは起動時の値を基準に安全側にのみ変更できます。変更は再起動後には残りません。停止ゾーン ⊂ 減速ゾーン ⊂ グリッドの制約を満たさない設定は configure 時にも拒否します。

## 実行時パラメータ

| パラメータ | 種類 | 保守方向 | 実行時に変更可 |
|---|---|---|---|
| `z_max_m` | safety | ↑ | はい |
| `scan_max_use_range_m` | safety | ↑ | はい |
| `inflation_radius_m` | safety | ↑ | はい |
| `stop_zone_x_m` | safety | ↑ | はい |
| `stop_zone_y_half_m` | safety | ↑ | はい |
| `slow_zone_x_m` | safety | ↑ | はい |
| `slow_zone_y_half_m` | safety | ↑ | はい |
| `clear_hold_s` | safety | ↑ | はい |
| `blind_radius_m` | safety | ↑ | はい |
| `memory_max_age_s` | safety | ↑ | はい |
| `memory_unobserved_max_age_s` | safety | ↑ | はい |
| `height_diff_threshold_m` | safety | ↓ | はい |
| `min_points_per_cell` | safety | ↓ | はい |
| `min_cell_count` | safety | ↓ | はい |
| `occupied_min_frames` | safety | ↓ | はい |
| `points_timeout_s` | safety | ↓ | はい |
| `scan_timeout_s` | safety | ↓ | はい |
| `tf_timeout_s` | safety | ↓ | はい |
| `scan_required` | safety | `true` | はい（`false` へは不可。起動時の値か `true` へのみ） |
| `step_neighbor_radius_m` | read_only | なし | いいえ |
| `grid_size_m` | read_only | なし | いいえ |
| `cell_size_m` | read_only | なし | いいえ |
| `grid_origin_x_m` | read_only | なし | いいえ |
| `grid_origin_y_m` | read_only | なし | いいえ |
| `points_topic` | read_only | なし | いいえ |
| `scan_topic` | read_only | なし | いいえ |
| `points_qos_reliability` | read_only | なし | いいえ |
| `base_frame` | read_only | なし | いいえ |
| `memory_frame` | read_only | なし | いいえ |
| `memory_max_range_m` | read_only | なし | いいえ |
| `tf_max_age_s` | read_only | なし | いいえ |
| `memory_reset_report_s` | read_only | なし | いいえ |
| `memory_jump_distance_m` | read_only | なし | いいえ |
| `memory_jump_angle_rad` | read_only | なし | いいえ |
| `body_box_enabled` | read_only | なし | いいえ |
| `body_box_min_x_m` / `body_box_max_x_m` | read_only | なし | いいえ |
| `body_box_min_y_m` / `body_box_max_y_m` | read_only | なし | いいえ |
| `body_box_min_z_m` / `body_box_max_z_m` | read_only | なし | いいえ |
| `watchdog_hz` | read_only | なし | いいえ |
| `use_sim_time` | read_only | なし | いいえ |

`tf_timeout_s` は現状 TF の取得処理では未使用のため、変更しても動作は変わりません。

構造パラメータの read_only 拒否は rclcpp が行うためノードの WARN は出ませんが、reason は返ります。
