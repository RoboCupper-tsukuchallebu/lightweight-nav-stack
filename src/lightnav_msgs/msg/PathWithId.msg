std_msgs/Header header           # frame_id = global_frame
uint32 session_id                # mission 起動ごとに乱数で生成（0 は無効）
uint32 path_id                   # 0 は「経路なし」。goal ごと・再計画ごとに +1
nav_msgs/Path path               # poses が空 = 停止指示
uint32[] waypoint_indices        # 各 waypoint に対応する poses のインデックス
bool is_turn_in_place            # true: controller は経路を追わず、path.poses.back() の向き（orientation の yaw）へその場で回って止まる（Issue #108。poses が空なら無視）
