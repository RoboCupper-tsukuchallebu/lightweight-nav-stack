float64 x
float64 y
float64 arrival_radius_m        # 0 のとき mission の default_arrival_radius_m

# 以降の欄は省略可。既定（すべて 0 / 空 / false）は従来の動き: 中間点は PASS、最後の点は STOP（Issue #108）。
string profile                  # この点に向かう区間の設定名。"" = 既定。空でない値は未対応で、送信時に拒否する（PR 2 で対応）

uint8 ARRIVAL_PASS=0            # 通過: 止まらず、減速もしないで次の区間へ。最後の点では STOP に読み替える
uint8 ARRIVAL_STOP=1            # 止まる: 速度 0 で到着とし、すぐ次へ
uint8 ARRIVAL_WAIT=2            # 待機: 止まって wait_s 秒待ってから次へ
uint8 ARRIVAL_PAUSE=3           # 一時停止: 止まって PAUSED。resume で次へ
uint8 ARRIVAL_MANUAL=4          # 手動区間: 止まって MANUAL（経路を出さず、パッドの手動に任せる）。resume_manual で今の位置から次の点へ。最後の点なら完了
uint8 arrival_action            # 着いたときの行動。未知の値は送信時に拒否する

float32 wait_s                  # ARRIVAL_WAIT の待ち秒数。0 以上 600 以下
bool align_heading              # 着いたあと heading_rad に向き合ってから次へ（controller がその場で回る。向きが合うまで回り続け、時間切れは無い）。ARRIVAL_PASS とは両立せず、送信時に拒否する
float32 heading_rad             # map 座標系の向き（align_heading が true のときだけ使う）
