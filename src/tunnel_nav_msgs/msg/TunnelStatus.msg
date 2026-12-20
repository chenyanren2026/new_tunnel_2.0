# What the tunnel navigation node is doing right now.
string tunnel_id  # 隧道标识
string state                  # IDLE / APPROACH / FOLDING / GATE / TRANSIT / EXIT / ABORTED  # 所处阶段
float32 progress              # 0..1 along the committed trajectory  # 进度
float32 remaining             # m left in the committed trajectory  # 剩余路程（米）
float32 lateral_error         # m, signed, + is left of the reference  # 有符号横向偏差（米）
float32 heading_error         # rad, signed  # 航向偏差（弧度）
float32 speed                 # m/s, reference speed of the committed trajectory  # 参考速度（米每秒）
float32 plan_ms               # ms spent on the last plan  # 最近规划耗时（毫秒）
float32 min_clearance         # m, footprint-to-wall distance of the last plan  # 最小间隙（米）
bool committed                # a trajectory is locked in  # 是否已锁定轨迹
string message                # human readable reason for the current state  # 可读的状态或原因
