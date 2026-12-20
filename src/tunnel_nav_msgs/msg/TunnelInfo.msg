# One traversable bore of the field, as measured on the occupancy map.
string id  # 隧道标识
string name  # 名称
geometry_msgs/Point mouth_a      # entry point on the bore axis  # 第一端开口中心
geometry_msgs/Point mouth_b      # exit point on the bore axis  # 第二端开口中心
float32 length                   # m, mouth_a -> mouth_b  # 长度（米）
float32 width                    # m, free width between the walls  # 通道净宽（米）
float32 clearance                # m, free height under the roof (0 = open sky)  # 顶部净空（米）
float32 fold_angle               # rad, gimbal fold command needed to fit  # 通行姿态角（弧度）
float32 speed_limit              # m/s, planned speed inside the bore  # 速度上限
