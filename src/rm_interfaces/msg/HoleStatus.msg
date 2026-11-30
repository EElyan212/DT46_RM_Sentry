std_msgs/Header header

bool enabled                # 过洞检测是否启用；矩形参数非法或配置关闭时为 false
bool path_valid             # 是否收到新鲜的全局路径 /plan
bool path_intersects        # 当前全局路径是否经过洞矩形（在洞内时恒为 true）
bool inside                 # 是否在隧洞内（已按 inside_debounce_time 去抖）
int8 entry_y_sign           # 全局路径第一次进入洞矩形时的 y 方向：+1 / -1 / 0
