# 电控回传的“过洞云台状态”，由 serial_node 解析串口帧后发布。
#
# 话题：/hole/gimbal_state
#
# 关系说明：
#   - cliss_mode 是过洞节点下发的“请求”（0=入洞姿态，1=出洞/正常姿态）；
#   - 本消息 state 是电控回传的“实际状态”。
#   过洞节点必须等到“实际状态 == 请求值”才继续流程：
#     入洞：下发 cliss_mode=0，必须等到 state=0 才允许使能 axis_align；
#     出洞：下发 cliss_mode=1，必须等到 state=1 才算过洞完成。
#
# 注意：当前串口协议还没有该字段，serial_node 暂时不会发布本消息。
#       此时过洞节点会按 gimbal_state_timeout 超时处理（gimbal_state=-1）。
#       协议确定后，只需在 serial_node 的接收解析中补上 state 并调用发布即可。

std_msgs/Header header

# 本帧云台状态是否有效。串口未接入或解析失败时为 false。
bool valid

# 云台实际状态：
#   0 = 已到入洞姿态（对应 cliss_mode=0）
#   1 = 已到出洞/正常姿态（对应 cliss_mode=1）
uint8 state
