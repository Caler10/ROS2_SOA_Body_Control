uint32 id           # CAN ID（标准帧或扩展帧）
uint8 dlc           # 数据长度（0-8）
uint8[8] data       # 数据
bool is_extended    # 是否扩展帧
bool is_remote      # 是否远程帧