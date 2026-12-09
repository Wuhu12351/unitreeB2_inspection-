# 消息ID: 0x02 摇杆状态上报
uint16 timestamp    # 时间戳
uint16 left_x       # 左摇杆X轴:    0x0020(左max) -- 0x01FF(左min)  0x0200(停止)    0x0201(右min) -- 0x03E0(右max)
uint16 left_y       # 左摇杆Y轴:    0x0020(上max) -- 0x01FF(上min)  0x0200(停止)    0x0201(上min) -- 0x03E0(上max)
uint16 left_z       # 左摇杆Z轴:    0x0020(WIDE_max) -- 0x01FF(WIDE_min)  0x0200(停止)    0x0201(TELE_min) -- 0x03E0(TELE_max)
uint16 right_x      # 右摇杆X轴:    0x0020(左max) -- 0x01FF(左min)  0x0200(停止)    0x0201(右min) -- 0x03E0(右max)
uint16 right_y      # 右摇杆Y轴:    0x0020(上max) -- 0x01FF(上min)  0x0200(停止)    0x0201(上min) -- 0x03E0(上max)
uint16 right_z      # 右摇杆Z轴:    0x0020(WIDE_max) -- 0x01FF(WIDE_min)  0x0200(停止)    0x0201(TELE_min) -- 0x03E0(TELE_max)
