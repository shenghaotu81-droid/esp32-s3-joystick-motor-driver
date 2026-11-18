# MDMF 小车底盘（station）

电机板按 FOC UART 协议控制，协议与 `FOCUartCtl` 相同。MCU 使用 ESP32-S3-N8R2。固件以 ESP-IDF 工程 `station` 编译，目标芯片为 `esp32s3`，需要 ESP-IDF 5.5 及以上。

![卡丁车控制板](Doc/Driver.png)  
![ESP32-S3-N8R2](Doc/ESP32S3.jpg)

下图为小车内部等效电路图
![等效电路图](Doc/circuit.png)

上电后先通过 UART 发一帧停车指令，再启动 USB Host。摇杆数据直接编成 FOC 帧发给电机板，并以 20 Hz 重发最后一帧。不连接 WiFi，也不监听 UDP。

## 硬件连接

串口参数 115200 8N1。开发板 TX 接电机板 RX，RX 接电机板 TX，并共地。日志走 GPIO43/44 的控制台串口，不占用电机串口。

GPIO19、GPIO20 固定为 USB Host 的 D−、D+，不能再当作电机 UART。把 TX 接到 GPIO20 时，USB 根端口复位会失败，插入接收器没有反应。

| 信号 | GPIO | 含义 |
| --- | --- | --- |
| UART1 TX | 47 | 发往电机板 |
| UART1 RX | 21 | 接收电机板 |
| USB D− | 19 | USB Host |
| USB D+ | 20 | USB Host |

USB 接收器需要 5 V VBUS，并与开发板共地。

### 帧格式

一帧 8 字节，4 个小端 uint16（低字节在前）：

| 偏移 | 字段 | 说明 |
| --- | --- | --- |
| 0 | 帧头 | 固定 `0xABCD` |
| 2 | 转向 | int16，左负右正，范围 −1000～1000 |
| 4 | 速度 | int16，后负前正，范围 −1000～1000 |
| 6 | 校验 | 帧头 XOR 转向 XOR 速度 |

停车帧为 `CD AB 00 00 00 00 CD AB`。

## 控制方式

USB 手柄是唯一输入。

- 盖世小鸡 2.4G 接收器（VID `0x3537`，PID `0x2106` 除外）和 Xbox 360（VID `0x045e`）走 XInput（接口类 `FF/5D/01`）。
- 其它标准 HID 手柄按报告描述符解析摇杆与按键。
- 左摇杆：`+Y` 前进，`−Y` 后退，`+X` 右转，`−X` 左转。死区约为 int16 全量程的 ±4000，死区内转向和速度都为 0，区外按比例映射到 ±1000。
- **B** 或 **Start** 立即发停车帧。接收器拔出同样停车。

插入接收器后，串口应出现 `HID connected` 或 XInput 连接日志。只有 `USB HID/XInput host ready`、接着出现 `HUB: Root port reset failed` 时，先确认电机 UART 没有占用 GPIO19/20。

## 编译与烧录

在已导出 ESP-IDF 环境的终端中，于本目录执行：

```bash
idf.py set-target esp32s3
idf.py build flash monitor
```

## 源码

| 文件 | 职责 |
| --- | --- |
| `main/station_example_main.c` | 上电顺序：UART 停车、USB Host |
| `main/foc_uart.h` | 引脚、波特率和帧范围。当前 TX=GPIO47，RX=GPIO21 |
| `main/foc_uart.c` | FOC 帧编码，并以 20 Hz 重发 |
| `main/usb_hid_host.c` | USB Host 与标准 HID 手柄，摇杆映射到 UART |
| `main/usb_xinput_host.c` | Xbox 360 / 盖世小鸡 2.4G 的 XInput 接口 |
| `FOCUartCtl/foc_uart.py` | 同一帧格式的电脑端参考实现 |
