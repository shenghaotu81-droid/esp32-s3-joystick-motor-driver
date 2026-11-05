# MDMF 小车底盘（station）

电机驱动板基于 ZHKJ_K0004 卡丁车控制板，MCU 控制板使用 ESP32-S3-N8R2 开发板。固件以 ESP-IDF 工程 `station` 编译，目标芯片为 `esp32s3`，需要 ESP-IDF 5.5 及以上。

![卡丁车控制板](Doc/Driver.png)  
![ESP32-S3-N8R2](Doc/ESP32S3.jpg)

下图为小车内部等效电路图
![等效电路图](Doc/circuit.png)  

上电后先把两路 PWM 锁在中位，再启动 USB Host，最后以 Station 模式连接 WiFi。连上并拿到 IP 后，在 UDP `3333` 端口接收遥控指令。USB 手柄与 UDP 写的是同一组 PWM，后到的指令生效。

## 硬件连接

PWM 为高电平正脉宽，周期 3030 µs（约 330 Hz），有效脉宽限制在 900–2000 µs。两路接到卡丁车控制板对应的舵机/电调输入，并与控制板共地。

| 信号 | GPIO | 含义 | 中位 | 一端 | 另一端 |
| --- | --- | --- | --- | --- | --- |
| PWM A | 13 | 前后 | 1480 µs | 前进 2000 µs | 后退 900 µs |
| PWM B | 14 | 左右 | 1485 µs | 左转 900 µs | 右转 2000 µs |
| USB D− | 19 | USB Host | — | — | — |
| USB D+ | 20 | USB Host | — | — | — |

USB 接收器需要 5 V VBUS，并与开发板共地。USB OTG 占用板载 PHY，日志从 UART 控制台输出。

## 控制方式

### USB 手柄

- 盖世小鸡 2.4G 接收器（VID `0x3537`，PID `0x2106` 除外）和 Xbox 360（VID `0x045e`）走 XInput（接口类 `FF/5D/01`）。
- 其它标准 HID 手柄按报告描述符解析摇杆与按键。
- 左摇杆：`+Y` 前进，`−Y` 后退，`+X` 右转，`−X` 左转。死区约为 int16 全量程的 ±4000，死区内保持当前中位，区外按比例插值到上表的端点脉宽。
- **B** 或 **Start** 两路立即回中位。接收器拔出同样回中位。

### UDP

监听端口 **3333**。文本指令不区分大小写，首尾空白和换行会被去掉。收到任意一条有效指令后开始计时，超过 **400 ms** 没有新包则两路回中位（串口里约 10 秒最多打一条 failsafe 日志）。

| 发送 | 作用 | 应答示例 |
| --- | --- | --- |
| `PING` | 保活，不改 PWM | `PONG` |
| `A1950B950` | 直接设置 A、B 脉宽（µs，会被夹到 900–2000） | `OK A1950B950` |
| `FWD` / `FORWARD` | A 前进 | `OK FWD` |
| `BACK` / `BACKWARD` | A 后退 | `OK BACK` |
| `LEFT` | B 左转 | `OK LEFT` |
| `RIGHT` | B 右转 | `OK RIGHT` |
| `STOP` | 两路回当前中位 | `OK STOP A1480B1485` |
| `GETIDLE` | 读取运行时中位 | `OK IDLE A1480B1485` |
| `SETIDLEA1480B1485` 或 `IDLEA1480B1485` | 修改运行时中位并立刻输出 | `OK IDLE A1480B1485` |

方向指令只改对应的一路：`FWD`/`BACK` 不动 B，`LEFT`/`RIGHT` 不动 A。无法识别的内容应答 `ERR CMD`。

把 `<板子IP>` 换成串口日志里 `got ip:` 后面的地址：

```python
import socket
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(1)
s.sendto(b"PING", ("<板子IP>", 3333))
print(s.recvfrom(64))
s.sendto(b"A1600B1485", ("<板子IP>", 3333))
print(s.recvfrom(64))
s.sendto(b"STOP", ("<板子IP>", 3333))
```
![PythonApp](Doc/wificontroller.jpg)
## 编译与烧录

在已导出 ESP-IDF 环境的终端中，于本目录执行：

```bash
idf.py set-target esp32s3
idf.py menuconfig
idf.py build flash monitor
```

`menuconfig` 里打开 **Example Configuration**，填写 WiFi SSID、密码、最大重连次数和认证方式。当前工程的 SSID 为空时不会连上路由器，UDP 也不会启动；PWM 与 USB 手柄在 WiFi 失败时仍然可用。

## 源码

| 文件 | 职责 |
| --- | --- |
| `main/station_example_main.c` | 上电顺序：NVS、PWM 中位、USB Host、WiFi Station |
| `main/servo_pwm.c` | MCPWM 两路舵机脉宽 |
| `main/udp_ctrl.c` | UDP 指令解析与 400 ms 失效保护 |
| `main/usb_hid_host.c` | USB Host 与标准 HID 手柄，摇杆映射到 PWM |
| `main/usb_xinput_host.c` | Xbox 360 / 盖世小鸡 2.4G 的 XInput 接口 |
