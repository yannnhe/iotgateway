# IoT Gateway 项目交接上下文

## 1. 项目目标

基于 STM32F411 的工业网关：STM32 负责 RS485/Modbus 采集与 P25Q64（8 MiB）离线 Flash Outbox；ESP32-C3 PRO MINI（ESP32C3FN4）负责 Wi-Fi STA、未来 MQTT 和云端通信。两端通过可靠 UART 二进制协议通信。

## 2. 当前目录结构

```text
Core/                 CubeMX 生成的 STM32 外设、FreeRTOS 与启动代码
Modbus/               USART2 + RS485 Modbus RTU 主站采集
Flash/                P25Q64 底层驱动与高层 Outbox
ESPlink/              STM32 ↔ ESP32-C3 UART 可靠协议
ESP32C3/              独立 ESP-IDF 工程
  components/network/ Wi-Fi STA、重连与网络状态
  components/uart_link/ ESP UART1 协议实现
  main/               ESP 应用入口
Drivers/ Middlewares/  STM32 HAL、CMSIS、FreeRTOS
cmake/                STM32 CMake 工具链与 CubeMX 配置
```

## 3. 已完成的功能

- STM32 USART2：PA2/PA3，9600-8N1，RS485 方向控制 PA1（高发送、低接收），RX DMA + IDLE。
- Modbus：顺序读取地址 `0x01` 的温湿度与地址 `0x02` 的光照；每项有效性写入 `valid_mask`。
- STM32 Flash：P25Q64 底层页写、扇区擦除、读 ID；Outbox 固定 64 字节记录、掉电提交状态、启动扫描、记录编号恢复、补发、未来 CLOUD_ACK 标记、满时覆盖最旧未上云扇区并写日志。
- STM32 ESPLink：USART1 PA9/PA10，115200-8N1，DMA/IDLE；COBS、CRC-16/CCITT-FALSE、HELLO/HELLO_ACK、SENSOR_DATA、LINK_ACK、CLOUD_ACK 预留、重传及链路探测。
- ESP32-C3：Wi-Fi STA 已成功联网；UART1 使用 GPIO20 RX、GPIO21 TX；`uart_link` 已实现 COBS/CRC、HELLO、采样接收/去重/LINK_ACK、NETWORK_STATUS。
- STM32 Debug 构建已通过：`cmake --preset Debug`、`cmake --build --preset Debug`。

## 4. 正在开发的功能

- RS485/Modbus 稳定性诊断与修复。
- STM32 ↔ ESP32-C3 实机可靠 UART 联调。
- MQTT 平台尚未确定；未实现 MQTT 发布、QoS1 PUBACK 到 CLOUD_ACK、云端命令。

## 5. 关键技术与协议

### 硬件连接

```text
STM32 USART1 PA9(TX)  → ESP GPIO20(RX)
STM32 USART1 PA10(RX) ← ESP GPIO21(TX)
共地，115200-8N1，无流控
ESP 控制台使用 USB Serial/JTAG，不占 UART1
```

### UART 协议

```text
COBS(raw_frame) + 0x00
raw_frame = version:u8 | type:u8 | flags:u8 |
            sequence:u16 LE | payload_len:u16 LE |
            payload | CRC16:u16 LE
```

- `version=1`；payload 最大 128 字节；CRC 为 CRC-16/CCITT-FALSE（poly `0x1021`、init `0xFFFF`）。
- 类型：`HELLO=0x01`、`HELLO_ACK=0x02`、`SENSOR_DATA=0x10`、`LINK_ACK=0x11`、`CLOUD_ACK=0x12`、`NETWORK_STATUS=0x13`；`COMMAND/COMMAND_RESULT` 仅预留。
- SENSOR_DATA：`boot_id:u32 | record_id:u32 | uptime_ms:u32 | temp_x10:i16 | humidity_x10:u16 | illuminance_x1000:u32 | valid_mask:u8`，共 21 字节。
- LINK_ACK/CLOUD_ACK：`acked_type:u8 | result:u8 | reserved:u16 | boot_id:u32 | record_id:u32`，共 12 字节。
- STM32：ACK 等待 300 ms；退避重发约 100/250/500 ms，最多 3 次；之后链路离线、每秒 HELLO。
- LINK_ACK 仅表示 ESP 已接收/入队；只有未来 CLOUD_ACK 才允许 STM32 将 Flash 记录标记已上云。

### Flash 分区

```text
0x000000 ~ 0x0FFFFF   1 MiB：系统日志区
0x100000 ~ 0x7FFFFF   7 MiB：Outbox
```

NOR 状态：`0xFF` 空白，`0xFE` 已提交未上云，`0xFC` 已云确认。只允许 1→0 编程；整扇区擦除后复用。

## 6. 重要文件

| 文件 | 说明 |
|---|---|
| `Modbus/modbus.c` | 设备轮询、CRC、RS485 收发方向、USART2 DMA/IDLE、采样数据提交到 Flash。 |
| `Flash/spi_flash.c` | P25Q64 SPI 底层读、写、擦除。 |
| `Flash/flash.c` | Outbox、日志、恢复、扇区复用、补发。 |
| `ESPlink/ESPLink.c` | STM32 UART1 协议、DMA、COBS、ACK 和重传。 |
| `Core/Src/freertos.c` | 初始化 Modbus、Flash Outbox、ESPLink，并创建任务。 |
| `ESP32C3/components/network/network.c` | Wi-Fi STA、DHCP、断线指数退避重连、自定义网络事件。 |
| `ESP32C3/components/uart_link/uart_link.c` | ESP UART1、COBS、SENSOR_DATA 去重与 ACK、网络状态上报。 |
| `ESP32C3/main/main.c` | ESP NVS、网络事件循环、UART Link 与 Wi-Fi 启动。 |
| `iotgateway.ioc` | CubeMX 配置；变更外设后须重新生成并保留 USER CODE。 |

## 7. 已知问题

- 当前 RS485 两从机无法稳定在同一轮都读取成功。
- 日志证明：设备 1 偶尔有正确 9 字节帧；设备 2 常见 `UART_ERROR`，`uart_err=0x00000004`，即 `HAL_UART_ERROR_FE`（帧错误），还出现超时。
- 设备 1 曾收到截断前缀：`01 03 04 00 FE 02`，应为完整 9 字节帧，说明存在物理层/收发切换/接收时序问题。
- 优先排查：设备 2 的地址与 9600-8N1 参数、设备和支线、A/B/共地、总线拓扑、120 Ω 终端和偏置；再用逻辑分析仪观察 PA1、USART2 TX/RX、RS485 A/B 的 TX→RX 切换。
- 当前代码在 `HAL_UART_Transmit()` 后才切 RX 并启动 DMA；快速从机响应时可能错过首字节。不要仅靠延长 100 ms 超时解决。
- `Modbus_PulseLed()` 会阻塞 Modbus 任务 30 ms，仅影响轮询节奏，不是已确认的主因。
- ESP 尚无 MQTT 消费者；`s_uplink_queue` 仅有 16 条容量，填满后 ESP 会返回 LINK_ACK `result=1`，STM32 会保留 Flash 数据。
- ESP32-C3 GPIO21 启动时的 ROM 杂波预期存在；必须依赖 COBS、长度和 CRC 丢弃，不烧 eFuse 关闭日志。

## 8. 下一步

1. 先完成 RS485 硬件与时序排查：单独测试设备 2、交换两设备支线、确认设备参数、获取 PA1/TX/RX/A-B 波形。
2. 根据测量结果修改 Modbus TX→RX/DMA 启动时序；保持 Modbus 任务不因网络或 Flash 长时间阻塞。
3. 编译并烧录 STM32，验证连续多轮中两个设备均可稳定得到 `rx_len=9` 且 CRC 正确。
4. 再进行 STM32/ESP UART HELLO、LINK_ACK、NETWORK_STATUS 实机联调。
5. 确定 MQTT 平台后，实现 ESP 发布、QoS1 PUBACK、CLOUD_ACK、Outbox 回收和命令下行。

## 9. 约束与注意事项

- 新 agent 必须先阅读并理解本文件和相关源码；在用户未明确授权前，只分析和提问，不直接改代码。
- 使用 `apply_patch` 编辑；保留现有用户改动，不使用 `git reset --hard`、`git checkout --` 等破坏性命令。
- 不破坏 CubeMX 生成结构；对生成文件的手写改动应放在 USER CODE 区，或优先放独立模块。
- PA1 的“高发送、低接收”已按硬件验证，不得擅自反转。
- 不在 UART ISR/回调中打印、解析协议或进行 Flash 操作；回调只记录状态并通知任务。
- 不能把 ESP-IDF 文件或构建产物加入 STM32 CMake 目标；两套固件独立构建。
- Modbus 与 Flash/UART 逻辑分层：采样任务不等待网络；Flash 由 Outbox 任务独占；UART 协议由 ESPLink 任务处理。

## 给下一位 agent 的一句话

先完整阅读本文件和相关代码，理解 STM32F411 RS485/Flash 与 ESP32-C3 Wi-Fi/UART 网关架构，优先诊断并确认当前 RS485 帧错误根因；在用户明确授权前只分析和逐项提问，不直接开发或修改源码。
