# IoT Gateway - 交接上下文

## 1. 项目目标

STM32F411 工业网关：STM32 采集 RS485/Modbus 数据并写入 P25Q64（8 MiB）离线 Outbox；ESP32-C3 负责 Wi-Fi 和未来 MQTT。两端以可靠 UART 二进制协议通信。

## 2. 当前目录结构

```text
Core/       CubeMX 生成的 STM32 初始化、FreeRTOS
Modbus/     USART2 + RS485 Modbus 主站
Flash/      P25Q64 驱动、持久化 Outbox
ESPLink/    STM32 <-> ESP32 UART 协议
ESP32C3/    独立 ESP-IDF 工程（network、uart_link、main）
cmake/      STM32 CMake 工具链
```

## 3. 已完成的功能

- STM32 USART2：PA2 TX、PA3 RX、9600-8N1；PA1/RSE 高发送、低接收；RX DMA + IDLE。
- Modbus：依次读取从机 `0x01`（温湿度，寄存器 `0x0001` x2）和 `0x02`（光照，`0x0002` x2），成功响应均为 9 字节；结果写入 `valid_mask`。
- P25Q64：固定 64 B Outbox 记录、掉电扫描恢复、补发、云确认状态与扇区回收。
- ESPLink：COBS + CRC16、HELLO、SENSOR_DATA、LINK_ACK、重传；ESP32-C3 Wi-Fi STA 已联网，UART1 协议已实现。
- STM32 Debug 构建可通过：`cmake --preset Debug`、`cmake --build --preset Debug`。

## 4. 正在开发的功能

- **最高优先级：RS485/Modbus 帧错误诊断与修复。**
- STM32 <-> ESP32 实机联调；MQTT、CLOUD_ACK 和命令下行尚未实现。

## 5. 关键技术

### RS485 / Modbus

- 收发器：**SP3485，3.3 V 半双工**；模块 `RSE` 把 `DE`（高有效）和 `/RE`（低有效）合并控制。
- SP3485 数据手册：接收使能到 `RO` 输出最大 60 ns，发送禁用最大 120 ns；`/RE=1` 时 `RO` 高阻，`/RE=0` 时接收有效；A/B 开路 fail-safe 输出高。
- CubeMX 已重新生成并核对：PA1 推挽输出、初始低；PA3 USART2_RX + **GPIO_PULLUP**；USART2 RX DMA1 Stream5 / Channel4 / Normal / High；USART2 与 DMA IRQ 优先级 5。
- 当前 `Modbus/modbus.c` 使用 `HAL_UART_Transmit()` 后 PA1 切接收，再 `HAL_UARTEx_ReceiveToIdle_DMA()`；超时 100 ms。
- 当前用户临时开启 `MODBUS_DIAGNOSTIC_UART_ENABLED=1`：在 **Modbus 任务**中经 USART1 输出帧、长度和错误码；不得在 ISR 打印。USART1 同时是 ESPLink，调试输出会干扰 COBS 链路，只可短期取证。
- 当前源代码的 `MODBUS_POLL_INTERVAL_MS` 是用户为测试设置的 **10000 ms**；不要擅自改回 800 ms。

### STM32 <-> ESP32

```text
STM32 PA9/TX -> ESP GPIO20/RX
STM32 PA10/RX <- ESP GPIO21/TX
115200-8N1，共地，无流控
```

协议为 `COBS(raw_frame) + 0x00`；raw frame 含 version/type/flags/sequence/payload length/payload/CRC-16/CCITT-FALSE。LINK_ACK 仅确认 ESP 已接收，只有未来 CLOUD_ACK 才回收 Flash 记录。

### Flash

```text
0x000000-0x0FFFFF  日志区 1 MiB
0x100000-0x7FFFFF  Outbox 7 MiB
```

状态：`0xFF` 空、`0xFE` 已提交、`0xFC` 已云确认；NOR Flash 仅允许 1 -> 0 编程。

## 6. 重要文件

| 文件 | 说明 |
|---|---|
| `Modbus/modbus.c` | 当前问题核心：轮询、PA1 方向、USART2 DMA/IDLE、诊断输出。 |
| `Modbus/include/modbus.h` | `SensorData_t`、`valid_mask`、临时诊断宏。 |
| `Core/Src/usart.c` / `iotgateway.ioc` | USART2、PA3 Pull-up、DMA 配置。 |
| `Core/Src/gpio.c` | PA1/RSE 初始低及 GPIO 配置。 |
| `Flash/flash.c` / `Flash/spi_flash.c` | Outbox 与 P25Q64。 |
| `ESPLink/ESPLink.c` | UART1 协议；不得与长期调试打印竞争。 |
| `Core/Src/freertos.c` | Modbus、Flash、ESPLink 任务创建。 |

## 7. 已知问题与已获得证据

- 两从机并非始终能在同一轮成功；成功时两者都有 CRC 正确的 9 B 帧。
- 失败日志出现 `HAL_UART_ERROR_FE`：`uart_err=0x00000004`，常见 `rx_len=0`。
- 最关键证据：曾收到

  ```text
  00 02 03 04 00 03 DA 63 22 7A
  ```

  去掉前导 `00` 后是 CRC 正确的完整 `0x02` 响应（CRC 为 `22 7A`）。说明至少一次异常字节进入了 USART2 的 DMA 接收窗口，随后真实从机响应正确到达。
- USB-TTL 监听 PA3 时有大量 `00`/偶发杂字节。发送期间 `RSE=1` 会使 SP3485 `RO` 高阻；无 PA1 时间对齐的 USB 字节流不能证明这些字节被 STM32 接收。PA3 Pull-up 已启用，但 USB 探头自身偏置仍可能把高阻状态解码为 `00`。
- 仅加入 UART1 调试打印有时改善、但不稳定；单纯增加设备间延时无效。不要把打印或延时当成修复。
- 数据手册的 60/120 ns 时序远小于软件从 PA1 写入到启动 DMA 的时间，因此尚无证据支持加入毫秒级“收发器稳定延时”。

## 8. 下一步要做什么

1. 保持当前临时诊断，收集包含失败前后的 `status/rx_len/uart_err/frame` 日志；完成后关闭 UART1 文本输出。
2. 用逻辑分析仪/示波器**同步**采集 PA1(RSE)、PA2(DI)、PA3(RO)，最好加 A-B 差分；以 PA1 下降沿触发。仅分析 PA1 已低后的 PA3。
3. 若 PA1 低后仍先出现完整伪 `0x00` 或停止位低，记录其相对 PA1 的时间与 A-B/RO 波形；据此再决定是否修改“切接收后的清标志/启动 DMA”顺序。不要先盲改协议、超时或轮询策略。
4. 修复后验证两个从机同时接入，连续 1 小时：均成功、无 FE、无超时、无 CRC/长度错误；再继续 ESPLink 实机联调和 MQTT。

## 9. 约束与注意事项

- 新 agent 必须先阅读本文件和相关源码；**用户未明确授权前，只分析和逐项提问，不直接改代码。**
- 使用 `apply_patch`；保留用户已有改动。不要 `git reset --hard`、`git checkout --` 等破坏性操作。
- 不破坏 CubeMX 结构；生成文件手写内容放 USER CODE 区或独立模块。PA1 极性已验证，禁止反转。
- UART ISR/回调只能记录状态并通知任务：禁止打印、解析协议或 Flash 操作。
- Modbus 不等待网络；Flash 仅由 Outbox 任务独占；ESPLink 仅由 ESPLink 任务管理。不要把 ESP-IDF 文件加入 STM32 CMake 目标。
- 当前工作区有用户改动：`Core/Src/usart.c`、`iotgateway.ioc`、`Modbus/modbus.c`；不要覆盖。`.codex_pdf_deps/` 是会话为只读 PDF 解析临时安装的依赖，不属于产品源码。

## 给下一位 agent 的一句话

先理解 STM32F411 的 SP3485 RS485/Modbus（PA1 合并 DE+/RE、USART2 DMA/IDLE）与 Flash/ESPLink 分层；当前要用同步 PA1/PA2/PA3/A-B 波形和失败日志确认“前导伪 00 / FE”进入 DMA 的根因，未经用户明确授权不得修改源码。
