# IoT Gateway — 项目上下文

## 1. 项目目标与当前边界

本项目把现场 Modbus 传感器数据可靠地上送至云端：

```text
STM32F411（RS485/Modbus 采集）
  → P25Q64 Flash Outbox（掉电可恢复的本地队列）
  → ESPLink（STM32 ↔ ESP32-C3：UART/COBS/CRC16）
  → ESP32-C3 uart_link 队列
  → Wi-Fi / MQTT 上行
```

当前 MQTT 上行最小闭环已经实现并能够上传数据，但有待联调的“上传一段时间后停止、STM32 绿灯连续三闪”问题。本阶段暂时搁置 MQTT，下一项工作是 **LVGL 的显示/交互开发**；未经用户明确授权，不要直接修改 LVGL 或其他代码。

## 2. 当前目录结构

```text
Core/                    STM32 CubeMX 初始化、FreeRTOS 与应用任务
Modbus/                  USART2 + SP3485 Modbus 主站
Flash/                   P25Q64 驱动与持久化 Outbox
ESPLink/                 STM32 ↔ ESP32 UART 可靠传输协议
ESP32C3/                 独立 ESP-IDF 工程
  components/network/    Wi-Fi STA、网络事件和自动重连
  components/uart_link/  ESP 侧 UART 协议、上行队列、CLOUD_ACK
  components/mqtt_uplink/MQTT 上行组件
  main/                  ESP32 启动顺序
cmake/                   STM32 CMake 工具链
```

## 3. 已完成的功能

- **RS485 / Modbus：**STM32 以 USART2（PA2/PA3，9600-8N1）和 SP3485（PA1 控制 DE+/RE）轮询传感器。RX 使用 DMA + IDLE。
- **传感器数据：**每轮读取地址 `0x01` 的温湿度（寄存器 `0x0001`，2 个）和地址 `0x02` 的光照（寄存器 `0x0002`，2 个），以 `valid_mask` 标记本轮有效字段；当前轮询间隔约 800 ms。
- **Flash Outbox：**P25Q64 中使用 64 B 固定记录，支持掉电启动全量扫描恢复、重发、云端确认和扇区回收。Outbox 区域为 `0x100000–0x7FFFFF`（7 MiB）；日志区为 `0x000000–0x0FFFFF`（1 MiB）。状态遵循 NOR Flash 仅能由 1 写为 0：`0xFF` 空、`0xFE` 已提交、`0xFC` 已云端确认。
- **ESPLink：**COBS 编码加 `0x00` 分帧、CRC-16/CCITT-FALSE 校验，具备 `HELLO`、`SENSOR_DATA`、`LINK_ACK`、`CLOUD_ACK` 及重传机制。
- **ESP32-C3：**Wi-Fi STA 自动重连、UART1 链路和上行队列均已实现。
- **MQTT 上行：**已通过 ESP-IDF `esp-mqtt`（受管依赖 `espressif/mqtt 1.1.0`）实现。数据以 JSON、QoS 1、retain=false、MQTT 3.1.1、Clean Session 上报；连接断开会自动重连。`dependencies.lock` 已生成。

## 4. 可靠性确认边界（必须保持）

- `LINK_ACK` 只表示 ESP32 已在本地接收 ESPLink 数据，**不能**据此回收 STM32 Flash 记录。
- 仅当 MQTT broker 对对应 QoS 1 消息返回 `PUBACK` 后，ESP32 才可向 STM32 发送 `CLOUD_ACK`；收到该 `CLOUD_ACK` 后，Flash Outbox 才能标记记录为已确认并回收。
- STM32 UART 连线：`PA9/TX → ESP GPIO20/RX`，`PA10/RX ← ESP GPIO21/TX`，115200-8N1、共地、无硬件流控。
- UART ISR/回调只记录状态并通知任务；禁止在 ISR 中打印、解析协议或操作 Flash。Flash 仅由 Outbox 任务独占，ESPLink 仅由 ESPLink 任务管理，Modbus 不能等待网络。

## 5. MQTT 现状（暂不继续开发）

组件文件：

| 文件 | 作用 |
|---|---|
| `ESP32C3/components/mqtt_uplink/mqtt_uplink.c` | MQTT 连接、JSON 组包、QoS 1 发布、PUBACK 与 CLOUD_ACK 对应 |
| `ESP32C3/components/mqtt_uplink/include/mqtt_uplink.h` | MQTT 上行组件接口 |
| `ESP32C3/components/mqtt_uplink/CMakeLists.txt` | 组件构建声明 |
| `ESP32C3/components/mqtt_uplink/Kconfig.projbuild` | Broker URI、巴法 UID（Client ID）、上报 topic、keepalive 等私密/部署配置 |
| `ESP32C3/components/mqtt_uplink/idf_component.yml` | `espressif/mqtt` 受管依赖 |

- Broker、UID、topic 等部署参数必须保留在 Kconfig / `sdkconfig`，不得硬编码或在回复中重复泄露。
- 上报 JSON 字段为：`boot_id`、`record_id`、`uptime_ms`、`temperature`、`humidity`、`illuminance`、`valid_mask`。
- 发布使用 `esp_mqtt_client_enqueue(..., qos=1, retain=false, store=true)`，网络发送由 esp-mqtt 内部任务异步完成；STM32 Flash Outbox 才是跨掉电持久化来源。
- 已知联调问题：运行一段时间后云端更新停止，同时 STM32 绿灯连续三闪。三闪由 `LedDiagnostic_EspLinkRetry()` 表示 `LINK_ACK` 超时/失败或 ESP32 回复 `LINK_ACK result=1`。最可能路径是 MQTT `PUBACK` 未持续释放 `s_pending[16]`，导致 MQTT 不再消费 UART 上行队列，`uart_link` 的 16 项队列满并对 STM32 返回失败。需结合 ESP32 故障前后日志确认 PUBACK、断连或 esp-mqtt outbox 状态；在有日志结论前不要武断改协议。

## 6. 临时 LED 联调指示（STM32，低电平点亮）

三颗 LED 已由既有初始化代码配置，不要重复修改 GPIO 初始化：

| LED | 引脚/名称 | 含义 |
|---|---|---|
| LED1 | PB5 / `LED_RED` | 固件运行心跳 |
| LED2 | PB4 / `LED_YELLOW` | Flash Outbox 扫描、写入或错误状态 |
| LED3 | PB3 / `LED_GREEN` | ESPLink 链路状态；连续三闪代表重传/失败诊断 |

这些 LED 仅用于本次联调，后续产品化前应重新评估其状态定义。

## 7. LVGL 下一阶段：先分析与确认

尚未确认显示控制器、总线、触摸输入、LVGL 版本/移植状态，以及 UI 页面和数据来源。新对话应按以下顺序推进，**先阅读代码和提问，不修改代码**：

1. 阅读本文件，并检查 STM32 工程中已存在的 LVGL、显示、触摸、DMA、FreeRTOS 及板级驱动代码。
2. 向用户逐项确认硬件型号与接线、显示分辨率/方向、背光、触摸方案、目标 LVGL 版本、刷新性能要求。
3. 确认 UI 目标：需要的页面、显示字段、告警/联网状态、交互方式、页面切换和数据刷新周期。
4. 明确界面从哪些现有任务/消息获得数据；不得让 UI 阻塞 Modbus、Flash、ESPLink 或中断。
5. 给出分阶段实施方案、涉及文件和验证方法，获得明确授权后再改代码。

## 8. 通用约束

- 保留工作区内已有的用户修改；不得使用 `git reset --hard`、`git checkout --` 等会覆盖修改的命令。
- 不破坏 CubeMX 结构；生成文件只能手写 `USER CODE` 区或独立模块。
- 不要把 ESP-IDF 源文件加入 STM32 CMake 目标。
- MQTT 下行命令、OTA 和 MQTT 故障修复均不属于当前 LVGL 阶段，除非用户重新明确授权。

## 给下一个对话的一句话

请先阅读 `PROJECT_CONTEXT.md`，理解现有 STM32 Modbus→Flash Outbox→ESPLink→ESP32 的可靠分层；现在开始 LVGL 开发，请先检查已有显示/LVGL/触摸代码，并逐项向我确认硬件、页面、交互与数据边界，未经我明确授权不要修改代码，暂时忽略 MQTT 问题。
