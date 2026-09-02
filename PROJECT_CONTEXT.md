# IoT Gateway 项目上下文

## 1. 项目目标

将 STM32F411 采集的 RS485/Modbus 传感器数据可靠上报至云端：

`Modbus → STM32 Flash Outbox → ESPLink(UART/COBS/CRC16) → ESP32-C3 Wi-Fi/MQTT`

可靠性边界：仅在 MQTT QoS 1 收到 Broker `PUBACK` 后，ESP32 才发 `CLOUD_ACK`；STM32 收到该帧后才把 Flash 记录标记为已上云。

## 2. 当前目录结构

```text
Core/                 STM32 CubeMX、FreeRTOS 与应用任务
Modbus/               RS485/Modbus 主站
Flash/                P25Q64 驱动与掉电可恢复 Outbox
ESPLink/              STM32 侧 UART 可靠传输协议
ESP32C3/              独立 ESP-IDF 工程
  components/network/ Wi-Fi STA、网络事件、自动重连
  components/uart_link/ ESPLink ESP 侧、UART 队列、ACK
  components/mqtt_uplink/ MQTT 上行组件
  main/               ESP32 启动流程
cmake/                STM32 CMake 工具链
```

## 3. 已完成的功能

- STM32：Modbus 轮询、P25Q64 Flash Outbox、启动全量扫描/补发/云确认回收。
- ESPLink：COBS + `0x00` 分帧 + CRC-16/CCITT-FALSE；`HELLO`、`SENSOR_DATA`、`LINK_ACK`、`CLOUD_ACK`。
- ESP32：Wi-Fi 自动重连、UART1 上行队列、MQTT JSON 上报。
- MQTT：ESP-IDF `esp-mqtt`，MQTT 3.1.1、QoS 1、retain=false、自动重连；`PUBACK → CLOUD_ACK` 映射已实现。
- 已使用局域网自建 Mosquitto 完成端到端稳定验证：`SENSOR_DATA → LINK_ACK → MQTT QoS 1 PUBACK → CLOUD_ACK → STM32 Flash 回收` 正常，当前 MQTT 问题已解决。
- 已修复 STM32 USART1 Receive-to-Idle 启动竞争：必须先在 `ESPLink_Task()` 建立 `s_task_handle`，随后调用 `ESPLink_StartReceive()`；不得把该调用移回 `ESPLink_Init()`。
- 先前的 USART6/PA11 临时日志、LED/IRQ 诊断改动已由用户撤销；它们不是当前运行时依赖。
- 外接 P25Q64 提供编译期开关 `FLASH_ERASE_CHIP_ON_BOOT`（默认 `0U`）。设为 `1U` 时，每次 STM32 启动都会擦除完整 8 MiB Flash（日志区与 Outbox），仅用于调试/产测。

## 4. 当前状态

MQTT/ESPLink 上行闭环已完成并稳定。暂不做 MQTT 下行、OTA 或 LVGL。后续改动应以清理临时诊断、保持可靠性修复和优化 Flash Outbox 扫描为主。

## 5. 关键技术

- STM32 USART1 ↔ ESP32 UART1：STM32 PA9/TX → ESP GPIO20/RX；STM32 PA10/RX ← ESP GPIO21/TX；115200-8N1、共地、无硬件流控。
- Flash Outbox 记录 64 B，区域 `0x100000–0x7FFFFF`（7 MiB）；状态：`0xFF` 空、`0xFE` 已提交、`0xFC` 已云确认。
- MQTT JSON：`boot_id`、`record_id`、`uptime_ms`、`temperature`、`humidity`、`illuminance`、`valid_mask`。
- MQTT 通过 `esp_mqtt_client_enqueue(... qos=1, retain=false, store=true)` 异步发送；STM32 Flash 是唯一跨掉电持久化来源。

## 6. 重要文件说明

| 文件 | 作用 |
|---|---|
| `ESPLink/ESPLink.c` | STM32 协议状态机、`LINK_ACK` 超时和三次重传（300 ms 超时，100/250/500 ms 退避）；Rx DMA 必须在 ESPLink 任务句柄建立后启动 |
| `Flash/flash.c` | Outbox 写入、每秒补发一条、`CLOUD_ACK` 后标记回收；`FLASH_ERASE_CHIP_ON_BOOT` 开启时全片擦除后跳过恢复扫描 |
| `ESP32C3/components/uart_link/uart_link.c` | ESP32 帧收发、去重、ACK 排队；初始化会记录 ESP 本机 `boot_id` |
| `ESP32C3/components/mqtt_uplink/mqtt_uplink.c` | JSON、QoS 1、pending 映射、`PUBACK → CLOUD_ACK` |
| `ESP32C3/components/mqtt_uplink/Kconfig.projbuild` | Broker URI、Client ID/UID、topic、keepalive 等私密部署配置 |
| `ESP32C3/sdkconfig` | 当前临时允许 DEBUG 级日志 |

## 7. 已知问题与注意事项

- 原先“ESP32 已获 PUBACK、STM32 未收到 LINK_ACK/CLOUD_ACK”的故障已解决。根因是首个 USART1 RxEvent 可能发生在 ESPLink 任务句柄建立前，通知丢失后 Rx DMA 未重启。
- `ESPLink_StartReceive()` 的位置是功能性修复，不是临时诊断代码：保留在 `ESPLink_Task()` 的 `s_task_handle = xTaskGetCurrentTaskHandle();` 之后。
- 公共 `test.mosquitto.org` 曾表现出 PUBACK 延迟/连接挂起；局域网自建 Mosquitto 已稳定。生产环境应使用受控 Broker，不应以公共测试 Broker 的时延作为协议正确性依据。
- MQTTX 绝不能和 ESP32 使用相同 Client ID，否则会互相踢线、周期断开。
- `Duplicate SENSOR_DATA` 是 ESPLink 重传，不是 MQTT 重复上报；ESP32 会去重并重发 ACK，正常不会重复 MQTT 发布。
- `CLOUD_ACK queued` 仅表示 ESP32 已入 UART 发送队列，不等于 STM32 已接收；本项目现已通过 STM32 Flash 回收验证完整闭环。
- 当前 `Flash_ReplayOne()` 仍可能在未找到待补发记录时一次扫描完整个 7 MiB Outbox，造成 LED/低优先级日志被延后。此为独立的 Flash 性能/调度风险，尚未作为最终改动保留。

## 8. 后续建议

1. 清理临时诊断代码时，保留 USART1 接收启动顺序修复。
2. 将 `Flash_ReplayOne()` 改为有界、可让出 CPU 的分片扫描；无未确认记录时应跳过全区扫描。
3. 日常构建保持 `FLASH_ERASE_CHIP_ON_BOOT=0U`；仅在明确需要每次启动清空外接 8 MiB Flash 的测试中设为 `1U` 并重新构建。
4. 如更换 Broker 或网络环境，重新执行同一 `(boot_id, record_id)` 的 ACK 闭环抽样验证。

## 9. 不能改动/需要注意的约束

- 先阅读本文件和相关源码、说明结论；未经用户明确授权不得直接修改代码或协议。
- 不覆盖现有用户改动；禁止 `git reset --hard`、`git checkout --` 等破坏性操作。
- CubeMX 生成文件仅修改 `USER CODE` 区或独立模块；不重复初始化 LED GPIO。
- UART ISR/回调只做通知/状态记录，不打印、解析协议或操作 Flash；Flash 仅由 Outbox 任务操作。
- Broker URI、用户名/密码、UID、topic 等仅保留在 Kconfig/`sdkconfig`，不硬编码或在回复中泄露。
- 临时 DEBUG 日志可用于联调；故障定位完成后应回收敏感/高频日志。

## 给下一个对话的一句话

请先阅读 `PROJECT_CONTEXT.md`：MQTT/ESPLink 端到端 QoS 1 ACK 闭环已在局域网 Mosquitto 验证完成；保留 `ESPLink_Task()` 中先建立任务句柄、后启动 USART1 Rx DMA 的修复。关注后续 Flash Outbox 扫描调度优化，未经用户明确授权不要修改代码。
