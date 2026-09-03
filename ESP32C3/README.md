# ESP32-C3 MQTT QoS 1 网关

本目录是 STM32F411 网关的 ESP32-C3 侧 ESP-IDF 工程。它接收 STM32 的 ESPLink 数据，通过 Wi-Fi 将传感器数据以 MQTT QoS 1 上报，并仅在收到 Broker PUBACK 后向 STM32 发送匹配的 `CLOUD_ACK`。

根项目的系统架构、STM32 构建、完整接线和可靠性边界见 [../README.md](../README.md)。

## 职责

- 使用 UART1 连接 STM32：GPIO20 为 RX，GPIO21 为 TX，115200、8N1、无硬件流控。
- 解码 COBS 帧并校验 CRC-16/CCITT-FALSE。
- 收到 `SENSOR_DATA` 后先回复 `LINK_ACK`，再进入 MQTT 上行队列。
- 使用 MQTT 3.1.1、QoS 1、`retain=false` 发布。
- 根据 MQTT 消息 ID 将 Broker PUBACK 与原始 `boot_id + record_id` 匹配；仅此时发送 `CLOUD_ACK`。
- 对重复的 STM32 数据保留去重状态；已云确认的重复记录会再次回送匹配的 `CLOUD_ACK`。
- 向 STM32 发送 `NETWORK_STATUS` 和 `LOG_EVENT`；日志事件仅用于诊断，不参与确认链路。

## 环境要求

- Espressif ESP-IDF（安装后可使用 `idf.py`）
- 支持 ESP32-C3 的 USB 数据线与串口驱动
- 已按根 README 将 GPIO20/GPIO21 与 STM32 USART1 交叉连接并共地

## 构建与烧录

加载 ESP-IDF 环境后执行：

```sh
cd ESP32C3
idf.py set-target esp32c3
idf.py menuconfig
idf.py build
idf.py -p <串口设备> flash monitor
```

Windows PowerShell 可从 ESP-IDF 安装目录加载环境；Linux/macOS 通常先执行 ESP-IDF 提供的 `export.sh`。首次切换目标或 ESP-IDF 版本后，建议删除本地 `build/` 再重新配置；该目录已被忽略，不应提交。

## 私有配置模板

在 `idf.py menuconfig` 中填写以下项目。尖括号表示部署时自行填写的私有值，不能提交到 Git：

```text
Network Service Configuration
  Wi-Fi SSID:                 <无线网络名称>
  Wi-Fi password:             <无线网络密码>
  Initial connection timeout: <按现场需要设置>

MQTT Uplink Configuration
  Broker URI:                 <MQTT 服务地址>
  Client identity:            <设备私有标识>
  Uplink topic:               <设备上行主题>
  MQTT keepalive:             <按现场需要设置>
```

配置会保存到 `sdkconfig`，该文件已被忽略。若需要团队共享默认值，可创建不含任何私密字段的 `sdkconfig.defaults`；不要把真实 Wi-Fi、Broker、设备标识或主题写入其中。

## 运行流程

```text
STM32 SENSOR_DATA
  → ESP32 校验 COBS/CRC
  → LINK_ACK（仅表示 UART 已接收）
  → MQTT QoS 1 发布
  → Broker PUBACK
  → 匹配原始 boot_id + record_id
  → CLOUD_ACK
  → STM32 标记 Flash Outbox 为 CLOUD_ACKED
```

网络不可用、MQTT 未连接、发布失败或 PUBACK 未到达时，不会产生 `CLOUD_ACK`。该行为是可靠上行设计的一部分，请勿改为“发布调用成功即确认”。

## 组件说明

| 路径 | 责任 |
| --- | --- |
| `main/` | NVS、事件循环、组件初始化顺序 |
| `components/network/` | Wi-Fi STA、自动重连、网络状态事件 |
| `components/mqtt_uplink/` | MQTT 连接、QoS 1 发布、PUBACK 映射 |
| `components/uart_link/` | UART、ESPLink 帧编解码、去重、ACK 与状态上报 |

## 接线与调试

| ESP32-C3 | STM32F411 | 说明 |
| --- | --- | --- |
| GPIO20 / UART1_RX | PA9 / USART1_TX | 交叉连接 |
| GPIO21 / UART1_TX | PA10 / USART1_RX | 交叉连接 |
| GND | GND | 必须共地 |

UART1 与 USB Serial/JTAG 控制台独立。若 ESPLink 未上线，优先检查交叉接线、共地、115200 波特率、3.3 V 电平和 ESP-IDF 监视器输出；日志中不得打印或截图公开私有配置。

## Git 注意事项

`ESP32C3/.gitignore` 已忽略 `build/`、`sdkconfig`、`managed_components/`、本地 ESP-IDF 状态、私钥和凭据目录。`dependencies.lock` 是可复现构建所需锁文件，应保留并提交。
