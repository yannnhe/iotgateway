# STM32F411 Modbus MQTT 工业边缘网关

本项目是一个面向长期运行场景的双 MCU 边缘网关：STM32F411 轮询 RS485/Modbus 设备，将采样结果先可靠落盘到 P25Q64 外置 Flash，再经 UART ESPLink 发送给 ESP32-C3；ESP32-C3 通过 Wi-Fi 使用 MQTT QoS 1 上报云端。

项目包含 STM32F411 固件、ESP32-C3 ESP-IDF 工程、ILI9341 触摸监控界面、Flash 日志、三色诊断灯和独立看门狗。ESP32-C3 侧的详细构建与配置说明见 [ESP32C3/README.md](ESP32C3/README.md)。

## 系统架构

```text
RS485 / Modbus
      │
      ▼
STM32F411 ── P25Q64 Flash Outbox ── ESPLink (UART / COBS / CRC16) ── ESP32-C3 ── Wi-Fi ── MQTT Broker
      │                                                                                         │
      └──── ILI9341 + SPI5 轮询触摸 + 3 色诊断灯 ◄── Flash 事件日志 ◄── LOG_EVENT (旁路) ────────┘
```

### 可靠性边界

Outbox 记录只有满足下列完整链路后，STM32 才会将它标为 `CLOUD_ACKED` 并允许后续回收：

```text
MQTT QoS 1 Broker PUBACK
  → ESP32-C3 CLOUD_ACK
  → STM32 验证匹配记录并写入 CLOUD_ACKED
```

`LINK_ACK` 仅表示 ESP32 已接收 UART 数据，网络断开、MQTT 重连、发布失败或 ACK 超时均不能替代 `CLOUD_ACK`。移植或修改时必须保持该边界。

## 主要功能

- RS485/Modbus RTU 轮询温湿度与光照设备，采样周期 10 秒。
- P25Q64 的 7 MiB 可靠 Outbox：启动完整恢复扫描、未确认记录补发、缓存未命中 `CLOUD_ACK` 的分片查找。
- ESPLink：COBS 帧定界、CRC-16/CCITT-FALSE、HELLO、`LINK_ACK`、`CLOUD_ACK`、网络状态和日志事件。
- ESP32-C3：Wi-Fi 自动重连、MQTT 3.1.1 QoS 1、`retain=false`、Broker PUBACK 与 STM32 记录一一匹配。
- 1 MiB Flash 环形事件日志：32 B 固定记录、提交状态与 CRC 校验、掉电恢复、按 4 KiB 扇区淘汰最旧日志。
- 320×240 ILI9341 监控页和最新 11 条日志页；SPI5 轮询触摸。
- 三色 LED 诊断与 IWDG 任务健康监督。

## 目录说明

| 路径 | 内容 |
| --- | --- |
| `Core/` | STM32CubeMX 生成的启动、时钟、外设和 FreeRTOS 入口 |
| `Modbus/` | RS485/Modbus 轮询和发布快照 |
| `Flash/` | P25Q64 驱动、可靠 Outbox、环形日志 |
| `ESPLink/` | STM32 UART 协议端 |
| `ESP32C3/` | ESP-IDF 网关工程 |
| `UI/` | ILI9341、触摸、LVGL 端口和界面任务 |
| `Diagnostics/` | 三色 LED 状态显示 |
| `Watchdog/` | IWDG 监督任务 |
| `lvgl/` | LVGL 9.5 源码，STM32 CMake 构建所需 |

## 硬件连接

所有数字信号均为 3.3 V 逻辑；STM32、ESP32-C3、P25Q64、LCD、触摸和 RS485 收发器必须共地。

### STM32F411 引脚

| 功能 | STM32F411 引脚 | 说明 |
| --- | --- | --- |
| P25Q64 CS | PA4 | SPI1 片选 |
| P25Q64 SCK / MISO / MOSI | PA5 / PA6 / PA7 | SPI1 |
| Flash 整片擦除请求 | PB1 | 内部下拉输入；仅在启动时采样 |
| RS485 DE/RE | PA1 | 连接收发器方向控制脚 |
| RS485 TX / RX | PA2 / PA3 | USART2，9600、8N1 |
| ESPLink TX / RX | PA9 / PA10 | USART1，115200、8N1、无流控 |
| LCD SPI SCK / MISO / MOSI | PB13 / PB14 / PB15 | SPI2 |
| LCD CS / DC / RST / BL | PB12 / PB6 / PA8 / PA11 | 背光高电平点亮 |
| 触摸 SPI SCK / MISO / MOSI | PB0 / PA12 / PB8 | SPI5，轮询方式 |
| 触摸 CS | PB7 | 低有效 |
| 绿 / 黄 / 红 LED | PB3 / PB4 / PB5 | 低有效 |

P25Q64 的电源、`/WP`、`/HOLD` 按器件数据手册接到可靠的 3.3 V 逻辑电平。RS485 总线末端应按现场拓扑配置终端电阻和偏置；不要把 MCU 的 PA2/PA3 直接接到 A/B 总线。

### STM32F411 与 ESP32-C3

| STM32F411 | ESP32-C3 | 说明 |
| --- | --- | --- |
| PA9 / USART1_TX | GPIO20 / UART1_RX | 交叉连接 |
| PA10 / USART1_RX | GPIO21 / UART1_TX | 交叉连接 |
| GND | GND | 必须共地 |

ESP32-C3 的 UART1 与 USB Serial/JTAG 控制台独立。两端均为 3.3 V UART，禁止接入 5 V TTL。

### PB1 整片擦除警告

PB1 在复位/启动时为高电平，会擦除完整 8 MiB P25Q64：包括 1 MiB 日志区和 7 MiB 可靠 Outbox。正常运行时应保持低电平；只有确认允许丢弃所有未上云数据时才拉高后重启。

## Flash 分区与日志

| 地址范围 | 大小 | 用途 |
| --- | ---: | --- |
| `0x000000–0x0FFFFF` | 1 MiB | 环形 Flash 事件日志 |
| `0x100000–0x7FFFFF` | 7 MiB | 可靠 Outbox |

日志区每条记录 32 B，每个 4 KiB 扇区容纳 128 条。写指针进入已使用扇区时，仅擦除该最旧扇区；启动后按写指针反向恢复最新 11 条。日志是诊断旁路，不参与 Outbox 确认与重试语义。

## STM32 构建与烧录

### 环境

- CMake 3.22 或更新版本
- Ninja
- `arm-none-eabi-gcc` 工具链
- STM32CubeMX（仅在需要重新生成外设配置时）
- ST-LINK 或兼容 SWD 调试器

项目提供 CMake Preset：

```powershell
cmake --preset Debug
cmake --build --preset Debug --parallel
```

输出文件位于 `build/Debug/iotgateway.elf`。也可使用 STM32CubeIDE、Keil 或其他支持 STM32F411 的工具完成烧录；重新生成 CubeMX 代码时，只能修改 `USER CODE` 区域或独立模块。

## ESP32-C3 构建、烧录与配置

ESP32-C3 使用 ESP-IDF。安装 ESP-IDF 并加载其环境后：

```sh
cd ESP32C3
idf.py set-target esp32c3
idf.py menuconfig
idf.py build
idf.py -p <串口设备> flash monitor
```

在 `menuconfig` 中填写 Wi-Fi 与 MQTT 的私有配置。请使用实际部署参数，不要将生成的 `sdkconfig`、凭据头文件、私钥或私有配置目录提交到 Git。详见 [ESP32C3/README.md](ESP32C3/README.md)。

## 诊断灯与看门狗

| LED | 含义 |
| --- | --- |
| 绿灯 | 系统运行心跳，约每 500 ms 改变一次状态 |
| 黄灯 | ESPLink 离线、MQTT 未连接或 Outbox 持续积压时闪烁 |
| 红灯 | Flash 严重故障或关键任务健康检查失败后锁定 |

IWDG 只监督 Modbus、Flash Outbox 和 ESPLink 三个关键任务：监督任务每秒检查一次，任一任务超过 15 秒未报告进展即锁定红灯并停止喂狗。UI/LVGL 任务不在 IWDG 复位判定范围内，避免 LCD 或触摸异常反复重启数据网关。

## 移植指南与注意事项

### STM32 硬件变更

- 若修改 SPI、UART、GPIO 或 DMA，请同时更新 CubeMX 配置、生成代码和本 README 的接线表。
- 更换外置 Flash 时，确认容量至少为 8 MiB、扇区擦除粒度与驱动兼容；不要改变 Outbox 的分区起点、记录格式或状态位含义。
- 更换 LCD 或触摸控制器时，保留 LVGL 单任务所有权；当前触摸标定为 X `170..1900`、Y `190..1900`、交换 XY 且镜像两轴。
- UI 只能调用 `Modbus_GetLatestData()` 读取完整发布快照；不得消费 `sensor_data_queue`，不得直接访问 SPI Flash。

### 通信与可靠性变更

- ESPLink 两端必须同步修改版本、帧格式、COBS、CRC 和消息定义。
- 不得用 UART `LINK_ACK`、网络在线状态或任意 MQTT 事件替代 Broker PUBACK 后的 `CLOUD_ACK`。
- STM32 侧必须先设置 ESPLink 任务句柄，再启动 USART1 DMA 接收；不要将接收启动移回 `ESPLink_Init()`。
- Flash 访问只属于 Flash 任务；UART ISR 只允许通知或保存小型状态，不能解析协议、操作 Flash 或调用 LVGL。

### 长期运行

- IWDG 使用 LSI 时钟，实际超时时间受 LSI 误差影响；勿将关键任务正常最长处理时间设得接近 15 秒窗口。
- Outbox 启动恢复会完整扫描 7 MiB；IWDG 已安排在该初始化完成、任务创建之后才启动。
- 日志为固定容量环形区，只保留最近历史；它不能替代可靠 Outbox。

## Git 发布与安全

- 根 `.gitignore` 不再忽略 `lvgl/`，发布时应将其源码一并提交，否则 STM32 CMake 构建不完整。
- `ESP32C3/.gitignore` 忽略 ESP-IDF 构建目录、`sdkconfig`、本地密钥与凭据目录；`dependencies.lock` 应保留以获得可复现依赖版本。
- 不要提交 Wi-Fi 密码、Broker 地址、设备标识、上行主题、私钥、证书私钥或任何真实 `sdkconfig`。

## 首次联调检查

1. 正常启动前确认 PB1 为低电平。
2. 分别烧录 STM32F411 与 ESP32-C3 固件，确认两端 UART 接线交叉且共地。
3. 在 ESP-IDF `menuconfig` 配置私有 Wi-Fi/MQTT 参数后烧录 ESP32-C3。
4. 检查 LCD 主页面显示 ESP32 Online、传感器数据有效性和运行时间。
5. 在日志页确认启动、Modbus、ESPLink 与 MQTT 事件。
6. 断开网络并恢复，确认黄灯诊断、Outbox 积压和后续云确认恢复符合预期。
