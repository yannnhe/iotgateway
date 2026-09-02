# IoT Gateway Project Context

## 1. Project and reliability boundary

This project is an STM32F411-based RS485/Modbus edge gateway. Its reliable
uplink path is:

```text
Modbus -> STM32 Flash Outbox -> ESPLink (UART / COBS / CRC16) -> ESP32-C3 -> MQTT
```

The reliability rule must not be weakened:

```text
MQTT QoS 1 Broker PUBACK
  -> ESP32 CLOUD_ACK
  -> STM32 marks the matching Flash Outbox record CLOUD_ACKED
```

Only this `CLOUD_ACK` permits Outbox recovery. Do not change the Outbox record
format, retry semantics, or the QoS1 -> PUBACK -> CLOUD_ACK chain while working
on LVGL, unless the user explicitly authorizes it.

## 2. Current STM32/ESPLink status

- STM32 Modbus polling, P25Q64 Flash Outbox startup scan, replay, and Cloud ACK
  recovery are implemented.
- ESPLink uses COBS framing with a `0x00` delimiter and CRC-16/CCITT-FALSE.
  The relevant messages are `HELLO`, `HELLO_ACK`, `SENSOR_DATA`, `LINK_ACK`,
  `CLOUD_ACK`, `NETWORK_STATUS`, and the newly added `LOG_EVENT (0x14)`.
- The ESP32 uses Wi-Fi and `esp-mqtt` with MQTT 3.1.1, QoS 1 and `retain=false`.
  Its normal data lifecycle has previously been verified using a local Mosquitto
  broker.
- Keep the USART1 receive startup ordering fix: `ESPLink_Task()` must first set
  `s_task_handle`, then call `ESPLink_StartReceive()`. Do not move receive
  startup back into `ESPLink_Init()`.
- MQTT fault fixing is currently out of scope. MQTT lifecycle events are still
  deliberately forwarded into the Logs page.

## 3. LVGL implementation status

LVGL 9.5.0 stable is stored in `lvgl/`. The STM32 now has a new `UI/` module:

| File | Responsibility |
|---|---|
| `UI/CMakeLists.txt` | Builds the required LVGL 9.5 subset and the `ui` library. |
| `UI/lcd_ili9341.c` | ILI9341 initialization and RGB565 area flush over SPI2. |
| `UI/touch_spi.c` | Polled SPI5 resistive-touch input and fixed coordinate mapping. |
| `UI/lvgl_port.c` | LVGL display, draw buffer, flush callback, tick and input port. |
| `UI/ui_app.c` | Main monitor screen, Logs screen, and the only LVGL-owning task. |
| `UI/include/lv_conf.h` | Product LVGL configuration. |

Hardware configuration:

```text
ILI9341: 320x240, landscape, RGB565
LCD SPI2: PB13/SCK, PB15/MOSI, PB14/MISO, PB12/CS
LCD control: PB6/DC, PA8/RST, PA11/BL (high = on; no PWM)
Touch SPI5: PB0/SCK, PB8/MOSI, PA12/MISO, PB7/CS
Touch: polling only; no interrupt input
```

The ILI9341 initialization is based on the vendor/example parameters and uses
MADCTL `0x68` for landscape/BGR. Touch uses the accepted fixed calibration:

```text
X: 170..1900, Y: 190..1900, swap X/Y, mirror both axes
```

No hardware display or touch test has been performed yet. Verify colour order,
landscape direction and touch calibration on the target board before treating
the UI as hardware-complete.

## 4. Current UI behaviour and data boundary

The UI task is created as `UiApp_Task` in `Core/Src/freertos.c`, with a 1536
word FreeRTOS stack and Normal priority. Only this task may call LVGL APIs.

Main Monitor page:

- English-only text.
- Temperature, humidity and illuminance cards.
- Each item shows `Valid`/`Invalid`; an invalid value displays `--`.
- Sample timestamp is the STM32 uptime tick formatted as `HH:MM:SS`.
- ESPLink state comes directly from `ESPLink_IsOnline()` and displays
  `ESP32 Online` or `ESP32 Offline`.
- A `Logs` button enters the log page.

Logs page:

- A `Back` button returns to the main page.
- Shows at most 10 newest entries, newest first.
- There is intentionally no history scrolling.
- Timestamps are STM32 uptime formatted as `HH:MM:SS`.

The UI must not consume `sensor_data_queue`: a FreeRTOS queue is destructive
for receivers. Modbus now publishes a completed snapshot through:

```c
bool Modbus_GetLatestData(SensorData_t *data);
```

`s_latest_data` is the Modbus task's working sample. After the whole poll and
Outbox submission, it copies to `s_published_data` under a critical section and
sets `s_latest_data_available`. UI reads only that published snapshot, so it
cannot steal queue data or observe a half-updated sample.

## 5. Flash event log implementation

The P25Q64 partition is now:

```text
0x000000 .. 0x0FFFFF  Flash event log (1 MiB)
0x100000 .. 0x7FFFFF  Reliable Flash Outbox (7 MiB; unchanged)
```

Flash event logs use fixed 32-byte records with magic, event type, commit state,
STM32 tick, generic argument and CRC16. Public APIs are:

```c
BaseType_t Flash_LogSubmit(FlashLogEventType_t type, uint32_t argument,
                           TickType_t wait_ticks);
uint32_t Flash_LogGetLatest(FlashLogEntry_t *entries, uint32_t capacity);
```

All writers submit events to the Flash task queue. `Flash_AppendLog()` is called
only by the Flash task. It writes the record first with state `0xFF`, then writes
the one-byte committed state `0xFE`, reads it back and validates magic/state/type
and CRC before adding it to a protected RAM cache of the newest 10 entries.
`Flash_LogGetLatest()` copies this cache; UI never accesses SPI Flash directly.

Recorded event types include: system boot; Modbus temperature/humidity and light
failure/recovery; Outbox overwrite and write failure; ESPLink online/offline/ACK
timeout; MQTT connected/disconnected/reconnecting/publish failure/PUBACK.

`FLASH_LOG_EVENT_OUTBOX_OVERWRITE` is retained. It records that the Outbox was
full and the reclaim logic had to erase the sector containing the oldest
not-yet-cloud-acknowledged record. Its argument is that overwritten `record_id`.

Known log-retention limitation: when the 1 MiB log region first fills, the
current code erases only its first 4 KiB sector and restarts at slot zero. This
is not yet a complete sector-ring implementation; after that sector fills,
subsequent slots are not necessarily erased. It is not a current build blocker,
but must be redesigned as a proper sector ring before relying on infinite log
retention. Do not silently alter this behaviour without discussing it with the
user.

## 6. ESPLink and ESP32 additions for logging

`LOG_EVENT (0x14)` is a side-channel event frame; it does not participate in
sensor delivery, Outbox acknowledgement, retry or recovery.

```text
ESP32 MQTT/connection event
  -> uart_link_report_log(event, argument)
  -> ESPLink LOG_EVENT frame (1-byte type + 4-byte argument)
  -> STM32 ESPLink_HandleLogEvent()
  -> Flash_LogSubmit()
  -> Flash log/RAM cache/UI Logs page
```

STM32 ESPLink also logs its own online transition, offline transition and final
LINK_ACK timeout. MQTT disconnect emits both `MQTT_DISCONNECTED` and
`MQTT_RECONNECTING` log events on the ESP32 side.

## 7. LVGL source retention/build policy

The whole official `lvgl/` directory is currently retained for reference, but
`UI/CMakeLists.txt` builds only the needed core/software-rendering infrastructure,
default theme, builtin allocator/string/sprintf, Montserrat 14/20 fonts, Flex,
and Button/Label/List. LVGL requires some image decoder/cache infrastructure at
initialization even though no image widget is enabled.

Do not delete arbitrary files under `src/core`, `src/display`, `src/draw`,
`src/indev`, `src/misc` or `src/tick`. They contain indirect LVGL dependencies.
Potential disk-only cleanup candidates are `demos/`, `examples/`, `src/drivers/`,
`src/debugging/`, `src/others/`, unused widget/theme/font/platform-backend
directories, and unused libraries except `src/libs/bin_decoder/`. Deleting
source files does not reduce firmware size unless CMake is also changed and the
result is rebuilt successfully.

## 8. Build and verification

The STM32 CMake build has succeeded:

```text
cmake --build build/Debug --parallel 4
RAM:   68736 B / 128 KiB (52.44%)
FLASH: 360240 B / 512 KiB (68.71%)
```

`build/Debug/iotgateway.elf` is generated. `git diff --check` has no whitespace
errors (Git may print existing CRLF conversion warnings).

ESP-IDF's `idf.py` was not available in this host environment, so the ESP32-C3
source changes for log reporting have not been locally built in this session.

## 9. Working-tree and safety rules

- The worktree contains uncommitted user/task changes, including the new `UI/`
  directory and changes in `CMakeLists.txt`, `Core`, `Flash`, `Modbus`, `ESPLink`
  and `ESP32C3`. Preserve unrelated modifications.
- Do not use `git reset --hard`, `git checkout --`, or destructive cleanup.
- CubeMX files may be changed only in `USER CODE` regions or through independent
  modules.
- UART ISR callbacks may only notify/store small state; do not parse protocol,
  print, call LVGL or operate Flash there.
- Flash accesses belong to the Flash task. LVGL accesses belong to the UI task.
- Do not expose MQTT credentials, broker URI, UID or topic from Kconfig/sdkconfig.
- The user has now authorized LVGL/UI implementation, but future materially
  different work still needs explicit authorization.

## 10. Handoff prompt for the next agent

Read this `PROJECT_CONTEXT.md` first, then inspect the current dirty worktree
before making any change. This is an STM32F411 Modbus -> P25Q64 Flash Outbox ->
ESPLink -> ESP32-C3 QoS1 gateway: preserve the invariant that only MQTT Broker
PUBACK leads to ESP32 CLOUD_ACK and then STM32 Outbox recovery. LVGL 9.5,
ILI9341 SPI2, polled SPI5 touch, a main monitor page and a latest-10 Logs page
are already implemented and the STM32 CMake build succeeds. UI is the sole
LVGL owner and must read `Modbus_GetLatestData()` snapshots rather than consume
`sensor_data_queue`; UI must not access SPI Flash. Flash logs and ESPLink
`LOG_EVENT (0x14)` are added as a side channel. Hardware LCD/touch testing and
ESP-IDF compilation remain pending. Do not fix MQTT or change reliable uplink
semantics unless the user explicitly asks. There is a known future task to make
Flash event-log retention a correct sector ring after its 1 MiB region fills.
