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

Only this `CLOUD_ACK` permits Outbox recovery. The user has explicitly
authorized the current runtime lookup/scheduling optimization described below,
but it does not change the Outbox record format, retry semantics, or the QoS1
-> PUBACK -> CLOUD_ACK chain.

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

The LVGL/UI implementation is now complete. The current target has run the
main UI successfully; values, link state, time and Logs are visible on the LCD.
Keep the fixed touch calibration above when moving to another board or revising
the touch driver; no further LVGL feature work is currently planned.

## 4. Current UI behaviour and data boundary

The UI task is created as `UiApp_Task` in `Core/Src/freertos.c`, with a 1536
word FreeRTOS stack and Normal priority. Only this task may call LVGL APIs.

Main Monitor page:

- English-only text.
- Temperature, humidity and illuminance cards.
- Each item shows `Valid`/`Invalid`; an invalid value displays `--`.
- `Time Since Boot` is the STM32 uptime formatted as `HH:MM:SS` and updates
  independently once per second; it is not the sensor sample timestamp.
- ESPLink state comes directly from `ESPLink_IsOnline()` and displays
  `ESP32 Online` or `ESP32 Offline`.
- A `Logs` button enters the log page.

Logs page:

- A `Back` button returns to the main page.
- Shows at most 11 newest entries, newest first.
- There is intentionally no history scrolling.
- Timestamps are STM32 uptime formatted as `HH:MM:SS`.

`LV_USE_FLOAT=1` is enabled because the cards use LVGL's builtin `%f` formatter
for temperature, humidity and illuminance text.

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
and CRC before adding it to a protected RAM cache of the newest 11 entries.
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

### Runtime Outbox replay and Cloud ACK lookup

The startup scan of the complete 7 MiB Outbox remains intentionally intact for
recovery. Runtime full-region scans have been removed from normal replay and
Cloud ACK handling:

- `s_unacked_count_per_sector[1792]` is reconstructed during startup scan and
  tracks valid `COMMITTED` records per 4 KiB Outbox sector. It is incremented
  after a successful new record commit, decremented only after a verified
  `CLOUD_ACKED` transition, and cleared when that sector is erased/reclaimed.
- If all sector counts are zero, the once-per-second replay check does no P25Q64
  reads.
- `Flash_ReplayStep()` scans at most 16 64-byte slots per invocation and then
  the Flash task delays one RTOS tick. It uses the sector counts to skip sectors
  without pending records. It still queues at most one replay record per
  second.
- A 32-entry RAM cache maps recently queued `boot_id + record_id` pairs to
  their Flash slot. A cache-hit `CLOUD_ACK` validates that one record, writes
  state `0xFC`, reads back to validate it, and only then decrements its sector
  count.
- A cache-miss `CLOUD_ACK` is **not dropped**. `FlashAckSearch_t` performs a
  priority, resumable lookup over sectors with nonzero counts, again at no more
  than 16 Flash slots per step with a one-tick delay between steps. New replay
  is paused while this ACK search is active.
- The Flash event queue was enlarged from 16 to 32 entries to buffer events
  during a cache-miss ACK lookup.

This optimization preserves the sole recovery condition:

```text
Broker PUBACK -> ESP32 CLOUD_ACK -> verified STM32 state transition to CLOUD_ACKED
```

`Flash_FindFreeSlot()` and `Flash_ReclaimSector()` still contain their existing
whole-region scans; they occur only when seeking space or when the Outbox is
full, and are intentionally out of the scope of this runtime replay fix.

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
cmake --build build/Debug --target iotgateway --parallel 16
RAM:   88488 B / 128 KiB (67.51%)
FLASH: 367308 B / 512 KiB (70.06%)
```

`build/Debug/iotgateway.elf` is generated. The scoped check
`git diff --check -- UI/ui_app.c Flash/flash.c` has no whitespace errors; Git
may print existing LF-to-CRLF conversion warnings. Ninja may print
`premature end of file; recovering`, but the final link and memory report above
succeeded.

ESP-IDF's `idf.py` was not available in this host environment, so the ESP32-C3
source changes for log reporting have not been locally built in this session.

## 9. Working-tree and safety rules

- The current dirty worktree contains `.gitignore`, `Flash/flash.c`,
  `UI/ui_app.c`, and this context file. Preserve all existing modifications;
  do not overwrite or revert them.
- Do not use `git reset --hard`, `git checkout --`, or destructive cleanup.
- CubeMX files may be changed only in `USER CODE` regions or through independent
  modules.
- UART ISR callbacks may only notify/store small state; do not parse protocol,
  print, call LVGL or operate Flash there.
- Flash accesses belong to the Flash task. LVGL accesses belong to the UI task.
- Do not expose MQTT credentials, broker URI, UID or topic from Kconfig/sdkconfig.
- FreeRTOS dynamic heap is now `32768` bytes. It was increased because the UI
  task has a 1536-word (6144-byte) stack; do not reduce it without recalculating
  all dynamically allocated task stacks and TCBs.
- LVGL/UI work is complete. Future materially different work, MQTT fault fixes,
  Outbox format changes, or Flash log retention redesign still need explicit
  authorization.

## 10. Handoff prompt for the next agent

Read this `PROJECT_CONTEXT.md` first, then inspect the current dirty worktree
before making any change. This is an STM32F411 Modbus -> P25Q64 Flash Outbox ->
ESPLink -> ESP32-C3 QoS1 gateway: preserve the invariant that only MQTT Broker
PUBACK leads to ESP32 CLOUD_ACK and then STM32 Outbox recovery. LVGL 9.5,
ILI9341 SPI2, polled SPI5 touch, and the completed main monitor / latest-11
Logs UI are present; the STM32 CMake build succeeds. UI is the sole LVGL owner
and must read `Modbus_GetLatestData()` snapshots rather than consume
`sensor_data_queue`; UI must not access SPI Flash. `Time Since Boot` updates
once per second, and LVGL float formatting is enabled. Flash logs and ESPLink
`LOG_EVENT (0x14)` are a side channel. Runtime Outbox replay and cache-miss
CLOUD_ACK lookup are bounded to 16 Flash slots per work step and preserve the
PUBACK -> CLOUD_ACK -> CLOUD_ACKED rule. ESP-IDF compilation remains pending.
Do not fix MQTT or change reliable uplink semantics unless the user explicitly
asks. There is a known future task to make Flash event-log retention a correct
sector ring after its 1 MiB region fills.
