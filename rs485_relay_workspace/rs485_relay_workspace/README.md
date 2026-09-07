# RS485 -> ESP8266 -> TCP relay — PlatformIO workspace

Two separate PlatformIO projects, one per MCU on the RobotDyn MEGA+WiFi R3
board. They're separate because PlatformIO builds one toolchain per project
(avr-gcc for the Mega, xtensa for the ESP8266) — open each folder as its own
PlatformIO project (its own window, if using the IDE extension).

```
rs485_relay_workspace/
├── mega_relay/          <- ATmega2560 side
│   ├── platformio.ini
│   └── src/main.cpp
├── esp_relay/            <- ESP8266 side
│   ├── platformio.ini
│   └src/main.cpp
└── README.md
```

## Building & uploading

From inside each project folder:

```bash
cd mega_relay
pio run -t upload      # build + flash the Mega
pio device monitor      # watch the [ESP] debug lines + [ESP<-TCP]

cd ../esp_relay
pio run -t upload      # build + flash the ESP8266
```

If PlatformIO doesn't auto-detect the CH340 serial port, uncomment and set
`upload_port` / `monitor_port` in the relevant `platformio.ini` (e.g.
`/dev/ttyUSB0` on Linux, `COM5` on Windows).

## DIP switches — flashing vs. running

This board has an 8-position DIP switch that routes the single USB-serial
(CH340G) to either MCU, or links the two MCUs to each other. The exact
silkscreen labels vary a bit between original RobotDyn boards and clones, so
check the sticker/printing on your specific board, but the pattern is
consistently three states:

1. **USB ↔ Mega2560** — for flashing `mega_relay`. Normal position for most
   Arduino work.
2. **USB ↔ ESP8266** — for flashing `esp_relay`. Some boards also need you
   to hold the on-board **"Mode"** button as the upload starts if it doesn't
   drop into flash mode on its own (same as manually pulling GPIO0 low on a
   bare ESP-12E).
3. **Mega2560 ↔ ESP8266** — normal *operating* position, so the two chips'
   UARTs are cross-wired to each other. This is the mode the relay actually
   runs in day-to-day, after both sides are flashed.

Flash the Mega first (switch state 1), then the ESP (switch state 2, holding
Mode if needed), then flip to state 3 and power-cycle the board to run the
relay for real.

Nothing else in the code depends on the switch position — it's purely a
"who does the USB port talk to right now" selector.

## Accessing the Embedded Web Dashboard

Unlike earlier iterations that required running `dashboard_server.py` on a laptop, the **ESP8266 now directly hosts its own web dashboard on HTTP port 80**.

1. Watch the Mega's USB serial monitor (`pio device monitor`) for the ESP's debug line:
   ```
   [ESP] {"debug":{"wifi":"connected","ip":"192.168.1.103","url":"http://192.168.1.103/","rssi":-55}}
   ```
2. Open any web browser on your phone, tablet, or laptop connected to the same Wi-Fi network and navigate to:
   ```
   http://<ESP_IP>/   (e.g., http://192.168.1.103/)
   ```
3. The dashboard will load instantly and display:
   - **Stream Rate (FPS)** (target: ~15 frames/sec)
   - **Time Since Last Frame** (pipe latency monitor)
   - **Total Frames & Bytes**
   - **LRC Checksum Pass/Fail Count**
   - **Wi-Fi Signal (RSSI) & System Heap**
   - **Live scrolling table of decoded Modbus-ASCII frames** with LRC pass/fail badges

---

## FreeRTOS Multi-Tasking Architecture (Mega Side)

The ATmega2560 firmware is powered by **FreeRTOS** (`feilipu/FreeRTOS`), completely decoupling frame acquisition, transmission, and logging:

1. **`TaskRS485In` (Priority 3 - High)**:
   - When `SIMULATE_RS485 = 1`: Generates canned Modbus-ASCII test frames using `vTaskDelayUntil` at precise ~67ms intervals (~15 fps).
   - When `SIMULATE_RS485 = 0`: Ingests raw bytes from the RS485 transceiver (`Serial1`), frames lines, and queues them into `xQueueRS485ToEsp`.
   - Never starved by USB console prints or Wi-Fi delays.
2. **`TaskEspTx` (Priority 2 - Medium)**:
   - Pulls frames from `xQueueRS485ToEsp` and streams them over `Serial3` (`ESP_LINK`) to the onboard ESP8266.
3. **`TaskEspRx` (Priority 2 - Medium)**:
   - Listens on `Serial3` for incoming debug telemetry, IP assignments, and heartbeat JSON from the ESP8266.
   - Pushes formatted messages into `xQueueConsole`.
4. **`TaskUsbConsole` (Priority 1 - Low)**:
   - Drains `xQueueConsole` and prints to USB `Serial`.
   - If your PC's serial monitor is closed or paused, debug logs are dropped gracefully without stalling the high-priority relay stream.

---

## Non-Blocking Architecture (ESP8266 Side)

1. **2048-Byte UART RX Buffer**:
   - Configured via `Serial.setRxBufferSize(2048)` before `Serial.begin()`.
   - Prevents hardware UART FIFO overruns while the CPU is serving HTTP requests.
2. **WiFi Modem Sleep Disabled**:
   - `WiFi.setSleepMode(WIFI_NONE_SLEEP)` keeps the 802.11 radio permanently awake, eliminating latency spikes and bursty packet delivery.
3. **Continuous Debug Telemetry Streaming to Mega**:
   - The ESP streams status lines back to the Mega over Serial:
     - `{"debug":{"wifi":"connecting"}}`
     - `{"debug":{"wifi":"connected","ip":"...","url":"http://.../","rssi":...}}`
     - Heartbeat every 2 seconds: `{"debug":{"status":"running","fps":...,"frames":...,"lrc_ok":...}}`


## Buffer size note

`mega_relay/platformio.ini` raises `SERIAL_RX_BUFFER_SIZE` /
`SERIAL_TX_BUFFER_SIZE` to 256 bytes via `build_flags`. That's a compiler
flag rather than a `#define` in the source because the AVR core's serial
buffer arrays are sized when `HardwareSerial.h` itself is compiled — a
`#define` in `main.cpp` is too late to affect it. If you still see gaps in
the relayed data under heavy RS485 traffic, that's the first knob to try
turning up further (e.g. 512), keeping in mind the Mega only has 8KB of
SRAM total across all six UARTs plus your own variables.
