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

## Connecting to the relay

Watch the Mega's USB serial monitor for a line like:

```
[ESP] {"debug":{"wifi":"connected","ip":"192.168.1.103","port":9999,"tcp_endpoint":"192.168.1.103:9999"}}
```

`tcp_endpoint` is the full `ip:port` to connect a TCP client to - e.g.
`python3 tcp_relay_test.py 192.168.1.103 9999`, or `nc 192.168.1.103 9999`.

**Don't paste that into a browser.** This is a raw TCP socket, not a web
server - a browser defaults to port 80 and speaks HTTP, neither of which
this understands. Typing just the IP (no port) gets you `ERR_CONNECTION_REFUSED`
because nothing is listening on port 80; even with `:9999` appended, a
browser still won't render anything useful since there's no HTTP response
being sent. Use `tcp_relay_test.py`, `netcat`, or a telnet client instead.

## Testing without a physical RS485 device

`mega_relay/src/main.cpp` has a `SIMULATE_RS485` switch at the top:

```cpp
#define SIMULATE_RS485 1   // 1 = send canned test frames, 0 = relay real RS485
```

With it set to `1` (the current default), the Mega ignores the RS485 bus
entirely and instead sends a table of 36 canned frames to the ESP, one every
`SIM_INTERVAL_MS` (200 ms by default), cycling through the list on repeat.
Each frame goes out with the same CRLF line framing a real RS485 device
would use, so the ESP and anything downstream (the TCP test client, a
dashboard) can't tell the difference - it's a drop-in stand-in for the real
bus. The Mega also echoes each simulated frame to the USB serial monitor as
`[SIM] ...` so you can watch it alongside the `[ESP]` debug lines.

Once you've confirmed the ESP link and dashboard are receiving data
correctly, flip `SIMULATE_RS485` back to `0`, re-flash the Mega, and it goes
back to relaying whatever's actually on the RS485 bus.

## Bursty delivery ("stalls, then a big chunk arrives, repeat")

If data isn't corrupted or dropped but arrives in bursts - quiet for a
second or two, then a chunk of several frames all at once, repeating -
that's WiFi modem sleep, not a bug in the relay logic. ESP8266 station
mode powers the radio down between periodic wake windows by default to
save energy. Outgoing TCP data queued during a sleep window doesn't
actually go over the air until the radio wakes, so instead of each frame
going out as it's produced, they pile up and burst out together on each
wake cycle.

`esp_relay/src/main.cpp` now calls `WiFi.setSleepMode(WIFI_NONE_SLEEP)`
right after `WiFi.mode(WIFI_STA)`, keeping the radio continuously active.
This costs some extra power draw, which doesn't matter on a mains-powered
board like this one, in exchange for consistent, near-real-time delivery
instead of duty-cycled bursts.

## Diagnosing a stall + garbled fragments from the dashboard log

If the dashboard log ever shows a multi-second jump in "time since last
frame" followed by a handful of short, garbled entries (e.g. a fragment
like `F126` that's actually just the tail end of a real frame, flagged
"missing leading ':'"), that's a specific, diagnosable pattern:

`client.print()` / `client.write()` on the ESP8266 core are **blocking**
calls. If the TCP connection is even briefly slow - weak WiFi, or the
receiving client not reading fast enough - the call can sit there for
seconds. While blocked, `loop()` never reaches the code that drains the
incoming Serial buffer from the Mega. The Mega keeps sending a new frame
on schedule regardless, that buffer fills, and incoming bytes get
silently dropped. When the write finally returns, whatever's left in the
buffer is a truncated tail-fragment of the last frame that arrived -
exactly the short garbled entries you'd see right after the gap.

`esp_relay/src/main.cpp` now checks `client.availableForWrite()` before
sending. If the TCP send buffer doesn't have room, it **drops** that
frame instead of blocking - `loop()` stays responsive, Serial keeps
getting drained on schedule, and a skipped live reading is a much better
trade-off than a stalled pipe and corrupted data. Drop counts show up in
the periodic `{"debug":{"tx_bytes":...,"tx_lines":...,"dropped_slow_client":...}}`
line on the Mega's USB serial monitor, so you can see how often it's
actually happening (occasional drops under real WiFi conditions are
normal; if `dropped_slow_client` climbs continuously, that points at a
weak/overloaded WiFi link rather than a firmware bug).

## Debug dashboard (fixes "stream stops after a few seconds")

If the raw stream dies after a few seconds of consistent output, the cause
was almost certainly in `esp_relay`: earlier versions wrote each byte to
the TCP client individually with Nagle's algorithm disabled
(`setNoDelay(true)`), turning every ~50-byte frame into ~50 separate TCP
packets. At 15 frames/sec that's several hundred tiny packets a second -
more than ESP8266's limited TCP send-buffer memory handles well for long,
which is a well-known way for the socket to silently stall.

`esp_relay/src/main.cpp` now buffers each incoming line fully before
sending it to the TCP client in a single write - cutting packet count by
roughly 50x. Re-flash the ESP to pick this up.

To make problems like this visible instead of just "the terminal stopped
scrolling", there's also a debug dashboard: `dashboard_server.py` (in the
same outputs as this workspace). It connects to the ESP's TCP port,
decodes each frame's envelope (address / function / byte count / LRC
checksum), and serves a live page at `http://localhost:8080` showing:

- connection status
- frames/sec
- **time since the last frame** - the key one for a stall; it should stay
  near 0, and visibly climbing means the pipe has stopped even if nothing
  else looks obviously wrong
- total frames/bytes
- LRC checksum pass/fail count - flags corrupted frames immediately
- a live scrolling log of the last 50 frames, with any decode/checksum
  failures highlighted

Run it with:

```bash
python3 dashboard_server.py 192.168.1.103 9999
```

(swap in whatever `tcp_endpoint` the ESP printed).

## Buffer size note

`mega_relay/platformio.ini` raises `SERIAL_RX_BUFFER_SIZE` /
`SERIAL_TX_BUFFER_SIZE` to 256 bytes via `build_flags`. That's a compiler
flag rather than a `#define` in the source because the AVR core's serial
buffer arrays are sized when `HardwareSerial.h` itself is compiled — a
`#define` in `main.cpp` is too late to affect it. If you still see gaps in
the relayed data under heavy RS485 traffic, that's the first knob to try
turning up further (e.g. 512), keeping in mind the Mega only has 8KB of
SRAM total across all six UARTs plus your own variables.
