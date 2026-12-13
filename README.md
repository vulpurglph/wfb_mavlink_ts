# wfb_mavlink_ts

A C++17 utility for measuring round-trip time (RTT), verifying bidirectional MAVLink packet delivery, and testing coordinated frequency hopping over the **WFB-NG** radio tunnel between a Ground Station (GS) and an airborne companion computer (Drone) based on **Raspberry Pi 5**.

## Purpose and Workflow

1. **Ground Station (`--mode gs`)** reads the current Raspberry Pi 5 OS monotonic uptime every **200 ms** (configurable) in nanosecond ticks (`CLOCK_MONOTONIC` via `std::chrono::steady_clock`), encodes it into a standard MAVLink v1 **`TIMESYNC`** frame (`msgid = 111`) with `tc1 = 0` and `ts1 = <GS ticks>`, and sends it to the local WFB-NG MAVLink tunnel endpoint (`127.0.0.1:14550`).
2. **Airborne Drone Module (`--mode drone`)** listens on `0.0.0.0:14550`, validates the incoming `TIMESYNC` frame (X.25 CRC-16 and request marker `tc1 == 0`), populates `tc1` with the drone's own monotonic OS uptime ticks, preserves `ts1` unchanged, and **immediately** echoes the frame back to the sender over the same tunnel.
3. **Ground Station** receives the echoed frame (`tc1 > 0`), matches `ts1` against its pending requests table, calculates the exact **RTT** in milliseconds, and logs the delivery confirmation.

### Coordinated Frequency Hopping (`--test-freq`)

When GS is started with `--test-freq`:
1. Both GS and Drone share an identical **24-entry** table of unique ALFA AWUS036ACH channels in the **5.15–5.85 GHz** grid (HT20, `BO` regdomain, no 2.4 GHz, no duplicates, excluding ch `144`), where every adjacent step (including wrap-around `23 -> 0`) is separated by **>= 200 MHz**.
2. On startup, both GS and Drone automatically query the current frequency/channel of `--iface` (`iw dev <iface> info`, with `ioctl(SIOCGIWFREQ)` fallback) and map it 1-to-1 to the unique index in the table (`ch 165 / 5825 MHz` resolves to index `[23]`, wrapping next to `[0]`).
3. Every **5 seconds** (configurable via `--freq-interval-ms`), GS embeds a frequency-switch command (`tc1 < 0` control tag) inside the same `TIMESYNC` packet carrying the current `ts1` timestamp.
4. Upon receiving the command, the Drone validates and syncs with the requested next index, sends a confirmation (`FREQ_SWITCH_ACK`, echoing `ts1` back), waits `--switch-delay-ms` (default `120 ms`) so the confirmation leaves WFB-NG on the old frequency, and switches its adapter (`iw dev <iface> set channel <ch> HT20`) to the next table entry.
5. Immediately upon receiving the confirmation, GS switches its adapter to the next table entry as well.
6. Both nodes continue exchanging `ts1` timestamps every 200 ms on the new frequency and repeat the switch 5 seconds later, wrapping back to index `0` after index `23`.

## Key Features

* **Zero Third-Party Dependencies:** Uses only C++17 STL and standard Linux POSIX/kernel APIs (`sys/socket.h`, `poll.h`, `arpa/inet.h`, `unistd.h`, `sys/wait.h`, `sys/ioctl.h`, `linux/wireless.h`). No external libraries (`Boost`, `pymavlink`, `c_library_v2`) are required.
* **Standalone MAVLink Codec:** Encodes MAVLink v1 (`0xFE`) and decodes both MAVLink v1 (`0xFE`) and MAVLink v2 (`0xFD`) frames with X.25 CRC-16 verification (`CRC_EXTRA = 34` for `TIMESYNC`), safely ignoring unrelated MAVLink messages (`HEARTBEAT`, `RADIO_STATUS`, etc.).
* **Echo Loop Prevention & In-Band Control:** Normal requests use `tc1 = 0`, normal echo replies use `tc1 > 0`, and coordinated frequency-switch commands/confirmations use signed negative magic tags inside `tc1 < 0` in the exact same `TIMESYNC` frame as `ts1`.
* **Bounded Memory on Link Loss:** Unacknowledged GS timestamps expire after 5 seconds and are capped at 1024 pending entries.
* **Graceful Shutdown:** Handles `SIGINT` and `SIGTERM` cleanly and prints session summary statistics on exit.

## Project Structure

```text
wfb_mavlink_ts/
├── CMakeLists.txt
├── README.md
├── inc/
│   ├── clock_utils.hpp      # Monotonic RPi5 OS uptime ticks (ns)
│   ├── config.hpp           # CLI argument parsing and node config
│   ├── drone_runner.hpp     # Airborne echo responder & delayed channel switcher
│   ├── freq_table.hpp       # 24-channel unique 5.8 GHz table (>=200 MHz step) & iw/ioctl switcher
│   ├── gs_runner.hpp        # GS sender loop, RTT tracker & freq switch initiator
│   ├── mavlink_codec.hpp    # MAVLink TIMESYNC codec (v1/v2, CRC-16, freq tags)
│   └── udp_transport.hpp    # RAII UDP socket wrapper with poll()
└── src/
    ├── clock_utils.cpp
    ├── config.cpp
    ├── drone_runner.cpp
    ├── freq_table.cpp
    ├── gs_runner.cpp
    ├── main.cpp             # Entry point and signal handlers
    ├── mavlink_codec.cpp
    └── udp_transport.cpp
```

## Shared 24-Channel 5.8 GHz Frequency Table

All 24 selected 5 GHz HT20 channels (`36..48`, `52..64`, `100..140`, `149..165`, excluding `144`) appear **exactly once** (zero duplicates) in randomized order such that adjacent frequencies differ by at least `200 MHz`. Entry `[23]` is `ch 165 (5825 MHz)`.

| Index | Channel | Frequency (MHz) | Step to Next (MHz) |
| --- | --- | --- | --- |
| 0 | 44 | 5220 | 320 |
| 1 | 108 | 5540 | 205 |
| 2 | 149 | 5745 | 225 |
| 3 | 104 | 5520 | 220 |
| 4 | 60 | 5300 | 360 |
| 5 | 132 | 5660 | 480 |
| 6 | 36 | 5180 | 585 |
| 7 | 153 | 5765 | 265 |
| 8 | 100 | 5500 | 200 |
| 9 | 140 | 5700 | 440 |
| 10 | 52 | 5260 | 380 |
| 11 | 128 | 5640 | 320 |
| 12 | 64 | 5320 | 240 |
| 13 | 112 | 5560 | 225 |
| 14 | 157 | 5785 | 205 |
| 15 | 116 | 5580 | 380 |
| 16 | 40 | 5200 | 400 |
| 17 | 120 | 5600 | 205 |
| 18 | 161 | 5805 | 525 |
| 19 | 56 | 5280 | 400 |
| 20 | 136 | 5680 | 440 |
| 21 | 48 | 5240 | 380 |
| 22 | 124 | 5620 | 205 |
| 23 | 165 | 5825 | 605 *(wrap to 0)* |

> **Hardware Warning:** Make sure wideband 5 GHz / 5.8 GHz antennas (5.15–5.85 GHz) are connected to both ports of each ALFA AWUS036ACH adapter before transmitting.

## System Requirements

* **Hardware / OS:** Raspberry Pi 5 running Raspberry Pi OS 64-bit (Debian Trixie) or any standard Linux host for local testing.
* **Toolchain:** `g++` with C++17 support, `cmake >= 3.16`.
* **Radio Link:** Configured `wfb-ng` services (`wifibroadcast@gs` on Ground Station and `wifibroadcast@drone` on Drone), `iw` utility, and `root` or passwordless `sudo` permissions for channel switching.

## Build Instructions

```bash
sudo apt update
sudo apt install -y cmake g++
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

The compiled binary will be located at `./build/wfb_mavlink_ts`.

## WFB-NG Configuration Before Running

1. **Drone configuration (`/etc/wifibroadcast.cfg`):**
   ```ini
   [drone_mavlink]
   peer = 'connect://127.0.0.1:14550'
   ```

2. **Ground Station configuration (`/etc/wifibroadcast.cfg`):**
   ```ini
   [common]
   mavlink_agg_timeout = 0.01

   [gs_mavlink]
   peer = 'listen://0.0.0.0:14550'
   fec_k = 1
   fec_n = 4
   ```
   Apply on GS (and set `mavlink_agg_timeout = 0.01` on Drone as well for ~25 ms RTT):
   ```bash
   sudo systemctl restart wifibroadcast@gs
   ```

3. **Free port `14550` and stop `channel-watchdog` during `--test-freq`:**
   ```bash
   # On Ground Station:
   sudo systemctl stop tx12-mavlink

   # On Drone:
   sudo systemctl stop tx12-recv
   sudo systemctl stop channel-watchdog
   ```

## Usage and CLI Options

| Flag | Description | Default (`gs`) | Default (`drone`) |
| --- | --- | --- | --- |
| `--mode <gs\|drone>` | Node role (`required`) | — | — |
| `--local-host <ip>` | Local IP address to bind | `0.0.0.0` | `0.0.0.0` |
| `--local-port <port>` | Local UDP port (`0` = ephemeral OS port) | `0` | `14550` |
| `--remote-host <ip>` | WFB-NG tunnel IP address | `127.0.0.1` | — *(replies to sender)* |
| `--remote-port <port>` | WFB-NG tunnel UDP port | `14550` | — *(replies to sender)* |
| `--interval-ms <ms>` | GS send interval in milliseconds | `200` | — |
| `--sys-id <id>` | MAVLink `System ID` | `255` | `1` |
| `--comp-id <id>` | MAVLink `Component ID` | `190` | `190` |
| `--test-freq` | Enable coordinated channel hopping every 5s | off | — |
| `--iface <name>` | Wi-Fi monitor interface for `iw` | `wlan1` | `wlan1` |
| `--freq-interval-ms <ms>` | Channel hop interval when `--test-freq` is set | `5000` | — |
| `--switch-delay-ms <ms>` | Drone delay after ACK before `iw` channel switch | — | `120` |
| `--dry-run-freq` | Simulate channel switches without calling `iw` | off | off |
| `--verbose` | Log every TX and ECHO packet | off | off *(every 5th)* |
| `--help`, `-h` | Display help message | — | — |

### Running With Coordinated Frequency Hopping (`--test-freq`)

On the **Drone**:
```bash
sudo ./build/wfb_mavlink_ts --mode drone --verbose
```

On the **Ground Station**:
```bash
sudo ./build/wfb_mavlink_ts --mode gs --test-freq --verbose
```

### Local Loopback Dry-Run Test (Without `wlan1`)

* Terminal 1 (Drone):
  ```bash
  ./build/wfb_mavlink_ts --mode drone --dry-run-freq --verbose
  ```
* Terminal 2 (Ground Station):
  ```bash
  ./build/wfb_mavlink_ts --mode gs --test-freq --dry-run-freq --verbose
  ```
* 