# wfb_mavlink_ts

A C++17 utility for measuring round-trip time (RTT), verifying bidirectional MAVLink packet delivery, and running coordinated or anti-jamming automatic frequency hopping over the **WFB-NG** radio tunnel between a Ground Station (GS) and an airborne companion computer (Drone) based on **Raspberry Pi 5**.

## Purpose and Workflow

1. **Ground Station (`--mode gs`)** reads the current Raspberry Pi 5 OS monotonic uptime every **200 ms** (configurable) in nanosecond ticks (`CLOCK_MONOTONIC` via `std::chrono::steady_clock`), encodes it into a standard MAVLink v1 **`TIMESYNC`** frame (`msgid = 111`) with `tc1 = 0` and `ts1 = <GS ticks>`, and sends it to the local WFB-NG MAVLink tunnel endpoint (`127.0.0.1:14550`).
2. **Airborne Drone Module (`--mode drone`)** listens on `0.0.0.0:14550`, validates the incoming `TIMESYNC` frame (X.25 CRC-16 and request marker `tc1 == 0`), populates `tc1` with the drone's own monotonic OS uptime ticks, preserves `ts1` unchanged, and **immediately** echoes the frame back to the sender over the same tunnel.
3. **Ground Station** receives the echoed frame (`tc1 > 0`), matches `ts1` against its pending requests table, calculates the exact **RTT** in milliseconds, and logs the delivery confirmation.

### Mode 1: Periodic Test Hopping (`--test-freq`)

Mutually exclusive with `--auto-freq`. When GS is started with `--test-freq`:
1. Both GS and Drone share an identical **24-entry** table of unique ALFA AWUS036ACH channels in the **5.15–5.85 GHz** grid (HT20, `BO` regdomain, no 2.4 GHz, no duplicates, excluding ch `144`), where every adjacent step (including wrap-around `23 -> 0`) is separated by **>= 200 MHz**.
2. On startup, both nodes query `--iface` (`iw dev <iface> info`, with `ioctl(SIOCGIWFREQ)` fallback) and map it 1-to-1 to its table index (`ch 165 / 5825 MHz` resolves to `[23]`).
3. GS stays on its initial channel until it receives the **very first ACK** from the Drone, after which it starts the **5-second** (`--freq-interval-ms`) periodic hopping timer.
4. Every 5 seconds, GS embeds a frequency-switch command (`tc1 < 0`) inside the `TIMESYNC` packet carrying `ts1`.
5. Drone replies with `FREQ_SWITCH_ACK`, waits `--switch-delay-ms` (default `120 ms`), and switches to the next table entry; GS switches immediately upon receiving the confirmation.

### Mode 2: Anti-Jamming Automatic Hopping (`--auto-freq`)

Mutually exclusive with `--test-freq`. Both GS and Drone are started with `--auto-freq`:

* **On Ground Station (`--mode gs --auto-freq`):**
  * On initial startup, GS remains on its initial frequency and **does not switch** until it receives the **very first ACK** from the Drone.
  * Once the first ACK is received, GS connects via non-blocking TCP to `wfb-server` JSON telemetry (`127.0.0.1:8103`) and monitors `RSSI` and `SNR` on `mavlink rx` / `video rx` streams.
  * When `RSSI` or `SNR` enters the red zone (`RSSI < -82 dBm` or `SNR < 8 dB` by default), GS immediately sends a frequency-switch command (`FreqSwitchReq` with `ts1`) to the Drone and switches to the next table frequency **without waiting for an ACK** (using a short `--gs-switch-delay-ms`, default `20 ms`, so `wfb_tx` flushes the command frame on the old channel first).
  * If GS receives **no timestamp ACK** from the Drone within **3 seconds** (`--auto-timeout-ms 3000`), GS automatically switches to the next table frequency.
  * Every confirmed timestamp ACK received from the Drone resets the 3-second timer.

* **On Drone (`--mode drone --auto-freq`):**
  * Upon receiving a frequency-switch command from GS, the Drone switches **immediately** to the next table frequency **without sending a switch ACK**.
  * If the Drone receives **no `timestamp` packet** from GS within **3 seconds** (`--auto-timeout-ms 3000`), it automatically switches to the next table frequency.
  * If no `timestamp` arrives on the new frequency for another 3 seconds, it automatically hops again through the table until link recovery.

## Key Features

* **Zero Third-Party Dependencies:** Uses only C++17 STL and standard Linux POSIX/kernel APIs (`sys/socket.h`, `poll.h`, `arpa/inet.h`, `unistd.h`, `sys/wait.h`, `sys/ioctl.h`, `linux/wireless.h`). No external libraries (`Boost`, `pymavlink`, `c_library_v2`, `nlohmann/json`) are required.
* **Standalone MAVLink & JSON Parsers:** Built-in MAVLink v1/v2 `TIMESYNC` codec (`CRC_EXTRA = 34`) and built-in non-blocking NDJSON parser for `wfb-server` port `8103`.
* **Stale-Stats Protection:** Ignores empty `rx_ant_stats` entries, ignores 1-second stats tagged with a previous channel frequency, and applies a 1.5 s red-zone cooldown after each switch to prevent double-hopping.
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
│   ├── drone_runner.hpp     # Airborne echo responder & freq-hop controller
│   ├── freq_table.hpp       # 24-channel unique 5.8 GHz table & iw/ioctl switcher
│   ├── gs_runner.hpp        # GS sender loop, RTT tracker & freq-hop controller
│   ├── mavlink_codec.hpp    # MAVLink TIMESYNC codec (v1/v2, CRC-16, freq tags)
│   ├── udp_transport.hpp    # RAII UDP socket wrapper with poll()
│   └── wfb_stats_client.hpp # Non-blocking TCP JSON telemetry client (:8103)
└── src/
    ├── clock_utils.cpp
    ├── config.cpp
    ├── drone_runner.cpp
    ├── freq_table.cpp
    ├── gs_runner.cpp
    ├── main.cpp             # Entry point and signal handlers
    ├── mavlink_codec.cpp
    ├── udp_transport.cpp
    └── wfb_stats_client.cpp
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

## Build Instructions

```bash
sudo apt update
sudo apt install -y cmake g++
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

The compiled binary will be located at `./build/wfb_mavlink_ts`.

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
| `--test-freq` | Periodic 5s hopping test (exclusive with `--auto-freq`) | off | — |
| `--auto-freq` | Anti-jamming auto-hopping (exclusive with `--test-freq`) | off | off |
| `--iface <name>` | Wi-Fi monitor interface for `iw` | `wfb0` | `wfb0` |
| `--freq-interval-ms <ms>` | Channel hop interval for `--test-freq` | `5000` | — |
| `--switch-delay-ms <ms>` | Drone delay after ACK before `iw` switch in `--test-freq` | — | `120` |
| `--gs-switch-delay-ms <ms>` | GS TX flush delay before `iw` switch in `--auto-freq` | `20` | — |
| `--auto-timeout-ms <ms>` | Link-loss timeout before auto-switch in `--auto-freq` | `3000` | `3000` |
| `--rssi-red <dbm>` | Red-zone RSSI threshold (`< value` triggers switch) | `-82` | — |
| `--snr-red <db>` | Red-zone SNR threshold (`< value` triggers switch) | `8` | — |
| `--stats-host <ip>` | WFB-NG JSON telemetry host | `127.0.0.1` | — |
| `--stats-port <port>` | WFB-NG JSON telemetry TCP port | `8103` | — |
| `--dry-run-freq` | Simulate channel switches without calling `iw` | off | off |
| `--verbose` | Log every TX and ECHO packet | off | off *(every 5th)* |
| `--help`, `-h` | Display help message | — | — |

### Running in Anti-Jamming Auto Mode (`--auto-freq`)

On the **Drone**:
```bash
sudo ./build/wfb_mavlink_ts --mode drone --auto-freq --verbose
```

On the **Ground Station**:
```bash
sudo ./build/wfb_mavlink_ts --mode gs --auto-freq --verbose
```

### Running in Periodic Test Mode (`--test-freq`)

On the **Drone**:
```bash
sudo ./build/wfb_mavlink_ts --mode drone --verbose
```

On the **Ground Station**:
```bash
sudo ./build/wfb_mavlink_ts --mode gs --test-freq --verbose
```

## Running as Systemd Services (`--auto-freq`)

To run the anti-jamming `--auto-freq` mode automatically at boot on both Raspberry Pi 5 boards, install the binary into `/usr/local/bin` and configure `systemd` services.

> **Important:** Make sure `/etc/wifibroadcast.cfg` has `peer = 'listen://0.0.0.0:14550'` under `[gs_mavlink]` on the GS and `peer = 'connect://127.0.0.1:14550'` under `[drone_mavlink]` on the Drone. Services `tx12-mavlink`, `tx12-recv`, and `channel-watchdog` must be stopped/disabled so they do not conflict with UDP port `14550` or channel control on `wfb0`.

### 1. Install the Binary (on Both GS and Drone)

```bash
sudo install -m 0755 ./build/wfb_mavlink_ts /usr/local/bin/wfb_mavlink_ts
```

### 2. Drone Systemd Service

Stop and disable conflicting services on the **Drone**:
```bash
sudo systemctl disable --now tx12-recv.service channel-watchdog.service 2>/dev/null || true
```

Create `/etc/systemd/system/wfb-auto-freq-drone.service`:
```ini
[Unit]
Description=WFB-NG MAVLink Anti-Jamming Auto-Freq Service (Drone)
After=network.target wifibroadcast@drone.service
Wants=wifibroadcast@drone.service

[Service]
Type=simple
User=root
ExecStartPre=/bin/sleep 2
ExecStart=/usr/local/bin/wfb_mavlink_ts --mode drone --auto-freq
Restart=always
RestartSec=3
KillSignal=SIGINT

[Install]
WantedBy=multi-user.target
```

Enable and start the service on the **Drone**:
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now wfb-auto-freq-drone.service
```

Check status and live logs:
```bash
sudo systemctl status wfb-auto-freq-drone.service
sudo journalctl -u wfb-auto-freq-drone.service -f
```

### 3. Ground Station Systemd Service

Stop and disable the conflicting RC service on the **Ground Station**:
```bash
sudo systemctl disable --now tx12-mavlink.service 2>/dev/null || true
```

Create `/etc/systemd/system/wfb-auto-freq-gs.service`:
```ini
[Unit]
Description=WFB-NG MAVLink Anti-Jamming Auto-Freq Service (Ground Station)
After=network.target wifibroadcast@gs.service
Wants=wifibroadcast@gs.service

[Service]
Type=simple
User=root
ExecStartPre=/bin/sleep 2
ExecStart=/usr/local/bin/wfb_mavlink_ts --mode gs --auto-freq
Restart=always
RestartSec=3
KillSignal=SIGINT

[Install]
WantedBy=multi-user.target
```

Enable and start the service on the **Ground Station**:
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now wfb-auto-freq-gs.service
```

Check status and live logs:
```bash
sudo systemctl status wfb-auto-freq-gs.service
sudo journalctl -u wfb-auto-freq-gs.service -f
```

### 4. Disabling `--auto-freq` Services and Restoring RC Services

If you want to revert to normal RC MAVLink operation (`tx12-mavlink` / `tx12-recv`) and `channel-watchdog`:

```bash
# On Ground Station:
sudo systemctl disable --now wfb-auto-freq-gs.service
sudo systemctl enable --now tx12-mavlink.service

# On Drone:
sudo systemctl disable --now wfb-auto-freq-drone.service
sudo systemctl enable --now tx12-recv.service channel-watchdog.service
```
