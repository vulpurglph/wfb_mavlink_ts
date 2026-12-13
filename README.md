# wfb_mavlink_ts

A C++17 utility for measuring round-trip time (RTT) and verifying bidirectional MAVLink packet delivery over the **WFB-NG** radio tunnel between a Ground Station (GS) and an airborne companion computer (Drone) based on **Raspberry Pi 5**.

## Purpose and Workflow

1. **Ground Station (`--mode gs`)** reads the current Raspberry Pi 5 OS monotonic uptime every **200 ms** (configurable) in nanosecond ticks (`CLOCK_MONOTONIC` via `std::chrono::steady_clock`), encodes it into a standard MAVLink v1 **`TIMESYNC`** frame (`msgid = 111`) with `tc1 = 0` and `ts1 = <GS ticks>`, and sends it to the local WFB-NG MAVLink tunnel endpoint (`127.0.0.1:14550`).
2. **Airborne Drone Module (`--mode drone`)** listens on `0.0.0.0:14550`, validates the incoming `TIMESYNC` frame (X.25 CRC-16 and request marker `tc1 == 0`), populates `tc1` with the drone's own monotonic OS uptime ticks, preserves `ts1` unchanged, and **immediately** echoes the frame back to the sender over the same tunnel.
3. **Ground Station** receives the echoed frame (`tc1 != 0`), matches `ts1` against its pending requests table, calculates the exact **RTT** in milliseconds, and logs the delivery confirmation.

## Key Features

* **Zero Third-Party Dependencies:** Uses only C++17 STL and standard Linux POSIX Socket API (`sys/socket.h`, `poll.h`, `arpa/inet.h`). No external libraries (`Boost`, `pymavlink`, `c_library_v2`) are required.
* **Standalone MAVLink Codec:** Encodes MAVLink v1 (`0xFE`) and decodes both MAVLink v1 (`0xFE`) and MAVLink v2 (`0xFD`) frames with X.25 CRC-16 verification (`CRC_EXTRA = 34` for `TIMESYNC`), safely ignoring unrelated MAVLink messages (such as `HEARTBEAT` or `RADIO_STATUS`) in the stream.
* **Echo Loop Prevention:** Outgoing GS requests always set `tc1 = 0`, while Drone responses always set `tc1 > 0`.
* **Bounded Memory on Link Loss:** Unacknowledged GS timestamps expire after 5 seconds and are capped at 1024 pending entries to prevent unbounded memory growth during radio outages.
* **Graceful Shutdown:** Handles `SIGINT` and `SIGTERM` cleanly and prints session summary statistics on exit.

## Project Structure

```text
wfb_mavlink_ts/
├── CMakeLists.txt
├── README.md
├── inc/
│   ├── clock_utils.hpp      # Monotonic RPi5 OS uptime ticks (ns)
│   ├── config.hpp           # CLI argument parsing and node config
│   ├── drone_runner.hpp     # Airborne echo responder loop
│   ├── gs_runner.hpp        # GS sender loop and RTT tracker
│   ├── mavlink_codec.hpp    # MAVLink TIMESYNC codec (v1/v2, CRC-16)
│   └── udp_transport.hpp    # RAII UDP socket wrapper with poll()
└── src/
    ├── clock_utils.cpp
    ├── config.cpp
    ├── drone_runner.cpp
    ├── gs_runner.cpp
    ├── main.cpp             # Entry point and signal handlers
    ├── mavlink_codec.cpp
    └── udp_transport.cpp
```

## System Requirements

* **Hardware / OS:** Raspberry Pi 5 running Raspberry Pi OS 64-bit (Debian Trixie) or any standard Linux host for local testing.
* **Toolchain:** `g++` with C++17 support, `cmake >= 3.16`.
* **Radio Link:** Configured `wfb-ng` services (`wifibroadcast@gs` on Ground Station and `wifibroadcast@drone` on Drone).

## Build Instructions

Install build dependencies if needed:

```bash
sudo apt update
sudo apt install -y cmake g++
```

Configure and build the project:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
```

The compiled binary will be located at `./build/wfb_mavlink_ts`.

## WFB-NG Configuration Before Running

1. **Drone configuration (`/etc/wifibroadcast.cfg`):**
   Ensure `wfb_rx` connects to local port `14550`:
   ```ini
   [drone_mavlink]
   peer = 'connect://127.0.0.1:14550'
   ```

2. **Ground Station configuration (`/etc/wifibroadcast.cfg`):**
   Because the GS application initiates packets first, `[gs_mavlink]` must be configured in `listen` mode (instead of `connect`):
   ```ini
   [gs_mavlink]
   peer = 'listen://0.0.0.0:14550'
   ```
   Apply the configuration on the GS:
   ```bash
   sudo systemctl restart wifibroadcast@gs
   ```

3. **Free UDP port `14550`:**
   Stop the RC MAVLink services temporarily if they are currently bound to port `14550`:
   ```bash
   # On Ground Station:
   sudo systemctl stop tx12-mavlink

   # On Drone:
   sudo systemctl stop tx12-recv
   ```

## Usage and CLI Options

### Command-Line Arguments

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
| `--verbose` | Log every TX and ECHO packet | off | off *(every 5th packet)* |
| `--help`, `-h` | Display help message | — | — |

### Running Over WFB-NG

On the **Drone**:
```bash
./build/wfb_mavlink_ts --mode drone --verbose
```

On the **Ground Station**:
```bash
./build/wfb_mavlink_ts --mode gs --verbose
```

### Local Loopback Test on a Single Machine (Without WFB-NG)

Open two terminals on the same RPi5:

* Terminal 1 (Drone):
  ```bash
  ./build/wfb_mavlink_ts --mode drone --verbose
  ```
* Terminal 2 (Ground Station):
  ```bash
  ./build/wfb_mavlink_ts --mode gs --verbose
  ```

### Alternative Run Over WFB-NG IP Tunnel (`gs-wfb` / `drone-wfb`)

To test over the WFB-NG IP tunnel (`10.5.0.1` ↔ `10.5.0.2`) without interfering with port `14550`, specify any free UDP port (e.g., `14560`):

* On **Drone** (`10.5.0.2`):
  ```bash
  ./build/wfb_mavlink_ts --mode drone --local-host 10.5.0.2 --local-port 14560 --verbose
  ```
* On **Ground Station** (`10.5.0.1`):
  ```bash
  ./build/wfb_mavlink_ts --mode gs --remote-host 10.5.0.2 --remote-port 14560 --verbose
  ```

## Example Output

On **Ground Station** (`--mode gs --verbose`):
```text
[GS] Starting Ground Station
[GS] Local port: 0.0.0.0:48213
[GS] WFB-NG MAVLink tunnel: 127.0.0.1:14550
[GS] Send interval: 200 ms
[GS][TX] seq=0 ts1=314582910421 (314.582910s)
[GS][ACK] seq=0 ts1=314582910421 (314.582910s) | drone_tc1=289104552100 | RTT=2.841 ms | ok=1/1
```

On **Drone** (`--mode drone --verbose`):
```text
[DRONE] Starting airborne echo responder
[DRONE] Listening for MAVLink tunnel on 0.0.0.0:14550
[DRONE][ECHO] from 127.0.0.1:41902 | rx_seq=0 | ts1=314582910421 (314.582910s) | tc1=289104552100 | total=1
```

## Troubleshooting

* **`bind(0.0.0.0:14550) failed: Address already in use`** — Port `14550` is occupied by `tx12-recv` or another process. Check with `sudo ss -ulnp | grep 14550` and stop the conflicting service.
* **`[GS][TIMEOUT]` with no `[GS][ACK]`** — Verify:
  1. `wifibroadcast@gs` and `wifibroadcast@drone` services are active (`sudo systemctl status wifibroadcast@gs`).
  2. `[gs_mavlink]` on the GS is set to `peer = 'listen://0.0.0.0:14550'`.
  3. `/etc/gs.key` and `/etc/drone.key` match and both nodes use the same Wi-Fi channel in `/etc/wifibroadcast.cfg`.
* **Restoring RC Services After Testing:**
  Stop `wfb_mavlink_ts` with `Ctrl+C` and restart the RC MAVLink services if needed:
  ```bash
  # On Ground Station:
  sudo systemctl start tx12-mavlink
  # On Drone:
  sudo systemctl start tx12-recv
  ```