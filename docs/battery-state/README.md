# /base/battery_state on the chair

Data from bringing up the chair battery's voltage on ROS 2 (rammp-org/rammp-deployments#210).
Taken 2026-11-30 on the chair: an ESP32-P4 MIB with both MCP266 controllers (CANopen nodes 2
and 3, firmware 1.4.9) powered. A Mac on the MIB's LAN (USB Ethernet, leased 192.168.4.4)
ran ROS 2 Jazzy on Fast DDS from `tools/ros2_bench`'s pixi environment.

The image was this branch merged with `main` at 7e93dbd (#89: RTPS pools in PSRAM), built
with ESP-IDF v6.1.0 (merge commit 84b8a63, local only). The merge's one conflict was an
include line between #87 and #89 (`format.hpp` against `esp_heap_caps.h`); both are kept.

## Files

| File | What it is |
| --- | --- |
| `data/boot_console.log` | The MIB's console from reset: PSRAM up, CAN up, both controllers' first voltage reads, the `rt/base/battery_state` writer added |
| `data/battery_baseline_120s.csv` | Every `/base/battery_state` sample a reliable and a best-effort subscriber received in 120 s, nothing else on the domain |
| `data/battery_40_participants_90s.csv` | The same for 90 s, with a subscriber that joined after 40 idle ROS 2 participants (above the 24 the MIB tracked before #89) |
| `data/console_40_participants.log` | The MIB's console through the 40-participant run |
| `scripts/collect.py` | The subscriber that wrote the CSVs (`--seconds`, `--csv`) |
| `scripts/crowd.py` | One idle ROS 2 participant per process, for the load run |
| `scripts/rosenv.sh` | `tools/ros2_bench/env.sh` without the interfaces workspace: `sensor_msgs` ships with ros-base |

CSV columns: `recv_s` (seconds since the subscriber started), `qos`, the message's stamp,
`voltage_v` and the rest of the message's fields.

To repeat a run, from `tools/ros2_bench` with the MIB on the LAN:

```console
pixi install
pixi run bash -c 'source ../../docs/battery-state/scripts/rosenv.sh; python3 ../../docs/battery-state/scripts/collect.py --seconds 120 --csv /tmp/battery.csv'
```

## Results

| Run | Battery samples, best-effort | Reliable | Rate | Voltage |
| --- | --- | --- | --- | --- |
| Baseline, 120 s | 231 | 232 | 1.98 Hz | 46.40 V throughout |
| 40 extra participants, 90 s | 175 | 177 | 2.10 Hz | 46.40 V throughout |

- The controllers' first reads at boot: node 3 46.4 V, node 2 46.8 V. The published value is
  the lower.
- Fields: every float except `voltage` is NaN, the power supply enums are 0 (UNKNOWN),
  `present` is true and `location` is `base`.
- Stamps count from boot: this LAN had no `snorlax.local` for the MIB's SNTP.
- No reset, panic or RTPS error from the MIB in either run. With 40 participants it logged
  #89's `Known remote writers / readers full (255)`: 40 Python nodes announce about 560
  endpoints.
- In the 40-participant run both PACE RACER drive boards went offline as the participants
  joined (`Motor Drive L/R offline` at 16.35 s) and stayed offline until the MIB rebooted, so
  `/base/odom` stopped. The boards are not on current firmware; the battery topic was
  unaffected.
- Two discovery sends to the drive boards were dropped at boot (`UDP TX backpressure`,
  8.7 s), as they took their DHCP leases. They did not recur.
