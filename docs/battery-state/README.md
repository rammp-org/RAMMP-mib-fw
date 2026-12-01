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

## Percentage

`/base/battery_state`'s `percentage` (0..1) comes from `mib::BatteryGauge`
(`components/BatteryGauge`) and `battery_curve` in `MIBconfig.hpp`. The pack, from the
manufacturer listing (VISET 48V 20Ah 13S6P, charger 54.6V), is a 13S6P lithium-ion e-bike pack,
so the message also reports `power_supply_technology` LION and `design_capacity` 20 Ah.

- `battery_cell_curve` is a generic NMC resting-voltage curve per cell, times 13: 54.6 V
  (4.20 V a cell) is full. It was not measured on this pack.
- `battery_empty_volts`, 46.5 V (3.58 V a cell), is 0 %. That is an operating floor Alex chose,
  not the BMS cutoff (the listing does not give one): the chair ran down to 46.4-46.8 V on
  2026-11-30. `battery_curve` is the cell curve rescaled to run from that floor to 54.6 V, with
  the same shape between, and clamped to 0..100 % outside.
- The gauge takes the published voltage (the lowest fresh controller reading) once per read.
- A reading counts as at rest once no drive board has turned or pushed (`battery_load_*`) and
  no leg has moved for `battery_rest_after` (20 s). The charge is the median of the last 15
  readings at rest.
- While the chair drives, the charge holds. After `battery_rest_hold` (10 min) with no rest,
  it follows the median of the readings under load: low by the sag, but not stale.
- The chair's readings at rest give 46.4 V = 0 % and 46.8 V = 4 % (2026-11-30, run down), and
  50.0 V = 54 % (2026-12-01, after charging).
