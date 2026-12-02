# Snorlax level-height survey handoff · December 1, 2026

## Quick survey panel

The operator accepted the current chassis pose as approximately level for the quick
survey. Its recorded label is `Center`. The browser panel shows live pitch and roll
relative to that pose. Its green box is a ±0.5° visual guide.

The `snorlax-jog-800-500` bench image uses position gain 2.0 and an 800 counts/s
profile cap on ML/MR, and gain 1.5 and a 500 counts/s cap on RC. The panel accepts
custom jogs up to 400 counts on each axis. Acceleration limits keep short jogs
below these caps. The original `47a0769` image is in `ota_1`.

**Powered test issue at 21:02 EST:** During an MR −200 jog, feedback showed
movement in the opposite direction, 100% PWM and 30.12 A at 0.222 s. The
panel guard sent an e-stop, and the operator confirmed a large physical
jump. The next logged MR start was 61,287, 515 counts past the last sample
captured before the stop request. The cause and timing of that additional
travel remain unresolved. ML, MR, and RC subsequently read zero PWM and
switch-on disabled. The live panel runs with `--read-only` while powered
testing is paused.
[MR guard trace](data/quick-jog-mr-spike.json)

**IMU accelerometer image, December 2, 09:45 EST:** the fused gravity vector (`imu.g`) held
still through 12 of 25 RC jogs while the gyro kept updating. After two +400 RC jogs it
read x = −0.82 m/s² at rest; after the reboot it read −0.68 at the same pose. That is about
0.8° of tilt, larger than the sweep's ±0.5° tolerance. The panel status now also reports the
accelerometer as `imu.a`. The survey panel and sweep take tilt from the median of nine `a`
samples and store the baseline as `reference_accel`. The old gravity `Center` row stays for
reference, so set a new baseline at a pose checked as level. The image is
`images/snorlax-jog-800-500-accel.bin` (version `47b237e-dirty`, built with
`MIB_SNORLAX_RC_BENCH=ON`). It booted in `ota_1` and confirmed. **This overwrote the original
`47a0769` image** at Alex's direction; no copy of that binary existed. Rebuild it from git if
needed. `snorlax-jog-800-500` remains in `ota_0`. The previous panel files are in
`quick-seat-update/pre-accel/`.

**Gains, guards and five-point sweep, December 2, ~10:30 EST:** `ota_0` now holds
`images/snorlax-gains-p3-vi3-accel.bin` (confirmed): position P 3.0 on ML/MR (lead 333 ms),
2.5 on RC, velocity I 3x (5,103) on all three. The main-leg gains are in the normal build too.
The firmware release check now accepts a steady current offset within ±0.30 A, instead of
failing when current returns after reading zero. `ota_1` holds the accel-only image, and
`snorlax-jog-800-500` was overwritten (copy in `images/`). Host guards in `newchair_leg.py`
were relaxed at Alex's request: 1,200 counts/s over 0.3 s, 200 counts wrong-way, 40 % PWM,
25 A on every leg, 30-count RC step margin. A released undershoot is reported, not e-stopped.
The sweep retries refused moves and reports small moves instead of quitting. It saved
`Auto ML` 58471, 57871, 57271, 56671 and 56071, all within ±0.5° of the `Center (accel)`
baseline. Heights are not yet measured.

**8-point table and group moves, December 2, ~12:00 EST:** `ota_1` holds
`images/snorlax-seat-counts.bin`: the gains and release-check image plus panel command
`SEAT_COUNTS` (0x10). That command runs the seat-elevation group move to explicit ML/MR/RC
counts without the seat calibration. Panel table moves send one group move per row. Eileen's
`16d3ff6` test image is in `ota_0`. The survey was redone into 8 points: `Auto ML` 59700 down
to 56123, 511 counts apart, all within ±0.3°, with the same `reference_accel` baseline. The
5-point table is archived as `runs/quick-seat-survey-5pt-1120.json`. The lowest level pose is
limited by RC: Alex's fully lowered pose (ML 61,111, MR 57,720, RC 12,158) was pitched ~3.2°,
and RC had only 284 counts left of the ~2,800 needed to level it. The sweep now levels to 70 %
of its tilt tolerance before saving. A released RC may creep 60 counts.

**Heights measured, December 2, ~13:00 EST (merged firmware `ab9d6be` in `ota_0`):** Alex
tape-measured each of the 8 rows from the floor to the **arm base** (bottom of the arm-mount
extrusion). The table, with counts, level and heights, is saved in git:

- `data/snorlax-level-height-table-2026-12-02.json`: the panel's survey file (rows, accel
  reference, datum). This is the source of truth.
- `data/snorlax-level-height-table-2026-12-02.csv`: the panel's CSV export of the same rows.
- `data/snorlax-level-height-notes-2026-12-02.txt`: the readings in inches as given.

| Row | ML | MR | RC | Arm base (in) | Arm base (mm) | base_link (mm) |
|---|---|---|---|---|---|---|
| Auto ML 56123 | 56118 | 62867 | 17669 | 21.5 | 546.1 | 190.5 |
| Auto ML 56634 | 56599 | 62502 | 17263 | 21.0 | 533.4 | 177.8 |
| Auto ML 57145 | 57180 | 61895 | 16128 | 20.5 | 520.7 | 165.1 |
| Auto ML 57656 | 57590 | 61438 | 15339 | 20.125 | 511.2 | 155.6 |
| Auto ML 58167 | 58249 | 60751 | 14226 | 19.4 | 492.8 | 137.2 |
| Auto ML 58678 | 58667 | 60192 | 13456 | 19.0 | 482.6 | 127.0 |
| Auto ML 59189 | 59228 | 59636 | 12665 | 18.375 | 466.7 | 111.1 |
| Auto ML 59700 | 59665 | 59257 | 12240 | 18.0 | 457.2 | 101.6 |

Height is linear in ML: −25.3 mm per 1,000 counts, every reading within 1.7 mm of the line.
`base_link` is a point in space just behind the front caster (the old chassis-box hull). At the
top row Alex measured it at 7.5 in (190.5 mm), so arm base − base_link = 14.0 in (355.6 mm),
a rigid offset; the base_link column subtracts it.

To restore the table on the bench instead of re-measuring:

```sh
scp docs/new-chair-bringup/data/snorlax-level-height-table-2026-12-02.json \
  alex@100.76.151.42:seat-elevation-testing/runs/quick-seat-survey.json
```

then restart the panel. The rows are only valid for this chair's encoder zero: if a leg is
re-homed or its controller swapped, re-check a row before trusting the table. After the
reboot into `ab9d6be`, imu.a read ~0.3–0.4° more tilt than the saved rows at the same counts;
recheck `reference_accel` before using the IMU to re-level.

The automated sweep is in `tools/mib_panel/bench/auto_seat_survey.py`. Run it
with no arguments for a five-point simulation spaced 600 ML counts apart.
Once powered testing resumes, use the updated panel and pass
`--run --start <ML_COUNT> --points 5` from the laptop. Keep the same start and
spacing to resume an interrupted sweep. The script probes MR and RC, uses the
measured tilt response to bring both axes within 0.5°, and saves settled poses
to the panel's table. Measure heights separately at the same frame datum.

Run the panel on the chair's Ethernet host and forward it to the laptop. Close
the main MIB bridge first so the survey panel can own the service link.

```sh
ssh -L 8793:127.0.0.1:8793 alex@100.76.151.42 \
  'cd ~/seat-elevation-testing && python3 tools/mib_panel/bench/legs_jog/legs_jog.py'
```

Open [the local survey panel](http://127.0.0.1:8793/) with the chair empty and the
physical e-stop in reach. At a few distinct ML positions, use MR and RC to trim
roll and pitch, then save each settled pose. Measure vertically from the floor
to the same named frame point at two or more saved poses. The panel stores the
samples in `runs/quick-seat-survey.json` and exports a CSV.

The bench height control interpolates the measured height against ML, then
interpolates MR and RC from the saved support positions. It follows the saved
poses in bounded jogs over the existing firmware and stops if a leg fails to
arrive. The endpoint heights bound the range. The production Seat UI and ROS
command still use the firmware calibration.

## Earlier 30-point survey

**Resume at point 20. First obtain a post-reboot physical pitch and roll reading from Alex while the chair is stationary.** He was asked for both angles and which end/side is low. No answer was recorded before handoff. No move is queued. The new firmware has booted and confirmed, but its RC release verification has not yet been exercised by a powered move on the chair.

## Deliverable and progress

Alex wants a measured lookup table for level seat elevation. Use ML as the independent variable at 30 inclusive targets from 55,000 to 61,500. Hold each ML position and adjust MR and RC until the settled IMU indicates level in both axes. Record all three actual support counts and the measured vector. Alex plans to measure the two endpoint heights afterward; interpolate by actual settled ML count and distinguish interpolated heights from measurements. The draft integration is [PR 97](https://github.com/rammp-org/RAMMP-mib-fw/pull/97), branch `alexchunlin/seat-elevation-integration`.

**0 of 30 level rows accepted; 2 partial, 28 pending.** The [live survey CSV](data/ml-level-sweep.csv) is authoritative. Point 20 (59,259) is closest to the present pose. Point 19 (59,034) has a failed approach. Neither qualifies as level. [December bench notes](seat-elevation-test.md) contain the trace chronology; [HANDOFF.md](HANDOFF.md) is the earlier November main-leg handoff.

## Why the old IMU reference needs replacing

On the prior boot Alex measured pitch 0°, roll −1.5° (left low). [The paired capture](data/seat-pose-9m8vaf9f.json) had gravity (−0.83, 9.64, −1.58) m/s². Near point 20, three MR lowering steps brought the prior-boot estimate to 0.60° left-low and 0.41° nose-down. Alex reported that increasing RC tipped the chassis forward. The first guarded RC reversal moved 12,687 → 12,605, peaked at 2.04 A, missed the old arrival tolerance and produced no detectable pitch change in that individual step. See the [reversal trace](data/point20-reverse/rc-step-lxkye0is.json).

During the subsequent firmware switch **no motion was commanded**. The two stationary records below reside in `~/seat-elevation-testing/runs/` on snorlax. Counts are medians.

| Snapshot | ML | MR | RC | IMU gravity X, Y, Z (m/s²) |
|---|---:|---:|---:|---|
| Before, `seat-pose-wd43fxdk.json` | 59,230 | 59,729 | 12,605 | −0.76, 9.67, −1.43 |
| After, `seat-pose-h7w__0ob.json` | 59,221 | 59,732 | 12,605 | −0.74, 9.68, −1.35 |

The roll indicator shifted about **0.47°**, exceeding the survey’s **0.1°** per-axis acceptance tolerance. The accelerometer calibration flag went from 1 to 0. The cause has not been established. Pair Alex’s next independent angles with a fresh capture on this boot; do not silently reuse the old reference or assume the current pose is level. Record the measurement surface if known. Signs are positive nose-up and positive left-up.

## Live state and controls

At **01:26:52 UTC December 2 (20:26:52 EST December 1)** the read-only panel snapshot showed IDLE, panel e-stop unlatched, no moving legs, and confirmed firmware `e6692ac` in `ota_0`. Original `47a0769` was verified in `ota_1` before flashing the test slot. No flash is needed to resume. Latest snapshot positions were MR 59,718, ML 59,285 and RC 12,606; both carriages read zero and remain uncommissioned. ML feedback varies appreciably at rest, so use repeated settled samples.

| Support | Controller | Installed count range | Observed direction |
|---|---|---|---|
| ML | node 3 M2 | 55,000–61,500 | Decreasing counts lifts left |
| MR | node 3 M1 | 57,500–64,500 | Decreasing counts lowers right |
| RC | node 1 M2 | 11,875–24,500 | Increasing counts tipped chassis forward; decreasing encoder motion verified |

RC’s bench lower bound was set from released counts at Alex’s request. It is not a mechanical endpoint or an angle calibration. Both wheel boards had reported DRV_FAULT before testing. At handoff Drive R still reported DRV_FAULT and Drive L reported NONE; the cause of that status difference is unknown. **Do not drive the wheels or clear wheel faults.** Alex authorized guarded short moves on ML, MR and both RC directions, with the chair empty/clear and himself continuously at the physical e-stop. Coordinate directly with Alex when resuming a new session. No other agent should own a live service-link connection.

## Resume and record

1. SSH to `alex@100.76.151.42`; the MIB is at `192.168.4.1:5555` over Ethernet. It supports **one service-link client at a time**. Close/release a bridge before bench reads. Avoid USB, which may reset the MIB. From `~/seat-elevation-testing`, `python3 seat_snapshot.py` is read-only.
2. Use `tools/mib_panel/bench/seat_pose_record.py` on snorlax for the post-reboot reference. Pass a pose name, `--out-dir runs`, `--pitch-deg`, `--roll-deg`, and `--reference` with Alex’s actual values and datum. The same recorder without physical-angle arguments captures candidate rows. Copy reference and accepted captures into this repo’s survey data directory so the CSV and PR stay reproducible.
3. Work from actual medians at point 20. ML’s first small request was comparable to its stationary noise. A 195-count request reached the vicinity of point 20 but timed out. On the point 19 approach, the MIB stopped 135 counts short of its intermediate target at 15.20 A peak. Its lift engagement was previously an issue in November; Alex was asked whether the arm visibly lifted this time, with no answer recorded. MR lowering produced measurable roll correction and also changed pitch. Avoid treating the single-axis slopes as constant across the sweep.
4. Use the deployed `newchair_leg.py rc-step` for single signed RC steps of 1–150 counts. It checks both installed endpoints, a five-count step margin, 10 A measured current, release state and fresh feedback. Main-leg guard is 20 A. Alex’s comment that 25 A may occur did not change those limits. No wheel commands, unconditional retry loop or auto-clear should be introduced. The panel can request its own e-stop clear after its hold interval; verify the recorded guard result and actual release before deciding on a new move.
5. Build `e6692ac` uses the snorlax RC bench option, 25 counts/s RC profile, and a **25-count RC position tolerance**. After disabling voltage it checks statusword, PWM, current and position across polls; arrival requires a 500 ms zero-output tail. Post-disable current over ±0.30 A or drift over five counts fails verification. Current readings on prior stops took about 0.8–0.9 s to settle to zero; one reached 0.32 A. Offline replay and host tests cover these cases. Keep live results distinct from those tests.
6. Repo-side tools in `tools/mib_panel/bench/`: `seat_survey_tilt.py REFERENCE CAPTURE` reports signed estimated errors. `import_seat_survey.py TABLE POINT REFERENCE CAPTURE` writes an eligible row from stationary feedback. Defaults are ML within 50 counts, both tilt estimates within 0.1°, and checks on sample identity, freshness and spread. Use `--replace` deliberately for partial rows 19 and 20. The importer distinguishes IMU-estimated level from a named independent physical level measurement. Preserve partial traces and explicitly document any demonstrated travel-limit obstruction. Leave height blank until measured.
7. After the survey, capture both endpoint heights at the same floor-to-chassis datum, calculate interpolation, and check a return pose. Physical carriage correspondence and the chassis-to-arm offset remain open. Group Seat UI/ROS elevation acceptance is **not complete**. Keep measured chassis TF disabled until the paired transform is verified. The full [acceptance worksheet](seat-elevation-test.md) covers UI/ROS and the floor-referenced arm offset.

If a future test build is needed, preserve the production PSRAM/discovery configuration and original OTA slot: switch back to the verified original in ota_1, read its identity, then install the next test into ota_0 and verify its identity, limits and released state. Never infer the destination slot from the image filename.
