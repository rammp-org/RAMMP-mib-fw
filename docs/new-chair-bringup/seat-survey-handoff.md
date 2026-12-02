# Snorlax level-height survey handoff · December 1, 2026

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
