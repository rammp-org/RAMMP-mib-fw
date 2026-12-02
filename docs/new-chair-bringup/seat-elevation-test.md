# Seat elevation on the new chair

Use the same level floor and chassis reference point for all measurements. Record the running build and its calibration before replacing firmware. For the November main-leg traces and known current and encoder behavior, see [the bring-up handoff](HANDOFF.md).

## Before motion

1. Capture firmware version, slot, panel state, e-stop state, and the name, range, position and commissioned flag of every leg. Preserve the original build identity and range values with the test data.
2. Match the rear encoder to the physical rear caster and its actual CAN node and channel. Compare the reported count with independent motion of that arm while its drive is disabled. Record count direction and simultaneous readings from ML and MR. The historical caster controller answered at both 1 and 10 on different starts.
3. Keep the paired calibration observations together: chair identity, leg, encoder count, arm angle relative to the chassis, and the physical pose at which each pair was measured. Controller travel clamps alone do not establish those pairs. Record the carriage positions used by the geometry.
4. For powered commissioning, have the local operator take the physical e-stop, confirm clearance, and identify the leg and direction being tested. Start from the current position inside the verified travel range. Record the commanded channel's position, PWM, current and statusword in both directions. Inspect the trace through drive release and verify the physical direction with the operator.

## Level-height acceptance

Record one row per settled pose, including a return to an earlier height approached from the other direction. Attach the original traces and firmware commit. Where a sample is unavailable, record the reason.

| Target mm | Panel measured mm | Independent chassis-origin height mm | Physical pitch / roll ° | ML / MR / RC counts | ROS frame and measured z m | Move result |
|---|---|---|---|---|---|---|
| Low | | | | | | |
| Middle | | | | | | |
| High | | | | | | |
| Return | | | | | | |

A tape reading to the seat cushion uses a different origin from the firmware's chassis height. One accessible reference in the model is the rear swing-arm pivot. On a level chassis its center is 8.89 mm above the model origin. Confirm the physical pivot correspondence. For a tilted chassis, subtract the pivot offset projected onto vertical using the independently measured chassis attitude. Measure error against the user's agreed tolerance.

Exercise an unreachable level command and record the refusal and the three stationary counts. Exercise stop and verify all three legs release and stay stopped after clearing. Confirm the UI reports unavailable feedback at startup or loss of valid feedback, distinguishes a command acknowledgment from arrival, and shows the measured height after a successful move.

## ROS datum on snorlax

The deployed gen_1_5 configuration on December 1 uses planar `odom → base_link` and a static `base_link → arm_mount` with z = 0.5020 m estimated above the floor. The solver reports the chassis-frame origin above ground. Measure floor-to-arm-mount and floor-to-chassis heights in the same reference pose before migrating this tree. Adding the chassis height while retaining the existing floor-referenced arm offset would count part of the arm height twice. Verify the transform seen by an arm consumer at low, middle and high poses.

Leave `MIB_SEAT_TF` off on snorlax until the chair calibration, fixed carriage positions and chassis-to-arm transform are verified. For the paired migration, configure a separate chair build with `-DMIB_SEAT_TF=ON` and replace the gen_1_5 floor-referenced arm offset with the measured rigid transform from the chassis origin to the arm mount. In a level reference pose its z is floor-to-arm height minus floor-to-chassis height. Preserve the measured mounting orientation and horizontal offsets. Switch firmware and robot description together and remove any competing publisher for the same child frame.

With the option enabled, the MIB sends planar wheel odometry to both `/base/odom` and `odom → base_footprint`, with matching child frames. The same MIB TF publisher sends `base_footprint → base_link` when the calibrated ML/MR/RC solution advances. Its z is absolute chassis-origin height in metres. Nose-up gives negative ROS pitch and left-up gives positive roll. Check that the chassis transform advances with the wheels stationary, carries the oldest contributing encoder timestamp, and stops advancing during loss of any required leg sample. Inspect transform timestamps because TF listeners may retain their last sample. To revert, restore the original robot description together with the default firmware build.

## December 1 stationary chair check

The MIB on snorlax’s chair LAN started on firmware `47a0769` in `ota_1`. The test firmware `2e9af68` ran in `ota_0`. MR and ML retained NVS ranges 57,500–64,500 and 55,000–61,500 respectively. Each main-leg channel reported disabled drive, zero PWM and zero current in 50 direct samples. Both drive-wheel boards initially reported `DRV_FAULT`; neither received wheel-drive or fault-clear commands from the tester.

The caster MCP timed out at node 10 and answered device type and position reads at node 1. Both channels reported statusword `0x0840` (switch-on disabled, internal limit active). The MCP’s position PID record and its software-limit object agreed on the stored limits.

| Node 1 channel | Counts at rest (260 samples) | Stored lower / upper limit | Largest successive change | PWM / current |
|---|---:|---:|---:|---:|
| M1 | 11,227–11,229 | 11,500 / 22,000 | 1 count | 0 / 0 A |
| M2, configured rear caster | 11,894–11,898 | 12,000 / 24,500 | 1 count | 0 / 0 A |

The MIB reported an RC application range of 0–0 and RC remained uncommissioned. The stored MCP limits and the observed rest counts cannot establish the encoder count at a known arm angle. Physical linkage identification, the low-end reference and clearance still require an operator observation. This capture contains stationary feedback only. [Caster feedback trace](data/2026-12-01-caster-rest.csv)

The operator then wiggled the rear caster encoder twice with the caster loaded against the ground. Node 1 M2 showed two distinct excursions at approximately 16–18 s and 20–23 s, reaching 11,616 from a baseline near 11,896 counts. Node 1 M1 stayed within 11,226–11,229. This identifies the physical rear encoder input as M2. After release, M2 settled near 11,856, about 40 counts below its starting reading and 144 below the stored lower limit. The experiment does not establish motor-output direction or a mechanical endpoint. No powered motion was commanded. [Manual identification trace, 200 ms minimum and maximum](data/2026-12-01-rear-encoder-wiggle.csv)

The operator identified the manual input as pressure flexing the encoder mount. With hand pressure removed, 100 more M2 samples spanned 11,855–11,857 (median 11,856), with zero PWM, zero current and statusword 0x0840 throughout. Treat the shift as mount-sensitive feedback. Establish the untouched encoder reference against an independent arm-angle measurement before using it to set travel limits.

### Stationary IMU reference before rear caster commissioning

On December 1 at 19:12 EST (December 2 at 00:12 UTC), 30 Ethernet status snapshots over 11.82 s reported no moving legs. Panel feedback spanned ML 59,303–59,338, MR 60,330–60,346 and RC 11,876–11,877 counts. Every snapshot reported gravity (−0.97, 9.62, −1.57) m/s² at panel precision. The constant reported vector gives a reference for later tilt comparisons. Physical level and IMU update cadence were not established by this capture. [Stationary status samples](data/rc-imu-rest-20261202T001222Z.csv)

### First powered RC steps, December 1

Firmware `0e3e400` installed the operator-selected RC bench range 11,875–24,500 on node 1 M2. Both controller limit records read back correctly. These are operating limits. The rear angle/count calibration remains open.

| Request | Start / target | Firmware outcome | Observed response |
|---|---|---|---|
| [+20 counts](data/rc-step-tzbt9f3a.json) | 11,876 / 11,896 | Timed out, median 11,876 | Peak 3.2% PWM and 1.37 A. Operator heard clicking. |
| [+100 counts](data/rc-step-muh5ealm.json) | 11,876 / 11,976 | Timed out, median 11,963 | Peak 9.7% PWM and 8.72 A. Later released samples were 11,977–11,978 with zero PWM/current. Operator thought it tipped forward. |

On the +100 step the reported gravity vector stayed at (−0.97, 9.62, −1.58) m/s². This observation does not resolve pitch direction. The controller reported failure before the encoder settled. Both tests used the short-move guard, which engaged the panel e-stop on timeout.

The next [+100 step with the slower RC ramp](data/rc-step-_ui8z_yl.json) used firmware `e4ede69` in ota_0. At 25 counts/s, from 11,977 toward 12,077, the move timed out with median 11,998. It peaked at 8.56 A and 8.1% PWM. Thirty follow-up reads spanned 11,997–11,998, with zero PWM, zero current and switch-on disabled. The pre-step and settled gravity vectors were both (−0.95, 9.63, −1.57) m/s². Compare vectors within each run because the MIB restarted between profiles.

The [+150-count RC step](data/rc-step-fnqu0yfn.json) started at 11,999 and targeted 12,149. Firmware reported arrival at 12,141. Peak current was 8.85 A and peak PWM 9.2%. After arrival the guard observed switch-on disabled and zero PWM with 0.27 A still reported and sent the panel e-stop. A subsequent 30 direct reads returned zero PWM and current at 12,139–12,141. Gravity was (−0.95, 9.63, −1.57) m/s² before the step and in the settled follow-up. The test did not establish the elapsed time to zero current following disable.

During the [guarded approach to 13,000](data/rc-to-13000-1796171753802551683), RC went from 12,141 to 12,707. Settled intermediate counts were 12,263, 12,422 and 12,567. Each step's raw SDO trace and follow-up gravity, gyro, release-state and current samples are included. The first move timed out and the next three reported arrival but tripped the release-current check. The last step had zero PWM and a disabled statusword during follow-up, with residual current readings up to 0.32 A, exceeding the 0.30 A continuation criterion. The sequence stopped; 13,000 was not reached. The settled gravity vector at 12,707 was (−0.87, 9.63, −1.59) m/s².

### Evidence for coordinated leveling

Alex confirmed forward chassis tilt during the positive RC sequence. Over 12,141–12,707 counts the gravity vector rotated 0.35°. The intermediate readings include plateaus, so use the observation for local direction only. It does not establish a constant degrees-per-count slope or vertical displacement.

For the November main-leg traces, select arrivals without guard trips that have both gravity samples and at least 100 counts of realized travel in the requested direction. Using the change in atan2(gravity z, gravity y) as a sensor-frame roll indicator, median change per 100 counts lowered was +0.189° for MR (15 runs, interquartile range +0.109° to +0.217°) and −0.180° for ML (7 runs, interquartile range −0.210° to −0.141°). Lifting coverage under these criteria was one MR run and zero ML runs. Equal-magnitude opposite-sign main-leg commands are a hypothesis for preserving roll locally; main-leg pitch response and the RC correction required for a level height change remain unmeasured.

Across the four settled RC traces, every follow-up sample showed zero PWM and a disabled drive. Current first reached sustained zero 0.80, 0.91, 0.86 and 0.87 s after the first follow-up sample respectively. The cause of the reported current during that interval is unresolved. A later stationary read on snorlax (`runs/level-plan-rest-1796171949064442727.json`) found zero current/PWM in all 40 direct samples, RC 12,706–12,709, and gravity (−0.87, 9.63, −1.59) m/s² at the end. Physical level, absolute chassis height and carriage offsets remain unverified.

The [November alternating main-leg sweep](data/moves/upsweep.json) also provides a historical pitch-direction comparison. Across the first seven pairs, all 14 moves reported arrival. The sum of their before/after count changes was −1,090 for MR and +1,278 for ML (lowering both). From the first pre-move to last post-move reading, gravity x increased from 0.24 to 0.49 m/s². The corresponding sensor-axis inclination, atan2(gx, hypot(gy,gz)), increased by 1.46°. The December RC increase gave a +0.35° change on this same axis. Both-lower and RC-positive produced the same signed change in these runs. The November sweep used sequential moves and started at a different pose. A three-support speed ratio for level lifting cannot be verified from these observations.

[Stationary pose following the RC sweep](data/seat-pose-mrlw0kq0.json) records all five encoder positions and ages, IMU, and raw firmware replies without assigning a physical level or height. Use `tools/mib_panel/bench/seat_pose_record.py` with a repeatable floor reference to acquire the same data at validation poses.

Alex reported front-to-back level and left side 1.5° low. The [stationary reference capture](data/seat-pose-9m8vaf9f.json) records pitch 0° and roll −1.5° (left-up positive). Across three samples the reported gravity vector was (−0.83, 9.64, −1.58) m/s² and RC was 12,707 counts. This is an off-level reference for correcting roll. The measurement surface and instrument were unspecified. Confirm physical level independently at the first corrected pose before using its gravity vector for the sweep.

Following the failed first ML target, one [guarded right-side lowering step](data/200455_leg0_abs+60222.json) was used to check roll response from the left-low pose. MR started at 60,323, targeted 60,222 and reported arrival at 60,262 (40-count error, within its configured 50-count tolerance). Peak PWM was 5.4%, peak current 2.71 A. The [stationary follow-up](data/mr-level-check-1796173498081685035.json) showed unchanged gravity (−0.83, 9.64, −1.58) m/s². Later direct samples showed MR 60,262–60,264 with zero PWM, statusword 0x0040 and reported current −0.37 A. ML and RC received no commands. This was a diagnostic move, not a verified level table row.

Alex reported no difference on the independent left-to-right level after the MR correction; the previous reading was 1.5° left-low. Across 30 subsequent [stationary samples](data/after-mr-external-unchanged-1796173627474585304.json), ML spanned 59,292–59,368 counts. This 76-count span is larger than the 69-count command from the first ML trial. MR and ML both reported switch-on disabled and zero PWM, with constant reported currents of −0.37 and −0.15 A respectively. RC reported zero current. These samples do not identify whether the main-leg current readings are sensor offsets. No additional powered command was issued.

For point 20, a [195-count ML lift request relative to the initial median](data/200946_leg1_abs+59148.json) timed out at 59,278; peak current 15.07 A. [Settled feedback](data/ml-195-settled-1796173788959729717.json) placed ML near the row target 59,259. Three [guarded MR lowering moves](data/point20-roll-1796173827158663654) then arrived while ML remained released. Final direct samples were MR 59,736 and ML 59,273 with zero PWM/current. Gravity reached (−0.76, 9.67, −1.43) m/s². Relative to the externally measured left-low reference, atan2(gz,gy) changed by +0.90°; an axis-aligned estimate leaves the left side 0.60° low. The other sensor inclination changed +0.41°, reaching the 0.4° pitch-change limit selected for this MR-only sequence. Physical level has not been confirmed.

The [first RC reversal](data/point20-reverse/rc-step-lxkye0is.json) started at 12,687 and targeted 12,587. It moved in the commanded encoder direction and timed out at 12,605, 18 counts short. Peak PWM was 3.6% and peak current was 2.04 A. Follow-up showed switch-on disabled, zero PWM and zero current. The gravity vector stayed at (−0.76, 9.67, −1.43) m/s², so this step alone did not establish a reverse pitch slope.
