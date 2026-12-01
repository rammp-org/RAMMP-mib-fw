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
