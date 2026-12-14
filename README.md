# VEX V5 robot operator guide

The robot uses nine 11 W motors with blue 600 RPM cartridges. One controller operates the entire robot by default.

## Driver controls

| Action | Control |
| --- | --- |
| Drive forward or reverse | Push both sticks forward or pull both back equally. |
| Steer while moving forward | Ease back on the stick on the side you want to turn toward. |
| Pivot right | Push the left stick forward and pull the right stick back. Reverse both for a left pivot. |
| Coast | Center both sticks. Leave room for the robot to roll. |
| Raise the cascade lift | Hold **L2**. |
| Lower the cascade lift | Hold **L1**. |
| Hold lift height | Release both lift buttons. Pressing both also holds position. |
| Close the ratchet claw | Hold **R1** and release as soon as the claw grips. |
| Open the claw | Release **R1**, then tap **R2** once for a half-second opening pulse. |

Each stick controls its own side using vertical movement only. **R1 takes priority** and interrupts an opening pulse. Holding R2 does not repeat the pulse.

In a build with `RECF_TWO_CONTROLLERS`, the primary controller drives and the partner controller operates the lift and claw using the same buttons.

## Before driving

1. With power off, check the V5 Brain ports against the table below. Keep hands clear of the lift, claw and wheels.
2. Connect a charged battery, pair the controller and center both sticks. Start the robot program on the Brain and enable driver control in a clear area.
3. After wiring changes, test each stick gently with the chassis securely supported and wheels clear of the floor. Pushing a stick forward should drive all three motors on that side forward. Stop if motors fight each other.
4. Test the lift and claw unloaded. **The lift has no programmed travel limits.** Release the button before either end of travel. Check that the claw can complete its timed opening pulse without binding.

| Mechanism | Power | Smart ports | Reversed in software |
| --- | ---: | --- | --- |
| Left drive | 33 W | 1, 2, 8 | None |
| Right drive | 33 W | 3, 4, 9 | 3, 4, 9 |
| Cascade lift | 22 W | 5, 6 | 6 |
| Ratchet claw | 11 W | 7 | None |

## Autonomous operation

Clear the path ahead before enabling autonomous. The robot drives forward for **1.25 seconds**, stops driving, then powers the claw open for **0.5 seconds**. The routine does not command lift movement. Travel distance depends on gearing, traction and battery condition. Test the route on the practice field before a match.

## Shutdown

Lower the lift, center the sticks and release all buttons. Wait for the robot to stop, then stop the program and turn off the Brain. Support the lift mechanically before servicing it. Motor hold requires power.

## Firmware

These instructions apply to [drivetrain_main.cpp](drivetrain_main.cpp) and [drivetrain_autons.cpp](drivetrain_autons.cpp). When preparing a fresh copy of the bundled EZ-Template project, use those files as `src/main.cpp` and `src/autons.cpp` respectively before building and uploading. The ZIP contains the stock example.
