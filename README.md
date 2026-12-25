# Stiction

**How fast can a robot carry a wafer cassette when nothing clamps it?**

![A robot arm holding a wafer cassette on an orange two-rail fork](docs/carry.jpg)

The orange fork has no motor and no clamp. Friction alone keeps the cassette still, so when the robot moves too hard, the cassette slides. I work out by hand when that happens, then test it in two physics simulators, Gazebo and Genesis.

**[Watch the demo](https://jeetrex17.github.io/stiction/docs/demo.mp4)** (2 minutes) · [All results and details](DETAILS.md) · [Install](INSTALL.md)

## What happens

<table>
  <tr>
    <td width="50%"><img src="docs/drive.gif" alt="The mobile robot driving round two corners, from the storage rack to the tool, seen from above"><br>The robot drives four cassettes from the storage rack to the tool, round two corners.</td>
    <td width="50%"><img src="docs/transfer.gif" alt="The arm lifting a cassette out of its box and placing it"><br>It unloads two of them. Both land less than 1 mm from the target.</td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/slide.gif" alt="A cassette sliding along the fork"><br>Carry one too hard, and it slides on the fork and lands almost 30 mm off.</td>
    <td width="50%"><img src="docs/hit.gif" alt="The fork hitting a cassette, which tips"><br>Take a corner too fast, and the cassettes shift in their boxes. The fork hits the first one and the arm stops.</td>
  </tr>
</table>

I broke the trip one mistake at a time. Both simulators agree on every row:

| Mistake | Result | Video |
|---|---|---|
| None | Lands less than 1 mm off | [Watch](https://jeetrex17.github.io/stiction/docs/both_good.mp4) |
| Takes corners at 1.24 m/s, not 0.55 | Slides up to 11 mm, **arm stops** | [Watch](https://jeetrex17.github.io/stiction/docs/both_too_fast.mp4) |
| Emergency stop in a corner, 2.5 m/s² | Slides 7 mm and **lands 7 mm off** | [Watch](https://jeetrex17.github.io/stiction/docs/both_stop.mp4) |
| Table turns in 0.8 s, not 3 | Slides 12 to 13 mm, **arm stops** | [Watch](https://jeetrex17.github.io/stiction/docs/both_fast_turn.mp4) |
| Parks 5 mm and 1° off | **Lands about 9.5 mm off** | [Watch](https://jeetrex17.github.io/stiction/docs/both_bad_parking.mp4) |
| Arm carries at 4.5 m/s², not 1.5 | **Lands 28 to 30 mm off** | [Watch](https://jeetrex17.github.io/stiction/docs/both_rough_arm.mp4) |

## What I learned

- **One limit decides driving, turning and carrying.** With a friction of 0.3, a cassette slides above 2.9 m/s².
- **The same stop can be safe or not.** At 2.5 m/s² on a straight, all four cassettes stay put. In a corner the robot is also turning, so two of the boxes feel more than the limit, up to 3.8 m/s², and their cassettes slide.
- **The trouble shows up later.** Nothing looks wrong after hard braking, until the fork reaches for a cassette that has moved.
- **Plan for the slipperiest surface.** In 1,800 random transfers, every failure had a friction below 0.22.
- **Smoother is not automatically safer.** In the same 1.2 s, a smooth S-curve failed 16 times in 300 and a plain trapezoid never did, because the S-curve needs a higher peak.

## Up close

<table>
  <tr>
    <td width="50%"><img src="docs/trip.png" alt="The mobile robot coming round a corner, with the storage rack behind it"></td>
    <td width="50%"><img src="docs/cell.png" alt="The robot at the tool, holding a cassette over a stand"></td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/pickup.jpg" alt="The fork under the side bars of a cassette in its box"></td>
    <td width="50%"><img src="docs/fork.png" alt="The fork carrying a cassette over the stands"></td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/wafers.jpg" alt="Wafers in a cassette"></td>
    <td width="50%"><img src="docs/above.jpg" alt="Four open boxes on the turntable from above, with the arm hidden"></td>
  </tr>
  <tr>
    <td width="50%"><img src="docs/crash.jpg" alt="A shifted cassette tipped by the fork"></td>
    <td width="50%"><img src="docs/placed.jpg" alt="Two cassettes on their stands"></td>
  </tr>
</table>

Blender draws every picture. The moving ones, and most photos, show recorded simulations. The physics itself uses only simple boxes.

## Run it

Set up one simulator, or both, with [INSTALL.md](INSTALL.md). Then try one transfer, or the whole trip with an emergency stop in a corner:

    pixi run python transfer.py gazebo trapezoid 0.8       # Gazebo
    pixi run python trip.py --gazebo --stop 2.5 --where corner

    python transfer.py genesis trapezoid 0.8               # Genesis
    python trip.py --stop 2.5 --where corner

[All commands](DETAILS.md#run-it) · [What each file does](DETAILS.md#how-it-works)

## Limits

This is a simulation, and nothing has been tested on real hardware. The friction of 0.3 and how much the arm shakes are my assumptions. Both simulators agree that a bad pickup fails, but not on how far the cassette tips. Right at the sliding limit, at 1.6 m/s, they disagree. [All limits](DETAILS.md#limits)

## Licence

MIT. The UR10e arm is from Universal Robots, under the [BSD-3 licence](cell/ur10e/LICENSE).

Inspired by the mobile robot in [European patent application EP 4 663 353 A1](https://patents.google.com/patent/EP4663353A1/en).
