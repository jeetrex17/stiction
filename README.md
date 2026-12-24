# Stiction

How fast can a robot carry a wafer cassette when only friction holds it?

![A robot arm carrying a wafer cassette on a two-rail fork](docs/cell.png)

A fork with two rails lifts a cassette by its side bars and moves it 0.5 m. Nothing clamps it. Move too fast and it slides. This project predicts when that happens, then tests the prediction in two physics simulators, Gazebo and Genesis.

## Results

The distance is how far the cassette slides on the fork.

| Speed profile | Carry time | Friction | Hand calculation | Gazebo | Genesis | Outcome |
|---|---|---|---|---|---|---|
| Trapezoid | 0.9 s | 0.3 | 0 mm | 0 mm | 0 mm | Placed |
| Trapezoid | 0.8 s | 0.3 | 17.7 mm | 17.6 mm | 17.5 mm | Placed |
| Trapezoid | 0.7 s | 0.3 | 56.1 mm | 55.9 mm | 55.7 mm | Off target |
| S-curve | 0.95 s | 0.3 | 0.4 mm | 0.4 mm | 0.3 mm | Placed |
| Quintic | 0.95 s | 0.3 | 2.4 mm | 2.4 mm | 2.4 mm | Placed |
| Trapezoid | 0.8 s | 0.2 | 91.8 mm | 91.5 mm | 91.4 mm | **Dropped** |

The last row is the same move as the second one, with a little less friction. The cassette slides past the edge of the stand and falls. Watch it [placed](docs/placed_trapezoid_0.8s_mu0.3.mp4) and [dropped](docs/dropped_trapezoid_0.8s_mu0.2.mp4).

## The idea

Friction can speed the cassette up by at most μg, about 2.9 m/s² when μ = 0.3. If the fork accelerates harder than that, the cassette slides. Mass cancels out, so a heavier cassette slides at the same point.

A smoother motion is not automatically safer. For the same distance and time, the S-curve and quintic profiles need a higher peak acceleration than the trapezoid used here. At 0.95 s both slide a little, while the trapezoid does not slide even at 0.9 s.

The 0.8 s move slides back while speeding up, then forward again while braking, and ends almost where it started. So a good final position does not prove that nothing slipped.

The 0.7 s move is worse. The cassette slides back 18 mm, hits the back of the fork, then slides 56 mm forward while braking and stays there.

![The fork under the cassette's side bars](docs/fork.png)

## How it works

| File | What it does |
|---|---|
| `design.py` | Every size, mass and friction value the physics uses |
| `motion.py` | Trapezoid, S-curve and quintic speed profiles |
| `run_gazebo.py`, `run_genesis.py` | The same transfer in each simulator |
| `score.py` | Predicts the slide, measures it, and says placed, off target or dropped |
| `cell/` | The robot cell in the pictures |

The cassette is a free body. It is never attached to the fork. The physics uses only simple boxes, and the detailed models are pictures that touch nothing.

## Run it

Set up one simulator with [INSTALL.md](INSTALL.md), then:

    python transfer.py gazebo trapezoid 0.8            # one transfer
    python transfer.py gazebo trapezoid 0.8 --mu 0.2   # with less friction
    python check.py gazebo                             # rerun the table above
    python view_gazebo.py trapezoid 0.8                # video of the full cell

`transfer.py` and `check.py` also take `genesis`. To see a saved Genesis run, use `python view_genesis.py runs/NAME.csv`.

## Limits

- The cassette's outside size and empty weight come from a published 200 mm cassette. Friction and all other values are my assumptions.
- The fork follows a set path, and the arm is drawn to match it. Its joint speeds stay under 65% of the UR10e limits, but motors, torque and flexing are not simulated.
- "Placed" means within 5 mm of the target, which is my own limit.
- Nothing has been tested on real hardware.

## Licence

MIT. The UR10e arm is from Universal Robots, under the [BSD-3 licence](cell/ur10e/LICENSE).
