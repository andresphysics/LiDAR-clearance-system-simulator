# LiDAR Clearance System Simulator

A 2D Python simulator for the LiDAR Clearance System (LCS), an operator-warning concept for a vehicle stopped beside a platform.

Six simulated LiDAR units — three on each side of a 12 m train section — scan the platform areas beside the vehicle. The program groups the returns, filters out isolated noise, sorts confirmed objects into clearance zones, and gives the operator one status:

- **CLEAR** — no confirmed object needs a warning
- **CAUTION** — a confirmed object is in the Caution zone
- **STOP NOW** — a confirmed object is in the Foreign zone
- **STOP NOW — SENSOR FAULT** — a LiDAR unit is blocked or unavailable

This is a simulator and test bench. It uses synthetic objects and simulated LiDAR returns; it does not receive data from real LiDAR hardware and is not a safety system.

## Clearance zones

Distances are measured from the side of the train.

| Zone | Distance | Operator status |
| --- | ---: | --- |
| Foreign | 0–1.0 m | STOP NOW |
| Caution | 1.0–2.0 m | CAUTION |
| Safe | 2.0–3.5 m | CLEAR |

## How the detection works

Each of the six units casts 321 rays across a 160° fan. The detection pipeline runs 10 scans per second and adds Gaussian range noise (σ = 0.02 m) to the simulated returns.

Returns are then:

1. Classified by their distance from the train side.
2. Grouped into clusters; points within 0.3 m of each other can join the same cluster.
3. Filtered by size — clusters with fewer than 4 points are rejected as noise.
4. Tracked across scans — a cluster must persist for 3 consecutive scans before it can change the operator status.
5. Reduced to one banner status, with a blocked unit failing safe to **STOP NOW — SENSOR FAULT**.

That filtering is why one isolated noise point in the Foreign zone stays **CLEAR**, while a real bag in the same zone produces **STOP NOW**.

## Run it

Requires Python 3 with `pygame-ce` and `numpy`.

```bash
python3 -m pip install -r requirements.txt
python3 main.py
```

All tunable values — train size, zone widths, scan rate, noise, clustering and persistence settings, and the scenario presets — live in `config.py`, with units.

## Controls

| Input | Action |
| --- | --- |
| `1`–`7` | Load a test scenario (press again to reset it) |
| `P` / `B` / `O` / `N` | Arm a Person, Bag, Box, or Noise point, then click to place it |
| Left-drag | Move a placed body |
| Right-click or `Delete` | Remove a body |
| `X` | Remove all bodies |
| `V` | Cycle Clean / Beams / Sweep views |
| `Space` | Pause or resume |
| `Esc` | Disarm the current tool or clear the selection |

## Test scenarios

| Key | Scenario | Expected status |
| ---: | --- | --- |
| 1 | Clear platform | CLEAR |
| 2 | Passenger in the Caution zone | CAUTION |
| 3 | Passenger in the Foreign zone | STOP NOW |
| 4 | Bag in the Foreign zone | STOP NOW |
| 5 | Single noise point in the Foreign zone | CLEAR |
| 6 | One LiDAR unit blocked | STOP NOW — SENSOR FAULT |
| 7 | Safe object on one side, Foreign object on the other | STOP NOW |

After a scenario settles, the terminal prints the resulting status and whether it matches the expected status.

## Scope and limitations

- Synthetic 2D scene with simulated ray casting; no real sensor input.
- Objects are simple shapes (person, bag, box, single noise return).
- Zone boundaries and filter settings are design choices in `config.py`, not values from an operating railroad or transit system.
- A future version of the actual LCS would be a separate program that takes in real LiDAR data, determines the clearance status, and delivers it to the operator.
