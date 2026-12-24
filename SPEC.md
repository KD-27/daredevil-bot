# Daredevil Bot: Specification v1.0

**Status:** draft, 25 December 2026. Simulation project: nothing will be built.

## Goal

A two-legged robot with wheels for feet performs a stunt show by itself: balancing, tricks, a one-leg ramp, a jump onto a step, a flip off it, and bends at full speed. Tested in MuJoCo, for learning and as a demo.

## Robot

| Item | Specification |
|---|---|
| Legs | Two, each with a hip motor, a knee motor and a driven wheel |
| Leg length, hip to axle | 150 to 425 mm |
| Wheels | 200 mm across, 380 mm apart |
| Weight | 13.2 kg |
| Strongest pull | Hip 45 Nm, knee 60 Nm, wheel 12 Nm |

## Track

| Item | Specification |
|---|---|
| One-leg ramp | 200 mm high, under the right wheel only: up, flat, down |
| Step | 450 mm high, 3.2 m long |
| Flat bends | Four, 3.6 m radius |
| Banked wall | One long bend, 3.8 m radius, banked 38° |

## Milestones

| # | Milestone | Done when |
|---|---|---|
| 0 | Specs agreed | SPEC.md approved |
| 1 | Balance | Stands for 10 seconds, takes shoves, and the physics matches the calculations |
| 2 | Tricks and the one-leg ramp | Dances, spins and hops, and crosses the ramp with its body level within 2° |
| 3 | Step and flip | Jumps onto a 450 mm step and flips off it, landing on its wheels |
| 4 | Full-speed bends | Takes flat bends both ways and a banked wall without lifting off or falling |
| 5 | Version 1 release | 20 of 20 shows finish without a crash. Guide and demo video |

## Not in version 1

A robot designed in FreeCAD, cameras to see the track, steering it yourself, and building the real robot.
