# Simulation

A two-legged robot on wheels does a stunt show in MuJoCo. After two shoves at the start that show off its balance, nothing moves it except its six motors, gravity and the ground.

| File | What it does |
|---|---|
| `show.py` | The running order: watch it live, or test it with `--try 20` |
| `robot.py` | The reflexes: balance, leg springs, lean, and control in the air |
| `moves.py` | Riding, jumping and flipping |
| `course.py` | The line through the bends, with speeds and leans |
| `practise.py` | Finds good jumps by trying many |
| `window.py` | Draws the show and moves the camera |
| `build_scene.py` | Writes the robot and track from `design.py` |
| `checks.py` | Compares the physics with calculations |
| `stress.py` | Makes the show harder until the robot falls |

## How it works

- **Balance:** the robot is a stick standing on wheels. To speed up it first leans forwards, then drives to stay under itself.
- **One-leg ramp:** each leg is a spring that changes length by itself. The two work against each other to keep the body level.
- **Jumps:** it crouches, pushes off, folds its legs and stretches them for the landing. Folding also makes it spin faster in a flip. In the air it trims its angle by speeding up or braking its wheels.
- **Practice:** the step jump and the backflip came from trying hundreds of versions and keeping the best. Each was then tried 24 times with small random changes to its approach, and landed all 24.
- **Bends:** it leans in until gravity and the turn cancel out. To get into a lean it first steers slightly the wrong way, like a motorbike rider.

## Results

| 20 shows, about 52 seconds each | Result |
|---|---|
| Finished without a crash | 20 of 20 |
| Most the body tilted sideways on the one-leg ramp | 0.3° |
| Top speed | 6.3 m/s |
| Most it leaned, on the banked wall | 45° |

### How hard can it get

Three shows each. The robot is not told about the change.

| Change | Shows finished | Where it fell |
|---|---|---|
| Nothing changed | 3 of 3 |  |
| 5% heavier body | 3 of 3 |  |
| 10% heavier body | 3 of 3 |  |
| **20% heavier body** | **0 of 3** | Backflip |
| Tyre grip 0.9 | 3 of 3 |  |
| **Tyre grip 0.8** | **0 of 3** | Full speed |
| **Tyre grip 0.7** | **0 of 3** | Full speed |
| Motors 10% weaker | 3 of 3 |  |
| **Motors 20% weaker** | **0 of 3** | Up the step |
| **Motors 30% weaker** | **0 of 3** | Up the step, Hop |
| Tilt sense off by about 0.2 degrees | 3 of 3 |  |
| Tilt sense off by about 0.5 degrees | 3 of 3 |  |
| Tilt sense off by about 1.0 degrees | 3 of 3 |  |

## Checks

| Check | Result |
|---|---|
| Floor pushes back with the robot's weight | 129.5 N, expected 129.5 N |
| Standing still for 10 s | Rolls 0.21 m |
| Outside force on the robot after the two shoves | 0 |
| Motors over their limits | Never |
| Fall speed gained per second in the air | 9.84 to 9.86 m/s², expected 9.81. The difference shrinks with the time step |
| Spin kept through the backflip | Within 0.4% |
| Lean in steady bends against the calculated lean | 1.7° off on average |

## Limits

- The stunts are the same in every show. Only the tricks at the start and their order change.
- The robot knows the track in advance. It does not see it.
- It feels its own tilt and joints exactly, with no delay, and it knows its exact position.
- Motors reach their torque at once and at any speed, and gears have no play.
- A front flip off the step was tried in 448 versions and never landed.
- It cannot stand up again after a fall.

## Run it

See the [guide](../GUIDE.md). On laptops with two graphics chips, the NVIDIA one is used for drawing. The physics runs on the processor.
