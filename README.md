# Daredevil Bot

A two-legged robot with wheels for feet. It balances, dances, hops, jumps onto a step, backflips off it, and leans through bends and a banked wall like a dirt bike. Nobody steers it: it does the whole show by itself.

> [!WARNING]
> **Simulation project.** Everything here is designed and tested in simulation. Nothing has been built.

![A backflip off a 45 cm step, in slow motion](media/flip.webp)

**What the simulation shows**

- **The whole show:** 20 of 20 shows finished without a crash, about 52 seconds each
- **One-leg ramp:** one wheel climbs a 20 cm ramp while the other stays on the floor, and the body tilts sideways 0.3° at most
- **Backflip:** off a 45 cm step, using only its six motors
- **Bends:** up to 6.3 m/s (23 km/h), leaning up to 45° on the banked wall

![The banked wall](media/wall.webp)

![One leg goes over the ramp](media/ramp.webp)

- [**Run it yourself**](GUIDE.md)
- [Specification](SPEC.md)
- [Roadmap and progress](ROADMAP.md)

| Version | What it does | Video |
|---|---|---|
| [v1.0](https://github.com/KD-27/daredevil-bot/releases/tag/v1.0) | The first show: tricks, one-leg ramp, step jump, backflip, bends and a banked wall | 55 seconds, on the release page |

| Folder | Contents |
|---|---|
| `sim/` | MuJoCo simulation, robot control and tests |
| `media/` | Pictures and the video scripts |

[`design.py`](design.py) holds every dimension, weight and motor limit.

Code is under the [MIT licence](LICENSE).
