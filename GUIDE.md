# Guide

How to run the robot on your own computer. Tested on Windows 11 with Python 3.14.

## 1. Get ready

You need [Git](https://git-scm.com) and [Python](https://www.python.org/downloads/). In PowerShell:

```powershell
git clone https://github.com/KD-27/daredevil-bot
cd daredevil-bot
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

## 2. Watch the show

```powershell
.venv\Scripts\python sim\show.py
```

A new show starts when one ends. Add `--seed 5` for a particular one.

| Key | What it does |
|---|---|
| C | Follow the robot from behind, or go back to the moving camera |
| R | New show |
| Q | Quit |

On a slow computer the show runs slower, but it does not skip.

## 3. Test it

| Command | What it does |
|---|---|
| `sim\show.py --try 20` | Runs 20 shows without drawing and counts the crashes, about a minute and a half |
| `sim\checks.py` | Compares the physics with calculations |
| `sim\stress.py` | Makes the show harder until the robot falls |

The [simulation page](sim/README.md) explains the numbers.

## 4. Change something

| To change | Edit | Then run |
|---|---|---|
| Leg length, weights, motor strength | `design.py` | `sim\practise.py step`, then `sim\practise.py back` |
| The ramp and the step | `RAMP` and `STEP` in `sim\build_scene.py` | `sim\practise.py step` |
| The bends and the wall | `CURVES` and `WALL` in `sim\course.py` | `sim\show.py --try 20` |
| Top speed | `FAST` and `WALL_FAST` in `sim\course.py` | `sim\show.py --try 20` |
| Slow motion | `SLOW` in `sim\window.py` | `sim\show.py` |

`practise.py` takes about a minute and prints the best jump it finds. Copy its numbers into `STEP` or `BACK` in `sim\show.py`.

To remake the video, run `media\film.py`. The realistic version is drawn in Blender 5.3 and takes over an hour: the three steps are at the top of `media\realistic.py`.
