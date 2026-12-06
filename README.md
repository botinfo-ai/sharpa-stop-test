# sharpa-stop-test

**Press stop on a robot hand that is holding something, and the stop has two jobs that pull against each other: keep
the object, and let go of a finger caught between the hand's fingers. This test measures both jobs, per software stop
mode, on the published MuJoCo model of the Sharpa Wave hand, and then swaps in one thing: the joint friction measured
on the real hand in a published paper, which is 4 to 9 times higher than the model's.**

Simulation only. The hand is MuJoCo Menagerie's `sharpa_wave/right_hand.xml` at commit
[`98a70c5`](https://github.com/google-deepmind/mujoco_menagerie/tree/98a70c569c4c1b6da467a20012f766ee1f8dc521/sharpa_wave),
fixed in the world. Nothing here says what a real Sharpa Wave does: it is data about one published model under stated
settings, with one parameter replaced by a published measurement.

## Run it

```
./run.sh
```

Needs `python3` 3.9 to 3.12 and `git` (another interpreter: `PYTHON=/path/to/python3.12 ./run.sh`). It makes a venv,
installs `mujoco==3.3.7` and `numpy==2.0.2`, fetches only `sharpa_wave/` from Menagerie and only
`wave_01/W01_firmware_joint_limits/` from Sharpa's model repo, each at a pinned commit, and runs
`sharpa_stop_measured.py` (about 2 minutes), then `check_firmware_limits.py` (a second). The printout goes to
`out/stdout.txt`, every trial to `out/results.json`, the table to `out/summary.json`, the firmware check to
`out/firmware_check.txt`.

It ends with one line. On fresh copies of this folder on our Mac (2026-11-29) it read:

```
BOTINFO-RESULT sharpa-stop-test | rows cea25dc2 | sealed cea25dc2 MATCH | mujoco 3.3.7 numpy 2.0.2 | Darwin arm64 py3.9.6
BOTINFO-RESULT sharpa-stop-test | rows cea25dc2 | sealed cea25dc2 MATCH | mujoco 3.3.7 numpy 2.0.2 | Darwin arm64 py3.12.13
```

`MATCH` means your machine printed every result row of our sealed run (timing lines left out). Nothing is sent
anywhere; paste the line in an issue if you want to tell us what you got.

## The friction numbers

| source | finger MCP | finger PIP | finger DIP | thumb CMC | thumb MP | thumb IP |
|---|---|---|---|---|---|---|
| Sharpa's own MJCF, [`sharpa-urdf-usd-xml` @ `6eea427`, `right_sharpa_wave.xml` lines 29-43](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml/blob/6eea427eb24189519f32b9f21674cd534d3f973c/wave_01/right_sharpa_wave/right_sharpa_wave.xml#L29-L43), `frictionloss` (N·m) | 0.07456 | 0.01276 | 0.00379 | 0.132 | 0.07456 | 0.01276 |
| Menagerie's copy, [`right_hand.xml` lines 22-35](https://github.com/google-deepmind/mujoco_menagerie/blob/98a70c569c4c1b6da467a20012f766ee1f8dc521/sharpa_wave/right_hand.xml#L22-L35) (its README: values "matched to the Sharpa controller specs") | same | same | same | same | same | same |
| Measured on a real Sharpa Wave: Zhu et al., *MIDAS Hand*, [arXiv 2607.14487v1](https://arxiv.org/abs/2607.14487v1), Table III, "Single-joint backdrive torque" | 0.35 | 0.11 | 0.03 | 0.62 | 0.32 | 0.07 |
| measured / model | 4.7x | 8.6x | 7.9x | 4.7x | 4.3x | 5.5x |

How the paper's authors measured it (their words): "Actuators are torque-disabled", "All other joints of the hand are
locked so that only the joint under test rotates", and "the force at motion onset is converted to joint torque through
the measured moment arm". The same table gives 0.02 N·m at every active joint of the MIDAS Hand (it lists the MIDAS
finger DIP as passive).

Sharpa's newer high-fidelity model ([`87de65d`, 2026-11-26, `right_sharpa_wave.xml` lines 180-193](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml/blob/87de65dc893569ea638a69853ef6340008898eb1/wave_01/sharpa_wave_high_fidelity/right_sharpa_wave_high_fidelity/right_sharpa_wave.xml#L180-L193))
keeps the same friction values.

Assumptions, also in the script header: Table III gives one MCP and one CMC value without the axis, so both axes of a
joint get it; the thumb "MP" is the model's thumb MCP_FE and MCP_AA; ring and pinky get the finger values; the pinky
CMC (not measured) keeps the model's 0.012. A breakaway torque is static friction, while MuJoCo's `frictionloss` is one
constant level, so the `limp_measured` row reads high and `limp_measured_half` brackets it from below.

## The test

Every grasp is made at the published model's settings. Then stop is pressed, and each stop mode starts from the same
saved state, so every row below is the same set of trials. The six stop modes are this test's own definitions, not
stop modes that Sharpa's firmware provides:

| mode | what the hand gets after stop |
|---|---|
| `hold_target` | the joint targets it had at the stop tick (power on) |
| `zero_cmd` | every joint target set to 0 (the hand opens) |
| `limp_model` | actuators off (gain and bias 0), joint friction as the model sets it |
| `limp_measured` | actuators off, joint friction from Table III |
| `limp_measured_half` | actuators off, half of Table III |
| `limp_midas` | actuators off, 0.02 N·m at every joint: Sharpa's shape with MIDAS Hand's measured friction, a stand-in for "a very backdrivable hand", not a model of MIDAS |

**The grasp poses and Sharpa's firmware limits.** Sharpa publishes two kinds of joint limits for the Wave
([`d2db0b8`, 2026-11-24, `wave_01/W01_firmware_joint_limits/`](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml/tree/d2db0b8ba4aeb737e6274d4c4386e210eedfa1da/wave_01/W01_firmware_joint_limits)):
a fixed range per joint in `joint_soft_limits.py`, which that folder's README says "is the same with the soft limits in
firmware", and, in `firmware_lookup_tables.py`, a range for each of the six side joints that depends on the angle of
the bending joint beside it. The test script keeps every grasp target inside the fixed ranges. `check_firmware_limits.py`
checks the four grasp targets against both, reading each side joint's range at its bending joint's target angle: all
inside. The closest is the thumb CMC side joint of one grasp, at 0.1047 rad against a cap of 0.1222 rad with the
thumb CMC bending joint at 105°. These are the commanded targets; the angles the joints reach while gripping differ
somewhat, and the tables are checked on the targets only, not enforced while the hand moves.

**Job A, keep the object.** A box (half-size 15, 20 or 25 mm; 50 or 150 g) is grasped with gravity off, at 2 finger
flexions, 2 thumb placements and 4 offsets; gravity then turns on along one of 6 axes. Boxes still held (at least two
hand contacts) go on to the stop: 148 of 576 placements. A box counts as dropped if it moves more than 2 cm in the 2 s
after stop.

**Job B, let a finger go.** A finger stand-in (a capsule of radius 8 or 10 mm, 50 g, on one slide joint with damping
0.5 N·s/m) sits between the thumb and the index or middle finger as the hand closes. It counts as trapped if at least
two parts of the hand touch it and a 2 N probe moves it less than 5 mm. 0.2 s after stop a pull ramps from 0 to 20 N
over 2 s, either `out` (away from the palm; 153 trapped trials) or `along` (across the fingers; 102 trapped trials).
It escapes when it has moved 3 cm.

**The control.** The same capsule with no hand reaches 3 cm at a pull of **1.04 N** under the same ramp (printed by
the script). A pull near 1.04 N means the hand no longer holds the finger at all.

## Result

**Sealed run `20261125-1007`**, made by BotInfo's sealed simulation runner (no network access), with Menagerie's `sharpa_wave/`
at the pinned commit. Its printout and table are in `sealed_20261125-1007/`. Before it, two local runs
with the same grasp set printed the same result rows (the script header records both), and `./run.sh` on fresh copies
of this folder printed them again (the `MATCH` lines above).

**Not a blind test.** The predictions P1-P6 at the top of `sharpa_stop_measured.py` were written before any number of
the script. After its first local run, the grasp set was changed (that first set's thumb poses broke Sharpa's fixed
firmware limits) and the light-pull analysis (the "at a pull of 5 N or less" column and the paired counts) was added.
So the rows below were not predicted blind; the first set's rows are in the script header.

| stop mode | boxes dropped | finger out by 20 N, `out` / `along` | finger out at a pull of 5 N or less, `out` | median pull at escape, `out` / `along` (N) |
|---|---|---|---|---|
| hold_target | 15/148 | 63/153, 72/102 | 10/153 | 10.32, 8.7 |
| zero_cmd | 134/148 | 153/153, 102/102 | 148/153 | 0.76, 0.97 |
| limp_model | 77/148 | 153/153, 102/102 | **142/153** | 2.66, 1.49 |
| limp_measured | 58/148 | 148/153, 102/102 | **42/153** | 7.3, 3.31 |
| limp_measured_half | 60/148 | 153/153, 102/102 | 78/153 | 4.78, 2.73 |
| limp_midas | 113/148 | 153/153, 102/102 | 148/153 | 3.2, 1.26 |

Paired, trial by trial: 100 of the 153 trapped `out` fingers are freed at 5 N or less with the model's friction and
not with the measured friction; none goes the other way. 20 boxes drop only at the model's friction, 1 only at the
measured.

What it shows, on this model:

- **The maker's friction makes the motors-off stop look about three times kinder to a trapped finger at a light
  pull** (142 vs 42 of 153 freed at 5 N or less). By 20 N nearly every finger is out either way (153 vs 148): the
  difference is how hard the pull must be, not whether the finger gets out.
- **No stop mode did both jobs.** The bar, written in the script header before its numbers: at most 15% of boxes
  dropped, the finger out in at least 90% of trapped trials in both directions, both median pulls at most 5 N.
  Holding drops 15 of 148 but frees only 63 of 153 `out` fingers by 20 N; opening frees all and drops 134.
- **The hand's friction moves the trade-off.** Limp at 0.02 N·m (MIDAS-like) drops 113 of 148 boxes, against 77 at
  the model's friction and 58 at the measured friction.
- Mined from the same trials, reported only: at the measured friction, drops by gravity direction were -z 14/26,
  +z 6/22, -x 4/25, +x 14/22, -y 13/20, +y 7/33.

Of the predictions, P1, P4 and P6 held; P2 and P5 failed; P3 (a gap of 25 points or more in the share freed by 20 N
or in drops) fell between its bars. The share freed at a light pull, where the gap is, was not one of the predictions.

## The script's digests

The sealed runner recorded this sha256 of the script it ran (`sharpa_stop_measured.py`):
`96b5191420c90ee4447011384bea196ef8aeeeafcfcd94cdb00a95dad41eed99`

The copy in this repo differs from that file only in its comments, reworded on 2026-11-29 for outside readers (they had
carried our internal working notes). The code is the same (Python's `ast` parse of the two files is identical), so its
sha256 is now:
`bd722ba81ce846170c741b50c2a016430683864a66a03a7a91a36c74d71e780e`

`./run.sh` on a fresh copy of this folder reproduces the sealed printout row for row (the `MATCH` lines above); that,
not the digests, is the check that matters.

## Limits

- One published model, with one parameter replaced by one paper's measurement of one hand. Meshes collide as MuJoCo
  shapes, not as the real parts.
- A rigid capsule on one slide joint is not a human finger: it cannot twist, deform or snag. The 5 N line is our own
  engineering budget, not a pain or injury threshold.
- MuJoCo's `frictionloss` is a constant joint friction; a real joint's friction changes with load, speed, temperature
  and wear.
- The script applies Sharpa's fixed firmware ranges; the side-joint lookup tables are checked on the four grasp
  targets, not applied while the hand moves.

## Use it on your hand

The script reads the hand from `inputs/menagerie/sharpa_wave/`. For another hand, change the model path, the closing
postures and the geom names; the stop modes are a few lines in `load()` and `stop_ctrl()`, and `measured_fl()` is
where a measured friction goes.

Issues, corrections and runs on other hands are welcome, above all a measured unpowered backdrive torque for another
commercial hand.
