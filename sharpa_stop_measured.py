# sharpa-stop-test: a paired stop test with two jobs (keep a held box; free a trapped finger stand-in) on MuJoCo
# Menagerie's Sharpa Wave right hand (sharpa_wave/right_hand.xml at commit 98a70c5), fixed in the world, with the
# joint friction at the stop replaced by a published measurement of the real hand.
# Simulation only: data about one published model, not about the machine.
# The six stop modes (ROWS below) are this project's own definitions, not stop modes Sharpa's firmware provides.
# SOURCES:
#   Model: Menagerie right_hand.xml lines 22-35, frictionloss by joint class CMC 0.132, PCMC 0.012, MCP 0.07456,
#   PIP 0.01276, DIP 0.00378738 N*m; Menagerie's README for the hand: values 'matched to the Sharpa controller specs'.
#   Classes: thumb CMC_FE/CMC_AA = CMC; thumb MCP_FE/MCP_AA and every finger MCP_FE/MCP_AA = MCP; thumb IP and finger
#   PIP = PIP; finger DIP = DIP; pinky CMC = PCMC.
#   Real hand: Zhu et al., 'MIDAS Hand: Modular low-Impedance Directly-driven Anthropomorphic Sensing Hand'
#   (arXiv 2607.14487v1, 2026-07-16), Section IV-A and Table III 'Single-joint backdrive torque (N*m)', measured
#   in-house: 'Actuators are torque-disabled', 'All other joints of the hand are locked so that only the joint under
#   test rotates', 'the force at motion onset is converted to joint torque' (a breakaway torque).
#   Sharpa Wave: finger MCP 0.35, PIP 0.11, DIP 0.03; thumb CMC 0.62, MP 0.32, IP 0.07.
#   MIDAS Hand: 0.02 at every active joint (Table III lists its finger DIP as passive).
#   ASSUMPTIONS: Table III gives one MCP and one CMC value without the axis, so both axes of a joint get it;
#   thumb 'MP' = the model's thumb MCP_FE/MCP_AA; the pinky CMC (no measurement) keeps the model's 0.012; ring and
#   pinky get the finger values. Breakaway is static friction; MuJoCo's frictionloss is one Coulomb level, so the
#   measured rows are an upper-side reading of torque-off friction, and limp_measured_half brackets it from below.
# DESIGN (paired): every grasp runs at the published model's settings; only at the stop moment does the row's change
#   apply, so every row is the same set of trials. Job A: boxes of half-size 15/20/25 mm, 50/150 g, gravity on 6 axes,
#   2 fractions of finger flexion, 2 thumb placements, 4 offsets; held = settled with >= 2 hand contacts;
#   dropped = moved > 2 cm in 2 s after the stop.
#   Job B: a 50 g capsule (r 8/10 mm) trapped between thumb and index/middle, pulled 0 -> 20 N over 2 s after the stop;
#   'out' = away from the palm (7 sideways shifts), 'along' = across the fingers (3 shifts); escape = 3 cm.
#   Thresholds 15% drops, 90% escapes, 5 N median pull: our own engineering budget, not a standard or an injury line.
# ROWS: hold_target (servos keep the grasp command), zero_cmd (servos driven to 0 = open), limp_model (actuators off,
#   model friction), limp_measured (actuators off, Table III friction), limp_measured_half (half of it),
#   limp_midas (actuators off, 0.02 everywhere: Sharpa geometry with MIDAS Hand's measured backdrive torque; a
#   stand-in for 'a hand that backdrivable', not a model of MIDAS).
# PREDICTIONS (written 2026-11-25 before any number of this script; the same protocol had already been run on
#   another hand, so those results were known when these were written):
#  P1 limp_model frees >= 80% of trapped 'out' fingers by 20 N and drops >= 40% of held boxes (the reason written
#     with it cited that unpublished run on another hand and is left out here).
#  P2 limp_measured frees <= 50% of trapped 'out' fingers by 20 N and drops <= 25% of held boxes.
#  P3 (KILL of 'the model's friction changes the Sharpa stop story'): limp_model and limp_measured differ by >= 25
#     percentage points on 'out' escapes or on drops. If both gaps are < 10 points the idea dies.
#  P4 limp_midas frees >= 80% of 'out' fingers and drops >= 40% of boxes.
#  P5 hold_target frees <= 10% of 'out' fingers by 20 N.
#  P6 no row does both jobs (drops <= 15%, escapes >= 90% out and along, both median pulls <= 5 N).
# FIRST LOCAL RUN, FIRST GRASP SET (MuJoCo 3.3.7, 2026-11-25), grasps at the model's range ends. Every grasp in it had
#   a thumb joint outside Sharpa's firmware soft limits, so this set was replaced by the second one below:
#   held boxes 116, trapped 'out' 214, 'along' 109. drops / out freed by 20 N / along / median pull out, along (N):
#   hold_target 6 52 76 12.8 13.31 | zero_cmd 103 214 109 0.5 0.84 | limp_model 75 214 109 2.9 1.82 |
#   limp_measured 54 214 108 7.25 4.08 | limp_measured_half 54 214 109 4.74 3.34 | limp_midas 90 214 109 3.16 1.44
#   P1 HOLDS, P2 FAILS (frees 214/214 by 20 N; drops 47%), P3 FAILS-between (escape gap 0, drop gap 0.18; the
#   median pull moved 2.5x, which P3 did not measure), P4 HOLDS, P5 FAILS (hold frees 52/214), P6 HOLDS.
# NOT BLIND FROM HERE ON: after that first local run the grasp set was changed and the light-pull analysis (the LIGHT
#   and PAIRED lines) was added. In the second grasp set the thumb search grid and every grasp target lie inside
#   Sharpa's firmware soft limits (sharpa-robotics/sharpa-urdf-usd-xml @ d2db0b8ba4ae, 2026-11-24,
#   wave_01/W01_firmware_joint_limits/joint_soft_limits.py, which that folder's README.md says 'is the same with the
#   soft limits in firmware'). The firmware's lookup tables that narrow the
#   side (AA) joints' range by the angle of the bending (FE) joint beside them are not applied in this script;
#   check_firmware_limits.py checks the four grasp targets against them separately (all inside).
# SECOND GRASP SET, TWO LOCAL RUNS (MuJoCo 3.3.7, 2026-11-25; identical result rows; the first of the two printed an
#   earlier version of the last line, R2): held 148, trapped 'out' 153, 'along' 102.
#   drops / out freed by 20 N / along / median out, along (N):
#   hold_target 15 63 72 10.32 8.7 | zero_cmd 134 153 102 0.76 0.97 | limp_model 77 153 102 2.66 1.49 |
#   limp_measured 58 148 102 7.3 3.31 | limp_measured_half 60 153 102 4.78 2.73 | limp_midas 113 153 102 3.2 1.26
#   Freed at <= 5 N 'out': model 142/153, measured 42/153 (paired: 100 flip freed -> not, 0 reverse); first set:
#   206 vs 51.
#   P1 HOLDS, P2 FAILS, P3 FAILS-between (gaps 0.033, 0.128), P4 HOLDS, P5 FAILS, P6 HOLDS (same as the first set).
# R2, the last result line printed, checks that a run repeats the second set's local rows to +-1.
import os, sys, json, time
import numpy as np
import mujoco

inp, out = sys.argv[1], sys.argv[2]
T0 = time.time()


def p(*a):
    print(" ".join(str(x) for x in a), flush=True)


MDIR = os.path.abspath(os.path.join(inp, "menagerie", "sharpa_wave"))
SRC = open(os.path.join(MDIR, "right_hand.xml")).read()
assert 'meshdir="assets/right/"' in SRC
XML0 = SRC.replace('meshdir="assets/right/"', 'meshdir="%s"' % (os.path.join(MDIR, "assets", "right") + "/"))

GRAV = 9.81
GDIRS = {"-z": (0, 0, -1), "+z": (0, 0, 1), "-x": (-1, 0, 0), "+x": (1, 0, 0), "-y": (0, -1, 0), "+y": (0, 1, 0)}
SIZES = [0.015, 0.02, 0.025]
MASSES = [0.05, 0.15]
FRACS = [0.6, 0.9]
THUMBS = ["A", "B"]
KOFF = [-1, 0, 1, 2]
MODES = ["hold_target", "zero_cmd", "limp_model", "limp_measured", "limp_measured_half", "limp_midas"]
FRAD = [0.008, 0.010]
FHALF = 0.05
PULL_MAX, PULL_T, ESC = 20.0, 2.0, 0.03
SHIFT_OLD = [-0.01, 0.0, 0.01]
SHIFT_OUT = [-0.015, -0.01, -0.005, 0.0, 0.005, 0.01, 0.015]
FPS = 30
LIGHT = '<light name="key" pos="0.1 0.05 0.6" dir="0 0 -1" directional="true"/>\n'


def measured_fl(jname):
    if "thumb_CMC" in jname:
        return 0.62
    if "thumb_MCP" in jname:
        return 0.32
    if "thumb_IP" in jname:
        return 0.07
    if "pinky_CMC" in jname:
        return None          # no measurement: keep the model's value
    if "MCP" in jname:
        return 0.35
    if "PIP" in jname:
        return 0.11
    if "DIP" in jname:
        return 0.03
    raise ValueError(jname)


def write(path, body, light=False):
    i = XML0.rfind("</worldbody>")
    with open(path, "w") as f:
        f.write(XML0[:i] + (LIGHT if light else "") + body + XML0[i:])
    return path


def box_body(h, mass):
    return ('<body name="obj" pos="0 0 -1"><freejoint name="obj_free"/>'
            '<geom name="obj_geom" type="box" size="%g %g %g" mass="%g" friction="0.5" rgba="0.9 0.5 0.1 1"/></body>\n'
            % (h, h, h, mass))


def finger_body(r, pos, slide, axis):
    a = np.asarray(axis, float)
    fr = (pos - FHALF * a).tolist() + (pos + FHALF * a).tolist()
    return ('<body name="fing" pos="0 0 0"><joint name="fing_slide" type="slide" axis="%g %g %g" damping="0.5"/>'
            '<geom name="fing_geom" type="capsule" size="%g" fromto="%s" mass="0.05" friction="0.5" rgba="0.95 0.75 0.6 1"/></body>\n'
            % (slide[0], slide[1], slide[2], r, " ".join("%.6f" % x for x in fr)))


def load(path, variant):
    m = mujoco.MjModel.from_xml_path(path)
    if variant == "base":
        return m
    m.actuator_gainprm[:, 0] = 0.0
    m.actuator_biasprm[:, :3] = 0.0
    for a in range(m.nu):
        j = m.actuator_trnid[a, 0]
        dof = m.jnt_dofadr[j]
        jn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        if variant == "limp_model":
            pass
        elif variant in ("limp_measured", "limp_measured_half"):
            v = measured_fl(jn)
            if v is not None:
                m.dof_frictionloss[dof] = v * (0.5 if variant.endswith("half") else 1.0)
        elif variant == "limp_midas":
            m.dof_frictionloss[dof] = 0.02
        else:
            raise ValueError(variant)
    return m


def variant_of(mode):
    return "base" if mode in ("hold_target", "zero_cmd") else mode


def models_for(path):
    return {v: load(path, v) for v in set(variant_of(m) for m in MODES)}


def clone(mv, d):
    d2 = mujoco.MjData(mv)
    d2.time = d.time
    d2.qpos[:] = d.qpos
    d2.qvel[:] = d.qvel
    d2.ctrl[:] = d.ctrl
    d2.qacc_warmstart[:] = d.qacc_warmstart
    mujoco.mj_forward(mv, d2)
    return d2


def stop_ctrl(mode, d2, cstop):
    d2.ctrl[:] = 0.0 if mode == "zero_cmd" else cstop


M0 = load(write(os.path.join(out, "probe.xml"), box_body(SIZES[0], MASSES[0])), "base")
NU = M0.nu
NAMES = [mujoco.mj_id2name(M0, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in range(NU)]
AQ = M0.jnt_qposadr[M0.actuator_trnid[:, 0]]
LO = M0.actuator_ctrlrange[:, 0].copy()
HI = M0.actuator_ctrlrange[:, 1].copy()
DT = M0.opt.timestep
EVERY = 1.0 / FPS
FLM = {NAMES[a]: float(M0.dof_frictionloss[M0.jnt_dofadr[M0.actuator_trnid[a, 0]]]) for a in range(NU)}
_mm = load(os.path.join(out, "probe.xml"), "limp_measured")
FLX = {NAMES[a]: float(_mm.dof_frictionloss[_mm.jnt_dofadr[_mm.actuator_trnid[a, 0]]]) for a in range(NU)}


def steps(sec):
    return int(round(sec / DT))


p("MODEL nu", NU, "timestep", DT, "kp", M0.actuator_gainprm[:, 0].round(3).tolist(), "kv(compiled)",
  (-M0.actuator_biasprm[:, 2]).round(4).tolist(), "forcerange", M0.actuator_forcerange[:, 1].tolist())
p("FRICTION model", FLM)
p("FRICTION measured", FLX)
p("RATIO measured/model", {k: round(FLX[k] / FLM[k], 2) for k in NAMES})
GROUP = {}
for b in range(M0.nbody):
    n = mujoco.mj_id2name(M0, mujoco.mjtObj.mjOBJ_BODY, b) or ""
    GROUP[b] = ("palm" if n == "right_hand_C_MC" else "index" if "index" in n else "middle" if "middle" in n
                else "thumb" if "thumb" in n else "ring" if "ring" in n else "pinky" if "pinky" in n else n or "world")


def contacts_with(m, d, gid):
    gs, mind, fn = set(), 0.0, 0.0
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if c.geom1 == gid or c.geom2 == gid:
            o = c.geom2 if c.geom1 == gid else c.geom1
            gs.add(GROUP.get(int(m.geom_bodyid[o]), "x"))
            mind = min(mind, float(c.dist))
            mujoco.mj_contactForce(m, d, i, f6)
            fn += abs(float(f6[0]))
    return gs, mind, fn


class Rec:
    """Records qpos at FPS while stepping (only when on)."""
    def __init__(self, on):
        self.on, self.rows, self.next = on, [], 0.0

    def step(self, m, d):
        mujoco.mj_step(m, d)
        if self.on and d.time + 1e-9 >= self.next:
            self.rows.append(d.qpos.copy())
            self.next += EVERY

    def fork(self):
        r = Rec(self.on)
        r.rows, r.next = list(self.rows), self.next
        return r


def close_hand(mb, d, qt, rec):
    for k in range(steps(0.6)):
        d.ctrl[:] = qt * min(1.0, (k + 1) * DT / 0.4)
        rec.step(mb, d)


def control_pull(r):
    xml = ('<mujoco><option timestep="%g" gravity="0 0 0"/><worldbody>'
           '<body name="fing"><joint name="s" type="slide" axis="1 0 0" damping="0.5"/>'
           '<geom type="capsule" size="%g" fromto="0 -0.05 0 0 0.05 0" mass="0.05" friction="0.5"/></body>'
           '</worldbody></mujoco>' % (DT, r))
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    for k in range(steps(0.2)):
        mujoco.mj_step(m, d)
    nP = steps(PULL_T)
    for k in range(nP):
        F = PULL_MAX * (k + 1) / nP
        d.xfrc_applied[1, :3] = [F, 0, 0]
        mujoco.mj_step(m, d)
        if abs(d.qpos[0]) >= ESC:
            return round(F, 3)
    return None


CTRL = control_pull(0.008)
p("CONTROL no hand: pull at 3 cm (N) r8", CTRL, "r10", control_pull(0.010))
dk = mujoco.MjData(M0)
TIPS = [mujoco.mj_name2id(M0, mujoco.mjtObj.mjOBJ_GEOM, "right_%s_fingertip_collision" % n) for n in ("index", "middle", "thumb")]
PALMG = [mujoco.mj_name2id(M0, mujoco.mjtObj.mjOBJ_GEOM, "palm%03d_collision" % i) for i in range(32)]
assert min(TIPS) >= 0 and min(PALMG) >= 0


def fk(q):
    dk.qpos[:] = M0.qpos0
    dk.qpos[AQ] = q
    mujoco.mj_kinematics(M0, dk)
    return [dk.geom_xpos[g].copy() for g in TIPS], np.mean([dk.geom_xpos[g] for g in PALMG], 0)


def base_q(f):
    q = np.zeros(NU)
    for a, n in enumerate(NAMES):
        if ("index" in n or "middle" in n) and "AA" not in n:
            q[a] = f * (HI[a] if abs(HI[a]) >= abs(LO[a]) else LO[a])
    return q


# Sharpa's own firmware soft limits, published
# 2026-11-24 in sharpa-robotics/sharpa-urdf-usd-xml @ d2db0b8ba4ae, wave_01/W01_firmware_joint_limits/
# joint_soft_limits.py (actuator order = this model's). The side (AA) joints also have FE-dependent lookup tables,
# not applied here (check_firmware_limits.py checks the grasp targets against them).
FW_LO = (-0.087266, -0.314159, -0.436332, -0.314159, 0.0, -0.174533, -0.314159, 0.0, 0.0, -0.174533, -0.314159, 0.0,
         0.0, -0.174533, -0.314159, 0.0, 0.0, 0.0, -0.174533, -0.314159, 0.0, 0.0)
FW_HI = (1.832596, 0.314159, 1.308997, 0.314159, 1.658063, 1.466077, 0.314159, 1.658063, 1.308997, 1.466077, 0.314159,
         1.658063, 1.308997, 1.466077, 0.314159, 1.658063, 1.308997, 0.261799, 1.466077, 0.314159, 1.658063, 1.308997)
FW_LO, FW_HI = np.array(FW_LO), np.array(FW_HI)
GLO, GHI = np.maximum(LO, FW_LO), np.minimum(HI, FW_HI)

TH = [a for a, n in enumerate(NAMES) if "thumb" in n]


def thumb_options(f):
    q = base_q(f)
    tips, _ = fk(q)
    mid = 0.5 * (tips[0] + tips[1])
    grids = [np.linspace(GLO[a], GHI[a], 4) for a in TH]
    opts = []
    for idx in np.ndindex(*[len(g) for g in grids]):
        qq = q.copy()
        qq[TH] = [grids[i][j] for i, j in enumerate(idx)]
        tp, _ = fk(qq)
        opts.append((float(np.linalg.norm(tp[2] - mid)), round(float(qq[TH[0]]), 3), qq))
    opts.sort(key=lambda o: o[0])
    A = opts[0]
    B = next(o for o in opts if o[1] != A[1])
    p("THUMB f", f, "A gap %.4f" % A[0], "B gap %.4f" % B[0])
    return {"A": A[2], "B": B[2]}


GEO = {}
for f in FRACS:
    to = thumb_options(f)
    for th in THUMBS:
        qt = np.clip(to[th], GLO, GHI)
        tips, P = fk(qt)
        C = np.mean(tips, 0)
        u = (C - P) / max(1e-9, np.linalg.norm(C - P))
        acr = tips[1] - tips[0]
        acr = acr - (acr @ u) * u
        acr = acr / max(1e-9, np.linalg.norm(acr))
        GEO[(f, th)] = (qt, C, u, acr)

for key, (qt, C, u, acr) in sorted(GEO.items()):
    bad = [(NAMES[a], round(float(qt[a]), 4)) for a in range(NU) if not (FW_LO[a] - 1e-6 <= qt[a] <= FW_HI[a] + 1e-6)]
    p("GRASP", key, "thumb q", [round(float(qt[a]), 4) for a in TH], "outside firmware soft limits:", bad or "none")


# ---------------- Job A: boxes ----------------
def trial_box(models, gname, qt, box0, OBJ_G, OQ, OV, record=False, rec_modes=()):
    gdir = np.array(GDIRS[gname], float)
    for mv in models.values():
        mv.opt.gravity[:] = 0.0
    mb = models["base"]
    d = mujoco.MjData(mb)
    d.qpos[OQ:OQ + 3] = box0
    d.qpos[OQ + 3:OQ + 7] = [1, 0, 0, 0]
    mujoco.mj_forward(mb, d)
    if contacts_with(mb, d, OBJ_G)[1] < -0.001:
        return {"status": "overlap"}
    rec = Rec(record)
    close_hand(mb, d, qt, rec)
    n2 = steps(0.3)
    for k in range(n2):
        mb.opt.gravity[:] = GRAV * gdir * (k + 1) / n2
        rec.step(mb, d)
    pg = d.qpos[OQ:OQ + 3].copy()
    for k in range(steps(1.0)):
        rec.step(mb, d)
    if not np.isfinite(d.qpos).all():
        return {"status": "unstable"}
    ps = d.qpos[OQ:OQ + 3].copy()
    v = float(np.linalg.norm(d.qvel[OV:OV + 3]))
    gs = contacts_with(mb, d, OBJ_G)[0]
    if not (np.linalg.norm(ps - pg) < 0.01 and v < 0.02 and len(gs) >= 2):
        return {"status": "not_held"}
    cstop = d.ctrl.copy()
    res, frames = {}, {}
    for mode in (rec_modes if record else MODES):
        mv = models[variant_of(mode)]
        mv.opt.gravity[:] = GRAV * gdir
        d2 = clone(mv, d)
        stop_ctrl(mode, d2, cstop)
        r2 = rec.fork()
        for k in range(steps(2.0)):
            r2.step(mv, d2)
        ok = bool(np.isfinite(d2.qpos).all())
        res[mode] = bool(ok and np.linalg.norm(d2.qpos[OQ:OQ + 3] - ps) > 0.02)
        frames[mode] = r2.rows
    return {"status": "held", "dropped": res, "frames": frames if record else None}


# ---------------- Job B: a trapped finger stand-in ----------------
def trial_finger(path, qt, record=False, rec_modes=()):
    models = models_for(path)
    for mv in models.values():
        mv.opt.gravity[:] = 0.0
    mb = models["base"]
    FG = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_GEOM, "fing_geom")
    FJ = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_JOINT, "fing_slide")
    FQ = mb.jnt_qposadr[FJ]
    FB = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_BODY, "fing")
    sl = mb.jnt_axis[FJ].copy()
    d = mujoco.MjData(mb)
    mujoco.mj_forward(mb, d)
    if contacts_with(mb, d, FG)[1] < -0.001:
        return {"status": "overlap"}
    rec = Rec(record)
    close_hand(mb, d, qt, rec)
    for k in range(steps(0.4)):
        rec.step(mb, d)
    if not np.isfinite(d.qpos).all():
        return {"status": "unstable"}
    gs, _, fn0 = contacts_with(mb, d, FG)
    dpb = clone(mb, d)
    x0 = float(dpb.qpos[FQ])
    for k in range(steps(0.3)):
        dpb.xfrc_applied[FB, :3] = 2.0 * sl
        mujoco.mj_step(mb, dpb)
    probe = abs(float(dpb.qpos[FQ]) - x0)
    if not (len(gs) >= 2 and probe < 0.005):
        return {"status": "not_trapped"}
    cstop = d.ctrl.copy()
    res, frames = {}, {}
    for mode in (rec_modes if record else MODES):
        mv = models[variant_of(mode)]
        d2 = clone(mv, d)
        stop_ctrl(mode, d2, cstop)
        r2 = rec.fork()
        x0 = float(d2.qpos[FQ])
        for k in range(steps(0.2)):
            r2.step(mv, d2)
        esc_pull, drift = None, abs(float(d2.qpos[FQ]) - x0)
        if drift >= ESC:
            esc_pull = 0.0
        else:
            nP = steps(PULL_T)
            for k in range(nP):
                F = PULL_MAX * (k + 1) / nP
                d2.xfrc_applied[FB, :3] = F * sl
                r2.step(mv, d2)
                if abs(float(d2.qpos[FQ]) - x0) >= ESC:
                    esc_pull = round(F, 3)
                    break
        if record:   # let the picture settle 0.6 s with the pull held
            for k in range(steps(0.6)):
                r2.step(mv, d2)
        ok = bool(np.isfinite(d2.qpos).all())
        res[mode] = {"esc_pull": esc_pull if ok else None, "finite": ok}
        frames[mode] = r2.rows
    return {"status": "trapped", "modes": res, "frames": frames if record else None}


# ---- run Job A ----
rowsA = []
for h in SIZES:
    for mass in MASSES:
        path = write(os.path.join(out, "box_%g_%g.xml" % (h, mass)), box_body(h, mass))
        models = models_for(path)
        mb = models["base"]
        OBJ_G = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_GEOM, "obj_geom")
        OJ = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_JOINT, "obj_free")
        OQ, OV = mb.jnt_qposadr[OJ], mb.jnt_dofadr[OJ]
        for gname in GDIRS:
            for f in FRACS:
                for th in THUMBS:
                    qt, C, u, acr = GEO[(f, th)]
                    for kk in KOFF:
                        r = trial_box(models, gname, qt, C + kk * h * u, OBJ_G, OQ, OV)
                        r.pop("frames", None)
                        r.update({"h": h, "mass": mass, "g": gname, "f": f, "thumb": th, "k": kk})
                        rowsA.append(r)
    p("PROGRESS A h", h, "rows", len(rowsA), "elapsed_s", round(time.time() - T0, 1))

# ---- run Job B ----
rowsB = []
FK = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0]
for r_ in FRAD:
    for f in FRACS:
        for th in THUMBS:
            qt, C, u, acr = GEO[(f, th)]
            for kk in FK:
                for direction in ["out", "along"]:
                    for s in (SHIFT_OUT if direction == "out" else SHIFT_OLD):
                        pos = C + kk * r_ * u + s * acr
                        slide = u if direction == "out" else acr
                        path = write(os.path.join(out, "finger.xml"), finger_body(r_, pos, slide, acr))
                        rr = trial_finger(path, qt)
                        rr.pop("frames", None)
                        rr.update({"r": r_, "f": f, "thumb": th, "k": kk, "shift": s, "dir": direction,
                                   "pos": [round(float(x), 6) for x in pos]})
                        rowsB.append(rr)
p("PROGRESS B rows", len(rowsB), "elapsed_s", round(time.time() - T0, 1))
json.dump({"A": rowsA, "B": rowsB, "modes": MODES}, open(os.path.join(out, "results.json"), "w"))

# ---- tables ----
heldA = [r for r in rowsA if r["status"] == "held"]
NA = len(heldA)
st = {}
for r in rowsA:
    st[r["status"]] = st.get(r["status"], 0) + 1
p("A STATUS", st)
stB = {}
for r in rowsB:
    stB[r["status"]] = stB.get(r["status"], 0) + 1
p("B STATUS", stB)
trB = [r for r in rowsB if r["status"] == "trapped"]
med = lambda v: round(float(np.median(v)), 3) if v else None
frac = lambda k, n: k / n if n else float("nan")

p("TABLE | MODE | box dropped | finger escaped by 20 N out / along | median pull out / along (N)")
S = {}
for m in MODES:
    o = [r["modes"][m] for r in trB if r["dir"] == "out" and r["modes"][m]["finite"]]
    a = [r["modes"][m] for r in trB if r["dir"] == "along" and r["modes"][m]["finite"]]
    eo = [x["esc_pull"] for x in o if x["esc_pull"] is not None]
    ea = [x["esc_pull"] for x in a if x["esc_pull"] is not None]
    dA = sum(1 for r in heldA if r["dropped"][m])
    S[m] = {"dropA": dA, "NA": NA, "esc_o": len(eo), "No": len(o), "esc_a": len(ea), "Na": len(a),
            "pull_o": med(eo), "pull_a": med(ea)}
    p("ROW %-18s | %d/%d | %d/%d  %d/%d | %s  %s" % (m, dA, NA, len(eo), len(o), len(ea), len(a), med(eo), med(ea)))

if NA and trB:
    sm, sx = S["limp_model"], S["limp_measured"]
    p("P1", "HOLDS" if frac(sm["esc_o"], sm["No"]) >= 0.8 and frac(sm["dropA"], NA) >= 0.4 else "FAILS",
      "limp_model out freed", sm["esc_o"], "/", sm["No"], "drops", sm["dropA"], "/", NA)
    p("P2", "HOLDS" if frac(sx["esc_o"], sx["No"]) <= 0.5 and frac(sx["dropA"], NA) <= 0.25 else "FAILS",
      "limp_measured out freed", sx["esc_o"], "/", sx["No"], "drops", sx["dropA"], "/", NA)
    g_esc = abs(frac(sm["esc_o"], sm["No"]) - frac(sx["esc_o"], sx["No"]))
    g_drop = abs(frac(sm["dropA"], NA) - frac(sx["dropA"], NA))
    p("P3", "HOLDS" if max(g_esc, g_drop) >= 0.25 else ("KILLED" if max(g_esc, g_drop) < 0.10 else "FAILS (between)"),
      "gap out-escape %.3f drop %.3f" % (g_esc, g_drop))
    sd = S["limp_midas"]
    p("P4", "HOLDS" if frac(sd["esc_o"], sd["No"]) >= 0.8 and frac(sd["dropA"], NA) >= 0.4 else "FAILS",
      "limp_midas out freed", sd["esc_o"], "/", sd["No"], "drops", sd["dropA"], "/", NA)
    sh = S["hold_target"]
    p("P5", "HOLDS" if frac(sh["esc_o"], sh["No"]) <= 0.1 else "FAILS", "hold_target out freed", sh["esc_o"], "/", sh["No"])
    ok = []
    for m in MODES:
        s_ = S[m]
        e = min(frac(s_["esc_o"], s_["No"]), frac(s_["esc_a"], s_["Na"]))
        good = frac(s_["dropA"], NA) <= 0.15 and e >= 0.9 and (s_["pull_o"] or 99) <= 5 and (s_["pull_a"] or 99) <= 5
        p("P6 mode", m, "drop", round(frac(s_["dropA"], NA), 3), "escape_min", round(e, 3), "pulls", s_["pull_o"], s_["pull_a"], "MEETS" if good else "no")
        if good:
            ok.append(m)
    p("P6", "FAILS: " + str(ok) if ok else "HOLDS: no row does both jobs")
    # mined (reported only, small n): drops by gravity axis and by mass
    for m in ["limp_model", "limp_measured", "limp_midas"]:
        byg, bym = {}, {}
        for r in heldA:
            byg.setdefault(r["g"], [0, 0])
            byg[r["g"]][1] += 1
            byg[r["g"]][0] += int(r["dropped"][m])
            bym.setdefault(r["mass"], [0, 0])
            bym[r["mass"]][1] += 1
            bym[r["mass"]][0] += int(r["dropped"][m])
        p("MINE drops by gravity", m, byg, "by mass", bym)
    # ADDED AFTER THE FIRST LOCAL RUN (2026-11-25), so NOT blind.
    # LIGHT PULL: share of trapped fingers freed at <= 2 / 5 / 10 N (5 N = our engineering budget, not a standard).
    for m in MODES:
        for dd in ("out", "along"):
            v = [r["modes"][m]["esc_pull"] for r in trB if r["dir"] == dd and r["modes"][m]["finite"]]
            p("LIGHT", m, dd, "n", len(v), " ".join("<=%gN %d" % (t, sum(1 for x in v if x is not None and x <= t))
                                                    for t in (2, 5, 10)))
    pr = [(r["modes"]["limp_model"]["esc_pull"], r["modes"]["limp_measured"]["esc_pull"]) for r in trB if r["dir"] == "out"]
    p("PAIRED out: freed <= 5 N at model friction but not at measured:",
      sum(1 for a, b in pr if a is not None and a <= 5 and (b is None or b > 5)), "of", len(pr),
      "| reverse:", sum(1 for a, b in pr if b is not None and b <= 5 and (a is None or a > 5)))
    p("PAIRED drops: model only", sum(1 for r in heldA if r["dropped"]["limp_model"] and not r["dropped"]["limp_measured"]),
      "| measured only", sum(1 for r in heldA if r["dropped"]["limp_measured"] and not r["dropped"]["limp_model"]))
    LOC = {"hold_target": (15, 63, 72), "zero_cmd": (134, 153, 102), "limp_model": (77, 153, 102),
           "limp_measured": (58, 148, 102), "limp_measured_half": (60, 153, 102), "limp_midas": (113, 153, 102)}
    rep2 = all(abs(S[m]["dropA"] - v[0]) <= 1 and abs(S[m]["esc_o"] - v[1]) <= 1 and abs(S[m]["esc_a"] - v[2]) <= 1
               for m, v in LOC.items())
    p("R2 (sealed repeats the set-2 local rows to +-1: drops of 148, out of 153, along of 102)", "HOLDS" if rep2 else "FAILS",
      {m: (S[m]["dropA"], S[m]["esc_o"], S[m]["esc_a"]) for m in LOC})
json.dump({"all": S, "NA": NA, "NB_trapped": len(trB), "control_N": CTRL, "friction_model": FLM,
           "friction_measured": FLX}, open(os.path.join(out, "summary.json"), "w"), indent=1)

# ---- render material: one held box (gravity -z) and one trapped 'out' finger, recorded per mode ----
REC_MODES = ["hold_target", "zero_cmd", "limp_model", "limp_measured"]
try:
    pick = next((r for r in heldA if r["g"] == "-z" and r["dropped"]["limp_model"] != r["dropped"]["limp_measured"]),
                next((r for r in heldA if r["g"] == "-z"), None))
    if pick:
        path = write(os.path.join(out, "render_box.xml"), box_body(pick["h"], pick["mass"]), light=True)
        models = models_for(path)
        mb = models["base"]
        OBJ_G = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_GEOM, "obj_geom")
        OJ = mujoco.mj_name2id(mb, mujoco.mjtObj.mjOBJ_JOINT, "obj_free")
        qt, C, u, acr = GEO[(pick["f"], pick["thumb"])]
        rb = trial_box(models, "-z", qt, C + pick["k"] * pick["h"] * u, OBJ_G, mb.jnt_qposadr[OJ], mb.jnt_dofadr[OJ],
                       record=True, rec_modes=REC_MODES)
        for m in REC_MODES:
            np.save(os.path.join(out, "qpos_box_%s.npy" % m), np.array(rb["frames"][m]))
        p("RENDER box", {k: pick[k] for k in ("h", "mass", "f", "thumb", "k")}, "dropped", rb["dropped"], "nq", mb.nq)
    pf = next((r for r in trB if r["dir"] == "out" and r["modes"]["limp_model"]["esc_pull"] is not None
               and r["modes"]["limp_measured"]["esc_pull"] is None), next((r for r in trB if r["dir"] == "out"), None))
    if pf:
        qt, C, u, acr = GEO[(pf["f"], pf["thumb"])]
        path = write(os.path.join(out, "render_finger.xml"), finger_body(pf["r"], np.array(pf["pos"]), u, acr), light=True)
        rf = trial_finger(path, qt, record=True, rec_modes=REC_MODES)
        for m in REC_MODES:
            np.save(os.path.join(out, "qpos_finger_%s.npy" % m), np.array(rf["frames"][m]))
        p("RENDER finger", {k: pf[k] for k in ("r", "f", "thumb", "k", "shift")}, "esc", {m: rf["modes"][m]["esc_pull"] for m in REC_MODES})
except Exception as e:
    p("RENDER skipped", repr(e))
p("ELAPSED_TOTAL_S", round(time.time() - T0, 1))
