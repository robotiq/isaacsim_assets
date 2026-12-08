#!/usr/bin/env python3
"""Open the PhysX teleop scene at Isaac startup, select the gripper variant, play.

Run by run_demo.sh through Kit's --exec, i.e. INSIDE Isaac.

There is no post-play runtime step on the PhysX path: the Action Graph is baked into the scene and the physx
gripper variant needs no tuning after Stop -> Play. Open, select, play, done.

The variants ARE set explicitly rather than trusted to their defaults. The scene
carries two variant sets on /World -- `Gripper` (2F85 | 2F140) and `Physics`
(Physx_compliant | Physx_parallel_grip | Newton_compliant | Newton_parallel_grip)
-- and the selections are saved IN the file, so whoever last switched them and
saved decides what you get. Selecting them here costs nothing and makes the run
reproducible. Set TELEOP_GRIPPER / TELEOP_PHYSICS to choose (a Newton_* physics
also needs the Newton experience).

As in autostart.py, the work happens on Kit's update tick and never calls
omni.kit.app.update(): pumping frames from inside a callback re-enters Kit's
main loop and corrupts its asyncio state.
"""
import os
import sys
import time

SCENE = "ur5robot_with_2F-85.usda"
GRIPPER = os.environ.get("TELEOP_GRIPPER", "2F85")
PHYSICS = os.environ.get("TELEOP_PHYSICS") or {
    # Deprecated single-variant names (both were the 2F-85).
    "physx": "Physx_compliant", "newton": "Newton_compliant",
}.get(os.environ.get("TELEOP_GRIPPER_VARIANT", ""), "Physx_compliant")
VARIANTS = {"Physics": PHYSICS, "Gripper": GRIPPER}

# The TSF-85 tactile sensor of the 2F grippers (TELEOP_SENSORSIM alone implies the gripper's TSF fingertip):
#   TELEOP_FINGERTIP  a Fingertip variant of the mounted 2F85 / 2F140, e.g. Tactile_TSF85 (2F85) | Tactile_TSF140 (2F140)
#                     (applied on those two grippers only)
#   TELEOP_SENSORSIM  None | Raycast | EffectiveResponse   (2F85 and 2F140; Raycast needs a PhysX step of at
#                     least 240 Hz and gets it unless TELEOP_PHYSX_HZ says otherwise; EffectiveResponse is
#                     the recommended one)
# With a sensor selected the live heatmap (mcp_bridge/make_tactile_sensor_plot.py) comes up
# on its own with the contact-force plot.
#   TELEOP_TACTILE_PLOT=1  open that heatmap from here, inside Isaac, once the teleop runs: no MCP extension
#                     needed (run_demo.bat sets it; run_demo.sh injects it through the extension instead)
TACTILE_PLOT = os.environ.get("TELEOP_TACTILE_PLOT", "0") == "1"
TACTILE_GRIPPERS = {"2F85": ("Robotiq_2F_85", "Tactile_TSF85"), "2F140": ("Robotiq_2F_140", "Tactile_TSF140")}
# The Hand-E's stroke (TELEOP_GRIPPER=HandE): 50 (default) or 100 mm total opening, the asset's Stroke variant.
# Chosen before play, with the other variants: switching it in the viewport on a live session can crash Isaac.
STROKE = {"50": "Stroke50", "100": "Stroke100", "Stroke50": "Stroke50", "Stroke100": "Stroke100"}.get(
    os.environ.get("TELEOP_STROKE", ""), "")
SENSORSIM = os.environ.get("TELEOP_SENSORSIM", "")
FINGERTIP = os.environ.get("TELEOP_FINGERTIP") or (
    TACTILE_GRIPPERS[GRIPPER][1] if SENSORSIM and GRIPPER in TACTILE_GRIPPERS else "")

# Benchmark knobs, applied BEFORE play so no stop -> play cycle is needed --
# the PhysX substep rate is only picked up when the scene starts playing, and
# stop -> play cycles measurably degrade a session's frame-time tail.
#   TELEOP_TCPS      stage timeCodesPerSecond; sim seconds per frame = 1/this
#   TELEOP_PHYSX_HZ  physxScene:timeStepsPerSecond, the PhysX substep rate
# Unset means "leave the scene's own values alone".
TCPS = os.environ.get("TELEOP_TCPS")
PHYSX_HZ = os.environ.get("TELEOP_PHYSX_HZ")

# Start the in-Isaac tick-paced teleop once physics is stepping. Set
# TELEOP_TICK=0 to leave it out (e.g. to drive the arm from your own code).
TICK_TELEOP = os.environ.get("TELEOP_TICK", "1") != "0"

# Renderer. The scene opens in MinimalRendering, which does simplified lighting
# and shadows -- soft shadows and dome fill authored in the scene barely reach
# it, so tuning the lights looked like it did nothing.
#
# Measured on this machine, same scene, 10 s samples:
#     MinimalRendering      59.6 FPS, GPU 13%
#     RealTimePathTracing   58.6 FPS, GPU 85%
#
# One frame. The work moves onto a GPU that was sitting idle while the CPU was
# the bottleneck, so the better lighting is very nearly free here. Set
# TELEOP_RENDER to another mode, or to "keep", to leave the scene's own.
RENDER_MODE = os.environ.get("TELEOP_RENDER", "RealTimePathTracing")
TICK_FILE = "physx_tick_teleop.py"

# Default view: above the work area, looking DOWN at it. The pose saved in the
# scene sits at z = 0.097 m -- table height -- tilted about 4 degrees below
# horizontal, so zooming out along the camera-to-tool line walks the camera into
# the table and then under it. From up here, backing off just gets you further
# above the bench. TELEOP_KEEP_VIEW=1 leaves whatever the scene saved.
# Close enough to see the fingers. physx_tick_teleop.py re-frames on the actual
# fingertip bodies once physics is stepping, which it can do precisely; this is
# what you get in the moment before that, and with TELEOP_TICK=0.
VIEW_EYE = (0.42, -0.62, 0.52)
VIEW_TARGET = (0.0, -0.12, 0.22)
_SETTLE_FRAMES = 30

_WARMUP_FRAMES = 5
_TIMEOUT_S = 180.0


def _teleop_dir():
    for cand in (os.environ.get("TELEOP_DIR"),
                 os.path.dirname(os.path.abspath(__file__))
                 if "__file__" in globals() else None):
        if cand and os.path.isfile(os.path.join(cand, SCENE)):
            return cand
    raise RuntimeError(
        "cannot locate teleop/ -- set TELEOP_DIR to the directory holding "
        + SCENE)


# The Newton/MJWarp solver pre-allocates a fixed contact buffer, 200 per
# world by default. add_props.py puts a tube, four cubes and three cylinders
# on the bench, and that took the peak to 203 -- so every contact past the cap
# was dropped, with 2394 warnings in a single session and correspondingly
# degraded grasp fidelity on Newton.
#
# Newton takes max(user, its own geometry estimate), so raising this can only
# ever help. njmax goes up alongside it: MuJoCo constraints scale with contact
# count, so leaving it at its 1200 default would just move the ceiling instead
# of removing it.
NEWTON_NCONMAX = int(os.environ.get("TELEOP_NEWTON_NCONMAX", "512"))
NEWTON_NJMAX = int(os.environ.get("TELEOP_NEWTON_NJMAX", "2400"))


def _raise_newton_contact_limit():
    """Give the MJWarp solver room for the props, before its buffers are sized.

    Gated on being able to acquire a Newton stage rather than on PHYSICS: the
    gripper variant and the physics engine are chosen separately -- the engine
    comes from the experience (isaac-sim.newton.sh) -- so asking Newton itself
    is the only honest test. On PhysX the extension is not loaded and this is
    a no-op.

    Ordering matters. It has to run after the engine is on Newton, because
    switching resets the stage and discards earlier edits, and before play,
    because that is when the buffers are allocated.
    """
    try:
        import isaacsim.physics.newton as newton_ext
    except Exception:
        return "not a Newton run; contact limit untouched"
    try:
        ns = newton_ext.acquire_stage()
        if ns is None:
            return "Newton stage not acquired; contact limit left at default"
        cfg = ns.cfg.solver_cfg
        if not hasattr(cfg, "nconmax"):
            # Isaac Sim 6.2: before the first init the config is still the
            # solver-agnostic base class. Newton keeps a config that already
            # is the scene's solver type, so install the MuJoCo one ourselves
            # or the raised limits are lost when it swaps it in.
            from isaacsim.physics.newton import MuJoCoSolverConfig
            cfg = ns.cfg.solver_cfg = MuJoCoSolverConfig()
        was_n, was_j = cfg.nconmax, cfg.njmax
        cfg.nconmax = max(was_n or 0, NEWTON_NCONMAX)
        cfg.njmax = max(was_j or 0, NEWTON_NJMAX)
        return ("Newton contact limits: nconmax %s -> %s, njmax %s -> %s"
                % (was_n, cfg.nconmax, was_j, cfg.njmax))
    except Exception:
        import traceback
        return ("could not raise the Newton contact limit:\n"
                + traceback.format_exc())


def _select_variant(stage):
    """Returns a human-readable note about what it did."""
    prim = stage.GetPrimAtPath("/World")
    if not prim or not prim.IsValid():
        return "no /World prim; variants NOT selected"
    notes = []
    for name, want in VARIANTS.items():
        vset = prim.GetVariantSets().GetVariantSet(name)
        if not vset or not vset.GetVariantNames():
            notes.append("no %s variant set; nothing to select" % name)
            continue
        names = list(vset.GetVariantNames())
        if want not in names:
            notes.append("%s %r not in %s; left at %r"
                         % (name, want, names, vset.GetVariantSelection()))
            continue
        was = vset.GetVariantSelection()
        if was == want:
            notes.append("%s variant already %r" % (name, want))
        else:
            vset.SetVariantSelection(want)
            notes.append("%s variant %r -> %r" % (name, was, want))
    return "; ".join(notes)


def _select_stroke(stage):
    """Select the Hand-E's Stroke variant on the mounted Hand-E. Returns a note."""
    raw = os.environ.get("TELEOP_STROKE", "")
    if raw and not STROKE:
        return "TELEOP_STROKE=%r not recognised (50 | 100); stroke left at the asset default" % raw
    if not STROKE:
        return "no Hand-E stroke requested (TELEOP_STROKE)"
    edit = next((p for p in stage.Traverse() if p.GetName() == "Robotiq_Hand_E_edit"), None)
    if edit is None:
        return "no Robotiq_Hand_E_edit prim (TELEOP_STROKE is Hand-E only); stroke NOT selected"
    vset = edit.GetVariantSets().GetVariantSet("Stroke")
    if not vset or STROKE not in vset.GetVariantNames():
        return "Stroke %r not available (%s); left alone" % (STROKE, list(vset.GetVariantNames()) if vset else None)
    vset.SetVariantSelection(STROKE)
    return "Stroke -> %r" % STROKE


def _select_sensor(stage):
    """Select Fingertip / SensorSim on the mounted 2F gripper. EffectiveResponse also gets the pads' contact
    reports now, before play, so it needs no Stop -> Play. Returns a note."""
    if not FINGERTIP and not SENSORSIM:
        return "no tactile sensor requested (TELEOP_SENSORSIM / TELEOP_FINGERTIP)"
    if GRIPPER not in TACTILE_GRIPPERS:
        return "the tactile sensor is supported on 2F85 / 2F140 only (TELEOP_GRIPPER=%s); tactile sensor NOT selected" % GRIPPER
    asset = TACTILE_GRIPPERS[GRIPPER][0]
    edit = next((p for p in stage.Traverse() if p.GetName() == asset + "_edit"), None)
    if edit is None:
        return "no %s_edit prim; tactile sensor NOT selected" % asset
    notes = []
    for name, want in (("Fingertip", FINGERTIP), ("SensorSim", SENSORSIM)):  # SensorSim is nested in Fingertip
        if not want:
            continue
        vset = edit.GetVariantSets().GetVariantSet(name)
        if not vset or want not in vset.GetVariantNames():
            notes.append("%s %r not available (%s); left alone" % (name, want, list(vset.GetVariantNames()) if vset else None))
            continue
        vset.SetVariantSelection(want)
        notes.append("%s -> %r" % (name, want))
    if SENSORSIM == "EffectiveResponse":
        try:
            from pxr import Usd

            sys.path.insert(0, os.path.join(_teleop_dir(), "..", ".."))
            from tactile.contact_points import ContactPointReader

            with Usd.EditContext(stage, stage.GetSessionLayer()):  # keep the scene file clean
                ContactPointReader(asset, str(edit.GetPath()) + "/" + asset, "physx").prepare(stage)
            notes.append("pad contact reports enabled")
        except Exception:
            import traceback

            traceback.print_exc()
            notes.append("COULD NOT enable the pad contact reports (traceback above): the heatmap reads zero until a Stop -> Play")
    return "; ".join(notes)


def _show_tactile_plot(stage):
    """The live 7x4 heatmap of the TSF sensor, as mcp_bridge/make_tactile_sensor_plot.py shows it, opened
    in-process. Called once physics steps, so a Newton model is built by then. Returns a note."""
    if not (TACTILE_PLOT and SENSORSIM):
        return None
    marks = [p for p in stage.Traverse() if p.GetName() == "tactile_zone_visuals"]
    if not marks:
        return "no tactile_zone_visuals in the stage (sensor not selected?); no heatmap"
    import carb
    from pxr import Usd

    sys.path.insert(0, os.path.join(_teleop_dir(), "..", ".."))
    from tactile import TactilePlot, make_tactile_sensor

    # .../<gripper>/<side>_inner_finger/tactile_zone_visuals -> .../<gripper>
    root = str(marks[0].GetPath().GetParentPath().GetParentPath())
    engine = "physx"
    try:
        import isaacsim.physics.newton as ipn

        if ipn.acquire_stage().model is not None:
            engine = "newton"
    except Exception:
        pass
    with Usd.EditContext(stage, stage.GetSessionLayer()):  # the contact-report schemas must not dirty the scene
        sensor = make_tactile_sensor(stage, root, engine)
    old = getattr(carb, "_tactile_sensor_plot", None)
    if old:  # the same slot as make_tactile_sensor_plot.py, so its --off removes this one too
        try:
            old._sub = None
            old.window.destroy()
        except Exception:
            pass
    plot = TactilePlot()
    plot.show(sensor)
    carb._tactile_sensor_plot = plot
    return "tactile heatmap up: %s, %s" % (type(sensor).__name__, engine)


def _set_render_mode():
    """Returns a note about what it did."""
    if RENDER_MODE.lower() == "keep":
        return "renderer left as the scene opened it"
    try:
        import carb.settings

        s = carb.settings.get_settings()
        was = s.get("/rtx/rendermode")
        s.set("/rtx/rendermode", RENDER_MODE)
        return "renderer %s -> %s" % (was, s.get("/rtx/rendermode"))
    except Exception as exc:                      # noqa: BLE001
        return "renderer unchanged (%s)" % exc


def _look_at(stage, eye, target):
    """Point the perspective camera at target from eye.

    Writes translate + rotateXYZ rather than a transform matrix, because that
    is the op set Kit's own camera manipulator uses on /OmniverseKit_Persp --
    swapping it for a matrix works until someone drags in the viewport.

    USD cameras look down their own -Z with +Y up, and xformOp:rotateXYZ
    composes as Rz*Ry*Rx, which is what the extraction below assumes.
    """
    import math

    cam = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if not cam or not cam.IsValid():
        return "no /OmniverseKit_Persp; view left as saved"

    ex, ey, ez = eye
    tx, ty, tz = target
    fx, fy, fz = tx - ex, ty - ey, tz - ez
    n = math.sqrt(fx * fx + fy * fy + fz * fz)
    if n < 1e-9:
        return "degenerate view; left as saved"
    fx, fy, fz = fx / n, fy / n, fz / n
    zx, zy, zz = -fx, -fy, -fz                    # camera +Z is backwards
    # right = up_world x z, renormalised; guards the straight-down case
    rx, ry, rz = -zy, zx, 0.0
    rn = math.sqrt(rx * rx + ry * ry + rz * rz)
    if rn < 1e-6:
        rx, ry, rz, rn = 1.0, 0.0, 0.0, 1.0
    rx, ry, rz = rx / rn, ry / rn, rz / rn
    ux, uy, uz = zy * rz - zz * ry, zz * rx - zx * rz, zx * ry - zy * rx

    b = math.asin(max(-1.0, min(1.0, -rz)))
    a = math.atan2(uz, zz)
    c = math.atan2(ry, rx)

    from pxr import Gf, UsdGeom

    xf = UsdGeom.Xformable(cam)
    ops = {o.GetOpName(): o for o in xf.GetOrderedXformOps()}
    t = ops.get("xformOp:translate")
    r = ops.get("xformOp:rotateXYZ")
    if t is None or r is None:
        return "camera uses an unexpected op set; view left as saved"
    t.Set(Gf.Vec3d(float(ex), float(ey), float(ez)))
    r.Set(Gf.Vec3f(math.degrees(a), math.degrees(b), math.degrees(c)))
    drop = math.degrees(math.asin(max(-1.0, min(1.0, -fz))))
    return "view set: eye %s looking %.0f deg down" % (str(eye), drop)


def _apply_timing(stage):
    """Apply the benchmark overrides. Returns notes to print."""
    notes = []
    if TCPS:
        import omni.timeline

        stage.SetTimeCodesPerSecond(float(TCPS))
        omni.timeline.get_timeline_interface().set_time_codes_per_second(
            float(TCPS))
        notes.append("timeCodesPerSecond -> %s (sim %.2f ms/frame)"
                     % (TCPS, 1000.0 / float(TCPS)))
    hz = PHYSX_HZ or ("240" if SENSORSIM == "Raycast" else "")  # the raycast depth is not resolved at 60 / 120 Hz
    if hz:
        # Found by traversal, not a hardcoded path: it is /PhysicsScene here,
        # NOT /World/PhysicsScene, and guessing wrong fails silently enough to
        # cost an afternoon.
        scenes = [p for p in stage.Traverse()
                  if p.GetTypeName() == "PhysicsScene"]
        if not scenes:
            notes.append("WARNING: no PhysicsScene prim; substep rate NOT set")
        for prim in scenes:
            attr = prim.GetAttribute("physxScene:timeStepsPerSecond")
            if attr:
                attr.Set(int(hz))
                notes.append("%s substep -> %s Hz" % (prim.GetPath(), hz))
    return notes


def _start_tick_teleop(d):
    """exec the teleop module, the way the Script Editor would.

    Not `import`: the module self-starts at import and stops any previous
    instance first, so a cached import would silently do nothing the second
    time. It traps its own exceptions and only prints ERR, so success is read
    back from carb rather than inferred from the absence of a raise.
    """
    import carb

    path = os.path.join(d, TICK_FILE)
    g = {"__name__": "physx_tick_teleop", "__file__": path}
    with open(path) as fh:
        exec(compile(fh.read(), path, "exec"), g)   # noqa: S102
    return bool(getattr(carb, "_physx_tick_teleop", None))


def install():
    import omni.kit.app

    d = _teleop_dir()
    state = {"phase": "warmup", "frames": 0, "started": time.monotonic()}
    sub = {"handle": None}

    def _done(msg, ok=True):
        print("[physx-autostart] " + msg)
        if ok:
            print("[physx-autostart] ready.")
        sub["handle"] = None

    def _on_update(_e):
        state["frames"] += 1
        if time.monotonic() - state["started"] > _TIMEOUT_S:
            _done("TIMED OUT in phase '%s'" % state["phase"], ok=False)
            return
        try:
            if state["phase"] == "warmup":
                if state["frames"] >= _WARMUP_FRAMES:
                    state["phase"] = "open"
                return

            if state["phase"] == "open":
                import omni.timeline
                import omni.usd

                path = os.path.join(d, SCENE)
                ctx = omni.usd.get_context()
                current = (ctx.get_stage_url() or "").replace("file://", "")
                if os.path.normpath(current) != os.path.normpath(path):
                    # Synchronous, returns a bare bool -- the (ok, err) tuple
                    # belongs to open_stage_async().
                    if not ctx.open_stage(path):
                        raise RuntimeError("could not open " + path)
                    print("[physx-autostart] opened", path)
                else:
                    print("[physx-autostart] scene already open")

                print("[physx-autostart] " + _select_variant(ctx.get_stage()))
                print("[physx-autostart] " + _select_stroke(ctx.get_stage()))
                print("[physx-autostart] " + _select_sensor(ctx.get_stage()))
                for note in _apply_timing(ctx.get_stage()):
                    print("[physx-autostart] " + note)
                print("[physx-autostart] " + _set_render_mode())
                if os.environ.get("TELEOP_KEEP_VIEW", "0") == "0":
                    print("[physx-autostart] "
                          + _look_at(ctx.get_stage(), VIEW_EYE, VIEW_TARGET))

                print("[physx-autostart] " + _raise_newton_contact_limit())

                tl = omni.timeline.get_timeline_interface()
                if not tl.is_playing():
                    tl.play()
                print("[physx-autostart] timeline playing")
                if not TICK_TELEOP:
                    _done("teleop skipped (TELEOP_TICK=0)")
                    return
                # The articulation cannot be initialised until physics has
                # actually stepped, so give it a few frames before starting.
                state["phase"] = "teleop"
                state["frames"] = 0
                return

            if state["phase"] == "teleop":
                if state["frames"] < _SETTLE_FRAMES:
                    return
                if _start_tick_teleop(d):
                    try:
                        import omni.usd

                        note = _show_tactile_plot(omni.usd.get_context().get_stage())
                        if note:
                            print("[physx-autostart] " + note)
                    except Exception:                 # noqa: BLE001 -- the teleop runs without it
                        import traceback

                        traceback.print_exc()
                        print("[physx-autostart] tactile heatmap NOT shown (traceback above)")
                    _done("teleop running (tick-paced)")
                else:
                    _done("teleop did NOT start -- see the ERR traceback above",
                          ok=False)
        except Exception as exc:                      # noqa: BLE001
            import traceback
            traceback.print_exc()
            _done("FAILED: %s" % exc, ok=False)

    sub["handle"] = (omni.kit.app.get_app()
                     .get_update_event_stream()
                     .create_subscription_to_pop(_on_update,
                                                 name="physx_teleop_autostart"))
    print("[physx-autostart] scheduled -- %s (variants %r)" % (d, VARIANTS))
    return sub


_SUB = install()
