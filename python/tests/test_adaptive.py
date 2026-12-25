from camlib.postprocessor import GCodeDialect
from dataclasses import replace
from functools import lru_cache
import importlib.util
from pathlib import Path
import unittest
from camlib import Engine
from camlib.playback import Cursor, Player, RecordedRun
from camlib.simulation import OperationUpdate, Simulation, SimulationError


@lru_cache(None)
def example():
    path = Path(__file__).resolve().parents[2] / "python/tests/support/adaptive_pocket.py"
    spec = importlib.util.spec_from_file_location("adaptive_example", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@lru_cache(None)
def config():
    return example().adaptive_job()


class AdaptiveTest(unittest.TestCase):
    def test_actual_cad_corner_streams_material_and_complete_typed_program(self):
        c = config()
        shape = example().target().val()
        self.assertTrue(shape.isValid())
        self.assertAlmostEqual(shape.Volume(), 6248.0)
        events = []
        report = None
        levels = set()
        first = False
        with Simulation(**c) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    events.extend(update.events)
                    if update.stage == "end":
                        report = update.report
                else:
                    events.append(dict(kind="motion", motion=update.motion))
                    if update.motion["kind"] == "cut":
                        levels.add(update.motion["curve"]["start"][2])
                    if not first and sim.state.volume()["removed_lower_mm3"] > 0.001:
                        first = True
                        self.assertFalse(sim.state.finished)
                        self.assertIsNone(sim._process.poll())
            self.assertTrue(first and sim.state.finished)
            self.assertEqual(levels, {9.0, 8.0})
            self.assertEqual(report["completed_layers"], 2)
            for layer in report["layers"]:
                self.assertLessEqual(layer["clearing"]["proven_max_engagement_deg"], report["max_engagement_deg"])
            self.assertGreater(sim.state.volume()["removed_lower_mm3"], 400.0)
            self.assertLessEqual(sim.state.volume()["removed_lower_mm3"], 6760.0 - shape.Volume())
            count = sim.state.completed
        program = dict(
            version=1,
            id="adaptive-program",
            revision="1",
            units="mm",
            tolerance_mm=1e-5,
            frame=dict(origin_mm=(0, 0, 0), x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1)),
            initial_position_mm=(0, 0, 12),
            tools=[t.to_dict() for t in c["tools"]],
            events=events,
        )
        with Engine() as engine:
            result = engine._request("validate_program", program=program, capabilities=None)
            self.assertEqual(result["summary"]["motions"], count)

    def test_retained_partial_corner_cut_replay_and_invalid_before_motion(self):
        c = dict(config())
        op = c["operations"][0]
        c["operations"] = (
            replace(
                op,
                floor_z_mm=9,
            ),
        )
        with RecordedRun(**{'rapid_mm_min': 6000, **(c)}, checkpoint_every=32) as run:
            player = Player(run)
            player.pause()
            run.wait(timeout=60)
            count = run.status()["available"]
            self.assertGreater(count, 100)
            partial = None
            for i in range(min(count, 40)):
                player.seek(Cursor(i))
                before = player.state.heights.tobytes()
                player.seek(Cursor(i, 0.5))
                if player.motion["kind"] == "cut" and player.state.heights.tobytes() != before:
                    partial = Cursor(i, 0.5)
                    break
            self.assertIsNotNone(partial)
            saved = player.state.heights.tobytes()
            player.seek(Cursor(count))
            self.assertTrue(player.state.finished)
            self.assertGreater(player.state.volume()["removed_lower_mm3"], 180)
            player.seek(partial)
            self.assertEqual(player.state.heights.tobytes(), saved)
            self.assertLessEqual(run.status()["largest_frame_bytes"], 8 * 1024 * 1024)
        for bad in [
            replace(op, max_engagement_deg=0),
            replace(op, rest_tolerance_mm=0.01),
        ]:
            c["operations"] = (bad,)
            with Simulation(**c) as sim:
                with self.assertRaises(SimulationError):
                    list(sim.run_operations())
                self.assertEqual(sim.state.completed, 0)


class FrontStreamTest(unittest.TestCase):
    def test_connected_front_links_cache_checked_post_and_fractional_replay(self):
        import json
        import os
        from tempfile import TemporaryDirectory
        from camlib.jobs import Job, Setup, RegenerationCache
        from camlib.operations import AdaptivePocket
        from camlib.post import Machine, ToolSetting
        from camlib.simulation import StockSpec, SweepOptions
        from camlib.tools import ToolAssembly
        from camlib.verification import StreamChecks, StockContactOptions

        manifest = json.loads(
            (Path(__file__).resolve().parents[2] / "fixtures/operations/adaptive-connected.json").read_text()
        )
        tool = ToolAssembly.from_dict(manifest["tools"][0])
        definition = dict(manifest["operations"][0])
        definition.pop("kind")
        definition.update(tool=tool)
        operation = AdaptivePocket(
            **{
                'feed_mm_min': 600,
                'plunge_mm_min': 150,
                'spindle_rpm': 12000,
                'tool_number': 1,
                'length_register': 1,
                'coolant': "flood",
                **definition,
            }
        )
        stock = StockSpec(**{k: v for k, v in manifest["stock"].items() if k not in ("version", "units")})
        setup = Setup(
            "top",
            stock,
            (tool,),
            (operation,),
            tuple(manifest["initial_position_mm"]),
            sweep=SweepOptions(**manifest["sweep"]),
            verification=StreamChecks(stock_contact=StockContactOptions()),
        )
        job = Job("connected-front", "cold", (setup,))
        executable = os.environ.get("CAMLIB_TEST_ENGINE")
        with TemporaryDirectory() as directory:
            cache = RegenerationCache(directory)
            saved = None
            for revision in ("cold", "warm"):
                report = None
                with replace(job, revision=revision).regenerate(cache, executable=executable) as run:
                    for event in run:
                        update = event.update
                        if isinstance(update, OperationUpdate) and update.stage == "end":
                            report = update.report
                    self.assertTrue(run.finished)
                    state = run.states["top"]
                    self.assertEqual(report["completed_layers"], len(report["layers"]))
                    self.assertLess(state.completed, 3734)
                    self.assertEqual(report["regeneration"]["cache_hit"], revision == "warm")
                    if saved is None:
                        saved = state.heights.tobytes()
                    else:
                        self.assertEqual(state.heights.tobytes(), saved)
                        self.assertEqual(report["regeneration"]["planned_motions"], 0)
                        self.assertEqual(report["regeneration"]["computed_sweeps"], 0)
            machine = Machine(
                "Example mill",
                (ToolSetting.for_tool(tool, number=1, length_register=1, position_after_mm=setup.initial_position_mm),),
                dialect=GCodeDialect.linuxcnc(),
                output_units='mm',
                decimals=3,
                max_feed_mm_min=10000,
                max_spindle_rpm=30000,
                planes=('xy', 'xz', 'yz'),
                arcs=True,
                helices=True,
                max_sweep_rad=6.283185307179586,
                max_tool_number=99999,
                max_length_register=99999,
                tool_changes=True,
                flood=True,
                mist=True,
                tool_change_position_mode='table',
                rapid_mm_min=6000,
            )
            with job.post("top", machine=machine, cache=cache, executable=executable, checkpoint_every=32) as run:
                run.wait(timeout=300)
                self.assertTrue(run.posting_status()["finished"])
                player = Player(run)
                last = Cursor(run.status()["available"])
                player.seek(last)
                self.assertTrue(player.state.finished)
                self.assertEqual(player.verification["progress"]["violation"], 0)
                self.assertEqual(player.verification["progress"]["uncertain"], 0)
                for cursor in (Cursor(last.completed // 2, 0.5), Cursor(last.completed - 5, 0.25)):
                    player.seek(cursor)
                    partial = player.state.heights.tobytes()
                    player.seek(last)
                    player.seek(cursor)
                    self.assertEqual(player.state.heights.tobytes(), partial)
                self.assertTrue(run.posted_motion(last.completed - 1)["stock_committed"])

    def test_cached_larger_tool_preserves_efficient_rest_across_revisions(self):
        import json
        from tempfile import TemporaryDirectory
        from camlib.jobs import RegenerationCache

        path = Path(__file__).resolve().parents[2] / "python/tests/support/adaptive_rest.py"
        spec = importlib.util.spec_from_file_location("cached_adaptive_rest_example", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        cold = None
        with TemporaryDirectory() as directory:
            for index, revision in enumerate(("rest-cold", "rest-warm", "rest-feed")):
                c = module.rest_job()
                c.update(revision=revision, regeneration=RegenerationCache(directory).options({}))
                if index == 2:
                    c["operations"] = (c["operations"][0], replace(c["operations"][1], feed_mm_min=700))
                ends, volumes, counts = {}, {}, {}
                with Simulation(**c) as sim:
                    for update in sim.run_operations():
                        if isinstance(update, OperationUpdate) and update.stage == "end":
                            ends[update.operation] = update.report
                            volumes[update.operation] = sim.state.volume()["removed_lower_mm3"]
                        elif not isinstance(update, OperationUpdate):
                            name = update.motion["operation"]
                            counts[name] = counts.get(name, 0) + 1
                    self.assertTrue(sim.state.finished)
                    summary = {
                        name: dict(motions=counts[name], regeneration=report["regeneration"])
                        for name, report in ends.items()
                    }
                    print(json.dumps(dict(revision=revision, operations=summary)), flush=True)
                    self.assertEqual(set(ends), {"rough", "rest"})
                    self.assertEqual(ends["rest"]["completed_layers"], len(ends["rest"]["layers"]))
                    for layer in ends["rest"]["layers"]:
                        self.assertLessEqual(
                            layer["clearing"]["proven_max_engagement_deg"], ends["rest"]["max_engagement_deg"]
                        )
                    self.assertGreater(volumes["rest"], volumes["rough"] + 0.1)
                    if index == 1:
                        for name, report in ends.items():
                            self.assertTrue(report["regeneration"]["cache_hit"], name)
                            self.assertEqual(report["regeneration"]["planned_motions"], 0)
                            self.assertEqual(report["regeneration"]["computed_sweeps"], 0)
                            self.assertGreater(report["regeneration"]["validated_cached_columns"], 0)
                            self.assertEqual(report["regeneration"]["cached_reach_cell_visits"], 0)
                        self.assertEqual(sim.state.heights.tobytes(), cold)
                    elif index == 2:
                        self.assertTrue(ends["rough"]["regeneration"]["cache_hit"])
                        self.assertFalse(ends["rest"]["regeneration"]["cache_hit"])
                        self.assertGreater(ends["rest"]["regeneration"]["planned_motions"], 0)
                        self.assertEqual(sim.state.heights.tobytes(), cold)
                    else:
                        self.assertTrue(all(not r["regeneration"]["cache_hit"] for r in ends.values()))
                        cold = sim.state.heights.tobytes()
                    self.assertLess(ends["rest"]["motions"], 1000)

    def test_cad_larger_then_smaller_tool_reuses_native_columns_through_python_stream(self):
        path = Path(__file__).resolve().parents[2] / "python/tests/support/adaptive_rest.py"
        spec = importlib.util.spec_from_file_location("adaptive_rest_example", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        shape = module.target().val()
        self.assertTrue(shape.isValid())
        self.assertAlmostEqual(shape.Volume(), 6360.0)
        ends, volumes, tools = {}, {}, set()
        with Simulation(**module.rest_job()) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    if update.stage == "end":
                        ends[update.operation] = update.report
                        volumes[update.operation] = sim.state.volume()["removed_lower_mm3"]
                else:
                    tools.add(update.motion["tool"])
            self.assertTrue(sim.state.finished)
            self.assertEqual(set(ends), {"rough", "rest"})
            self.assertEqual(tools, {"rough8", "rest4"})
            self.assertEqual(ends["rest"]["completed_layers"], len(ends["rest"]["layers"]))
            for layer in ends["rest"]["layers"]:
                self.assertLessEqual(layer["clearing"]["proven_max_engagement_deg"], ends["rest"]["max_engagement_deg"])
            # The saved fresh D4 case needs2679moves. Bound this end-to-end
            # mostly-cleared case independently of exact trajectory ordering.
            self.assertLess(ends["rest"]["motions"], 1000)
            self.assertGreater(volumes["rest"], volumes["rough"] + 0.1)

    def test_python_selects_native_front_and_streams_committed_removal_before_cancel(self):
        from camlib.operations import HelicalEntry

        for entry, limit in [(None, 16), (HelicalEntry(angle_deg=3), 5)]:
            with self.subTest(entry=entry):
                c = dict(config())
                op = c["operations"][0]
                self.assertEqual(op.to_dict()["path_strategy"], "engagement_front")
                op = replace(op, floor_z_mm=9, entry=entry)
                c["operations"] = (op,)
                cuts, startup_removed, helix = 0, 0.0, False
                with Simulation(**c) as sim:
                    for update in sim.run_operations():
                        if isinstance(update, OperationUpdate):
                            self.assertEqual(update.stage, "begin")
                            continue
                        if update.motion["curve"]["kind"] == "helix":
                            helix = True
                        if update.motion["kind"] == "cut":
                            cuts += 1
                            if cuts == 1:
                                startup_removed = sim.state.volume()["removed_lower_mm3"]
                            if cuts >= limit:
                                self.assertGreater(sim.state.volume()["removed_lower_mm3"], startup_removed + 1)
                                self.assertFalse(sim.state.finished)
                                sim.cancel()
                                break
                    self.assertGreaterEqual(cuts, limit)
                    # With no entry the pocket enters by HelicalEntry's default helix too.
                    self.assertTrue(helix)
                    self.assertTrue(sim.cancelled)

    def test_complete_front_stream_cache_revision_and_retained_stock_playback(self):
        from tempfile import TemporaryDirectory
        from camlib.jobs import RegenerationCache
        from camlib.operations import HelicalEntry
        from camlib.simulation import StockState, ProtocolError

        c = dict(config())
        c["operations"] = (replace(c["operations"][0], floor_z_mm=9, entry=HelicalEntry(angle_deg=3)),)
        with TemporaryDirectory() as directory:
            c["regeneration"] = RegenerationCache(directory).options({})
            c["revision"] = "front-complete-a"
            with RecordedRun(**{'rapid_mm_min': 6000, **c}, checkpoint_every=32) as run:
                player = Player(run)
                run.wait_available(16, timeout=60)
                self.assertFalse(run.status()["finished"])
                player.pause()
                partial = None
                for i in range(16):
                    player.seek(Cursor(i))
                    before = player.state.heights.tobytes()
                    player.seek(Cursor(i, 0.5))
                    if player.state.heights.tobytes() != before:
                        partial = Cursor(i, 0.5)
                        break
                self.assertIsNotNone(partial)
                saved = player.state.heights.tobytes()
                self.assertGreater(player.state.volume()["removed_lower_mm3"], 0)
                run.wait(timeout=300)
                count = run.status()["available"]
                self.assertGreater(count, 100)
                self.assertLess(count, 10000)
                player.tick(100)
                self.assertEqual(player.cursor, partial)
                self.assertEqual(player.state.heights.tobytes(), saved)
                player.seek(Cursor(count))
                self.assertTrue(player.state.finished)
                self.assertGreater(player.state.volume()["removed_lower_mm3"], 180)
                complete = player.state.heights.tobytes()
                player.seek(partial)
                self.assertEqual(player.state.heights.tobytes(), saved)
                self.assertEqual(player.last_seek["replayed"], partial.completed)
                player.set_speed(2)
                player.play()
                seconds = player.seconds
                player.tick(0.01)
                self.assertAlmostEqual(player.seconds, seconds + 0.02)
                player.pause()
                self.assertLessEqual(run.status()["largest_frame_bytes"], 8 * 1024 * 1024)
                self.assertLess(run.status()["retained_bytes"], run.retained_bytes_limit)
                old_frame = run.read_chunk(0)
                c["revision"] = "front-complete-b"
                report, begun = None, False
                with Simulation(**c) as sim:
                    for update in sim.run_operations():
                        if isinstance(update, OperationUpdate):
                            self.assertTrue(update.report["regeneration"]["cache_hit"])
                            if update.stage == "begin":
                                begun = True
                            else:
                                report = update.report
                    self.assertTrue(begun and sim.state.finished)
                    self.assertEqual(sim.state.completed, count)
                    self.assertEqual(sim.state.heights.tobytes(), complete)
                    self.assertEqual(sim.state.manifest["run"]["revision"], c["revision"])
                    self.assertEqual(report["completed_layers"], 1)
                    self.assertEqual(report["regeneration"]["planned_motions"], 0)
                    self.assertEqual(report["regeneration"]["computed_sweeps"], 0)
                    fresh = StockState(sim.manifest_frame)
                    with self.assertRaises(ProtocolError):
                        fresh.accept(old_frame)
                    self.assertEqual(fresh.completed, 0)
            self.assertFalse(list(Path(directory).rglob("*.tmp")))

    def test_the_default_follows_the_stock_and_proves_its_engagement(self):
        """#190: AdaptivePocket plans from the stock (engagement_front): one helix per depth level, every cutting
        stroke proven within acos(1 - stepover / r)."""
        import math
        from camlib.simulation import OperationUpdate, Simulation

        def run(c):
            motions, report = 0, None
            with Simulation(**c) as sim:
                for update in sim.run_operations():
                    if isinstance(update, OperationUpdate):
                        if update.stage == "end":
                            report = update.report
                    else:
                        motions += 1
                self.assertTrue(sim.state.finished)
                return motions, report, sim.state.volume()["removed_lower_mm3"]

        default = example().adaptive_job()
        self.assertEqual(default["operations"][0].to_dict()["path_strategy"], "engagement_front")
        moves, report, removed = run(default)
        # The pocket's volume: 224 x 2 mm3 less what a 4 mm cutter leaves in the corners.
        self.assertGreater(removed, 0.93 * 448)
        self.assertEqual(
            (report["strategy"], report["clearing"], report["completed_layers"]),
            ("adaptive_pocket", "engagement_front", 2),
        )
        limit = math.degrees(math.acos(1 - 1.5 / 2))
        self.assertAlmostEqual(report["max_engagement_deg"], limit)
        for layer in report["layers"]:
            front = layer["clearing"]
            self.assertEqual(front["helical_entries"], 1)
            self.assertLessEqual(front["proven_max_engagement_deg"], limit)

    def test_link_and_entry_options_speed_up_links_that_are_clear_of_stock(self):
        """#211: AdaptivePocket takes the link and entry options of Roughing's adaptive clearing. A link at the
        link feed changes no stock cell and has no stock under the cutter (the stream's own heights and its
        stock-contact check, not the planner's report); the path is unchanged; the options are absent from the
        job unless set. (Chip thinning on the pocket: tests/adaptive.rs.)"""
        import math
        from dataclasses import replace

        from support.paths import path_distance
        from camlib.simulation import Simulation, Update, VerificationUpdate, curve_length
        from camlib.verification import StockContactOptions, StreamChecks

        base = example().adaptive_job()
        op = base["operations"][0]
        radius, cutting = 2.0, op.feed_mm_min
        for key in (
            "link_feed_mm_min",
            "link_chip_thinning",
            "rapid_descent_clearance_mm",
            "ramp_clearance_mm",
            "region_first",
        ):
            self.assertNotIn(key, op.to_dict())
        full = replace(op, link_feed_mm_min=3000, link_chip_thinning=True, rapid_descent_clearance_mm=0.25)
        self.assertEqual(
            {k: full.to_dict()[k] for k in ("link_feed_mm_min", "link_chip_thinning", "rapid_descent_clearance_mm")},
            dict(link_feed_mm_min=3000, link_chip_thinning=True, rapid_descent_clearance_mm=0.25),
        )

        def run(**options):
            config = dict(base, operations=(replace(op, **options),))
            moves, findings, checked, under = [], [], [], 0
            with Simulation(**config, verification=StreamChecks(stock_contact=StockContactOptions())) as sim:
                state = sim.state
                for u in sim.run_operations():
                    if isinstance(u, VerificationUpdate) and u.status not in (None, "clear"):
                        findings.append((u.completed, u.status))
                    if not isinstance(u, Update):
                        continue
                    m = u.motion
                    moves.append(m)
                    if m["kind"] != "link" or m["feed_mm_min"] != options.get("link_feed_mm_min"):
                        continue
                    # A link at the link feed: no stock cell changed, and every cell wholly under the cutter
                    # (its centre more than the cell's half diagonal inside the rim) is already down at the
                    # link's depth.
                    self.assertEqual(u.changed_count, 0, m)
                    # (A line or an arc, #26: its box holds the whole circle.)
                    (x0, y0, z), (x1, y1, _) = m["curve"]["start"], m["curve"]["end"]
                    xs, ys = (x0, x1), (y0, y1)
                    if m["curve"]["kind"] == "arc":
                        cx, cy = m["curve"]["center"][:2]
                        bow = math.hypot(x0 - cx, y0 - cy)
                        xs, ys = (*xs, cx - bow, cx + bow), (*ys, cy - bow, cy + bow)
                    heights, inside = state.heights, radius - math.hypot(state.dx, state.dy) / 2
                    columns = range(
                        max(0, int((min(xs) - radius - state.min_mm[0]) / state.dx)),
                        min(state.nx, int((max(xs) + radius - state.min_mm[0]) / state.dx) + 1),
                    )
                    rows = range(
                        max(0, int((min(ys) - radius - state.min_mm[1]) / state.dy)),
                        min(state.ny, int((max(ys) + radius - state.min_mm[1]) / state.dy) + 1),
                    )
                    for iy in rows:
                        cy = state.min_mm[1] + (iy + 0.5) * state.dy
                        for ix in columns:
                            cx = state.min_mm[0] + (ix + 0.5) * state.dx
                            if path_distance(m["curve"], (cx, cy)) <= inside:
                                self.assertLessEqual(heights[2 * (iy * state.nx + ix) + 1], z + 1e-3, m)
                                under += 1
                    checked.append(m["id"])
                self.assertTrue(sim.state.finished)
                removed = sim.state.volume()["removed_lower_mm3"]
            self.assertEqual(findings, [])
            seconds = sum(curve_length(m["curve"]) / m["feed_mm_min"] * 60 for m in moves if m["feed_mm_min"])
            self.assertTrue(under > 100 or not checked)
            return moves, seconds, removed, len(checked)

        def joined(moves):
            """The path with a link's collinear stretches, and those on one circle, as one move (a link is emitted
            one stretch per feed)."""
            out = []
            for m in moves:
                c = m["curve"]
                if out and m["kind"] == "link" and out[-1][0] == "link" and out[-1][1]["end"] == c["start"]:
                    last = out[-1][1]
                    if last["kind"] != c["kind"]:
                        out.append((m["kind"], c))
                        continue
                    if c["kind"] == "arc":
                        # (The two sweeps add up to the whole one's but for the last digits.)
                        if math.dist(last["center"], c["center"]) < 1e-9 and last["sweep_rad"] * c["sweep_rad"] > 0:
                            whole = last["sweep_rad"] + c["sweep_rad"]
                            out[-1] = ("link", dict(last, end=c["end"], sweep_rad=whole))
                        else:
                            out.append((m["kind"], c))
                        continue
                    a, b, e = last["start"], c["start"], c["end"]
                    cross = (b[0] - a[0]) * (e[1] - a[1]) - (b[1] - a[1]) * (e[0] - a[0])
                    if abs(cross) < 1e-9 and (b[0] - a[0]) * (e[0] - b[0]) + (b[1] - a[1]) * (e[1] - b[1]) > 0:
                        out[-1] = ("link", dict(out[-1][1], end=e))
                        continue
                out.append((m["kind"], c))
            return out

        plain, plain_seconds, plain_removed, _ = run()
        fast, fast_seconds, fast_removed, checked = run(link_feed_mm_min=3000)
        self.assertGreater(checked, 5)
        link_feeds = {m["feed_mm_min"] for m in fast if m["kind"] == "link"}
        # Links not proven clear keep the cutting feed; nothing else takes the link feed.
        self.assertEqual(link_feeds, {cutting, 3000})
        self.assertTrue(all(m["feed_mm_min"] != 3000 for m in fast if m["kind"] != "link"))
        self.assertTrue(all(m["feed_mm_min"] != 3000 for m in plain))
        sweeps = lambda path: [c.get("sweep_rad", 0) for _, c in path]  # noqa: E731
        rest = lambda path: [(k, {n: v for n, v in c.items() if n != "sweep_rad"}) for k, c in path]  # noqa: E731
        self.assertEqual(rest(joined(plain)), rest(joined(fast)))
        for whole, parts in zip(sweeps(joined(plain)), sweeps(joined(fast)), strict=True):
            self.assertAlmostEqual(whole, parts, delta=1e-11)
        self.assertEqual(plain_removed, fast_removed)
        self.assertLess(fast_seconds, plain_seconds - 1)
        # Rapid descent: the second level is entered by a rapid into the first (the stock-contact check above
        # passed on every rapid). The cutting passes are the same; an entry whose descent is moved back from the
        # material adds a short link at depth.
        quick, _, quick_removed, _ = run(rapid_descent_clearance_mm=0.25, ramp_clearance_mm=0.5)
        lowest = lambda moves: min(m["curve"]["end"][2] for m in moves if m["kind"] == "rapid")  # noqa: E731
        # Unset, a rapid comes as near to a floor as the feed height (Z12) is to the stock's top (Z10): over the
        # first level's floor, Z9, to Z11 (#26). 0: none goes below the feed height.
        self.assertTrue(9.98 <= lowest(plain) <= 11.02, lowest(plain))
        fed, _, fed_removed, _ = run(rapid_descent_clearance_mm=0)
        self.assertEqual(lowest(fed), 12)
        self.assertEqual(fed_removed, plain_removed)
        # Level 2 completes from its single helical entry (no mid-level retracts), so the lowest
        # rapid stops at floor Z9 + ramp_clearance_mm (0.5) + skin = 9.50001.
        self.assertLess(lowest(quick), 9.6)
        tighter, _, _, _ = run(rapid_descent_clearance_mm=0.25, ramp_clearance_mm=0.2)
        self.assertLess(lowest(tighter), 9.5)
        curves = lambda moves, kind: [m["curve"] for m in moves if m["kind"] == kind]  # noqa: E731
        self.assertEqual(curves(quick, "cut"), curves(plain, "cut"))
        added = [c for c in curves(quick, "link") if c not in curves(plain, "link")]
        self.assertTrue(all(c in curves(quick, "link") for c in curves(plain, "link")))
        self.assertTrue(all(math.dist(c["start"], c["end"]) <= radius for c in added), added)
        plunged = lambda moves: sum(c["start"][2] - c["end"][2] for c in curves(moves, "plunge"))  # noqa: E731
        self.assertLess(plunged(quick), plunged(fed) / 2)
        self.assertLess(plunged(plain), plunged(fed))
        self.assertEqual(quick_removed, plain_removed)
        # Validation and refusals.
        with self.assertRaisesRegex(Exception, "link_chip_thinning needs link_feed_mm_min"):
            run(link_chip_thinning=True)
        with self.assertRaisesRegex(Exception, "link_feed_mm_min 0 must be positive"):
            run(link_feed_mm_min=0)

    def test_links_are_smooth_and_turns_stay_within_a_path_acceleration(self):
        """#26, from the emitted moves: every way at depth between two passes is tangent all along, or counted as
        sharp; and with the machine's acceleration given, no arc asks for more than it (v^2 / r), for the length the
        report states."""
        import math
        from dataclasses import replace

        from support.paths import corner_deg
        from camlib.simulation import OperationUpdate, Simulation, Update, curve_length

        base = example().adaptive_job()
        op = replace(base["operations"][0], feed_mm_min=3000)
        self.assertNotIn("path_acceleration_mm_s2", op.to_dict())

        def run(**options):
            moves, report = [], None
            with Simulation(**dict(base, operations=(replace(op, **options),))) as sim:
                for u in sim.run_operations():
                    if isinstance(u, Update):
                        moves.append(u.motion)
                    elif isinstance(u, OperationUpdate) and u.stage == "end":
                        report = u.report
                self.assertTrue(sim.state.finished)
            return moves, [layer["clearing"] for layer in report["layers"]]

        def sideways(m):
            c = m["curve"]
            if c["kind"] == "line":
                return 0.0
            return (m["feed_mm_min"] / 60) ** 2 / math.dist(c["start"][:2], c["center"][:2])

        moves, levels = run()
        self.assertGreater(max(sideways(m) for m in moves), 500)
        smooth = sharp = 0
        i = 0
        while i < len(moves):
            if moves[i]["kind"] != "link":
                i += 1
                continue
            first = i
            while moves[i]["kind"] == "link":
                i += 1
            before = moves[first - 1]
            level = before["curve"]["start"][2] == before["curve"]["end"][2]
            way = moves[first - (level and before["kind"] in ("cut", "lead")) : i + 1]
            corners = [corner_deg(a["curve"], b["curve"]) for a, b in zip(way, way[1:], strict=False)]
            smooth, sharp = (smooth + 1, sharp) if max(corners) <= 1 else (smooth, sharp + 1)
        self.assertEqual(sum(c["smooth_links"] for c in levels), smooth)
        self.assertEqual(sum(c["sharp_links"] for c in levels), sharp)
        self.assertGreater(smooth, 0)

        moves, levels = run(path_acceleration_mm_s2=500)
        self.assertLessEqual(max(sideways(m) for m in moves), 500 * (1 + 1e-6))
        slow = [m for m in moves if m["kind"] in ("cut", "link") and m["feed_mm_min"] != 3000]
        reported = sum(c.get("turn_limited_mm", 0) for c in levels)
        self.assertGreater(reported, 0)
        self.assertAlmostEqual(sum(curve_length(m["curve"]) for m in slow), reported, places=6)

        for bad in (0, -1):
            with self.assertRaisesRegex(Exception, "path_acceleration_mm_s2 .* must be positive"):
                run(path_acceleration_mm_s2=bad)

    def test_a_path_acceleration_is_refused_where_nothing_reads_it(self):
        """It bounds adaptive clearing's own paths: raster and offset clearing refuse it by name."""
        from camlib.operations import AdaptiveClearing, RasterClearing, Roughing
        from camlib.simulation import Simulation, StockSpec
        from camlib.surface import SurfaceMesh
        from test_engagement_front_rapid_descent import CUT, TOOL, box

        def job(clearing):
            rough = Roughing(
                "rough",
                TOOL,
                SurfaceMesh(box(12, 28, 12, 28, 0, 9), 0.0),
                top_z_mm=10,
                floor_z_mm=6,
                stepdown_mm=4,
                clearance_z_mm=20,
                clearing=clearing,
                radial_allowance_mm=0.2,
                bottom_allowance_mm=0.2,
                path_acceleration_mm_s2=500,
                **CUT,
            )
            self.assertEqual(rough.to_dict()["path_acceleration_mm_s2"], 500)
            return Simulation(
                stock=StockSpec((0, 0, 0), (40, 40, 10), 0.5),
                tools=(TOOL,),
                operations=(rough,),
                revision="1",
                initial_position_mm=(0, 0, 20),
            )

        with job(AdaptiveClearing(1.0)) as sim:
            list(sim.run_operations())
            self.assertTrue(sim.state.finished)
        with self.assertRaisesRegex(Exception, "path_acceleration_mm_s2 applies to engagement_front clearing only"):
            with job(RasterClearing(1.0)) as sim:
                list(sim.run_operations())

    def test_roughing_exposes_same_strategy_and_unknown_strategy_is_rejected(self):
        from camlib.operations import AdaptiveClearing

        self.assertEqual(AdaptiveClearing(0.25).to_dict()["path_strategy"], "engagement_front")
        self.assertEqual(
            AdaptiveClearing(0.25, cutting_sense="conventional").to_dict()["cutting_sense"], "conventional"
        )
        # The orbit planners were removed (#190): their names are refused like any unknown one.
        for strategy in ("not-a-strategy", "disk_front", "stock_front"):
            c = dict(config())
            c["operations"] = (replace(c["operations"][0], path_strategy=strategy),)
            with self.assertRaisesRegex(SimulationError, "unknown variant"):
                with Simulation(**c) as sim:
                    list(sim.run_operations())

    def test_front_sweep_failure_is_not_cached_as_a_complete_operation(self):
        from tempfile import TemporaryDirectory
        from camlib.jobs import RegenerationCache
        from camlib.operations import HelicalEntry
        from camlib.simulation import SweepOptions

        c = dict(config())
        c["operations"] = (replace(c["operations"][0], floor_z_mm=9, entry=HelicalEntry(angle_deg=3)),)
        # Deliberately exhaust native sweep work: a real producer error must
        # propagate and drop its cache writer even though this path can finish
        # when given its normal resource budget.
        c["sweep"] = SweepOptions(max_cell_visits=1)
        prefixes = []
        with TemporaryDirectory() as directory:
            c["regeneration"] = RegenerationCache(directory).options({})
            for revision in ("front-incomplete-a", "front-incomplete-b"):
                c["revision"] = revision
                begun = False
                with Simulation(**c) as sim:
                    with self.assertRaisesRegex(SimulationError, "cell-visit budget exceeded"):
                        for update in sim.run_operations():
                            if isinstance(update, OperationUpdate):
                                self.assertEqual(update.stage, "begin")
                                self.assertFalse(update.report["regeneration"]["cache_hit"])
                                begun = True
                    self.assertTrue(begun)
                    self.assertFalse(sim.state.finished)
                    self.assertGreater(sim.state.completed, 0)
                    self.assertEqual(sim.state.manifest["run"]["revision"], revision)
                    prefixes.append(sim.state.heights.tobytes())
            self.assertEqual(prefixes[0], prefixes[1])
            self.assertFalse(list(Path(directory).rglob("*.tmp")))

    def test_multi_layer_adaptive_after_partial_pre_cut_never_plunges_into_stock(self):
        """A preliminary op clearing to Z9 before a 2-layer adaptive pocket to Z6.5 must never
        plunge straight into uncut stock on the second layer."""
        c = dict(example().adaptive_job())
        op = c["operations"][0]
        c["operations"] = (
            replace(op, id="pre", floor_z_mm=9),
            replace(op, floor_z_mm=6.5, stepdown_mm=2),
        )
        second_op_line_plunges = []
        with Simulation(**c) as sim:
            prev_vol = sim.state.volume()
            for update in sim.run_operations():
                if not hasattr(update, "motion"):
                    continue
                cur_vol = sim.state.volume()
                motion = update.motion
                if motion["kind"] == "plunge" and motion["curve"]["kind"] == "line":
                    removed_lower = cur_vol["removed_lower_mm3"] - prev_vol["removed_lower_mm3"]
                    self.assertEqual(
                        removed_lower,
                        0.0,
                        f"straight plunge removed definite stock ({removed_lower} mm3): {motion}",
                    )
                    if motion["operation"] == op.id:
                        second_op_line_plunges.append((motion["curve"]["end"][2], update.changed_count))
                        self.assertEqual(
                            update.changed_count,
                            0,
                            f"second-op straight plunge touched stock: {motion}",
                        )
                prev_vol = cur_vol
            self.assertTrue(sim.state.finished)
        # First layer of second op clears 9->8 (plunge stops above Z9), second layer clears 8->6.5
        # (plunge stops above Z8, never plunging down to Z7.25).
        self.assertGreaterEqual(len(second_op_line_plunges), 2)
        self.assertGreaterEqual(second_op_line_plunges[0][0], 9.0)
        self.assertGreaterEqual(second_op_line_plunges[1][0], 8.0)
