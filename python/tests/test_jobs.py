from camlib.postprocessor import GCodeDialect
from dataclasses import replace
from functools import lru_cache
import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from camlib.jobs import OperationNode, RegenerationCache
from camlib.simulation import OperationUpdate, VerificationUpdate, StockState, ProtocolError
from camlib.playback import Player, Cursor
from camlib.verification import StreamChecks, Scene, MachineLimits
from camlib.verification import MaterialCheck
from camlib.material import Target
from camlib.post import Machine, ToolSetting


@lru_cache(None)
def example():
    path = Path(__file__).resolve().parents[2] / "python/tests/support/incremental_job.py"
    spec = importlib.util.spec_from_file_location("incremental_example", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def collect(job, cache):
    ends = {}
    frames = {}
    manifests = {}
    checks = []
    streamed = False
    with job.regenerate(cache) as run:
        for event in run:
            update = event.update
            sim = run._simulation
            manifests.setdefault(event.setup, sim.manifest_frame)
            if isinstance(update, OperationUpdate):
                if update.stage == 'end':
                    ends[(event.setup, update.operation)] = update.report
            elif isinstance(update, VerificationUpdate):
                checks.append(update.check)
            else:
                frames.setdefault(event.setup, update.frame)
                if sim.state.volume()['removed_lower_mm3'] > 0.001:
                    streamed = True
                    # A fast worker may have exited while its bounded pipe still
                    # contains frames. Material must reach the consumer before
                    # the job reports completion; worker liveness is unrelated.
                    assert not run.finished
        assert run.finished
        return dict(
            states=run.states,
            statistics=run.statistics,
            ends=ends,
            frames=frames,
            manifests=manifests,
            checks=checks,
            streamed=streamed,
        )


class JobTest(unittest.TestCase):
    def test_material_mesh_revision_depends_on_geometry_and_premises(self):
        import cadquery as cq
        from camlib.cadquery import export_surface_mesh
        from camlib.material import SurfaceTarget

        job = example().build_job()
        shape = cq.Workplane("XY").box(4, 4, 2)

        def checked(mesh, **values):
            target = SurfaceTarget("plate", "1", mesh, 0, **values)
            setup = replace(job.setups[0], verification=StreamChecks(material=(MaterialCheck(target),)))
            return replace(job, setups=(setup,)).compile()

        first = export_surface_mesh(shape)
        second = export_surface_mesh(shape)
        # Control the two reported times even on a low-resolution clock.
        first = replace(first, source={**first.source, "extraction_ms": 1.0})
        second = replace(second, source={**second.source, "extraction_ms": 10.0})
        revision = checked(first).revision
        repeat = checked(second)
        self.assertEqual(revision, repeat.revision)
        self.assertEqual(
            repeat.setups[0].config["verification"]["material"][0]["target"]["surface"]["source"]["extraction_ms"], 10.0
        )
        self.assertNotEqual(revision, checked(export_surface_mesh(cq.Workplane("XY").box(5, 4, 2))).revision)
        self.assertNotEqual(revision, checked(replace(first, surface_error_mm=0.01)).revision)
        self.assertNotEqual(revision, checked(first, source_enclosure="inscribed").revision)
        updated_source = replace(first, source={**first.source, "revision": "revised"})
        self.assertNotEqual(revision, checked(updated_source).revision)

    def test_real_cadquery_revision_cad_change_independence_and_fresh_stock_identity(self):
        with TemporaryDirectory() as directory:
            cache = RegenerationCache(directory)
            base = example().build_job()
            cold = collect(base, cache)
            self.assertTrue(cold['streamed'])
            self.assertTrue(all(not s['cache_hit'] for s in cold['statistics'].values()))
            new = example().build_job(document_revision=2)
            warm = collect(new, cache)
            self.assertTrue(
                all(
                    s['cache_hit'] and s['computed_sweeps'] == s['planned_motions'] == 0
                    for s in warm['statistics'].values()
                )
            )
            for id in cold['states']:
                self.assertEqual(cold['states'][id].heights.tobytes(), warm['states'][id].heights.tobytes())
            fresh = StockState(warm['manifests']['main'])
            with self.assertRaises(ProtocolError):
                fresh.accept(cold['frames']['main'])
            self.assertEqual(fresh.completed, 0)
            residual = warm['ends'][('main', 'finish')]['geometric_residual']
            self.assertEqual(residual['source']['job_sources']['main-part']['revision'], '2')
            changed = example().build_job(12, document_revision=3)
            result = collect(changed, cache)
            self.assertTrue(result['statistics'][('main', 'face')]['cache_hit'])
            self.assertTrue(result['statistics'][('secondary', 'face')]['cache_hit'])
            self.assertFalse(result['statistics'][('main', 'rough')]['cache_hit'])
            self.assertFalse(result['statistics'][('main', 'finish')]['cache_hit'])
            reference = collect(changed, None)
            for id in reference['states']:
                self.assertEqual(reference['states'][id].heights.tobytes(), result['states'][id].heights.tobytes())
            compiled = base.compile()
            view = compiled.setups[0].config
            view['operations'][0]['feed_mm_min'] = 12
            self.assertEqual(compiled.setups[0].config['operations'][0]['feed_mm_min'], 600)
            header = compiled.setups[0].program_header()
            self.assertEqual(header.to_dict()['tools'][0]['id'], 't1')

    def test_feed_tool_upstream_stock_and_explicit_dependency_invalidation(self):
        with TemporaryDirectory() as directory:
            cache = RegenerationCache(directory)
            base = example().build_job()
            collect(base, cache)
            feed = collect(example().build_job(document_revision=2, feed=700), cache)['statistics']
            self.assertTrue(feed[('main', 'face')]['cache_hit'])
            self.assertFalse(feed[('main', 'rough')]['cache_hit'])
            self.assertTrue(feed[('main', 'finish')]['cache_hit'])
            self.assertTrue(feed[('secondary', 'face')]['cache_hit'])
            tool = collect(example().build_job(document_revision=3, diameter=5), cache)['statistics']
            self.assertTrue(all(not tool[('main', op)]['cache_hit'] for op in ['face', 'rough', 'finish']))
            self.assertTrue(tool[('secondary', 'face')]['cache_hit'])
            upstream = example().build_job(document_revision=4, rough_floor=4.5)
            result = collect(upstream, cache)
            self.assertFalse(result['statistics'][('main', 'rough')]['cache_hit'])
            self.assertFalse(result['statistics'][('main', 'finish')]['cache_hit'])
            ref = collect(upstream, None)
            self.assertEqual(result['states']['main'].heights.tobytes(), ref['states']['main'].heights.tobytes())

            def explicit(job):
                setup = job.setups[0]
                nodes = (*setup.operations[:2], OperationNode(setup.operations[2], depends_on=('rough',)))
                return replace(job, setups=(replace(setup, operations=nodes), *job.setups[1:]))

            collect(explicit(base), cache)
            dependent = collect(explicit(example().build_job(document_revision=5, feed=750)), cache)
            self.assertFalse(dependent['statistics'][('main', 'finish')]['cache_hit'])
            setup = base.setups[0]
            bad = replace(
                setup,
                operations=(
                    OperationNode(setup.operations[0].operation, depends_on=('finish',)),
                    *setup.operations[1:],
                ),
            )
            with self.assertRaisesRegex(ValueError, 'preceding'):
                replace(base, setups=(bad,)).compile()

    def test_fresh_verification_and_retained_partial_seek_on_warm_run(self):
        with TemporaryDirectory() as directory:
            cache = RegenerationCache(directory)
            base = example().build_job()

            def checked(job, revision, feed):
                region = job.setups[0].operations[1].region
                checks = StreamChecks(
                    Scene('machine-limits', revision, machine=MachineLimits((-100, -100, -100), (100, 100, 100), feed)),
                    material=(MaterialCheck(Target('pocket', revision, region, 3)),),
                )
                return replace(job, setups=(replace(job.setups[0], verification=checks),))

            collect(checked(base, '1', 1000), cache)  # cold run fills the cache
            new = checked(example().build_job(document_revision=2), '2', 100)
            warm = collect(new, cache)
            self.assertTrue(all(s['cache_hit'] for s in warm['statistics'].values()))
            statuses = [r['report']['status'] for r in warm['checks'] if r['kind'] == 'motion']
            self.assertIn('violation', statuses)
            self.assertEqual(warm['states']['main'].manifest['verification']['scene']['scene']['revision'], '2')
            material = [r['report'] for r in warm['checks'] if r['kind'] == 'material']
            self.assertEqual(len(material), 1)
            self.assertEqual(material[0]['context']['run']['run']['revision'], new.compile().revision)
            self.assertEqual(material[0]['context']['generation'], warm['states']['main'].completed)
            with new.record('main', cache, checkpoint_every=8, rapid_mm_min=6000) as run:
                run.wait(timeout=60)
                player = Player(run)
                partial = None
                for i in range(run.status()['available']):
                    player.seek(Cursor(i))
                    before = player.state.heights.tobytes()
                    player.seek(Cursor(i, 0.5))
                    if player.state.heights.tobytes() != before:
                        partial = Cursor(i, 0.5)
                        break
                self.assertIsNotNone(partial)
                saved = player.state.heights.tobytes()
                player.seek(Cursor(run.status()['available']))
                self.assertTrue(player.state.finished)
                player.seek(Cursor())
                player.seek(partial)
                self.assertEqual(player.state.heights.tobytes(), saved)
                self.assertEqual(player.state.manifest['run']['revision'], new.compile().revision)

    def test_normal_python_machine_posts_regenerated_operations_and_checks_actual_stock(self):
        with TemporaryDirectory() as directory:
            cache = RegenerationCache(directory)
            base = example().build_job()
            collect(base, cache)
            job = example().build_job(document_revision=2)
            setup = job.compile().setup('main')
            header = setup.program_header()
            machine = Machine(
                'Job test mill',
                (
                    ToolSetting.for_tool(
                        header.tools[0], number=1, length_register=1, position_after_mm=header.initial_position_mm
                    ),
                ),
                frame=header.frame,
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
            with job.post('main', machine=machine, cache=cache, checkpoint_every=8) as run:
                run.wait(timeout=60)
                self.assertTrue(run.posting_status()['finished'])
                self.assertGreater(run.status()['available'], 0)
                self.assertEqual(run.posting_manifest()['identity']['revision'], header.revision)
                lines = run.nc_lines(1, limit=256)
                self.assertTrue(any('G1' in row['text'] for row in lines))
                self.assertEqual(sum(row['text'] == 'M6' for row in lines), 1)
                record = run.posted_motion(0)
                self.assertTrue(record['stock_committed'])
                self.assertIsNotNone(record['mapping']['source_motion_id'])
                player = Player(run)
                player.seek(Cursor(run.status()['available']))
                self.assertGreater(player.state.volume()['removed_lower_mm3'], 0)

    def test_planning_verification_drops_material_and_keeps_required_checks(self):
        from camlib.jobs import _planning_verification

        full = {
            'verification': {
                'material': [{'target': {'id': 'part'}}],
                'scene': {'scene': {'revision': '1'}},
                'stock_contact': {'enabled': True},
                'machine_limits': {'max_feed_mm_min': 1000},
            },
            'operations': [{'kind': 'pocket'}],
        }
        self.assertIsNone(_planning_verification(full))
        r_plane = {**full, 'operations': [{'kind': 'drilling', 'r_plane_travel': True}]}
        self.assertEqual(set(_planning_verification(r_plane)), {'scene', 'stock_contact'})
        supplied = {**full, 'operations': [{'kind': 'supplied_toolpath'}]}
        self.assertEqual(set(_planning_verification(supplied)), {'stock_contact'})

    def test_post_preserves_part_within_stock_refusal(self):
        from camlib.jobs import Job, Setup
        from camlib.material import SurfaceTarget
        from camlib.simulation import SimulationError, StockMesh, StockSpec
        from camlib.surface import SurfaceMesh
        from test_mesh_stock import box_triangles, rest_pocket, stepped_blank, tool

        t = tool()
        machine = Machine(
            'Refusal mill',
            (ToolSetting.for_tool(t, number=1, length_register=1, position_after_mm=(0, 0, 8)),),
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
        part = SurfaceTarget('part', '1', SurfaceMesh(box_triangles((0, 2, 0), (24, 18, 2))), 0)
        setup = Setup(
            's',
            StockSpec.from_mesh(StockMesh.from_triangles(stepped_blank()), 0.5),
            (t,),
            (rest_pocket(t),),
            (0, 0, 8),
            verification=StreamChecks(material=(MaterialCheck(part),)),
        )
        with self.assertRaisesRegex(SimulationError, "part 'part' does not lie within the stock"):
            Job('j', '1', (setup,)).post('s', machine=machine)

    def test_post_refuses_malformed_initial_stock_with_simulation_error(self):
        from camlib.material import SurfaceTarget
        from camlib.motion import WorkFrame
        from camlib.simulation import InitialStock, Simulation, SimulationError
        from camlib.surface import SurfaceMesh
        from test_mesh_stock import box_triangles
        from test_planning import candidate

        base = candidate()
        setup = base.job.setups[0]
        part = SurfaceTarget('part', '1', SurfaceMesh(box_triangles((0.5, 0.5, 0), (1.5, 1.5, 0.5))), 0)
        for bad_bounds in (((0.8, 0.8),), ((11.0, 10.0),) * 256):
            with self.subTest(bounds_len=len(bad_bounds)):
                bad_initial = InitialStock('blank', '1', 'a' * 64, bad_bounds, WorkFrame(), 0)
                bad_setup = replace(
                    setup,
                    initial_stock=bad_initial,
                    verification=StreamChecks(material=(MaterialCheck(part),)),
                )
                compiled = replace(base.job, setups=(bad_setup,)).compile().setup('top')
                with self.assertRaises(SimulationError) as sim_err:
                    Simulation(**compiled.simulation_options())
                with self.assertRaises(SimulationError) as post_err:
                    compiled.post(machine=base.machine)
                self.assertEqual(str(post_err.exception), str(sim_err.exception))

    def refused_before_planning(self, message, *, checks, stock=None):
        """A setup with these checks: ``compiled.post`` refuses it as an ordinary ``Simulation`` does, and plans
        nothing."""
        from camlib.simulation import Simulation, SimulationError
        from test_planning import candidate

        base = candidate()
        setup = base.job.setups[0]
        setup = replace(setup, verification=checks, stock=stock or setup.stock)
        compiled = replace(base.job, setups=(setup,)).compile().setup('top')
        with self.assertRaisesRegex(SimulationError, message) as ordinary:
            Simulation(**compiled.simulation_options())
        with patch('camlib.jobs.Simulation', side_effect=AssertionError('planning started')):
            with self.assertRaises(SimulationError) as posted:
                compiled.post(machine=base.machine)
        self.assertIs(type(posted.exception), type(ordinary.exception))
        self.assertEqual(str(posted.exception), str(ordinary.exception))

    def test_post_refuses_a_scene_that_cannot_be_prepared(self):
        scene = Scene('bad id!', '1', machine=MachineLimits((-100, -100, -100), (100, 100, 100), 10000))
        self.refused_before_planning('verification scene needs version 1/mm', checks=StreamChecks(scene))

    def test_post_refuses_a_surface_target_that_cannot_be_prepared(self):
        from camlib.material import SurfaceTarget
        from camlib.surface import SurfaceMesh
        from test_mesh_stock import box_triangles

        # Its base plane is above the mesh's lowest facets.
        part = SurfaceTarget('part', '1', SurfaceMesh(box_triangles((0, 0, 0), (8, 8, 0.5))), 0.1)
        self.refused_before_planning('above the base plane', checks=StreamChecks(material=(MaterialCheck(part),)))

    def test_post_refuses_a_prismatic_target_that_cannot_be_prepared(self):
        from test_planning import candidate

        good = candidate().job.setups[0].verification.material[0]
        bad = replace(good, target=replace(good.target, id='bad id!'))
        self.refused_before_planning('material target needs version 1/mm', checks=StreamChecks(material=(bad,)))

    def test_post_refuses_a_target_whose_sweep_proof_cannot_be_prepared(self):
        from camlib.material import SurfaceTarget
        from camlib.surface import SurfaceMesh
        from test_mesh_stock import box_triangles

        part = SurfaceTarget('part', '1', SurfaceMesh(box_triangles((0, 0, 0), (2e6, 8, 0.5))), 0)
        self.refused_before_planning(
            'surface vertices must be finite and bounded', checks=StreamChecks(material=(MaterialCheck(part),))
        )

    def test_post_refuses_a_finished_part_whose_surface_cannot_be_prepared(self):
        from camlib.simulation import DexelStockSpec
        from camlib.surface import SurfaceMesh
        from camlib.verification import SolidCheck
        from test_mesh_stock import box_triangles

        surface = dict(SurfaceMesh(box_triangles((0, 0, 0), (8, 8, 0.5))).to_dict(), version=2)
        self.refused_before_planning(
            'surface mesh version 2 is unsupported',
            checks=StreamChecks(solid=SolidCheck('part', '1', surface, tolerance_mm=0.1)),
            stock=DexelStockSpec((0, 0, 0), (8, 8, 1), 0.5),
        )

    def test_cancelling_a_post_stops_the_checks_before_planning(self):
        from camlib.post import Cancellation
        from test_planning import candidate

        base = candidate()
        token = Cancellation()
        token.cancel()
        with patch('camlib.jobs.Simulation', side_effect=AssertionError('planning started')):
            with self.assertRaisesRegex(ValueError, 'post cancelled; nothing was planned'):
                base.job.compile().setup('top').post(machine=base.machine, cancel=token)

    def test_post_verification_findings_match_full_planning_verification(self):
        from camlib.export import ExportRefused
        from camlib.posted import OperationEvents, PostedRun
        from camlib.simulation import Simulation
        from camlib.verification import StockContactOptions

        base = example().build_job()
        region = base.setups[0].operations[1].region
        for max_feed in (10000, 100):
            with self.subTest(max_feed=max_feed), TemporaryDirectory() as directory:
                checks = StreamChecks(
                    Scene('machine-limits', '1', machine=MachineLimits((-100, -100, -100), (100, 100, 100), max_feed)),
                    stock_contact=StockContactOptions(),
                    material=(MaterialCheck(Target('pocket', '1', region, 3)),),
                )
                job = replace(base, setups=(replace(base.setups[0], verification=checks),))
                compiled = job.compile().setup('main')
                header = compiled.program_header()
                machine = Machine(
                    'Parity mill',
                    (
                        ToolSetting.for_tool(
                            header.tools[0],
                            number=1,
                            length_register=1,
                            position_after_mm=header.initial_position_mm,
                        ),
                    ),
                    frame=header.frame,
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

                def run_outcome(run, out_path):
                    run.wait(timeout=60)
                    verif = run.verification_status(sample_limit=8)
                    try:
                        exported = run.export(out_path, accept={'unchecked_machine'}, timeout=60)
                        return True, exported['findings'], exported['unchecked'], verif
                    except ExportRefused as refused:
                        return False, list(refused.findings), list(refused.statuses), verif

                with job.post('main', machine=machine, run_id='parity-test') as fast_run:
                    fast = run_outcome(fast_run, Path(directory) / 'fast.nc')

                # Control: run planning Simulation with the full unstripped verification config.
                full_config = compiled.simulation_options()
                sim = Simulation(**full_config)
                source = OperationEvents(sim, reuse_active_tool=True)
                with PostedRun(
                    header,
                    source,
                    machine=machine,
                    stock=full_config['stock'],
                    verification=full_config['verification'],
                    sweep=full_config['sweep'],
                    run_id='parity-test',
                ) as full_run:
                    full = run_outcome(full_run, Path(directory) / 'full.nc')

                self.assertEqual(fast[0], full[0])
                self.assertEqual(fast[1], full[1])
                self.assertEqual(fast[2], full[2])
                self.assertEqual(fast[3]['progress'], full[3]['progress'])
                self.assertEqual(fast[3]['material'], full[3]['material'])
                self.assertEqual(fast[3]['samples'], full[3]['samples'])
