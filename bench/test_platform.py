"""Platform regression tests: python -m unittest discover -s bench -p test_*.py."""

import contextlib
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import report
import run


class PlatformTest(unittest.TestCase):
    def test_windows_measurement_reports_missing_rss(self):
        output = io.StringIO()
        with (
            patch.object(run.sys, 'platform', 'win32'),
            patch.object(run, 'measure', return_value={'engine': {}}),
            contextlib.redirect_stdout(output),
        ):
            run._child('synthetic', 1)
        self.assertEqual(json.loads(output.getvalue())['engine']['peak_rss_kib'], {'python': None, 'native': None})

    def test_report_accepts_windows_measurements(self):
        data = json.loads((Path(__file__).parent / 'fixtures' / 'report-sample.json').read_text(encoding='utf-8'))
        for workload in data['workloads']:
            workload['engine']['peak_rss_kib'] = {'python': None, 'native': None}
        self.assertIn('unavailable', report.render(data))

    def test_lathe_rub_check_times_are_reported_and_compared(self):
        import compare

        data = json.loads((Path(__file__).parent / 'fixtures' / 'report-sample.json').read_text(encoding='utf-8'))
        self.assertNotIn('Lathe rub checks', report.render(data))
        name = data['workloads'][0]['name']
        # The median of three plans of a run, each (planning, rub checks) in seconds.
        plans = [(0.02, 0.004), (0.04, 0.009), (0.03, 0.006)]
        measured = run._rub_check(b'manifest', 3, lambda manifest: plans.pop(0))
        self.assertEqual(plans, [])
        self.assertEqual(measured, dict(planning_seconds=0.03, rub_check_seconds=0.006, rub_check_share=0.2))
        data['workloads'][0]['engine'].update(measured)
        self.assertIn(f'| `{name}` | 30.00 | 6.00 | 20.0% |', report.render(data))
        # Compared only with a result that has them too.
        slower = json.loads(json.dumps(data))
        slower['workloads'][0]['engine']['rub_check_seconds'] = 0.012
        self.assertIn((name, '(rub checks)', 0.006, 0.012), compare.engine_ratios(data, slower))
        del data['workloads'][0]['engine']['rub_check_seconds']
        self.assertNotIn('(rub checks)', [row[1] for row in compare.engine_ratios(data, slower)])

    def test_report_retains_additional_baseline_provenance(self):
        data = json.loads((Path(__file__).parent / 'fixtures' / 'report-sample.json').read_text(encoding='utf-8'))
        data['baseline_notes'] = ['New workload measured on a separate declared host.']
        self.assertIn('New workload measured on a separate declared host.', report.render(data))
