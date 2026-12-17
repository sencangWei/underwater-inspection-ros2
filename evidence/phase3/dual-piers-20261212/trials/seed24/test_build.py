import json
import unittest

from build_seed import patch, sha, SOURCE, HEADER, HERE
from pair_seed import callsite


class SeedProbeTest(unittest.TestCase):
    def test_scope(self):
        before = (SOURCE / HEADER).read_text()
        after = patch(before)
        self.assertEqual(after.replace(', algorithm != algorithm_t::GP3P',''), before)
        self.assertEqual(after.count('algorithm != algorithm_t::GP3P'), 1)
        for bad in (before+before,after,''):
            with self.assertRaises(ValueError):
                patch(bad)

    def test_control_and_candidate(self):
        from pathlib import Path
        pairs = [json.loads((HERE / name).read_text()) for name in ('control.json','fixed.json')]
        for i, proof in enumerate(pairs):
            binary = Path(proof['candidate'])
            self.assertEqual(sha(binary),proof['candidate_sha256'])
            self.assertEqual(callsite(binary,bool(i)), proof['callsite'])
            self.assertEqual(proof['fixed_seed'], (None,12345)[i])
        for key in ('trial17_sha256','qr_object_sha256','qr_archive_sha256','environment'):
            self.assertEqual(pairs[0][key],pairs[1][key])
        self.assertNotEqual(pairs[0]['candidate_sha256'],pairs[1]['candidate_sha256'])
        self.assertEqual(sha(Path(pairs[1]['candidate']).parent/'baseline_relink'),pairs[0]['candidate_sha256'])


if __name__ == '__main__':
    unittest.main()
