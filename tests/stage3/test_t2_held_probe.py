from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from run_t2_held_probe import SOURCE, held_source
from run_t2_lateral_capture import parse_cpus


def test_held_runner_only_patches_the_output_and_actual_pin_boundary():
    src = SOURCE.read_text()
    changed = held_source(src)
    compile(changed, str(SOURCE), 'exec')
    assert 'out=STAGE3_OUTPUT' in changed and 'strictly_before_held_end' in changed
    assert 'strictly_before_release' in src and 'strictly_before_release' not in changed
    assert changed.count('launch(\'pilot\'') == src.count('launch(\'pilot\'')


@pytest.mark.parametrize('raw', ['5-2', '-2', '0,', 'cpu7'])
def test_probe_cpu_list_rejects_invalid_range(raw):
    with pytest.raises(ValueError):
        parse_cpus(raw)


def test_probe_cpu_list_supports_normal_taskset_ranges():
    assert parse_cpus('0-11,15') == (set(range(12)) | {15})
