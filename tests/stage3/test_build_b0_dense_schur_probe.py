from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from build_b0_dense_schur_probe import FULL_QR_ARCHIVE_SHA, patch_source, qr_archive_path


BASE = '''
  mapPtr_->options.linear_solver_type = ::ceres::SPARSE_SCHUR;
              << " residuals=" << summary.num_residuals_reduced << " message=" << summary.message;
  mapPtr_->solve();
'''


def test_patch_keeps_sparse_default_and_reports_actual_solver():
    result = patch_source(BASE)
    assert "return value && value[0] == '1' && value[1] == '\\0';" in result
    assert '? ::ceres::DENSE_SCHUR : ::ceres::SPARSE_SCHUR' in result
    assert 'summary.linear_solver_type_used' in result
    assert 'summary.linear_solver_time_in_seconds' in result
    assert 'summary.total_time_in_seconds' in result
    assert result.count('mapPtr_->solve();') == 1


@pytest.mark.parametrize('wrong',('', BASE+BASE, BASE.replace('residuals=', 'factors=')))
def test_patch_rejects_missing_or_ambiguous_native_source(wrong):
    with pytest.raises(ValueError):
        patch_source(wrong)


def test_qr_archive_is_identified_from_pins_not_parent_directory(tmp_path):
    original = tmp_path/'pinned'/ 'libokvis_ceres.a'
    baseline = tmp_path/'baseline'/ 'libokvis_ceres.a'
    assert qr_archive_path({'base_paths': {str(original): FULL_QR_ARCHIVE_SHA,
                                           str(baseline): 'not QR'}}) == original
    with pytest.raises(ValueError, match='exactly one'):
        qr_archive_path({'base_paths': {str(original): FULL_QR_ARCHIVE_SHA,
                                         str(baseline): FULL_QR_ARCHIVE_SHA}})
