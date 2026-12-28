import pytest

from native_sonar.build import prepare_map_header


LEGACY = 'std::unordered_multimap<uint64_t, ResidualBlockSpec>'
INDEXED = 'std::unordered_map<uint64_t, std::unordered_map<::ceres::ResidualBlockId, ResidualBlockSpec> >'


@pytest.mark.parametrize('declaration, implementation, expected', [
    (INDEXED, 'id2ResidualBlock_Multimap_.equal_range(id)', LEGACY),
    (LEGACY, 'id2ResidualBlock_Multimap_.equal_range(id)', LEGACY),
    (INDEXED, 'id2ResidualBlock_Multimap_[id][residual]', INDEXED),
])
def test_residual_index_matches_map_source(tmp_path, declaration, implementation, expected):
    ceres = tmp_path / 'okvis_ceres'
    header = ceres / 'include/okvis/ceres/Map.hpp'
    header.parent.mkdir(parents=True)
    original = f'typedef {declaration} Id2ResidualBlock_Multimap;\n'
    header.write_text(original)
    (ceres / 'src').mkdir()
    (ceres / 'src/Map.cpp').write_text(implementation)

    local = prepare_map_header(ceres, tmp_path / 'build')
    assert local.read_text() == f'typedef {expected} Id2ResidualBlock_Multimap;\n'
    assert header.read_text() == original
