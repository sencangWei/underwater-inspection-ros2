from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "stage3"))
from uncertainty_guided_planning import UncertaintyModel, synthetic_scenario


def test_uncertainty_guided_route_prefers_richer_longer_branch():
    scenario = synthetic_scenario()
    model = UncertaintyModel()
    baseline = scenario.plan(0.0)
    guided = scenario.plan(2.0)
    assert baseline and guided and baseline != guided
    b = model.evaluate(baseline, scenario.feature_at)
    g = model.evaluate(guided, scenario.feature_at)
    assert g['path_length_m'] > b['path_length_m']
    assert g['mean_feature_score'] > b['mean_feature_score']
    assert g['final_xy_std_m'] < b['final_xy_std_m']
    assert g['final_xy_std_m'] < .75 * b['final_xy_std_m']
