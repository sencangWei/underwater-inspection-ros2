from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_pipe_goal_feasibility import assess


def test_pipe_query_ceiling_separates_bad_endpoint_from_unknown_coverage(tmp_path):
    world = tmp_path/'world.scn'
    world.write_text("""<scenario>
      <include file="robot.scn">
        <arg name="vehicle_name" value="bluerov2"/>
        <arg name="xyz" value="-5.15 0 2.5"/><arg name="rpy" value="0 0 0"/>
      </include>
      <static name="pipeline" type="cylinder">
        <dimensions radius=".22" height="11"/>
        <world_transform xyz="-3.55 0 2.4" rpy="1.57079632679 0 0"/>
      </static>
      <static name="pillar_main" type="cylinder">
        <dimensions radius=".75" height="5.2"/>
        <world_transform xyz="-1.3 0 3.3" rpy="0 0 0"/>
      </static>
    </scenario>""")
    result = assess(world)
    assert result['clearance_m']==.55
    assert result['publishes_topics'] is False
    assert result['original_goal_exact_point_distance_to_pipe_m'] == pytest.approx(.56638413)
    for step,old,new in (('0.10',.42679492,.62679492),('0.05',.51339746,.66339746)):
        row = result['resolutions'][step]
        pipe = row['ideal_observed_with_pipe_and_pillar']
        assert pipe['original_goal']['goal_clearance_m']==pytest.approx(old)
        assert pipe['original_goal']['three_dimensional']['result']=='STOP'
        assert pipe['alternate_goal']['goal_clearance_m']==pytest.approx(new)
        assert pipe['alternate_goal']['fixed_depth']['result']=='STOP'
        route = pipe['alternate_goal']['three_dimensional']
        assert route['result']=='ROUTE' and route['all_segments_certified']
        assert 3.17 < min(route['crossing_depths_m'])
        assert all(q[mode]['result']=='ROUTE' for q in row['empty_control'].values()
                   for mode in ('three_dimensional','fixed_depth'))
        assert not any(p['endpoint_clearance_m']['original_goal']>.55
                       for p in row['endpoint_alignment_sensitivity_only'])
