"""Use a test pilot in a disposable Stonefish container. No feedback from simulator truth."""
from pathlib import Path
import os

tmp = Path(os.environ['it'])
night = Path(os.environ['n'])
work = Path(os.environ['w'])

def replace(s, a, b):
    assert s.count(a) == 1, a
    return s.replace(a, b)

runner = (night/'nmImg1/runner.py').read_text()
marker = "        apply_water_jerlov(directory, options.water_jerlov)"
runner = replace(runner, marker, marker+'''
        from xml.etree import ElementTree as ET
        world = ET.parse(directory/'world.scn')
        pos = world.find(".//arg[@name='xyz']")
        assert pos.get('value') == '-5.15 0.0 2.5'
        pos.set('value','-5.15 0.0 -0.20')
        world.write(directory/'world.scn', encoding='utf-8', xml_declaration=True)
        launch = yaml.safe_load((directory/'condition.yaml').read_text())
        launch['spawn_ned_m'] = [-5.15,0.,-.20]
        launch['entry_current'] = float(os.environ['ENTRY_CURRENT'])
        launch['entry'] = 'supported in air, release at 8s, ' + ('manual' if os.environ.get('ENTRY_MANUAL')=='1' else 'drift')
        launch['label'] = 'B0 water entry'
        launch['current']['ned_mps'][1] = launch['entry_current']
        (directory/'condition.yaml').write_text(yaml.safe_dump(launch,sort_keys=False,allow_unicode=True))
''')
(tmp/'runner.py').write_text(runner)
survey = (work/'stage3/live_opti_acoustic_survey_reference.py').read_text()
inject = '''    from geometry_msgs.msg import Vector3
    from std_srvs.srv import SetBool, Trigger
    import time
    def entry(self):
        if not self.tick: return
        if self.bad_clock or time.monotonic()-self.wall_tick>.5:
            self.send()
            self.report('run_failed',reason='clock_stale_or_regressed')
            self.exit_code=2
            return
        if self.first is None:
            self.first=self.tick
            self.flow_pub=self.create_publisher(Vector3,'/stage1/current/velocity',10)
            self.report('run_started')
        sec=(self.tick-self.first)/1e9
        if self.current_future is None and self.currents.service_is_ready():
            self.current_future=self.currents.call_async(Trigger.Request())
        if self.current_future and self.current_future.done() and self.current_future.result().success:
            self.flow_pub.publish(Vector3(y=float(os.environ['ENTRY_CURRENT'])))
            if self.release_future is None and sec>=8 and self.support.service_is_ready():
                self.release_future=self.support.call_async(SetBool.Request(data=False))
                self.report('air_release')
            if self.release_future and self.release_future.done() and self.started is None:
                assert self.release_future.result().success
                self.started=self.tick
                self.report('release_ack')
        if sec>=float(os.environ['ENTRY_DURATION']):
            self.send()
            self.report('entry_end')
            self.exit_code=0 if self.started else 2
    pilot.Pilot.step=entry
'''
survey = replace(survey,"    sys.modules['pilot']=pilot",inject+"    sys.modules['pilot']=pilot")
# In the powered test only the deployment sequence precedes the normal
# qualification and manual pilot. Its original loss handling, duration,
# depth control, FLS guard, recorder and completion rules stay in force.
if os.environ.get('ENTRY_MANUAL')=='1':
    survey = (work/'stage3/live_opti_acoustic_survey_reference.py').read_text()
    prepare = r"""    def release_before_qualification(s):
        before = '        sample=self.admitted()\n'
        assert s.count(before)==1
        send = '            self.release_future=self.support.call_async(SetBool.Request(data=False))\n'
        assert s.count(send)==1
        s = s.replace(send,'').replace("'support_release_requested'","'water_entry_qualified'")
        return s.replace(before, '''        from geometry_msgs.msg import Vector3
        import json
        from pathlib import Path
        if not hasattr(self,'flow_pub'):
            self.flow_pub=self.create_publisher(Vector3,'/stage1/current/velocity',10)
        self.flow_pub.publish(Vector3(y=float(os.environ['ENTRY_CURRENT'])))
        if self.release_future is None:
            if self.tick-self.first>=8*NS and self.support.service_is_ready():
                self.release_future=self.support.call_async(SetBool.Request(data=False))
                self.report('air_release')
            return
        if not self.release_future.done(): return
        if not self.release_future.result().success:
            self.report('run_failed',reason='physical_support_release_failed')
            self.exit_code=2
            return
        if not hasattr(self,'ack_time'):
            self.ack_time=self.tick
            self.report('release_ack')
        if self.started is not None and self.finished is None:
            sec=(self.tick-self.started)/NS
            stick=1 if 1.0<=sec<6.0 else 0
            if stick!=getattr(self,'stick',0):
                self.report('stick_press' if stick else 'stick_release')
            self.stick=stick
            Path('/manual/command').write_text(json.dumps([time.monotonic(),stick,0,0,0]))
        sample=self.admitted()
''')
"""
    survey = replace(survey,'    exec(compile(survey_pilot_source(source.read_text(),deadline,',
                     prepare+'    exec(compile(survey_pilot_source(release_before_qualification(source.read_text()),deadline,')

(tmp/'survey.py').write_text(survey)
sim=(Path(os.environ['gw'])/'early-sim.sh').read_text()
sim=replace(sim,'$n/nmFinal1/runner.py:', '$it/runner.py:')
sim=replace(sim,'$n/checked:$work', '$build:$work')
sim=replace(sim,'-e B0_FLS_BINS=1', '-v "$n/prewarmImage/image_config.py:$work/stage3/industrial_imu.py:ro" -v "$it/survey.py:$work/stage3/live_opti_acoustic_survey_reference.py:ro" -e ENTRY_CURRENT -e ENTRY_DURATION -e ENTRY_MANUAL -e B0_FLS_BINS=1')
(tmp/'sim.sh').write_text(sim)
