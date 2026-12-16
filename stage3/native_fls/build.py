"""Build isolated B0 FLS trials atop the verified highlight recipe."""
from pathlib import Path
import json, os, shlex, shutil, subprocess, sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
V = ROOT/'evidence/phase3/dual-piers-20261212/trials/site59/research51/nav-fixed'
sys.path[:0] = [str(V), str(HERE.parent)]
from build_tail import BUILD, FILTER, before, sha
from fls_native_measurement import _BODY_RAYS


def build():
    out = ROOT/'.local/b0-fls-front'
    out.mkdir(exist_ok=True)
    (out/'rays.hpp').write_text('static constexpr double rays[128][3] = '+json.dumps(
        _BODY_RAYS.tolist()).replace('[','{').replace(']','}')+';\n')
    link = json.loads((ROOT/'.local/visual53/commands.json').read_text())[3]
    def call(cmd):
        subprocess.run(cmd, cwd=BUILD, check=True)
    source = BUILD.parent/'src/okvis_ros/src/Subscriber.cpp'
    sub = before(source.read_text(),'  cv::Mat histogramEqualizedImage;',FILTER.rstrip('\n'))
    cpp = out/source.name
    cpp.write_text(sub)
    assert sha(cpp)==json.loads((V/'highlight.json').read_text())['source_sha256']
    destructor='Subscriber::~Subscriber() { imgTransport_.release(); }'
    assert sub.count(destructor)==1
    sub=sub.replace(destructor, '''namespace {
rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr front_subscription;
}
Subscriber::~Subscriber() {
  front_subscription.reset();
  imgTransport_.release();
}''')
    sub = before(sub, '  if (!node_->has_parameter("synchronized_compressed_images"))', '''
  // Single-node, single-run diagnostic binary.
  if (b0fls::enabled()) {
    front_subscription = node_->create_subscription<sensor_msgs::msg::Image>(
        "/bluerov2/optical_acoustic_fls/image", rclcpp::SensorDataQoS(), b0fls::receive);
  }''')
    cpp.write_text('#include <sensor_msgs/msg/image.hpp>\n#include "receive.hpp"\n'+sub)
    flags=(BUILD/'CMakeFiles/okvis_ros_lib.dir/flags.make').read_text()
    opts={line.split(' = ',1)[0]:shlex.split(line.split(' = ',1)[1]) for line in flags.splitlines() if line.startswith('CXX_')}
    obj=out/'Subscriber.cpp.o'
    call(['/usr/bin/c++',*opts['CXX_DEFINES'],*opts['CXX_INCLUDES'],*opts['CXX_FLAGS'],
          '-iquote',str(out),'-iquote',str(HERE),'-c',str(cpp),'-o',str(obj)])
    ros='libokvis_ros_lib.a'
    shutil.copyfile(BUILD/ros,out/ros)
    call(['ar','rs',str(out/ros),str(obj)])
    base=ROOT/'.local/seed24-retry-01'
    cmds=json.loads((base/'commands.json').read_text())[:3]
    lib=Path(cmds[1][2])
    shutil.copyfile(lib,out/lib.name)
    src=before((base/'Estimator.cpp').read_text(),'  static const bool traceSonar = [] {',
               (HERE/'attach.inc').read_text())
    (out/'Estimator.cpp').write_text('#include "history.hpp"\n#include "plane.hpp"\n#include "orbit.hpp"\n'+src)
    cmds[0].extend(['-iquote',str(HERE)])
    for cmd in cmds:
        call([x.replace(str(base),str(out)) for x in cmd])
    target=out/'okvis_node'
    repl={ros:str(out/ros),str(lib):str(out/lib.name),str(ROOT/'.local/visual53/okvis_node'):str(target)}
    assert all(k in link for k in repl)
    call([repl.get(x,x) for x in link])
    (out/'highlight.json').write_text(json.dumps(dict(candidate=str(target),candidate_sha256=sha(target))))


if __name__=='__main__':
    build()
