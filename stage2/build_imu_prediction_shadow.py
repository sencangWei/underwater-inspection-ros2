"""Relink the verified full-QR SVIn2 with an optional, read-only prediction output."""

import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess


ROOT = Path(__file__).resolve().parents[1]
OVERLAY = ROOT/'.local/stage2-svin2-acceptance'
NODE_SHA = '0e798ab6ccebee5865ad7c7757229e4db2a8e557c113d7d44962836c04f90f8c'
BASE_SHA = '401a87cadadf82b3320e45469aa708fcfb1c188c7ed02d89507785aacac7959d'
QR_SHA = '66172733b8f4178e00db552e9ae1bea62f1fd98a86ad40c4b46d08cfce74e2bc'
FLAG = 'STAGE2_IMU_PREDICTION_SHADOW'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replace(source, before, after):
    if source.count(before) != 1:
        raise ValueError('upstream insertion point changed')
    return source.replace(before, after)


def patch(source):
    source = replace(source, 'bool is_reloc = true;',
                     '#include "imu_prediction_shadow.hpp"\nbool is_reloc = true;')
    source = replace(source, '  if (std::getenv("STAGE2_PUBLISH_COVARIANCE")) {', r'''
  std::shared_ptr<okvis::ImuPredictionShadow> prediction;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr predictionImu;
  if (const char* enabled = std::getenv("STAGE2_IMU_PREDICTION_SHADOW");
      enabled && std::string_view(enabled) == "1") {
    bool sim = false;
    if (!node->get_parameter("use_sim_time", sim) || !sim || !std::getenv("STAGE2_PUBLISH_COVARIANCE")) {
      LOG(ERROR) << "Sim prediction needs source clock and original optimized quality";
      return 3;
    }
    prediction = std::make_shared<okvis::ImuPredictionShadow>(*node, parameters.imu);
    predictionImu = node->create_subscription<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS(), [prediction](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
          prediction->imu(*msg);
        });
  }
  if (std::getenv("STAGE2_PUBLISH_COVARIANCE")) {''')
    source = replace(source, '[pub,gyroVar,method,planar]', '[pub,gyroVar,method,planar,prediction]')
    source = replace(source, '      std::ostringstream out;',
                     '      if (prediction) prediction->quality(stamp, valid);\n      std::ostringstream out;')
    return replace(source, '  okvis_estimator.setFullStateCallback(std::bind', r'''  if (prediction)
    okvis_estimator.setFullStateCallback([prediction, &publisher](const auto& stamp, const auto& pose,
                                                                  const auto& speedBias, const auto& omega) {
      publisher.publishFullStateAsCallback(stamp, pose, speedBias, omega);
      prediction->optimized(stamp, pose, speedBias);
    });
  else okvis_estimator.setFullStateCallback(std::bind''')


def build(parent, out):
    info = json.loads(parent.read_text())
    base = OVERLAY/'build'
    src = OVERLAY/'src/okvis_ros/src/okvis_node.cpp'
    upstream = Path(info['candidate'])
    qr = upstream.with_name('libokvis_ceres.a')
    if info.get('passed') is not True or any(digest(p)!=h for p,h in ((src,NODE_SHA),(upstream,BASE_SHA),(qr,QR_SHA))):
        raise ValueError('requires the pinned verified full-QR build and unmodified ROS node')
    if out.is_relative_to(OVERLAY):
        raise ValueError('candidate must not overwrite the installed node')
    flagsfile = base/'CMakeFiles/okvis_node.dir/flags.make'
    linkfile = base/'CMakeFiles/okvis_node.dir/link.txt'
    flags = [v for line in flagsfile.read_text().splitlines() if line.startswith(('CXX_DEFINES = ','CXX_INCLUDES = ','CXX_FLAGS = '))
             for v in shlex.split(line.split(' = ',1)[1])]
    link = shlex.split(linkfile.read_text())
    node_object = 'CMakeFiles/okvis_node.dir/src/okvis_node.cpp.o'
    ceres_lib = 'okvis/okvis_ceres/libokvis_ceres.a'
    if node_object not in link or ceres_lib not in link:
        raise ValueError('unexpected native linker input layout')
    header = Path(__file__).with_name('native-svin2-relative')/'imu_prediction_shadow.hpp'
    out.mkdir(parents=True)
    cpp = out/'okvis_node.cpp'
    obj = out/'okvis_node.cpp.o'
    binary = out/'okvis_node'
    cpp.write_text(patch(src.read_text()))
    baseline_link = [str(qr) if s==ceres_lib else s for s in link]
    baseline_link[link.index('-o')+1] = str(out/'baseline_relink')
    candidate_link = [str(obj) if s==node_object else s for s in baseline_link]
    candidate_link[link.index('-o')+1] = str(binary)
    commands = [baseline_link,[link[0],*flags,'-iquote',str(header.parent),'-c',str(cpp),'-o',str(obj)],candidate_link]
    (out/'commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    with (out/'build.log').open('x') as log:
        for i, cmd in enumerate(commands):
            subprocess.run(cmd,cwd=base,stdout=log,stderr=subprocess.STDOUT,check=True)
            if i==0 and digest(out/'baseline_relink')!=BASE_SHA:
                raise ValueError('linker inputs did not reproduce the untouched reference binary')
    result = dict(passed=True,candidate=str(binary),candidate_sha256=digest(binary),parent_sha256=BASE_SHA,
                  only_replaced_node_object=node_object,environment={**info['environment'],FLAG:'1'},
                  header_sha256=digest(header),scope='native IMU propagation shadow, never available for control')
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('parent',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    build(args.parent.resolve(),args.out.resolve())
