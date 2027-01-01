"""Generate a candidate M14 Frontend.cpp, leaving the vendor source intact."""
from pathlib import Path

INCLUDE = '#include <opengv/sac/Ransac.hpp>'
BEFORE = '''  std::shared_ptr<opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem> absposeproblem_ptr(
      new opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem(
          adapter, opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem::Algorithm::GP3P));'''
AFTER = '''  using Absolute = opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem;
  std::shared_ptr<Absolute> absposeproblem_ptr;
  okvis::kinematics::Transformation predicted;
  if (estimator.get_T_WS(currentFrame->id(), predicted) && predicted.C().allFinite()) {
    absposeproblem_ptr = std::make_shared<b0::gp3p::Stable<Absolute>>(adapter, predicted.C());
  } else {
    absposeproblem_ptr = std::make_shared<Absolute>(adapter, Absolute::Algorithm::GP3P);
  }'''


def prepare(text):
    if text.count(INCLUDE) != 1 or text.count(BEFORE) != 1:
        raise ValueError("Expected the unmodified M14 GP3P call in Frontend.cpp")
    return text.replace(INCLUDE, INCLUDE + '\n#include "stable_gp3p.hpp"').replace(BEFORE, AFTER)


def build_candidate():
    # Only /out is writable. Link in a second container with the candidate
    # archive mounted over the optimized frontend, leaving the original intact.
    import shlex
    import shutil
    import subprocess

    root = Path.cwd() / '.local'
    out = Path('/out')
    source = root / 'stage2-svin2-acceptance/src/okvis_ros/okvis/okvis_frontend/src/Frontend.cpp'
    built = root / 'okvis-optimized/build/okvis/okvis_frontend'
    flags = built / 'CMakeFiles/okvis_frontend.dir/flags.make'
    options = {k: shlex.split(v) for k, v in
               (line.split(' = ', 1) for line in flags.read_text().splitlines()
                if line.startswith('CXX_'))}
    here = Path(__file__).parent
    shutil.copyfile(here / 'stable_gp3p.hpp', out / 'stable_gp3p.hpp')
    (out / 'Frontend.cpp').write_text(prepare(source.read_text()))
    obj = out / 'Frontend.cpp.o'
    subprocess.run(['/usr/bin/c++', *options['CXX_DEFINES'],
                    '-I' + str(root / 'sched-deps/root/usr/include'),
                    '-I' + str(root / 'stage3-humble/root/usr/include'),
                    *options['CXX_INCLUDES'], *options['CXX_FLAGS'],
                    '-c', out / 'Frontend.cpp', '-o', obj], check=True)
    lib = 'libokvis_frontend.a'
    shutil.copyfile(built / lib, out / lib)
    subprocess.run(['ar', 'rs', out / lib, obj], check=True)
    for name in subprocess.check_output(['ar', 't', built / lib], text=True).split():
        member = subprocess.check_output(['ar', 'p', out / lib, name])
        original = subprocess.check_output(['ar', 'p', built / lib, name])
        if (member != original) != (name == obj.name):
            raise RuntimeError('Unexpected archive change: ' + name)


if __name__ == '__main__':
    build_candidate()
