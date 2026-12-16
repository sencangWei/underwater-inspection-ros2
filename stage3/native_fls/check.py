"""Compile the factor checks with the same headers and OKVIS manifold."""
import json
from pathlib import Path
import subprocess

here=Path(__file__).resolve().parent
local=here.parents[1]/'.local'
cmd=json.loads((local/'seed24-retry-01/commands.json').read_text())[0]
obj=local/'stage2-svin2-acceptance/build/okvis/okvis_ceres/CMakeFiles/okvis_ceres.dir/src/PoseManifold.cpp.o'
test=local/'b0-fls-front/check'
test.parent.mkdir(exist_ok=True)
subprocess.run([*cmd[:cmd.index('-MD')],'-UNDEBUG','-O1',str(here/'check.cpp'),str(obj),str(obj.with_name('ManifoldAdditionalInterfaces.cpp.o')),
                str(local/'stage2-svin2-main/build-vendored-apps-metis-link/okvis_ros/lib/libceres.a'),'-lglog','-o',str(test)],check=True)
subprocess.run([str(test)],check=True)
