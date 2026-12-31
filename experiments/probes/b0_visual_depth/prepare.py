"""Build only the process overload used in the isolated RTAB-Map 0.23.14 run."""
from hashlib import sha256
from pathlib import Path


source = Path("upstream-Rtabmap.cpp")
expected = "eacc68becada82ddd441e9db0ddc69d0557abe6f9da0ac63efc77f5e278b0d2b"
if sha256(source.read_bytes()).hexdigest() != expected:
    raise ValueError("Expected ROS Humble rtabmap 0.23.14-1 release source")

# Keep headers, namespace, helpers and the single process overload.
lines = source.read_text().splitlines(keepends=True)
s = ''.join(lines[:92] + lines[1154:1186] + lines[1217:5015]) + '}\n'


def after(key, addition):
    global s
    if s.count(key) != 1:
        raise ValueError(key)
    s = s.replace(key, key + addition)


after('#include <set>', '\n#include "guard.h"\n#include <cstdio>')
after('namespace rtabmap\n{',r"""
static bool pressureConsistent(const Memory *memory, const Signature *now, int previous,
                               const Transform &previousToCurrent, const char *path)
{
    if(previousToCurrent.isNull()) return true; // Existing registration failure path.
    const Signature *past = memory->getSignature(previous);
    if(!past || past->mapId()!=now->mapId() || now->getPose().isNull() || past->getPose().isNull())
    {
        std::fprintf(stderr,"B0_VDEPTH_MISSING %s %d %d\n",path,now->id(),previous);
        return false;
    }
    const Transform &a=now->getPose(), &b=past->getPose();
    const Transform ab=previousToCurrent.inverse();
    const bool ok=b0DepthAccept(a,b,ab);
    std::fprintf(stderr,"B0_VDEPTH %s %d %d %.9f %.9f %d\n",path,now->id(),previous,
                 b0LinkDz(a,ab),double(b.z())-a.z(),int(ok));
    return ok;
}
""")
after('Transform transform = _memory->computeTransform(nearestId, signature->id(), guess, &info);',
      '\n\t\t\t\t\t\t\tif(!pressureConsistent(_memory, signature, nearestId, transform, "near")) transform = Transform();')
after('rejectedLoopClosure = transform.isNull();', """
                if(!pressureConsistent(_memory, signature, _loopClosureHypothesis.first, transform, "global"))
                {
                    info.rejectedMsg = "Visual displacement conflicts with pressure depth";
                    rejectedLoopClosure = true;
                }""")
after('signature = _memory->getLastWorkingSignature(false);', r"""
    static bool firstPressureFrame = true;
    if(firstPressureFrame)
    {
        std::fprintf(stderr,"B0_VDEPTH_READY 0.30\n");
        firstPressureFrame=false;
    }""")
Path("guarded.cpp").write_text(s)
