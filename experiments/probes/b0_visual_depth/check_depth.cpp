#include "guard.h"
#include <cassert>
using namespace rtabmap;

int main()
{
    Transform a(0.f,0.f,-3.85f,0.f,0.f,0.f);
    Transform b(0.f,0.f,-1.75f,0.f,0.f,0.f);
    assert(!b0DepthAccept(a,b,Transform(0.f,0.f,-.35f,0.f,0.f,0.f)));
    assert(b0DepthAccept(a,b,Transform(0.f,0.f,2.1f,0.f,0.f,0.f)));
    assert(!b0DepthAccept(a,b,Transform(0.f,0.f,-2.1f,0.f,0.f,0.f)));
    assert(b0DepthAccept(b,a,Transform(0.f,0.f,-2.1f,0.f,0.f,0.f)));
    Transform tilted(0.f,0.f,-3.85f,0.f,1.5707963f,0.f);
    assert(b0DepthAccept(tilted,b,Transform(-2.1f,0.f,0.f,0.f,0.f,0.f)));
    assert(!b0DepthAccept(tilted,b,Transform(0.f,0.f,2.1f,0.f,0.f,0.f)));
    const Transform zero(0.f, 0.f, 0.f, 0.f, 0.f, 0.f);
    assert(b0DepthAccept(zero, zero, Transform(0.f, 0.f, .2999f, 0.f, 0.f, 0.f)));
    assert(!b0DepthAccept(zero, zero, Transform(0.f, 0.f, .3001f, 0.f, 0.f, 0.f)));
}
