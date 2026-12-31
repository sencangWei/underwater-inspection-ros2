#pragma once
#include <cmath>
#include <rtabmap/core/Transform.h>

// The two odometry poses share the pressure datum. The link is expressed
// in the current body frame, pointing to the candidate keyframe.
inline double b0LinkDz(const rtabmap::Transform &a, const rtabmap::Transform &ab)
{
    return double(a.r31())*ab.x() + double(a.r32())*ab.y() + double(a.r33())*ab.z();
}

inline bool b0DepthAccept(const rtabmap::Transform &a, const rtabmap::Transform &b,
                          const rtabmap::Transform &ab)
{
    return std::abs(b0LinkDz(a, ab) - (double(b.z()) - a.z())) <= 0.30;
}
