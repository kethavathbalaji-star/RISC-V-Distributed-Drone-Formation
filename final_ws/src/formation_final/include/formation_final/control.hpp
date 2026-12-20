#pragma once
#include <algorithm>
#include <cmath>

namespace formation {
struct Vec3 {
  double x=0, y=0, z=0;
  Vec3 operator+(Vec3 b) const { return {x+b.x,y+b.y,z+b.z}; }
  Vec3 operator-(Vec3 b) const { return {x-b.x,y-b.y,z-b.z}; }
  Vec3 operator*(double s) const { return {x*s,y*s,z*s}; }
  double norm() const { return std::sqrt(x*x+y*y+z*z); }
};
inline Vec3 limit(Vec3 v, double maximum) {
  const double n=v.norm();
  return n>maximum ? v*(maximum/n) : v;
}
// Desired offset is expressed in world coordinates, not leader body axes.
inline Vec3 control(Vec3 position, Vec3 velocity, Vec3 leader_position,
                    Vec3 leader_velocity, Vec3 offset,
                    double kp, double kd, double max_speed) {
  const Vec3 error=leader_position+offset-position;
  const Vec3 error_rate=leader_velocity-velocity;
  return limit(leader_velocity+error*kp+error_rate*kd,max_speed);
}
}
