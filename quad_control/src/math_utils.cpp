#include "quad_control/ADRC.h"
#include <math.h>

float signf(float v)
{
  if (v > 1e-6f) return 1.f;
  if (v < -1e-6f) return -1.f;
  return 0.f;
}

float constrainf(float v, float min_v, float max_v)
{
  if (v < min_v) return min_v;
  if (v > max_v) return max_v;
  return v;
}

static float quat_norm_scalar(Quaternion q)
{
  return sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
}

Quaternion quat_norm(Quaternion q)
{
  float n = quat_norm_scalar(q);
  if (n < 1e-9f) return (Quaternion){1,0,0,0};
  q.w/=n; q.x/=n; q.y/=n; q.z/=n;
  return q;
}

Quaternion quat_conj(Quaternion q)
{
  q.x = -q.x; q.y = -q.y; q.z = -q.z;
  return q;
}

Quaternion quat_mul(Quaternion p, Quaternion r)
{
  Quaternion q;
  q.w = p.w*r.w - p.x*r.x - p.y*r.y - p.z*r.z;
  q.x = p.w*r.x + p.x*r.w + p.y*r.z - p.z*r.y;
  q.y = p.w*r.y - p.x*r.z + p.y*r.w + p.z*r.x;
  q.z = p.w*r.z + p.x*r.y - p.y*r.x + p.z*r.w;
  return q;
}

Quaternion quat_derivative(Quaternion q, xyz w)
{
  Quaternion o = (Quaternion){0.f, w.x, w.y, w.z};
  Quaternion dq = quat_mul(q, o);
  dq.w *= 0.5f; dq.x *= 0.5f; dq.y *= 0.5f; dq.z *= 0.5f;
  return dq;
}

xyz quat_to_error_vec(Quaternion q_err)
{
  // small-angle approx: e = 2 * vec(q_err)
  xyz e = {2.f*q_err.x, 2.f*q_err.y, 2.f*q_err.z};
  return e;
}

Quaternion accel2quat(xyz a_des, float yaw_des)
{
  const float eps = 1e-6f;
  float norm = sqrtf(a_des.x*a_des.x + a_des.y*a_des.y + a_des.z*a_des.z);
  if (norm < eps) {
    Quaternion q = {cosf(yaw_des*0.5f), 0, 0, sinf(yaw_des*0.5f)};
    return quat_norm(q);
  }

  // body z axis points to -a_des
  float zb_x = -a_des.x / norm;
  float zb_y = -a_des.y / norm;
  float zb_z = -a_des.z / norm;

  float xc_x = cosf(yaw_des);
  float xc_y = sinf(yaw_des);
  float xc_z = 0.f;

  // yb = zb x xc
  float yb_x = zb_y*xc_z - zb_z*xc_y;
  float yb_y = zb_z*xc_x - zb_x*xc_z;
  float yb_z = zb_x*xc_y - zb_y*xc_x;

  float ny = sqrtf(yb_x*yb_x + yb_y*yb_y + yb_z*yb_z);
  if (ny < eps) { yb_x=0; yb_y=0; yb_z=0; }
  else { yb_x/=ny; yb_y/=ny; yb_z/=ny; }

  // xb = yb x zb
  float xb_x = yb_y*zb_z - yb_z*zb_y;
  float xb_y = yb_z*zb_x - yb_x*zb_z;
  float xb_z = yb_x*zb_y - yb_y*zb_x;

  float R00=xb_x, R01=yb_x, R02=zb_x;
  float R10=xb_y, R11=yb_y, R12=zb_y;
  float R20=xb_z, R21=yb_z, R22=zb_z;

  float t = R00 + R11 + R22;
  Quaternion q;
  if (t > 0) {
    float r = sqrtf(1.0f + t);
    float s = 0.5f / r;
    q.w = 0.5f * r;
    q.x = (R21 - R12) * s;
    q.y = (R02 - R20) * s;
    q.z = (R10 - R01) * s;
  } else if ((R00 > R11) && (R00 > R22)) {
    float r = sqrtf(1.0f + R00 - R11 - R22);
    float s = 0.5f / r;
    q.w = (R21 - R12) * s;
    q.x = 0.5f * r;
    q.y = (R01 + R10) * s;
    q.z = (R02 + R20) * s;
  } else if (R11 > R22) {
    float r = sqrtf(1.0f + R11 - R00 - R22);
    float s = 0.5f / r;
    q.w = (R02 - R20) * s;
    q.x = (R01 + R10) * s;
    q.y = 0.5f * r;
    q.z = (R12 + R21) * s;
  } else {
    float r = sqrtf(1.0f + R22 - R00 - R11);
    float s = 0.5f / r;
    q.w = (R10 - R01) * s;
    q.x = (R02 + R20) * s;
    q.y = (R12 + R21) * s;
    q.z = 0.5f * r;
  }
  return quat_norm(q);
}