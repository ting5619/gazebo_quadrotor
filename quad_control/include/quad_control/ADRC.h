#ifndef ADRC_H
#define ADRC_H

#include <stdint.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { float x, y, z; } xyz;

typedef struct { float w, x, y, z; } Quaternion;

/*========== 跟踪微分器 ==========*/
typedef struct
{
  xyz r;
  xyz h;
  float dt;

  xyz d, d0;
  xyz y;
  xyz a0, a;
  xyz fhan;

  xyz x1;
  xyz x2;

  Quaternion q1;
  xyz        w1;
} TD_phase;

/*========== 扩张状态观测器 ==========*/
typedef struct
{
  Quaternion z1_q;
  xyz        z1;
  xyz        z2;
  xyz        z3;

  Quaternion y_q;
  xyz        y;
  xyz        u;

  xyz   beat1, beat2, beat3;
  xyz   b0;
  float dt;

  xyz   e;
} ESO_phase;

/*========== 线性 ADRC 控制器 ==========*/
typedef struct
{
  xyz  actual_1;
  xyz  actual_2;
  xyz  target_1;
  xyz  target_2;

  xyz  error_1;
  xyz  error_2;

  xyz  k1;
  xyz  k2;

  xyz  out_1;
  xyz  out_2;
  xyz  out;

  float omax, omin;
  unsigned long last_t;
} adrc_phase;

/* math utils */
float signf(float v);
float constrainf(float v, float min_v, float max_v);

Quaternion quat_norm(Quaternion q);
Quaternion quat_conj(Quaternion q);
Quaternion quat_mul(Quaternion p, Quaternion r);
Quaternion quat_derivative(Quaternion q, xyz w);
xyz        quat_to_error_vec(Quaternion q_err);

/* accel -> quat */
Quaternion accel2quat(xyz a_des, float yaw_des);

/* ADRC blocks */
void ADRC_TD_quat(TD_phase  *td,  const Quaternion *target_q);
void ADRC_TD_xyz (TD_phase  *td,  xyz v);

void ESO_quat(ESO_phase *eso);
void ESO_xyz (ESO_phase *eso);

void ADRC_Ctrl(adrc_phase *adrc);

#ifdef __cplusplus
}
#endif

#endif /* ADRC_H */