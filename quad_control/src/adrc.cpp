#include "quad_control/ADRC.h"
#include <math.h>

/*==========  跟踪微分器  ==========*/
void ADRC_TD_quat (TD_phase *td, const Quaternion *target_q)
{
  Quaternion q_err = quat_mul(quat_conj(td->q1), *target_q);
  q_err = quat_norm(q_err);
  td->y = quat_to_error_vec(q_err);

  td->d .x = td->r.x * td->h.x;
  td->d .y = td->r.y * td->h.y;
  td->d .z = td->r.z * td->h.z;
  td->d0.x = td->h.x * td->d.x;
  td->d0.y = td->h.y * td->d.y;
  td->d0.z = td->h.z * td->d.z;

  td->a0.x = sqrtf(td->d.x*td->d.x + 8.f*td->r.x*fabsf(td->y.x));
  td->a0.y = sqrtf(td->d.y*td->d.y + 8.f*td->r.y*fabsf(td->y.y));
  td->a0.z = sqrtf(td->d.z*td->d.z + 8.f*td->r.z*fabsf(td->y.z));

  td->a.x = (fabsf(td->y.x) > td->d0.x) ?
              (td->w1.x + (td->a0.x-td->d.x)/2.f * signf(td->y.x)) :
              (td->w1.x + td->y.x / td->h.x);
  td->a.y = (fabsf(td->y.y) > td->d0.y) ?
              (td->w1.y + (td->a0.y-td->d.y)/2.f * signf(td->y.y)) :
              (td->w1.y + td->y.y / td->h.y);
  td->a.z = (fabsf(td->y.z) > td->d0.z) ?
              (td->w1.z + (td->a0.z-td->d.z)/2.f * signf(td->y.z)) :
              (td->w1.z + td->y.z / td->h.z);

  td->fhan.x = (fabsf(td->a.x) > td->d.x) ? (-td->r.x * signf(td->a.x))
                                          : (-td->r.x * td->a.x / td->d.x);
  td->fhan.y = (fabsf(td->a.y) > td->d.y) ? (-td->r.y * signf(td->a.y))
                                          : (-td->r.y * td->a.y / td->d.y);
  td->fhan.z = (fabsf(td->a.z) > td->d.z) ? (-td->r.z * signf(td->a.z))
                                          : (-td->r.z * td->a.z / td->d.z);

  Quaternion dq = quat_derivative(td->q1, td->w1);
  td->q1.w += dq.w * td->dt;
  td->q1.x += dq.x * td->dt;
  td->q1.y += dq.y * td->dt;
  td->q1.z += dq.z * td->dt;
  td->q1  = quat_norm(td->q1);

  td->w1.x += td->fhan.x * td->dt;
  td->w1.y += td->fhan.y * td->dt;
  td->w1.z += td->fhan.z * td->dt;
}

void ADRC_TD_xyz(TD_phase * td , xyz v)
{
  td->d.x = td->r.x * td->h.x;
  td->d.y = td->r.y * td->h.y;
  td->d.z = td->r.z * td->h.z;

  td->d0.x = td->h.x * td->d.x;
  td->d0.y = td->h.y * td->d.y;
  td->d0.z = td->h.z * td->d.z;

  td->y.x = td->x1.x - v.x + td->h.x * td->x2.x;
  td->y.y = td->x1.y - v.y + td->h.y * td->x2.y;
  td->y.z = td->x1.z - v.z + td->h.z * td->x2.z;

  td->a0.x = sqrtf( td->d.x * td->d.x + 8.0f * td->r.x * fabsf(td->y.x) );
  td->a0.y = sqrtf( td->d.y * td->d.y + 8.0f * td->r.y * fabsf(td->y.y) );
  td->a0.z = sqrtf( td->d.z * td->d.z + 8.0f * td->r.z * fabsf(td->y.z) );

  td->a.x = (fabsf(td->y.x) > td->d0.x) ?
              (td->w1.x + (td->a0.x-td->d.x)/2.f * signf(td->y.x)) :
              (td->w1.x + td->y.x / td->h.x);
  td->a.y = (fabsf(td->y.y) > td->d0.y) ?
              (td->w1.y + (td->a0.y-td->d.y)/2.f * signf(td->y.y)) :
              (td->w1.y + td->y.y / td->h.y);
  td->a.z = (fabsf(td->y.z) > td->d0.z) ?
              (td->w1.z + (td->a0.z-td->d.z)/2.f * signf(td->y.z)) :
              (td->w1.z + td->y.z / td->h.z);

  td->fhan.x = (fabsf(td->a.x) > td->d.x) ? (-td->r.x * signf(td->a.x))
                                          : (-td->r.x * td->a.x / td->d.x);
  td->fhan.y = (fabsf(td->a.y) > td->d.y) ? (-td->r.y * signf(td->a.y))
                                          : (-td->r.y * td->a.y / td->d.y);
  td->fhan.z = (fabsf(td->a.z) > td->d.z) ? (-td->r.z * signf(td->a.z))
                                          : (-td->r.z * td->a.z / td->d.z);

  td->x1.x += td->dt * td->x2.x;
  td->x1.y += td->dt * td->x2.y;
  td->x1.z += td->dt * td->x2.z;

  td->x2.x += td->dt * td->fhan.x;
  td->x2.y += td->dt * td->fhan.y;
  td->x2.z += td->dt * td->fhan.z;
}

/*==========  扩张状态观测器  ==========*/
void ESO_quat (ESO_phase *eso)
{
  Quaternion q_err = quat_mul( quat_conj(eso->z1_q), eso->y_q );
  q_err = quat_norm(q_err);
  eso->e = quat_to_error_vec(q_err);

  xyz omega_1;
  omega_1.x = eso->z2.x + eso->beat1.x * eso->e.x;
  omega_1.y = eso->z2.y + eso->beat1.y * eso->e.y;
  omega_1.z = eso->z2.z + eso->beat1.z * eso->e.z;

  Quaternion dq = quat_derivative(eso->z1_q, omega_1);
  eso->z1_q.w += dq.w * eso->dt;
  eso->z1_q.x += dq.x * eso->dt;
  eso->z1_q.y += dq.y * eso->dt;
  eso->z1_q.z += dq.z * eso->dt;
  eso->z1_q = quat_norm(eso->z1_q);

  eso->z2.x += ( eso->z3.x + eso->beat2.x*eso->e.x + eso->b0.x*eso->u.x ) * eso->dt;
  eso->z2.y += ( eso->z3.y + eso->beat2.y*eso->e.y + eso->b0.y*eso->u.y ) * eso->dt;
  eso->z2.z += ( eso->z3.z + eso->beat2.z*eso->e.z + eso->b0.z*eso->u.z ) * eso->dt;

  eso->z3.x += eso->beat3.x * eso->e.x * eso->dt;
  eso->z3.y += eso->beat3.y * eso->e.y * eso->dt;
  eso->z3.z += eso->beat3.z * eso->e.z * eso->dt;
}

void ESO_xyz(ESO_phase * eso)
{
  eso->e.x = eso->y.x - eso->z1.x;
  eso->e.y = eso->y.y - eso->z1.y;
  eso->e.z = eso->y.z - eso->z1.z;

  eso->z1.x += ( eso->z2.x + eso->beat1.x * eso->e.x ) * eso->dt;
  eso->z1.y += ( eso->z2.y + eso->beat1.y * eso->e.y ) * eso->dt;
  eso->z1.z += ( eso->z2.z + eso->beat1.z * eso->e.z ) * eso->dt;

  eso->z2.x += ( eso->z3.x + eso->beat2.x * eso->e.x + eso->b0.x * eso->u.x ) * eso->dt;
  eso->z2.y += ( eso->z3.y + eso->beat2.y * eso->e.y + eso->b0.y * eso->u.y ) * eso->dt;
  eso->z2.z += ( eso->z3.z + eso->beat2.z * eso->e.z + eso->b0.z * eso->u.z ) * eso->dt;

  eso->z3.x += ( eso->beat3.x * eso->e.x ) * eso->dt;
  eso->z3.y += ( eso->beat3.y * eso->e.y ) * eso->dt;
  eso->z3.z += ( eso->beat3.z * eso->e.z ) * eso->dt;
}

/*==========  线性 ADRC 控制器  ==========*/
void ADRC_Ctrl(adrc_phase *adrc)
{
  adrc->error_1.x = adrc->target_1.x - adrc->actual_1.x;
  adrc->error_1.y = adrc->target_1.y - adrc->actual_1.y;
  adrc->error_1.z = adrc->target_1.z - adrc->actual_1.z;

  adrc->error_2.x = adrc->target_2.x - adrc->actual_2.x;
  adrc->error_2.y = adrc->target_2.y - adrc->actual_2.y;
  adrc->error_2.z = adrc->target_2.z - adrc->actual_2.z;

  adrc->out_1.x = adrc->k1.x * adrc->error_1.x;
  adrc->out_1.y = adrc->k1.y * adrc->error_1.y;
  adrc->out_1.z = adrc->k1.z * adrc->error_1.z;

  adrc->out_2.x = adrc->k2.x * adrc->error_2.x;
  adrc->out_2.y = adrc->k2.y * adrc->error_2.y;
  adrc->out_2.z = adrc->k2.z * adrc->error_2.z;

  adrc->out.x = adrc->out_1.x + adrc->out_2.x;
  adrc->out.y = adrc->out_1.y + adrc->out_2.y;
  adrc->out.z = adrc->out_1.z + adrc->out_2.z;

  adrc->out.x = constrainf(adrc->out.x, adrc->omin, adrc->omax);
  adrc->out.y = constrainf(adrc->out.y, adrc->omin, adrc->omax);
  adrc->out.z = constrainf(adrc->out.z, adrc->omin, adrc->omax);
}