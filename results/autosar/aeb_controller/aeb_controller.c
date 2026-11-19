/*
 * File: aeb_controller.c
 *
 * Code generated for Simulink model 'aeb_controller'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 9.9 (R2023a) 19-Nov-2022
 * C/C++ source code generated on : Thu Nov 19 15:26:42 2026
 *
 * Target selection: autosar.tlc
 * Embedded hardware selection: Intel->x86-64 (Windows64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "aeb_controller.h"
#include "rtwtypes.h"
#include <math.h>

/* Named constants for Chart: '<Root>/AEB_StateMachine' */
#define aeb_controll_IN_NO_ACTIVE_CHILD ((uint8)0U)
#define aeb_controller_IN_ARMED        ((uint8)1U)
#define aeb_controller_IN_BRAKING      ((uint8)2U)
#define aeb_controller_IN_DEACTIVATED  ((uint8)1U)
#define aeb_controller_IN_FAULT        ((uint8)2U)
#define aeb_controller_IN_FCW          ((uint8)3U)
#define aeb_controller_IN_FULL         ((uint8)1U)
#define aeb_controller_IN_INTERRUPTED  ((uint8)4U)
#define aeb_controller_IN_OPERATIONAL  ((uint8)3U)
#define aeb_controller_IN_PARTIAL      ((uint8)2U)

/* PublicStructure Variables for Internal Data */
ARID_DEF_aeb_controller_T aeb_controller_ARID_DEF;/* '<S7>/threat' */

/* Model step function */
void aeb_controller_Step(void)
{
  float64 st[6];
  float64 a_e;
  float64 a_need_fcw;
  float64 a_need_tmp;
  float64 a_t;
  float64 d_stop;
  float64 hyst_Mode_tmp_tmp;
  float64 ok_tgt_tmp;
  float64 tau;
  float64 thw;
  float64 v_rel;
  float64 v_rel_tmp;
  sint32 i;
  sint32 tmp;
  boolean close_follow;
  boolean init;
  boolean ok_step;
  boolean relevant;
  boolean rtb_deact_req;
  boolean rtb_fb_cond;
  boolean rtb_or;
  boolean rtb_risk_gone;

  /* Relay: '<S6>/hyst' incorporates:
   *  Inport: '<Root>/v_ego'
   *  MATLAB Function: '<S5>/check'
   */
  hyst_Mode_tmp_tmp = Rte_IRead_aeb_controller_Step_v_ego_v_ego();
  aeb_controller_ARID_DEF.hyst_Mode = ((hyst_Mode_tmp_tmp >= 2.2222222222222223)
    || ((hyst_Mode_tmp_tmp > 1.6666666666666665) &&
        aeb_controller_ARID_DEF.hyst_Mode));

  /* MATLAB Function: '<S5>/check' incorporates:
   *  Inport: '<Root>/distance'
   *  Inport: '<Root>/meas_fresh'
   *  Inport: '<Root>/meas_new'
   *  Inport: '<Root>/sensor_fault'
   *  Inport: '<Root>/target_valid'
   *  Inport: '<Root>/v_target'
   */
  for (i = 0; i < 6; i++) {
    st[i] = aeb_controller_ARID_DEF.st_b[i];
  }

  init = (aeb_controller_ARID_DEF.st_b[2] > 0.5);
  ok_step = ((Rte_IRead_aeb_controller_Step_sensor_fault_sensor_fault() < 0.5) &&
             (Rte_IRead_aeb_controller_Step_meas_fresh_meas_fresh() > 0.5) &&
             (hyst_Mode_tmp_tmp >= 0.0) && (hyst_Mode_tmp_tmp <= 70.0));
  st[5] = aeb_controller_ARID_DEF.st_b[5] + 0.02;
  if (init) {
    ok_step = (ok_step && (fabs(hyst_Mode_tmp_tmp -
      aeb_controller_ARID_DEF.st_b[1]) <= (aeb_controller_ARID_DEF.st_b[5] +
      0.02) * 15.0));
  }

  init = !init;
  if (ok_step || init) {
    st[1] = hyst_Mode_tmp_tmp;
    st[5] = 0.0;
  }

  if (ok_step) {
    st[0] = 0.0;
  } else {
    st[0] = fmin(aeb_controller_ARID_DEF.st_b[0] + 1.0, 3.0);
  }

  if ((Rte_IRead_aeb_controller_Step_meas_new_meas_new() > 0.5) || init) {
    ok_tgt_tmp = Rte_IRead_aeb_controller_Step_distance_distance();
    a_t = Rte_IRead_aeb_controller_Step_v_target_v_target();
    init = ((Rte_IRead_aeb_controller_Step_target_valid_target_valid() <= 0.5) ||
            ((ok_tgt_tmp >= 0.0) && (ok_tgt_tmp <= 300.0) && (a_t >= -0.5) &&
             (a_t <= 70.0)));
    if (init) {
      st[3] = 0.0;
    } else {
      st[3] = fmin(aeb_controller_ARID_DEF.st_b[3] + 1.0, 3.0);
    }

    st[4] = init;
  }

  init = ((st[0] >= 3.0) || (st[3] >= 3.0));
  st[2] = 1.0;
  for (i = 0; i < 6; i++) {
    aeb_controller_ARID_DEF.st_b[i] = st[i];
  }

  /* Logic: '<Root>/Operate_OK' incorporates:
   *  Constant: '<S14>/Constant'
   *  MATLAB Function: '<S5>/check'
   *  RelationalOperator: '<S14>/Compare'
   *  Relay: '<S6>/hyst'
   */
  ok_step = (((float64)aeb_controller_ARID_DEF.hyst_Mode > 0.5) && (ok_step &&
              (st[4] > 0.5)));

  /* MATLAB Function: '<S7>/threat' incorporates:
   *  Inport: '<Root>/distance'
   *  Inport: '<Root>/target_in_path'
   *  Inport: '<Root>/target_valid'
   *  Inport: '<Root>/v_target'
   */
  if (aeb_controller_ARID_DEF.st[3] > 0.5) {
    a_t = ((Rte_IRead_aeb_controller_Step_v_target_v_target() -
            aeb_controller_ARID_DEF.st[0]) / 0.02 - aeb_controller_ARID_DEF.st[1])
      * 0.090909090909090912 + aeb_controller_ARID_DEF.st[1];
    a_e = ((hyst_Mode_tmp_tmp - aeb_controller_ARID_DEF.st[4]) / 0.02 -
           aeb_controller_ARID_DEF.st[5]) * 0.090909090909090912 +
      aeb_controller_ARID_DEF.st[5];
  } else {
    a_t = 0.0;
    a_e = 0.0;
  }

  tau = fmax(1.0 - fmax(-a_e, 0.0) / 5.0, 0.0) * 0.5;
  relevant = ((Rte_IRead_aeb_controller_Step_target_valid_target_valid() > 0.5) &&
              (Rte_IRead_aeb_controller_Step_target_in_path_target_in_path() >
               0.5));
  v_rel_tmp = Rte_IRead_aeb_controller_Step_v_target_v_target();
  v_rel = hyst_Mode_tmp_tmp - v_rel_tmp;
  ok_tgt_tmp = 0.0;
  a_need_fcw = 0.0;
  if (relevant) {
    if (v_rel > 0.0) {
      thw = v_rel * v_rel;
      a_need_tmp = Rte_IRead_aeb_controller_Step_distance_distance() - 1.5;
      ok_tgt_tmp = thw / (fmax(a_need_tmp - v_rel * tau, 0.1) * 2.0);
      a_need_fcw = thw / (fmax(a_need_tmp - (tau + 1.0) * v_rel, 0.1) * 2.0);
    }

    if (a_t < -0.5) {
      d_stop = v_rel_tmp * v_rel_tmp / (2.0 * fabs(a_t));
      thw = hyst_Mode_tmp_tmp * hyst_Mode_tmp_tmp;
      a_need_tmp = (Rte_IRead_aeb_controller_Step_distance_distance() - 1.5) -
        hyst_Mode_tmp_tmp * tau;
      ok_tgt_tmp = fmax(ok_tgt_tmp, thw / (fmax(a_need_tmp + d_stop, 0.1) * 2.0));
      a_need_fcw = fmax(a_need_fcw, thw / (fmax((a_need_tmp - fmax(v_rel, 0.0))
        + d_stop, 0.1) * 2.0));
    }
  }

  if (v_rel > 0.0) {
    tau = Rte_IRead_aeb_controller_Step_distance_distance() / v_rel;
  } else {
    tau = 999.0;
  }

  if (hyst_Mode_tmp_tmp > 0.1) {
    thw = Rte_IRead_aeb_controller_Step_distance_distance() / hyst_Mode_tmp_tmp;
  } else {
    thw = 999.0;
  }

  close_follow = (relevant && (thw < 0.6) && (v_rel > 0.5));
  close_follow = ((relevant && ((a_need_fcw >= 4.0) || close_follow)) ||
                  ((aeb_controller_ARID_DEF.st[2] > 0.5) && (relevant &&
    ((a_need_fcw >= 2.8) || close_follow))));
  rtb_fb_cond = (relevant && (ok_tgt_tmp >= 5.0));
  rtb_risk_gone = ((!relevant) || (v_rel <= 0.2) || ((!close_follow) &&
    (ok_tgt_tmp < 0.5)));
  aeb_controller_ARID_DEF.st[0] = v_rel_tmp;
  aeb_controller_ARID_DEF.st[1] = a_t;
  aeb_controller_ARID_DEF.st[2] = close_follow;
  aeb_controller_ARID_DEF.st[3] = 1.0;
  aeb_controller_ARID_DEF.st[4] = hyst_Mode_tmp_tmp;
  aeb_controller_ARID_DEF.st[5] = a_e;

  /* Logic: '<S4>/or' incorporates:
   *  Constant: '<S11>/Constant'
   *  Constant: '<S12>/Constant'
   *  Inport: '<Root>/accel_pos'
   *  Inport: '<Root>/indicator'
   *  RelationalOperator: '<S11>/Compare'
   *  RelationalOperator: '<S12>/Compare'
   */
  rtb_or = ((Rte_IRead_aeb_controller_Step_accel_pos_accel_pos() >= 0.9) ||
            (Rte_IRead_aeb_controller_Step_indicator_indicator() > 0.5));

  /* MATLAB Function: '<S3>/deact' incorporates:
   *  Inport: '<Root>/aeb_off_btn'
   */
  a_t = aeb_controller_ARID_DEF.st_p[1];
  a_e = aeb_controller_ARID_DEF.st_p[2];
  if (aeb_controller_ARID_DEF.st_p[1] > 0.0) {
    a_e = aeb_controller_ARID_DEF.st_p[2] + 0.02;
    if (aeb_controller_ARID_DEF.st_p[2] + 0.02 > 3.0) {
      a_t = 0.0;
      a_e = 0.0;
    }
  }

  rtb_deact_req = false;
  v_rel_tmp = Rte_IRead_aeb_controller_Step_aeb_off_btn_aeb_off_btn();
  if ((v_rel_tmp > 0.5) && (aeb_controller_ARID_DEF.st_p[0] < 0.5)) {
    if (hyst_Mode_tmp_tmp <= 2.7777777777777777) {
      a_t++;
      if (a_t >= 2.0) {
        rtb_deact_req = true;
        a_t = 0.0;
        a_e = 0.0;
      }
    } else {
      a_t = 0.0;
      a_e = 0.0;
    }
  }

  aeb_controller_ARID_DEF.st_p[0] = (v_rel_tmp > 0.5);
  aeb_controller_ARID_DEF.st_p[1] = a_t;
  aeb_controller_ARID_DEF.st_p[2] = a_e;

  /* End of MATLAB Function: '<S3>/deact' */

  /* Chart: '<Root>/AEB_StateMachine' */
  if (aeb_controller_ARID_DEF.is_active_c5_aeb_controller == 0U) {
    aeb_controller_ARID_DEF.is_active_c5_aeb_controller = 1U;
    aeb_controller_ARID_DEF.is_c5_aeb_controller = aeb_controller_IN_OPERATIONAL;
    aeb_controller_ARID_DEF.failure_warn = false;
    aeb_controller_ARID_DEF.deact_warn = false;
    aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_ARMED;
    i = 0;
    rtb_deact_req = false;

    /* MATLAB Function: '<S2>/demand' */
    tmp = 0;
  } else {
    switch (aeb_controller_ARID_DEF.is_c5_aeb_controller) {
     case aeb_controller_IN_DEACTIVATED:
      i = 6;
      rtb_deact_req = false;
      aeb_controller_ARID_DEF.deact_warn = true;

      /* MATLAB Function: '<S2>/demand' */
      tmp = 0;
      break;

     case aeb_controller_IN_FAULT:
      i = 5;
      rtb_deact_req = false;
      aeb_controller_ARID_DEF.failure_warn = true;
      if (!init) {
        aeb_controller_ARID_DEF.trans_id = 12.0;
        aeb_controller_ARID_DEF.is_c5_aeb_controller =
          aeb_controller_IN_OPERATIONAL;
        aeb_controller_ARID_DEF.failure_warn = false;
        aeb_controller_ARID_DEF.deact_warn = false;
        aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_ARMED;
        i = 0;
      }

      /* MATLAB Function: '<S2>/demand' */
      tmp = 0;
      break;

     default:
      /* case IN_OPERATIONAL: */
      aeb_controller_ARID_DEF.failure_warn = false;
      aeb_controller_ARID_DEF.deact_warn = false;
      if (init) {
        aeb_controller_ARID_DEF.trans_id = 11.0;
        aeb_controller_ARID_DEF.is_BRAKING = aeb_controll_IN_NO_ACTIVE_CHILD;
        aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controll_IN_NO_ACTIVE_CHILD;
        aeb_controller_ARID_DEF.is_c5_aeb_controller = aeb_controller_IN_FAULT;
        i = 5;
        rtb_deact_req = false;
        aeb_controller_ARID_DEF.failure_warn = true;

        /* MATLAB Function: '<S2>/demand' */
        tmp = 0;
      } else if (rtb_deact_req) {
        aeb_controller_ARID_DEF.trans_id = 13.0;
        aeb_controller_ARID_DEF.is_BRAKING = aeb_controll_IN_NO_ACTIVE_CHILD;
        aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controll_IN_NO_ACTIVE_CHILD;
        aeb_controller_ARID_DEF.is_c5_aeb_controller =
          aeb_controller_IN_DEACTIVATED;
        i = 6;
        rtb_deact_req = false;
        aeb_controller_ARID_DEF.deact_warn = true;

        /* MATLAB Function: '<S2>/demand' */
        tmp = 0;
      } else {
        switch (aeb_controller_ARID_DEF.is_OPERATIONAL) {
         case aeb_controller_IN_ARMED:
          i = 0;
          rtb_deact_req = false;
          if (ok_step && rtb_fb_cond) {
            aeb_controller_ARID_DEF.trans_id = 2.0;
            aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_BRAKING;
            rtb_deact_req = true;
            aeb_controller_ARID_DEF.is_BRAKING = aeb_controller_IN_FULL;
            i = 3;

            /* MATLAB Function: '<S2>/demand' */
            tmp = -9;
          } else {
            if (ok_step && close_follow && (!rtb_fb_cond)) {
              aeb_controller_ARID_DEF.trans_id = 1.0;
              aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_FCW;
              i = 1;
              rtb_deact_req = true;
              aeb_controller_ARID_DEF.t_fcw = 0.0;
            }

            /* MATLAB Function: '<S2>/demand' */
            tmp = 0;
          }
          break;

         case aeb_controller_IN_BRAKING:
          rtb_deact_req = true;
          if (rtb_or) {
            aeb_controller_ARID_DEF.trans_id = 9.0;
            aeb_controller_ARID_DEF.is_BRAKING = aeb_controll_IN_NO_ACTIVE_CHILD;
            aeb_controller_ARID_DEF.is_OPERATIONAL =
              aeb_controller_IN_INTERRUPTED;
            i = 4;
            rtb_deact_req = false;

            /* MATLAB Function: '<S2>/demand' */
            tmp = 0;
          } else if (rtb_risk_gone) {
            aeb_controller_ARID_DEF.trans_id = 7.0;
            aeb_controller_ARID_DEF.is_BRAKING = aeb_controll_IN_NO_ACTIVE_CHILD;
            aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_ARMED;
            i = 0;
            rtb_deact_req = false;

            /* MATLAB Function: '<S2>/demand' */
            tmp = 0;
          } else if (aeb_controller_ARID_DEF.is_BRAKING ==
                     aeb_controller_IN_FULL) {
            i = 3;

            /* MATLAB Function: '<S2>/demand' */
            tmp = -9;
          } else {
            /* case IN_PARTIAL: */
            i = 2;
            if (rtb_fb_cond) {
              aeb_controller_ARID_DEF.trans_id = 6.0;
              aeb_controller_ARID_DEF.is_BRAKING = aeb_controller_IN_FULL;
              i = 3;

              /* MATLAB Function: '<S2>/demand' */
              tmp = -9;
            } else {
              /* MATLAB Function: '<S2>/demand' */
              tmp = -5;
            }
          }
          break;

         case aeb_controller_IN_FCW:
          i = 1;
          rtb_deact_req = true;
          if (rtb_or) {
            aeb_controller_ARID_DEF.trans_id = 8.0;
            aeb_controller_ARID_DEF.is_OPERATIONAL =
              aeb_controller_IN_INTERRUPTED;
            i = 4;
            rtb_deact_req = false;

            /* MATLAB Function: '<S2>/demand' */
            tmp = 0;
          } else if (rtb_risk_gone) {
            aeb_controller_ARID_DEF.trans_id = 3.0;
            aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_ARMED;
            i = 0;
            rtb_deact_req = false;

            /* MATLAB Function: '<S2>/demand' */
            tmp = 0;
          } else if (rtb_fb_cond) {
            aeb_controller_ARID_DEF.trans_id = 5.0;
            aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_BRAKING;
            aeb_controller_ARID_DEF.is_BRAKING = aeb_controller_IN_FULL;
            i = 3;

            /* MATLAB Function: '<S2>/demand' */
            tmp = -9;
          } else if (relevant && (ok_tgt_tmp >= 4.0) &&
                     (aeb_controller_ARID_DEF.t_fcw >= 0.799999)) {
            aeb_controller_ARID_DEF.trans_id = 4.0;
            aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_BRAKING;
            aeb_controller_ARID_DEF.is_BRAKING = aeb_controller_IN_PARTIAL;
            i = 2;

            /* MATLAB Function: '<S2>/demand' */
            tmp = -5;
          } else {
            aeb_controller_ARID_DEF.t_fcw += 0.02;

            /* MATLAB Function: '<S2>/demand' */
            tmp = 0;
          }
          break;

         default:
          /* case IN_INTERRUPTED: */
          i = 4;
          rtb_deact_req = false;
          if (rtb_risk_gone && (!rtb_or)) {
            aeb_controller_ARID_DEF.trans_id = 10.0;
            aeb_controller_ARID_DEF.is_OPERATIONAL = aeb_controller_IN_ARMED;
            i = 0;
          }

          /* MATLAB Function: '<S2>/demand' */
          tmp = 0;
          break;
        }
      }
      break;
    }
  }

  /* End of Chart: '<Root>/AEB_StateMachine' */

  /* Outport: '<Root>/aeb_a_req' incorporates:
   *  MATLAB Function: '<S2>/demand'
   */
  Rte_IWrite_aeb_controller_Step_aeb_a_req_aeb_a_req(tmp);

  /* Outport: '<Root>/aeb_state' */
  Rte_IWrite_aeb_controller_Step_aeb_state_aeb_state(i);

  /* Outport: '<Root>/fcw_acoustic' incorporates:
   *  DataTypeConversion: '<S8>/dbl_fcw_acoustic'
   */
  Rte_IWrite_aeb_controller_Step_fcw_acoustic_fcw_acoustic(rtb_deact_req);

  /* Outport: '<Root>/fcw_optical' incorporates:
   *  DataTypeConversion: '<S8>/dbl_fcw_optical'
   */
  Rte_IWrite_aeb_controller_Step_fcw_optical_fcw_optical(rtb_deact_req);

  /* Outport: '<Root>/failure_warning' incorporates:
   *  DataTypeConversion: '<S8>/dbl_failure_warning'
   */
  Rte_IWrite_aeb_controller_Step_failure_warning_failure_warning
    (aeb_controller_ARID_DEF.failure_warn);

  /* Outport: '<Root>/deact_warning' incorporates:
   *  DataTypeConversion: '<S8>/dbl_deact_warning'
   */
  Rte_IWrite_aeb_controller_Step_deact_warning_deact_warning
    (aeb_controller_ARID_DEF.deact_warn);

  /* Outport: '<Root>/trans_id' */
  Rte_IWrite_aeb_controller_Step_trans_id_trans_id
    (aeb_controller_ARID_DEF.trans_id);

  /* Outport: '<Root>/ttc' */
  Rte_IWrite_aeb_controller_Step_ttc_ttc(tau);

  /* Outport: '<Root>/a_need' incorporates:
   *  MATLAB Function: '<S7>/threat'
   */
  Rte_IWrite_aeb_controller_Step_a_need_a_need(ok_tgt_tmp);
}

/* Model initialize function */
void aeb_controller_Init(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
