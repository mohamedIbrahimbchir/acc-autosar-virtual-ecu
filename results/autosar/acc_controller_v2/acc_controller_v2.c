/*
 * File: acc_controller_v2.c
 *
 * Code generated for Simulink model 'acc_controller_v2'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 9.9 (R2023a) 19-Nov-2022
 * C/C++ source code generated on : Thu Nov 19 15:26:09 2026
 *
 * Target selection: autosar.tlc
 * Embedded hardware selection: Intel->x86-64 (Windows64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "acc_controller_v2.h"
#include "rtwtypes.h"
#include <math.h>
#include <string.h>
#include "acc_controller_v2_private.h"

/* Named constants for Chart: '<Root>/ACC_StateMachine' */
#define acc_controll_IN_NO_ACTIVE_CHILD ((uint8)0U)
#define acc_controller_v2_IN_ACTIVE    ((uint8)1U)
#define acc_controller_v2_IN_FOLLOWING ((uint8)1U)
#define acc_controller_v2_IN_OFF       ((uint8)2U)
#define acc_controller_v2_IN_SPEED     ((uint8)2U)
#define acc_controller_v2_IN_STANDBY   ((uint8)3U)

/* PublicStructure Variables for Internal Data */
ARID_DEF_acc_controller_v2_T acc_controller_v2_ARID_DEF;/* '<S13>/takeover' */
float64 look1_binlcpw(float64 u0, const float64 bp0[], const float64 table[],
                      uint32 maxIndex)
{
  float64 frac;
  float64 yL_0d0;
  uint32 iLeft;

  /* Column-major Lookup 1-D
     Search method: 'binary'
     Use previous index: 'off'
     Interpolation method: 'Linear point-slope'
     Extrapolation method: 'Clip'
     Use last breakpoint for index at or above upper limit: 'off'
     Remove protection against out-of-range input in generated code: 'off'
   */
  /* Prelookup - Index and Fraction
     Index Search method: 'binary'
     Extrapolation method: 'Clip'
     Use previous index: 'off'
     Use last breakpoint for index at or above upper limit: 'off'
     Remove protection against out-of-range input in generated code: 'off'
   */
  if (u0 <= bp0[0U]) {
    iLeft = 0U;
    frac = 0.0;
  } else if (u0 < bp0[maxIndex]) {
    uint32 bpIdx;
    uint32 iRght;

    /* Binary Search */
    bpIdx = maxIndex >> 1U;
    iLeft = 0U;
    iRght = maxIndex;
    while (iRght - iLeft > 1U) {
      if (u0 < bp0[bpIdx]) {
        iRght = bpIdx;
      } else {
        iLeft = bpIdx;
      }

      bpIdx = (iRght + iLeft) >> 1U;
    }

    frac = (u0 - bp0[iLeft]) / (bp0[iLeft + 1U] - bp0[iLeft]);
  } else {
    iLeft = maxIndex - 1U;
    frac = 1.0;
  }

  /* Column-major Interpolation 1-D
     Interpolation method: 'Linear point-slope'
     Use last breakpoint for index at or above upper limit: 'off'
     Overflow mode: 'portable wrapping'
   */
  yL_0d0 = table[iLeft];
  return (table[iLeft + 1U] - yL_0d0) * frac + yL_0d0;
}

float64 rt_roundd(float64 u)
{
  float64 y;
  if (fabs(u) < 4.503599627370496E+15) {
    if (u >= 0.5) {
      y = floor(u + 0.5);
    } else if (u > -0.5) {
      y = 0.0;
    } else {
      y = ceil(u - 0.5);
    }
  } else {
    y = u;
  }

  return y;
}

/* Model step function */
void acc_controller_v2_Step(void)
{
  float64 st[9];
  float64 gap;
  float64 hold;
  float64 r;
  float64 rtb_Kv;
  float64 rtb_a_d_sum;
  float64 rtb_a_d_sum_tmp;
  float64 rtb_a_min_of_v;
  float64 rtb_delta;
  float64 rtb_step;
  float64 step;
  float64 v_rel;
  sint32 i;
  sint32 i_0;
  boolean allowed[16];
  boolean fault;
  boolean init;
  boolean ok_step;
  boolean rtb_Compare_aq;
  boolean rtb_Compare_be;
  boolean rtb_Compare_e1;
  boolean rtb_Compare_f;
  boolean rtb_Compare_g;
  boolean rtb_Compare_gc;
  boolean rtb_Compare_h;
  boolean rtb_Compare_lz;
  boolean rtb_Compare_mv;
  boolean rtb_inputs_ok;
  static const float64 b[4] = { 1.0, 1.5, 1.8, 2.2 };

  boolean guard1 = false;
  boolean guard2 = false;
  boolean guard3 = false;

  /* RelationalOperator: '<S34>/Compare' incorporates:
   *  Constant: '<S21>/Constant'
   *  Constant: '<S34>/Constant'
   *  Inport: '<Root>/gap_btn'
   *  RelationalOperator: '<S21>/Compare'
   */
  rtb_Compare_mv = (Rte_IRead_acc_controller_v2_Step_gap_btn_gap_btn() > 0.5);

  /* MATLAB Function: '<S4>/gap_selector' incorporates:
   *  RelationalOperator: '<S28>/FixPt Relational Operator'
   *  UnitDelay: '<S28>/Delay Input1'
   *
   * Block description for '<S28>/Delay Input1':
   *
   *  Store in Global RAM
   */
  if (acc_controller_v2_ARID_DEF.st_j < 1.0) {
    acc_controller_v2_ARID_DEF.st_j = 3.0;
  }

  if ((sint32)rtb_Compare_mv > (sint32)
      acc_controller_v2_ARID_DEF.DelayInput1_DSTATE) {
    if (acc_controller_v2_ARID_DEF.st_j == 0.0) {
      r = 0.0;
    } else {
      r = fmod(acc_controller_v2_ARID_DEF.st_j, 4.0);
      if (r == 0.0) {
        r = 0.0;
      } else if (acc_controller_v2_ARID_DEF.st_j < 0.0) {
        r += 4.0;
      }
    }

    acc_controller_v2_ARID_DEF.st_j = r + 1.0;
  }

  /* Sum: '<S2>/e_r' incorporates:
   *  Chart: '<Root>/ACC_StateMachine'
   *  Inport: '<Root>/v_ego'
   *  Lookup_n-D: '<S6>/a_min_of_v'
   *  Lookup_n-D: '<S6>/jerk_of_v'
   *  MATLAB Function: '<S11>/degradation'
   *  MATLAB Function: '<S13>/takeover'
   *  MATLAB Function: '<S9>/plausibility'
   *  Product: '<S2>/tgap_x_v'
   *  RelationalOperator: '<S41>/Compare'
   *  Sum: '<S2>/e_v'
   *  Switch: '<S40>/Switch2'
   */
  hold = Rte_IRead_acc_controller_v2_Step_v_ego_v_ego();

  /* Sum: '<S2>/e_d' incorporates:
   *  Gain: '<S2>/neg_d'
   *  Inport: '<Root>/distance'
   *  MATLAB Function: '<S13>/takeover'
   *  MATLAB Function: '<S9>/plausibility'
   */
  gap = Rte_IRead_acc_controller_v2_Step_distance_distance();

  /* Sum: '<S2>/e_r' incorporates:
   *  Inport: '<Root>/v_lead'
   *  MATLAB Function: '<S13>/takeover'
   *  MATLAB Function: '<S9>/plausibility'
   */
  r = Rte_IRead_acc_controller_v2_Step_v_lead_v_lead();

  /* MATLAB Function: '<S4>/gap_selector' */
  rtb_a_d_sum_tmp = b[(sint32)acc_controller_v2_ARID_DEF.st_j - 1];

  /* Sum: '<S2>/a_d_sum' incorporates:
   *  Constant: '<S2>/d_min'
   *  Gain: '<S2>/Kd'
   *  Gain: '<S2>/Kr'
   *  Inport: '<Root>/distance'
   *  Inport: '<Root>/v_ego'
   *  Inport: '<Root>/v_lead'
   *  MATLAB Function: '<S4>/gap_selector'
   *  Product: '<S2>/tgap_x_v'
   *  Sum: '<S2>/d_des'
   *  Sum: '<S2>/e_d'
   *  Sum: '<S2>/e_r'
   */
  rtb_a_d_sum = (gap - (rtb_a_d_sum_tmp * hold + 5.0)) * 0.2 + (r - hold) * 0.6;

  /* RelationalOperator: '<S22>/Compare' incorporates:
   *  Constant: '<S22>/Constant'
   *  Inport: '<Root>/main_sw'
   */
  rtb_Compare_h = (Rte_IRead_acc_controller_v2_Step_main_sw_main_sw() > 0.5);

  /* RelationalOperator: '<S36>/Compare' incorporates:
   *  Constant: '<S24>/Constant'
   *  Constant: '<S36>/Constant'
   *  Inport: '<Root>/set_btn'
   *  RelationalOperator: '<S24>/Compare'
   */
  rtb_Compare_be = (Rte_IRead_acc_controller_v2_Step_set_btn_set_btn() > 0.5);

  /* RelationalOperator: '<S35>/Compare' incorporates:
   *  Constant: '<S23>/Constant'
   *  Constant: '<S35>/Constant'
   *  Inport: '<Root>/resume_btn'
   *  RelationalOperator: '<S23>/Compare'
   */
  rtb_Compare_f = (Rte_IRead_acc_controller_v2_Step_resume_btn_resume_btn() >
                   0.5);

  /* RelationalOperator: '<S32>/Compare' incorporates:
   *  Constant: '<S19>/Constant'
   *  Constant: '<S32>/Constant'
   *  Inport: '<Root>/cancel_btn'
   *  RelationalOperator: '<S19>/Compare'
   */
  rtb_Compare_lz = (Rte_IRead_acc_controller_v2_Step_cancel_btn_cancel_btn() >
                    0.5);

  /* RelationalOperator: '<S37>/Compare' incorporates:
   *  Constant: '<S25>/Constant'
   *  Constant: '<S37>/Constant'
   *  Inport: '<Root>/speed_up_btn'
   *  RelationalOperator: '<S25>/Compare'
   */
  rtb_Compare_e1 = (Rte_IRead_acc_controller_v2_Step_speed_up_btn_speed_up_btn()
                    > 0.5);

  /* RelationalOperator: '<S33>/Compare' incorporates:
   *  Constant: '<S20>/Constant'
   *  Constant: '<S33>/Constant'
   *  Inport: '<Root>/speed_down_btn'
   *  RelationalOperator: '<S20>/Compare'
   */
  rtb_Compare_g =
    (Rte_IRead_acc_controller_v2_Step_speed_down_btn_speed_down_btn() > 0.5);

  /* RelationalOperator: '<S18>/Compare' incorporates:
   *  Constant: '<S18>/Constant'
   *  Inport: '<Root>/brake_pedal'
   */
  rtb_Compare_aq = (Rte_IRead_acc_controller_v2_Step_brake_pedal_brake_pedal() >
                    0.5);

  /* RelationalOperator: '<S41>/Compare' incorporates:
   *  Constant: '<S41>/Constant'
   */
  rtb_Compare_gc = (hold >= 8.333333);

  /* MATLAB Function: '<S9>/plausibility' incorporates:
   *  Inport: '<Root>/meas_fresh'
   *  Inport: '<Root>/meas_new'
   *  Inport: '<Root>/target_valid'
   */
  memcpy(&st[0], &acc_controller_v2_ARID_DEF.st_fv[0], 9U * sizeof(float64));
  init = (acc_controller_v2_ARID_DEF.st_fv[4] > 0.5);
  ok_step = ((Rte_IRead_acc_controller_v2_Step_meas_fresh_meas_fresh() > 0.5) &&
             (hold >= 0.0) && (hold <= 70.0));
  st[8] = acc_controller_v2_ARID_DEF.st_fv[8] + 0.02;
  if (init) {
    ok_step = (ok_step && (fabs(hold - acc_controller_v2_ARID_DEF.st_fv[0]) <=
                (acc_controller_v2_ARID_DEF.st_fv[8] + 0.02) * 15.0));
  }

  fault = !init;
  if (ok_step || fault) {
    st[0] = hold;
    st[8] = 0.0;
  }

  if (ok_step) {
    st[3] = 0.0;
  } else {
    st[3] = fmin(acc_controller_v2_ARID_DEF.st_fv[3] + 1.0, 3.0);
  }

  st[6] = acc_controller_v2_ARID_DEF.st_fv[6] + 0.02;
  if ((Rte_IRead_acc_controller_v2_Step_meas_new_meas_new() > 0.5) || fault) {
    ok_step = true;
    rtb_Kv = Rte_IRead_acc_controller_v2_Step_target_valid_target_valid();
    if (rtb_Kv > 0.5) {
      ok_step = ((gap >= 0.0) && (gap <= 300.0) && (r >= -0.5) && (r <= 70.0));
      if (init && (acc_controller_v2_ARID_DEF.st_fv[2] > 0.5)) {
        ok_step = (ok_step && (fabs(gap - acc_controller_v2_ARID_DEF.st_fv[1]) <=
                    (acc_controller_v2_ARID_DEF.st_fv[6] + 0.02) * 80.0));
      }
    }

    if (ok_step) {
      st[5] = 0.0;
      st[1] = gap;
      st[2] = (rtb_Kv > 0.5);
      st[6] = 0.0;
    } else {
      st[5] = fmin(acc_controller_v2_ARID_DEF.st_fv[5] + 1.0, 3.0);
    }

    st[7] = ok_step;
  }

  fault = ((st[3] >= 3.0) || (st[5] >= 3.0));
  rtb_inputs_ok = !fault;
  st[4] = 1.0;
  memcpy(&acc_controller_v2_ARID_DEF.st_fv[0], &st[0], 9U * sizeof(float64));

  /* Logic: '<Root>/Fault_OR' incorporates:
   *  MATLAB Function: '<S9>/plausibility'
   *  UnitDelay: '<Root>/SM04_delay'
   */
  ok_step = (fault || acc_controller_v2_ARID_DEF.SM04_delay_DSTATE);

  /* Chart: '<Root>/ACC_StateMachine' incorporates:
   *  RelationalOperator: '<S27>/FixPt Relational Operator'
   *  RelationalOperator: '<S31>/FixPt Relational Operator'
   *  UnitDelay: '<Root>/Follow_delay'
   *  UnitDelay: '<S27>/Delay Input1'
   *  UnitDelay: '<S31>/Delay Input1'
   *
   * Block description for '<S27>/Delay Input1':
   *
   *  Store in Global RAM
   *
   * Block description for '<S31>/Delay Input1':
   *
   *  Store in Global RAM
   */
  if (acc_controller_v2_ARID_DEF.is_active_c7_acc_controller_v2 == 0U) {
    acc_controller_v2_ARID_DEF.is_active_c7_acc_controller_v2 = 1U;
    acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2 =
      acc_controller_v2_IN_OFF;
    i = 0;
    init = false;
  } else {
    guard1 = false;
    guard2 = false;
    guard3 = false;
    switch (acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2) {
     case acc_controller_v2_IN_ACTIVE:
      init = true;
      if (ok_step) {
        acc_controller_v2_ARID_DEF.trans_id = 8.0;
        guard2 = true;
      } else if (!rtb_Compare_h) {
        acc_controller_v2_ARID_DEF.trans_id = 7.0;
        guard2 = true;
      } else if (rtb_Compare_aq) {
        acc_controller_v2_ARID_DEF.trans_id = 5.0;
        guard3 = true;
      } else if ((sint32)rtb_Compare_lz > (sint32)
                 acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_jn) {
        acc_controller_v2_ARID_DEF.trans_id = 6.0;
        guard3 = true;
      } else {
        if ((sint32)rtb_Compare_e1 > (sint32)
            acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_m) {
          acc_controller_v2_ARID_DEF.v_set = fmin(fmax((floor
            (acc_controller_v2_ARID_DEF.v_set * 3.6 / 5.0 + 1.0E-6) * 5.0 + 5.0)
            / 3.6, 8.3333333333333339), 41.666666666666664);
        } else if ((sint32)rtb_Compare_g > (sint32)
                   acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_l) {
          acc_controller_v2_ARID_DEF.v_set = fmin(fmax((ceil
            (acc_controller_v2_ARID_DEF.v_set * 3.6 / 5.0 - 1.0E-6) * 5.0 - 5.0)
            / 3.6, 8.3333333333333339), 41.666666666666664);
        }

        acc_controller_v2_ARID_DEF.v_set_mem = acc_controller_v2_ARID_DEF.v_set;
        if (acc_controller_v2_ARID_DEF.is_ACTIVE ==
            acc_controller_v2_IN_FOLLOWING) {
          i = 3;
          if (!acc_controller_v2_ARID_DEF.Follow_delay_DSTATE) {
            acc_controller_v2_ARID_DEF.trans_id = 10.0;
            acc_controller_v2_ARID_DEF.is_ACTIVE = acc_controller_v2_IN_SPEED;
            i = 2;
          }
        } else {
          /* case IN_SPEED: */
          i = 2;
          if (acc_controller_v2_ARID_DEF.Follow_delay_DSTATE) {
            acc_controller_v2_ARID_DEF.trans_id = 9.0;
            acc_controller_v2_ARID_DEF.is_ACTIVE =
              acc_controller_v2_IN_FOLLOWING;
            i = 3;
          }
        }
      }
      break;

     case acc_controller_v2_IN_OFF:
      i = 0;
      init = false;
      if (rtb_Compare_h && (!ok_step)) {
        acc_controller_v2_ARID_DEF.trans_id = 1.0;
        acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2 =
          acc_controller_v2_IN_STANDBY;
        i = 1;
      }
      break;

     default:
      /* case IN_STANDBY: */
      i = 1;
      init = false;
      if ((!rtb_Compare_h) || ok_step) {
        acc_controller_v2_ARID_DEF.trans_id = 2.0;
        acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2 =
          acc_controller_v2_IN_OFF;
        i = 0;
      } else {
        fault = !rtb_Compare_aq;
        if (((sint32)rtb_Compare_be > (sint32)
             acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_e) && rtb_Compare_gc &&
            rtb_inputs_ok && fault) {
          acc_controller_v2_ARID_DEF.trans_id = 3.0;
          acc_controller_v2_ARID_DEF.v_set = fmin(fmax(rt_roundd(hold * 3.6) /
            3.6, 8.3333333333333339), 41.666666666666664);
          acc_controller_v2_ARID_DEF.v_set_mem =
            acc_controller_v2_ARID_DEF.v_set;
          guard1 = true;
        } else if (((sint32)rtb_Compare_f > (sint32)
                    acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_j) &&
                   (acc_controller_v2_ARID_DEF.v_set_mem > 0.0) &&
                   rtb_Compare_gc && rtb_inputs_ok && fault) {
          acc_controller_v2_ARID_DEF.trans_id = 4.0;
          acc_controller_v2_ARID_DEF.v_set =
            acc_controller_v2_ARID_DEF.v_set_mem;
          guard1 = true;
        }
      }
      break;
    }

    if (guard3) {
      acc_controller_v2_ARID_DEF.is_ACTIVE = acc_controll_IN_NO_ACTIVE_CHILD;
      acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2 =
        acc_controller_v2_IN_STANDBY;
      i = 1;
      init = false;
    }

    if (guard2) {
      acc_controller_v2_ARID_DEF.is_ACTIVE = acc_controll_IN_NO_ACTIVE_CHILD;
      acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2 =
        acc_controller_v2_IN_OFF;
      i = 0;
      init = false;
    }

    if (guard1) {
      acc_controller_v2_ARID_DEF.is_c7_acc_controller_v2 =
        acc_controller_v2_IN_ACTIVE;
      init = true;
      acc_controller_v2_ARID_DEF.is_ACTIVE = acc_controller_v2_IN_SPEED;
      i = 2;
    }
  }

  /* Gain: '<S2>/Kv' incorporates:
   *  Sum: '<S2>/e_v'
   */
  rtb_Kv = (acc_controller_v2_ARID_DEF.v_set - hold) * 0.4;

  /* Relay: '<S2>/range_hyst' incorporates:
   *  Gain: '<S2>/neg_d'
   */
  acc_controller_v2_ARID_DEF.range_hyst_Mode = ((-gap >= -150.0) || ((-gap >
    -160.0) && acc_controller_v2_ARID_DEF.range_hyst_Mode));

  /* Logic: '<S2>/in_range_and' incorporates:
   *  Constant: '<S14>/Constant'
   *  Constant: '<S15>/Constant'
   *  Inport: '<Root>/target_valid'
   *  RelationalOperator: '<S14>/Compare'
   *  RelationalOperator: '<S15>/Compare'
   *  Relay: '<S2>/range_hyst'
   */
  rtb_Compare_h = (((float64)acc_controller_v2_ARID_DEF.range_hyst_Mode > 0.5) &&
                   (Rte_IRead_acc_controller_v2_Step_target_valid_target_valid()
                    > 0.5));

  /* Switch: '<S2>/Sel' */
  if (rtb_Compare_h) {
    /* Switch: '<S2>/Sel' incorporates:
     *  MinMax: '<S2>/Min'
     */
    rtb_delta = fmin(rtb_Kv, rtb_a_d_sum);
  } else {
    /* Switch: '<S2>/Sel' */
    rtb_delta = rtb_Kv;
  }

  /* End of Switch: '<S2>/Sel' */

  /* Logic: '<S7>/not' */
  rtb_Compare_gc = !rtb_Compare_gc;

  /* Switch: '<S3>/vlow_sw' */
  if (rtb_Compare_gc) {
    /* Switch: '<S3>/vlow_sw' incorporates:
     *  Constant: '<S3>/zero'
     *  MinMax: '<S3>/no_accel'
     */
    rtb_delta = fmin(rtb_delta, 0.0);
  }

  /* End of Switch: '<S3>/vlow_sw' */

  /* Switch: '<S3>/accel_sw' incorporates:
   *  Constant: '<S17>/Constant'
   *  Inport: '<Root>/accel_pedal'
   *  RelationalOperator: '<S17>/Compare'
   */
  if (Rte_IRead_acc_controller_v2_Step_accel_pedal_accel_pedal() > 0.5) {
    /* Switch: '<S3>/accel_sw' incorporates:
     *  Constant: '<S3>/zero'
     *  MinMax: '<S3>/no_brake'
     */
    rtb_delta = fmax(rtb_delta, 0.0);
  }

  /* End of Switch: '<S3>/accel_sw' */

  /* Switch: '<S40>/Switch2' incorporates:
   *  Constant: '<S6>/a_max'
   *  RelationalOperator: '<S40>/LowerRelop1'
   */
  if (rtb_delta > 2.0) {
    /* Switch: '<S39>/Switch2' */
    rtb_delta = 2.0;
  } else {
    /* Lookup_n-D: '<S6>/a_min_of_v' */
    rtb_a_min_of_v = look1_binlcpw(hold, acc_controller_v2_ConstP.pooled2,
      acc_controller_v2_ConstP.a_min_of_v_tableData, 1U);

    /* Switch: '<S40>/Switch' incorporates:
     *  RelationalOperator: '<S40>/UpperRelop'
     */
    if (rtb_delta < rtb_a_min_of_v) {
      /* Switch: '<S39>/Switch2' */
      rtb_delta = rtb_a_min_of_v;
    }

    /* End of Switch: '<S40>/Switch' */
  }

  /* Switch: '<S6>/prev_sel' incorporates:
   *  UnitDelay: '<S6>/active_prev'
   */
  if (acc_controller_v2_ARID_DEF.active_prev_DSTATE) {
    /* DataTypeConversion: '<S5>/dbl_fault_out' incorporates:
     *  UnitDelay: '<S6>/y_prev'
     */
    rtb_a_min_of_v = acc_controller_v2_ARID_DEF.y_prev_DSTATE;
  } else {
    /* DataTypeConversion: '<S5>/dbl_fault_out' incorporates:
     *  UnitDelay: '<Root>/Out_delay'
     */
    rtb_a_min_of_v = acc_controller_v2_ARID_DEF.Out_delay_DSTATE;
  }

  /* End of Switch: '<S6>/prev_sel' */

  /* Sum: '<S6>/delta' */
  rtb_delta -= rtb_a_min_of_v;

  /* Gain: '<S6>/step' incorporates:
   *  Lookup_n-D: '<S6>/jerk_of_v'
   */
  rtb_step = 0.02 * look1_binlcpw(hold, acc_controller_v2_ConstP.pooled2,
    acc_controller_v2_ConstP.jerk_of_v_tableData, 1U);

  /* Switch: '<S39>/Switch2' incorporates:
   *  Gain: '<S6>/neg_step'
   *  RelationalOperator: '<S39>/LowerRelop1'
   *  RelationalOperator: '<S39>/UpperRelop'
   *  Switch: '<S39>/Switch'
   */
  if (rtb_delta > rtb_step) {
    /* Switch: '<S39>/Switch2' */
    rtb_delta = rtb_step;
  } else if (rtb_delta < -rtb_step) {
    /* Switch: '<S39>/Switch' incorporates:
     *  Gain: '<S6>/neg_step'
     *  Switch: '<S39>/Switch2'
     */
    rtb_delta = -rtb_step;
  }

  /* End of Switch: '<S39>/Switch2' */

  /* Sum: '<S6>/y' incorporates:
   *  UnitDelay: '<S6>/y_prev'
   */
  acc_controller_v2_ARID_DEF.y_prev_DSTATE = rtb_a_min_of_v + rtb_delta;

  /* MATLAB Function: '<S11>/degradation' incorporates:
   *  MATLAB Function: '<S10>/limiter'
   *  MATLAB Function: '<S13>/takeover'
   *  UnitDelay: '<S6>/y_prev'
   */
  step = fmin(fmax((hold - 5.0) / 15.0, 0.0), 1.0);
  if (init) {
    rtb_step = acc_controller_v2_ARID_DEF.y_prev_DSTATE;
  } else if (acc_controller_v2_ARID_DEF.st_f[0] > 0.0) {
    rtb_step = 0.0;
  } else {
    rtb_step = fmin(0.0, ((1.0 - step) * 5.0 + step * 2.5) * 0.02 +
                    acc_controller_v2_ARID_DEF.st_f[0]);
  }

  if (ok_step) {
    rtb_delta = 100.0;
  } else {
    rtb_delta = fmax(acc_controller_v2_ARID_DEF.st_f[1] - 1.0, 0.0);
  }

  acc_controller_v2_ARID_DEF.st_f[0] = rtb_step;
  acc_controller_v2_ARID_DEF.st_f[1] = rtb_delta;

  /* MATLAB Function: '<S10>/limiter' incorporates:
   *  MATLAB Function: '<S11>/degradation'
   *  MATLAB Function: '<S13>/takeover'
   */
  v_rel = (1.0 - step) * 5.0;
  rtb_a_min_of_v = -(step * 3.5 + v_rel);
  acc_controller_v2_ARID_DEF.Out_delay_DSTATE = fmin(fmax(rtb_step,
    rtb_a_min_of_v), 2.0);
  if ((acc_controller_v2_ARID_DEF.Out_delay_DSTATE < 0.0) ||
      (acc_controller_v2_ARID_DEF.a_prev < 0.0)) {
    step = (step * 2.5 + v_rel) * 0.02;
    acc_controller_v2_ARID_DEF.Out_delay_DSTATE = fmin(fmax
      (acc_controller_v2_ARID_DEF.Out_delay_DSTATE,
       acc_controller_v2_ARID_DEF.a_prev - step),
      acc_controller_v2_ARID_DEF.a_prev + step);
  }

  acc_controller_v2_ARID_DEF.a_prev =
    acc_controller_v2_ARID_DEF.Out_delay_DSTATE;

  /* Outport: '<Root>/a_req' incorporates:
   *  UnitDelay: '<Root>/Out_delay'
   */
  Rte_IWrite_acc_controller_v2_Step_a_req_a_req
    (acc_controller_v2_ARID_DEF.Out_delay_DSTATE);

  /* Outport: '<Root>/brake_light' incorporates:
   *  Constant: '<S38>/Constant'
   *  DataTypeConversion: '<S5>/dbl_brake_light'
   *  RelationalOperator: '<S38>/Compare'
   *  UnitDelay: '<Root>/Out_delay'
   */
  Rte_IWrite_acc_controller_v2_Step_brake_light_brake_light
    (acc_controller_v2_ARID_DEF.Out_delay_DSTATE < 0.0);

  /* Outport: '<Root>/sm02_limited' incorporates:
   *  DataTypeConversion: '<S5>/dbl_sm02_limited_out'
   *  MATLAB Function: '<S10>/limiter'
   *  MATLAB Function: '<S11>/degradation'
   */
  Rte_IWrite_acc_controller_v2_Step_sm02_limited_sm02_limited(fabs
    (acc_controller_v2_ARID_DEF.Out_delay_DSTATE - rtb_step) > 1.0E-6);

  /* MATLAB Function: '<S12>/monitor' incorporates:
   *  UnitDelay: '<Root>/Out_delay'
   *  UnitDelay: '<Root>/SM04_delay'
   */
  for (i_0 = 0; i_0 < 16; i_0++) {
    allowed[i_0] = false;
  }

  allowed[4] = true;
  allowed[1] = true;
  allowed[9] = true;
  allowed[6] = true;
  allowed[7] = true;
  allowed[2] = true;
  allowed[3] = true;
  allowed[14] = true;
  allowed[11] = true;
  fault = false;
  if ((acc_controller_v2_ARID_DEF.st_e[1] > 0.5) && (i !=
       acc_controller_v2_ARID_DEF.st_e[0])) {
    fault = !allowed[((sint32)(acc_controller_v2_ARID_DEF.st_e[0] + 1.0) + (i <<
      2)) - 1];
  }

  acc_controller_v2_ARID_DEF.SM04_delay_DSTATE = (((!fault) && (i <= 1) &&
    (acc_controller_v2_ARID_DEF.Out_delay_DSTATE > 1.0E-6)) || fault);
  acc_controller_v2_ARID_DEF.st_e[0] = i;
  acc_controller_v2_ARID_DEF.st_e[1] = 1.0;

  /* End of MATLAB Function: '<S12>/monitor' */

  /* MATLAB Function: '<S13>/takeover' */
  if (acc_controller_v2_ARID_DEF.st[3] > 0.5) {
    rtb_step = ((r - acc_controller_v2_ARID_DEF.st[1]) / 0.02 -
                acc_controller_v2_ARID_DEF.st[2]) * 0.090909090909090912 +
      acc_controller_v2_ARID_DEF.st[2];
  } else {
    rtb_step = 0.0;
  }

  gap = fmax(gap - 5.0, 0.5);
  step = 0.0;
  if (rtb_Compare_h) {
    v_rel = hold - r;
    if (v_rel > 0.0) {
      step = v_rel * v_rel / (2.0 * gap);
    }

    if (rtb_step < -0.5) {
      step = fmax(step, hold * hold / ((r * r / (2.0 * fabs(rtb_step)) + gap) *
        2.0));
    }
  }

  if (init) {
    if (rtb_Compare_h && (step > fabs(rtb_a_min_of_v) * 0.9)) {
      rtb_Compare_gc = true;
    }
  } else {
    rtb_Compare_gc = false;
  }

  if (rtb_Compare_gc) {
    hold = 50.0;
  } else {
    hold = fmax(acc_controller_v2_ARID_DEF.st[0] - 1.0, 0.0);
  }

  acc_controller_v2_ARID_DEF.st[0] = hold;
  acc_controller_v2_ARID_DEF.st[1] = r;
  acc_controller_v2_ARID_DEF.st[2] = rtb_step;
  acc_controller_v2_ARID_DEF.st[3] = 1.0;

  /* Outport: '<Root>/takeover_req' incorporates:
   *  DataTypeConversion: '<S5>/dbl_takeover_req'
   *  Logic: '<S5>/tor_or'
   *  MATLAB Function: '<S11>/degradation'
   *  MATLAB Function: '<S13>/takeover'
   */
  Rte_IWrite_acc_controller_v2_Step_takeover_req_takeover_req(rtb_Compare_gc ||
    (hold > 0.0) || (rtb_delta > 0.0));

  /* Outport: '<Root>/target_disp' incorporates:
   *  DataTypeConversion: '<S5>/dbl_target_disp'
   *  Logic: '<S5>/target_and'
   */
  Rte_IWrite_acc_controller_v2_Step_target_disp_target_disp(init &&
    rtb_Compare_h);

  /* DataTypeConversion: '<S5>/dbl_fault_out' incorporates:
   *  Sum: '<S8>/e'
   */
  rtb_a_min_of_v = rtb_Kv - rtb_a_d_sum;

  /* Relay: '<S8>/hyst' */
  acc_controller_v2_ARID_DEF.hyst_Mode = ((rtb_a_min_of_v >= 0.2) ||
    ((rtb_a_min_of_v > -0.2) && acc_controller_v2_ARID_DEF.hyst_Mode));

  /* Logic: '<S8>/and' incorporates:
   *  Constant: '<S42>/Constant'
   *  RelationalOperator: '<S42>/Compare'
   *  Relay: '<S8>/hyst'
   *  UnitDelay: '<Root>/Follow_delay'
   */
  acc_controller_v2_ARID_DEF.Follow_delay_DSTATE = (((float64)
    acc_controller_v2_ARID_DEF.hyst_Mode > 0.5) && rtb_Compare_h);

  /* Outport: '<Root>/acc_state' */
  Rte_IWrite_acc_controller_v2_Step_acc_state_acc_state(i);

  /* Outport: '<Root>/v_set_disp' */
  Rte_IWrite_acc_controller_v2_Step_v_set_disp_v_set_disp
    (acc_controller_v2_ARID_DEF.v_set);

  /* Outport: '<Root>/trans_id' */
  Rte_IWrite_acc_controller_v2_Step_trans_id_trans_id
    (acc_controller_v2_ARID_DEF.trans_id);

  /* Outport: '<Root>/fault' incorporates:
   *  DataTypeConversion: '<S5>/dbl_fault_out'
   */
  Rte_IWrite_acc_controller_v2_Step_fault_fault(ok_step);

  /* Outport: '<Root>/t_gap_disp' */
  Rte_IWrite_acc_controller_v2_Step_t_gap_disp_t_gap_disp(rtb_a_d_sum_tmp);

  /* Update for UnitDelay: '<S28>/Delay Input1'
   *
   * Block description for '<S28>/Delay Input1':
   *
   *  Store in Global RAM
   */
  acc_controller_v2_ARID_DEF.DelayInput1_DSTATE = rtb_Compare_mv;

  /* Update for UnitDelay: '<S30>/Delay Input1'
   *
   * Block description for '<S30>/Delay Input1':
   *
   *  Store in Global RAM
   */
  acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_e = rtb_Compare_be;

  /* Update for UnitDelay: '<S29>/Delay Input1'
   *
   * Block description for '<S29>/Delay Input1':
   *
   *  Store in Global RAM
   */
  acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_j = rtb_Compare_f;

  /* Update for UnitDelay: '<S26>/Delay Input1'
   *
   * Block description for '<S26>/Delay Input1':
   *
   *  Store in Global RAM
   */
  acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_jn = rtb_Compare_lz;

  /* Update for UnitDelay: '<S31>/Delay Input1'
   *
   * Block description for '<S31>/Delay Input1':
   *
   *  Store in Global RAM
   */
  acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_m = rtb_Compare_e1;

  /* Update for UnitDelay: '<S27>/Delay Input1'
   *
   * Block description for '<S27>/Delay Input1':
   *
   *  Store in Global RAM
   */
  acc_controller_v2_ARID_DEF.DelayInput1_DSTATE_l = rtb_Compare_g;

  /* Update for UnitDelay: '<S6>/active_prev' */
  acc_controller_v2_ARID_DEF.active_prev_DSTATE = init;
}

/* Model initialize function */
void acc_controller_v2_Init(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
