/*
 * File: AccCtrl_SWC.c
 *
 * Code generated for Simulink model 'AccCtrl_SWC'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 9.9 (R2023a) 19-Nov-2022
 * C/C++ source code generated on : Thu Nov 19 17:40:28 2026
 *
 * Target selection: autosar.tlc
 * Embedded hardware selection: Intel->x86-64 (Windows64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "AccCtrl_SWC.h"
#include "rtwtypes.h"
#include <math.h>

/* Named constants for Chart: '<Root>/ModeLogic' */
#define AccCtrl_SWC_IN_ACTIVE          ((uint8)1U)
#define AccCtrl_SWC_IN_OFF             ((uint8)2U)
#define AccCtrl_SWC_IN_STANDBY         ((uint8)3U)

/* PublicStructure Variables for Internal Data */
ARID_DEF_AccCtrl_SWC_T AccCtrl_SWC_ARID_DEF;/* '<S3>/JerkLimiter' */

/* Model step function */
void AccCtrl_Step(void)
{
  float64 rateLimiterRate;
  float64 rtb_AccelRaw;
  uint8 rtb_AccState;
  boolean rtb_Compare;

  /* Chart: '<Root>/ModeLogic' incorporates:
   *  Inport: '<Root>/AccSwitch'
   *  Inport: '<Root>/BrakePedal'
   *  Inport: '<Root>/EgoSpeed'
   */
  if (AccCtrl_SWC_ARID_DEF.is_active_c3_AccCtrl_SWC == 0U) {
    AccCtrl_SWC_ARID_DEF.is_active_c3_AccCtrl_SWC = 1U;
    AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC = AccCtrl_SWC_IN_OFF;
    rtb_AccState = 0U;
  } else {
    switch (AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC) {
     case AccCtrl_SWC_IN_ACTIVE:
      rtb_AccState = 2U;
      if (!Rte_IRead_Step_AccSwitch_AccSwitch()) {
        AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC = AccCtrl_SWC_IN_OFF;
        rtb_AccState = 0U;
      } else if (Rte_IRead_Step_BrakePedal_BrakePedal()) {
        AccCtrl_SWC_ARID_DEF.armed = false;
        AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC = AccCtrl_SWC_IN_STANDBY;
        rtb_AccState = 1U;
      }
      break;

     case AccCtrl_SWC_IN_OFF:
      rtb_AccState = 0U;
      if (Rte_IRead_Step_AccSwitch_AccSwitch()) {
        AccCtrl_SWC_ARID_DEF.armed = true;
        AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC = AccCtrl_SWC_IN_STANDBY;
        rtb_AccState = 1U;
      }
      break;

     default:
      /* case IN_STANDBY: */
      rtb_AccState = 1U;
      if (!Rte_IRead_Step_AccSwitch_AccSwitch()) {
        AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC = AccCtrl_SWC_IN_OFF;
        rtb_AccState = 0U;
      } else if (AccCtrl_SWC_ARID_DEF.armed && (Rte_IRead_Step_EgoSpeed_EgoSpeed
                  () > 8.3) && (!Rte_IRead_Step_BrakePedal_BrakePedal())) {
        AccCtrl_SWC_ARID_DEF.is_c3_AccCtrl_SWC = AccCtrl_SWC_IN_ACTIVE;
        rtb_AccState = 2U;
      }
      break;
    }
  }

  /* End of Chart: '<Root>/ModeLogic' */

  /* RelationalOperator: '<S6>/Compare' incorporates:
   *  Constant: '<S6>/Constant'
   */
  rtb_Compare = (rtb_AccState == 2);

  /* Switch: '<S3>/GateIn' */
  if (rtb_Compare) {
    /* Switch: '<S1>/TargetSelect' incorporates:
     *  Inport: '<Root>/TargetValid'
     */
    if (Rte_IRead_Step_TargetValid_TargetValid()) {
      /* Fcn: '<S4>/DesiredDistance' incorporates:
       *  Inport: '<Root>/EgoSpeed'
       *  Sum: '<S5>/SpeedError'
       */
      rtb_AccelRaw = Rte_IRead_Step_EgoSpeed_EgoSpeed();

      /* Switch: '<S1>/TargetSelect' incorporates:
       *  Fcn: '<S4>/DesiredDistance'
       *  Gain: '<S4>/Kd'
       *  Gain: '<S4>/Kr'
       *  Gain: '<S5>/Kv'
       *  Inport: '<Root>/Distance'
       *  Inport: '<Root>/EgoSpeed'
       *  Inport: '<Root>/LeadSpeed'
       *  Inport: '<Root>/SetSpeed'
       *  MinMax: '<S1>/MinSpeedDistance'
       *  Sum: '<S4>/GapError'
       *  Sum: '<S4>/RelSpeed'
       *  Sum: '<S4>/Sum_a_d'
       *  Sum: '<S5>/SpeedError'
       */
      rtb_AccelRaw = fmin((Rte_IRead_Step_SetSpeed_SetSpeed() - rtb_AccelRaw) *
                          0.4, (Rte_IRead_Step_Distance_Distance() - (1.8 *
        rtb_AccelRaw + 5.0)) * 0.2 + (Rte_IRead_Step_LeadSpeed_LeadSpeed() -
        rtb_AccelRaw) * 0.6);
    } else {
      /* Switch: '<S1>/TargetSelect' incorporates:
       *  Gain: '<S5>/Kv'
       *  Inport: '<Root>/EgoSpeed'
       *  Inport: '<Root>/SetSpeed'
       *  Sum: '<S5>/SpeedError'
       */
      rtb_AccelRaw = (Rte_IRead_Step_SetSpeed_SetSpeed() -
                      Rte_IRead_Step_EgoSpeed_EgoSpeed()) * 0.4;
    }

    /* End of Switch: '<S1>/TargetSelect' */

    /* Saturate: '<S3>/AccelLimits' */
    if (rtb_AccelRaw > 2.0) {
      /* Switch: '<S3>/GateOut' */
      rtb_AccelRaw = 2.0;
    } else if (rtb_AccelRaw < -3.5) {
      /* Switch: '<S3>/GateOut' */
      rtb_AccelRaw = -3.5;
    }

    /* End of Saturate: '<S3>/AccelLimits' */
  } else {
    /* Switch: '<S3>/GateOut' incorporates:
     *  Constant: '<S3>/Zero'
     */
    rtb_AccelRaw = 0.0;
  }

  /* End of Switch: '<S3>/GateIn' */

  /* RateLimiter: '<S3>/JerkLimiter' */
  rateLimiterRate = rtb_AccelRaw - AccCtrl_SWC_ARID_DEF.PrevY;
  if (rateLimiterRate > 0.05) {
    /* Switch: '<S3>/GateOut' */
    rtb_AccelRaw = AccCtrl_SWC_ARID_DEF.PrevY + 0.05;
  } else if (rateLimiterRate < -0.05) {
    /* Switch: '<S3>/GateOut' */
    rtb_AccelRaw = AccCtrl_SWC_ARID_DEF.PrevY - 0.05;
  }

  AccCtrl_SWC_ARID_DEF.PrevY = rtb_AccelRaw;

  /* End of RateLimiter: '<S3>/JerkLimiter' */

  /* Switch: '<S3>/GateOut' incorporates:
   *  Constant: '<S3>/Zero'
   */
  if (!rtb_Compare) {
    rtb_AccelRaw = 0.0;
  }

  /* Outport: '<Root>/AccelRequest' incorporates:
   *  Switch: '<S3>/GateOut'
   */
  Rte_IWrite_Step_AccelRequest_AccelRequest(rtb_AccelRaw);

  /* Outport: '<Root>/AccState' */
  Rte_IWrite_Step_AccState_AccState(rtb_AccState);
}

/* Model initialize function */
void AccCtrl_Init(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
