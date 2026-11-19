/*
 * File: RadarProc_SWC.c
 *
 * Code generated for Simulink model 'RadarProc_SWC'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 9.9 (R2023a) 19-Nov-2022
 * C/C++ source code generated on : Thu Nov 19 17:40:16 2026
 *
 * Target selection: autosar.tlc
 * Embedded hardware selection: Intel->x86-64 (Windows64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "RadarProc_SWC.h"
#include "rtwtypes.h"

/* Model step function */
void RadarProc_Step(void)
{
  float64 rtb_LeadSpeed;
  float64 rtb_LeadSpeed_tmp;
  float64 tmp;

  /* Sum: '<Root>/LeadSpeedCalc' incorporates:
   *  Inport: '<Root>/WheelSpeed'
   *  Outport: '<Root>/EgoSpeed'
   *  RelationalOperator: '<S3>/Lower Test'
   *  RelationalOperator: '<S3>/Upper Test'
   */
  rtb_LeadSpeed_tmp = Rte_IRead_Step_WheelSpeed_WheelSpeed();

  /* Sum: '<Root>/LeadSpeedCalc' incorporates:
   *  Inport: '<Root>/RadarRelSpeed'
   *  Inport: '<Root>/WheelSpeed'
   */
  rtb_LeadSpeed = rtb_LeadSpeed_tmp + Rte_IRead_Step_RadarRelSpeed_RadarRelSpeed
    ();

  /* RelationalOperator: '<S2>/Lower Test' incorporates:
   *  Inport: '<Root>/RadarDistance'
   *  Outport: '<Root>/Distance'
   *  RelationalOperator: '<S2>/Upper Test'
   */
  tmp = Rte_IRead_Step_RadarDistance_RadarDistance();

  /* Outport: '<Root>/TargetValid' incorporates:
   *  Constant: '<S2>/Lower Limit'
   *  Constant: '<S2>/Upper Limit'
   *  Constant: '<S3>/Lower Limit'
   *  Constant: '<S3>/Upper Limit'
   *  Constant: '<S4>/Lower Limit'
   *  Constant: '<S4>/Upper Limit'
   *  Inport: '<Root>/RadarDistance'
   *  Inport: '<Root>/RadarValid'
   *  Logic: '<Root>/TargetValidity'
   *  Logic: '<S1>/AllChecksOK'
   *  Logic: '<S2>/AND'
   *  Logic: '<S3>/AND'
   *  Logic: '<S4>/AND'
   *  RelationalOperator: '<S2>/Lower Test'
   *  RelationalOperator: '<S2>/Upper Test'
   *  RelationalOperator: '<S3>/Lower Test'
   *  RelationalOperator: '<S3>/Upper Test'
   *  RelationalOperator: '<S4>/Lower Test'
   *  RelationalOperator: '<S4>/Upper Test'
   */
  Rte_IWrite_Step_TargetValid_TargetValid(Rte_IRead_Step_RadarValid_RadarValid()
    && ((tmp >= 0.2) && (tmp <= 250.0) && ((rtb_LeadSpeed_tmp >= 0.0) &&
    (rtb_LeadSpeed_tmp <= 70.0)) && ((rtb_LeadSpeed >= 0.0) && (rtb_LeadSpeed <=
    70.0))));

  /* Outport: '<Root>/LeadSpeed' */
  Rte_IWrite_Step_LeadSpeed_LeadSpeed(rtb_LeadSpeed);

  /* Outport: '<Root>/Distance' */
  Rte_IWrite_Step_Distance_Distance(tmp);

  /* Outport: '<Root>/EgoSpeed' */
  Rte_IWrite_Step_EgoSpeed_EgoSpeed(rtb_LeadSpeed_tmp);
}

/* Model initialize function */
void RadarProc_Init(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
