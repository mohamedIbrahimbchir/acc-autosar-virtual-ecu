/*
 * File: LongCmd_SWC.c
 *
 * Code generated for Simulink model 'LongCmd_SWC'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 9.9 (R2023a) 19-Nov-2022
 * C/C++ source code generated on : Thu Nov 19 17:40:36 2026
 *
 * Target selection: autosar.tlc
 * Embedded hardware selection: Intel->x86-64 (Windows64)
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#include "LongCmd_SWC.h"
#include <math.h>
#include "rtwtypes.h"

/* Model step function */
void LongCmd_Step(void)
{
  float64 tmp;

  /* Saturate: '<Root>/PositivePart' incorporates:
   *  Inport: '<Root>/AccelRequest'
   *  Saturate: '<Root>/NegativePart'
   */
  tmp = Rte_IRead_Step_AccelRequest_AccelRequest();

  /* Outport: '<Root>/EngineTorqueReq' incorporates:
   *  Gain: '<Root>/Torque_m_a_r'
   *  Inport: '<Root>/AccelRequest'
   *  Saturate: '<Root>/PositivePart'
   */
  Rte_IWrite_Step_EngineTorqueReq_EngineTorqueReq(511.5 * fmax(tmp, 0.0));

  /* Outport: '<Root>/BrakeDecelReq' incorporates:
   *  Gain: '<Root>/Decel_minus_a'
   *  Saturate: '<Root>/NegativePart'
   */
  Rte_IWrite_Step_BrakeDecelReq_BrakeDecelReq(-fmin(tmp, 0.0));
}

/* Model initialize function */
void LongCmd_Init(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
