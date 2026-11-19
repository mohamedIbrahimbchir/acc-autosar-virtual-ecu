/*
 * File: acc_controller_v2_data.c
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

/* Constant parameters (default storage) */
const ConstP_acc_controller_v2_T acc_controller_v2_ConstP = {
  /* Expression: [-5 -3.5]
   * Referenced by: '<S6>/a_min_of_v'
   */
  { -5.0, -3.5 },

  /* Pooled Parameter (Expression: [5 20])
   * Referenced by:
   *   '<S6>/a_min_of_v'
   *   '<S6>/jerk_of_v'
   */
  { 5.0, 20.0 },

  /* Expression: [5 2.5]
   * Referenced by: '<S6>/jerk_of_v'
   */
  { 5.0, 2.5 }
};

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
