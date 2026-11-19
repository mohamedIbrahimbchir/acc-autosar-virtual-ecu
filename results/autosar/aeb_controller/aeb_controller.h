/*
 * File: aeb_controller.h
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

#ifndef RTW_HEADER_aeb_controller_h_
#define RTW_HEADER_aeb_controller_h_
#ifndef aeb_controller_COMMON_INCLUDES_
#define aeb_controller_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "Rte_aeb_controller.h"
#endif                                 /* aeb_controller_COMMON_INCLUDES_ */

#include "aeb_controller_types.h"

/* PublicStructure Variables for Internal Data, for system '<Root>' */
typedef struct {
  float64 st[6];                       /* '<S7>/threat' */
  float64 st_b[6];                     /* '<S5>/check' */
  float64 st_p[3];                     /* '<S3>/deact' */
  float64 trans_id;                    /* '<Root>/AEB_StateMachine' */
  float64 t_fcw;                       /* '<Root>/AEB_StateMachine' */
  uint8 is_active_c5_aeb_controller;   /* '<Root>/AEB_StateMachine' */
  uint8 is_c5_aeb_controller;          /* '<Root>/AEB_StateMachine' */
  uint8 is_OPERATIONAL;                /* '<Root>/AEB_StateMachine' */
  uint8 is_BRAKING;                    /* '<Root>/AEB_StateMachine' */
  boolean failure_warn;                /* '<Root>/AEB_StateMachine' */
  boolean deact_warn;                  /* '<Root>/AEB_StateMachine' */
  boolean hyst_Mode;                   /* '<S6>/hyst' */
} ARID_DEF_aeb_controller_T;

/* PublicStructure Variables for Internal Data */
extern ARID_DEF_aeb_controller_T aeb_controller_ARID_DEF;/* '<S7>/threat' */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'aeb_controller'
 * '<S1>'   : 'aeb_controller/AEB_StateMachine'
 * '<S2>'   : 'aeb_controller/Brake_Demand'
 * '<S3>'   : 'aeb_controller/Deactivation'
 * '<S4>'   : 'aeb_controller/Driver_Interrupt'
 * '<S5>'   : 'aeb_controller/Input_Check'
 * '<S6>'   : 'aeb_controller/Speed_Range'
 * '<S7>'   : 'aeb_controller/Threat_Assessment'
 * '<S8>'   : 'aeb_controller/Warning_Outputs'
 * '<S9>'   : 'aeb_controller/Brake_Demand/demand'
 * '<S10>'  : 'aeb_controller/Deactivation/deact'
 * '<S11>'  : 'aeb_controller/Driver_Interrupt/indicator_on'
 * '<S12>'  : 'aeb_controller/Driver_Interrupt/kickdown'
 * '<S13>'  : 'aeb_controller/Input_Check/check'
 * '<S14>'  : 'aeb_controller/Speed_Range/is_on'
 * '<S15>'  : 'aeb_controller/Threat_Assessment/threat'
 */
#endif                                 /* RTW_HEADER_aeb_controller_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
