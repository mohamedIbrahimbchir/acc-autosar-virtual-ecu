/*
 * File: AccCtrl_SWC.h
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

#ifndef RTW_HEADER_AccCtrl_SWC_h_
#define RTW_HEADER_AccCtrl_SWC_h_
#ifndef AccCtrl_SWC_COMMON_INCLUDES_
#define AccCtrl_SWC_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "Rte_AccCtrl_SWC.h"
#endif                                 /* AccCtrl_SWC_COMMON_INCLUDES_ */

#include "AccCtrl_SWC_types.h"

/* PublicStructure Variables for Internal Data, for system '<Root>' */
typedef struct {
  float64 PrevY;                       /* '<S3>/JerkLimiter' */
  uint8 is_active_c3_AccCtrl_SWC;      /* '<Root>/ModeLogic' */
  uint8 is_c3_AccCtrl_SWC;             /* '<Root>/ModeLogic' */
  boolean armed;                       /* '<Root>/ModeLogic' */
} ARID_DEF_AccCtrl_SWC_T;

/* PublicStructure Variables for Internal Data */
extern ARID_DEF_AccCtrl_SWC_T AccCtrl_SWC_ARID_DEF;/* '<S3>/JerkLimiter' */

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
 * '<Root>' : 'AccCtrl_SWC'
 * '<S1>'   : 'AccCtrl_SWC/ControlLaw'
 * '<S2>'   : 'AccCtrl_SWC/ModeLogic'
 * '<S3>'   : 'AccCtrl_SWC/RequestShaping'
 * '<S4>'   : 'AccCtrl_SWC/ControlLaw/DistanceControl'
 * '<S5>'   : 'AccCtrl_SWC/ControlLaw/SpeedControl'
 * '<S6>'   : 'AccCtrl_SWC/RequestShaping/IsActive'
 */
#endif                                 /* RTW_HEADER_AccCtrl_SWC_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
