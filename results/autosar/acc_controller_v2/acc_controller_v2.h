/*
 * File: acc_controller_v2.h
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

#ifndef RTW_HEADER_acc_controller_v2_h_
#define RTW_HEADER_acc_controller_v2_h_
#ifndef acc_controller_v2_COMMON_INCLUDES_
#define acc_controller_v2_COMMON_INCLUDES_
#include "rtwtypes.h"
#include "Rte_acc_controller_v2.h"
#endif                                 /* acc_controller_v2_COMMON_INCLUDES_ */

#include "acc_controller_v2_types.h"

/* PublicStructure Variables for Internal Data, for system '<Root>' */
typedef struct {
  float64 st[4];                       /* '<S13>/takeover' */
  float64 st_e[2];                     /* '<S12>/monitor' */
  float64 st_f[2];                     /* '<S11>/degradation' */
  float64 st_fv[9];                    /* '<S9>/plausibility' */
  float64 v_set;                       /* '<Root>/ACC_StateMachine' */
  float64 trans_id;                    /* '<Root>/ACC_StateMachine' */
  float64 y_prev_DSTATE;               /* '<S6>/y_prev' */
  float64 Out_delay_DSTATE;            /* '<Root>/Out_delay' */
  float64 a_prev;                      /* '<S10>/limiter' */
  float64 st_j;                        /* '<S4>/gap_selector' */
  float64 v_set_mem;                   /* '<Root>/ACC_StateMachine' */
  uint8 is_active_c7_acc_controller_v2;/* '<Root>/ACC_StateMachine' */
  uint8 is_c7_acc_controller_v2;       /* '<Root>/ACC_StateMachine' */
  uint8 is_ACTIVE;                     /* '<Root>/ACC_StateMachine' */
  boolean DelayInput1_DSTATE;          /* '<S28>/Delay Input1' */
  boolean DelayInput1_DSTATE_e;        /* '<S30>/Delay Input1' */
  boolean DelayInput1_DSTATE_j;        /* '<S29>/Delay Input1' */
  boolean DelayInput1_DSTATE_jn;       /* '<S26>/Delay Input1' */
  boolean DelayInput1_DSTATE_m;        /* '<S31>/Delay Input1' */
  boolean DelayInput1_DSTATE_l;        /* '<S27>/Delay Input1' */
  boolean SM04_delay_DSTATE;           /* '<Root>/SM04_delay' */
  boolean Follow_delay_DSTATE;         /* '<Root>/Follow_delay' */
  boolean active_prev_DSTATE;          /* '<S6>/active_prev' */
  boolean range_hyst_Mode;             /* '<S2>/range_hyst' */
  boolean hyst_Mode;                   /* '<S8>/hyst' */
} ARID_DEF_acc_controller_v2_T;

/* Constant parameters (default storage) */
typedef struct {
  /* Expression: [-5 -3.5]
   * Referenced by: '<S6>/a_min_of_v'
   */
  float64 a_min_of_v_tableData[2];

  /* Pooled Parameter (Expression: [5 20])
   * Referenced by:
   *   '<S6>/a_min_of_v'
   *   '<S6>/jerk_of_v'
   */
  float64 pooled2[2];

  /* Expression: [5 2.5]
   * Referenced by: '<S6>/jerk_of_v'
   */
  float64 jerk_of_v_tableData[2];
} ConstP_acc_controller_v2_T;

/* PublicStructure Variables for Internal Data */
extern ARID_DEF_acc_controller_v2_T acc_controller_v2_ARID_DEF;/* '<S13>/takeover' */

/* Constant parameters (default storage) */
extern const ConstP_acc_controller_v2_T acc_controller_v2_ConstP;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S39>/Data Type Duplicate' : Unused code path elimination
 * Block '<S39>/Data Type Propagation' : Unused code path elimination
 * Block '<S40>/Data Type Duplicate' : Unused code path elimination
 * Block '<S40>/Data Type Propagation' : Unused code path elimination
 */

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
 * '<Root>' : 'acc_controller_v2'
 * '<S1>'   : 'acc_controller_v2/ACC_StateMachine'
 * '<S2>'   : 'acc_controller_v2/ControlLaw_Core'
 * '<S3>'   : 'acc_controller_v2/Driver_Overrides'
 * '<S4>'   : 'acc_controller_v2/HMI_Inputs'
 * '<S5>'   : 'acc_controller_v2/HMI_Outputs'
 * '<S6>'   : 'acc_controller_v2/ISO_Limits'
 * '<S7>'   : 'acc_controller_v2/LSRA_VLow'
 * '<S8>'   : 'acc_controller_v2/Mode_Hysteresis'
 * '<S9>'   : 'acc_controller_v2/SM01_InputPlausibility'
 * '<S10>'  : 'acc_controller_v2/SM02_OutputLimiter'
 * '<S11>'  : 'acc_controller_v2/SM03_Degradation'
 * '<S12>'  : 'acc_controller_v2/SM04_StateMonitor'
 * '<S13>'  : 'acc_controller_v2/Takeover_Request'
 * '<S14>'  : 'acc_controller_v2/ControlLaw_Core/range_true'
 * '<S15>'  : 'acc_controller_v2/ControlLaw_Core/tv_true'
 * '<S16>'  : 'acc_controller_v2/HMI_Inputs/gap_selector'
 * '<S17>'  : 'acc_controller_v2/HMI_Inputs/is_accel_pedal'
 * '<S18>'  : 'acc_controller_v2/HMI_Inputs/is_brake_pedal'
 * '<S19>'  : 'acc_controller_v2/HMI_Inputs/is_cancel_btn'
 * '<S20>'  : 'acc_controller_v2/HMI_Inputs/is_dn_btn'
 * '<S21>'  : 'acc_controller_v2/HMI_Inputs/is_gap_btn'
 * '<S22>'  : 'acc_controller_v2/HMI_Inputs/is_main_sw'
 * '<S23>'  : 'acc_controller_v2/HMI_Inputs/is_resume_btn'
 * '<S24>'  : 'acc_controller_v2/HMI_Inputs/is_set_btn'
 * '<S25>'  : 'acc_controller_v2/HMI_Inputs/is_up_btn'
 * '<S26>'  : 'acc_controller_v2/HMI_Inputs/rise_cancel_btn'
 * '<S27>'  : 'acc_controller_v2/HMI_Inputs/rise_dn_btn'
 * '<S28>'  : 'acc_controller_v2/HMI_Inputs/rise_gap_btn'
 * '<S29>'  : 'acc_controller_v2/HMI_Inputs/rise_resume_btn'
 * '<S30>'  : 'acc_controller_v2/HMI_Inputs/rise_set_btn'
 * '<S31>'  : 'acc_controller_v2/HMI_Inputs/rise_up_btn'
 * '<S32>'  : 'acc_controller_v2/HMI_Inputs/rise_cancel_btn/Positive'
 * '<S33>'  : 'acc_controller_v2/HMI_Inputs/rise_dn_btn/Positive'
 * '<S34>'  : 'acc_controller_v2/HMI_Inputs/rise_gap_btn/Positive'
 * '<S35>'  : 'acc_controller_v2/HMI_Inputs/rise_resume_btn/Positive'
 * '<S36>'  : 'acc_controller_v2/HMI_Inputs/rise_set_btn/Positive'
 * '<S37>'  : 'acc_controller_v2/HMI_Inputs/rise_up_btn/Positive'
 * '<S38>'  : 'acc_controller_v2/HMI_Outputs/braking'
 * '<S39>'  : 'acc_controller_v2/ISO_Limits/rate_clamp'
 * '<S40>'  : 'acc_controller_v2/ISO_Limits/sat'
 * '<S41>'  : 'acc_controller_v2/LSRA_VLow/ge_vlow'
 * '<S42>'  : 'acc_controller_v2/Mode_Hysteresis/is_on'
 * '<S43>'  : 'acc_controller_v2/SM01_InputPlausibility/plausibility'
 * '<S44>'  : 'acc_controller_v2/SM02_OutputLimiter/limiter'
 * '<S45>'  : 'acc_controller_v2/SM03_Degradation/degradation'
 * '<S46>'  : 'acc_controller_v2/SM04_StateMonitor/monitor'
 * '<S47>'  : 'acc_controller_v2/Takeover_Request/takeover'
 */
#endif                                 /* RTW_HEADER_acc_controller_v2_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
