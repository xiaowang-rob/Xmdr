/* 此文件由 protocol/gen_protocol.py 自动生成，请勿手动修改 */
#ifndef PROTO_GROUPS_H
#define PROTO_GROUPS_H

#define PARAM_PROBE_CHANGED(a,b) ((a)->sl_hfi_volt != (b)->sl_hfi_volt || (a)->sl_pol_volt != (b)->sl_pol_volt || (a)->sl_hfi_bw != (b)->sl_hfi_bw)
#define PARAM_PROFILE_CHANGED(a,b) ((a)->profile_0 != (b)->profile_0 || (a)->profile_1 != (b)->profile_1 || (a)->profile_2 != (b)->profile_2)
#define PARAM_PLANT_CHANGED(a,b) ((a)->motor_rs != (b)->motor_rs || (a)->motor_ld != (b)->motor_ld || (a)->motor_lq != (b)->motor_lq)
#define PARAM_BANDWIDTH_CHANGED(a,b) ((a)->clbw_coef != (b)->clbw_coef || (a)->dclbw != (b)->dclbw || (a)->qclbw != (b)->qclbw)
#define PARAM_ENCODER_CHANGED(a,b) ((a)->rotor_enc != (b)->rotor_enc)
#define PARAM_COORDINATES_CHANGED(a,b) ((a)->motor_polepairs != (b)->motor_polepairs || (a)->theta_offset != (b)->theta_offset || (a)->positive_dir != (b)->positive_dir || (a)->sensorless != (b)->sensorless || (a)->sincos_ratio != (b)->sincos_ratio)
#define PARAM_ELLIPSE_CHANGED(a,b) ((a)->sin_amp != (b)->sin_amp || (a)->cos_amp != (b)->cos_amp || (a)->sin_offset != (b)->sin_offset || (a)->cos_offset != (b)->cos_offset || (a)->sincos_cross != (b)->sincos_cross)
#define PARAM_PROTECTION_CHANGED(a,b) ((a)->motor_rated_current != (b)->motor_rated_current || (a)->motor_max_current != (b)->motor_max_current || (a)->undervoltage_threshold != (b)->undervoltage_threshold || (a)->overvoltage_threshold != (b)->overvoltage_threshold || (a)->overtemp_threshold != (b)->overtemp_threshold)
#define PARAM_RESTART_CHANGED(a,b) ((a)->can_rate != (b)->can_rate || (a)->can_id != (b)->can_id)
#define PARAM_LIVE_REPLY_CHANGED(a,b) ((a)->can_mode != (b)->can_mode)
#define PARAM_RESERVED_CHANGED(a,b) ((a)->abi_count != (b)->abi_count || (a)->abi_filter != (b)->abi_filter || (a)->abi_index != (b)->abi_index || (a)->abs_pos_enc != (b)->abs_pos_enc)
#define PARAM_INTERNAL(id) ((id) == PARAM_MOTOR_TYPE || (id) == PARAM_MOTOR_KV || (id) == PARAM_CFALPHA || (id) == PARAM_FWLKP || (id) == PARAM_FWLKI || (id) == PARAM_BOOST_FULL_SPEED || (id) == PARAM_BOOST_EXIT_SPEED)
#define PARAM_DERIVED(id) ((id) == PARAM_DCLKP || (id) == PARAM_DCLKI || (id) == PARAM_QCLKP || (id) == PARAM_QCLKI)
#define PARAM_CALIBRATION(id) ((id) == PARAM_MOTOR_RU || (id) == PARAM_MOTOR_RV || (id) == PARAM_MOTOR_RW || (id) == PARAM_MOTOR_J || (id) == PARAM_MOTOR_B || (id) == PARAM_SIN_AMP || (id) == PARAM_COS_AMP || (id) == PARAM_SIN_OFFSET || (id) == PARAM_COS_OFFSET || (id) == PARAM_SINCOS_CROSS || (id) == PARAM_SINCOS_RATIO || (id) == PARAM_SINCOS_FL || (id) == PARAM_SL_HFI_VOLT || (id) == PARAM_SL_POL_VOLT || (id) == PARAM_RIPPLE_ORDER1 || (id) == PARAM_RIPPLE_COS1 || (id) == PARAM_RIPPLE_SIN1 || (id) == PARAM_RIPPLE_ORDER2 || (id) == PARAM_RIPPLE_COS2 || (id) == PARAM_RIPPLE_SIN2)
#define PARAM_IDENTITY(id) ((id) == PARAM_PROFILE_0 || (id) == PARAM_PROFILE_1 || (id) == PARAM_PROFILE_2)
#define PARAM_DIAGNOSTIC(id) ((id) == PARAM_SL_VERIFIED)
#define PARAM_READ_ONLY(id) ((id) == PARAM_SL_VERIFIED)
#define OBS_REPLY_STATUS 0U
#define OBS_REPLY_RESULT 1U
#define OBS_REPLY_ROTOR_ENC 2U
#define OBS_REPLY_CONFIGURED_POLES 3U
#define OBS_REPLY_FITTED_POLES 4U
#define OBS_REPLY_SL_OK 5U
#define OBS_REPLY_SIZE 6U
#endif
