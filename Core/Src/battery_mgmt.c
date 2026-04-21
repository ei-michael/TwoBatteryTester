/*
 * battery_mgmt.c
 *
 * Implements simple PWM profile helpers used by main.c. These functions
 * perform gentle proportional adjustments to the PWM compare value so the
 * measured current or voltage moves toward the requested target.
 */

#include "battery_mgmt.h"
#include "main.h"
#include "tim.h"
#include <stdint.h>

/* Use the globals defined in main.c */
extern volatile uint32_t current1;
extern volatile uint32_t voltage1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim14;

/* Map a PWM pin macro to a timer handle and channel. Returns 0 on failure. */
static TIM_HandleTypeDef* pwm_timer_from_pin(uint16_t pwm_pin, uint32_t *channel)
{
  if (channel == NULL) return NULL;
  /* BATT1_PWM_Pin -> TIM1_CH1 (PA8)
     BATT2_PWM_Pin -> TIM14_CH1 (PA7) */
  if (pwm_pin == BATT1_PWM_Pin)
  {
    *channel = TIM_CHANNEL_1;
    return &htim1;
  }
  else if (pwm_pin == BATT2_PWM_Pin)
  {
    *channel = TIM_CHANNEL_1;
    return &htim14;
  }

  return NULL;
}

/* Small helper: clamp 32-bit value to [0..max]
 */
static uint32_t clamp_u32(uint32_t v, uint32_t max)
{
  return (v > max) ? max : v;
}

/* Fast charge: try to bring current up to target_mA without overshoot.
 * Uses a proportional step based on the error. Called repeatedly from main loop.
 */
void Fast_Charge_PWM_Profile(uint16_t pwm_pin, uint32_t target_mA)
{
  uint32_t channel;
  TIM_HandleTypeDef *htim = pwm_timer_from_pin(pwm_pin, &channel);
  if (htim == NULL) return;

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);
  uint32_t cur_ccr = __HAL_TIM_GET_COMPARE(htim, channel);

  /* compute error (signed) in mA */
  int32_t error = (int32_t)target_mA - (int32_t)current1;

  /* proportional gain: scale error (mA) into CCR steps.
   * We assume ~1000mA corresponds to full scale; tune as needed.
   */
  int32_t step = (error * (int32_t)arr) / 2000; /* mild gain */

  /* limit step to reasonable fraction of ARR to avoid large jumps */
  int32_t maxStep = (int32_t)arr / 20; /* 5% */
  if (step > maxStep) step = maxStep;
  if (step < -maxStep) step = -maxStep;

  int32_t new_ccr = (int32_t)cur_ccr + step;
  if (new_ccr < 0) new_ccr = 0;
  if (new_ccr > (int32_t)arr) new_ccr = (int32_t)arr;

  __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)new_ccr);
}

/* Constant voltage profile: try to regulate measured voltage toward target_mV.
 * Simple proportional control that reduces PWM as voltage exceeds the target.
 */
void Constant_Voltage_PWM_Profile(uint16_t pwm_pin, uint32_t target_mV)
{
  uint32_t channel;
  TIM_HandleTypeDef *htim = pwm_timer_from_pin(pwm_pin, &channel);
  if (htim == NULL) return;

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);
  uint32_t cur_ccr = __HAL_TIM_GET_COMPARE(htim, channel);

  int32_t error = (int32_t)target_mV - (int32_t)voltage1; /* mV */
  /* If voltage is below target, increase duty; if above, reduce duty */
  int32_t step = (error * (int32_t)arr) / 10000; /* gentle gain */

  int32_t maxStep = (int32_t)arr / 50; /* 2% */
  if (step > maxStep) step = maxStep;
  if (step < -maxStep) step = -maxStep;

  int32_t new_ccr = (int32_t)cur_ccr + step;
  if (new_ccr < 0) new_ccr = 0;
  if (new_ccr > (int32_t)arr) new_ccr = (int32_t)arr;

  __HAL_TIM_SET_COMPARE(htim, channel, (uint32_t)new_ccr);
}

/* Float maintenance: when current is very low (near cutoff) reduce PWM to
 * avoid unnecessary current while keeping voltage near float_mV.
 */
void Maintain_Float_Voltage_PWM_Profile(uint16_t pwm_pin, uint32_t float_mV)
{
  uint32_t channel;
  TIM_HandleTypeDef *htim = pwm_timer_from_pin(pwm_pin, &channel);
  if (htim == NULL) return;

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);
  uint32_t cur_ccr = __HAL_TIM_GET_COMPARE(htim, channel);

  /* If current is near zero, slowly back off PWM to maintain float voltage.
   * Otherwise behave similar to constant-voltage mode.
   */
  if (current1 <= 25U) /* 25 mA threshold to consider 'near zero' */
  {
    /* reduce duty slowly */
    uint32_t reduce = arr / 200; /* 0.5% */
    uint32_t new_ccr = (cur_ccr > reduce) ? (cur_ccr - reduce) : 0U;
    __HAL_TIM_SET_COMPARE(htim, channel, new_ccr);
    return;
  }

  /* fallback to gentle constant-voltage behavior */
  Constant_Voltage_PWM_Profile(pwm_pin, float_mV);
}
