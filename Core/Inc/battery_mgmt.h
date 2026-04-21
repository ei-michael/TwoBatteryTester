/*
 * battery_mgmt.h
 *
 * Simple battery management PWM profile helpers.
 */
#ifndef BATTERY_MGMT_H
#define BATTERY_MGMT_H

#include <stdint.h>

/* PWM profile control functions
 * pwm_pin: the pin macro used in main (BATT1_PWM_Pin, BATT2_PWM_Pin)
 * target values are in mA or mV as appropriate
 */
void Fast_Charge_PWM_Profile(uint16_t pwm_pin, uint32_t target_mA);
void Constant_Voltage_PWM_Profile(uint16_t pwm_pin, uint32_t target_mV);
void Maintain_Float_Voltage_PWM_Profile(uint16_t pwm_pin, uint32_t float_mV);

#endif /* BATTERY_MGMT_H */
