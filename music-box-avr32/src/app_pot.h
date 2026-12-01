/**
 * \file app_pot.h
 * \brief Volume potentiometer: ADC sampling with IIR smoothing.
 */
#ifndef APP_POT_H
#define APP_POT_H

#include <stdint.h>

#define POT_ADC_CHANNEL 0

void    pot_init(void);
int16_t pot_read_filtered(uint16_t channel); /* smoothed 0..1023 */
int16_t pot_last_raw(void);                  /* last raw ADC sample */

#endif /* APP_POT_H */
