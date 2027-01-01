/* Luminas main board, rev A: pin map (Architecture section 3). */
#ifndef PINS_H
#define PINS_H

/* I2C0: three MPR121, external 2.2 k pull-ups (R7, R8) */
#define PIN_I2C_SDA         4
#define PIN_I2C_SCL         5

/* GP6..GP8 were meant for the MPR121 IRQ outputs. Not usable on rev A
 * (DEF-01: the nets end up on touch electrodes). Never drive these pins. */

/* IR air towers */
#define PIN_IR_SEL0         10
#define PIN_IR_SEL1         11
#define PIN_IR_SEL2         12
#define PIN_IR_EN           13      /* 100 k pull-down R19: IR off at reset */
#define PIN_AIR_OUT         26      /* ADC0 */
#define ADC_CH_AIR_OUT      0

/* 5V_SW switch and LEDs */
#define PIN_LED_5V_EN       14      /* 100 k pull-down R4: off at reset */
#define PIN_LED_DATA        15
#define PIN_V5SW_SENSE      27      /* ADC1, 100k/100k divider */
#define ADC_CH_V5SW_SENSE   1

/* Free pins on the headers: GP9, GP22, GP28 (J7), GP16..18 (J8),
 * GP19..21 (J9, logic analyser), GP0/GP1 (J5, UART) */

#endif
