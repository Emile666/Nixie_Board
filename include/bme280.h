/*==================================================================
  File Name    : bme280.h
  Author       : Ronald / Emile
  ------------------------------------------------------------------
  Purpose : This is the header-file for bme280.c
  ================================================================== */ 
#ifndef _BME280_H
#define _BME280_H   1
#include <avr/io.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "i2c.h"
#include "usart.h"
#include "delay.h"

// Uncomment to print sensor outputs
//#define DEBUG_SENSORS (1)

// BME280 defines
#define BME280_I2C_ADDR         (0xEC)  /* 8-bit I2C address with SDO to GND  */
#define BME280_CHIP_ID_ADDR     (0xD0)
#define BME280_CHIP_ID          (0x60)
#define BME280_RESET_ADDR       (0xE0)
#define BME280_RESET            (0xB6)
#define BME280_CTRL_HUM_ADDR    (0xF2)  /* Has to be written before CTRL_MEAS */
#define BME280_CTRL_MEAS_ADDR   (0xF4)
#define BME280_CONFIG_ADDR      (0xF5)
#define BME280_DATA_ADDR        (0xF7)
#define BME280_DATA_LEN         (8)     /* 0xF7..0xFE: press, temp, hum       */

#define BME280_OSRS_H           (0x01)  /* Humidity oversampling x1           */
#define BME280_OSRS_T           (0x40)  /* Temperature oversampling x2        */
#define BME280_OSRS_P           (0x14)  /* Pressure oversampling x16          */
#define BME280_MODE             (0x03)  /* BME280 set to normal mode          */
#define BME280_T_SB             (0x00)  /* In Normal mode T_standby = 0.5 ms  */
#define BME280_FILTER           (0x10)  /* IIR filter set to x16              */

// Function prototypes
bool     bme280_write8(uint8_t reg, uint8_t dat);
uint8_t  bme280_read8(uint8_t reg, bool *err);
uint16_t bme280_read16(uint8_t reg, bool *err);
void     bme280_readN(uint8_t reg, uint8_t len, uint8_t *p, bool *err);
void     bme280_init(void);
bool     bme280_read_all(int32_t *temp_e2c, uint32_t *press_01hpa, uint32_t *hum_e3pct);
int32_t  bme280_temperature(void);
uint32_t bme280_pressure(void);
uint32_t bme280_humidity(void);
int16_t  bme280_dewpoint(uint16_t humidity, int16_t celsius);

#endif
