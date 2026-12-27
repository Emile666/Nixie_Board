/*==================================================================
  File Name    : bme280.c
  Function name: -
  Author       : Ronald / Emile
  ------------------------------------------------------------------
  Purpose : local implementation for bme280 library
  ================================================================== */ 
#include <inttypes.h>
#include "bme280.h"

// Calibration data
uint16_t dig_T1;
int16_t  dig_T2;
int16_t  dig_T3;
uint16_t dig_P1;
int16_t  dig_P2;
int16_t  dig_P3;
int16_t  dig_P4;
int16_t  dig_P5;
int16_t  dig_P6;
int16_t  dig_P7;
int16_t  dig_P8;
int16_t  dig_P9;
uint8_t  dig_H1;
int16_t  dig_H2;
uint8_t  dig_H3;
int16_t  dig_H4;
int16_t  dig_H5;
int8_t   dig_H6;
int32_t  t_fine;

/*------------------------------------------------------------------------
  Purpose  : This function writes one 8-bit value into the BME280
             and returns the result.
  Variables: reg: the i2c address of the register to write
             dat: the value to write to the bme280 register
  Returns  : true = error
  ------------------------------------------------------------------------*/
bool bme280_write8(uint8_t reg, uint8_t dat)
{
	bool err = (i2c_start(BME280_I2C_ADDR | I2C_WRITE) == I2C_NACK); // generate I2C start + output address to I2C bus
	if (!err) err = (i2c_write(reg) == I2C_NACK); // seconds register is first register to read
	if (!err) err = (i2c_write(dat) == I2C_NACK); // seconds register is first register to read
	i2c_stop();
	return err;
} // bme280_write8()

/*------------------------------------------------------------------------
  Purpose  : Read one 8-bit register from the BME280.
  Variables: reg : register address
             *err: set to true on I2C error (sticky: never cleared here)
  Returns  : the 8-bit register value
  ------------------------------------------------------------------------*/
uint8_t bme280_read8(uint8_t reg, bool *err)
{
	uint8_t x = 0;
	bool    local_err;

	local_err = (i2c_start(BME280_I2C_ADDR | I2C_WRITE) == I2C_NACK);
	if (!local_err) local_err = (i2c_write(reg) == I2C_NACK);
	if (!local_err) local_err = (i2c_rep_start(BME280_I2C_ADDR | I2C_READ) == I2C_NACK);
	if (!local_err) x = (uint8_t)i2c_readNak();
	i2c_stop();

	if (local_err && (err != NULL)) *err = true;
	return x;
} // bme280_read8()

/*------------------------------------------------------------------------
  Purpose  : Read one little-endian 16-bit register pair from the BME280.
  Variables: reg : LSB register address
             *err: set to true on I2C error
  Returns  : the 16-bit result
  ------------------------------------------------------------------------*/
uint16_t bme280_read16(uint8_t reg, bool *err)
{
	uint8_t buf[2] = {0, 0};

	bme280_readN(reg, 2, buf, err);
	return ((uint16_t)buf[1] << 8) | buf[0];
} // bme280_read16()

/*------------------------------------------------------------------------
  Purpose  : Burst-read N consecutive 8-bit registers from the BME280.
  Variables: reg : first register address
             len : number of bytes to read
             *p  : destination buffer
             *err: set to true on I2C error (sticky)
  Returns  : -
  ------------------------------------------------------------------------*/
void bme280_readN(uint8_t reg, uint8_t len, uint8_t *p, bool *err)
{
	bool    local_err;
	uint8_t i;

	if ((len == 0) || (p == NULL)) return;

	local_err = (i2c_start(BME280_I2C_ADDR | I2C_WRITE) == I2C_NACK);
	if (!local_err) local_err = (i2c_write(reg) == I2C_NACK);
	if (!local_err) local_err = (i2c_rep_start(BME280_I2C_ADDR | I2C_READ) == I2C_NACK);
	if (!local_err)
	{
		for (i = 0; i < (uint8_t)(len - 1); i++)
		{
			p[i] = (uint8_t)i2c_readAck();
		}
		p[len - 1] = (uint8_t)i2c_readNak();
	}
	i2c_stop();

	if (local_err && (err != NULL)) *err = true;
} // bme280_readN() 

/*------------------------------------------------------------------------
  Purpose  : Read factory calibration parameters from BME280 NVM.
  Variables: -
  Returns  : true = error
  ------------------------------------------------------------------------*/
bool get_calib_data(void)
{
	bool    err = false;
	uint8_t lsb, msb;
	
	dig_T1 = bme280_read16(0x88,&err);               // read dig_T1
	dig_T2 = (int16_t)bme280_read16(0x8A,&err);      // Read dig_T2
	dig_T3 = (int16_t)bme280_read16(0x8C,&err);      // Read dig_T3

	dig_P1 = bme280_read16(0x8E,&err);               // read dig_P1
	dig_P2 = (int16_t)bme280_read16(0x90,&err);      // Read dig_P2
	dig_P3 = (int16_t)bme280_read16(0x92,&err);      // Read dig_P3
	dig_P4 = (int16_t)bme280_read16(0x94,&err);      // Read dig_P4
	dig_P5 = (int16_t)bme280_read16(0x96,&err);      // Read dig_P5
	dig_P6 = (int16_t)bme280_read16(0x98,&err);      // Read dig_P6
	dig_P7 = (int16_t)bme280_read16(0x9A,&err);      // Read dig_P7
	dig_P8 = (int16_t)bme280_read16(0x9C,&err);      // Read dig_P8
	dig_P9 = (int16_t)bme280_read16(0x9E,&err);      // Read dig_P9
	
	dig_H1 = bme280_read8(0xA1,&err);                // Read dig_H1
	dig_H2 = (int16_t)bme280_read16(0xE1,&err);      // Read dig_H2
	dig_H3 = bme280_read8(0xE3,&err);                // Read dig_H3
	
	// dig_H4 and dig_H5 are 12-bit signed values sharing register 0xE5 
	msb = bme280_read8(0xE4,&err);
	lsb = bme280_read8(0xE5,&err);
	dig_H4 = ((int16_t)(int8_t)msb << 4) | (lsb & 0x0F);
	msb    = bme280_read8(0xE6, &err);
	dig_H5 = ((int16_t)(int8_t)msb << 4) | ((lsb >> 4) & 0x0F);
	dig_H6 = (int8_t)bme280_read8(0xE7,&err);

#ifdef DEBUG_SENSORS
	char    s2[40];
	sprintf(s2,"dig_T1=0x%x\n",dig_T1); xputs(s2);
	sprintf(s2,"dig_T2=0x%x\n",dig_T2); xputs(s2);
	sprintf(s2,"dig_T3=0x%x\n",dig_T3); xputs(s2);
	sprintf(s2,"dig_P1=0x%x\n",dig_P1); xputs(s2);
	sprintf(s2,"dig_P2=0x%x\n",dig_P2); xputs(s2);
	sprintf(s2,"dig_P3=0x%x\n",dig_P3); xputs(s2);
	sprintf(s2,"dig_P4=0x%x\n",dig_P4); xputs(s2);
	sprintf(s2,"dig_P5=0x%x\n",dig_P5); xputs(s2);
	sprintf(s2,"dig_P6=0x%x\n",dig_P6); xputs(s2);
	sprintf(s2,"dig_P7=0x%x\n",dig_P7); xputs(s2);
	sprintf(s2,"dig_P8=0x%x\n",dig_P8); xputs(s2);
	sprintf(s2,"dig_P9=0x%x\n",dig_P9); xputs(s2);
	sprintf(s2,"dig_H1=0x%x\n",dig_H1); xputs(s2);
	sprintf(s2,"dig_H2=0x%x\n",dig_H2); xputs(s2);
	sprintf(s2,"dig_H3=0x%x\n",dig_H3); xputs(s2);
	sprintf(s2,"dig_H4=0x%x\n",dig_H4); xputs(s2);
	sprintf(s2,"dig_H5=0x%x\n",dig_H5); xputs(s2);
	sprintf(s2,"dig_H6=0x%x\n",dig_H6); xputs(s2);
#endif
	return err;
} // get_calib_data()

/*------------------------------------------------------------------------
  Purpose  : Compensate raw temperature and update global t_fine.
  Returns  : Compensated temperature in E-2 C (e.g. 2135 = 21.35 C)
  ------------------------------------------------------------------------*/
static int32_t compensate_temperature(int32_t adc_T)
{
	int32_t var1, var2;

	var1   = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
	var2   = (((((adc_T >> 4) - ((int32_t)dig_T1)) *
	            ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
	t_fine = var1 + var2;
	return (t_fine * 5 + 128) >> 8;
} // compensate_temperature()

/*------------------------------------------------------------------------
  Purpose  : Compensate raw pressure using current t_fine.
  Returns  : Compensated pressure in 0.1 hPa (= 10 Pa, e.g. 10132 = 1013.2 hPa)
  ------------------------------------------------------------------------*/
static uint32_t compensate_pressure(int32_t adc_P)
{
	int32_t  var1, var2;
	uint32_t p;

	var1 = (((int32_t)t_fine) >> 1) - (int32_t)64000;
	var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((int32_t)dig_P6);
	var2 = var2 + ((var1 * ((int32_t)dig_P5)) << 1);
	var2 = (var2 >> 2) + (((int32_t)dig_P4) << 16);
	var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
	        ((((int32_t)dig_P2) * var1) >> 1)) >> 18;
	var1 = ((((32768 + var1)) * ((int32_t)dig_P1)) >> 15);
	if (var1 == 0)
	{
		return 0; // avoid division by zero
	}
	p = (((uint32_t)(((int32_t)1048576) - adc_P) - (var2 >> 12))) * 3125;
	if (p < 0x80000000UL)
	{
		p = (p << 1) / ((uint32_t)var1);
	}
	else
	{
		p = (p / (uint32_t)var1) * 2;
	}
	var1 = (((int32_t)dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
	var2 = (((int32_t)(p >> 2)) * ((int32_t)dig_P8)) >> 13;
	p    = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));
	return (p + 5U) / 10U; // convert Pa to 0.1 hPa (rounded)
} // compensate_pressure()

/*------------------------------------------------------------------------
  Purpose  : Compensate raw humidity using current t_fine.
  Returns  : Compensated humidity in E-3 % (0 .. 100000, e.g. 46333 = 46.333 %RH)
  ------------------------------------------------------------------------*/
static uint32_t compensate_humidity(int32_t adc_H)
{
	int32_t  v_x1_u32r;
	uint32_t H;

	v_x1_u32r = (t_fine - ((int32_t)76800));
	v_x1_u32r = (((((adc_H << 14) - (((int32_t)dig_H4) << 20) - (((int32_t)dig_H5) * v_x1_u32r)) +
	            ((int32_t)16384)) >> 15) * (((((((v_x1_u32r * ((int32_t)dig_H6)) >> 10) *
	            (((v_x1_u32r * ((int32_t)dig_H3)) >> 11) + ((int32_t)32768))) >> 10) +
	            ((int32_t)2097152)) * ((int32_t)dig_H2) + 8192) >> 14));
	v_x1_u32r = (v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) *
	            ((int32_t)dig_H1)) >> 4));
	v_x1_u32r = (v_x1_u32r < 0 ? 0 : v_x1_u32r);
	v_x1_u32r = (v_x1_u32r > 419430400 ? 419430400 : v_x1_u32r);

	H = (uint32_t)(v_x1_u32r >> 12); // Q22.10 format
	H = (H * 125U + 64U) >> 7;       // Convert to E-3 % (rounded)
	return H;
} // compensate_humidity() 

/*------------------------------------------------------------------------
  Purpose  : This functions initializes the bme280 device
  Variables: -
  Returns  : -
  ------------------------------------------------------------------------*/
void bme280_init(void)
{
	bool    err = false;
	uint8_t bme280_id;
	char    s2[30];

	// BME280 initialization. (BME280_REG_ID) 
	bme280_id = bme280_read8(BME280_CHIP_ID_ADDR,&err); // Read Chip-ID from bme280
	xputs("bme280_init(): ");
	if (err)  
	{
		xputs("i2c-err\n");
		return;
	} // if
	xputs("ok\nchip-id: ");
	if (bme280_id != BME280_CHIP_ID) 
	{
		sprintf(s2,"error (0x%x)\n",bme280_id);
		xputs(s2);
		return;
	} // if
	else
	{
		xputs("ok\n");
		/* Write the soft reset command in the sensor */
		err = bme280_write8(BME280_RESET_ADDR, BME280_RESET);
		/* As per data sheet, startup time is 2 ms. */
		delay_msec(3); // extra margin
		if (!err) 
		{
			xputs("reset: ok\n");
			/* Read the calibration data */
			err = get_calib_data();
			xputs("calib: ");
			if (err) xputs("not ");
			xputs("ok\n");
			if (err) return;
		} // if
	} // if		
	
	// Indoor navigation settings (written while in Sleep mode after reset):
	// Normal mode, Pressure x16, Temperature x2, Humidity x1, IIR filter 16
	err  = bme280_write8(BME280_CTRL_HUM_ADDR, BME280_OSRS_H);
	err |= bme280_write8(BME280_CONFIG_ADDR, BME280_T_SB | BME280_FILTER);
	err |= bme280_write8(BME280_CTRL_MEAS_ADDR, BME280_OSRS_T | BME280_OSRS_P | BME280_MODE); 
} // bme280_init()

/*------------------------------------------------------------------------
  Purpose  : Burst-read 0xF7..0xFE and calculate T, P and H from one sample.
  Variables: *temp_e2c   : temperature in E-2 C (nullable)
             *press_01hpa: pressure in 0.1 hPa (nullable)
             *hum_e3pct  : humidity in E-3 %RH (nullable)
  Returns  : true = I2C error
  ------------------------------------------------------------------------*/
bool bme280_read_all(int32_t *temp_e2c, uint32_t *press_01hpa, uint32_t *hum_e3pct)
{
	uint8_t buf[BME280_DATA_LEN];
	bool    err = false;
	int32_t adc_P, adc_T, adc_H, t;

	bme280_readN(BME280_DATA_ADDR, BME280_DATA_LEN, buf, &err);
	if (err) return true;

	adc_P = ((int32_t)buf[0] << 12) | ((int32_t)buf[1] << 4) | (buf[2] >> 4);
	adc_T = ((int32_t)buf[3] << 12) | ((int32_t)buf[4] << 4) | (buf[5] >> 4);
	adc_H = ((int32_t)buf[6] << 8)  | (int32_t)buf[7];

#ifdef DEBUG_SENSORS
	char s2[40];
	sprintf(s2, "adc_P = 0x%lx\n", (unsigned long)adc_P); xputs(s2);
	sprintf(s2, "adc_T = 0x%lx\n", (unsigned long)adc_T); xputs(s2);
	sprintf(s2, "adc_H = 0x%lx\n", (unsigned long)adc_H); xputs(s2);
#endif

	t = compensate_temperature(adc_T); // always first to refresh t_fine
	if (temp_e2c != NULL)    *temp_e2c    = t;
	if (press_01hpa != NULL) *press_01hpa = compensate_pressure(adc_P);
	if (hum_e3pct != NULL)   *hum_e3pct   = compensate_humidity(adc_H);
	return false;
} // bme280_read_all() 

/*------------------------------------------------------------------------
  Purpose  : Read BME280 temperature in E-2 C (and update t_fine).
  Returns  : Compensated temperature in E-2 C

  ------------------------------------------------------------------------*/
int32_t bme280_temperature(void)
{
	uint8_t buf[3];
	bool    err = false;
	int32_t adc_T;

	bme280_readN(0xFA, 3, buf, &err);
	if (err) return 0;

	adc_T = ((int32_t)buf[0] << 12) | ((int32_t)buf[1] << 4) | (buf[2] >> 4);
#ifdef DEBUG_SENSORS
	char s2[40];
	sprintf(s2, "msb_t = %x\n", buf[0]);               xputs(s2);
	sprintf(s2, "lsb_t = %x\n", buf[1]);               xputs(s2);
	sprintf(s2, "xlsb_t = %x\n", buf[2]);              xputs(s2);
	sprintf(s2, "adc_T = 0x%lx\n", (unsigned long)adc_T); xputs(s2);
#endif
	return compensate_temperature(adc_T);
} // bme280_temperature()

/*------------------------------------------------------------------------
  Purpose  : Read BME280 pressure in 0.1 hPa (= 10 Pa).
  Returns  : Compensated pressure in 0.1 hPa
  ------------------------------------------------------------------------*/
uint32_t bme280_pressure(void)
{
	uint8_t buf[3];
	bool    err = false;
	int32_t adc_P;

	bme280_readN(0xF7, 3, buf, &err);
	if (err) return 0;

	adc_P = ((int32_t)buf[0] << 12) | ((int32_t)buf[1] << 4) | (buf[2] >> 4);
#ifdef DEBUG_SENSORS
	char s2[40];
	sprintf(s2, "msb_p = %x\n", buf[0]);               xputs(s2);
	sprintf(s2, "lsb_p = %x\n", buf[1]);               xputs(s2);
	sprintf(s2, "xlsb_p = %x\n", buf[2]);              xputs(s2);
	sprintf(s2, "adc_P = 0x%lx\n", (unsigned long)adc_P); xputs(s2);
#endif
	return compensate_pressure(adc_P);
} // bme280_pressure()

/*------------------------------------------------------------------------
  Purpose  : Read BME280 humidity in E-3 %.
  Returns  : Compensated humidity in E-3 % (0 .. 100000, e.g. 46333 = 46.333 %RH)
  ------------------------------------------------------------------------*/
uint32_t bme280_humidity(void)
{
	uint8_t buf[2];
	bool    err = false;
	int32_t adc_H;

	bme280_readN(0xFD, 2, buf, &err);
	if (err) return 0;

	adc_H = ((int32_t)buf[0] << 8) | (int32_t)buf[1];
#ifdef DEBUG_SENSORS
	char s2[40];
	sprintf(s2, "msb_h = %x\n", buf[0]);               xputs(s2);
	sprintf(s2, "lsb_h = %x\n", buf[1]);               xputs(s2);
	sprintf(s2, "adc_H = 0x%lx\n", (unsigned long)adc_H); xputs(s2);
#endif
	return compensate_humidity(adc_H);
} // bme280_humidity()

/*------------------------------------------------------------------------
  Purpose  : Approximate dew point using T_d = T - (100 - RH) / 5
             (accurate within ~1 C for RH > 50 %, no floating-point).
  Variables: humidity: relative humidity in E-1 % (0 .. 1000)
             celsius : air temperature in E-1 C (e.g. 214 = 21.4 C)
  Returns  : Dew point in E-1 C
  ------------------------------------------------------------------------*/
int16_t bme280_dewpoint(uint16_t humidity, int16_t celsius)
{
    if (humidity > 1000U) humidity = 1000U;
    return (int16_t)(celsius - (int16_t)((1000U - humidity + 2U) / 5U));
} // bme280_dewpoint()

