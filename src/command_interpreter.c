//-----------------------------------------------------------------------------
// Created: 22-4-2013 07:26:24
// Author : Emile
// File   : command_interpreter.c
//-----------------------------------------------------------------------------
// Purpose : This file contains the command interpreter for the Nixie Clock.
//-----------------------------------------------------------------------------
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <util/atomic.h>
#include <stdio.h>
#include "i2c.h"
#include "command_interpreter.h"
#include "eep.h"
#include "Nixie.h"

char    rs232_inbuf[USART_BUFLEN];     // buffer for RS232 commands
uint8_t rs232_ptr = 0;                 // index in RS232 buffer
extern  uint8_t rgb_colour;
extern  bool test_nixies;
extern  char nixie_ver[];

extern  uint8_t blank_begin_h;
extern  uint8_t blank_begin_m;
extern  uint8_t blank_end_h;
extern  uint8_t blank_end_m;
extern  uint8_t wheel_effect;
extern  uint8_t col_time;
extern  uint8_t col_date;
extern  uint8_t col_temp;
extern  uint8_t col_humi;
extern  uint8_t col_dewp;
extern  uint8_t col_pres;
extern  uint8_t col_roll;
extern  bool    hv_relay_sw;     // switch for hv_relay
extern  bool    hv_relay_fx;     // fix for hv_relay
extern  uint8_t rgb_pattern;     // RGB color mode: [OFF, RANDOM, DYNAMIC, FIXED]
extern  bool    dst_active;      // true = Daylight Saving Time active
extern  bool    set_col_white;   // true = esp8266 time update was successful
extern  bool    blanking_invert; // Invert blanking-active IR-command
extern  bool    enable_test_IR;  // Enable Test-pattern IR-command
extern  bool    last_esp8266;    // true = last esp8266 command was successful
extern  uint16_t esp8266_tmr;    // timer for updating ESP8266

extern uint32_t bme280_press;    // Pressure E-1 mbar
extern int16_t  bme280_temp;     // Temperature in E-2 Celsius
extern uint32_t	bme280_hum;      // Humidity in E-3 %RH
extern int16_t	bme280_dewp;	 // Dew-point in E-1 Celsius		

const char dow_names[7][4] = { "Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun" };
uint8_t *const col_vars[7] = { &col_time, &col_date, &col_temp, &col_humi, &col_dewp, &col_pres, &col_roll };
uint8_t *const col_eep[7]  = { EEPARB_COL_TIME, EEPARB_COL_DATE, EEPARB_COL_TEMP, EEPARB_COL_HUMI, 
	                           EEPARB_COL_DEWP, EEPARB_COL_PRES, EEPARB_COL_ROLL };

/*-----------------------------------------------------------------------------
  Purpose  : Non-blocking RS232 command-handler via the USB port
  Variables: -
  Returns  : [NO_ERR, ERR_CMD, ERR_NUM, ERR_I2C]
  ---------------------------------------------------------------------------*/
uint8_t rs232_command_handler(void)
{
  char    ch;
  static bool cmd_rcvd = false;
  static bool overflow = false;
  
  if (!cmd_rcvd && usart_kbhit())
  { // A new character has been received
    ch = tolower(usart_getc()); // get character as lowercase
	switch (ch)
	{
		case '\r': break;
		case '\n': 
			if (overflow)
			{   // line too long, ignore it and reset buffer
				overflow = false;
				rs232_ptr = 0;
			} // if
			else
			{    // valid command received, terminate string and reset buffer
				 cmd_rcvd  = true;
				 rs232_inbuf[rs232_ptr] = '\0';
				 rs232_ptr = 0;
			} // if
			break;
		default: 
		    if (!overflow && (rs232_ptr < (USART_BUFLEN-1)))
                 rs232_inbuf[rs232_ptr++] = ch;
			else overflow = true;			   
			break;
	} // switch
  } // if
  if (cmd_rcvd)
  {
	  cmd_rcvd = false;
	  return execute_single_command(rs232_inbuf);
  } // if
  else return NO_ERR;
} // rs232_command_handler()

void print_dow(uint8_t dow)
{
	if ((dow >= 1) && (dow <= 7)) xputs(dow_names[dow - 1]);
} // print_dow()

/*-----------------------------------------------------------------------------
  Purpose: interpret commands which are received via the USB serial terminal:
  Variables: 
          s: the string that contains the command from RS232 serial port 0
  Returns  : [NO_ERR, ERR_CMD, ERR_NUM, ERR_I2C] or ack. value for command
  ---------------------------------------------------------------------------*/
uint8_t execute_single_command(char *s)
{
   uint8_t  num  = atoi(&s[1]); // convert number in command (until space is found)
   uint8_t  val; 
   uint8_t  rval = NO_ERR;
   char     s2[40]; // Used for printing to RS232 port
   char     *s1;
   uint8_t  d,mo,h,mi,sec;
   uint16_t y;
   Time     p;
   int16_t  temp;
   int16_t  p10 = (int16_t)bme280_press;
   int16_t  t10 = (int16_t)((bme280_temp + (bme280_temp >= 0 ? 5 : -5)) / 10);
   uint16_t h10 = (uint16_t)((bme280_hum + 50U) / 100U);
   const char sep[] = ":-.";
  
   switch (s[0])
   {
   case '#': // Debug / log lines from ESP8266: ignore silently
           break;

   case 'b': // Get BME280 sensor values: pressure, temperature, humidity, dewpoint
	   switch (num)
	   {
	   case 0: // Get BME280 pressure
		   sprintf(s2, "P: %d.%d mbar\n", p10 / 10, abs(p10 % 10));
		   xputs(s2);
		   break;

	   case 1: // Get BME280 temperature
		   sprintf(s2, "T: %s%d.%d  C\n", (t10 < 0 ? "-" : ""), abs(t10) / 10, abs(t10) % 10);
		   xputs(s2);
		   break;

	   case 2: // Get BME280 humidity
		   sprintf(s2, "H: %u E-1 %%\n", h10);
		   xputs(s2);
		   break;

		case 3: // Alias for BME280 temperature (keeps ESP8266 firmware identical)
		   sprintf(s2, "T: %d E-1  C\n", t10);
		   xputs(s2);
		   break;

	   case 4: // Get BME280 dewpoint
		   sprintf(s2, "D: %d E-1  C\n", bme280_dewp);
		   xputs(s2);
		   break;
	   default:
		   rval = ERR_NUM;
		   break;
	   } // switch
	   break;

   case 'c': // Get or Set Colours [0..8]
	   if (num > 6)
	   {
		   rval = ERR_NUM;
		   break;
	   } // if
	   if (strlen(s) < 4)
	   { // GET command (e.g. "c0")
		   sprintf(s2, "c%d %d\n", num, *col_vars[num]);
		   xputs(s2);
	   } // if
	   else
	   { // SET command (e.g. "c0 3")
		   val = atoi(&s[3]); // convert number until EOL
		   if (val > 8) { rval = ERR_NUM; break; } // if
		   *col_vars[num] = val; // set new value in RAM
		   eeprom_write_byte(col_eep[num], val); // write new value to EEPROM	
		   sprintf(s2, "c%d %d\n", num, val);
		   xputs(s2);
	   } // else
	   break;

	case 'd': // Set Date and Time
		switch (num)
		{
		case 0: // Set Date
			s1 = strtok(&s[3],sep);
			d  = atoi(s1);
			s1 = strtok(NULL ,sep);
			mo = atoi(s1);
			s1 = strtok(NULL ,sep);
			y  = atoi(s1);
			xputs("Date: ");
			print_dow(ds3231_calc_dow(d,mo,y));
			sprintf(s2," %02d-%02d-%d\n",d,mo,y);
			xputs(s2);
			ds3231_setdate(d,mo,y); // write to DS3231 IC
			break;
				
		case 1: // Set Time
			s1 = strtok(&s[3],sep);
			h  = atoi(s1);
			s1 = strtok(NULL ,sep);
			mi = atoi(s1);
			s1 = strtok(NULL ,sep);
			sec= atoi(s1);
			sprintf(s2,"Time: %02d:%02d:%02d\n",h,mi,sec);
			xputs(s2);
			ds3231_settime(h,mi,sec); // write to DS3231 IC
			break;
				
		case 2: // Get Date & Time
			ds3231_gettime(&p);
			xputs("DS3231: ");
			print_dow(p.dow);
			sprintf(s2," %02d-%02d-%d, %02d:%02d:%02d",p.date,p.mon,p.year,p.hour,p.min,p.sec);
			xputs(s2);
			sprintf(s2," dst:%d, blanking:%d\n", dst_active, blanking_active(p));
			xputs(s2);
			break;
					
		case 3: // Get Temperature
			temp = ds3231_gettemp();
			sprintf(s2,"DS3231: %d.",temp>>2);
			xputs(s2);
			switch (temp & 0x03)
			{
				case 0: xputs("00 °C\n"); break;
				case 1: xputs("25 °C\n"); break;
				case 2: xputs("50 °C\n"); break;
				case 3: xputs("75 °C\n"); break;
			} // switch
			break;
					
		case 4: // Set Start-Time for blanking Nixies
			s1 = strtok(&s[3],sep);
			h  = atoi(s1);
			s1 = strtok(NULL ,sep);
			mi = atoi(s1);
			if ((h < 24) && (mi < 60))
			{
				blank_begin_h = h;
				blank_begin_m = mi;
				eeprom_write_byte(EEPARB_HR1, blank_begin_h);
				eeprom_write_byte(EEPARB_MIN1, blank_begin_m);
				sprintf(s2, "Blanking Start: %02d:%02d\n", h, mi);
				xputs(s2);
			} // if
			break;
				
		case 5: // Set End-Time for blanking Nixies
			s1 = strtok(&s[3],sep);
			h  = atoi(s1);
			s1 = strtok(NULL ,sep);
			mi = atoi(s1);
			if ((h < 24) && (mi < 60))
			{
				blank_end_h = h;
				blank_end_m = mi;
				eeprom_write_byte(EEPARB_HR2, blank_end_h);
				eeprom_write_byte(EEPARB_MIN2, blank_end_m);
				sprintf(s2,"End-Time for blanking Nixies: %02d:%02d\n",h,mi);
				xputs(s2);
			} // if
			break;		 
					
		case 6: // Get Start-Time for blanking Nixies
			sprintf(s2, "Blanking Start: %02d:%02d\n", blank_begin_h, blank_begin_m);
			xputs(s2);
			break;

		case 7: // Get End-Time for blanking Nixies
			sprintf(s2, "Blanking End: %02d:%02d\n", blank_end_h, blank_end_m);
			xputs(s2);
			break;

		default:
			rval = ERR_NUM;
			break;
		} // switch
		break;
				 
       case 'e': // The e commands are responses back from the ESP8266 NTP Server
                 // Possible response: "e0 26-05-2021.15:55:23.1"
			switch (num)
			{
			case 0: // E0 = Get Date & Time from the ESP8266
				s1 = strtok(&s[3],sep);
				d  = atoi(s1);
				s1 = strtok(NULL ,sep);
				mo = atoi(s1);
				s1 = strtok(NULL ,sep);
				y  = atoi(s1);
				// Second part is the time from the ESP8266
				s1 = strtok(NULL,sep);
				h  = atoi(s1);
				// if (dst_active)
				// {
				// 	if (h == 23)
				// 	h = 0;
				// 	else h++;
				// } // if
				s1  = strtok(NULL ,sep);
				mi  = atoi(s1);
				s1  = strtok(NULL ,sep);
				sec = atoi(s1);
				s1 = strtok(NULL, sep);
				if (s1 != NULL)
				{
					val = atoi(s1); // 0 = DST not active, 1 = DST active
					dst_active = (val == 1) ? true : false;
					if ((uint8_t)eeprom_read_byte(EEPARB_DST) != val) // DST setting has changed
					{
							eeprom_write_byte(EEPARB_DST, val);
					} // if
				} // if
				if (sec == 59) // add 1 second for the transmit delay
				     sec = 0;
				else sec++;
				if (y > 2020)
				{    // Valid Date & Time received
					 ds3231_setdate(d,mo,y);   // write to DS3231 IC
					 ds3231_settime(h,mi,sec); // write to DS3231 IC
					 last_esp8266 = true;      // response was successful
					 set_col_white = true;     // show briefly on display
					 esp8266_tmr = 0;          // Reset update timer
				} // if
				else last_esp8266 = false;     // response not successful
				xputs("Date: ");
				print_dow(ds3231_calc_dow(d,mo,y));
				sprintf(s2," %d-%d-%d ",d,mo,y);
				xputs(s2);
				sprintf(s2,"Time: %d:%d:%d\n",h,mi,sec);
				xputs(s2);
				break;
			} // switch
			break;

	   case 'l': // Set RGB LED [0..7]
				 if (num > 7) 
				      rval       = ERR_NUM;
				 else rgb_colour = num;
				 break;

	   case 'm': // Set RGB mode command [0=OFF, 1=RANDOM, 2=DYNAMIC, 3=FIXED]
				if (num > 4)
				     rval = ERR_NUM;
				else if (num == 4)
				{
				 	sprintf(s2,"m4 %d\n",rgb_pattern);
					xputs(s2);
				} // else if
				else
				{
					rgb_pattern = num;
					eeprom_write_byte(EEPARB_RGB_MODE,num); 
				} // else
				break;
				 
	   case 'p': // P0: clear decimal point, P1: set decimal point
				if (num > 1)
					rval = ERR_NUM;
				else 
				{
					val = atoi(&s[3]); // convert number until EOL
					if (num) dec_point_set(val);
					else     dec_point_clr(val);
				} // else				
				break;

	   case 's': // System commands
				 switch (num)
				 {
					 case 0: // revision
							 xputs(nixie_ver); break;
					 case 1: // List all I2C devices
					         i2c_scan();       break;
					 case 2: // List all tasks
							 list_all_tasks(); break;
					 case 3: // test nixies
					         test_nixies = !test_nixies;
							 break;	
					 default: rval = ERR_NUM;
							  break;
				 } // switch
				 break;

	   case 'v': // Vx: switch high-voltage relay
				 switch (num)
				 {
					 case 0: // manual mode, disable high-voltage relay
					         hv_relay_sw = true;  // manual mode
							 hv_relay_fx = false; // relay off
							 break;
					 case 1: // manual mode, enable high-voltage relay
							 hv_relay_sw = true;  // manual mode
							 hv_relay_fx = true;  // relay on
							 break;
					 case 2: // automatic mode
							 hv_relay_sw = false;  // auto mode
							 break;
					 default:
							 rval = ERR_NUM;
							 break;
				 } // switch
				 break;

	   case 'w': // Set wheel-effect
			if (num > 4)
				rval = ERR_NUM;
			else if (num == 4)
			{
				sprintf(s2, "w4 %d\n", wheel_effect);
				xputs(s2);
			} // else if
			else
			{
				wheel_effect = num;
				eeprom_write_byte(EEPARB_WHEEL, wheel_effect);
			} // else
		    break;	

	   default: 
	        rval = ERR_CMD;
			sprintf(s2,"ERR.CMD[%s]\n",s);
			xputs(s2);
	        break;
   } // switch
   return rval;	
} // execute_single_command()