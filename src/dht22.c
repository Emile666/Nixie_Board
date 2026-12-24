//
//    FILE: dht.cpp
//  AUTHOR: Rob Tillaart
// VERSION: 0.1.29B
// PURPOSE: DHT Temperature & Humidity Sensor library for AVR
//
#include <math.h>
#include <stddef.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include "dht22.h"
#include "delay.h"

uint8_t bits[5];  // buffer to receive data

int8_t dht22_read_sensor(void)
{
    uint8_t  mask      = 128; // bit-mask
    uint8_t  i, idx    = 0;   // loop counter, byte-number
    uint8_t  data      = 0;   // data-byte read from DHT22
    uint8_t  state     = 0;   // State of DHT22 pin
    uint8_t  pstate    = 0;   // Previous value of state
    uint16_t zeroLoop  = DHTLIB_TIMEOUT;
    uint16_t loopCount = DHTLIB_TIMEOUT * 2; // 200 usec. max.
    uint16_t delta     = 0;
    uint8_t  lzeroBits = 40 - DHTLIB_DHT_LEADING_ZEROS; // reverse counting...

    for (i = 0; i < 5; i++)
    {   // clear buffer
        bits[i] = 0;
    } // for i

    // REQUEST SAMPLE
    DDRB  |=  DHT22_PIN; // Set as output port
    PORTB &= ~DHT22_PIN; // write a 0 
    delay_msec(DHTLIB_DHT_WAKEUP); // delay 1 msec.
    cli(); // clear interrupts for reliable usec timing
    DDRB  &= ~DHT22_PIN; // set to input again   
    PORTB |= DHT22_PIN;  

    while ((PINB & DHT22_PIN))
    {
        if (--loopCount == 0) 
        {
            sei(); // enable interrupts again
            return DHTLIB_ERROR_CONNECT;
        } // if
    } // while

    // GET ACKNOWLEDGE or TIMEOUT
    loopCount = DHTLIB_TIMEOUT;
    while (!(PINB & DHT22_PIN))  // T-rel
    {
        if (--loopCount == 0)
        {
            sei(); // enable interrupts again
            return DHTLIB_ERROR_ACK_L;
        } // if
    } // while

    loopCount = DHTLIB_TIMEOUT;
    while ((PINB & DHT22_PIN))  // T-reh
    {
        if (--loopCount == 0) 
        {
            sei(); // enable interrupts again
            return DHTLIB_ERROR_ACK_H;
        } // if
    } // while

    loopCount = DHTLIB_TIMEOUT;
    // READ THE OUTPUT - 40 BITS => 5 BYTES
    for (i = 40; i != 0; )
    {
        state = (PINB & DHT22_PIN); // WAIT FOR FALLING EDGE
        if (!state && pstate)
        {   // Falling edge detected
            if (i > lzeroBits) // DHT22 first 6 bits are all zero (DHT11 only 1)
            {
                if (zeroLoop > loopCount) zeroLoop = loopCount; // min(zeroLoop, loopCount)
                delta = (DHTLIB_TIMEOUT - zeroLoop) / 4;
            } // if
            else if ( loopCount <= (zeroLoop - delta) ) // long -> one
            {
                data |= mask;
            } // else if
            mask >>= 1;
            if (mask == 0)   // next byte
            {
                mask        = 128;
                bits[idx++] = data;
                data        = 0;
            } // if
            --i; // next bit
            loopCount = DHTLIB_TIMEOUT; // reset timeout flag
        } // if
        pstate = state; // remember previous state of DHT22 pin
        // Check timeout
        if (--loopCount == 0)
        {
            sei(); // enable interrupts again
            return DHTLIB_ERROR_TIMEOUT;
        } // if
    } // for
    sei(); // enable interrupts again
    return DHTLIB_OK;
} // dht22_read_sensor()

int8_t dht22_read(uint16_t *humidity, int16_t *temperature)
{
    if (humidity == NULL || temperature == NULL)
    {
        return DHTLIB_ERROR_NULL_PTR;
    }
    
    int8_t result = dht22_read_sensor(); // Read values
    if (result != DHTLIB_OK)
    {
        return result; // Breek direct af bij een leesfout!
    } // if

    // TEST CHECKSUM
    uint8_t sum = (uint8_t)(bits[0] + bits[1] + bits[2] + bits[3]);
    if (bits[4] != sum)
    {
        return DHTLIB_ERROR_CHECKSUM;
    } // if

    // these bits are always zero, masking them reduces errors.
    bits[0] &= 0x03; // ~FC
    bits[2] &= 0x83; // ~7C

    // CONVERT AND STORE
    *humidity    = (((int16_t)bits[0] << 8) | bits[1]);
    *temperature = (((int16_t)(bits[2] & 0x7F) << 8) | bits[3]);
    if (bits[2] & 0x80)  // negative temperature
    {
        *temperature = -*temperature;
    } // if

    return DHTLIB_OK;
} // dht22_read()

// delta max = 0.6544 wrt dewPoint()
// 5x faster than dewPoint()
// reference: http://en.wikipedia.org/wiki/Dew_point
// humidity: E-1 %, Celsius: E-1 Celsius
int16_t dht22_dewpoint(uint16_t humidity, int16_t celsius)
{
	double a = 17.271;
	double b = 2377.0; // x 10
	double temp, td;

    if (humidity == 0) humidity = 1;	
	temp = (a * celsius) / (b + celsius) + log(humidity/1000.0);
	td = (b * temp) / (a - temp); // x 10
	return (int16_t)td;
} // dht22_dewpoint()
