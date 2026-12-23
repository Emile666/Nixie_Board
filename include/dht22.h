//
//    FILE: dht22.h
//  AUTHOR: Rob Tillaart (Adapted for AVR / Atmel Studio by Emile)
// VERSION: 0.1.29B
// PURPOSE: DHT22 Temperature & Humidity Sensor library for AVR
//
#ifndef DHT22_H
#define DHT22_H

#include <stdint.h>

#define DHT_LIB_VERSION "0.1.29B"

#define DHTLIB_OK                   ( 0)
#define DHTLIB_ERROR_CHECKSUM       (-1)
#define DHTLIB_ERROR_TIMEOUT        (-2)
#define DHTLIB_ERROR_CONNECT        (-3)
#define DHTLIB_ERROR_ACK_L          (-4)
#define DHTLIB_ERROR_ACK_H          (-5)
#define DHTLIB_ERROR_NULL_PTR       (-6)

#define DHTLIB_DHT_WAKEUP           (2)  // 2 ms is safer than 1 ms for a timer-based delay
#define DHTLIB_DHT_LEADING_ZEROS    (6)

// DHT22 input pin is PORTB bit 4
#define DHT22_PIN                   (0x10)

// Max timeout is ~100 usec.
// Make sure that F_CPU is defined in Atmel Studio!
#ifndef F_CPU
#warning "F_CPU is niet gedefinieerd! Standaardwaarde van 16000000UL wordt gebruikt."
#define F_CPU 16000000UL
#endif

#define DHTLIB_TIMEOUT              (F_CPU / 40000UL)

int8_t  dht22_read(uint16_t *humidity, int16_t *temperature);
int16_t dht22_dewpoint(uint16_t humidity, int16_t celsius);

#endif // DHT22_H