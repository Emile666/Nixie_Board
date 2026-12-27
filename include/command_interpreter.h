/*==================================================================
  File Name    : command_interpreter.h
  Function name: -
  Author       : Emile
  ------------------------------------------------------------------
  Purpose : Header file for command_interpreter.c
  ================================================================== */ 
#ifndef _CI_H
#define _CI_H   1
#include <avr/io.h>

#include <stdlib.h>
#include "scheduler.h"

uint8_t rs232_command_handler(void);
uint8_t execute_single_command(char *s);

#endif
