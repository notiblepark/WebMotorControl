/**
  ******************************************************************************
  * @file    system.h
  * @brief   This file contains all the data types for the application
  * 
  ******************************************************************************
  * @attention
  *
  *
  ******************************************************************************
  */

#ifndef __SYSTEM_H__
#define __SYSTEM_H__

typedef union _float
{
	float value;
	unsigned char arr[4];
}msg_type_float;

typedef union _int16_t
{
	signed short int value;
	unsigned char arr[2];
}msg_type_int16;

typedef union _uint16_t
{
	unsigned short int value;
	unsigned char arr[2];
}msg_type_uint16;

typedef union _int32_t
{
	signed int value;
	unsigned char arr[4];
}msg_type_int32;

typedef union _uint32_t
{
	unsigned int value;
	unsigned char arr[4];
}msg_type_uint32;

typedef union _uint64_t
{
	unsigned long long int value;
	unsigned char arr[8];
}msg_type_uint64;

#endif