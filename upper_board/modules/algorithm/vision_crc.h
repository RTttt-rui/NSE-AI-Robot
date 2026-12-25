#ifndef VISION_CRC_H
#define VISION_CRC_H

#include <stdint.h>

uint16_t Vision_Get_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC);
void Vision_Append_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);
uint8_t Vision_Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength);

#endif
