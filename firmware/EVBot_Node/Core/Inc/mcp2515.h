/*
 * mcp2515.h — minimal MCP2515 CAN controller driver for STM32 HAL (SPI)
 * EV-Bot Nucleo node. Standard 11-bit IDs, 500 kbps, polled RX.
 * Author: Labib Serj
 *
 * Usage:
 *   MCP2515_Init(&hspi1, GPIOB, GPIO_PIN_6);   // pass your SPI handle + CS pin
 *   uint8_t d[8] = {...};
 *   MCP2515_Send(0x200, d, 8);
 *   uint32_t id; uint8_t buf[8], len;
 *   if (MCP2515_Recv(&id, buf, &len)) { ... }   // returns 1 if a frame was read
 *
 * Set MCP2515_CRYSTAL below to match your module's can (8 or 16 MHz).
 */
#ifndef MCP2515_H
#define MCP2515_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

// ── pick your module's crystal ──────────────────────────────────────────────
#define MCP2515_CRYSTAL_8MHZ   1     // most red MCP2515 boards
#define MCP2515_CRYSTAL_16MHZ  0
// set ONE of the above to 1.

// returns HAL_OK(0) on success, HAL_ERROR otherwise
uint8_t MCP2515_Init(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin);

// send a standard-ID frame (len 0..8). returns 0 on success, 1 if no free TX buffer.
uint8_t MCP2515_Send(uint32_t id, const uint8_t *data, uint8_t len);

// poll RX. returns 1 and fills id/data/len if a frame is waiting, else 0.
uint8_t MCP2515_Recv(uint32_t *id, uint8_t *data, uint8_t *len);

#endif // MCP2515_H
