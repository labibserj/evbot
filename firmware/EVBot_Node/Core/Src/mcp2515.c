/*
 * mcp2515.c — MCP2515 CAN driver for STM32 HAL (SPI, polled)
 * Author: Labib Serj
 */
#include "mcp2515.h"

// ── SPI instructions ─────────────────────────────────────────────────────────
#define CMD_RESET      0xC0
#define CMD_READ       0x03
#define CMD_WRITE      0x02
#define CMD_RTS_TX0    0x81
#define CMD_READ_STAT  0xA0
#define CMD_BIT_MODIFY 0x05

// ── registers ────────────────────────────────────────────────────────────────
#define REG_CANCTRL    0x0F
#define REG_CANSTAT    0x0E
#define REG_CNF1       0x2A
#define REG_CNF2       0x29
#define REG_CNF3       0x28
#define REG_CANINTF    0x2C
#define REG_TXB0CTRL   0x30
#define REG_TXB0SIDH   0x31
#define REG_TXB0DLC    0x35
#define REG_TXB0D0     0x36
#define REG_RXB0CTRL   0x60
#define REG_RXB0SIDH   0x61
#define REG_RXB0DLC    0x65
#define REG_RXB0D0     0x66

// ── modes (CANCTRL[7:5]) ─────────────────────────────────────────────────────
#define MODE_CONFIG    0x80
#define MODE_NORMAL    0x00
#define CANINTF_RX0IF  0x01

// ── 500 kbps bit-timing config ──────────────────────────────────────────────
#if MCP2515_CRYSTAL_8MHZ
  #define CFG1 0x00
  #define CFG2 0x90
  #define CFG3 0x82
#elif MCP2515_CRYSTAL_16MHZ
  #define CFG1 0x00
  #define CFG2 0xF0
  #define CFG3 0x86
#else
  #error "Set MCP2515_CRYSTAL_8MHZ or _16MHZ to 1 in mcp2515.h"
#endif

static SPI_HandleTypeDef *g_hspi;
static GPIO_TypeDef      *g_cs_port;
static uint16_t           g_cs_pin;

// ── low-level SPI ────────────────────────────────────────────────────────────
static inline void cs_low(void)  { HAL_GPIO_WritePin(g_cs_port, g_cs_pin, GPIO_PIN_RESET); }
static inline void cs_high(void) { HAL_GPIO_WritePin(g_cs_port, g_cs_pin, GPIO_PIN_SET); }

static void spi_tx(uint8_t *d, uint16_t n)            { HAL_SPI_Transmit(g_hspi, d, n, 10); }
static void spi_txrx(uint8_t *tx, uint8_t *rx, uint16_t n) { HAL_SPI_TransmitReceive(g_hspi, tx, rx, n, 10); }

static void reg_write(uint8_t reg, uint8_t val) {
  uint8_t b[3] = { CMD_WRITE, reg, val };
  cs_low(); spi_tx(b, 3); cs_high();
}
static uint8_t reg_read(uint8_t reg) {
  uint8_t tx[3] = { CMD_READ, reg, 0x00 }, rx[3] = {0};
  cs_low(); spi_txrx(tx, rx, 3); cs_high();
  return rx[2];
}
static void reg_modify(uint8_t reg, uint8_t mask, uint8_t val) {
  uint8_t b[4] = { CMD_BIT_MODIFY, reg, mask, val };
  cs_low(); spi_tx(b, 4); cs_high();
}
static void mcp_reset(void) {
  uint8_t c = CMD_RESET;
  cs_low(); spi_tx(&c, 1); cs_high();
  HAL_Delay(10);
}

// ── init ─────────────────────────────────────────────────────────────────────
uint8_t MCP2515_Init(SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin) {
  g_hspi = hspi; g_cs_port = cs_port; g_cs_pin = cs_pin;
  cs_high();
  mcp_reset();                                   // reset -> config mode

  reg_write(REG_CNF1, CFG1);                     // 500 kbps bit timing
  reg_write(REG_CNF2, CFG2);
  reg_write(REG_CNF3, CFG3);

  reg_write(REG_RXB0CTRL, 0x60);                 // RXM=11: accept all (no filters)
  reg_write(REG_CANINTF, 0x00);                  // clear flags

  reg_write(REG_CANCTRL, MODE_NORMAL);           // enter normal mode
  HAL_Delay(10);

  // verify mode took
  if ((reg_read(REG_CANSTAT) & 0xE0) != MODE_NORMAL) return HAL_ERROR;
  return HAL_OK;
}

// ── send (TXB0) ──────────────────────────────────────────────────────────────
uint8_t MCP2515_Send(uint32_t id, const uint8_t *data, uint8_t len) {
  if (len > 8) len = 8;
  uint32_t t0 = HAL_GetTick();
  while (reg_read(REG_TXB0CTRL) & 0x08) {        // wait for previous TX to finish
  if (HAL_GetTick() - t0 > 2) return 1;        // ~2 ms timeout -> bus problem, drop
  }

  reg_write(REG_TXB0SIDH, (uint8_t)(id >> 3));            // standard ID high
  reg_write(REG_TXB0SIDH + 1, (uint8_t)((id << 5) & 0xE0)); // SIDL
  reg_write(REG_TXB0SIDH + 2, 0x00);             // EID8
  reg_write(REG_TXB0SIDH + 3, 0x00);             // EID0
  reg_write(REG_TXB0DLC, len);
  for (uint8_t i = 0; i < len; i++) reg_write(REG_TXB0D0 + i, data[i]);

  uint8_t rts = CMD_RTS_TX0;                      // request-to-send TXB0
  cs_low(); spi_tx(&rts, 1); cs_high();
  return 0;
}

// ── receive (RXB0) ───────────────────────────────────────────────────────────
uint8_t MCP2515_Recv(uint32_t *id, uint8_t *data, uint8_t *len) {
  if (!(reg_read(REG_CANINTF) & CANINTF_RX0IF)) return 0;   // nothing waiting

  uint8_t sidh = reg_read(REG_RXB0SIDH);
  uint8_t sidl = reg_read(REG_RXB0SIDH + 1);
  *id = ((uint32_t)sidh << 3) | (sidl >> 5);

  uint8_t l = reg_read(REG_RXB0DLC) & 0x0F;
  if (l > 8) l = 8;
  *len = l;
  for (uint8_t i = 0; i < l; i++) data[i] = reg_read(REG_RXB0D0 + i);

  reg_modify(REG_CANINTF, CANINTF_RX0IF, 0x00);  // clear RX0IF
  return 1;
}
