#ifndef MCP4726_H
#define MCP4726_H

#include <stdint.h>
#include <stdbool.h>
#include <stdint.h>
#include "hardware/i2c.h"

// MCP4726 Configuration
#define MCP4726_ADDR 0x60          // Default I2C address
#define MCP4726_MAX_CODE 4095      // 12-bit DAC max value
#define MCP4726_VDD 3.3f           // Reference voltage (3.3V)

// Command byte format bits
#define MCP4726_CMD_FAST_MODE 0x00  // Fast write mode (C1 C0 = 00)
#define MCP4726_CMD_EEPROM 0x60     // Write to EEPROM (C1 C0 = 01 1)

// Power-down modes
typedef enum {
    MCP4726_PWRDN_NORMAL = 0,      // Normal mode
    MCP4726_PWRDN_1K = 1,           // 1kΩ to ground
    MCP4726_PWRDN_100K = 2,         // 100kΩ to ground
    MCP4726_PWRDN_500K = 3          // 500kΩ to ground
} mcp4726_pwrdn_mode_t;

// Voltage reference source
typedef enum {
    MCP4726_VREF_VDD = 0,
    MCP4726_VREF_INTERNAL = 1
} mcp4726_vref_t;

// Gain setting
typedef enum {
    MCP4726_GAIN_1X = 0,
    MCP4726_GAIN_2X = 1
} mcp4726_gain_t;

// DAC structure
typedef struct {
    i2c_inst_t *i2c;
    uint8_t addr;
    float vref;
    uint16_t current_code;
} mcp4726_t;

// Initialization
bool mcp4726_init(mcp4726_t *dev, i2c_inst_t *i2c, uint8_t addr, float vref);

// Set output voltage (0.0 to VDD)
bool mcp4726_set_voltage(mcp4726_t *dev, float volts);

// Set raw DAC code (0 to 4095)
bool mcp4726_set_code(mcp4726_t *dev, uint16_t code);

// Set power-down mode
bool mcp4726_set_powerdown(mcp4726_t *dev, mcp4726_pwrdn_mode_t mode);

// Read current DAC value from EEPROM
bool mcp4726_read_eeprom(mcp4726_t *dev, uint16_t *code);

// Get current code stored in DAC
uint16_t mcp4726_get_current_code(mcp4726_t *dev);

// Get current output voltage
float mcp4726_get_voltage(mcp4726_t *dev);

#endif // MCP4726_H
