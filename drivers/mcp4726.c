#include "mcp4726.h"
#include <stdio.h>

/**
 * Initialize MCP4726 DAC
 * @param dev: DAC device structure
 * @param i2c: I2C instance
 * @param addr: I2C address
 * @param vref: Reference voltage (usually 3.3V)
 * @return true if successful
 */
bool mcp4726_init(mcp4726_t *dev, i2c_inst_t *i2c, uint8_t addr, float vref) {
    if (!dev || !i2c) {
        printf("MCP4726: Invalid parameters\n");
        return false;
    }

    dev->i2c = i2c;
    dev->addr = addr;
    dev->vref = vref;
    dev->current_code = 0;

    printf("MCP4726: Initialized at address 0x%02X, Vref=%.2fV\n", addr, vref);
    return true;
}

/**
 * Set output voltage
 * Clamps voltage to valid range [0, Vref]
 * @param dev: DAC device
 * @param volts: Output voltage in volts
 * @return true if successful
 */
bool mcp4726_set_voltage(mcp4726_t *dev, float volts) {
    if (!dev) {
        return false;
    }

    // Clamp voltage to valid range
    if (volts < 0.0f) volts = 0.0f;
    if (volts > dev->vref) volts = dev->vref;

    // Convert voltage to DAC code (0-4095)
    uint16_t code = (uint16_t)((volts / dev->vref) * MCP4726_MAX_CODE);

    return mcp4726_set_code(dev, code);
}

/**
 * Set raw DAC code
 * Sends a fast-write command to the DAC
 * @param dev: DAC device
 * @param code: DAC code (0-4095)
 * @return true if successful
 */
bool mcp4726_set_code(mcp4726_t *dev, uint16_t code) {
    if (!dev) {
        return false;
    }

    // Clamp code to valid 12-bit range
    if (code > MCP4726_MAX_CODE) {
        code = MCP4726_MAX_CODE;
    }

    // Fast-write command format:
    // Byte 0: [C1 C0 PD1 PD0 D11 D10 D9 D8]  (C1:C0 = 00 for fast write)
    // Byte 1: [D7 D6 D5 D4 D3 D2 D1 D0]
    uint8_t buf[2];
    buf[0] = (code >> 8) & 0x0F;  // Upper 4 bits of 12-bit code
    buf[1] = code & 0xFF;          // Lower 8 bits

    int result = i2c_write_blocking(dev->i2c, dev->addr, buf, 2, false);
    
    if (result == PICO_ERROR_GENERIC) {
        printf("MCP4726: I2C write failed\n");
        return false;
    }

    dev->current_code = code;
    printf("MCP4726: Set code to 0x%03X (%.2fV)\n", code, (code / (float)MCP4726_MAX_CODE) * dev->vref);
    return true;
}

/**
 * Set power-down mode
 * @param dev: DAC device
 * @param mode: Power-down mode
 * @return true if successful
 */
bool mcp4726_set_powerdown(mcp4726_t *dev, mcp4726_pwrdn_mode_t mode) {
    if (!dev) {
        return false;
    }

    // Command format with power-down bits
    // Byte 0: [0 0 PD1 PD0 D11 D10 D9 D8]
    uint8_t buf[2];
    buf[0] = ((mode & 0x03) << 4) | ((dev->current_code >> 8) & 0x0F);
    buf[1] = dev->current_code & 0xFF;

    int result = i2c_write_blocking(dev->i2c, dev->addr, buf, 2, false);
    
    if (result == PICO_ERROR_GENERIC) {
        printf("MCP4726: I2C write failed\n");
        return false;
    }

    const char *modes[] = {"Normal", "1kΩ", "100kΩ", "500kΩ"};
    printf("MCP4726: Power-down mode set to %s\n", modes[mode]);
    return true;
}

/**
 * Read DAC code from EEPROM
 * @param dev: DAC device
 * @param code: Pointer to store the code
 * @return true if successful
 */
bool mcp4726_read_eeprom(mcp4726_t *dev, uint16_t *code) {
    if (!dev || !code) {
        return false;
    }

    uint8_t buf[3];
    
    int result = i2c_read_blocking(dev->i2c, dev->addr, buf, 3, false);
    
    if (result == PICO_ERROR_GENERIC) {
        printf("MCP4726: I2C read failed\n");
        return false;
    }

    // Extract DAC code from response
    // Response format: [POR/BUSY, PWRDN1 PWRDN0 D11 D10 D9 D8, D7-D0]
    *code = ((buf[1] & 0x0F) << 8) | buf[2];
    dev->current_code = *code;
    
    printf("MCP4726: Read EEPROM code 0x%03X\n", *code);
    return true;
}

/**
 * Get current DAC code
 * @param dev: DAC device
 * @return Current code (0-4095)
 */
uint16_t mcp4726_get_current_code(mcp4726_t *dev) {
    return dev ? dev->current_code : 0;
}

/**
 * Get current output voltage
 * @param dev: DAC device
 * @return Output voltage in volts
 */
float mcp4726_get_voltage(mcp4726_t *dev) {
    if (!dev) {
        return 0.0f;
    }
    return (dev->current_code / (float)MCP4726_MAX_CODE) * dev->vref;
}
