#include "ina2xx_slave.h"
#include <stdio.h>
#include "pico/i2c_slave.h"

// Global device pointer for IRQ handler
ina2xx_slave_t *g_ina2xx_device = NULL;

// Internal state tracking
static struct
{
    uint8_t byte_count;
    uint8_t data_buffer[2];
} i2c_state;

/**
 * Internal I2C slave handler
 */
void ina2xx_slave_irq_handler(i2c_inst_t *i2c, i2c_slave_event_t event)
{
    if (!g_ina2xx_device)
        return;

    ina2xx_slave_t *dev = g_ina2xx_device;

    switch (event)
    {
    case I2C_SLAVE_RECEIVE: // Master (Pixhawk) is writing to us
        if (!dev->pointer_written)
        {
            // First byte is the register pointer
            dev->reg_pointer = i2c_read_byte_raw(i2c);
            dev->pointer_written = true;
            i2c_state.byte_count = 0;
            printf("[I2C RX] Register pointer: 0x%02X\n", dev->reg_pointer);
        }
        else
        {
            // Subsequent bytes are data (INA226 uses 16-bit registers, MSB first)
            if (i2c_state.byte_count < 2)
            {
                i2c_state.data_buffer[i2c_state.byte_count++] = i2c_read_byte_raw(i2c);
                printf("[I2C RX] Byte %d: 0x%02X\n", i2c_state.byte_count, i2c_state.data_buffer[i2c_state.byte_count - 1]);
            }
        }
        break;

    case I2C_SLAVE_REQUEST: // Master (Pixhawk) is reading from us
    {
        uint16_t reg_value = 0;

        // Determine which register to send based on current pointer
        switch (dev->reg_pointer)
        {
        case INA2XX_REG_CONFIG:
            reg_value = dev->config;
            break;
        case INA2XX_REG_SHUNT_VOLTAGE:
            reg_value = dev->shunt_voltage;
            printf("INA2XX: Reading SHUNT_VOLTAGE 0x%04X (raw=%d, %.9fV, calculated=%.2fA at Rshunt=0.01)\n",
                   reg_value, (int16_t)reg_value, (int16_t)reg_value * 0.0000025f,
                   ((int16_t)reg_value * 0.0000025f) / 0.01f);
            break;
        case INA2XX_REG_BUS_VOLTAGE:
            reg_value = dev->bus_voltage;
            break;
        case INA2XX_REG_POWER:
            reg_value = dev->power;
            break;
        case INA2XX_REG_CURRENT:
            reg_value = dev->current;
            printf("INA2XX: Reading CURRENT 0x%04X (raw=%d, LSB=%.9f, calculated=%.2fA)\n",
                   reg_value, (int16_t)reg_value, dev->current_lsb, (int16_t)reg_value * dev->current_lsb);
            break;
        case INA2XX_REG_CALIBRATION:
            reg_value = dev->calibration;
            printf("INA2XX: Reading CALIBRATION 0x%04X\n", reg_value);
            break;
        case INA2XX_REG_MASK_ENABLE:
            reg_value = dev->mask_enable;
            break;
        case INA2XX_REG_ALERT_LIMIT:
            reg_value = dev->alert_limit;
            break;
        case INA2XX_REG_MANUFACTURER_ID:
            reg_value = INA2XX_MANUFACTURER_ID;
            break;
        case INA2XX_REG_DIE_ID:
            reg_value = INA2XX_DIE_ID;
            break;
        default:
            reg_value = 0;
            break;
        }

        // Send MSB or LSB depending on byte position
        if (i2c_state.byte_count == 0)
        {
            i2c_write_byte_raw(i2c, (reg_value >> 8) & 0xFF); // MSB
            i2c_state.byte_count = 1;
        }
        else
        {
            i2c_write_byte_raw(i2c, reg_value & 0xFF); // LSB
            i2c_state.byte_count = 0;
            dev->reg_pointer++; // Auto-increment for sequential reads
        }
    }
    break;

    case I2C_SLAVE_FINISH: // Transaction complete
        // Process any received data
        if (dev->pointer_written && i2c_state.byte_count == 2)
        {
            // Received a 16-bit register write
            uint16_t value = (i2c_state.data_buffer[0] << 8) | i2c_state.data_buffer[1];
            printf("[I2C FINISH] Register 0x%02X = 0x%04X (byte_count=%d)\n", dev->reg_pointer, value, i2c_state.byte_count);

            // Update the register
            switch (dev->reg_pointer)
            {
            case INA2XX_REG_CONFIG:
                dev->config = value;
                printf("  -> INA2XX: Config updated to 0x%04X\n", value);
                break;
            case INA2XX_REG_CALIBRATION:
                dev->calibration = value;
                printf("  -> INA2XX: Calibration set to 0x%04X (decimal: %d)\n", value, value);
                // Recalculate current_lsb based on calibration
                // Formula: Current_LSB = 0.00512 / (Calibration_Register × R_shunt)
                if (value > 0)
                {
                    float old_lsb = dev->current_lsb;
                    dev->current_lsb = 0.00512f / ((float)value * dev->shunt_resistor);
                    printf("     Current_LSB changed: %.9f -> %.9f (ratio: %.2fx)\n",
                           old_lsb, dev->current_lsb, dev->current_lsb / old_lsb);
                    printf("     New Current_LSB: %.9f A/bit\n", dev->current_lsb);

                    // IMPORTANT: Recalculate current register with new LSB
                    int32_t raw = (int32_t)(dev->actual_current_amps / dev->current_lsb);
                    if (raw < -32768)
                        raw = -32768;
                    if (raw > 32767)
                        raw = 32767;
                    dev->current = (uint16_t)raw;

                    // CRITICAL: Also update shunt_voltage to match current (Linux driver behavior)
                    dev->shunt_voltage = dev->current;

                    // Recalculate power register with new LSB
                    float power = dev->actual_bus_voltage * dev->actual_current_amps;
                    dev->power = (uint16_t)(power / (25.0f * dev->current_lsb));

                    printf("     Updated current register to 0x%04X (%.2fA)\n", dev->current, dev->actual_current_amps);
                    printf("     Updated shunt_voltage register to 0x%04X (same as current)\n", dev->shunt_voltage);
                }
                else
                {
                    printf("     Invalid calibration value\n");
                }
                break;
            case INA2XX_REG_MASK_ENABLE:
                dev->mask_enable = value;
                printf("  -> Mask/Enable: 0x%04X\n", value);
                break;
            case INA2XX_REG_ALERT_LIMIT:
                dev->alert_limit = value;
                printf("  -> Alert Limit: 0x%04X\n", value);
                break;
            default:
                printf("  -> Write to reg 0x%02X = 0x%04X\n", dev->reg_pointer, value);
                break;
            }

            // Call user callback if set
            if (dev->on_data_received)
            {
                dev->on_data_received(dev->reg_pointer, value);
            }
        }
        else if (dev->pointer_written)
        {
            printf("[I2C FINISH] Incomplete write: byte_count=%d (expected 2 for register write)\n", i2c_state.byte_count);
        }

        // Reset state for next transaction
        dev->pointer_written = false;
        i2c_state.byte_count = 0;
        break;

    default:
        break;
    }
}

/**
 * Initialize INA2XX slave emulator
 */
bool ina2xx_slave_init(ina2xx_slave_t *dev, i2c_inst_t *i2c, uint8_t addr, float shunt_resistor)
{
    if (!dev || !i2c)
    {
        printf("INA2XX: Invalid parameters\n");
        return false;
    }

    dev->i2c = i2c;
    dev->addr = addr;
    dev->shunt_resistor = shunt_resistor;

    // Initialize registers with default values
    dev->config = INA2XX_CONFIG_DEFAULT;
    dev->shunt_voltage = 0;
    dev->bus_voltage = 0;
    dev->power = 0;
    dev->current = 0;
    dev->calibration = 2048; // INA226 standard calibration value
    dev->mask_enable = 0;
    dev->alert_limit = 0;

    dev->reg_pointer = 0;
    dev->pointer_written = false;
    dev->on_data_received = NULL;

    // Initialize actual value storage
    dev->actual_current_amps = 0.0f;
    dev->actual_bus_voltage = 0.0f;

    // Calculate current LSB using INA226 formula with standard calibration
    // Formula: Current_LSB = 0.00512 / (Calibration_Register × R_shunt)
    // With calibration = 2048 and typical R_shunt = 0.01Ω:
    // Current_LSB = 0.00512 / (2048 × 0.01) = 0.00025 A/bit (0.25 mA/bit)
    dev->current_lsb = 0.00512f / (2048.0f * shunt_resistor);

    // Set global pointer for IRQ handler
    g_ina2xx_device = dev;

    // Initialize I2C slave mode
    i2c_slave_init(i2c, addr, &ina2xx_slave_irq_handler);

    printf("INA2XX Slave: Initialized at address 0x%02X\n", addr);
    printf("  Shunt resistor: %.4f Ω\n", shunt_resistor);
    printf("  Current LSB: %.6f A/bit\n", dev->current_lsb);

    return true;
}

/**
 * Set bus voltage reading
 */
void ina2xx_slave_set_bus_voltage(ina2xx_slave_t *dev, float voltage)
{
    if (!dev)
        return;

    // Store actual voltage
    dev->actual_bus_voltage = voltage;

    // INA226: Bus voltage LSB = 1.25 mV/bit
    // Register value = voltage / 0.00125
    int32_t raw = (int32_t)(voltage / 0.00125f);

    // Clamp to 16-bit range
    if (raw < 0)
        raw = 0;
    if (raw > 0xFFFF)
        raw = 0xFFFF;

    dev->bus_voltage = (uint16_t)raw;

    // Recalculate power (Power = Bus_Voltage × Current)
    float power = voltage * dev->actual_current_amps;
    // Power LSB = 25 × Current_LSB
    dev->power = (uint16_t)(power / (25.0f * dev->current_lsb));
}

/**
 * Set current reading
 */
void ina2xx_slave_set_current(ina2xx_slave_t *dev, float current)
{
    if (!dev)
        return;

    // Store the actual current value
    dev->actual_current_amps = current;

    // Current register = current / current_lsb
    int32_t raw = (int32_t)(current / dev->current_lsb);

    // Clamp to 16-bit signed range
    if (raw < -32768)
        raw = -32768;
    if (raw > 32767)
        raw = 32767;

    dev->current = (uint16_t)raw;

    printf("INA2XX: Set current to %.2fA (LSB=%.9f, register=0x%04X, raw=%d)\n",
           current, dev->current_lsb, dev->current, (int16_t)raw);

    // CRITICAL: Set shunt voltage register to the SAME VALUE as current register
    // This ensures ArduPilot reads consistent values from either register
    dev->shunt_voltage = dev->current;

    // Calculate shunt voltage in volts for reference only
    float shunt_v = current * dev->shunt_resistor;
    printf("  Shunt voltage: %.6fV (set register to match current raw value 0x%04X)\n", shunt_v, dev->current);

    // Recalculate power
    float power = dev->actual_bus_voltage * current;
    dev->power = (uint16_t)(power / (25.0f * dev->current_lsb));
}

/**
 * Set shunt voltage
 */
void ina2xx_slave_set_shunt_voltage(ina2xx_slave_t *dev, float voltage)
{
    if (!dev)
        return;

    // INA226: Shunt voltage LSB = 2.5 µV/bit
    // Register value = voltage / 0.0000025
    int32_t raw = (int32_t)(voltage / 0.0000025f);

    // Clamp to 16-bit signed range
    if (raw < -32768)
        raw = -32768;
    if (raw > 32767)
        raw = 32767;

    dev->shunt_voltage = (uint16_t)raw;
}

/**
 * Get bus voltage
 */
float ina2xx_slave_get_bus_voltage(ina2xx_slave_t *dev)
{
    if (!dev)
        return 0.0f;
    return dev->bus_voltage * 0.00125f; // 1.25 mV/bit
}

/**
 * Get current
 */
float ina2xx_slave_get_current(ina2xx_slave_t *dev)
{
    if (!dev)
        return 0.0f;
    return dev->actual_current_amps; // Return the actual stored value, not calculated from register
}

/**
 * Set callback for data received
 */
void ina2xx_slave_set_callback(ina2xx_slave_t *dev, void (*callback)(uint8_t reg, uint16_t value))
{
    if (!dev)
        return;
    dev->on_data_received = callback;
}
