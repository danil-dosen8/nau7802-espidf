#pragma once

#include "driver/i2c_master.h"
#include "esp_check.h"
#include <optional>
#include "freertos/FreeRTOS.h"

namespace nau7802 {
    constexpr i2c_device_config_t nau7802_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x2A,
        .scl_speed_hz = 100000,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false
        }
    };
    constexpr uint8_t _PU_DEFAULT = 0xAE;
    constexpr uint8_t _ADC_DEFAULT = 0x30;

    template <typename T>
    uint8_t _bit(T value) {
        return 0b00000001 << static_cast<uint8_t>(value);
    };

    template <typename T>
    uint8_t _int(T value) {
        return static_cast<uint8_t>(value);
    };

    enum class REG : uint8_t {
        _PU_CTRL = 0x00,
        _CTRL1 = 0x01,
        _CTRL2 = 0x02,
        _OCAL1_B2 = 0x03,
        _OCAL1_B1 = 0x04,
        _OCAL1_B0 = 0x05,
        _GCAL1_B3 = 0x06,
        _GCAL1_B2 = 0x07,
        _GCAL1_B1 = 0x08,
        _GCAL1_B0 = 0x09,
        _OCAL2_B2 = 0x0A,
        _OCAL2_B1 = 0x0B,
        _OCAL2_B0 = 0x0C,
        _GCAL2_B3 = 0x0D,
        _GCAL2_B2 = 0x0E,
        _GCAL2_B1 = 0x0F,
        _GCAL2_B0 = 0x10,
        _I2C_CTRL = 0x11,
        _ADCO_B2 = 0x12,
        _ADCO_B1 = 0x13,
        _ADCO_B0 = 0x14,
        _OTP_B1 = 0x15,
        _OTP_B0 = 0x16,
        _RDC = 0x1F
    };

        enum class _PU_CTRL : uint8_t {
            _AVDDS = 7,
            _OSCS = 6,
            _CR = 5,
            _CS = 4,
            _PUR = 3,
            _PUA = 2,
            _PUD = 1,
            _RR = 0
        };

        enum class _CTRL1 : uint8_t {
            _CRP = 7,
            _DRDY_SEL = 6,
            _VLDO_2 = 5,
            _VLDO_1 = 4,
            _VLDO_0 = 3,
            _GAIN_2 = 2,
            _GAIN_1 = 1,
            _GAIN_0 = 0
        };

            enum class _LDO : uint8_t {
                _2V4 = 0b111,
                _2V7 = 0b110,
                _3V0 = 0b101,
                _3V3 = 0b100,
                _3V6 = 0b011,
                _3V9 = 0b010,
                _4V2 = 0b001,
                _4V5 = 0b000
            };

            enum class _GAIN : uint8_t {
                _128 = 0b111,
                _64 = 0b110,
                _32 = 0b101,
                _16 = 0b100,
                _8 = 0b011,
                _4 = 0b010,
                _2 = 0b001,
                _1 = 0b000
            };
        
        
        enum class _CTRL2 : uint8_t {
            _CHS = 7,
            _CRS_B2 = 6,
            _CRS_B1 = 5,
            _CRS_B0 = 4,
            _CAL_ERR = 3,
            _CALS = 2,
            _CALMOD_B1 = 1,
            _CALMOD_B0 = 0
        };

            enum class _CRS : uint8_t {
                _320SPS = 0b111,
                _80SPS = 0b011,
                _40SPS = 0b010,
                _20SPS = 0b001,
                _10SPS = 0b000
            };

            enum class _CALMOD : uint8_t {
                _GCS = 0b11,
                _OCS = 0b10,
                _OCI = 0b00
            };
        
        enum class _I2C_CTRL : uint8_t {
            _CRSD = 7,
            _FRD = 6,
            _SPE = 5,
            _WPD = 4,
            _SI = 3,
            _BOPGA = 2,
            _TS  = 1,
            _BGPCP = 0
        };
};

class NAU7802 {
    public:
    NAU7802(int _timeout);

    ~NAU7802();

    esp_err_t init(i2c_master_bus_config_t i2c_bus_config, bool new_bus);

    esp_err_t setLDO(nau7802::_LDO ldo);

    esp_err_t setGAIN(nau7802::_GAIN gain);

    esp_err_t setCRS(nau7802::_CRS sample_rate);

    esp_err_t calibrate(std::optional<nau7802::_CALMOD> cal_mode = std::nullopt);

    esp_err_t check_calibrate(bool *r);

    esp_err_t calibrate_good(bool *r);

    esp_err_t read_data(int32_t *val);

    esp_err_t check_data(bool *r);

    esp_err_t select_channel(bool channel);

    esp_err_t enable();

    esp_err_t disable();

    private:
    esp_err_t set_bit(nau7802::REG reg, uint8_t bit);

    esp_err_t clear_bit(nau7802::REG reg, uint8_t bit);

    esp_err_t read_bit(nau7802::REG reg, uint8_t bit, bool* r);

    esp_err_t read(nau7802::REG reg, uint8_t *rb, size_t rb_size = 1);

    esp_err_t write(nau7802::REG reg, uint8_t wb);

    i2c_master_bus_handle_t i2c_bus = nullptr;
    i2c_master_dev_handle_t i2c_dev = nullptr;
    int timeout;
};
