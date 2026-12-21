#include "nau7802.h"

static const char *TAG = "NAU7802";

NAU7802::NAU7802(int _timeout) : timeout(_timeout) {}

NAU7802::~NAU7802() {
    if (i2c_dev != nullptr) i2c_master_bus_rm_device(i2c_dev);
    if (i2c_bus != nullptr) i2c_del_master_bus(i2c_bus);
}

esp_err_t NAU7802::init(i2c_master_bus_config_t i2c_bus_config, bool new_bus) {
    using namespace nau7802;
    if (new_bus) {
        ESP_RETURN_ON_ERROR(i2c_new_master_bus(&i2c_bus_config, &i2c_bus), TAG, "Failed to create new i2c bus");
    } else {
        ESP_RETURN_ON_ERROR(i2c_master_get_bus_handle(i2c_bus_config.i2c_port, &i2c_bus), TAG, "Failed to get i2c bus");
    }

    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(i2c_bus, &nau7802_config, &i2c_dev), TAG, "Failed to add NAU7802 device to i2c");
    ESP_RETURN_ON_ERROR(set_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_RR)), TAG, "Failed to set reset bit");
    ESP_RETURN_ON_ERROR(clear_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_RR)), TAG, "Failed to clear reset bit");
    ESP_RETURN_ON_ERROR(set_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_PUD)), TAG, "Failed to set PUD bit");
    vTaskDelay(pdMS_TO_TICKS(1));
    bool pwr_bit;
    ESP_RETURN_ON_ERROR(read_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_PUR), &pwr_bit), TAG, "Failed to read PUR bit");
    if (!pwr_bit) return ESP_FAIL;
    ESP_RETURN_ON_ERROR(write(REG::_PU_CTRL, _PU_DEFAULT), TAG, "Failed to write PU_CTRL default ESP_OK");
    ESP_RETURN_ON_ERROR(write(REG::_OTP_B1, _ADC_DEFAULT), TAG, "Failed to write ADC default ESP_OK");     
    return ESP_OK;
}

esp_err_t NAU7802::setLDO(nau7802::_LDO ldo) {
    using namespace nau7802;
    uint8_t ldo_val = _int(ldo);
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(REG::_CTRL1, &reg_val), TAG, "Failed to read REG: _CTRL1");
    uint8_t bitmask = _bit(_CTRL1::_VLDO_2) | _bit(_CTRL1::_VLDO_1) | _bit(_CTRL1::_VLDO_0);
    reg_val &= (~bitmask);
    reg_val |= (ldo_val << _int(_CTRL1::_VLDO_0));
    ESP_RETURN_ON_ERROR(write(REG::_CTRL1, reg_val), TAG, "Failed to write REG: _CTRL1");
    return ESP_OK;
}

esp_err_t NAU7802::setGAIN(nau7802::_GAIN gain) {
    using namespace nau7802;
    uint8_t gain_val = _int(gain);
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(REG::_CTRL1, &reg_val), TAG, "Failed to read REG: _CTRL1");
    uint8_t bitmask = _bit(_CTRL1::_GAIN_2) | _bit(_CTRL1::_GAIN_1) | _bit(_CTRL1::_GAIN_0);
    reg_val &= (~bitmask);
    reg_val |= (gain_val << _int(_CTRL1::_GAIN_0));
    ESP_RETURN_ON_ERROR(write(REG::_CTRL1, reg_val), TAG, "Failed to write REG: _CTRL1");
    return ESP_OK;
}

esp_err_t NAU7802::setCRS(nau7802::_CRS sample_rate) {
    using namespace nau7802;
    uint8_t spr_val = _int(sample_rate);
    uint8_t reg_val;    
    ESP_RETURN_ON_ERROR(read(REG::_CTRL2, &reg_val), TAG, "Failed to read REG: _CTRL2");
    uint8_t bitmask = _bit(_CTRL2::_CRS_B2) | _bit(_CTRL2::_CRS_B1) | _bit(_CTRL2::_CRS_B0);
    reg_val &= (~bitmask);
    reg_val |= (spr_val << _int(_CTRL2::_CRS_B0));
    ESP_RETURN_ON_ERROR(write(REG::_CTRL2, reg_val), TAG, "Failed to write REG: _CTRL2");
    return ESP_OK;
}

esp_err_t NAU7802::calibrate(std::optional<nau7802::_CALMOD> cal_mode) {
    using namespace nau7802;
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(REG::_CTRL2, &reg_val), TAG, "Failed to read REG: _CTRL2");
    if (cal_mode != std::nullopt) {
        uint8_t cal_val = _int(*cal_mode);
        uint8_t bitmask = _bit(_CTRL2::_CALMOD_B1) | _bit(_CTRL2::_CALMOD_B0);
        reg_val &= (~bitmask);
        reg_val |= (cal_val << _int(_CTRL2::_CALMOD_B0));
        ESP_RETURN_ON_ERROR(write(REG::_CTRL2, reg_val), TAG, "");
    }
    ESP_RETURN_ON_ERROR(set_bit(REG::_CTRL2, _bit(_CTRL2::_CALS)), TAG, "Failed to set REG: _CTRL2 - BIT: _CALS");
    return ESP_OK;
}

esp_err_t NAU7802::check_calibrate(bool *r) {
    using namespace nau7802;    
    ESP_RETURN_ON_ERROR(read_bit(REG::_CTRL2, _bit(_CTRL2::_CALS), r), TAG, "Failed to read REG: _CTRL2 - BIT: _CALS");
    *r = !*r;
    return ESP_OK;
}

esp_err_t NAU7802::calibrate_good(bool *r) {
    using namespace nau7802;    
    ESP_RETURN_ON_ERROR(read_bit(REG::_CTRL2, _bit(_CTRL2::_CAL_ERR), r), TAG, "Failed to read REG: _CTRL2 - BIT: _CAL_ERR");
    *r = !*r;
    return ESP_OK;
}

esp_err_t NAU7802::read_data(int32_t *val) {
    using namespace nau7802;
    uint8_t reg_val[3];
    ESP_RETURN_ON_ERROR(read(REG::_ADCO_B2, reg_val, 3), TAG, "Failed to read REG: _ADC_B2");
    *val = ((int32_t)reg_val[0] << 16) | ((int32_t)reg_val[1] << 8) | (int32_t)reg_val[2];
    if (*val & 0x800000) {
        *val |= 0xFF000000;
    }
    return ESP_OK;
}

esp_err_t NAU7802::check_data(bool *r) {
    using namespace nau7802;
    ESP_RETURN_ON_ERROR(read_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_CR), r), TAG, "Failed to read REG: _PU_CTRL - BIT: _CR");
    return ESP_OK;
}

esp_err_t NAU7802::select_channel(bool channel) {
    using namespace nau7802;
    ESP_RETURN_ON_ERROR(channel ? set_bit(REG::_CTRL2, _bit(_CTRL2::_CHS)) : clear_bit(REG::_CTRL2, _bit(_CTRL2::_CHS)), TAG, "Failed to write REG: _CTRL2 - BIT: _CHS");
    return ESP_OK;
}

esp_err_t NAU7802::enable() {
    using namespace nau7802;
    ESP_RETURN_ON_ERROR(set_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_PUD)), TAG, "Failed to set REG: _PU_CTRL - BIT: _PUD");
    vTaskDelay(pdMS_TO_TICKS(1));
    ESP_RETURN_ON_ERROR(set_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_PUA)), TAG, "Failed to set REG: _PU_CTRL - BIT: _PUA");
    ESP_RETURN_ON_ERROR(set_bit(REG::_PU_CTRL, _bit(_PU_CTRL::_CS)), TAG, "Failed to set REG: _PU_CTRL - BIT: _CS");
    return calibrate();
}

esp_err_t NAU7802::disable() {
    using namespace nau7802;
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(REG::_PU_CTRL, &reg_val), TAG, "Failed to read REG: _PU_CTRL");
    uint8_t bitmask = ~(_bit(_PU_CTRL::_PUD) | _bit(_PU_CTRL::_PUA) | _bit(_PU_CTRL::_CS));
    reg_val &= bitmask;
    ESP_RETURN_ON_ERROR(write(REG::_PU_CTRL, reg_val), TAG, "Failed to write REG: _PU_CTRL");
    return ESP_OK;
}

esp_err_t NAU7802::set_bit(nau7802::REG reg, uint8_t bit) {
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(reg, &reg_val), TAG, "set_bit READ failed");

    reg_val |= bit;
    ESP_RETURN_ON_ERROR(write(reg, reg_val), TAG, "set_bit WRITE failed");
    return ESP_OK;
}

esp_err_t NAU7802::clear_bit(nau7802::REG reg, uint8_t bit) {
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(reg, &reg_val), TAG, "clear_bit READ failed");
    reg_val &= (~bit);
    ESP_RETURN_ON_ERROR(write(reg, reg_val), TAG, "clear_bit WRITE failed");
    return ESP_OK;
}

esp_err_t NAU7802::read_bit(nau7802::REG reg, uint8_t bit, bool* r) {
    uint8_t reg_val;
    ESP_RETURN_ON_ERROR(read(reg, &reg_val), TAG, "read_bit READ failed");
    *r = reg_val & bit;
    return ESP_OK;
}

esp_err_t NAU7802::read(nau7802::REG reg, uint8_t *rb, size_t rb_size) {
    uint8_t _reg = static_cast<uint8_t>(reg);
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(i2c_dev, &_reg, 1, rb, rb_size, timeout), TAG, "transmit_receive failed");
    return ESP_OK;
}

esp_err_t NAU7802::write(nau7802::REG reg, uint8_t wb) {
    uint8_t write_buf[] = {static_cast<uint8_t>(reg), wb};
    ESP_RETURN_ON_ERROR(i2c_master_transmit(i2c_dev, write_buf, 2, timeout), TAG, "transmit failed");
    return ESP_OK;
}