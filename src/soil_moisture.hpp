#ifndef SOIL_MOISTURE_HPP_
#define SOIL_MOISTURE_HPP_

#include <zephyr/kernel.h>
#include <nrfzbmcpp/zbm.hpp>
#include <nrfzbmcpp/zcl/zbm_zcl_power_config_tools.hpp>
#include <nrfzbmcpp/misc_zc/zbm_misc_zc_sensor_ctrl.hpp>

namespace soil{
    constexpr zb_time_t kDefaultSoilMoistureMeasurementIntervals = 10 * 1000;//10s

    enum class calibration_type_t: uint32_t
    {
        Dry,
        Wet
    };

    struct calibration_data_t
    {
        uint16_t air_dry_percentage = 9000;//in percentage * 100 (e.g. 90% = 90 * 100 = 9000)
        uint16_t water_wet_percentage = 5000;//in percentage * 100 (e.g. 90% = 90 * 100 = 9000)
    };

    using on_calibration_changed_cb_t = void(*)();
    using on_measurement_done_cb_t = void(*)(uint16_t);
    using measure_vdd_cb_t = std::expected<int32_t, int>(*)();

    struct config_t
    {
        const struct adc_dt_spec *soil_adc_channel = nullptr;
        calibration_data_t *pCalibrationData = nullptr;
        zbm::misc_zc::sensor_ctrl_t *pSensorCtrl = nullptr;
        measure_vdd_cb_t measure_vdd = nullptr;
        on_measurement_done_cb_t measurement_cb = nullptr;
        on_calibration_changed_cb_t calibration_cb = nullptr;
    };

    std::expected<void, int> setup(config_t cfg);
    void interval_updated(uint16_t interval);
    void start();
    void stop();
    void calibrate(calibration_type_t type);
}

#endif
