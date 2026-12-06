#include "soil_moisture.hpp"
#include <zephyr/drivers/pwm.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(soil, LOG_LEVEL_INF);

namespace soil{
    //converts percentage into integer percentage * 100 (100% = 10000)
    constexpr uint16_t operator ""_moist(long double v)
    {
	return uint16_t(v * 100);
    }

    //converts percentage into integer percentage * 100 (100% = 10000)
    constexpr uint16_t operator ""_moist(unsigned long long v)
    {
	return uint16_t(v * 100);
    }

    static const struct device *const pwm_dev = DEVICE_DT_GET(DT_NODELABEL(pwm20));
    static constexpr uint32_t kPWM_PERIOD_NS = 500;//1/2*10^6
    static constexpr uint32_t kPWM_PULSE_NS = kPWM_PERIOD_NS / 2;
    constexpr uint32_t kMoistureMesaureDurationUS = 50;//50 microseconds

    static config_t g_Cfg;
    static calibration_type_t soil_moisture_calibration_param = {};

    static void do_soil_moisture_calibration(struct k_work *work);
    static void do_soil_moisture_measure(struct k_work *work);
    K_WORK_DELAYABLE_DEFINE(soil_moisture_measure_work, do_soil_moisture_measure);
    static struct k_work calibrate_soil_moisture_sensor_work;

    std::expected<void, int> setup(config_t cfg)
    {
	if (!cfg.soil_adc_channel) return std::unexpected(-EINVAL);
	if (!cfg.pCalibrationData) return std::unexpected(-EINVAL);
	if (!cfg.measure_vdd) return std::unexpected(-EINVAL);

	if (!adc_is_ready_dt(cfg.soil_adc_channel))
	{
	    LOG_ERR("ADC channel is not ready");
	    return std::unexpected(-ENODEV);
	}
	int err = adc_channel_setup_dt(cfg.soil_adc_channel);
	if (err < 0)
	{
	    LOG_ERR("Failed to setup ADC channel: %d", err);
	    return std::unexpected(err);
	}

	g_Cfg = cfg;
	k_work_init(&calibrate_soil_moisture_sensor_work, do_soil_moisture_calibration);
	k_work_init_delayable(&soil_moisture_measure_work, do_soil_moisture_measure);
	return {};
    }

    void interval_updated(uint16_t interval)
    {
	k_work_reschedule(&soil_moisture_measure_work, K_MSEC(interval * 100));
    }

    void start()
    {
	k_work_reschedule(&soil_moisture_measure_work, K_NO_WAIT);
    }

    void stop()
    {
	k_work_cancel_delayable(&soil_moisture_measure_work);
    }

    void calibrate(calibration_type_t type)
    {
	soil_moisture_calibration_param = type;
	k_work_submit(&calibrate_soil_moisture_sensor_work);
    }

    std::expected<int32_t, int> measure_soil_moisture_raw()
    {
	uint16_t buf;
	struct adc_sequence sequence = {
	    .buffer = &buf,
	    /* buffer size in bytes, not number of samples */
	    .buffer_size = sizeof(buf),
	};
	(void)adc_sequence_init_dt(g_Cfg.soil_adc_channel, &sequence);
	pwm_set(pwm_dev, 0, kPWM_PERIOD_NS, kPWM_PULSE_NS, 0);//turn on
	zbm::tools::scope_exit_t reset_pwm_on_leave = []{
	    pwm_set(pwm_dev, 0, kPWM_PERIOD_NS, 0, 0);//turn off
	};

	k_busy_wait(kMoistureMesaureDurationUS);
	int err = adc_read_dt(g_Cfg.soil_adc_channel, &sequence);
	if (err == 0)
	{
	    int32_t moistVoltage = (int32_t)buf;
	    adc_raw_to_millivolts_dt(g_Cfg.soil_adc_channel,
		    &moistVoltage);
	    return moistVoltage;
	}
	return std::unexpected(err);
    }

    static void do_soil_moisture_measure(struct k_work *work)
    {
	zbm::tools::scope_exit_t reschedule_on_leave = []{
	    auto timeout = g_Cfg.pSensorCtrl ? K_MSEC(g_Cfg.pSensorCtrl->internal_measurements_interval * 100) : K_MSEC(kDefaultSoilMoistureMeasurementIntervals * 100);
	    k_work_reschedule(&soil_moisture_measure_work, timeout);
	};

	int32_t batteryVoltage;
	if (auto r = g_Cfg.measure_vdd())
	    batteryVoltage = *r;
	else
	{
	    LOG_INF("Failed to obtain VDD with %d", r.error());
	}
	auto moisture_raw = measure_soil_moisture_raw();
	if (moisture_raw)
	{
	    int32_t moistVoltage = *moisture_raw;
	    uint16_t measuredPercentage = uint16_t(int(moistVoltage) * 100_moist / batteryVoltage);
	    uint16_t low = g_Cfg.pCalibrationData->water_wet_percentage;
	    uint16_t hi = g_Cfg.pCalibrationData->air_dry_percentage;
	    if (low > hi) 
	    {
		std::swap(low, hi);//to make sure we don't get weird numbers. although the fact of such values is ofc wrong
		LOG_WRN("wet > dry! wet=%d; dry=%d", low, hi);
	    }
	    uint16_t clampedPercentage = std::clamp(measuredPercentage, low, hi);
	    uint16_t range = hi - low;
	    if (!range) 
	    {
		range = 1;//avoiding div by zero
		LOG_WRN("got zero range! wet=dry=%d", low);
	    }
	    uint16_t soilMoisture = 100_moist - ((clampedPercentage - low) * 100_moist / range);//it's inverted

	    LOG_INF("measured soil moisture as %d; calculated as %.2f\r\n", measuredPercentage, double(soilMoisture) / 100.);
	    if (g_Cfg.measurement_cb)
		g_Cfg.measurement_cb(soilMoisture);
	}else
	{
	    LOG_ERR("Failed to measure moisture raw voltage: %d", moisture_raw.error());
	}
    }

    static void do_soil_moisture_calibration(struct k_work *work)
    {
	//depending on the param: measure, update
	int32_t batteryVoltage;
	if (auto r = g_Cfg.measure_vdd())
	    batteryVoltage = *r;
	else //invalid
	{
	    LOG_ERR("Failed to measure battery with %d", r.error());
	    return;
	}

	auto moisture_raw = measure_soil_moisture_raw();
	if (moisture_raw)
	{
	    int32_t moistVoltage = *moisture_raw;
	    uint16_t measuredPercentage = uint16_t(int(moistVoltage) * 100_moist / batteryVoltage);
	    auto &dry = g_Cfg.pCalibrationData->air_dry_percentage;
	    auto &wet = g_Cfg.pCalibrationData->water_wet_percentage;
	    switch(soil_moisture_calibration_param)
	    {
		case calibration_type_t::Dry:
		    dry = std::clamp(measuredPercentage, 1_moist/*1%*/, 100_moist/*100%*/);
		    LOG_INF("Calibrated dry to %d", dry);
		    if (dry < wet)
		    {
			wet = dry - 1_moist;//at least 1% range
			LOG_WRN("After dry calibration adjusted wet to %d", wet);
		    }
		    break;
		case calibration_type_t::Wet:
		    wet = std::clamp(measuredPercentage, 0_moist/*1%*/, 99_moist/*99%*/);
		    LOG_INF("Calibrated wet to %d", wet);
		    if (dry < wet)
		    {
			dry = wet + 1_moist;//at least 1% range
			LOG_WRN("After wet calibration adjusted dry to %d", dry);
		    }
		    break;
		default:
		    LOG_ERR("Unknown calibration type: %d", (int)soil_moisture_calibration_param);
		    return;//not updating anything, returning
	    }
	    //let's update measurements according to the new calibrated value
	    k_work_reschedule(&soil_moisture_measure_work, K_NO_WAIT);
	    //save new configuration
	    if (g_Cfg.calibration_cb)
		g_Cfg.calibration_cb();
	}else
	{
	    LOG_ERR("Failed to measure moisture raw voltage for calibration: %d", moisture_raw.error());
	}
    }

}
