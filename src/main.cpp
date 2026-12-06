/*
 * Copyright (c) 2023, Meta
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define FORCE_FMT
#define PRINTF_FUNC(...) printk(__VA_ARGS__)

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/settings/settings.h>
#include <zephyr/input/input.h>

#include <ram_pwrdn.h>

/**********************************************************************/
/* Zigbee                                                             */
/**********************************************************************/
#include <nrfzbmcpp/zbm.hpp>
#include "zb/zb_mem_cfg.hpp"
#include <nrfzbmcpp/zcl/zbm_zcl_basic.hpp>
#include <nrfzbmcpp/zcl/zbm_zcl_soil_moisture.hpp>
#include <nrfzbmcpp/zcl/zbm_zcl_power_config.hpp>
#include <nrfzbmcpp/zcl/zbm_zcl_power_config_tools.hpp>
#include <nrfzbmcpp/zcl/zbm_zcl_poll_ctrl.hpp>
#include <nrfzbmcpp/misc_zc/zbm_misc_zc_sensor_ctrl.hpp>

using namespace zbm::zcl::literals;

constexpr bool kDebug = false;

constexpr uint32_t kKeepAliveTimeout = 1000*60*80;//80min
constexpr zb_time_t kDefaultSoilMoistureMeasurementIntervals = 10 * 1000;//10s

constexpr auto kInitialCheckInInterval = 60_min_to_qs;
constexpr auto kInitialLongPollInterval = 70_min_to_qs;//this has to be big in order for the device not to perform permanent parent requests
constexpr zb_time_t kWakeUpLongPoll = 250;
constexpr zb_time_t kTurboPoll = 10000;
constexpr zb_time_t kWakeWindowDurationTicks  = ZB_MILLISECONDS_TO_BEACON_INTERVAL(10000);
constexpr uint32_t kMoistureMesaureDurationUS = 50;//50 microseconds

constexpr auto ZB_WAKEUP = INPUT_KEY_A;
constexpr auto ZB_FACTORY_RESET = INPUT_KEY_X;


/**********************************************************************/
/* Zigbee Declarations and Definitions                                */
/**********************************************************************/
static bool g_ZigbeeReady = false;

/* Manufacturer name (32 bytes). */
#define INIT_BASIC_MANUF_NAME      "SFINAE"

/* Model number assigned by manufacturer (32-bytes long string). */
#define INIT_BASIC_MODEL_ID        "SoilMoisture"


/* Device endpoint, used to receive light controlling commands. */
constexpr uint8_t kEP = 1;
constexpr uint16_t kDEV_ID = 0xDAAD;

zbm::cmd_handling_result_t calibrate_soil_sensor(uint32_t param);

struct ep1_t
{
    zbm::zcl::basic_names_t basic_attr;
    zbm::zcl::soil_moisture_basic_t soil_moisture;
    zbm::zcl::power_cfg_battery_info_t battery_info;
    zbm::zcl::poll_ctrl_auto_t poll_ctrl;
    zbm::misc_zc::sensor_ctrl_t sensor_ctrl;
};

struct internal_config_t
{
    uint16_t air_dry_percentage = 9000;//in percentage * 100 (e.g. 90% = 90 * 100 = 9000)
    uint16_t water_wet_percentage = 5000;//in percentage * 100 (e.g. 90% = 90 * 100 = 9000)
};

struct device_ctx_t
{
    [[=zbm::ep_a{.ep = kEP, .dev_id=kDEV_ID, .dev_ver=1}]]
    ep1_t ep1;
    internal_config_t cfg;
};

constexpr uint8_t kCurrentStreamingVersion = 1;
struct persistent_cfg_t
{
    uint8_t version = kCurrentStreamingVersion;
    uint8_t unused = 0;
    internal_config_t calibration_data;
    uint16_t measurement_interval_ms;
};

//attribute shortcuts for template arguments

/* Zigbee device application context storage. */
static constinit device_ctx_t dev_ctx = zbm::const_init_device<device_ctx_t
{
    .ep1={
	.basic_attr = {
	    {
		.zcl_version = ZB_ZCL_VERSION,
		.power_source = zbm::zcl::basic_min_t::PowerSource::Battery,
	    },
	    /*.manufacturer =*/ INIT_BASIC_MANUF_NAME,
	    /*.model =*/ INIT_BASIC_MODEL_ID,
	},
	.poll_ctrl = {
	    {//basic-auto
		{//basic
		    .check_in_interval = kInitialCheckInInterval,
		    .long_poll_interval = kInitialLongPollInterval
		}
	    }
	},
	.sensor_ctrl = {
	    .internal_measurements_interval_ms = kDefaultSoilMoistureMeasurementIntervals,
	    .calibrate = calibrate_soil_sensor
	}
    },
    .cfg = {}
}
>{}
;

using zbm_dev_t = zbm::device_full_t<^^dev_ctx>;
constinit static zbm_dev_t zb_ctx{};

//a shortcut for a convenient access
constinit static auto &zb_ep = zb_ctx.ep<kEP>();

static const constexpr auto kAttrMeasuredValue = ^^zbm::zcl::soil_moisture_basic_t::measured_value;
static const constexpr auto kAttrMeasurementInterval = ^^zbm::misc_zc::sensor_ctrl_t::internal_measurements_interval_ms;
/**********************************************************************/
/* Device defines                                                     */
/**********************************************************************/
//template<size_t N>
//auto as_print_dest(zbm::str_t<N> &str)
//{
//    return tools::BufferFormatter(str.name + 1, str.capacity());
//}

static const struct device *const pwm_dev = DEVICE_DT_GET(DT_NODELABEL(pwm20));
static constexpr uint32_t kPWM_PERIOD_NS = 500;//1/2*10^6
static constexpr uint32_t kPWM_PULSE_NS = kPWM_PERIOD_NS / 2;

#define DT_SPEC_AND_COMMA(node_id, prop, idx) \
	ADC_DT_SPEC_GET_BY_IDX(node_id, idx),

static const struct adc_dt_spec adc_channels[] = {
	DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), io_channels,
			     DT_SPEC_AND_COMMA)
};

static const struct adc_dt_spec soil_adc_channel = ADC_DT_SPEC_GET_BY_IDX(DT_PATH(zephyr_user), 1);

static constinit auto g_Battery = zbm::zcl::make_battery_measurements_block<{
    .maxBatteryVoltage = 3600,//mV
    .minBatteryVoltage = 1700,//mV
    .with_regulators = false,
    .disconnect_adc = false,
    .different_thread = true
}>(zb_ep, adc_channels, nullptr);

enum class calibration_type_t: uint32_t
{
    Dry,
    Wet
};
static struct k_work calibrate_soil_moisture_sensor_work;

static void do_soil_moisture_measure(struct k_work *work);
K_WORK_DELAYABLE_DEFINE(soil_moisture_measure_work, do_soil_moisture_measure);

void app_cfg_save_cb(zb_uint8_t unused);

std::expected<int32_t, int> measure_soil_moisture_raw()
{
    uint16_t buf;
    struct adc_sequence sequence = {
	.buffer = &buf,
	/* buffer size in bytes, not number of samples */
	.buffer_size = sizeof(buf),
    };
    (void)adc_sequence_init_dt(&soil_adc_channel, &sequence);
    pwm_set(pwm_dev, 0, kPWM_PERIOD_NS, kPWM_PULSE_NS, 0);//turn on
    zbm::tools::scope_exit_t reset_pwm_on_leave = []{
	pwm_set(pwm_dev, 0, kPWM_PERIOD_NS, 0, 0);//turn off
    };

    k_busy_wait(kMoistureMesaureDurationUS);
    int err = adc_read_dt(&soil_adc_channel, &sequence);
    if (err == 0)
    {
	int32_t moistVoltage = (int32_t)buf;
	adc_raw_to_millivolts_dt(&soil_adc_channel,
		&moistVoltage);
	return moistVoltage;
    }
    return std::unexpected(err);
}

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

static void do_soil_moisture_measure(struct k_work *work)
{
    g_Battery.update();
    auto moisture_raw = measure_soil_moisture_raw();
    if (moisture_raw.has_value())
    {
	int32_t moistVoltage = *moisture_raw;
	int32_t batteryVoltage = g_Battery.last_measured_voltage;
	uint16_t measuredPercentage = uint16_t(int(moistVoltage) * 100_moist / batteryVoltage);
	uint16_t low = dev_ctx.cfg.water_wet_percentage;
	uint16_t hi = dev_ctx.cfg.air_dry_percentage;
	if (low > hi) std::swap(low, hi);//to make sure we don't get weird numbers. although the fact of such values is ofc wrong
	uint16_t clampedPercentage = std::clamp(measuredPercentage, low, hi);
	uint16_t range = hi - low;
	if (!range) range = 1;//avoiding div by zero
	uint16_t soilMoisture = 100_moist - ((clampedPercentage - low) * 100_moist / range);//it's inverted

	printk("measured soil moisture as %d; calculated as %.2f\r\n", measuredPercentage, float(soilMoisture) / 100.f);
	static zbm::alarm_ext_16_t g_Callback;
	g_Callback.Setup([soilMoisture]{
	    zb_ep.template set<kAttrMeasuredValue>(soilMoisture);
	}, 0);
    }
    k_work_reschedule(&soil_moisture_measure_work, K_MSEC(dev_ctx.ep1.sensor_ctrl.internal_measurements_interval_ms));
}

static uint32_t soil_moisture_calibration_param = 0;
static void do_soil_moisture_calibration(struct k_work *work)
{
    //depending on the param: measure, update
    g_Battery.update();
    auto moisture_raw = measure_soil_moisture_raw();
    if (moisture_raw)
    {
	int32_t moistVoltage = *moisture_raw;
	int32_t batteryVoltage = g_Battery.last_measured_voltage;
	uint16_t measuredPercentage = uint16_t(int(moistVoltage) * 100_moist / batteryVoltage);
	switch((calibration_type_t)soil_moisture_calibration_param)
	{
	    case calibration_type_t::Dry:
		dev_ctx.cfg.air_dry_percentage = std::clamp(measuredPercentage, 1_moist/*1%*/, 100_moist/*100%*/);
		if (dev_ctx.cfg.air_dry_percentage < dev_ctx.cfg.water_wet_percentage)
		    dev_ctx.cfg.water_wet_percentage = dev_ctx.cfg.air_dry_percentage - 1_moist;//at least 1% range
		break;
	    case calibration_type_t::Wet:
		dev_ctx.cfg.water_wet_percentage = std::clamp(measuredPercentage, 0_moist/*1%*/, 99_moist/*99%*/);
		if (dev_ctx.cfg.air_dry_percentage < dev_ctx.cfg.water_wet_percentage)
		    dev_ctx.cfg.air_dry_percentage = dev_ctx.cfg.water_wet_percentage + 1_moist;//at least 1% range
		break;
	    default:
		return;//not updating anything, returning
	}
	//let's update measurements according to the new calibrated value
	k_work_reschedule(&soil_moisture_measure_work, K_NO_WAIT);
	//save new configuration
	zigbee_schedule_callback(app_cfg_save_cb, 0);
    }
}

zbm::cmd_handling_result_t calibrate_soil_sensor(uint32_t param)
{
    soil_moisture_calibration_param = param;
    k_work_submit(&calibrate_soil_moisture_sensor_work);
    return {};
}

void on_measurement_interval(uint16_t interval)
{
    k_work_reschedule(&soil_moisture_measure_work, K_MSEC(interval));
    app_cfg_save_cb(0);//save new config
}

void on_zigbee_start()
{
    printk("on_zigbee_start\r\n");
    g_ZigbeeReady = true;
    configure_poll_control<{.ep = kEP, .callback_on_check_in = nullptr, .sleepy_end_device = true}>(dev_ctx.ep1.poll_ctrl);
    //initial
    k_work_reschedule(&soil_moisture_measure_work, K_NO_WAIT);
}

void on_zigbee_leave()
{
    //stop measuring if we're not in the mesh, makes no sense
    k_work_cancel_delayable(&soil_moisture_measure_work);
}

/**@brief Zigbee stack event handler.
 *
 * @param[in]   bufid   Reference to the Zigbee stack buffer
 *                      used to pass signal.
 */
extern "C" void zboss_signal_handler(zb_bufid_t bufid)
{
        zb_zdo_app_signal_hdr_t *pHdr;
        auto signalId = zb_get_app_signal(bufid, &pHdr);

	printk("zboss_signal_handler: signal: %d;\r\n", signalId);
	auto ret = zbm::tpl_signal_handler<zb_ctx,
	    zbm::sig_handlers_t{ZB_BDB_SIGNAL_DEVICE_REBOOT, ^^on_zigbee_start},
	    zbm::sig_handlers_t{ZB_BDB_SIGNAL_STEERING, ^^on_zigbee_start},
	    zbm::sig_handlers_t{ZB_COMMON_SIGNAL_CAN_SLEEP, ^^zb_sleep_now},
	    zbm::sig_handlers_t{ZB_ZDO_SIGNAL_LEAVE, ^^on_zigbee_leave}
	   >(bufid);
    const uint32_t LOCAL_ERR_CODE = (uint32_t) (-ret);	
    if (LOCAL_ERR_CODE != RET_OK) {				
	zb_osif_abort();				
    }							
}

void restore_long_poll_stop_turbo(uint8_t p)
{
    zb_zdo_pim_turbo_poll_continuous_leave(0);
    zb_zdo_pim_set_long_poll_interval(kInitialLongPollInterval * 4 * 1000);
}

static void zb_button_input_cb(struct input_event *evt, void *user_data)
{
    printk("zb_button_input_cb: %d; val=%d\r\n", evt->code, evt->value);
    if (evt->sync == 0 || evt->value == 0) {
	return;
    }

    switch(evt->code)
    {
	case ZB_WAKEUP://short press
	    {
		if (!ZB_JOINED())
		    return;

		printk("start turbo poll for 10s\r\n");
		zigbee_schedule_callback([](uint8_t){ 
			zigbee_schedule_alarm_cancel(restore_long_poll_stop_turbo, ZB_ALARM_ALL_CB);
			zb_zdo_pim_set_long_poll_interval(kWakeUpLongPoll);
			zb_zdo_pim_start_turbo_poll_continuous(kTurboPoll);
			zigbee_schedule_alarm(restore_long_poll_stop_turbo, 0, kWakeWindowDurationTicks);
		}, 0);
	    }
	    break;
	case ZB_FACTORY_RESET://long press
	    {
		zigbee_schedule_callback(zb_bdb_reset_via_local_action,0);
	    }
	default:
	    break;
    }
}
INPUT_CALLBACK_DEFINE(DEVICE_DT_GET(DT_NODELABEL(long_presses_zb)), zb_button_input_cb, NULL);

void on_dev_cb_error(int err)
{
    printk("on_dev_cb_error: %d\r\n", err);
}

extern "C" void app_cfg_nvram_read(zb_uint8_t page, zb_uint32_t pos, zb_uint16_t len)
{
    persistent_cfg_t ds = { 0 };
    zb_uint16_t n = (len < sizeof(ds)) ? len : (zb_uint16_t)sizeof(ds);
    if (zb_nvram_read_data(page, pos, (zb_uint8_t *)&ds, n) != RET_OK) {
	return; /* keep compiled-in defaults */
    }
    switch (ds.version) {
	case kCurrentStreamingVersion:
	    {
		dev_ctx.cfg = ds.calibration_data;
		dev_ctx.ep1.sensor_ctrl.internal_measurements_interval_ms = ds.measurement_interval_ms;
	    }
	    break;
	    /* case 0: migrate_v0_to_v1(&ds); m_cfg = ds; break; */
	default:
	    break; /* unknown version: defaults */
    }
}

extern "C" zb_ret_t app_cfg_nvram_write(zb_uint8_t page, zb_uint32_t pos)
{
    persistent_cfg_t ds = {};
    ds.calibration_data = dev_ctx.cfg;
    ds.measurement_interval_ms = dev_ctx.ep1.sensor_ctrl.internal_measurements_interval_ms;
    auto r = zb_nvram_write_data(page, pos,
     (zb_uint8_t *)&ds, sizeof(ds));
    return r;
}

extern "C" zb_uint16_t app_cfg_nvram_size(void)
{
    return (zb_uint16_t)sizeof(persistent_cfg_t);
}

void app_cfg_save_cb(zb_uint8_t unused)
{
    ARG_UNUSED(unused);
    zb_nvram_write_dataset(ZB_NVRAM_APP_DATA1);
}

void app_cfg_nvram_register(void)
{
    zb_nvram_register_app1_read_cb(app_cfg_nvram_read);
    zb_nvram_register_app1_write_cb(app_cfg_nvram_write,
	    app_cfg_nvram_size);
}

int main(void)
{
    k_work_init(&calibrate_soil_moisture_sensor_work, do_soil_moisture_calibration);
    k_work_init_delayable(&soil_moisture_measure_work, do_soil_moisture_measure);

    int err = settings_subsys_init();
    //zbm::g_GlobalErrorHandler = ultimate_zb_fail;

    g_Battery.setup();

    if (!adc_is_ready_dt(&soil_adc_channel)) {
	return -ENODEV;
    }
    err = adc_channel_setup_dt(&soil_adc_channel);
    if (err < 0)
	return err;

	//   printk("measure loop\r\n");
	//   while (1) {
	//k_msleep(2000);
	//printk("measuring...\r\n");
	//do_soil_moisture_measure(nullptr);
	//   }

    //TODO: ZB settings storage!

    /* Register callback for handling ZCL commands. */
    auto dev_cb = zbm::tpl_device_cb<
	zbm::dev_cb_handlers_desc_t{ .error_handler = on_dev_cb_error }
	,zbm::on_set_attribute_value<&on_measurement_interval>(^^device_ctx_t::ep1, kAttrMeasurementInterval)
    >;

    ZB_ZCL_REGISTER_DEVICE_CB(dev_cb);

    /* Register device context (endpoints). */
    ZB_AF_REGISTER_DEVICE_CTX(zb_ctx.device_context());

    err = settings_load();

    app_cfg_nvram_register();
    zb_set_ed_timeout(ED_AGING_TIMEOUT_128MIN);
    zb_set_keepalive_timeout(ZB_MILLISECONDS_TO_BEACON_INTERVAL(kKeepAliveTimeout));

    zigbee_configure_sleepy_behavior(true);
    power_down_unused_ram();

    zigbee_enable();

    printk("sleeping forever\r\n");
    while (1) {
	k_sleep(K_FOREVER);
    }

    return 0;
}
