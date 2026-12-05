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

constexpr auto EP1_CLICK = INPUT_KEY_A;
constexpr auto EP2_CLICK = INPUT_KEY_X;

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

static struct k_work calibrate_soil_moisture_sensor_work;
static struct k_work soil_moisture_measure_work;

static void do_soil_moisture_measure(struct k_work *work)
{
    g_Battery.update();

    uint16_t buf;
    struct adc_sequence sequence = {
	.buffer = &buf,
	/* buffer size in bytes, not number of samples */
	.buffer_size = sizeof(buf),
    };
    (void)adc_sequence_init_dt(&soil_adc_channel, &sequence);
    pwm_set(pwm_dev, 0, kPWM_PERIOD_NS, kPWM_PULSE_NS, 0);//turn on
    k_busy_wait(kMoistureMesaureDurationUS);
    int err = adc_read_dt(&soil_adc_channel, &sequence);
    if (err == 0)
    {
	int32_t moistVoltage = (int32_t)buf;
	adc_raw_to_millivolts_dt(&soil_adc_channel,
		&moistVoltage);
	int32_t batteryVoltage = g_Battery.last_measured_voltage;
	uint16_t measuredPercentage = uint16_t(int(moistVoltage) * 10000 / batteryVoltage);
	uint16_t low = dev_ctx.cfg.water_wet_percentage;
	uint16_t hi = dev_ctx.cfg.air_dry_percentage;
	if (low > hi) std::swap(low, hi);//to make sure we don't get weird numbers. although the fact of such values is ofc wrong
	uint16_t clampedPercentage = std::clamp(measuredPercentage, low, hi);
	uint16_t range = hi - low;
	uint16_t soilMoisture = 10000 - ((clampedPercentage - low) * 10000 / range);//it's inverted

	printk("measured soil moisture as %d; calculated as %.2f\r\n", measuredPercentage, float(soilMoisture) / 100.f);
	static zbm::alarm_ext_16_t g_Callback;
	g_Callback.Setup([soilMoisture]{
	    zb_ep.template set<kAttrMeasuredValue>(soilMoisture);
	}, 0);
    }
    pwm_set(pwm_dev, 0, kPWM_PERIOD_NS, 0, 0);//turn off
}

static uint32_t soil_moisture_calibration_param = 0;
static void do_soil_moisture_calibration(struct k_work *work)
{
    //depending on the param: measure, update

    //let's update measurements according to the new calibrated value
    k_work_submit(&soil_moisture_measure_work);
}

void on_check_in(uint8_t)
{
    k_work_submit(&soil_moisture_measure_work);
}

zbm::cmd_handling_result_t calibrate_soil_sensor(uint32_t param)
{
    soil_moisture_calibration_param = param;
    k_work_submit(&calibrate_soil_moisture_sensor_work);
    return {};
}

void on_zigbee_start()
{
    printk("on_zigbee_start\r\n");
    g_ZigbeeReady = true;
    configure_poll_control<{.ep = kEP, .callback_on_check_in = on_check_in, .sleepy_end_device = true}>(dev_ctx.ep1.poll_ctrl);
    g_Battery.update();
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

	auto ret = zbm::tpl_signal_handler<zb_ctx,
	    zbm::sig_handlers_t{ZB_BDB_SIGNAL_DEVICE_REBOOT, ^^on_zigbee_start},
	    zbm::sig_handlers_t{ZB_BDB_SIGNAL_STEERING, ^^on_zigbee_start},
	    zbm::sig_handlers_t{ZB_COMMON_SIGNAL_CAN_SLEEP, ^^zb_sleep_now}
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

int main(void)
{
    k_work_init(&battery_measure_work, do_battery_measure);
    k_work_init(&soil_moisture_measure_work, do_soil_moisture_measure);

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
    >;

    ZB_ZCL_REGISTER_DEVICE_CB(dev_cb);

    /* Register device context (endpoints). */
    ZB_AF_REGISTER_DEVICE_CTX(zb_ctx.device_context());

    err = settings_load();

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
