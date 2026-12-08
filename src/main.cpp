/*
 * Copyright (c) 2023, Meta
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define FORCE_FMT
#define PRINTF_FUNC(...) printk(__VA_ARGS__)

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/settings/settings.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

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
#include <nrfzbmcpp/tools/zbm_button_wake_factory_reset.hpp>
#include "soil_moisture.hpp"


using namespace zbm::zcl::literals;

constexpr bool kDebug = false;

constexpr uint32_t kKeepAliveTimeout = 1000*60*80;//80min

constexpr auto kInitialCheckInInterval = 60_min_to_qs;
constexpr auto kInitialLongPollInterval = 70_min_to_qs;//this has to be big in order for the device not to perform permanent parent requests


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

//device-wide persistence policy: Debounced - autosaved attribute writes
//(and zbm::mark_persisted_data_dirty) only mark the dataset dirty; a
//one-shot alarm stores it 2 s after the last write of a burst (each write
//restarts the window). Default alternative: persist_save_mode_t::Immediate
//(store synchronously at every write)
struct
    [[=zbm::persist_policy_a{.mode = zbm::persist_save_mode_t::Debounced, .window_ms = 2000}]]
    device_ctx_t
{
    [[=zbm::ep_a{.ep = kEP, .dev_id=kDEV_ID, .dev_ver=1}]]
    ep1_t ep1;
    [[=zbm::persist_a{}]]
    soil::calibration_data_t cfg;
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
	    .internal_measurements_interval = soil::kDefaultSoilMoistureMeasurementIntervals,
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
static const constexpr auto kAttrMeasurementInterval = ^^zbm::misc_zc::sensor_ctrl_t::internal_measurements_interval;
/**********************************************************************/
/* Device defines                                                     */
/**********************************************************************/
//template<size_t N>
//auto as_print_dest(zbm::str_t<N> &str)
//{
//    return tools::BufferFormatter(str.name + 1, str.capacity());
//}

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

void app_cfg_save_cb(zb_uint8_t unused);

std::expected<int32_t, int> measure_battery()
{
    g_Battery.update();
    return g_Battery.last_measured_voltage;
}

void on_soild_moisture_calibration_changed()
{
    LOG_INF("soil moisture calibration changed. storing");
    //save new configuration
    zigbee_schedule_callback(app_cfg_save_cb, 0);
}

void on_soild_moisture_measured(uint16_t soilMoisture)
{
    LOG_INF("soil moisture measured at %d", soilMoisture);
    zigbee_schedule_callback2([](zb_uint8_t param, zb_uint16_t soilMoisture){
	    zb_ep.template set<kAttrMeasuredValue>(soilMoisture);
    }, 0, soilMoisture);
}

zbm::cmd_handling_result_t calibrate_soil_sensor(uint32_t param)
{
    LOG_INF("calibrate_soil_sensor cmd with %d", param);
    soil::calibrate(soil::calibration_type_t(param));
    return {};
}

void on_measurement_interval(uint16_t interval)
{
    LOG_INF("measure interval changed to %d", interval);
    soil::interval_updated(interval);
    //no explicit save needed here: the attribute is annotated with
    //[[=zbm::persist_a]] (autosave), so the framework persists the
    //dataset according to the device persistence policy (see
    //[[=zbm::persist_policy_a]] on device_ctx_t)
}

void on_zigbee_start()
{
    LOG_INF("on_zigbee_start");
    g_ZigbeeReady = true;
    configure_poll_control<{.ep = kEP, .callback_on_check_in = nullptr, .sleepy_end_device = true}>(dev_ctx.ep1.poll_ctrl);
    //initial
    soil::start();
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

	//LOG_INF("zboss_signal_handler: signal %d", signalId);
	auto ret = zbm::tpl_signal_handler<zb_ctx,
	    zbm::sig_handlers_t{ZB_BDB_SIGNAL_DEVICE_REBOOT, ^^on_zigbee_start},
	    zbm::sig_handlers_t{ZB_BDB_SIGNAL_STEERING, ^^on_zigbee_start},
	    zbm::sig_handlers_t{ZB_COMMON_SIGNAL_CAN_SLEEP, ^^zb_sleep_now},
	    zbm::sig_handlers_t{ZB_ZDO_SIGNAL_LEAVE, ^^soil::stop}
	   >(bufid);
    const uint32_t LOCAL_ERR_CODE = (uint32_t) (-ret);	
    if (LOCAL_ERR_CODE != RET_OK) {				
	zb_osif_abort();				
    }							
}

void on_dev_cb_error(int err)
{
    LOG_ERR("on_dev_cb_error: %d", err);
}

/**********************************************************************/
/* handling wakeup and factory reset                                  */
/**********************************************************************/
static void zb_button_input_cb(struct input_event *evt, void *user_data)
{
    return zbm::tools::wake_factory_reset_hander_t<zbm::tools::wake_factory_reset_hander_cfg_t{
	.pPollCtrl = &dev_ctx.ep1.poll_ctrl
    }>::input_cb(evt, user_data);
}
INPUT_CALLBACK_DEFINE(DEVICE_DT_GET(DT_NODELABEL(long_presses_zb)), zb_button_input_cb, NULL);

/**********************************************************************/
/* handling saving/loading configuration                              */
/*                                                                     */
/* dev_ctx.cfg and the sensor_ctrl.internal_measurements_interval      */
/* attribute are annotated with [[=zbm::persist_a]]: the framework     */
/* generates the NVRAM dataset image and registers the ZBOSS          */
/* read/write callbacks (see zbm::register_persisted_data below).      */
/* The [[=zbm::persist_policy_a]] annotation on device_ctx_t selects   */
/* when stores happen - here Debounced: autosaved attribute writes     */
/* only mark the dataset dirty and a one-shot alarm persists it after  */
/* a quiet window; plain (non-attribute) members are stored on         */
/* explicit request.                                                   */
/**********************************************************************/
void app_cfg_save_cb(zb_uint8_t unused)
{
    ARG_UNUSED(unused);
    //store the calibration data (App1 dataset); runs in the ZBOSS thread
    //via zigbee_schedule_callback
    zbm::save_persisted<^^dev_ctx>(zbm::nvram_dataset_t::App1);
}

/**********************************************************************/
/* MAIN                                                               */
/**********************************************************************/
int main(void)
{
    int err = settings_subsys_init();
    //zbm::g_GlobalErrorHandler = ultimate_zb_fail;

    g_Battery.setup();
    auto res = soil::setup({
	    .soil_adc_channel = &soil_adc_channel,
	    .pCalibrationData = &dev_ctx.cfg,
	    .pSensorCtrl = &dev_ctx.ep1.sensor_ctrl,
	    .measure_vdd = measure_battery,
	    .measurement_cb = on_soild_moisture_measured,
	    .calibration_cb = on_soild_moisture_calibration_changed,
    });
    if (!res)
    {
	LOG_ERR("Failed with %d", res.error());
	return res.error();
    }

    /* Register callback for handling ZCL commands. */
    auto dev_cb = zbm::tpl_device_cb<
	zbm::dev_cb_handlers_desc_t{ .error_handler = on_dev_cb_error }
	,zbm::on_set_attribute_value<&on_measurement_interval>(^^device_ctx_t::ep1, kAttrMeasurementInterval)
    >;

    ZB_ZCL_REGISTER_DEVICE_CB(dev_cb);

    /* Register device context (endpoints). */
    ZB_AF_REGISTER_DEVICE_CTX(zb_ctx.device_context());

    err = settings_load();

    zbm::register_persisted_data<^^dev_ctx>();
    zb_set_ed_timeout(ED_AGING_TIMEOUT_128MIN);
    zb_set_keepalive_timeout(ZB_MILLISECONDS_TO_BEACON_INTERVAL(kKeepAliveTimeout));

    zigbee_configure_sleepy_behavior(true);
    power_down_unused_ram();

    zigbee_enable();

    LOG_INF("Sleeping forever");
    while (1) {
	k_sleep(K_FOREVER);
    }

    return 0;
}
