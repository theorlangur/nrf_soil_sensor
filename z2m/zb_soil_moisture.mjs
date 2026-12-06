// Zigbee2MQTT external converter for the DIY soil moisture sensor
// (nRF54L15 + ZBOSS firmware based on the nrf_zbm_cpp library).
//
// Zigbee2MQTT >= 2.0 expects external converters as ECMAScript modules,
// hence this file is an .mjs module (default export = device definition).
//
// Exposes:
//  * soil moisture          - msSoilMoisture cluster (0x0408), reported periodically
//  * battery percentage     - genPowerCfg cluster (0x0001), attribute 0x0021 (0.5% units)
//  * battery voltage        - genPowerCfg cluster (0x0001), attribute 0x0020 (0.1V units)
//  * measurement interval   - custom sensor_ctrl cluster (0xFC85), attribute 0x0000
//                             (raw unit is 1/10 s, exposed in seconds)
//  * calibration command    - custom sensor_ctrl cluster (0xFC85), command 0x01
//
// Poll control (genPollCtrl, 0x0020) is handled by zigbee2mqtt/herdsman automatically:
// endpoints exposing the cluster are bound during the interview and check-ins from the
// sleeping device are answered with checkinRsp (fast polling is granted when there are
// pending requests such as the calibration command or attribute reads).

import {Zcl} from 'zigbee-herdsman';
import {deviceAddCustomCluster, battery, soilMoisture, numeric} from 'zigbee-herdsman-converters/lib/modernExtend';
import {presets, access} from 'zigbee-herdsman-converters/lib/exposes';

// Calibration types accepted by the firmware 'calibrate' command (sensor_ctrl 0xFC85, cmd 0x01).
const CALIBRATION = {
    dry: 0,
    wet: 1,
};

const definition = {
    zigbeeModel: ['SoilMoisture'],
    model: 'SoilMoisture',
    vendor: 'SFINAE',
    description: 'DIY soil moisture sensor',
    fingerprint: [{modelID: 'SoilMoisture'}],

    extend: [
        // Custom sensor_ctrl cluster (0xFC85) of the device firmware.
        // This extend must stay first: everything below refers to the cluster by name.
        deviceAddCustomCluster('customSensorCtrl', {
            name: 'customSensorCtrl',
            ID: 0xFC85,
            attributes: {
                // Raw unit is 1/10 of a second (e.g. 10 -> 1 s, 5 -> 0.5 s).
                internalMeasurementsInterval: {
                    name: 'internalMeasurementsInterval',
                    ID: 0x0000,
                    type: Zcl.DataType.UINT16,
                    write: true,
                    min: 0,
                    max: 65535,
                },
            },
            commands: {
                // Sent by zigbee2mqtt (client) to the device (server); the device
                // answers with a default response once the command is processed.
                calibrate: {
                    name: 'calibrate',
                    ID: 0x01,
                    parameters: [
                        {name: 'param', type: Zcl.DataType.UINT32},
                    ],
                },
            },
            commandsResponse: {},
        }),

        // Battery percentage (attribute 0x0021, 0.5% units -> /2) and voltage
        // (attribute 0x0020, 0.1V units -> *100 = mV), both with reporting configured on join.
        battery({
            voltage: true,
            voltageReporting: true,
        }),

        // Soil moisture (msSoilMoisture 0x0408, attribute 0x0000, raw value is percentage * 100).
        // Reporting configured on join: min 10 s (matches the default measurement interval),
        // max 1 h, reportable change 100 (1%).
        soilMoisture({
            valueMin: 0,
            valueMax: 100,
        }),

        // sensor_ctrl: internal soil moisture measurement interval.
        // The device stores the interval in 1/10 of a second; expose it in seconds
        // (scale 10: divide by 10 on read, multiply by 10 on write).
        // Read on join, writable at any time (the device persists the new value).
        numeric({
            name: 'measurement_interval',
            cluster: 'customSensorCtrl',
            attribute: 'internalMeasurementsInterval',
            unit: 's',
            scale: 10,
            access: 'ALL',
            valueMin: 0,
            valueMax: 6553.5,
            precision: 1,
            description: 'Internal soil moisture measurement interval',
            entityCategory: 'config',
        }),

        // sensor_ctrl: one-shot calibration command. Place the sensor in dry air
        // (not in soil/water) and send 'dry', or immerse it in water and send 'wet'.
        {
            exposes: [
                presets.enum('calibrate', access.SET, Object.keys(CALIBRATION))
                    .withLabel('Calibrate')
                    .withDescription('Calibrate the soil moisture sensor: put it in dry air (not in soil/water) and set "dry", or immerse it in water and set "wet".')
                    .withCategory('config'),
            ],
            toZigbee: [
                {
                    key: ['calibrate'],
                    convertSet: async (entity, key, value, meta) => {
                        const param = CALIBRATION[value];
                        if (param === undefined) {
                            throw new Error(`calibrate accepts only: ${Object.keys(CALIBRATION).join(', ')}`);
                        }
                        await entity.command('customSensorCtrl', 'calibrate', {param});
                        // The command has no persistent state; clear it after sending.
                        return {state: {calibrate: null}};
                    },
                },
            ],
            isModernExtend: true,
        },
    ],
};

export default definition;
