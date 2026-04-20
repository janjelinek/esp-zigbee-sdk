import * as exposes from 'zigbee-herdsman-converters/lib/exposes';
import * as reporting from 'zigbee-herdsman-converters/lib/reporting';

const e = exposes.presets;
const ea = exposes.access;
const logPrefix = '[ENS160_AQ]';

const fzLocal = {
    temperature: {
        cluster: 'msTemperatureMeasurement',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg) => {
            if (msg.endpoint.ID !== 1 || msg.data.measuredValue === undefined) {
                return;
            }
            return {temperature: msg.data.measuredValue / 100};
        },
    },
    humidity: {
        cluster: 'msRelativeHumidity',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg) => {
            if (msg.endpoint.ID !== 1 || msg.data.measuredValue === undefined) {
                return;
            }
            return {humidity: msg.data.measuredValue / 100};
        },
    },
    co2: {
        cluster: 'msCO2',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg) => {
            if (msg.endpoint.ID !== 1 || msg.data.measuredValue === undefined || Number.isNaN(msg.data.measuredValue)) {
                return;
            }
            return {co2: Math.round(msg.data.measuredValue * 1000000)};
        },
    },
    tvoc: {
        cluster: 'genAnalogInput',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            console.log(`${logPrefix} TVOC message endpoint=${msg.endpoint.ID} data=${JSON.stringify(msg.data)}`);
            if (msg.endpoint.ID !== 2 || msg.data.presentValue === undefined || Number.isNaN(msg.data.presentValue)) {
                return;
            }
            return {tvoc: Math.round(msg.data.presentValue)};
        },
    },
};

export default {
    zigbeeModel: ['ENS160_AQ'],
    model: 'ENS160_AQ',
    vendor: 'ESPRESSIF',
    description: 'ESP32-H2 ENS160+AHT21 air quality sensor',
    meta: {multiEndpoint: true},
    endpoint: () => ({default: 1, tvoc: 2}),
    fromZigbee: [fzLocal.temperature, fzLocal.humidity, fzLocal.co2, fzLocal.tvoc],
    toZigbee: [],
    exposes: [
        e.temperature(),
        e.humidity(),
        e.co2(),
        e.numeric('tvoc', ea.STATE).withUnit('ppb').withDescription('Total volatile organic compounds'),
    ],
    configure: async (device, coordinatorEndpoint) => {
        const endpoint1 = device.getEndpoint(1);
        const endpoint2 = device.getEndpoint(2);

        await reporting.bind(endpoint1, coordinatorEndpoint, ['msTemperatureMeasurement', 'msRelativeHumidity', 'msCO2']);
        await reporting.bind(endpoint2, coordinatorEndpoint, ['genAnalogInput']);

        await endpoint1.configureReporting('msTemperatureMeasurement', [{
            attribute: 'measuredValue',
            minimumReportInterval: 10,
            maximumReportInterval: 3600,
            reportableChange: 50,
        }]);
        await endpoint1.configureReporting('msRelativeHumidity', [{
            attribute: 'measuredValue',
            minimumReportInterval: 10,
            maximumReportInterval: 3600,
            reportableChange: 100,
        }]);
        await endpoint1.configureReporting('msCO2', [{
            attribute: 'measuredValue',
            minimumReportInterval: 10,
            maximumReportInterval: 3600,
            reportableChange: 0.00005,
        }]);
        await endpoint2.configureReporting('genAnalogInput', [{
            attribute: 'presentValue',
            minimumReportInterval: 10,
            maximumReportInterval: 3600,
            reportableChange: 10,
        }]);

        await endpoint1.read('msTemperatureMeasurement', ['measuredValue']);
        await endpoint1.read('msRelativeHumidity', ['measuredValue']);
        await endpoint1.read('msCO2', ['measuredValue']);
        await endpoint2.read('genAnalogInput', ['presentValue']);
    },
};
