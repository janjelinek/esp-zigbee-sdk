const exposes = require('zigbee-herdsman-converters/lib/exposes');

const ea = exposes.access;

// DŮLEŽITÉ: tady nepoužívám "presets" schválně, ať můžeme nastavit value_on/value_off
const trapExpose = exposes.binary('trap', ea.STATE, true, false)
    .withDescription('Mouse trap triggered');

const fzLocal = {
    esp32h2_binary_input_present_value: {
        cluster: 'genBinaryInput',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            if (!msg.data || msg.data.presentValue === undefined) return;
            const v = msg.data.presentValue;
            return { trap: v === 1 || v === true };
        },
    },
};

module.exports = {
    // match na tvoje zařízení (v Z2M to vidíš jako Zigbee Model: esp32h2)
    fingerprint: [{ modelID: 'esp32h2' }],

    model: 'ESP32H2_MOUSE_TRAP',
    vendor: 'Custom',
    description: 'ESP32-H2 mouse trap (Binary Input presentValue)',

    fromZigbee: [fzLocal.esp32h2_binary_input_present_value],
    toZigbee: [],

    exposes: [trapExpose],

    // DŮLEŽITÉ: endpoint mapování, aby Z2M vědělo, odkud to chodí
    endpoint: (device) => ({ default: 1 }),
};