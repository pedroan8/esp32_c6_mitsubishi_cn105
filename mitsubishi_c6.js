/**
 * Zigbee2MQTT External Converter for Mitsubishi CN105 AC Bridge
 * Device: ESP32-C6 SuperMini running Zigbee 3.0 Router firmware
 * Target: Mitsubishi Electric PEAD-SM35JA / Standard CN105
 * Features: Complete HVAC control, Diagnostic Telemetry Sensors, Native Zigbee OTA
 */

const exposes = require('zigbee-herdsman-converters/lib/exposes');
const e = exposes.presets;
const ea = exposes.access;

const systemModeMap = {
    0: 'off',
    1: 'auto',
    3: 'cool',
    4: 'heat',
    7: 'fan_only',
    8: 'dry',
};

const systemModeLookup = {
    'off': 0,
    'auto': 1,
    'cool': 3,
    'heat': 4,
    'fan_only': 7,
    'dry': 8,
};

const fanModeMap = {
    0: 'off',
    1: 'low',
    2: 'medium',
    3: 'high',
    5: 'auto',
};

// Deben coincidir con OTA_MANUFACTURER_CODE / OTA_IMAGE_TYPE de main/main.c
const OTA_MANUFACTURER_CODE = 0x131B;
const OTA_IMAGE_TYPE = 0x0001;

const fanModeLookup = {
    'off': 0,
    'low': 1,
    'medium': 2,
    'high': 3,
    'auto': 5,
};

// La pila Zigbee exige frío >= calor + 1 °C: al escribir ambas consignas iguales
// rechaza una, que conserva el valor antiguo. Vale la que cambia, no la guardada.
const setpointSeen = new Map();
const setpointPending = new Map();
const SETPOINT_SETTLE_MS = 8000;

function resolveSetpoint(data, device, state) {
    const id = device && device.ieeeAddr;
    const seen = setpointSeen.get(id) || {};
    const values = {};
    let changed;
    for (const attr of ['occupiedCoolingSetpoint', 'occupiedHeatingSetpoint']) {
        const raw = data[attr];
        if (typeof raw !== 'number' || !Number.isFinite(raw) || raw === -32768 || raw === 0x8000) continue;
        const value = Number((raw / 100).toFixed(1));
        if (seen[attr] !== undefined && seen[attr] !== value) changed = value;
        values[attr] = value;
    }
    if (Object.keys(values).length === 0) return undefined;
    const now = {...seen, ...values};
    setpointSeen.set(id, now);

    // Tras una orden, ignorar valores antiguos mientras la máquina la confirma.
    const pending = setpointPending.get(id);
    if (pending && Date.now() < pending.until) {
        return Object.values(values).includes(pending.value) ? pending.value : undefined;
    }
    if (changed !== undefined) return changed;
    const cool = now.occupiedCoolingSetpoint;
    const heat = now.occupiedHeatingSetpoint;
    if (cool === heat) return cool;
    // Consignas distintas sin cambios: no se sabe cuál es la buena; conservar el estado.
    if (state && typeof state.occupied_heating_setpoint === 'number') return undefined;
    return state && state.system_mode === 'heat' ? (heat ?? cool) : (cool ?? heat);
}

const fzLocal = {
    mitsubishi_thermostat: {
        cluster: 'hvacThermostat',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            const result = {};
            const data = msg.data;

            if (data.localTemp !== undefined && data.localTemp !== -32768 && data.localTemp !== 0x8000) {
                result.local_temperature = (data.localTemp / 100.0).toFixed(1) * 1.0;
            }
            if (data.localTemperature !== undefined && data.localTemperature !== -32768 && data.localTemperature !== 0x8000) {
                result.local_temperature = (data.localTemperature / 100.0).toFixed(1) * 1.0;
            }
            if (data.outdoorTemperature !== undefined && data.outdoorTemperature !== 0x7FFF) {
                result.outdoor_temperature = (data.outdoorTemperature / 100.0).toFixed(1) * 1.0;
            }
            if (data.systemMode !== undefined) {
                result.system_mode = systemModeMap[data.systemMode] || 'auto';
            }

            const setpoint = resolveSetpoint(data, msg.device, meta.state);
            if (setpoint !== undefined) {
                result.temperature = setpoint;
                result.occupied_heating_setpoint = setpoint;
                result.occupied_cooling_setpoint = setpoint;
            }

            if (result.system_mode === 'off') {
                result.running_state = 'idle';
                result.operating = false;
                result.fan_state = 'OFF';
            } else if (result.system_mode !== undefined) {
                const fanMode = result.fan_mode || (meta.state && meta.state.fan_mode) || 'auto';
                result.fan_state = fanMode === 'off' ? 'OFF' : 'ON';
            }
            if (data.thermostatRunningState !== undefined) {
                const rs = data.thermostatRunningState;
                result.running_state = (rs & 0x01) ? 'heat' : (rs & 0x02) ? 'cool' : (rs & 0x04) ? 'fan_only' : 'idle';
                result.operating = (rs > 0);
            }
            if (data.runningState !== undefined) {
                const rs = data.runningState;
                result.running_state = (rs & 0x01) ? 'heat' : (rs & 0x02) ? 'cool' : (rs & 0x04) ? 'fan_only' : 'idle';
                result.operating = (rs > 0);
            }
            if (data.piCoolingDemand !== undefined) {
                result.compressor_frequency = data.piCoolingDemand;
            }
            if (data[0x0050] !== undefined) {
                result.compressor_frequency = data[0x0050];
            }
            if (data[0x0051] !== undefined) {
                result.filter_clean = (data[0x0051] === 1 || data[0x0051] === true);
            }
            if (data[0x0052] !== undefined) {
                result.runtime_hours = data[0x0052];
            }
            if (data.acErrorCode !== undefined) {
                result.error_code = data.acErrorCode;
                result.error_status = data.acErrorCode === 0 ? 'OK' : ('0x' + data.acErrorCode.toString(16).toUpperCase());
            }
            if (data[0x0053] !== undefined) result.cn105_connected = data[0x0053] === 1;
            if (data[0x0054] !== undefined) result.cn105_rx_count = data[0x0054];
            if (data[0x0058] !== undefined) result.cn105_rx_bytes = data[0x0058];
            if (data[0x0059] !== undefined) result.cn105_headers = data[0x0059];
            if (data[0x005A] !== undefined) result.cn105_checksum_errors = data[0x005A];
            if (data[0x0055] !== undefined) result.cn105_settings_count = data[0x0055];
            if (data[0x0056] !== undefined) result.cn105_raw_mode = data[0x0056];
            if (data[0x0057] !== undefined) {
                result.cn105_uart_pins = data[0x0057] === 1 ? 'tx17_rx16' : 'tx16_rx17';
            }

            return result;
        },
    },
    mitsubishi_fan: {
        cluster: 'hvacFanCtrl',
        type: ['attributeReport', 'readResponse'],
        convert: (model, msg, publish, options, meta) => {
            const result = {};
            const data = msg.data;

            if (data.fanMode !== undefined) {
                result.fan_mode = fanModeMap[data.fanMode] || 'auto';
                const currentMode = (meta.state && meta.state.system_mode) || 'off';
                if (currentMode === 'off') {
                    result.fan_state = 'OFF';
                } else {
                    result.fan_state = result.fan_mode === 'off' ? 'OFF' : 'ON';
                }
            }

            return result;
        },
    },
};

const tzLocal = {
    mitsubishi_setpoint: {
        key: ['occupied_heating_setpoint', 'occupied_cooling_setpoint', 'temperature'],
        convertSet: async (entity, key, value, meta) => {
            const temp = Math.round(Number(value) * 100);
            // Primero calor y luego frío: al bajar, frío no puede quedar por debajo de calor.
            const attrs = ['occupiedHeatingSetpoint', 'occupiedCoolingSetpoint'];
            const id = meta.device && meta.device.ieeeAddr;
            const previousPending = setpointPending.get(id);
            setpointPending.set(id, {value: Number(value), until: Date.now() + SETPOINT_SETTLE_MS});
            let written = false;
            let lastError;
            for (const attr of attrs) {
                try {
                    await entity.write('hvacThermostat', { [attr]: temp });
                    written = true;
                } catch (err) {
                    lastError = err;
                }
            }
            if (!written) {
                if (previousPending) setpointPending.set(id, previousPending);
                else setpointPending.delete(id);
                throw lastError;
            }
            setpointPending.set(id, {value: Number(value), until: Date.now() + SETPOINT_SETTLE_MS});

            return {
                state: {
                    occupied_heating_setpoint: Number(value),
                    occupied_cooling_setpoint: Number(value),
                    temperature: Number(value),
                },
            };
        },
        convertGet: async (entity, key, meta) => {
            await entity.read('hvacThermostat', ['occupiedCoolingSetpoint', 'occupiedHeatingSetpoint']);
        },
    },
    mitsubishi_system_mode: {
        key: ['system_mode'],
        convertSet: async (entity, key, value, meta) => {
            const modeInt = systemModeLookup[value.toLowerCase()];
            if (modeInt === undefined) {
                throw new Error('Modo no soportado: ' + value);
            }
            await entity.write('hvacThermostat', { systemMode: modeInt });
            const isOff = value.toLowerCase() === 'off';
            return {
                state: {
                    system_mode: value,
                    fan_state: isOff ? 'OFF' : (meta.state && meta.state.fan_mode === 'off' ? 'OFF' : 'ON'),
                    running_state: isOff ? 'idle' : (meta.state && meta.state.running_state),
                    operating: isOff ? false : (meta.state && meta.state.operating),
                },
            };
        },
        convertGet: async (entity, key, meta) => {
            await entity.read('hvacThermostat', ['systemMode']);
        },
    },
    mitsubishi_fan_mode: {
        key: ['fan_mode'],
        convertSet: async (entity, key, value, meta) => {
            const fanInt = fanModeLookup[value.toLowerCase()];
            if (fanInt === undefined) {
                throw new Error('Velocidad de ventilador no soportada: ' + value);
            }
            await entity.write('hvacFanCtrl', { fanMode: fanInt });
            return { state: { fan_mode: value } };
        },
        convertGet: async (entity, key, meta) => {
            await entity.read('hvacFanCtrl', ['fanMode']);
        },
    },
    mitsubishi_temperature: {
        key: ['local_temperature', 'localTemp'],
        convertGet: async (entity, key, meta) => {
            await entity.read('hvacThermostat', ['localTemp']);
        },
    },
    mitsubishi_cn105_diagnostics: {
        key: ['cn105_connected', 'cn105_rx_count', 'cn105_settings_count', 'cn105_raw_mode', 'cn105_rx_bytes', 'cn105_headers', 'cn105_checksum_errors'],
        convertGet: async (entity) => {
            await entity.read('hvacThermostat', [0x0053, 0x0054, 0x0055, 0x0056, 0x0058, 0x0059, 0x005A]);
        },
    },
    mitsubishi_cn105_uart_pins: {
        key: ['cn105_uart_pins'],
        convertSet: async (entity, key, value) => {
            const pinout = {tx16_rx17: 0, tx17_rx16: 1}[value];
            if (pinout === undefined) throw new Error(`Pinout CN105 no soportado: ${value}`);
            await entity.write('hvacThermostat', {0x0057: {value: pinout, type: 0x30}});
            return {state: {cn105_uart_pins: value}};
        },
        convertGet: async (entity) => {
            await entity.read('hvacThermostat', [0x0057]);
        },
    },
    mitsubishi_trigger_ota: {
        // Envía un Image Notify unicast para que el dispositivo consulte de
        // inmediato al servidor OTA (Zigbee2MQTT) si hay una imagen nueva.
        // El firmware ya fija el coordinador como Upgrade Server al unirse.
        key: ['trigger_ota'],
        convertSet: async (entity, key, value, meta) => {
            const endpoint = meta.device.getEndpoint(1);
            let manufacturerCode = OTA_MANUFACTURER_CODE;
            let imageType = OTA_IMAGE_TYPE;
            let currentFileVersion = 0;
            try {
                const res = await endpoint.read('genOta',
                    ['currentFileVersion', 'manufacturerCode', 'imageType'], {direction: 1});
                if (res.manufacturerCode !== undefined) manufacturerCode = res.manufacturerCode;
                if (res.imageType !== undefined) imageType = res.imageType;
                if (res.currentFileVersion !== undefined) currentFileVersion = res.currentFileVersion;
            } catch (e) {
                // Sin respuesta: se usan los valores por defecto del firmware.
            }

            // ZBOSS exige la identidad completa de la imagen (payloadType 3) y
            // una versión superior a la actual para lanzar Query Next Image.
            await endpoint.commandResponse('genOta', 'imageNotify', {
                payloadType: 3, queryJitter: 100, manufacturerCode,
                imageType, fileVersion: (currentFileVersion + 1) >>> 0,
            }, {direction: 1, disableDefaultResponse: true});

            return {state: {trigger_ota: value}};
        },
    },
};

const defExposes = [
    e.climate()
        .withLocalTemperature(ea.STATE)
        .withSetpoint('occupied_heating_setpoint', 16, 31, 0.5, ea.STATE_SET)
        .withSystemMode(['off', 'auto', 'cool', 'heat', 'dry', 'fan_only'], ea.STATE_SET)
        .withFanMode(['auto', 'low', 'medium', 'high'], ea.STATE_SET)
        .withRunningState(['idle', 'heat', 'cool', 'fan_only'], ea.STATE),
    e.numeric('outdoor_temperature', ea.STATE)
        .withUnit('°C')
        .withDescription('Outdoor unit temperature'),
    e.numeric('compressor_frequency', ea.STATE)
        .withUnit('Hz')
        .withDescription('Compressor operating frequency'),
    e.binary('operating', ea.STATE, true, false)
        .withDescription('Compressor actively operating (thermo-on)'),
    e.text('error_status', ea.STATE)
        .withDescription('Mitsubishi diagnostic status (OK or error code)'),
    e.numeric('error_code', ea.STATE)
        .withDescription('Mitsubishi raw diagnostic error code'),
    e.binary('filter_clean', ea.STATE, true, false)
        .withDescription('Filter cleaning required flag'),
    e.text('trigger_ota', ea.STATE_SET)
        .withDescription('Write any value to ask the device to check for a Zigbee OTA update now'),
    e.numeric('runtime_hours', ea.STATE)
        .withUnit('h')
        .withDescription('Indoor unit cumulative runtime hours'),
    e.binary('cn105_connected', ea.STATE_GET, true, false),
    e.numeric('cn105_rx_count', ea.STATE_GET),
    e.numeric('cn105_rx_bytes', ea.STATE_GET),
    e.numeric('cn105_headers', ea.STATE_GET),
    e.numeric('cn105_checksum_errors', ea.STATE_GET),
    e.numeric('cn105_settings_count', ea.STATE_GET),
    e.numeric('cn105_raw_mode', ea.STATE_GET),
    e.enum('cn105_uart_pins', ea.ALL, ['tx16_rx17', 'tx17_rx16'])
        .withDescription('Asignación UART CN105: TX y RX del ESP32; se aplica sin reiniciar'),
];

// Polling de respaldo por dispositivo (ieeeAddr -> intervalo)
const pollIntervals = new Map();

async function pollDevice(device) {
    const endpoint = device && device.getEndpoint(1);
    if (!endpoint) return;
    try {
        await endpoint.read('hvacThermostat', ['systemMode', 'occupiedCoolingSetpoint', 'occupiedHeatingSetpoint', 'localTemp', 'runningState']);
    } catch (e) { /* ignore */ }
    try {
        await endpoint.read('hvacFanCtrl', ['fanMode']);
    } catch (e) { /* ignore */ }
    try {
        await endpoint.read('hvacThermostat', [0x0053, 0x0054, 0x0058]);
    } catch (e) { /* ignore */ }
}

const definition = {
    zigbeeModel: ['Mitsubishi_CN105_C6', 'Mitsubishi_CN105_C'],
    model: 'Mitsubishi_CN105_C6',
    vendor: 'DIY_ESP32',
    description: 'Mitsubishi Electric CN105 AC to Zigbee Bridge (ESP32-C6 SuperMini)',
    fromZigbee: [fzLocal.mitsubishi_thermostat, fzLocal.mitsubishi_fan],
    toZigbee: [
        tzLocal.mitsubishi_setpoint,
        tzLocal.mitsubishi_system_mode,
        tzLocal.mitsubishi_fan_mode,
        tzLocal.mitsubishi_temperature,
        tzLocal.mitsubishi_cn105_diagnostics,
        tzLocal.mitsubishi_cn105_uart_pins,
        tzLocal.mitsubishi_trigger_ota,
    ],
    exposes: defExposes,
    ota: true,
    onEvent: async (arg1, arg2, arg3) => {
        // Z2M >= 2.x: onEvent(event) con event = {type, data: {device|ieeeAddr, ...}}
        // Z2M 1.x (legado): onEvent(type, data, device)
        let type, device, ieeeAddr;
        if (typeof arg1 === 'string') {
            type = arg1;
            device = arg3;
            ieeeAddr = (arg3 && arg3.ieeeAddr) || (arg2 && arg2.ieeeAddr);
        } else if (arg1 && typeof arg1 === 'object') {
            type = arg1.type;
            device = arg1.data && arg1.data.device;
            ieeeAddr = (device && device.ieeeAddr) || (arg1.data && arg1.data.ieeeAddr);
        }
        if (!ieeeAddr) return;

        if (type === 'stop') {
            const handle = pollIntervals.get(ieeeAddr);
            if (handle) clearInterval(handle);
            pollIntervals.delete(ieeeAddr);
            return;
        }
        if (!device || pollIntervals.has(ieeeAddr)) return;

        pollIntervals.set(ieeeAddr, setInterval(() => { pollDevice(device); }, 30000));
        // Lectura inmediata para refrescar el estado tras arrancar Z2M
        setTimeout(() => { pollDevice(device); }, 5000);
    },
    configure: async (device, coordinatorEndpoint, logger) => {
        const endpoint = device.getEndpoint(1);

        for (const cluster of ['hvacThermostat', 'hvacFanCtrl']) {
            try {
                await endpoint.bind(cluster, coordinatorEndpoint);
            } catch (err) {
                // Silently ignore or fallback
            }
        }

        try {
            await endpoint.configureReporting('hvacThermostat', [
                {attribute: 'systemMode', minimumReportInterval: 0, maximumReportInterval: 3600, reportableChange: 0},
                {attribute: 'occupiedCoolingSetpoint', minimumReportInterval: 0, maximumReportInterval: 3600, reportableChange: 50},
                {attribute: 'occupiedHeatingSetpoint', minimumReportInterval: 0, maximumReportInterval: 3600, reportableChange: 50},
                {attribute: 'localTemp', minimumReportInterval: 10, maximumReportInterval: 3600, reportableChange: 50},
            ]);
        } catch (err) {
            // Silently ignore
        }

        try {
            await endpoint.configureReporting('hvacFanCtrl', [
                {attribute: 'fanMode', minimumReportInterval: 0, maximumReportInterval: 3600, reportableChange: 0},
            ]);
        } catch (err) {
            // Silently ignore
        }

        try {
            await endpoint.read('hvacThermostat', ['systemMode', 'occupiedCoolingSetpoint', 'occupiedHeatingSetpoint', 'localTemp']);
        } catch (err) {
            // Silently ignore
        }

        try {
            await endpoint.read('hvacFanCtrl', ['fanMode']);
        } catch (err) {
            // Silently ignore
        }
    },
};

module.exports = definition;

