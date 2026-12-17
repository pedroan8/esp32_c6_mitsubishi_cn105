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

const otaQueryStatuses = ['never_checked', 'waiting', 'no_update', 'update_available', 'error'];

const fanModeLookup = {
    'off': 0,
    'low': 1,
    'medium': 2,
    'high': 3,
    'auto': 5,
};

const advancedControls = {
    cn105_fan_speed: {id: 0x005D, values: {0: 'auto', 1: 'quiet', 2: 'speed_1', 3: 'speed_2', 5: 'speed_3', 6: 'speed_4'}},
    vane_vertical: {id: 0x005E, values: {0: 'auto', 1: 'position_1', 2: 'position_2', 3: 'position_3', 4: 'position_4', 5: 'position_5', 7: 'swing'}},
    vane_horizontal: {id: 0x005F, values: {0: 'airflow_control', 1: 'far_left', 2: 'left', 3: 'center', 4: 'right', 5: 'far_right', 8: 'split', 12: 'swing'}},
};
const stages = ['idle', 'low', 'gentle', 'medium', 'moderate', 'high', 'diffuse'];
const functionStatuses = ['idle', 'busy', 'ok', 'power_off_required', 'unavailable', 'code_not_supported', 'verification_failed'];
const subModes = {0: 'normal', 1: 'warmup_or_filter', 2: 'defrost', 4: 'preheat', 8: 'standby', 16: 'off'};
const autoSubModes = {0: 'auto_off', 1: 'auto_cool', 2: 'auto_heat', 3: 'auto_leader', 0x40: 'auto_inactive', 0x41: 'auto_idle', 0x43: 'auto_active'};

function decodeFunctions(value) {
    const hex = Buffer.isBuffer(value) ? value.toString('ascii') : value;
    if (typeof hex !== 'string' || !/^[0-9a-f]{60}$/i.test(hex)) return null;
    const settings = {};
    for (const byte of Buffer.from(hex, 'hex')) {
        const code = 100 + (byte >> 2);
        const setting = byte & 3;
        if (code >= 101 && code <= 128 && setting !== 0) settings[code] = setting;
    }
    return Object.keys(settings).length ? JSON.stringify(settings) : null;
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
            // CN105 has one setpoint. Older firmware may report only the cooling attribute.
            const readSetpoint = (attribute) => {
                const rawValue = Object.hasOwn(data, attribute) ? data[attribute] :
                    msg.endpoint.getClusterAttributeValue('hvacThermostat', attribute);
                if (typeof rawValue === 'number' && Number.isFinite(rawValue) && rawValue !== -32768 && rawValue !== 0x8000) {
                    return Number((rawValue / 100).toFixed(1));
                }
            };
            const setpoint = readSetpoint('occupiedCoolingSetpoint') ?? readSetpoint('occupiedHeatingSetpoint');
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
                const filter = data[0x0051];
                result.filter_clean = [0, 1, false, true].includes(filter) ? Boolean(filter) : null;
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
            if (data[0x005B] !== undefined) {
                const raw = data[0x005B];
                result.cn105_sub_mode = raw === 0xFF ? null : raw;
                result.cn105_sub_mode_name = raw === null || raw === 0xFF ? null : (subModes[raw === 1 ? raw : raw & 0xFE] ?? null);
            }
            if (data[0x005C] !== undefined) {
                result.cn105_auto_sub_mode = data[0x005C] === 0xFF ? null : data[0x005C];
                result.cn105_auto_sub_mode_name = autoSubModes[data[0x005C]] ?? null;
            }
            for (const [key, config] of Object.entries(advancedControls)) {
                if (data[config.id] !== undefined) result[key] = config.values[data[config.id]] ?? null;
            }
            if (data[0x0060] !== undefined) result.power = data[0x0060] === 0xFFFF ? null : data[0x0060];
            if (data[0x0061] !== undefined) result.energy = data[0x0061] === 0xFFFF || data[0x0061] === null ? null : data[0x0061] / 10;
            if (data[0x0062] !== undefined) result.cn105_stage = stages[data[0x0062]] ?? null;
            if (data[0x0063] !== undefined) {
                const temp = data[0x0063];
                result.remote_temperature = temp === -32768 || temp === 0x8000 || temp === null ? null : temp / 100;
            }
            if (data[0x0065] !== undefined) result.cn105_function_status = functionStatuses[data[0x0065]] ?? null;
            if (data[0x0066] !== undefined) result.cn105_functions = decodeFunctions(data[0x0066]);
            if (data[0x0067] !== undefined) result.cn105_installer_ack = data[0x0067] === 1;
            if (data[0x0068] !== undefined) {
                const version = Buffer.isBuffer(data[0x0068]) ? data[0x0068].toString('ascii') : data[0x0068];
                result.firmware_version = typeof version === 'string' && version.length ? version : null;
            }
            if (data[0x0069] !== undefined) {
                result.ota_last_check_age = data[0x0069] === 0xFFFFFFFF ? null : data[0x0069];
            }
            if (data[0x006A] !== undefined) result.ota_query_status = otaQueryStatuses[data[0x006A]] ?? null;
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
            // The CN105 has one setpoint; cooling is supported in every mode.
            await entity.write('hvacThermostat', {occupiedCoolingSetpoint: temp});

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
        key: ['cn105_connected', 'cn105_rx_count', 'cn105_settings_count', 'cn105_raw_mode', 'cn105_rx_bytes', 'cn105_headers', 'cn105_checksum_errors',
            'cn105_sub_mode', 'cn105_auto_sub_mode'],
        convertGet: async (entity, key) => {
            if (key === 'cn105_sub_mode' || key === 'cn105_auto_sub_mode') {
                await entity.read('hvacThermostat', [0x005B, 0x005C]);
            } else {
                await entity.read('hvacThermostat', [0x0053, 0x0054, 0x0055, 0x0056, 0x0058, 0x0059, 0x005A]);
            }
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
    mitsubishi_advanced_controls: {
        key: Object.keys(advancedControls),
        convertSet: async (entity, key, value) => {
            const config = advancedControls[key];
            const entry = Object.entries(config.values).find(([, label]) => label === value);
            if (!entry) throw new Error(`Valor CN105 no soportado: ${value}`);
            await entity.write('hvacThermostat', {[config.id]: {value: Number(entry[0]), type: 0x30}});
        },
        convertGet: async (entity, key) => {
            await entity.read('hvacThermostat', [advancedControls[key].id]);
        },
    },
    mitsubishi_remote_temperature: {
        key: ['remote_temperature'],
        convertSet: async (entity, key, value) => {
            if (typeof value !== 'number' || !Number.isFinite(value) ||
                (value !== 0 && (value < 9 || value > 40))) {
                throw new Error('Temperatura externa: 0 (sensor interno) o 9–40 °C');
            }
            await entity.write('hvacThermostat', {0x0063: {value: Math.round(value * 100), type: 0x29}});
        },
        convertGet: async (entity) => {
            await entity.read('hvacThermostat', [0x0063]);
        },
    },
    mitsubishi_advanced_telemetry: {
        key: ['power', 'energy', 'cn105_stage', 'cn105_function_status', 'cn105_functions', 'cn105_installer_ack'],
        convertGet: async (entity, key) => {
            const ids = {power: 0x0060, energy: 0x0061, cn105_stage: 0x0062, cn105_function_status: 0x0065,
                cn105_functions: 0x0066, cn105_installer_ack: 0x0067};
            await entity.read('hvacThermostat', [ids[key]]);
        },
    },
    mitsubishi_functions: {
        key: ['cn105_function_command'],
        convertSet: async (entity, key, value) => {
            const command = String(value).trim().toLowerCase();
            let encoded = 1;
            if (command !== 'read') {
                const match = /^(10[1-9]|11[0-9]|12[0-8])\s*=\s*([1-3])$/.exec(command);
                if (!match) throw new Error('Usa read o código=valor (101–128, valor 1–3)');
                encoded = (Number(match[1]) << 8) | Number(match[2]);
            }
            await entity.write('hvacThermostat', {0x0064: {value: encoded, type: 0x21}});
        },
    },
    mitsubishi_trigger_ota: {
        key: ['trigger_ota', 'ota_check'],
        convertSet: async (entity, key, value) => {
            if (key === 'ota_check' && value !== 'check') throw new Error('Use check');
            await entity.write('hvacThermostat', {0x006B: {value: 1, type: 0x20}});
            if (key === 'trigger_ota') return {state: {trigger_ota: value}};
        },
    },
    mitsubishi_ota_diagnostics: {
        key: ['firmware_version', 'ota_last_check_age', 'ota_query_status'],
        convertGet: async (entity) => {
            await entity.read('hvacThermostat', [0x0068, 0x0069, 0x006A]);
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
        .withDescription('Possible filter reminder from CN105 0x09 (model-dependent)'),
    e.text('trigger_ota', ea.STATE_SET)
        .withDescription('Request an OTA check on firmware 0.0.1.11 or later'),
    e.enum('ota_check', ea.SET, ['check']).withDescription('Request an OTA check'),
    e.text('firmware_version', ea.STATE_GET).withDescription('Installed CN105 firmware version'),
    e.numeric('ota_last_check_age', ea.STATE_GET).withUnit('s')
        .withDescription('Seconds since the last OTA check answered by the coordinator; unknown until a response'),
    e.enum('ota_query_status', ea.STATE_GET, otaQueryStatuses).withDescription('Result of the latest OTA query'),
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
    e.numeric('cn105_sub_mode', ea.STATE_GET)
        .withDescription('Raw CN105 0x09 sub-mode byte'),
    e.numeric('cn105_auto_sub_mode', ea.STATE_GET)
        .withDescription('Raw CN105 0x09 AUTO sub-mode byte'),
    e.text('cn105_sub_mode_name', ea.STATE).withDescription('Decoded 0x09 sub-mode (model-dependent)'),
    e.text('cn105_auto_sub_mode_name', ea.STATE).withDescription('Decoded 0x09 AUTO sub-mode (model-dependent)'),
    ...Object.entries(advancedControls).map(([key, config]) =>
        e.enum(key, ea.ALL, Object.values(config.values))),
    e.numeric('power', ea.STATE_GET).withUnit('W').withDescription('Reported CN105 input power'),
    e.numeric('energy', ea.STATE_GET).withUnit('kWh').withDescription('Reported CN105 cumulative energy'),
    e.enum('cn105_stage', ea.STATE_GET, stages).withDescription('CN105 0x09 stage (model-dependent)'),
    e.numeric('remote_temperature', ea.ALL).withUnit('°C').withValueMin(0).withValueMax(40).withValueStep(0.5)
        .withDescription('External room sensor (9–40 °C); 0 restores internal sensor; expires after 30 minutes'),
    e.text('cn105_function_command', ea.SET).withDescription('With unit OFF: read or code=value (101–128, 1–3)'),
    e.enum('cn105_function_status', ea.STATE_GET, functionStatuses),
    e.text('cn105_functions', ea.STATE_GET).withDescription('Last read table of supported function codes and values'),
    e.binary('cn105_installer_ack', ea.STATE_GET, true, false).withDescription('Last installer handshake acknowledged'),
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
    try {
        await endpoint.read('hvacThermostat', [0x0051, 0x005B, 0x005C]);
    } catch (e) { /* ignore */ }
    try {
        await endpoint.read('hvacThermostat', [0x005D, 0x005E, 0x005F, 0x0060, 0x0061, 0x0062, 0x0063]);
    } catch (e) { /* ignore */ }
    try {
        await endpoint.read('hvacThermostat', [0x0068, 0x0069, 0x006A]);
    } catch (e) { /* Older firmware does not expose OTA diagnostics. */ }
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
        tzLocal.mitsubishi_advanced_controls,
        tzLocal.mitsubishi_remote_temperature,
        tzLocal.mitsubishi_advanced_telemetry,
        tzLocal.mitsubishi_functions,
        tzLocal.mitsubishi_trigger_ota,
        tzLocal.mitsubishi_ota_diagnostics,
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

