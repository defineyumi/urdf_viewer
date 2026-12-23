/**
 * Motor / robot / protocol specs, ported from src/module_spec.py.
 *
 * Unknown parameters are represented as `null` (never defaulted during checks).
 * Fields with `_m` suffix are motor-side (before reduction); `_j` suffix are
 * joint-side (after reduction).
 */

export const UNKNOWN_TOKENS = new Set(['', '?', '未知', '未提供', 'none', 'null', 'nan', 'unknown', 'n/a', 'na']);

export const ETA_BANDS = {
    '行星': [0.80, 0.97],
    '谐波': [0.65, 0.85],
    '摆线针轮': [0.85, 0.95],
    '未指定': [0.60, 0.98]
};
export const DEFAULT_REDUCER_TYPE = '行星';

export function reducerTypeOptions() {
    return Object.keys(ETA_BANDS).filter(k => k !== '未指定').concat(['未指定']);
}

export function efficiencyBand(reducerType) {
    return ETA_BANDS[reducerType || ''] || ETA_BANDS['未指定'];
}

export function opt(value) {
    if (value === null || value === undefined) return null;
    if (typeof value === 'string') {
        const text = value.trim();
        if (UNKNOWN_TOKENS.has(text.toLowerCase())) return null;
        const v = parseFloat(text);
        return Number.isFinite(v) ? v : null;
    }
    const n = Number(value);
    return Number.isFinite(n) ? n : null;
}

export function optInt(value) {
    const v = opt(value);
    return v === null ? null : Math.trunc(v);
}

export function textOr(value, fallback = '') {
    if (value === null || value === undefined) return fallback;
    return String(value);
}

export const PARAM_LABELS = {
    N: '减速比',
    v_bus: '母线电压',
    ke_v_per_krpm: '反电动势 Ke',
    kt_nom: '标称 Kt',
    r_line: '线电阻',
    l_dq: 'd/q 电感',
    n_rated: '额定转速(电机)',
    n_max: '最高转速(电机)',
    t_pk_m: '峰值扭矩(电机)',
    i_pk: '峰值电流',
    t_rt_m: '额定扭矩(电机)',
    i_rt: '额定电流',
    p_pk: '峰值功率',
    p_rt: '额定功率',
    j_rotor: '转子惯量',
    t_pk_j: '峰值扭矩(关节侧)',
    t_ct_long_j: '连续扭矩(长期)',
    t_ct_10min_j: '连续扭矩(10min)',
    t_ct_j: '连续扭矩(轮侧)',
    n_rt_j: '额定转速(关节侧)',
    n_pk_j: '峰值转速(关节侧)',
    encoder_res: '编码器精度',
    mass: '单模组质量',
    tire_mass: '轮胎质量',
    reducer_type: '减速器类型',
    m_body: '整机质量',
    m_load: '负载质量',
    l1: 'L1 髋侧向偏置',
    l2: 'L2 大腿',
    l3: 'L3 小腿',
    r_wheel: '轮半径',
    l_min: '行程下限',
    l_max: '行程上限',
    v_max: '最高车速',
    step_h: '台阶高度',
    slope_deg: '斜坡角度',
    cruise_h: '巡航站高',
    n_contact: '越障接触点数',
    dyn_factor: '动态系数',
    mu_limit: '附着系数上限',
    g: '重力加速度',
    urdf_path: 'URDF 路径'
};

export function labelOf(attr) {
    return PARAM_LABELS[attr] || attr;
}

// ---------------------------------------------------------------------------
// Field definitions (type: 'num' | 'int' | 'text')
// ---------------------------------------------------------------------------

const JOINT_FIELDS = [
    ['name', 'text'], ['N', 'num'], ['v_bus', 'num'], ['ke_v_per_krpm', 'num'],
    ['kt_nom', 'num'], ['r_line', 'num'], ['l_dq', 'num'], ['n_rated', 'num'],
    ['n_max', 'num'], ['t_pk_m', 'num'], ['i_pk', 'num'], ['t_rt_m', 'num'],
    ['i_rt', 'num'], ['p_pk', 'num'], ['p_rt', 'num'], ['j_rotor', 'num'],
    ['t_pk_j', 'num'], ['t_ct_long_j', 'num'], ['t_ct_10min_j', 'num'],
    ['n_rt_j', 'num'], ['n_pk_j', 'num'], ['encoder_res', 'num'], ['mass', 'num'],
    ['reducer_type', 'text']
];

const WHEEL_FIELDS = [
    ['name', 'text'], ['N', 'num'], ['v_bus', 'num'], ['ke_v_per_krpm', 'num'],
    ['kt_nom', 'num'], ['r_line', 'num'], ['l_dq', 'num'], ['n_rated', 'num'],
    ['n_max', 'num'], ['t_pk_m', 'num'], ['i_pk', 'num'], ['t_rt_m', 'num'],
    ['i_rt', 'num'], ['p_pk', 'num'], ['p_rt', 'num'], ['j_rotor', 'num'],
    ['t_pk_j', 'num'], ['t_ct_j', 'num'], ['mass', 'num'], ['tire_mass', 'num'],
    ['reducer_type', 'text']
];

const ROBOT_FIELDS = [
    ['name', 'text'], ['m_body', 'num'], ['m_load', 'num'], ['l1', 'num'], ['l2', 'num'],
    ['l3', 'num'], ['r_wheel', 'num'], ['l_min', 'num'], ['l_max', 'num'],
    ['v_max', 'num'], ['step_h', 'num'], ['slope_deg', 'num'], ['cruise_h', 'num'],
    ['n_contact', 'int'], ['dyn_factor', 'num'], ['mu_limit', 'num'], ['g', 'num'],
    ['urdf_path', 'text']
];

const LEGACY_ALIASES = {
    t_rt_s1_m: 't_rt_m',
    i_rt_s1: 'i_rt',
    p_rt_s1: 'p_rt',
    t_ct_s1_j: 't_ct_j'
};

function specFromDict(fields, defaults, data, aliases = null) {
    const src = data || {};
    const merged = { ...src };
    if (aliases) {
        for (const [oldKey, newKey] of Object.entries(aliases)) {
            if (oldKey in src && !(newKey in src)) merged[newKey] = src[oldKey];
        }
    }
    const out = {};
    for (const [name, type] of fields) {
        if (!(name in merged)) { out[name] = null; continue; }
        const value = merged[name];
        if (type === 'text') out[name] = textOr(value) || null;
        else if (type === 'int') out[name] = optInt(value);
        else out[name] = opt(value);
    }
    if (!out.name) out.name = defaults.name;
    return out;
}

export function defaultJointSpec() {
    return {
        name: 'JRM-C10483.5-20',
        N: 20.4, v_bus: 72.0, ke_v_per_krpm: 12.1, kt_nom: 0.2, r_line: 0.161,
        l_dq: null, n_rated: 3200.0, n_max: 3800.0, t_pk_m: 17.7, i_pk: 112.0,
        t_rt_m: 3.1, i_rt: 17.5, p_pk: 2840.0, p_rt: 1030.0, j_rotor: 1.78e-4,
        t_pk_j: 300.0, t_ct_long_j: 40.0, t_ct_10min_j: 55.0, n_rt_j: 150.0,
        n_pk_j: 190.0, encoder_res: 0.011, mass: 1.96, reducer_type: DEFAULT_REDUCER_TYPE
    };
}

export function defaultWheelSpec() {
    return {
        name: 'JRM-C9579.6-008',
        N: 8.0, v_bus: 72.0, ke_v_per_krpm: 10.28, kt_nom: 0.1701, r_line: 0.1664,
        l_dq: 336.7e-6, n_rated: 3300.0, n_max: 3300.0, t_pk_m: 8.02, i_pk: 84.0,
        t_rt_m: 2.27, i_rt: 15.3, p_pk: 1980.0, p_rt: 780.0, j_rotor: 1.25e-4,
        t_pk_j: 60.0, t_ct_j: 18.0, mass: 1.6, tire_mass: 1.5,
        reducer_type: DEFAULT_REDUCER_TYPE
    };
}

export function defaultRobotSpec() {
    return {
        name: '四轮足 70kg',
        m_body: 70.0, m_load: 0.0,
        l1: 0.1565, l2: 0.3, l3: 0.3, r_wheel: 0.0975,
        l_min: 0.0, l_max: 0.0,
        v_max: 3.5, step_h: 0.30, slope_deg: 30.0, cruise_h: 0.40,
        n_contact: 4, dyn_factor: 1.5, mu_limit: 0.8, g: 9.81, urdf_path: null
    };
}

export function defaultTuningTarget() {
    return {
        f_n_min: 4.0, f_n_max: 24.0, f_n_step: 4.0, zeta: 0.7,
        f_n_hip_roll: null, f_n_hip_pitch: null, f_n_knee: null, f_n_wheel: null
    };
}

export function defaultCanMitSpec() {
    return {
        kp_bits: 12, kp_range: 500.0,
        kd_bits: 9, kd_range: 50.0,
        pos_bits: 16, pos_range: 25.0,
        vel_bits: 12, vel_range: 36.0,
        tau_bits: 12, tau_range: 360.0
    };
}

const TUNING_FIELDS = [
    ['f_n_min', 'num'], ['f_n_max', 'num'], ['f_n_step', 'num'], ['zeta', 'num'],
    ['f_n_hip_roll', 'num'], ['f_n_hip_pitch', 'num'], ['f_n_knee', 'num'], ['f_n_wheel', 'num']
];

const PROTOCOL_FIELDS = [
    ['kp_bits', 'int'], ['kp_range', 'num'], ['kd_bits', 'int'], ['kd_range', 'num'],
    ['pos_bits', 'int'], ['pos_range', 'num'], ['vel_bits', 'int'], ['vel_range', 'num'],
    ['tau_bits', 'int'], ['tau_range', 'num']
];

export const FIELD_DEFS = {
    joint: JOINT_FIELDS,
    wheel: WHEEL_FIELDS,
    robot: ROBOT_FIELDS,
    tuning: TUNING_FIELDS,
    protocol: PROTOCOL_FIELDS
};

export function jointSpecFromDict(data) {
    return specFromDict(JOINT_FIELDS, defaultJointSpec(), data);
}
export function wheelSpecFromDict(data) {
    return specFromDict(WHEEL_FIELDS, defaultWheelSpec(), data, LEGACY_ALIASES);
}
export function robotSpecFromDict(data) {
    return specFromDict(ROBOT_FIELDS, defaultRobotSpec(), data);
}

const BANDWIDTH_KEY = {
    '髋滚转': 'f_n_hip_roll',
    '髋俯仰': 'f_n_hip_pitch',
    '膝': 'f_n_knee',
    '轮': 'f_n_wheel'
};

export const MAX_SWEEP_POINTS = 64;

export function measuredFn(tuning, group) {
    const key = BANDWIDTH_KEY[group];
    const value = key ? tuning[key] : null;
    if (value === null || value === undefined || value <= 0) return null;
    return Number(value);
}

export function bandwidthSweep(tuning) {
    const lo = tuning.f_n_min, hi = tuning.f_n_max, step = tuning.f_n_step;
    if (lo === null || hi === null || step === null) return [];
    if (lo <= 0 || step <= 0 || hi < lo) return [];
    const points = [];
    let value = lo;
    while (value <= hi + 1e-9 && points.length < MAX_SWEEP_POINTS) {
        points.push(Number(value.toFixed(6)));
        value += step;
    }
    if (points.length && Math.abs(points[points.length - 1] - hi) > 1e-9 && points.length < MAX_SWEEP_POINTS) {
        points.push(Number(hi));
    }
    return points;
}

export function sweepTruncated(tuning) {
    const lo = tuning.f_n_min, hi = tuning.f_n_max, step = tuning.f_n_step;
    if (lo === null || hi === null || step === null) return false;
    if (lo <= 0 || step <= 0 || hi < lo) return false;
    let count = Math.floor((hi - lo) / step + 1e-9) + 1;
    if (Math.abs((lo + (count - 1) * step) - hi) > 1e-9) count += 1;
    return count > MAX_SWEEP_POINTS;
}

export function tuningTargetFromDict(data) {
    const defaults = defaultTuningTarget();
    const src = data || {};
    const out = {};
    for (const key of Object.keys(defaults)) {
        out[key] = key in src ? opt(src[key]) : defaults[key];
    }
    // ux editable fields are plain numbers when present
    return out;
}

export function canMitFromDict(data) {
    const defaults = defaultCanMitSpec();
    const src = data || {};
    const out = {};
    for (const key of Object.keys(defaults)) {
        out[key] = key in src ? optInt(src[key]) ?? defaults[key] : defaults[key];
    }
    return out;
}

export function robotTotalMass(robot) {
    if (robot.m_body === null || robot.m_body === undefined) return null;
    if (robot.m_load === null || robot.m_load === undefined) return null;
    return robot.m_body + robot.m_load;
}

export function defaultPackage() {
    return {
        joint: defaultJointSpec(),
        wheel: defaultWheelSpec(),
        robot: defaultRobotSpec(),
        tuning: defaultTuningTarget(),
        protocol: defaultCanMitSpec()
    };
}

export function packageFromDict(data) {
    const d = data || {};
    return {
        joint: jointSpecFromDict(d.joint || {}),
        wheel: wheelSpecFromDict(d.wheel || {}),
        robot: robotSpecFromDict(d.robot || {}),
        tuning: tuningTargetFromDict(d.tuning || {}),
        protocol: canMitFromDict(d.protocol || {})
    };
}

export function packageToDict(pkg) {
    return {
        joint: { ...pkg.joint },
        wheel: { ...pkg.wheel },
        robot: { ...pkg.robot },
        tuning: { ...pkg.tuning },
        protocol: { ...pkg.protocol }
    };
}

export function unknownFields(pkg) {
    const out = {};
    const groups = [['关节模组', pkg.joint, JOINT_FIELDS], ['轮模组', pkg.wheel, WHEEL_FIELDS], ['整机与性能', pkg.robot, ROBOT_FIELDS]];
    for (const [groupName, obj, fields] of groups) {
        const missing = fields.map(f => f[0]).filter(name => name !== 'name' && (obj[name] === null || obj[name] === undefined));
        if (missing.length) out[groupName] = missing;
    }
    return out;
}

const VENDOR_FIELDS = {
    joint: JOINT_FIELDS.map(f => f[0]).filter(n => n !== 'name'),
    wheel: WHEEL_FIELDS.map(f => f[0]).filter(n => n !== 'name')
};

export function vendorFields() {
    return JSON.parse(JSON.stringify(VENDOR_FIELDS));
}

/** Return a copy with all vendor-provided motor/wheel fields set to null. */
export function blankModules(pkg = null) {
    const out = pkg ? JSON.parse(JSON.stringify(pkg)) : defaultPackage();
    for (const [key, names] of Object.entries(VENDOR_FIELDS)) {
        for (const name of names) out[key][name] = null;
    }
    return out;
}

export const DEFAULT_PRESET_NAME = '四轮足 70kg（JRM-C10483 / JRM-C9579）';

export function listPresets() {
    return [DEFAULT_PRESET_NAME, '空白（模组参数待填）'];
}

export function presetPackage(name) {
    if (name === '空白（模组参数待填）') return blankModules(defaultPackage());
    return defaultPackage();
}

export function serializePackage(pkg) {
    return JSON.stringify(packageToDict(pkg), null, 2);
}

export function parsePackageJson(text) {
    const data = JSON.parse(text);
    return packageFromDict(data);
}

export function makeRobotSpec(overrides = {}) {
    return { ...defaultRobotSpec(), ...overrides };
}
