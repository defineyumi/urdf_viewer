/**
 * Generate RL training / deployment configuration from tuned motor parameters
 * and the current URDF pose.
 *
 * Covers:
 *  - default_joint_angles, init_state.pos[2], base_height_target_normal,
 *    clearance_height_target
 *  - per-joint Kp/Kd (with bandwidth), action_scale, action clip, decimation
 *  - domain randomization ranges (motor strength / kp / kd / delay ...)
 *  - soft_dof_pos_limit / soft_torque_limit / soft_dof_vel_limit
 *  - deployment (CANMIT quantized kp/kd, neutral pose sync reminder)
 */
import {
    labelOf, measuredFn, defaultCanMitSpec
} from './motorSpec.js';
import {
    computeKpKd, quantize, solveBandwidth, snakeName
} from './tuner.js';
import { armature, effectiveMaxRpm, RPM2RAD } from './checker.js';
import { solveStandPose } from './kinematics.js';
import { legGroups } from './urdfModel.js';
import { classifyJoints } from './inertia.js';

const GROUP_ORDER = ['髋滚转', '髋俯仰', '膝', '轮'];

function positive(v) { return Number.isFinite(v) && v > 0; }

export function groupTorqueLimits(group, pkg) {
    const j = pkg.joint, w = pkg.wheel;
    if (group === '轮') {
        return { torqueCont: w.t_ct_j ?? null, torquePeak: w.t_pk_j ?? null, module: w };
    }
    return { torqueCont: j.t_ct_long_j ?? null, torquePeak: j.t_pk_j ?? null, module: j };
}

export function groupVelocityLimit(group, pkg) {
    const { module } = groupTorqueLimits(group, pkg);
    if (positive(module.n_max) && positive(module.v_bus) && positive(module.ke_v_per_krpm) && positive(module.N)) {
        return effectiveMaxRpm(module.n_max, module.v_bus, module.ke_v_per_krpm) / module.N * RPM2RAD;
    }
    return null;
}

/**
 * action_scale derivations.
 *  - manual: use provided value (e.g. 0.25)
 *  - travel: (q_upper - q_lower) / 2 / actionRange
 *  - torque: torqueLimit / (kp * actionRange)
 * Returns the chosen scale plus diagnostics.
 */
export function deriveActionScale({
    lower, upper, kp, torqueLimit, mode = 'manual', manual = 0.25, actionRange = 1.0
}) {
    const hasLimits = Number.isFinite(lower) && Number.isFinite(upper) && upper > lower;
    const travelHalf = hasLimits ? (upper - lower) / 2 : null;
    let value;
    let formula;
    if (mode === 'travel' && travelHalf !== null) {
        value = travelHalf / actionRange;
        formula = `(upper-lower)/2/${actionRange} = ${value.toFixed(4)}`;
    } else if (mode === 'torque' && positive(kp) && positive(torqueLimit)) {
        value = torqueLimit / (kp * actionRange);
        formula = `tau_limit/(kp·${actionRange}) = ${value.toFixed(4)}`;
    } else {
        value = manual;
        formula = `manual = ${value}`;
        if (mode === 'travel' && travelHalf === null) formula += ' (缺少关节限位，回落手填值)';
        if (mode === 'torque' && !(positive(kp) && positive(torqueLimit))) formula += ' (缺少 kp/力矩上限，回落手填值)';
    }
    return {
        value,
        formula,
        mode,
        travelHalf,
        torquePerAction: positive(kp) ? kp * value : null,
        saturationError: positive(kp) && positive(torqueLimit) ? torqueLimit / kp : null,
        actionToDeg: value * 180 / Math.PI
    };
}

function lowerUpperForJoint(group, jointNames, model) {
    let lo = Infinity, hi = -Infinity;
    for (const name of jointNames) {
        const j = model?.jointsByName?.get(name);
        if (!j || !j.limits) continue;
        if (Number.isFinite(j.limits.lower)) lo = Math.min(lo, j.limits.lower);
        if (Number.isFinite(j.limits.upper)) hi = Math.max(hi, j.limits.upper);
    }
    return Number.isFinite(lo) && Number.isFinite(hi) ? [lo, hi] : [null, null];
}

function jointsForGroup(group, model) {
    const groups = model ? groupByJoint(model) : {};
    return Object.entries(groups).filter(([, g]) => g === group).map(([n]) => n);
}

function groupByJoint(model) {
    const driven = model.joints.filter(j => j.type === 'revolute' || j.type === 'continuous');
    return classifyJoints(driven.map(j => j.name));
}

/**
 * Build the complete RL config.
 * @param {object} options
 */
export function buildRlConfig(options) {
    const pkg = options.package;
    if (!pkg) throw new Error('buildRlConfig 需要 package');
    const model = options.model || null;
    const perGroup = options.perGroup || {}; // group -> J_load
    const tuning = pkg.tuning;
    const proto = pkg.protocol || defaultCanMitSpec();
    const zeta = tuning.zeta;
    const selected = options.selectBandwidth || {};
    const targetHeight = options.targetHeight ?? partialNumber(pkg.robot, 'cruise_h') ?? null;
    const stepHeight = options.stepHeight ?? pkg.robot.step_h ?? 0;
    const clearanceMargin = options.clearanceMargin ?? 0.03;
    const softDofPosLimit = options.softDofPosLimit ?? 0.9;
    const softDofVelLimit = options.softDofVelLimit ?? 1.0;
    const softTorqueLimit = options.softTorqueLimit ?? 1.0;
    const decimation = options.decimation ?? 4;
    const dr = options.domainRand || {};
    const matchReference = options.actionScale?.matchReference === true;

    const warnings = [];
    const groups = [];

    for (const name of GROUP_ORDER) {
        const mod = name === '轮' ? pkg.wheel : pkg.joint;
        const override = options.pdOverride?.[name];
        const hasOverride = Boolean(override && positive(override.kp) && positive(override.kd));
        const hasMotor = positive(mod.j_rotor) && positive(mod.N);
        const hasLoad = name in perGroup;
        const fN = selected[name] ?? measuredFn(tuning, name);
        const hasFnInput = fN !== null && positive(fN);
        if (!hasOverride && !(hasMotor && hasLoad)) {
            if (name === '轮' && !hasLoad) continue; // wheel-less robots: not a warning
            if (!hasFnInput) {
                warnings.push(`${name}：未指定 f_n，也未填 kp/kd`);
            } else {
                const miss = [];
                if (!hasMotor) miss.push('转子惯量/减速比');
                if (!hasLoad) miss.push('URDF 关节组');
                warnings.push(`${name}：缺 ${miss.join('、')}，无法由 f_n 换算 Kp/Kd（可在 PD 表直接填 kp/kd）`);
            }
            continue;
        }
        const arm = hasMotor ? armature(mod.j_rotor, mod.N) : null;
        const jLoad = hasLoad ? perGroup[name] : null;
        const overrideJ = override && positive(override.j_total) ? override.j_total : null;
        const jTotal = arm !== null && jLoad !== null && jLoad !== undefined ? arm + jLoad : overrideJ;
        const lims = groupTorqueLimits(name, pkg);
        const uLim = options.groupLimits?.[name] || null;
        const urdfTorque = uLim && positive(uLim.effort) ? uLim.effort : null;
        const urdfVel = uLim && positive(uLim.velocity) ? uLim.velocity : null;
        const torquePeak = urdfTorque !== null ? urdfTorque : lims.torquePeak;
        const motorVel = groupVelocityLimit(name, pkg);
        const velLimit = urdfVel !== null && motorVel !== null ? Math.min(urdfVel, motorVel)
            : (urdfVel !== null ? urdfVel : motorVel);
        const jointNames = model ? jointsForGroup(name, model) : [];
        const [jLo, jHi] = lowerUpperForJoint(name, jointNames, model);

        let kp = null, kd = null, fActual = null, kdCrit = null;
        let zetaEff = zeta;
        let fNDisplay = fN;
        if (hasOverride) {
            // direct PD input: kp is the anchor, kd is taken as given
            kp = override.kp; kd = override.kd;
            if (jTotal !== null) {
                const back = solveBandwidth(jTotal, kp);
                fActual = back.fN; kdCrit = back.kdCrit;
                fNDisplay = positive(override.f_n) ? override.f_n : fActual;
                zetaEff = kd / (2 * Math.sqrt(kp * jTotal));
            } else {
                fNDisplay = positive(override.f_n) ? override.f_n : null;
                zetaEff = positive(override.zeta) ? override.zeta : null;
            }
        } else if (fN !== null && positive(fN)) {
            if (jTotal === null) {
                warnings.push(`${name}：缺少 J_total，无法由 f_n 换算 Kp/Kd`);
            } else {
                const res = computeKpKd(jTotal, fN, zeta);
                kp = res.kp; kd = res.kd;
                const back = solveBandwidth(jTotal, kp);
                fActual = back.fN; kdCrit = back.kdCrit;
            }
        } else {
            warnings.push(`${name}：未指定目标带宽 f_n，无法计算 Kp/Kd`);
        }

        const noiseStd = positive(options.actionScale?.noiseStd) ? options.actionScale.noiseStd : 1.0;
        const referenceTorquePerAction = positive(options.actionScale?.referenceTorquePerAction)
            ? options.actionScale.referenceTorquePerAction : 7.5; // 官方基线: kp=30 × action_scale=0.25
        const actionManual = options.actionScale?.manual?.[name]
            ?? (name === '髋滚转' ? (options.actionScale?.hipRollManual ?? 0.125)
                : (options.actionScale?.manualDefault ?? 0.25));
        let actionInfo = null;
        let recommendedScale = null;
        if (kp !== null) {
            recommendedScale = referenceTorquePerAction / kp;
            if (matchReference) {
                const matchInfo = deriveActionScale({
                    lower: jLo, upper: jHi, kp, torqueLimit: torquePeak,
                    mode: 'manual', manual: recommendedScale, actionRange: 1.0
                });
                matchInfo.mode = 'match';
                matchInfo.formula = `参考每 action 力矩 ${referenceTorquePerAction} / kp = ${recommendedScale.toFixed(4)}`;
                actionInfo = matchInfo;
            } else {
                actionInfo = deriveActionScale({
                    lower: jLo, upper: jHi, kp,
                    torqueLimit: torquePeak,
                    mode: options.actionScale?.mode || 'manual',
                    manual: actionManual,
                    actionRange: options.actionScale?.actionRange ?? 1.0
                });
            }
            actionInfo.recommendedValue = recommendedScale;
            actionInfo.referenceTorquePerAction = referenceTorquePerAction;
            actionInfo.noiseStd = noiseStd;
            // One action unit = kp·action_scale N·m; PPO exploration scales action
            // by init_noise_std, so torque jitter at 1σ = kp·action_scale·noiseStd.
            actionInfo.noiseTorque = actionInfo.torquePerAction !== null
                ? actionInfo.torquePerAction * noiseStd : null;
            const torquePeakForNoise = torquePeak;
            if (actionInfo.noiseTorque !== null && torquePeakForNoise !== null
                && actionInfo.noiseTorque > torquePeakForNoise) {
                warnings.push(`${name}：动作噪声 1σ 力矩 ${actionInfo.noiseTorque.toFixed(1)} N·m 超过峰值扭矩 ${torquePeakForNoise} N·m（建议降低 action_scale）`);
            }
        }

        const kpQ = kp !== null ? quantize(kp, proto.kp_bits, proto.kp_range) : null;
        const kdQ = kd !== null ? quantize(kd, proto.kd_bits, proto.kd_range) : null;

        groups.push({
            name,
            jointNames,
            N: mod.N ?? null,
            arm,
            j_load: jLoad,
            j_total: jTotal,
            f_n: fNDisplay,
            f_n_actual: fActual,
            zeta: zetaEff,
            kd_crit: kdCrit,
            kp,
            kd,
            kd_over_kp: (kp !== null && kd !== null) ? kd / kp : null,
            torqueCont: lims.torqueCont,
            torquePeak,
            velocityLimit: velLimit,
            jointLimits: jLo !== null ? { lower: jLo, upper: jHi } : null,
            actionScale: actionInfo,
            deploy: kp !== null ? {
                kp_quant: kpQ.code,
                kd_quant: kdQ.code,
                kp_lsb: kpQ.lsb,
                kd_lsb: kdQ.lsb,
                kp_over: kpQ.over,
                kd_over: kdQ.over,
                kp_err: kpQ.err,
                kd_err: kdQ.err
            } : null
        });

        if (kp !== null && kpQ.over) warnings.push(`${name}：Kp=${kp.toFixed(1)} 超出协议量程 ${proto.kp_range}`);
        if (kd !== null && kdQ.over) warnings.push(`${name}：Kd=${kd.toFixed(2)} 超出协议量程 ${proto.kd_range}`);
        if (velLimit !== null && velLimit > (proto.vel_range ?? Infinity) / 2) {
            warnings.push(`${name}：关节侧速度上限 ${velLimit.toFixed(1)} rad/s 超出协议速度字段 ±${(proto.vel_range / 2).toFixed(0)}`);
        }
    }

    // ---- Pose / height section ----
    const poseSection = {
        targetHeight,
        xf: options.xf ?? 0,
        stepHeight,
        clearanceMargin,
        baseHeightTargetNormal: targetHeight,
        clearanceHeightTarget: targetHeight !== null
            ? -(targetHeight - stepHeight - clearanceMargin) : null,
        defaultJointAngles: null,
        legs: [],
        poseErrors: []
    };
    if (model && targetHeight !== null) {
        try {
            const solved = solveStandPose(model, {
                height: targetHeight,
                xf: options.xf ?? 0,
                legGroundHeights: options.legGroundHeights || {}
            });
            const angles = {};
            for (const j of model.joints) {
                if (['revolute', 'continuous', 'prismatic'].includes(j.type)) angles[j.name] = 0;
            }
            Object.assign(angles, solved.pose);
            poseSection.defaultJointAngles = angles;
            poseSection.legs = solved.legs.map(l => ({
                foot: l.foot,
                jointNames: l.jointNames,
                q1: l.q1,
                q2: l.q2,
                method: l.method,
                residual: l.residual,
                withinLimits: l.withinLimits,
                contactX: l.contactX,
                contactZ: l.contactZ
            }));
            for (const l of solved.legs) {
                if (!l.withinLimits) poseSection.poseErrors.push(`${l.foot}：关节角超出 URDF 限位`);
                if (l.residual > 1e-3) poseSection.poseErrors.push(`${l.foot}：逆解残差 ${l.residual.toExponential(2)} m，姿态可能不可达`);
            }
        } catch (err) {
            poseSection.poseErrors.push(`姿态逆解失败：${err.message}`);
        }
    }

    // ---- Domain randomization ----
    const kpTol = dr.kp_tolerance ?? 0.10;
    const domainRand = {
        randomize_kp: true,
        kp_range: dr.kp_range ?? [Number((1 - kpTol).toFixed(3)), Number((1 + kpTol).toFixed(3))],
        randomize_kd: true,
        kd_range: dr.kd_range ?? [Number((1 - kpTol).toFixed(3)), Number((1 + kpTol).toFixed(3))],
        randomize_motor_strength: true,
        motor_strength_range: dr.motor_strength_range ?? [0.9, 1.1],
        delay: dr.delay ?? true,
        payload_mass_range: dr.payload_mass_range ?? [-1, 2],
        com_displacement_range: dr.com_displacement_range ?? [-0.05, 0.05],
        friction_range: dr.friction_range ?? [0.2, 1.25],
        disturbance: dr.disturbance ?? true,
        disturbance_range: dr.disturbance_range ?? [-30, 30],
        disturbance_interval: dr.disturbance_interval ?? 8,
        push_robots: dr.push_robots ?? true,
        push_interval_s: dr.push_interval_s ?? 16,
        max_push_vel_xy: dr.max_push_vel_xy ?? 1.0
    };

    const control = {
        control_type: 'P',
        actionScaleMode: matchReference ? 'match' : (options.actionScale?.mode || 'manual'),
        actionRange: options.actionScale?.actionRange ?? 1.0,
        actionClip: options.actionClip ?? 100.0,
        hipReduction: options.actionScale?.hipReduction ?? 1.0,
        decimation,
        softDofPosLimit,
        softDofVelLimit,
        softTorqueLimit
    };

    const snippet = buildTrainingSnippet({ pkg, groups, poseSection, control });
    const deploySnippet = buildDeploySnippet({ groups, poseSection, proto });

    return {
        groups,
        pose: poseSection,
        domainRand,
        control,
        warnings,
        snippet,
        deploySnippet
    };
}

function partialNumber(obj, key) {
    const v = obj?.[key];
    return Number.isFinite(v) ? v : null;
}

function fmtNum(v, digits = 4) {
    if (v === null || v === undefined) return 'None';
    if (!Number.isFinite(v)) return 'None';
    return Number(v.toFixed(digits)).toString();
}

function buildTrainingSnippet({ pkg, groups, poseSection, control }) {
    const lines = [];
    lines.push('# ===== 由 urdf_viewer 工程计算生成（训练配置片段） =====');
    lines.push('');
    lines.push('# --- 1) 姿态与高度 ---');
    if (poseSection.defaultJointAngles) {
        lines.push('class init_state:');
        lines.push(`    pos = [0.0, 0.0, ${fmtNum(poseSection.baseHeightTargetNormal, 4)}]`);
        lines.push('    default_joint_angles = {');
        for (const [name, value] of Object.entries(poseSection.defaultJointAngles)) {
            lines.push(`        '${name}': ${fmtNum(value, 6)},`);
        }
        lines.push('    }');
    } else {
        lines.push('# 未能计算默认姿态（无 URDF 模型或目标高度无效）');
    }
    lines.push('');
    lines.push('class rewards:');
    lines.push(`    base_height_target_normal = ${fmtNum(poseSection.baseHeightTargetNormal, 4)}`);
    lines.push(`    clearance_height_target = ${fmtNum(poseSection.clearanceHeightTarget, 4)}` +
        `  # -(H - step_h - ${poseSection.clearanceMargin})`);
    lines.push(`    soft_dof_pos_limit = ${fmtNum(control.softDofPosLimit, 2)}`);
    lines.push(`    soft_dof_vel_limit = ${fmtNum(control.softDofVelLimit, 2)}`);
    lines.push(`    soft_torque_limit = ${fmtNum(control.softTorqueLimit, 2)}`);
    lines.push('');
    lines.push('# --- 2) PD 与动作缩放 ---');
    lines.push('class control:');
    lines.push("    control_type = 'P'");
    const stiff = groups.filter(g => g.kp !== null).map(g => `'${g.name}': ${fmtNum(g.kp, 3)}`);
    const damp = groups.filter(g => g.kp !== null).map(g => `'${g.name}': ${fmtNum(g.kd, 4)}`);
    lines.push(`    stiffness = {${stiff.join(', ')}}  # N·m/rad`);
    lines.push(`    damping = {${damp.join(', ')}}  # N·m·s/rad`);
    const scales = groups.map(g => g.actionScale
        ? `'${g.name}': ${fmtNum(g.actionScale.value * (g.name === '髋滚转' && control.actionScaleMode !== 'match' ? control.hipReduction : 1), 4)}`
        : null).filter(Boolean);
    lines.push(`    action_scale = {${scales.join(', ')}}`);
    lines.push(`    hip_reduction = ${fmtNum(control.hipReduction, 3)}`);
    lines.push(`    clip_actions = ${fmtNum(control.actionClip, 1)}`);
    lines.push(`    decimation = ${control.decimation}`);
    lines.push('');
    lines.push('# --- 3) 关节级汇总 ---');
    lines.push('# 关节组 | kp | kd | kd/kp | f_n(Hz) | 饱和误差(rad) | 每单位 action 力矩(N·m) | 1σ 噪声力矩(N·m) | 建议 action_scale | 关节限位余量');
    for (const g of groups) {
        const sat = g.actionScale?.saturationError;
        const perAct = g.actionScale?.torquePerAction;
        const noiseTorque = g.actionScale?.noiseTorque;
        const recScale = g.actionScale?.recommendedValue;
        lines.push(`# ${g.name} | ${fmtNum(g.kp, 2)} | ${fmtNum(g.kd, 3)} | ${fmtNum(g.kd_over_kp, 4)} | ` +
            `${fmtNum(g.f_n, 2)} | ${fmtNum(sat, 3)} | ${fmtNum(perAct, 2)} | ${fmtNum(noiseTorque, 2)} | ${fmtNum(recScale, 4)} | ` +
            `${g.velocityLimit !== null ? `vmax ${fmtNum(g.velocityLimit, 1)} rad/s` : 'vmax 未提供'}`);
        if (g.actionScale) {
            lines.push(`#   action_scale 推导: ${g.actionScale.formula}; 1 action = ${fmtNum(g.actionScale.actionToDeg, 2)} deg`);
        }
    }
    return lines.join('\n');
}

function buildDeploySnippet({ groups, poseSection, proto }) {
    const lines = [];
    lines.push('// ===== 由 urdf_viewer 工程计算生成（部署侧参考） =====');
    lines.push(`// CANMIT 量程: kp=${proto.kp_range} (${proto.kp_bits}bit), kd=${proto.kd_range} (${proto.kd_bits}bit)`);
    if (poseSection.defaultJointAngles) {
        const legJoints = Object.entries(poseSection.defaultJointAngles);
        // Emit a generic neutral_ reminder by joint order groups of 3 when available
        lines.push('// 部署 neutral_ 必须与训练 default_joint_angles 完全一致：');
        lines.push('// default_joint_angles = {');
        for (const [name, value] of legJoints) {
            lines.push(`//   ${name}: ${fmtNum(value, 6)}`);
        }
        lines.push('// };');
    }
    for (const g of groups) {
        if (!g.deploy) continue;
        lines.push(`// ${g.name}: kp=${fmtNum(g.kp, 3)} -> quant=${g.deploy.kp_quant}` +
            `${g.deploy.kp_over ? '  [超量程]' : ''} (LSB ${fmtNum(g.deploy.kp_lsb, 4)}), ` +
            `kd=${fmtNum(g.kd, 4)} -> quant=${g.deploy.kd_quant}` +
            `${g.deploy.kd_over ? '  [超量程]' : ''} (LSB ${fmtNum(g.deploy.kd_lsb, 4)})`);
    }
    return lines.join('\n');
}

/** Human-readable group summary table rows for the UI. */
export function rlSummaryRows(cfg) {
    return cfg.groups.map(g => ({
        '关节组': g.name,
        'kp': g.kp !== null ? g.kp.toFixed(2) : '—',
        'kd': g.kd !== null ? g.kd.toFixed(3) : '—',
        'kd/kp': g.kd_over_kp !== null ? g.kd_over_kp.toFixed(4) : '—',
        'f_n (Hz)': g.f_n !== null ? g.f_n.toFixed(2) : '—',
        'J_total (kg·m²)': g.j_total !== null && g.j_total !== undefined ? g.j_total.toFixed(5) : '—',
        'action_scale': g.actionScale ? g.actionScale.value.toFixed(4) : '—',
        '饱和误差 (rad)': g.actionScale?.saturationError != null ? g.actionScale.saturationError.toFixed(3) : '—',
        '每 action 力矩': g.actionScale?.torquePerAction != null ? g.actionScale.torquePerAction.toFixed(2) : '—',
        '1σ 噪声力矩': g.actionScale?.noiseTorque != null ? g.actionScale.noiseTorque.toFixed(2) : '—',
        '建议 action_scale': g.actionScale?.recommendedValue != null ? g.actionScale.recommendedValue.toFixed(4) : '—',
        '部署 kp/kd 整型': g.deploy ? `${g.deploy.kp_quant} / ${g.deploy.kd_quant}` : '—'
    }));
}

export { labelOf, snakeName };
