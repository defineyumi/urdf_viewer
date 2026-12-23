/**
 * Motor sizing: from robot performance requirements back to required joint /
 * motor specifications (torque, speed, power, gear ratio interval, rotor
 * inertia upper bound) and the Kp/Kd that the candidate would need.
 *
 * All formulas reuse checker.js / geometry.js / tuner.js so that forward checks
 * and sizing stay consistent.
 */
import { momentArm, effectiveReach, stepStartLength } from './geometry.js';
import { armature, effectiveMaxRpm, RPM2RAD } from './checker.js';
import { computeKpKd, quantize, rangeLimitFrequencies, solveBandwidth } from './tuner.js';
import { efficiencyBand } from './motorSpec.js';

function pos(v) { return Number.isFinite(v) && v > 0 ? v : null; }

function ratioVerdict(ratio) {
    if (!Number.isFinite(ratio)) return 'info';
    if (ratio > 1.0) return 'fail';
    if (ratio > 0.8) return 'warn';
    return 'pass';
}

function totalMass(r) {
    if (r.m_body === null || r.m_body === undefined) return null;
    if (r.m_load === null || r.m_load === undefined) return null;
    return r.m_body + r.m_load;
}

function defaultEta(reducerType) {
    const [lo, hi] = efficiencyBand(reducerType);
    return (lo + hi) / 2;
}

function fmt(v, d = 3) {
    if (v === null || v === undefined || !Number.isFinite(v)) return '—';
    return Number(v.toFixed(d)).toString();
}

function candidateSpeed(mod) {
    if (!mod) return null;
    if (pos(mod.n_max) && pos(mod.v_bus) && pos(mod.ke_v_per_krpm)) {
        return effectiveMaxRpm(mod.n_max, mod.v_bus, mod.ke_v_per_krpm);
    }
    return null;
}

/**
 * @param {object} options
 *   package (ModulePackage), perGroup (J_load by group, optional),
 *   fN (target bandwidth Hz, optional), zeta, safetyFactor (default 1.2),
 *   eta (override transmission efficiency), reflectedRatio (default 0.5),
 *   jointSpeedReq (rad/s, default 12), wheelSpeedReq (rad/s, default v_max/r_wheel)
 */
export function sizeMotors(options = {}) {
    const pkg = options.package;
    if (!pkg) throw new Error('sizeMotors 需要 package');
    const r = pkg.robot;
    const jmod = pkg.joint;
    const wmod = pkg.wheel;
    const M = totalMass(r);
    const g = pos(r.g) ?? 9.81;
    const safety = pos(options.safetyFactor) ?? 1.2;
    const zeta = pos(options.zeta) ?? pkg.tuning?.zeta ?? 0.7;
    const fN = pos(options.fN);
    const perGroup = options.perGroup || {};
    const hasWheel = options.hasWheel !== false;
    const proto = pkg.protocol;
    const warnings = [];
    const rows = [];

    const pushRow = (group, item, required, unit, available, f, note = '') => {
        const availNum = Number.isFinite(available) ? available : null;
        const ratio = availNum !== null && required > 0 ? required / availNum : null;
        const verdict = ratio === null ? 'info' : ratioVerdict(ratio);
        rows.push({
            '关节组': group, '项目': item,
            '需求': fmt(required, 3), '单位': unit,
            '候选可提供': availNum !== null ? fmt(availNum, 3) : '—',
            '占比': ratio !== null ? `${(ratio * 100).toFixed(0)}%` : '—',
            '余量': ratio !== null && ratio > 0 ? `${(1 / ratio).toFixed(2)}x` : '—',
            '结论': verdict === 'pass' ? '通过' : verdict === 'warn' ? '警告' : verdict === 'fail' ? '不通过' : '信息',
            '说明': f
        });
    };

    const results = { joint: null, wheel: null, pdRows: [], warnings };

    // ------------------------------------------------------------------ joint
    const jointRes = {
        requirements: {}, candidate: {}, gear: {}, rotorInertia: {}, pd: null
    };
    if (M === null) {
        warnings.push('缺整机质量/负载，无法推算关节力矩需求');
    } else if (!pos(r.l2) || !pos(r.l3) || !pos(r.cruise_h)) {
        warnings.push('缺 L2/L3/巡航站高，无法推算关节力矩需求');
    } else {
        const armCruise = momentArm(r.cruise_h, r.l2, r.l3);
        const tauCruise = M * g / 4.0 * armCruise;
        const lStart = stepStartLength(r);
        const armStep = momentArm(lStart, r.l2, r.l3);
        const nContact = Math.max(1, r.n_contact || 1);
        const dyn = pos(r.dyn_factor) ?? 1.0;
        const tauStep = M * g / 3.0 * armStep * dyn;
        const tauHipRoll = pos(r.l1) ? M * g / 4.0 * r.l1 : 0;
        const tauContReq = Math.max(tauCruise, tauHipRoll) * safety;
        const tauPeakReq = Math.max(tauStep, tauHipRoll * dyn) * safety;
        const speedReq = pos(options.jointSpeedReq) ?? 12.0; // rad/s at joint side
        const powerReq = tauPeakReq * speedReq;
        jointRes.requirements = {
            mass: M, armCruise, tauCruise, lStart, armStep, nContact, dyn, tauStep,
            tauHipRoll, tauContReq, tauPeakReq, speedReq, powerReq,
            safetyFactor: safety,
            motorSpeedRpm: speedReq * (pos(jmod.N) ? jmod.N : 1) / RPM2RAD
        };
        pushRow('关节', '巡航保持扭矩 Mg/4·arm(H)', tauCruise * safety, 'N·m',
            jmod.t_ct_long_j, `((Mg/4)·arm)×安全系数${safety}；arm=${fmt(armCruise, 4)}m`);
        pushRow('关节', '髋滚转保持扭矩 Mg/4·L1', tauHipRoll * safety, 'N·m',
            jmod.t_ct_long_j, `((Mg/4)·L1)×安全系数${safety}`);
        pushRow('关节', '台阶包络 3点×动态系数', tauStep, 'N·m',
            jmod.t_pk_j, `(Mg/3)·arm(L_start=${fmt(lStart, 3)})×dyn${dyn}，已含安全系数${safety}`);
        pushRow('关节', '连续扭矩需求', tauContReq, 'N·m', jmod.t_ct_long_j,
            `max(巡航保持, 髋滚转)×安全系数${safety}`);
        pushRow('关节', '峰值扭矩需求', tauPeakReq, 'N·m', jmod.t_pk_j,
            `max(台阶包络, 髋滚转×dyn)×安全系数${safety}`);
        pushRow('关节', '峰值功率需求 τ·ω', powerReq, 'W', jmod.p_pk,
            `τ_peak_req × ω_req(${fmt(speedReq, 1)} rad/s)`);

        // speed comparison (motor side rpm)
        const speedRpmReq = jointRes.requirements.motorSpeedRpm;
        const nMaxEff = candidateSpeed(jmod);
        if (nMaxEff !== null) {
            pushRow('关节', '电机侧转速需求', speedRpmReq, 'rpm', nMaxEff,
                `ω_joint×N，N=${fmt(jmod.N, 2)}，含母线电压限速`);
        }

        // gear ratio interval given candidate motor peak torque (motor side)
        if (pos(jmod.t_pk_m) && pos(jmod.N)) {
            const etaType = options.eta ?? defaultEta(jmod.reducer_type);
            const eta = pos(etaType) ?? defaultEta('未指定');
            const nMin = tauPeakReq / (jmod.t_pk_m * eta);
            const nReqMotor = speedReq / RPM2RAD; // rad/s -> rpm
            const nMax = nMaxEff !== null && nReqMotor > 0 ? nMaxEff / nReqMotor : null;
            jointRes.gear = { eta, nMin, nMax, candidateN: jmod.N, feasible: nMax === null ? null : (nMin <= jmod.N && jmod.N <= nMax) };
            rows.push({
                '关节组': '关节', '项目': '减速比可行区间',
                '需求': `${fmt(nMin, 2)} ≤ N ≤ ${nMax !== null ? fmt(nMax, 2) : '—'}`,
                '单位': '-', '候选可提供': fmt(jmod.N, 2),
                '占比': '—', '余量': '—',
                '结论': jointRes.gear.feasible === null ? '信息' : (jointRes.gear.feasible ? '通过' : '警告'),
                '说明': `N_min = τ_pk_req/(τ_pk_m·η)，η=${fmt(eta * 100, 1)}%（${jmod.reducer_type || '未指定'}中值）；` +
                    `N_max = n_m_max_eff / n_req`
            });
        } else {
            warnings.push('关节模组缺电机侧峰值扭矩或减速比，无法给出减速比区间');
        }

        // rotor inertia bounds
        const candidateJRotor = pos(jmod.j_rotor);
        const candidateN = pos(jmod.N);
        const alpha = pos(options.reflectedRatio) ?? 0.5;
        let jLoadJoint = perGroup['髋俯仰'] ?? perGroup['膝'] ?? null;
        const bounds = {};
        if (candidateN && jLoadJoint !== null && jLoadJoint !== undefined) {
            bounds.reflectedLimit = alpha * jLoadJoint / (candidateN ** 2);
            bounds.reflectedActual = candidateJRotor;
            bounds.reflectedRatio = candidateJRotor !== null ? candidateJRotor * candidateN ** 2 / jLoadJoint : null;
        }
        if (fN !== null && candidateN && jLoadJoint !== null && jLoadJoint !== undefined) {
            const { fKp, fKd } = (() => {
                const [a, b] = rangeLimitFrequencies(1, zeta, proto.kp_range, proto.kd_range);
                return { fKp: a, fKd: b };
            })();
            const omega = 2 * Math.PI * fN;
            const jTotalMaxKp = proto.kp_range / omega ** 2;
            const jTotalMaxKd = proto.kd_range / (2 * zeta * omega);
            const jTotalMax = Math.min(jTotalMaxKp, jTotalMaxKd);
            bounds.jTotalMax = jTotalMax;
            bounds.protocolRotorLimit = Math.max(0, (jTotalMax - jLoadJoint) / candidateN ** 2);
            bounds.jLoad = jLoadJoint;
            void fKp; void fKd;
        }
        jointRes.rotorInertia = bounds;
        if (bounds.reflectedLimit !== undefined) {
            rows.push({
                '关节组': '关节', '项目': `转子惯量上限（反射比≤${fmt(alpha, 2)}×J_load）`,
                '需求': `J_rotor ≤ ${fmt(bounds.reflectedLimit, 6)}`, '单位': 'kg·m²',
                '候选可提供': candidateJRotor !== null ? fmt(candidateJRotor, 6) : '—',
                '占比': bounds.reflectedRatio !== null ? `${(bounds.reflectedRatio * 100).toFixed(0)}%` : '—',
                '余量': '—',
                '结论': bounds.reflectedActual !== null && bounds.reflectedActual > bounds.reflectedLimit ? '警告' : '信息',
                '说明': `反射惯量比 J_rotor·N²/J_load = ${fmt(bounds.reflectedRatio, 3)}（J_load=${fmt(jLoadJoint, 5)}）`
            });
        }
        if (bounds.protocolRotorLimit !== undefined) {
            rows.push({
                '关节组': '关节', '项目': `协议/带宽约束转子惯量上限（f_n=${fmt(fN, 2)}Hz）`,
                '需求': `J_rotor ≤ ${fmt(bounds.protocolRotorLimit, 6)}`, '单位': 'kg·m²',
                '候选可提供': candidateJRotor !== null ? fmt(candidateJRotor, 6) : '—',
                '占比': '—', '余量': '—',
                '结论': candidateJRotor !== null && candidateJRotor > bounds.protocolRotorLimit ? '警告' : '信息',
                '说明': `J_total_max = min(Kp_range/ω², Kd_range/(2ζω)) = ${fmt(bounds.jTotalMax, 5)}；J_load=${fmt(jLoadJoint, 5)}`
            });
        }
        jointRes.candidate = {
            peakTorque: jmod.t_pk_j ?? null,
            contTorque: jmod.t_ct_long_j ?? null,
            nMaxEff,
            power: jmod.p_pk ?? null
        };
    }
    results.joint = jointRes;

    // ------------------------------------------------------------------ wheel
    const wheelRes = { requirements: {}, candidate: {}, gear: {}, rotorInertia: {}, pd: null };
    if (hasWheel && M !== null) {
        const angDeg = r.slope_deg ?? 0;
        const slopeRad = angDeg * Math.PI / 180;
        const fSlope = M * g * Math.sin(slopeRad);
        const rWheel = pos(r.r_wheel);
        const vMax = pos(r.v_max);
        const tauSlope = rWheel ? fSlope / 4.0 * rWheel : null;
        const tauWheelContReq = tauSlope !== null ? tauSlope * safety : null;
        const speedReqWheel = (rWheel && vMax) ? vMax / rWheel : pos(options.wheelSpeedReq);
        const tauWheelPeakReq = tauSlope !== null
            ? Math.max(tauSlope * (r.dyn_factor ?? 1.0), tauSlope * 2.0) * safety
            : null;
        wheelRes.requirements = {
            slopeDeg: angDeg, fSlope, tauSlope, tauWheelContReq, tauWheelPeakReq,
            speedReqWheel, powerReq: (tauWheelPeakReq !== null && speedReqWheel) ? tauWheelPeakReq * speedReqWheel : null,
            safetyFactor: safety
        };
        if (tauSlope !== null) {
            pushRow('轮', '斜坡牵引 4WD 每轮扭矩', tauWheelContReq, 'N·m', wmod.t_ct_j,
                `(Mg·sinθ)/4·r×安全系数${safety}`);
            pushRow('轮', '轮峰值扭矩需求', tauWheelPeakReq, 'N·m', wmod.t_pk_j,
                `max(斜坡×dyn, 斜坡×2)×安全系数${safety}`);
        } else {
            warnings.push('缺轮半径，无法计算轮扭矩需求');
        }
        if (speedReqWheel) {
            pushRow('轮', '轮角速度需求 v/r', speedReqWheel, 'rad/s', null, '来自最高车速/轮半径');
        }
        if (pos(wmod.t_pk_m) && pos(wmod.N) && tauWheelPeakReq !== null) {
            const etaType = options.eta ?? defaultEta(wmod.reducer_type);
            const eta = pos(etaType) ?? defaultEta('未指定');
            const nMin = tauWheelPeakReq / (wmod.t_pk_m * eta);
            const nMaxEff = candidateSpeed(wmod);
            const nReqMotor = speedReqWheel ? speedReqWheel / RPM2RAD : null;
            const nMax = (nMaxEff !== null && nReqMotor && nReqMotor > 0) ? nMaxEff / nReqMotor : null;
            wheelRes.gear = { eta, nMin, nMax, candidateN: wmod.N, feasible: nMax === null ? null : (nMin <= wmod.N && wmod.N <= nMax) };
            rows.push({
                '关节组': '轮', '项目': '减速比可行区间',
                '需求': `${fmt(nMin, 2)} ≤ N ≤ ${nMax !== null ? fmt(nMax, 2) : '—'}`,
                '单位': '-', '候选可提供': fmt(wmod.N, 2),
                '占比': '—', '余量': '—',
                '结论': wheelRes.gear.feasible === null ? '信息' : (wheelRes.gear.feasible ? '通过' : '警告'),
                '说明': `η=${fmt(eta * 100, 1)}%（${wmod.reducer_type || '未指定'}中值）`
            });
        }
        const jLoadWheel = perGroup['轮'];
        const candidateN = pos(wmod.N);
        const candidateJRotor = pos(wmod.j_rotor);
        const alpha = pos(options.reflectedRatio) ?? 0.5;
        if (candidateN && jLoadWheel !== undefined && jLoadWheel !== null) {
            const limit = alpha * jLoadWheel / candidateN ** 2;
            const actualRatio = candidateJRotor !== null ? candidateJRotor * candidateN ** 2 / jLoadWheel : null;
            wheelRes.rotorInertia = { reflectedLimit: limit, reflectedRatio: actualRatio, jLoad: jLoadWheel };
            rows.push({
                '关节组': '轮', '项目': `转子惯量上限（反射比≤${fmt(alpha, 2)}×J_load）`,
                '需求': `J_rotor ≤ ${fmt(limit, 6)}`, '单位': 'kg·m²',
                '候选可提供': candidateJRotor !== null ? fmt(candidateJRotor, 6) : '—',
                '占比': actualRatio !== null ? `${(actualRatio * 100).toFixed(0)}%` : '—',
                '余量': '—',
                '结论': candidateJRotor !== null && candidateJRotor > limit ? '警告' : '信息',
                '说明': `反射惯量比 ${fmt(actualRatio, 3)}（J_load=${fmt(jLoadWheel, 5)}）`
            });
        }
        if (speedReqWheel) {
            const nMaxEff = candidateSpeed(wmod);
            if (nMaxEff !== null && pos(wmod.N)) {
                const availW = nMaxEff / wmod.N * RPM2RAD;
                pushRow('轮', '轮角速度可提供', speedReqWheel, 'rad/s', availW, '电压/控制器限速 / 减速比');
            }
        }
    }
    results.wheel = wheelRes;

    // --------------------------------------------------------- recommended PD
    if (fN !== null) {
        const specs = [['髋滚转', pkg.joint], ['髋俯仰', pkg.joint], ['膝', pkg.joint]];
        if (hasWheel) specs.push(['轮', pkg.wheel]);
        for (const [name, mod] of specs) {
            const jLoad = perGroup[name];
            if (jLoad === undefined || jLoad === null) continue;
            if (!pos(mod.j_rotor) || !pos(mod.N)) continue;
            const arm = armature(mod.j_rotor, mod.N);
            const jTotal = arm + jLoad;
            const { kp, kd } = computeKpKd(jTotal, fN, zeta);
            const kpQ = quantize(kp, proto.kp_bits, proto.kp_range);
            const kdQ = quantize(kd, proto.kd_bits, proto.kd_range);
            const back = solveBandwidth(jTotal, kp);
            results.pdRows.push({
                '关节组': name,
                'J_load': fmt(jLoad, 5),
                'J_arm': fmt(arm, 5),
                'J_total': fmt(jTotal, 5),
                'f_n (Hz)': fmt(fN, 2),
                'kp': fmt(kp, 2),
                'kd': fmt(kd, 4),
                'kd/kp': fmt(kd / kp, 4),
                'kp 整型': kpQ.code,
                'kd 整型': kdQ.code,
                '超量程': (kpQ.over || kdQ.over) ? '是' : '否',
                '实际 f_n': fmt(back.fN, 2)
            });
            if (kpQ.over || kdQ.over) warnings.push(`${name}：推荐 Kp/Kd 超出协议量程`);
        }
    }

    // ---------------------------------------------------------- overall verdict
    const verdicts = rows.map(row => row['结论']);
    results.overall = verdicts.includes('不通过') ? 'fail' : verdicts.includes('警告') ? 'warn' : 'pass';
    results.rows = rows;
    return results;
}

export function formatSizingMarkdown(sizingResult) {
    const lines = ['## 电机反推结果\n'];
    const mark = { '通过': '通过', '警告': '警告', '不通过': '不通过', '信息': '信息' };
    lines.push('| 关节组 | 项目 | 需求 | 单位 | 候选可提供 | 占比 | 余量 | 结论 | 说明 |');
    lines.push('| --- | --- | ---: | --- | ---: | ---: | ---: | --- | --- |');
    for (const row of sizingResult.rows) {
        lines.push(`| ${row['关节组']} | ${row['项目']} | ${row['需求']} | ${row['单位']} | ` +
            `${row['候选可提供']} | ${row['占比']} | ${row['余量']} | ${mark[row['结论']] || row['结论']} | ${row['说明']} |`);
    }
    if (sizingResult.pdRows.length) {
        lines.push('\n### 候选电机推荐 PD\n');
        lines.push('| 关节组 | J_load | J_arm | J_total | f_n (Hz) | kp | kd | kd/kp | kp 整型 | kd 整型 | 超量程 | 实际 f_n |');
        lines.push('| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |');
        for (const pd of sizingResult.pdRows) {
            lines.push(`| ${pd['关节组']} | ${pd['J_load']} | ${pd['J_arm']} | ${pd['J_total']} | ${pd['f_n (Hz)']} | ` +
                `${pd['kp']} | ${pd['kd']} | ${pd['kd/kp']} | ${pd['kp 整型']} | ${pd['kd 整型']} | ${pd['超量程']} | ${pd['实际 f_n']} |`);
        }
    }
    if (sizingResult.warnings.length) {
        lines.push('\n### 提示\n');
        for (const w of sizingResult.warnings) lines.push(`- ${w}`);
    }
    return lines.join('\n');
}
