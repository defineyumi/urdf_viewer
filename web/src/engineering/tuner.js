/**
 * PD gain tuning, ported from src/module_tuner.py.
 *
 *   J_total = J_arm + J_load = J_rotor·N² + URDF load inertia
 *   Kp = J_total · ω_n²
 *   Kd = 2·ζ · J_total · ω_n
 *
 * J_load is supplied by inertia.js (depends on the robot pose). Missing J_load
 * causes the group to be skipped rather than falling back to J_arm only.
 */
import {
    labelOf, measuredFn, bandwidthSweep, sweepTruncated, MAX_SWEEP_POINTS
} from './motorSpec.js';
import { RPM2RAD, armature, effectiveMaxRpm } from './checker.js';

export const PASS = 'pass';
export const WARN = 'warn';
export const FAIL = 'fail';

function positive(v) {
    return Number.isFinite(v) && v > 0 ? v : null;
}

const SNAKE = {
    '髋滚转': 'hip_roll',
    '髋俯仰': 'hip_pitch',
    '膝': 'knee',
    '轮': 'wheel'
};

export function snakeName(name) {
    return SNAKE[name] || 'joint';
}

export function computeKpKd(J, fN, zeta) {
    const omegaN = 2 * Math.PI * fN;
    const kp = J * omegaN ** 2;
    const kd = 2 * zeta * J * omegaN;
    return { kp, kd, omegaN };
}

export function solveBandwidth(J, kp) {
    if (!(J > 0)) return { omegaN: 0, fN: 0, kdCrit: 0 };
    const omegaN = Math.sqrt(Math.max(0, kp) / J);
    return { omegaN, fN: omegaN / (2 * Math.PI), kdCrit: 2 * J * omegaN };
}

export function quantize(value, bits, rng) {
    const full = (1 << bits) - 1;
    const lsb = full ? rng / full : 0;
    const over = value > rng;
    let code = lsb ? Math.round(value / lsb) : 0;
    code = Math.max(0, Math.min(full, code));
    const recon = code * lsb;
    return { lsb, code, over, err: recon - value, recon };
}

export function rangeLimitFrequencies(arm, zeta, kpRange, kdRange) {
    if (positive(arm) === null) return [null, null];
    const fKp = positive(kpRange) !== null
        ? Math.sqrt(kpRange / arm) / (2 * Math.PI) : null;
    const fKd = (positive(kdRange) !== null && positive(zeta) !== null)
        ? kdRange / (2 * Math.PI * 2 * zeta * arm) : null;
    return [fKp, fKd];
}

function limitsFor(labels, j, w) {
    let mod, torqueCont, torquePeak;
    if (labels === 'wheel') {
        mod = w; torqueCont = w.t_ct_j; torquePeak = w.t_pk_j;
    } else {
        mod = j; torqueCont = j.t_ct_long_j; torquePeak = j.t_pk_j;
    }
    let velocity = null;
    if (positive(mod.n_max) !== null && positive(mod.v_bus) !== null &&
        positive(mod.ke_v_per_krpm) !== null && positive(mod.N) !== null) {
        velocity = effectiveMaxRpm(mod.n_max, mod.v_bus, mod.ke_v_per_krpm) / mod.N * RPM2RAD;
    }
    return { torqueCont: torqueCont ?? null, torquePeak: torquePeak ?? null, velocityLimit: velocity };
}

function limText(value, unit) {
    return value !== null && value !== undefined ? `${value.toFixed(1)} ${unit}` : '未提供';
}

function criticalFrequencies(jTotal, t, proto, zeta = t.zeta) {
    const lo = t.f_n_min, hi = t.f_n_max;
    if (lo === null || hi === null || hi < lo) return [];
    const out = [];
    for (const fLim of rangeLimitFrequencies(jTotal, zeta, proto.kp_range, proto.kd_range)) {
        if (fLim !== null && lo - 1e-9 <= fLim && fLim <= hi + 1e-9) out.push(fLim);
    }
    return out;
}

function insertPoint(points, value) {
    if (!points.some(p => Math.abs(p - value) < 1e-6)) points.push(value);
    return points.slice().sort((a, b) => a - b);
}

function sweepRow(name, jTotal, jLoad, fN, zeta, proto, measured, critical = false) {
    const { kp, kd, omegaN } = computeKpKd(jTotal, fN, zeta);
    const { kdCrit } = solveBandwidth(jTotal, kp);
    const kpQ = quantize(kp, proto.kp_bits, proto.kp_range);
    const kdQ = quantize(kd, proto.kd_bits, proto.kd_range);
    const row = {
        group: name, j_total: jTotal, j_load: jLoad, f_n: fN, omega_n: omegaN,
        kp, kd, kd_crit: kdCrit,
        kp_lsb: kpQ.lsb, kd_lsb: kdQ.lsb, kp_quant: kpQ.code, kd_quant: kdQ.code,
        kp_recon: kpQ.recon, kd_recon: kdQ.recon, kp_over: kpQ.over, kd_over: kdQ.over,
        measured, critical
    };
    row.status = (() => {
        if (row.measured) return (row.kp_over || row.kd_over) && !row.critical ? '超量程' : '实测';
        if (row.critical) return '量程临界';
        if (row.kp_over || row.kd_over) return '超量程';
        return '';
    })();
    return row;
}

function trainingSnippet(tuned) {
    if (!tuned.sweeps.length) {
        const note = tuned.skipped.map(s => `${s.name}缺 ${s.missing.join('、')}`).join('，');
        return '# 无法生成训练配置片段：缺少折算惯量所需参数\n' +
            `# ${note}\n` +
            '# 折算惯量 armature = J_rotor·N²，缺一不可，不能用默认值代替';
    }
    const lines = ['# 训练配置片段（由关节模组校核工具生成）', ''];
    lines.push('# 三个惯量要分清，别混用：');
    lines.push('#   cfg_armature = J_rotor·N²  —— 电机侧折算，仿真里 IsaacGym 的 armature 填这个');
    lines.push('#   cfg_J_load   = 连杆惯量     —— 由 URDF 算出');
    lines.push('#   cfg_J_total  = 上述两者之和 —— **PD 整定（Kp/Kd）用的是这个**');
    const loads = {}, totals = {}, arms = {};
    for (const g of tuned.groups) arms[g.name] = g.arm;
    for (const r of tuned.sweeps) {
        if (!(r.group in loads)) loads[r.group] = r.j_load;
        if (!(r.group in totals)) totals[r.group] = r.j_total;
        if (!(r.group in arms)) arms[r.group] = null;
    }
    const pairs = Object.entries(arms).filter(([, v]) => v !== null)
        .map(([k, v]) => `'${snakeName(k)}': ${v.toFixed(6)}`).join(', ');
    if (pairs) lines.push(`cfg_armature = {${pairs}}  # kg·m^2  (J_rotor·N^2)`);
    const jl = Object.entries(loads).map(([k, v]) => `'${snakeName(k)}': ${v.toFixed(6)}`).join(', ');
    lines.push(`cfg_J_load   = {${jl}}  # kg·m^2  (来自 URDF)`);
    const jt = Object.entries(totals).map(([k, v]) => `'${snakeName(k)}': ${v.toFixed(6)}`).join(', ');
    lines.push(`cfg_J_total  = {${jt}}  # kg·m^2  (PD 整定用这个)`);
    lines.push('');
    if (tuned.groups.length) {
        lines.push('# PD 增益：由装机实测带宽回填，Kd_crit 为临界阻尼参考');
        lines.push('cfg_pd = {');
        for (const g of tuned.groups) {
            lines.push(`    # ${g.name}: 实测 f_n=${g.f_n_target.toFixed(1)} Hz, ` +
                `zeta=${g.zeta.toFixed(2)}, Kd_crit=${g.kd_crit.toFixed(4)}`);
            lines.push(`    '${snakeName(g.name)}': (${g.kp.toFixed(3)}, ${g.kd.toFixed(4)}),`);
        }
        lines.push('}');
    } else {
        lines.push('# PD 增益：尚无实测带宽，未给出推荐值。');
        lines.push('# 装机后测出闭环带宽回填「整定目标」的实测字段，此段会自动生成；');
        lines.push('# 设计阶段请参考上方扫参表，不要照抄任何一个带宽对应的 Kp/Kd。');
    }
    for (const s of tuned.skipped) {
        lines.push(`# 未整定：${s.name}（缺 ${s.missing.join('、')}）`);
    }
    return lines.join('\n');
}

function deployRows(tuned) {
    return tuned.groups.map(g => ({
        '关节组': g.name,
        'Kp 整型': g.kp_quant,
        'Kp 量程': g.kp_over ? '超量程' : 'OK',
        'Kd 整型': g.kd_quant,
        'Kd 量程': g.kd_over ? '超量程' : 'OK',
        'Kp LSB': g.kp_lsb.toFixed(4),
        'Kd LSB': g.kd_lsb.toFixed(4),
        '连续扭矩上限': limText(g.torque_cont, 'N·m'),
        '峰值扭矩上限': limText(g.torque_peak, 'N·m'),
        '速度上限': limText(g.velocity_limit, 'rad/s')
    }));
}

/**
 * Tune all groups.
 * @param {object} pkg ModulePackage
 * @param {object} options { perGroup: {group: J_load}, urdfPath, standAngles, message, inertiaOk }
 */
export function tune(pkg, options = {}) {
    const j = pkg.joint, w = pkg.wheel, t = pkg.tuning, proto = pkg.protocol;
    const hasWheel = options.hasWheel !== false;
    const specs = [['髋滚转', j, 'joint'], ['髋俯仰', j, 'joint'], ['膝', j, 'joint']];
    if (hasWheel) specs.push(['轮', w, 'wheel']);
    const perGroup = options.perGroup || null;
    const inertia = {
        urdf_path: options.urdfPath || null,
        ok: Boolean(options.inertiaOk ?? (perGroup !== null)),
        message: options.message || (perGroup ? 'J_load 来自 URDF' : '未找到 URDF，无法算负载惯量 J_load'),
        per_group: perGroup || {}
    };
    const sweepPoints = bandwidthSweep(t);
    const tunable = specs.some(([, m]) => positive(m.j_rotor) && positive(m.N));
    const notes = [];
    if (!sweepPoints.length && tunable) {
        notes.push('扫参范围无效（需 下限 > 0、步长 > 0、上限 ≥ 下限），未生成带宽对照表。');
    }
    if (sweepPoints.length && sweepTruncated(t)) {
        notes.push(`扫参点过多已截断到 ${MAX_SWEEP_POINTS} 个（步长过小），表格只显示前 ${MAX_SWEEP_POINTS} 个点；临界行仍然精确。`);
    }
    const out = {
        groups: [], sweeps: [], skipped: [],
        sweep_note: '', inertia
    };

    if (!inertia.ok) {
        notes.push(inertia.message);
        out.sweep_note = notes.join('\n');
        return out;
    }

    for (const [name, mod, tag] of specs) {
        const missing = [];
        if (positive(mod.j_rotor) === null) missing.push(labelOf('j_rotor'));
        if (positive(mod.N) === null) missing.push(labelOf('N'));
        if (!(name in perGroup)) missing.push(`URDF 里名为 ${name} 的关节组`);
        if (missing.length) {
            out.skipped.push({ name, missing });
            continue;
        }
        const arm = armature(mod.j_rotor, mod.N);
        const jLoad = perGroup[name];
        const jTotal = arm + jLoad;
        const lim = limitsFor(tag, j, w);
        const measured = measuredFn(t, name);
        const zeta = positive(options.zetaByGroup?.[name]) ?? t.zeta;
        const critical = criticalFrequencies(jTotal, t, proto, zeta);
        let points = sweepPoints.slice();
        if (measured !== null) points = insertPoint(points, measured);
        for (const fLim of critical) points = insertPoint(points, fLim);
        for (const fN of points) {
            const isMeasured = measured !== null && Math.abs(fN - measured) < 1e-6;
            const isCritical = !isMeasured && critical.some(fLim => Math.abs(fN - fLim) < 1e-6);
            out.sweeps.push(sweepRow(name, jTotal, jLoad, fN, zeta, proto, isMeasured, isCritical));
        }
        if (measured === null) continue;
        const { kp, kd, omegaN } = computeKpKd(jTotal, measured, zeta);
        const { fN: fActual, kdCrit } = solveBandwidth(jTotal, kp);
        const kpQ = quantize(kp, proto.kp_bits, proto.kp_range);
        const kdQ = quantize(kd, proto.kd_bits, proto.kd_range);
        const armOnly = computeKpKd(arm, measured, t.zeta);
        const { fN: fApparent } = solveBandwidth(arm, armOnly.kp);
        out.groups.push({
            name, N: mod.N, j_rotor: mod.j_rotor, arm, j_load: jLoad, j_total: jTotal,
            f_n_target: measured, zeta, kp, kd, omega_n: omegaN,
            f_n_actual: fActual, kd_crit: kdCrit,
            kp_lsb: kpQ.lsb, kd_lsb: kdQ.lsb, kp_quant: kpQ.code, kd_quant: kdQ.code,
            kp_over: kpQ.over, kd_over: kdQ.over, kp_err: kpQ.err, kd_err: kdQ.err,
            kp_if_arm_only: armOnly.kp, kd_if_arm_only: armOnly.kd,
            f_n_apparent_if_arm_only: fApparent,
            torque_cont: lim.torqueCont, torque_peak: lim.torquePeak, velocity_limit: lim.velocityLimit
        });
    }
    out.sweep_note = notes.join('\n');
    return out;
}

function tightestLimit(arm, zeta, proto) {
    const [fKp, fKd] = rangeLimitFrequencies(arm, zeta, proto.kp_range, proto.kd_range);
    const candidates = [];
    if (fKp !== null) candidates.push([fKp, `Kp 量程 ${proto.kp_range.toFixed(0)}`]);
    if (fKd !== null) candidates.push([fKd, `Kd 量程 ${proto.kd_range.toFixed(0)}`]);
    if (!candidates.length) return [null, ''];
    candidates.sort((a, b) => a[0] - b[0]);
    return candidates[0];
}

export function tuningChecks(pkg, tuned) {
    const rows = [];
    const proto = pkg.protocol;
    for (const s of tuned.skipped) {
        rows.push({
            '关节组': s.name, '检查': '无法整定', '结果': '跳过',
            '说明': `缺少 ${s.missing.join('、')}，无法算出折算惯量，此项未给出 Kp/Kd`
        });
    }
    if (tuned.sweep_note) {
        rows.push({ '关节组': '—', '检查': '带宽扫参', '结果': '跳过', '说明': tuned.sweep_note });
    }
    const tuning = pkg.tuning;
    const groupNames = [];
    for (const r of tuned.sweeps) if (!groupNames.includes(r.group)) groupNames.push(r.group);
    for (const name of groupNames) {
        const rowsFor = tuned.sweeps.filter(r => r.group === name);
        if (!rowsFor.length) continue;
        const grid = rowsFor.filter(r => !r.critical);
        const use = grid.length ? grid : rowsFor;
        const ok = use.filter(r => !(r.kp_over || r.kd_over));
        const over = use.filter(r => r.kp_over || r.kd_over);
        const span = `${Math.min(...rowsFor.map(r => r.f_n)).toFixed(1)}–${Math.max(...rowsFor.map(r => r.f_n)).toFixed(1)} Hz`;
        const row0 = rowsFor[0];
        const rowZeta = row0.kp > 0 && row0.j_total > 0
            ? row0.kd / (2 * Math.sqrt(row0.kp * row0.j_total))
            : tuning.zeta;
        const [fLim, limLabel] = tightestLimit(row0.j_total, rowZeta, proto);
        const limitTxt = fLim !== null ? `（解析上限 ${fLim.toFixed(2)} Hz，受 ${limLabel} 限制）` : '';
        if (!ok.length) {
            rows.push({
                '关节组': name, '检查': '带宽可用区间', '结果': '不通过',
                '说明': `扫参范围内（${span}）Kp/Kd 全部超协议量程${limitTxt}，需改协议参数 0x02/0x03 或降低带宽需求`
            });
        } else if (over.length) {
            const detail = fLim !== null
                ? `协议量程内最高可用带宽 ≈ ${fLim.toFixed(2)} Hz（解析值，受 ${limLabel} 限制）；`
                : `协议量程内最高可用带宽 ≈ ${Math.max(...ok.map(r => r.f_n)).toFixed(1)} Hz；`;
            rows.push({
                '关节组': name, '检查': '带宽可用区间', '结果': '警告',
                '说明': `${detail}扫参表中 ${Math.min(...over.map(r => r.f_n)).toFixed(1)} Hz 起溢出`
            });
        } else {
            const tail = fLim !== null ? `（解析上限 ${fLim.toFixed(1)} Hz）` : '';
            rows.push({
                '关节组': name, '检查': '带宽可用区间', '结果': '通过',
                '说明': `扫参范围内（${span}）Kp、Kd 均未超协议量程${tail}`
            });
        }
    }
    for (const g of tuned.groups) {
        const { fN: fBack } = solveBandwidth(g.j_total, g.kp);
        const okRt = Math.abs(fBack - g.f_n_target) < 1e-6;
        rows.push({
            '关节组': g.name, '检查': '带宽反解回代', '结果': okRt ? '通过' : '异常',
            '说明': `实测 ${g.f_n_target.toFixed(2)} Hz → 反解 ${fBack.toFixed(2)} Hz`
        });
        const fs = tuned.sweeps.filter(r => r.group === g.name).map(r => r.f_n);
        if (fs.length && !(Math.min(...fs) - 1e-6 <= g.f_n_target && g.f_n_target <= Math.max(...fs) + 1e-6)) {
            rows.push({
                '关节组': g.name, '检查': '实测带宽超出扫参范围', '结果': '警告',
                '说明': `实测 ${g.f_n_target.toFixed(1)} Hz 不在扫参 ${Math.min(...fs).toFixed(1)}–${Math.max(...fs).toFixed(1)} Hz 内，建议扩大扫参范围以便对照`
            });
        }
        if (g.kp_over) {
            rows.push({
                '关节组': g.name, '检查': 'Kp 超协议量程', '结果': '不通过',
                '说明': `需 ${g.kp.toFixed(1)} > 协议量程 ${proto.kp_range.toFixed(0)}，需改参数 0x02 或降带宽`
            });
        }
        if (g.kd_over) {
            rows.push({
                '关节组': g.name, '检查': 'Kd 超协议量程', '结果': '不通过',
                '说明': `需 ${g.kd.toFixed(2)} > 协议量程 ${proto.kd_range.toFixed(0)}`
            });
        }
        if (g.kp > 0 && g.kp_lsb / g.kp > 0.02) {
            rows.push({
                '关节组': g.name, '检查': 'Kp 分辨率偏粗', '结果': '警告',
                '说明': `LSB/Kp = ${(g.kp_lsb / g.kp * 100).toFixed(1)}%，可缩小量程提高分辨率`
            });
        }
        if (g.velocity_limit !== null && g.velocity_limit > proto.vel_range / 2.0) {
            rows.push({
                '关节组': g.name, '检查': '速度超出 MIT 字段量程', '结果': '警告',
                '说明': `关节侧 ${g.velocity_limit.toFixed(1)} rad/s > 协议 ±${(proto.vel_range / 2).toFixed(0)}，` +
                    `${g.name === '轮' ? '轮必须走速度/力矩模式' : '需注意限幅'}`
            });
        }
    }
    return rows;
}

export { trainingSnippet, deployRows };
