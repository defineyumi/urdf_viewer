/**
 * Module consistency & performance checks, ported from src/module_checker.py.
 *
 * Verdict rule: ratio = required / available
 *   ratio <= 0.80 -> pass ; <= 1.00 -> warn ; > 1.00 -> fail
 * Missing parameters (null) -> skip, never defaulted.
 */
import {
    labelOf, unknownFields, efficiencyBand
} from './motorSpec.js';
import { momentArm, effectiveReach, stepStartLength } from './geometry.js';

export const RPM2RAD = 2 * Math.PI / 60;
export const PASS = 'pass';
export const WARN = 'warn';
export const FAIL = 'fail';
export const INFO = 'info';
export const SKIP = 'skip';

export class CheckReport {
    constructor() {
        this.results = [];
    }
    add(r) { this.results.push(r); }
    addValue(section, name, value, unit = '', verdict = INFO, note = '', margin = null) {
        this.add({ section, name, value, unit, verdict, note, margin });
    }
    addSkip(section, name, missing) {
        const rep = Array.from(new Set(missing)).join('、');
        this.add({ section, name, value: 0, unit: '', verdict: SKIP, note: `缺少参数：${rep}`, margin: null });
    }
    get counts() {
        const c = { pass: 0, warn: 0, fail: 0, info: 0, skip: 0 };
        for (const r of this.results) c[r.verdict] = (c[r.verdict] || 0) + 1;
        return c;
    }
    get worst() {
        if (this.results.some(r => r.verdict === FAIL)) return FAIL;
        if (this.results.some(r => r.verdict === WARN)) return WARN;
        return PASS;
    }
    get skipped() { return this.results.filter(r => r.verdict === SKIP); }
    get conclusive() { return this.results.filter(r => [PASS, WARN, FAIL].includes(r.verdict)); }
    get coverage() {
        const done = this.conclusive.length, skipped = this.skipped.length;
        const total = done + skipped;
        return total ? done / total : 1.0;
    }
    get allSkipped() { return this.results.length > 0 && this.conclusive.length === 0; }
    get headline() {
        if (this.allSkipped) return '参数不足，无法得出结论';
        const head = { [FAIL]: '不通过', [WARN]: '有警告' }[this.worst] || '通过';
        const skipped = this.skipped.length;
        if (skipped > this.conclusive.length) return `${head}，但结论不完整（多数核验因缺参数跳过）`;
        if (skipped) return head + '（部分项因缺少参数被跳过）';
        return head;
    }
    sections() {
        const seen = [];
        for (const r of this.results) if (!seen.includes(r.section)) seen.push(r.section);
        return seen;
    }
    tightest(n = 5) {
        const scored = this.results.filter(r => r.margin !== null && r.margin > -1e8 && r.verdict !== SKIP);
        scored.sort((a, b) => a.margin - b.margin);
        return scored.slice(0, n);
    }
}

function ratioVerdict(ratio, warnAt = 0.8) {
    if (ratio > 1.0) return FAIL;
    if (ratio > warnAt) return WARN;
    return PASS;
}

function safeDiv(a, b) {
    return Math.abs(b) > 1e-12 ? a / b : Infinity;
}

function pos(v) {
    return Number.isFinite(v) && v > 0 ? v : null;
}

export function keSi(keVPerKrpm) { return keVPerKrpm / (1000 * RPM2RAD); }
export function ktTheory(keVPerKrpm) { return 1.5 * keSi(keVPerKrpm); }
export function voltageLimitedRpm(vBus, keVPerKrpm) {
    const avail = 2.0 * vBus / Math.PI;
    return avail / keVPerKrpm * 1000.0;
}
export function effectiveMaxRpm(nMax, vBus, keVPerKrpm) {
    return Math.min(nMax, voltageLimitedRpm(vBus, keVPerKrpm));
}
export function armature(jRotor, N) { return jRotor * N * N; }

// ---------------------------------------------------------------------------
// Individual check sections
// ---------------------------------------------------------------------------

function checkCompleteness(rep, pkg) {
    const sec = '参数完整性';
    const unknown = unknownFields(pkg);
    let totalMissing = 0;
    for (const [group, names] of Object.entries(unknown)) totalMissing += names.length;
    for (const [group, names] of Object.entries(unknown)) {
        const pretty = names.map(labelOf).join('、');
        rep.addValue(sec, `${group} 未提供（${names.length} 项）`, names.length, '项',
            names.length ? SKIP : INFO, pretty);
    }
    if (!Object.keys(unknown).length) {
        rep.addValue(sec, '参数完整性', 0, '', PASS, '厂家数据已全部提供，核验结论完整');
    } else {
        rep.addValue(sec, '待向厂家确认的参数', totalMissing, '项', INFO,
            '以上项目相关的核验会被跳过，不会被默认值替代');
    }
}

function checkJointConsistency(rep, j) {
    const sec = '参数自洽性（关节）';
    const keIn = pos(j.ke_v_per_krpm);
    let ktTh = null;
    if (keIn === null) {
        rep.addSkip(sec, 'Ke / Kt 理论值', ['反电动势 Ke']);
    } else {
        rep.addValue(sec, 'Ke (SI)', keSi(keIn), 'V·s/rad');
        ktTh = ktTheory(keIn);
        rep.addValue(sec, 'Kt (理论) = 1.5·Ke', ktTh, 'N·m/A');
    }
    if (ktTh === null) {
        rep.addSkip(sec, '厂家标称 Kt 一致性', ['反电动势 Ke', '标称 Kt']);
    } else if (j.kt_nom === null) {
        rep.addSkip(sec, '厂家标称 Kt 一致性', ['标称 Kt']);
    } else {
        const devNom = (j.kt_nom / ktTh - 1.0) * 100.0;
        rep.addValue(sec, '厂家标称 Kt', j.kt_nom, 'N·m/A', Math.abs(devNom) > 10 ? WARN : PASS,
            `相对理论值 ${devNom >= 0 ? '+' : ''}${devNom.toFixed(1)}%`);
    }
    if (ktTh === null) {
        rep.addSkip(sec, 'Kt (额定点)', ['反电动势 Ke']);
    } else if (pos(j.i_rt) === null || j.t_rt_m === null) {
        rep.addSkip(sec, 'Kt (额定点)', ['额定电流', '额定扭矩(电机)']);
    } else {
        const ktRt = j.t_rt_m / j.i_rt;
        rep.addValue(sec, 'Kt (额定点)', ktRt, 'N·m/A', PASS,
            `相对理论值 ${((ktRt / ktTh - 1) * 100).toFixed(1)}%`);
    }
    if (ktTh === null) {
        rep.addSkip(sec, 'Kt (峰值点)', ['反电动势 Ke']);
    } else if (pos(j.i_pk) === null || j.t_pk_m === null) {
        rep.addSkip(sec, 'Kt (峰值点)', ['峰值电流', '峰值扭矩(电机)']);
    } else {
        const ktPk = j.t_pk_m / j.i_pk;
        const dev = (ktPk / ktTh - 1.0) * 100.0;
        rep.addValue(sec, 'Kt (峰值点)', ktPk, 'N·m/A', dev < -5 ? WARN : PASS,
            `相对理论值 ${dev >= 0 ? '+' : ''}${dev.toFixed(1)}%（磁饱和）`);
    }
    if (j.t_pk_j === null) {
        rep.addSkip(sec, '峰值 隐含传动效率 η', ['峰值扭矩(关节侧)']);
    } else if (j.t_pk_m === null || pos(j.N) === null) {
        rep.addSkip(sec, '峰值 隐含传动效率 η', ['峰值扭矩(电机)', '减速比']);
    } else {
        const implied = j.t_pk_j / (j.t_pk_m * j.N);
        const [lo, hi] = efficiencyBand(j.reducer_type);
        const kind = j.reducer_type || '未指定';
        rep.addValue(sec, '峰值 隐含传动效率 η', implied * 100.0, '%',
            implied >= lo && implied <= hi ? PASS : WARN,
            `${j.t_pk_j.toFixed(0)} / (${j.t_pk_m.toFixed(2)}×${j.N.toFixed(1)})；` +
            `${kind}合理区间 ${(lo * 100).toFixed(0)}–${(hi * 100).toFixed(0)}%` +
            (implied >= lo && implied <= hi ? '' : '，超出区间需向厂家问清口径'));
    }
    if (j.t_ct_long_j === null) {
        rep.addSkip(sec, '连续 关节侧/(电机侧×N)', ['连续扭矩(长期)']);
    } else if (j.t_rt_m === null || pos(j.N) === null) {
        rep.addSkip(sec, '连续 关节侧/(电机侧×N)', ['额定扭矩(电机)', '减速比']);
    } else {
        const ratio = j.t_ct_long_j / (j.t_rt_m * j.N);
        rep.addValue(sec, '连续 关节侧/(电机侧×N)', ratio, '-', INFO,
            '仅供参考：两侧额定点工况不同（电机侧在额定转速标定，关节侧为长期保持/低速热限），比值偏低属正常，不按效率判');
    }
    if (j.p_rt === null) {
        rep.addSkip(sec, '额定点 P=T·ω', ['额定功率']);
    } else if (j.t_rt_m === null || j.n_rated === null) {
        rep.addSkip(sec, '额定点 P=T·ω', ['额定扭矩(电机)', '额定转速(电机)']);
    } else {
        const pCalc = j.t_rt_m * j.n_rated * RPM2RAD;
        const err = (pCalc / j.p_rt - 1.0) * 100.0;
        rep.addValue(sec, '额定点 P=T·ω', pCalc, 'W', Math.abs(err) > 5 ? WARN : PASS,
            `对厂家 ${j.p_rt.toFixed(0)}W 偏差 ${err >= 0 ? '+' : ''}${err.toFixed(1)}%`);
    }
    if (j.p_pk === null || j.t_pk_m === null) {
        rep.addSkip(sec, 'T-n 拐点转速', ['峰值功率', '峰值扭矩(电机)']);
    } else {
        const nCorner = j.p_pk / (j.t_pk_m * RPM2RAD);
        rep.addValue(sec, 'T-n 拐点转速', nCorner, 'rpm',
            INFO, `恒转矩区到此为止，之后进入恒功率 ${j.p_pk.toFixed(0)}W`);
    }
    if (j.p_rt === null || j.v_bus === null || pos(j.i_rt) === null) {
        rep.addSkip(sec, '额定点效率', ['额定功率', '母线电压', '额定电流']);
    } else {
        rep.addValue(sec, '额定点效率', j.p_rt / (j.v_bus * j.i_rt) * 100.0, '%');
    }
}

function checkJointSpeed(rep, j) {
    const sec = '电压限速（关节）';
    if (pos(j.v_bus) === null || pos(j.ke_v_per_krpm) === null) {
        rep.addSkip(sec, '电压限速', ['母线电压', '反电动势 Ke']);
    } else {
        const vLim = voltageLimitedRpm(j.v_bus, j.ke_v_per_krpm);
        rep.addValue(sec, `${j.v_bus.toFixed(0)}V 电压限速`, vLim, 'rpm');
        if (j.n_max === null) {
            rep.addSkip(sec, '限速性质', ['最高转速(电机)']);
        } else if (vLim >= j.n_max) {
            rep.addValue(sec, '限速性质', 0, '', PASS,
                `电压可到 ${vLim.toFixed(0)} > 标称 ${j.n_max.toFixed(0)}，标称由控制器/机械限制，不是电压顶出`);
        } else {
            rep.addValue(sec, '限速性质', 0, '', WARN,
                `电压只能到 ${vLim.toFixed(0)} < 标称 ${j.n_max.toFixed(0)}，最高转速被母线电压封顶`);
        }
    }
    if (pos(j.n_max) === null || pos(j.v_bus) === null || pos(j.ke_v_per_krpm) === null) {
        rep.addSkip(sec, '关节侧最高转速', ['最高转速(电机)', '母线电压', '反电动势 Ke']);
    } else if (pos(j.N) === null) {
        rep.addSkip(sec, '关节侧最高转速', ['减速比']);
    } else {
        const jointRpm = effectiveMaxRpm(j.n_max, j.v_bus, j.ke_v_per_krpm) / j.N;
        rep.addValue(sec, '关节侧最高转速', jointRpm, 'rpm');
        rep.addValue(sec, '关节侧最高角速度', jointRpm * RPM2RAD, 'rad/s');
    }
}

function checkWheelConsistency(rep, w) {
    const sec = '参数自洽性（轮）';
    const keIn = pos(w.ke_v_per_krpm);
    let ktTh = null;
    if (keIn === null) {
        rep.addSkip(sec, 'Kt (理论) = 1.5·Ke', ['反电动势 Ke']);
    } else {
        ktTh = ktTheory(keIn);
        rep.addValue(sec, 'Kt (理论) = 1.5·Ke', ktTh, 'N·m/A');
    }
    if (ktTh === null) {
        rep.addSkip(sec, '厂家标称 Kt', ['反电动势 Ke']);
    } else if (w.kt_nom === null) {
        rep.addSkip(sec, '厂家标称 Kt', ['标称 Kt']);
    } else {
        const devNom = (w.kt_nom / ktTh - 1.0) * 100.0;
        rep.addValue(sec, '厂家标称 Kt', w.kt_nom, 'N·m/A', Math.abs(devNom) > 10 ? WARN : PASS,
            `相对理论值 ${devNom >= 0 ? '+' : ''}${devNom.toFixed(1)}%`);
    }
    if (ktTh === null) {
        rep.addSkip(sec, 'Kt (额定点)', ['反电动势 Ke']);
    } else if (pos(w.i_rt) === null || w.t_rt_m === null) {
        rep.addSkip(sec, 'Kt (额定点)', ['额定电流', '额定扭矩(电机)']);
    } else {
        const ktRt = w.t_rt_m / w.i_rt;
        rep.addValue(sec, 'Kt (额定点)', ktRt, 'N·m/A', PASS,
            `相对理论值 ${((ktRt / ktTh - 1) * 100).toFixed(1)}%`);
    }
    if (ktTh === null) {
        rep.addSkip(sec, 'Kt (峰值点)', ['反电动势 Ke']);
    } else if (pos(w.i_pk) === null || w.t_pk_m === null) {
        rep.addSkip(sec, 'Kt (峰值点)', ['峰值电流', '峰值扭矩(电机)']);
    } else {
        const ktPk = w.t_pk_m / w.i_pk;
        const dev = (ktPk / ktTh - 1.0) * 100.0;
        rep.addValue(sec, 'Kt (峰值点)', ktPk, 'N·m/A', dev < -20 ? WARN : PASS,
            `相对理论值 ${dev >= 0 ? '+' : ''}${dev.toFixed(1)}%（磁饱和）`);
    }
    if (w.t_pk_j === null || w.t_pk_m === null || pos(w.N) === null) {
        rep.addSkip(sec, '峰值 隐含传动效率 η', ['峰值扭矩(轮侧)', '峰值扭矩(电机)', '减速比']);
    } else {
        const implied = w.t_pk_j / (w.t_pk_m * w.N);
        const [lo, hi] = efficiencyBand(w.reducer_type);
        const kind = w.reducer_type || '未指定';
        rep.addValue(sec, '峰值 隐含传动效率 η', implied * 100.0, '%',
            implied >= lo && implied <= hi ? PASS : WARN,
            `${w.t_pk_j.toFixed(0)} / (${w.t_pk_m.toFixed(2)}×${w.N.toFixed(1)})；` +
            `${kind}合理区间 ${(lo * 100).toFixed(0)}–${(hi * 100).toFixed(0)}%` +
            (implied >= lo && implied <= hi ? '' : '，超出区间需向厂家问清口径'));
    }
}

function checkInertia(rep, j, w, r) {
    const sec = '折算惯量';
    let ja = null, wa = null;
    if (pos(j.j_rotor) === null) rep.addSkip(sec, '关节侧折算惯量 J·N²', ['转子惯量']);
    else if (pos(j.N) === null) rep.addSkip(sec, '关节侧折算惯量 J·N²', ['减速比']);
    else {
        ja = armature(j.j_rotor, j.N);
        rep.addValue(sec, '关节侧折算惯量 J·N²', ja, 'kg·m²', INFO, '仿真 armature 必须补上此值，当前常配 0.0');
    }
    if (pos(w.j_rotor) === null) rep.addSkip(sec, '轮侧折算惯量 J·N²', ['转子惯量']);
    else if (pos(w.N) === null) rep.addSkip(sec, '轮侧折算惯量 J·N²', ['减速比']);
    else {
        wa = armature(w.j_rotor, w.N);
        rep.addValue(sec, '轮侧折算惯量 J·N²', wa, 'kg·m²');
    }
    if (ja === null || wa === null) rep.addSkip(sec, '关节/轮 折算惯量比', ['转子惯量', '减速比']);
    else rep.addValue(sec, '关节/轮 折算惯量比', safeDiv(ja, wa), '-');
    if (pos(w.tire_mass) === null || pos(r.r_wheel) === null) {
        rep.addSkip(sec, '轮本体惯量 ½mr²', ['轮胎质量', '轮半径']);
    } else {
        rep.addValue(sec, `轮本体惯量 ½mr² (m=${w.tire_mass.toFixed(1)}kg)`,
            0.5 * w.tire_mass * r.r_wheel ** 2, 'kg·m²', INFO,
            '轮子自身惯量由 URDF 的轮 link 给出，不计入 armature');
    }
}

function solveHForArm(targetArm, r, lo, hi) {
    if (targetArm <= 0) return null;
    const fLo = momentArm(hi, r.l2, r.l3);
    const fHi = momentArm(lo, r.l2, r.l3);
    if (!(fLo <= targetArm && targetArm <= fHi)) return null;
    let a = lo, b = hi;
    for (let i = 0; i < 80; i++) {
        const mid = 0.5 * (a + b);
        if (momentArm(mid, r.l2, r.l3) > targetArm) a = mid;
        else b = mid;
    }
    return 0.5 * (a + b);
}

function totalMass(r) {
    if (r.m_body === null || r.m_body === undefined) return null;
    if (r.m_load === null || r.m_load === undefined) return null;
    return r.m_body + r.m_load;
}

function checkCruise(rep, j, r) {
    const sec = '巡航保持扭矩';
    const avail = pos(j.t_ct_long_j);
    const M = totalMass(r);
    if (M === null || pos(r.g) === null || pos(r.cruise_h) === null) {
        rep.addSkip(sec, '单腿保持扭矩 (Mg/4)·arm', ['整机质量', '负载质量', '巡航站高']);
        return;
    }
    if (pos(r.l2) === null || pos(r.l3) === null) {
        rep.addSkip(sec, '单腿保持扭矩 (Mg/4)·arm', ['L2 大腿', 'L3 小腿']);
        return;
    }
    const H = r.cruise_h;
    const arm = momentArm(H, r.l2, r.l3);
    const tau = M * r.g / 4.0 * arm;
    rep.addValue(sec, `巡航站高 H=${H.toFixed(3)}m 力臂`, arm, 'm');
    if (avail === null) {
        rep.addSkip(sec, '单腿保持扭矩 (Mg/4)·arm', ['连续扭矩(长期)']);
    } else {
        const ratio = safeDiv(tau, avail);
        rep.addValue(sec, '单腿保持扭矩 (Mg/4)·arm', tau, 'N·m', ratioVerdict(ratio),
            `占连续规格 ${(ratio * 100).toFixed(0)}%`, safeDiv(avail, tau));
        if (pos(j.t_ct_10min_j) === null) {
            rep.addSkip(sec, '对 10min 连续规格占比', ['连续扭矩(10min)']);
        } else {
            const ratio10 = safeDiv(tau, j.t_ct_10min_j);
            rep.addValue(sec, '对 10min 连续规格占比', ratio10 * 100, '%', ratio10 <= 1 ? PASS : WARN);
        }
        const [lo, hi] = effectiveReach(r);
        if (arm > 0) {
            const needArm = avail * 4.0 / (M * r.g);
            const hMin = solveHForArm(needArm, r, lo, hi);
            if (hMin !== null) {
                rep.addValue(sec, '满足连续规格所需最低站高', hMin, 'm', INFO,
                    '低于此高度巡航将超连续扭矩规格');
            }
        }
    }
}

function checkStep(rep, j, r) {
    const sec = '台阶越障';
    const M = totalMass(r);
    if (M === null || pos(r.g) === null || pos(r.step_h) === null) {
        rep.addSkip(sec, '台阶越障包络', ['整机质量', '负载质量', '台阶高度']);
        return;
    }
    if (pos(r.l2) === null || pos(r.l3) === null) {
        rep.addSkip(sec, '台阶越障包络', ['L2 大腿', 'L3 小腿']);
        return;
    }
    const [lo, hi] = effectiveReach(r);
    const lStart = stepStartLength(r);
    const arm = momentArm(lStart, r.l2, r.l3);
    rep.addValue(sec, '越障起始腿长 L_start', lStart, 'm', INFO,
        `从最大伸展 ${hi.toFixed(3)}m 回退一个台阶 ${r.step_h.toFixed(3)}m`);
    if (r.step_h > (hi - lo)) {
        rep.addValue(sec, '台阶可达性', r.step_h, 'm', FAIL,
            `台阶 ${r.step_h.toFixed(3)}m 超过腿行程 ${(hi - lo).toFixed(3)}m`);
    }
    const n = Math.max(1, r.n_contact || 1);
    const tauQs = M * r.g / n * arm;
    rep.addValue(sec, `${n} 点接触准静态 (Mg/${n})`, tauQs, 'N·m');
    const tauEnv = M * r.g / 3.0 * arm * (r.dyn_factor || 1.0);
    if (pos(j.t_pk_j) === null) {
        rep.addSkip(sec, '包络 = 3点接触 × 动态系数', ['峰值扭矩(关节侧)']);
        rep.addSkip(sec, '峰值规格/包络（冲击余量）', ['峰值扭矩(关节侧)']);
        return;
    }
    const ratio = safeDiv(tauEnv, j.t_pk_j);
    rep.addValue(sec, '包络 = 3点接触 × 动态系数', tauEnv, 'N·m', ratioVerdict(ratio),
        `对峰值 ${j.t_pk_j.toFixed(0)} N·m 余量 ${safeDiv(j.t_pk_j, tauEnv).toFixed(1)} 倍`,
        safeDiv(j.t_pk_j, tauEnv));
    rep.addValue(sec, '峰值规格/包络（冲击余量）', safeDiv(j.t_pk_j, tauEnv), '倍', INFO,
        '该工况非峰值控制工况，峰值主要抗冲击');
}

function checkSlope(rep, w, r) {
    const sec = '斜坡牵引';
    if (pos(r.slope_deg) === null) {
        rep.addSkip(sec, '坡度附着系数', ['斜坡角度']);
        return;
    }
    const ang = r.slope_deg * Math.PI / 180;
    const muNeed = Math.tan(ang);
    if (r.mu_limit === null) {
        rep.addSkip(sec, '坡度附着系数', ['附着系数上限']);
    } else {
        rep.addValue(sec, `${r.slope_deg.toFixed(0)}° 坡所需附着系数 μ`, muNeed, '-',
            muNeed <= r.mu_limit ? PASS : WARN, `参考上限 μ≈${r.mu_limit.toFixed(2)}，4WD 必要条件`);
    }
    const M = totalMass(r);
    if (M === null || pos(r.g) === null) {
        rep.addSkip(sec, '整车所需牵引力 Mg·sinθ', ['整机质量', '负载质量']);
        return;
    }
    const fSlope = M * r.g * Math.sin(ang);
    rep.addValue(sec, '整车所需牵引力 Mg·sinθ', fSlope, 'N');
    if (pos(r.r_wheel) === null) {
        rep.addSkip(sec, '4WD 每轮扭矩', ['轮半径']);
        rep.addSkip(sec, '若 2WD 每轮扭矩', ['轮半径']);
        return;
    }
    const tCt = pos(w.t_ct_j);
    const tauW = fSlope / 4.0 * r.r_wheel;
    if (tCt === null) {
        rep.addSkip(sec, '4WD 每轮扭矩', ['连续扭矩(轮侧)']);
    } else {
        const ratio = safeDiv(tauW, tCt);
        rep.addValue(sec, '4WD 每轮扭矩', tauW, 'N·m', ratioVerdict(ratio),
            `占轮连续(${tCt.toFixed(0)} N·m) ${(ratio * 100).toFixed(0)}%`, safeDiv(tCt, tauW));
    }
    const tauW2 = fSlope / 2.0 * r.r_wheel;
    rep.addValue(sec, '若 2WD 每轮扭矩', tauW2, 'N·m',
        ((tCt !== null && safeDiv(tauW2, tCt) > 1) || muNeed > 1) ? WARN : INFO,
        '2WD 需 μ>1，物理上不可行，必须 4WD');
}

function checkSpeed(rep, w, r) {
    const sec = '最高车速';
    if (pos(r.v_max) === null || pos(r.r_wheel) === null) {
        rep.addSkip(sec, '轮速余量', ['最高车速', '轮半径']);
        return;
    }
    const wReq = r.v_max / r.r_wheel;
    rep.addValue(sec, '需求轮角速度 v/r', wReq, 'rad/s');
    if (pos(w.n_max) === null || pos(w.v_bus) === null || pos(w.ke_v_per_krpm) === null) {
        rep.addSkip(sec, '轮速余量', ['最高转速(电机)', '母线电压', '反电动势 Ke']);
        return;
    }
    if (pos(w.N) === null) {
        rep.addSkip(sec, '轮速余量', ['减速比']);
        return;
    }
    const wAvail = effectiveMaxRpm(w.n_max, w.v_bus, w.ke_v_per_krpm) / w.N * RPM2RAD;
    rep.addValue(sec, `${w.v_bus.toFixed(0)}V 可提供轮角速度`, wAvail, 'rad/s');
    const ratio = safeDiv(wReq, wAvail);
    rep.addValue(sec, '轮速余量', safeDiv(wAvail, wReq), '倍', ratioVerdict(ratio),
        `可达最高车速 ${(wAvail * r.r_wheel).toFixed(2)} m/s（目标 ${r.v_max.toFixed(2)}）`,
        safeDiv(wAvail, wReq));
    rep.addValue(sec, '整车轮速需求', wReq / RPM2RAD, 'rpm');
}

function checkHipRoll(rep, j, r) {
    const sec = '髋滚转扭矩';
    const M = totalMass(r);
    if (pos(r.l1) === null) {
        rep.addSkip(sec, '髋滚转保持扭矩 (Mg/4)·L1', ['L1 髋侧向偏置']);
        return;
    }
    rep.addValue(sec, '单腿横向力臂 L1', r.l1, 'm');
    if (M === null || pos(r.g) === null) {
        rep.addSkip(sec, '髋滚转保持扭矩 (Mg/4)·L1', ['整机质量', '负载质量']);
        return;
    }
    const tau = M * r.g / 4.0 * r.l1;
    const avail = pos(j.t_ct_long_j);
    if (avail === null) {
        rep.addSkip(sec, '髋滚转保持扭矩 (Mg/4)·L1', ['连续扭矩(长期)']);
        return;
    }
    const ratio = safeDiv(tau, avail);
    rep.addValue(sec, '髋滚转保持扭矩 (Mg/4)·L1', tau, 'N·m', ratioVerdict(ratio),
        `占连续规格 ${(ratio * 100).toFixed(0)}%`, safeDiv(avail, tau));
}

/** Run all checks; missing parameters produce SKIP entries. */
export function runChecks(pkg) {
    const rep = new CheckReport();
    const { joint: j, wheel: w, robot: r } = pkg;
    checkCompleteness(rep, pkg);
    checkJointConsistency(rep, j);
    checkJointSpeed(rep, j);
    checkWheelConsistency(rep, w);
    checkInertia(rep, j, w, r);
    checkCruise(rep, j, r);
    checkStep(rep, j, r);
    checkSlope(rep, w, r);
    checkSpeed(rep, w, r);
    checkHipRoll(rep, j, r);
    return rep;
}

function fmt(value, spec = '.4g') {
    if (value === null || value === undefined) return '未提供';
    if (!Number.isFinite(value)) return String(value);
    if (spec === '.1f') return value.toFixed(1);
    if (spec === '.2f') return value.toFixed(2);
    if (spec === '.0f') return value.toFixed(0);
    if (spec === '.3f') return value.toFixed(3);
    return Number(value.toPrecision(4)).toString();
}

export function formatReportMarkdown(pkg, report) {
    const lines = [];
    lines.push('# 关节模组参数校核报告\n');
    lines.push(`- 机型：${pkg.robot.name}`);
    lines.push(`- 关节模组：${pkg.joint.name}`);
    lines.push(`- 轮模组：${pkg.wheel.name}`);
    lines.push(`- 整机质量：${fmt(pkg.robot.m_body, '.1f')} kg（负载 ${fmt(pkg.robot.m_load, '.1f')} kg）`);
    lines.push(`- 性能要求：台阶 ${fmt(pkg.robot.step_h)} m / 斜坡 ${fmt(pkg.robot.slope_deg, '.0f')}° / ` +
        `车速 ${fmt(pkg.robot.v_max, '.2f')} m/s / 巡航站高 ${fmt(pkg.robot.cruise_h, '.3f')} m\n`);
    const counts = report.counts;
    lines.push(`**结论：${report.headline}** （通过 ${counts.pass || 0} / 警告 ${counts.warn || 0} / ` +
        `不通过 ${counts.fail || 0} / 跳过 ${counts.skip || 0}，核验覆盖率 ${(report.coverage * 100).toFixed(0)}%）\n`);
    const unknown = unknownFields(pkg);
    if (Object.keys(unknown).length) {
        lines.push('## 待补参数（相关核验已跳过）\n');
        for (const [group, names] of Object.entries(unknown)) {
            lines.push(`- **${group}**：${names.map(labelOf).join('、')}`);
        }
        lines.push('');
    }
    const mark = { pass: '通过', warn: '警告', fail: '不通过', info: '信息', skip: '跳过' };
    for (const sec of report.sections()) {
        lines.push(`## ${sec}\n`);
        lines.push('| 项目 | 数值 | 单位 | 结论 | 说明 |');
        lines.push('| --- | ---: | --- | --- | --- |');
        for (const res of report.results) {
            if (res.section !== sec) continue;
            const val = res.verdict === SKIP ? '—' : fmt(res.value, '.4g');
            lines.push(`| ${res.name} | ${val} | ${res.unit} | ${mark[res.verdict] || res.verdict} | ${res.note} |`);
        }
        lines.push('');
    }
    return lines.join('\n');
}
