import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { DOMParser } from 'linkedom';

globalThis.DOMParser = DOMParser;

import { parseUrdf, hasWheel } from '../../src/engineering/urdfModel.js';
import { perGroupLoadInertia } from '../../src/engineering/inertia.js';
import { packageFromDict, packageToDict, serializePackage, parsePackageJson, blankModules, labelOf } from '../../src/engineering/motorSpec.js';
import {
    computeKpKd, solveBandwidth, quantize, rangeLimitFrequencies,
    tune, trainingSnippet, tuningChecks
} from '../../src/engineering/tuner.js';
import { runChecks } from '../../src/engineering/checker.js';
import { buildRlConfig, deriveActionScale, rlSummaryRows } from '../../src/engineering/rlConfig.js';
import { sizeMotors, formatSizingMarkdown } from '../../src/engineering/sizing.js';

const xml = readFileSync(new URL('../fixtures/engineering/Lite3.urdf', import.meta.url), 'utf8');
const model = parseUrdf(xml);
const stand = {};
for (const j of model.joints) {
    stand[j.name] = 0;
}
for (const n of Object.keys(stand)) {
    if (n.includes('HipY')) stand[n] = -0.8;
    else if (n.includes('Knee')) stand[n] = 1.6;
}
const perGroup = perGroupLoadInertia(model, { standAngles: stand }).perGroup;

function lite3Package() {
    return packageFromDict({
        joint: {
            name: 'Lite3 joint', N: 20.4, j_rotor: 1.78e-4, v_bus: 72, ke_v_per_krpm: 12.1,
            kt_nom: 0.2, t_pk_m: 17.7, t_rt_m: 3.1, t_pk_j: 300, t_ct_long_j: 40, t_ct_10min_j: 55,
            n_max: 3800, n_rated: 3200, reducer_type: '行星'
        },
        wheel: {},
        robot: {
            name: 'Lite3', m_body: 11.9376, m_load: 0, l1: 0.09735, l2: 0.2, l3: 0.21012,
            r_wheel: 0.022, v_max: 1.0, step_h: 0.2, slope_deg: 10, cruise_h: 0.35,
            n_contact: 4, dyn_factor: 2.0, mu_limit: 0.8, g: 9.81
        },
        tuning: {
            f_n_min: 4, f_n_max: 24, f_n_step: 4, zeta: 0.7,
            f_n_hip_roll: 6, f_n_hip_pitch: 8, f_n_knee: 14, f_n_wheel: null
        },
        protocol: {}
    });
}

test('computeKpKd / solveBandwidth / quantize formulas', () => {
    const { kp, kd, omegaN } = computeKpKd(0.01, 10, 0.7);
    assert.ok(Math.abs(omegaN - 62.83185307179586) < 1e-9);
    assert.ok(Math.abs(kp - 39.47841760435743) < 1e-9);
    assert.ok(Math.abs(kd - 0.879645943005142) < 1e-9);
    const back = solveBandwidth(0.01, kp);
    assert.ok(Math.abs(back.fN - 10) < 1e-9);
    assert.ok(Math.abs(back.kdCrit - 1.2566370614359172) < 1e-9);

    const kpQ = quantize(kp, 12, 500);
    assert.equal(kpQ.code, 323);
    assert.ok(Math.abs(kpQ.lsb - 500 / 4095) < 1e-12);
    assert.equal(kpQ.over, false);
    const kdQ = quantize(kd, 9, 50);
    assert.equal(kdQ.code, 9);
    assert.equal(quantize(600, 12, 500).over, true);

    const [fKp, fKd] = rangeLimitFrequencies(0.01, 0.7, 500, 50);
    assert.ok(Math.abs(fKp - 35.58812717) < 1e-6);
    assert.ok(Math.abs(fKd - 568.4105110) < 1e-6);
});

test('tune uses J_total = J_rotor*N^2 + J_load and skips wheel-less groups', () => {
    const pkg = lite3Package();
    const tuned = tune(pkg, { perGroup });
    assert.equal(tuned.inertia.ok, true);
    const names = tuned.groups.map(g => g.name);
    assert.deepEqual(names, ['髋滚转', '髋俯仰', '膝']);
    assert.equal(tuned.skipped.find(s => s.name === '轮') !== undefined, true);

    for (const g of tuned.groups) {
        assert.ok(Math.abs(g.j_total - (g.arm + g.j_load)) < 1e-12);
        const expect = computeKpKd(g.j_total, g.f_n_target, 0.7);
        assert.ok(Math.abs(g.kp - expect.kp) < 1e-9);
        assert.ok(Math.abs(g.kd - expect.kd) < 1e-9);
        assert.ok(g.kp_if_arm_only < g.kp); // arm-only underestimates required J
        assert.ok(Math.abs(g.f_n_apparent_if_arm_only - g.f_n_target) < 1e-6);
    }
    const knee = tuned.groups.find(g => g.name === '膝');
    assert.ok(Math.abs(knee.j_load - 0.004057379159) < 1e-9);
    assert.ok(Math.abs(knee.kp - 604.58) < 0.1, `knee kp=${knee.kp}`);

    const sweep = tuned.sweeps.filter(r => r.group === '膝').map(r => r.f_n);
    assert.ok(sweep.includes(14));
    assert.ok(sweep.some(r => tuned.sweeps.find(x => x.group === '膝' && x.f_n === r)?.measured));
    const snippet = trainingSnippet(tuned);
    assert.ok(snippet.includes('cfg_J_total'));
    assert.ok(snippet.includes("'knee': (604.582, 9.6222),"));
    const checks = tuningChecks(pkg, tuned);
    assert.ok(checks.length > 0);
    assert.ok(checks.every(r => ['通过', '警告', '不通过', '跳过'].includes(r['结果'])));
    assert.ok(checks.some(r => r['结果'] === '不通过' && r['检查'].includes('Kp 超协议量程')));
});

test('tune refuses to tune without URDF J_load', () => {
    const pkg = lite3Package();
    const tuned = tune(pkg, { perGroup: null, inertiaOk: false, message: '未找到 URDF' });
    assert.equal(tuned.groups.length, 0);
    assert.equal(tuned.sweeps.length, 0);
    assert.ok(tuned.sweep_note.includes('未找到 URDF'));
    assert.ok(trainingSnippet(tuned).includes('无法生成训练配置片段'));
});

test('package JSON roundtrip and blankModules semantics', () => {
    const pkg = lite3Package();
    const round = parsePackageJson(serializePackage(pkg));
    assert.deepEqual(packageToDict(round), packageToDict(pkg));
    const blank = blankModules(pkg);
    assert.equal(blank.joint.N, null);
    assert.equal(blank.robot.m_body, 11.9376);
    assert.equal(labelOf('j_rotor'), '转子惯量');
});

test('deriveActionScale manual/travel/torque formulas', () => {
    const manual = deriveActionScale({ lower: -0.8, upper: 0.3, kp: 100, torqueLimit: 36, mode: 'manual', manual: 0.25, actionRange: 1 });
    assert.equal(manual.value, 0.25);
    assert.ok(Math.abs(manual.torquePerAction - 25) < 1e-9);
    assert.ok(Math.abs(manual.saturationError - 0.36) < 1e-9);
    const travel = deriveActionScale({ lower: -1, upper: 1, kp: 100, torqueLimit: 30, mode: 'travel', actionRange: 2 });
    assert.ok(Math.abs(travel.value - 0.5) < 1e-12);
    const torque = deriveActionScale({ lower: -1, upper: 1, kp: 100, torqueLimit: 30, mode: 'torque', actionRange: 1 });
    assert.ok(Math.abs(torque.value - 0.3) < 1e-12);
});

test('buildRlConfig produces Lite3 defaults, action scale diagnostics and deployment quant codes', () => {
    const pkg = lite3Package();
    const cfg = buildRlConfig({
        package: pkg,
        model,
        perGroup,
        targetHeight: 0.35,
        xf: 0,
        stepHeight: 0.2,
        clearanceMargin: 0.03,
        selectBandwidth: { '髋滚转': 6, '髋俯仰': 8, '膝': 14 },
        actionScale: { mode: 'manual', manualDefault: 0.25, hipRollManual: 0.125, actionRange: 1, hipReduction: 1 }
    });
    assert.ok(Math.abs(cfg.pose.baseHeightTargetNormal - 0.35) < 1e-12);
    assert.ok(Math.abs(cfg.pose.clearanceHeightTarget - (-0.12)) < 1e-12);
    assert.ok(Math.abs(cfg.pose.defaultJointAngles.FL_HipY_joint - (-0.662648)) < 1e-5);
    assert.ok(Math.abs(cfg.pose.defaultJointAngles.FL_Knee_joint - 1.28824) < 1e-5);
    assert.equal(cfg.pose.poseErrors.length, 0);

    const knee = cfg.groups.find(g => g.name === '膝');
    assert.ok(knee && knee.deploy && typeof knee.deploy.kp_quant === 'number');
    assert.ok(Math.abs(knee.actionScale.value - 0.25) < 1e-12);
    assert.ok(knee.deploy.kp_over === true); // kp≈604 > 500 protocol range
    assert.ok(cfg.warnings.some(w => w.includes('膝：Kp')));
    assert.ok(cfg.snippet.includes("'FL_Knee_joint': 1.28824"));
    assert.ok(!cfg.snippet.includes('domain_rand'));
    assert.ok(!cfg.snippet.includes('motor_strength_range'));
    assert.ok(cfg.snippet.includes('action_scale = '));
    assert.ok(cfg.deploySnippet.includes('neutral_'));
    const rows = rlSummaryRows(cfg);
    assert.equal(rows.length, 3);
});

test('buildRlConfig supports direct kp/kd input (override) and derives f_n / zeta', () => {
    const pkg = lite3Package();
    const cfg = buildRlConfig({
        package: pkg,
        model,
        perGroup,
        targetHeight: 0.35,
        pdOverride: { '膝': { kp: 30, kd: 1 } },
        selectBandwidth: { '髋滚转': 6, '髋俯仰': 8 }
    });
    const knee = cfg.groups.find(g => g.name === '膝');
    assert.ok(knee, 'knee group should be present');
    assert.ok(Math.abs(knee.kp - 30) < 1e-9);
    assert.ok(Math.abs(knee.kd - 1) < 1e-9);
    // f_n = sqrt(kp / J_total) / 2π ; J_total = 0.074076 + 0.004057 = 0.078134
    const expectF = Math.sqrt(30 / knee.j_total) / (2 * Math.PI);
    assert.ok(Math.abs(knee.f_n - expectF) < 1e-9, `f_n=${knee.f_n} expect=${expectF}`);
    const expectZeta = 1 / (2 * Math.sqrt(30 * knee.j_total));
    assert.ok(Math.abs(knee.zeta - expectZeta) < 1e-9, `zeta=${knee.zeta}`);
    // other groups still use bandwidth input
    const pitch = cfg.groups.find(g => g.name === '髋俯仰');
    assert.ok(pitch && pitch.f_n === 8);
    assert.ok(cfg.snippet.includes("'膝': 30"));
});

test('buildRlConfig accepts direct kp/kd even without URDF J_load or motor params', () => {
    const pkg = lite3Package();
    pkg.joint.j_rotor = null;
    pkg.joint.N = null;
    const cfg = buildRlConfig({
        package: pkg,
        model: null,
        perGroup: {},
        targetHeight: null,
        pdOverride: { '膝': { kp: 30, kd: 1 } }
    });
    const knee = cfg.groups.find(g => g.name === '膝');
    assert.ok(knee, 'knee group should be emitted for direct PD input');
    assert.equal(knee.kp, 30);
    assert.equal(knee.kd, 1);
    assert.equal(knee.j_total, null);
    assert.equal(knee.f_n, null);
    assert.ok(cfg.snippet.includes("stiffness = {'膝': 30}"));
    assert.ok(cfg.snippet.includes("damping = {'膝': 1}"));
    // f_n-only input without J_total must warn instead of silently producing nothing
    const cfg2 = buildRlConfig({ package: pkg, model: null, perGroup: {}, targetHeight: null, selectBandwidth: { '髋俯仰': 8 } });
    assert.ok(cfg2.warnings.some(w => w.includes('J_total') || w.includes('缺')));
});

test('buildRlConfig reports action noise torque and recommends action_scale for reference torque', () => {
    const pkg = lite3Package();
    const cfg = buildRlConfig({
        package: pkg,
        model,
        perGroup,
        targetHeight: 0.35,
        selectBandwidth: { '髋滚转': 6, '髋俯仰': 8, '膝': 14 },
        groupLimits: { '膝': { effort: 36, velocity: 17.3 }, '髋俯仰': { effort: 24, velocity: 26.2 } },
        actionScale: {
            mode: 'manual', manualDefault: 0.25, hipRollManual: 0.125, hipReduction: 1,
            referenceTorquePerAction: 7.5, noiseStd: 1.0, matchReference: false
        }
    });
    const knee = cfg.groups.find(g => g.name === '膝');
    // kp*action_scale = 604.58*0.25 = 151 N·m per action; 1σ noise torque same
    assert.ok(Math.abs(knee.actionScale.torquePerAction - 604.58 * 0.25) < 0.1);
    assert.ok(Math.abs(knee.actionScale.noiseTorque - knee.actionScale.torquePerAction) < 1e-9);
    assert.ok(Math.abs(knee.actionScale.recommendedValue - 7.5 / knee.kp) < 1e-12);
    // saturation threshold of the URDF knee effort (36 N·m) exceeded by one action unit
    assert.ok(cfg.warnings.some(w => w.includes('膝：动作噪声 1σ 力矩')));

    // match mode: action_scale = reference / kp, so noise torque == reference
    const cfgMatch = buildRlConfig({
        package: pkg,
        model,
        perGroup,
        targetHeight: 0.35,
        selectBandwidth: { '髋滚转': 6, '髋俯仰': 8, '膝': 14 },
        actionScale: {
            mode: 'manual', manualDefault: 0.25, hipRollManual: 0.125, hipReduction: 1.25,
            referenceTorquePerAction: 7.5, noiseStd: 1.0, matchReference: true
        }
    });
    for (const g of cfgMatch.groups) {
        assert.ok(Math.abs(g.actionScale.torquePerAction - 7.5) < 1e-9, `${g.name} per-action=${g.actionScale.torquePerAction}`);
    }
    assert.ok(!cfgMatch.warnings.some(w => w.includes('动作噪声')));
    assert.ok(cfgMatch.snippet.includes("'膝': 0.0124")); // 7.5/604.58 ≈ 0.0124
});

test('buildRlConfig uses URDF group limits for peak torque and velocity limit', () => {
    const pkg = lite3Package();
    const groupLimits = {
        '髋俯仰': { effort: 24, velocity: 26.2 },
        '膝': { effort: 36, velocity: 17.3 }
    };
    const cfg = buildRlConfig({
        package: pkg,
        model,
        perGroup,
        targetHeight: 0.35,
        selectBandwidth: { '髋俯仰': 8, '膝': 14 },
        groupLimits
    });
    const knee = cfg.groups.find(g => g.name === '膝');
    const pitch = cfg.groups.find(g => g.name === '髋俯仰');
    assert.equal(knee.torquePeak, 36);
    assert.equal(pitch.torquePeak, 24);
    // knee: min(URDF 17.3, motor-derived 19.44) = 17.3
    assert.ok(Math.abs(knee.velocityLimit - 17.3) < 1e-9, `knee vel=${knee.velocityLimit}`);
    // pitch: min(URDF 26.2, motor-derived 19.44) = 19.44
    assert.ok(Math.abs(pitch.velocityLimit - 19.4458) < 0.01, `pitch vel=${pitch.velocityLimit}`);
    // saturation error uses the URDF peak torque of that group
    const expectSat = 36 / knee.kp;
    assert.ok(Math.abs(knee.actionScale.saturationError - expectSat) < 1e-9);
});

test('URDF wheel detection gates wheel checks, tuning and sizing', () => {
    assert.equal(hasWheel(model), false); // Lite3: no wheels
    const m20 = parseUrdf(readFileSync(new URL('../fixtures/engineering/M20.urdf', import.meta.url), 'utf8'));
    assert.equal(hasWheel(m20), true);

    const pkg = lite3Package();
    const withWheel = runChecks(pkg);
    const noWheel = runChecks(pkg, { hasWheel: false });
    assert.ok(withWheel.sections().includes('斜坡牵引'));
    assert.ok(!noWheel.sections().includes('斜坡牵引'));
    assert.ok(!noWheel.sections().includes('最高车速'));
    assert.ok(!noWheel.sections().includes('参数自洽性（轮）'));
    assert.ok(!noWheel.sections().includes('轮模组'));

    const tunedNoWheel = tune(pkg, { perGroup, hasWheel: false });
    assert.ok(!tunedNoWheel.skipped.some(s => s.name === '轮'));

    const sizeNoWheel = sizeMotors({ package: pkg, perGroup, fN: 12, zeta: 0.7, hasWheel: false });
    assert.ok(!sizeNoWheel.rows.some(r => r['关节组'] === '轮'));
});

test('buildRlConfig reports missing bandwidth and unreachable pose without crashing', () => {
    const pkg = lite3Package();
    pkg.tuning.f_n_hip_roll = null;
    pkg.tuning.f_n_hip_pitch = null;
    pkg.tuning.f_n_knee = null;
    pkg.tuning.f_n_wheel = null;
    const cfg = buildRlConfig({
        package: pkg, model, perGroup, targetHeight: 0.55, selectBandwidth: {}
    });
    assert.ok(cfg.warnings.some(w => w.includes('未指定目标带宽')));
    assert.ok(cfg.pose.poseErrors.length > 0);
});

test('motor sizing: requirements, gear ratio interval, rotor inertia bound and PD', () => {
    const pkg = lite3Package();
    const result = sizeMotors({ package: pkg, perGroup, fN: 12, zeta: 0.7, safetyFactor: 1.2, reflectedRatio: 0.5, jointSpeedReq: 12 });
    assert.ok(result.rows.length > 5);
    const cruise = result.rows.find(r => r['项目'].includes('巡航保持扭矩'));
    assert.ok(cruise);
    assert.equal(cruise['结论'], '通过');
    assert.ok(Math.abs(Number(cruise['需求']) - 3.754) < 0.05, `cruise=${cruise['需求']}`);
    const gear = result.rows.find(r => r['项目'] === '减速比可行区间');
    assert.ok(gear && gear['需求'].includes('≤ N ≤'));
    const rotor = result.rows.find(r => r['项目'].includes('协议/带宽约束转子惯量上限'));
    assert.ok(rotor);
    assert.equal(result.pdRows.length, 3);
    const kneePd = result.pdRows.find(r => r['关节组'] === '膝');
    assert.ok(kneePd && Number(kneePd['kp']) > 400);
    const md = formatSizingMarkdown(result);
    assert.ok(md.includes('## 电机反推结果'));
});

test('sizing grades candidate module as fail when requirement exceeds rating', () => {
    const pkg = lite3Package();
    pkg.robot.m_body = 200; // heavy robot, 300 N·m peak / 40 N·m cont cannot hold
    const result = sizeMotors({ package: pkg, perGroup, fN: 12, zeta: 0.7, safetyFactor: 1.2 });
    assert.ok(result.rows.some(r => r['结论'] === '不通过' || r['结论'] === '警告'));
    assert.notEqual(result.overall, 'pass');
});
