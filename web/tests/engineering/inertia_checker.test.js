import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { DOMParser } from 'linkedom';

globalThis.DOMParser = DOMParser;

import { parseUrdf } from '../../src/engineering/urdfModel.js';
import { perGroupLoadInertia, classifyJoints, guessStandAngles } from '../../src/engineering/inertia.js';
import { defaultPackage, labelOf, efficiencyBand } from '../../src/engineering/motorSpec.js';
import { runChecks, ktTheory, armature, voltageLimitedRpm, formatReportMarkdown } from '../../src/engineering/checker.js';

const xml = readFileSync(new URL('../fixtures/engineering/Lite3.urdf', import.meta.url), 'utf8');
const model = parseUrdf(xml);

test('joint classification for Lite3', () => {
    const names = model.joints.filter(j => ['revolute', 'continuous'].includes(j.type)).map(j => j.name);
    const groups = classifyJoints(names);
    assert.equal(groups.FL_HipX_joint, '髋滚转');
    assert.equal(groups.FL_HipY_joint, '髋俯仰');
    assert.equal(groups.FL_Knee_joint, '膝');
});

test('Lite3 J_load matches Python oracle (hip roll 0.020653, hip pitch 0.016349, knee 0.004057)', () => {
    const stand = {};
    for (const j of model.joints) stand[j.name] = 0;
    for (const n of Object.keys(stand)) {
        if (n.includes('HipY')) stand[n] = -0.8;
        else if (n.includes('Knee')) stand[n] = 1.6;
    }
    const res = perGroupLoadInertia(model, { standAngles: stand });
    assert.ok(Math.abs(res.perGroup['髋滚转'] - 0.020653042031) < 1e-9);
    assert.ok(Math.abs(res.perGroup['髋俯仰'] - 0.016349212550) < 1e-9);
    assert.ok(Math.abs(res.perGroup['膝'] - 0.004057379159) < 1e-9);
});

test('motor basics: Kt theory, armature, voltage-limited rpm', () => {
    assert.ok(Math.abs(ktTheory(12.1) - 0.1733) < 1e-3);
    assert.ok(Math.abs(armature(1.78e-4, 20.4) - 0.0740765) < 1e-6);
    assert.ok(Math.abs(voltageLimitedRpm(72, 12.1) - 3788.15) < 0.1);
});

test('default package check report matches Python verdict counts', () => {
    const pkg = defaultPackage();
    const rep = runChecks(pkg);
    assert.deepEqual(rep.counts, { pass: 10, warn: 7, fail: 0, info: 25, skip: 2 });
    assert.equal(rep.headline, '有警告（部分项因缺少参数被跳过）');
    assert.ok(Math.abs(rep.coverage - 17 / 19) < 1e-9);
    const md = formatReportMarkdown(pkg, rep);
    assert.ok(md.includes('# 关节模组参数校核报告'));
    assert.ok(md.includes('## 巡航保持扭矩'));
    assert.ok(md.includes('关节模组'));
});

test('missing parameters are skipped, never defaulted', () => {
    const pkg = defaultPackage();
    pkg.joint.t_ct_long_j = null;
    pkg.joint.j_rotor = null;
    const rep = runChecks(pkg);
    const cruiseNames = rep.results.filter(r => r.section === '巡航保持扭矩').map(r => r.name);
    assert.ok(cruiseNames.some(n => n.includes('单腿保持扭矩')));
    const skipped = rep.results.filter(r => r.verdict === 'skip').map(r => r.name);
    assert.ok(skipped.includes('单腿保持扭矩 (Mg/4)·arm'));
    assert.ok(skipped.includes('关节侧折算惯量 J·N²'));
    assert.ok(rep.headline.includes('跳过'));
});

test('efficiency band is used to judge implied transmission efficiency', () => {
    assert.deepEqual(efficiencyBand('行星'), [0.80, 0.97]);
    assert.deepEqual(efficiencyBand(null), [0.60, 0.98]);
    const pkg = defaultPackage();
    const rep = runChecks(pkg);
    const etaRow = rep.results.find(r => r.section === '参数自洽性（关节）' && r.name === '峰值 隐含传动效率 η');
    assert.equal(etaRow.verdict, 'pass');
    assert.ok(Math.abs(etaRow.value - 83.0841) < 0.01);
});
