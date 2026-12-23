import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { DOMParser } from 'linkedom';

globalThis.DOMParser = DOMParser;

import { parseUrdf, totalMass, findFootLinks, footRadius, legGroups } from '../../src/engineering/urdfModel.js';
import {
    computeFootContacts, computeStandHeight, solveStandPose, solveLegIK,
    softJointLimits, measureLegGeometry, urdfGroupLimits
} from '../../src/engineering/kinematics.js';

const LITE3 = new URL('../fixtures/engineering/Lite3.urdf', import.meta.url).pathname;
const xml = readFileSync(LITE3, 'utf8');
const model = parseUrdf(xml);

const DEFAULT_POSE = {
    FL_HipX_joint: 0, FL_HipY_joint: -0.8, FL_Knee_joint: 1.6,
    FR_HipX_joint: 0, FR_HipY_joint: -0.8, FR_Knee_joint: 1.6,
    HL_HipX_joint: 0, HL_HipY_joint: -0.8, HL_Knee_joint: 1.6,
    HR_HipX_joint: 0, HR_HipY_joint: -0.8, HR_Knee_joint: 1.6
};

test('Lite3 URDF extraction matches golden values', () => {
    assert.equal(model.name, 'Lite3');
    assert.equal(model.links.size, 17);
    assert.equal(model.joints.length, 16);
    assert.deepEqual(findFootLinks(model).sort(), ['FL_FOOT', 'FR_FOOT', 'HL_FOOT', 'HR_FOOT']);
    assert.ok(Math.abs(footRadius(model) - 0.022) < 1e-12);
    assert.ok(Math.abs(totalMass(model) - 11.9376) < 1e-9);
    assert.equal(legGroups(model).length, 4);
});

test('forward kinematics: default pose standing height 0.307733 m', () => {
    const h = computeStandHeight(model, DEFAULT_POSE);
    assert.ok(Math.abs(h - 0.3077333556374595) < 1e-9, `height=${h}`);
    const contacts = computeFootContacts(model, DEFAULT_POSE);
    assert.equal(contacts.length, 4);
    const fl = contacts.find(c => c.name === 'FL_FOOT');
    assert.ok(Math.abs(fl.rel[0] - 0.1817596) < 1e-4);
    assert.ok(Math.abs(fl.rel[2] + 0.3077334) < 1e-4);
});

test('leg geometry: L1=0.20, L2=0.21012, foot radius 0.022, lateral offset 0.09735', () => {
    const leg = legGroups(model)[0];
    const geom = measureLegGeometry(model, leg);
    assert.ok(Math.abs(geom.L1 - 0.20) < 1e-12);
    assert.ok(Math.abs(geom.L2 - 0.21012) < 1e-12);
    assert.ok(Math.abs(geom.footRadius - 0.022) < 1e-12);
    assert.ok(Math.abs(geom.lateralOffset - 0.09735) < 1e-9);
    assert.equal(geom.straightDown, true);
    assert.equal(geom.q1Joint.name, 'FL_HipY_joint');
    assert.equal(geom.q2Joint.name, 'FL_Knee_joint');
});

test('inverse kinematics: H=0.35, xf=0 gives (-0.662648, 1.28824)', () => {
    const sol = solveStandPose(model, { height: 0.35, xf: 0 });
    assert.equal(sol.legs.length, 4);
    assert.ok(sol.maxResidual < 1e-9);
    for (const leg of sol.legs) {
        assert.ok(Math.abs(leg.q1 - (-0.662648)) < 1e-5, `q1=${leg.q1}`);
        assert.ok(Math.abs(leg.q2 - 1.288240) < 1e-5, `q2=${leg.q2}`);
        assert.equal(leg.method, 'analytic');
        assert.equal(leg.withinLimits, true);
    }
    assert.ok(Math.abs(computeStandHeight(model, sol.pose) - 0.35) < 1e-9);
});

test('inverse kinematics: H=0.35, xf=0.00725964 keeps original foot x', () => {
    const sol = solveStandPose(model, { height: 0.35, xf: 0.0072596436399 });
    const leg = sol.legs[0];
    assert.ok(Math.abs(leg.q1 - (-0.64018)) < 1e-4, `q1=${leg.q1}`);
    assert.ok(Math.abs(leg.q2 - 1.28759) < 1e-4, `q2=${leg.q2}`);
    assert.ok(sol.maxResidual < 1e-9);
});

test('inverse kinematics: front legs on a 20 cm step while body stays at 0.35 m', () => {
    const sol = solveStandPose(model, { height: 0.35, legGroundHeights: { FL_FOOT: 0.2, FR_FOOT: 0.2 } });
    const front = sol.legs.filter(l => l.foot.startsWith('FL') || l.foot.startsWith('FR'));
    const rear = sol.legs.filter(l => l.foot.startsWith('HL') || l.foot.startsWith('HR'));
    for (const leg of front) {
        assert.ok(Math.abs(leg.q1 - (-1.329525)) < 1e-4, `front q1=${leg.q1}`);
        assert.ok(Math.abs(leg.q2 - 2.508636) < 1e-4, `front q2=${leg.q2}`);
        assert.equal(leg.withinLimits, true);
        assert.ok(Math.abs(leg.contactZ + 0.15) < 1e-6);
    }
    for (const leg of rear) {
        assert.ok(Math.abs(leg.q1 - (-0.662648)) < 1e-4);
        assert.ok(Math.abs(leg.q2 - 1.28824) < 1e-5);
        assert.ok(Math.abs(leg.contactZ + 0.35) < 1e-6);
    }
    assert.ok(sol.maxResidual < 1e-9);
});

test('soft joint limits follow m ± 0.5*r*soft (knee 0.637..2.679, hipY -2.521..0.165)', () => {
    const soft = softJointLimits(model, 0.9);
    const knee = soft.FL_Knee_joint;
    assert.ok(Math.abs(knee.lower - 0.6374) < 1e-3, `knee lower=${knee.lower}`);
    assert.ok(Math.abs(knee.upper - 2.6786) < 1e-3, `knee upper=${knee.upper}`);
    const hip = soft.FL_HipY_joint;
    assert.ok(Math.abs(hip.lower - (-2.5206)) < 1e-3);
    assert.ok(Math.abs(hip.upper - 0.1646) < 1e-3);
});

test('urdfGroupLimits reads joint-side effort and velocity per group', () => {
    const lims = urdfGroupLimits(model);
    assert.ok(Math.abs(lims['髋滚转'].effort - 24) < 1e-9);
    assert.ok(Math.abs(lims['髋俯仰'].effort - 24) < 1e-9);
    assert.ok(Math.abs(lims['膝'].effort - 36) < 1e-9);
    assert.ok(Math.abs(lims['髋俯仰'].velocity - 26.2) < 1e-9);
    assert.ok(Math.abs(lims['膝'].velocity - 17.3) < 1e-9);
    assert.equal(lims['轮'], undefined);
    const m20 = parseUrdf(readFileSync(new URL('../fixtures/engineering/M20.urdf', import.meta.url), 'utf8'));
    const lims20 = urdfGroupLimits(m20);
    assert.ok(Math.abs(lims20['髋俯仰'].effort - 76.4) < 1e-9);
    assert.ok(Math.abs(lims20['轮'].effort - 21.6) < 1e-9);
    assert.ok(Math.abs(lims20['轮'].velocity - 79.3) < 1e-9);
});

test('out-of-limit IK is flagged but still returns the best-effort pose', () => {
    const leg = legGroups(model)[0];
    const sol = solveLegIK(model, leg, { x: 0.1745, z: -0.5 }); // unreachable: beyond leg length
    assert.ok(sol.residual > 0.05, `unreachable target should keep residual, got ${sol.residual}`);
    assert.equal(sol.withinLimits, false);
});

test('numeric fallback handles robots whose zero pose is not straight down / wheeled legs', () => {
    const m20 = parseUrdf(readFileSync(new URL('../fixtures/engineering/M20.urdf', import.meta.url), 'utf8'));
    const sol = solveStandPose(m20, { height: 0.45 });
    assert.ok(sol.legs.length > 0);
    assert.ok(sol.maxResidual < 1e-4, `M20 residual=${sol.maxResidual}`);
    assert.equal(sol.legs[0].method, 'numeric');
});
