/**
 * Planar leg geometry helpers ported from src/module_geometry.py.
 * Lengths in metres, angles in radians.
 */
import { labelOf } from './motorSpec.js';

export const SCENE_REQUIRED = ['l1', 'l2', 'l3', 'r_wheel', 'cruise_h'];

function positive(v) { return Number.isFinite(v) && v > 0; }

export function clampReach(L, l2, l3) {
    const lo = Math.abs(l2 - l3);
    const hi = l2 + l3;
    if (hi <= lo) return L;
    return Math.max(lo + 1e-6, Math.min(hi - 1e-6, L));
}

function clampUnit(x) { return Math.max(-1, Math.min(1, x)); }

export function kneeInteriorAngle(L, l2, l3) {
    const Lc = clampReach(L, l2, l3);
    return Math.acos(clampUnit((l2 ** 2 + l3 ** 2 - Lc ** 2) / (2 * l2 * l3)));
}

export function kneeBend(L, l2, l3) {
    return Math.PI - kneeInteriorAngle(L, l2, l3);
}

/** Perpendicular distance from knee axis to the hip-wheel line [m]. */
export function momentArm(L, l2, l3) {
    if (!positive(l2) || !positive(l3) || !Number.isFinite(L)) return 0;
    const Lc = clampReach(L, l2, l3);
    const theta = Math.acos(clampUnit((l2 ** 2 + l3 ** 2 - Lc ** 2) / (2 * l2 * l3)));
    return Lc > 1e-9 ? l2 * l3 * Math.sin(theta) / Lc : 0;
}

export function reachLimits(l2, l3) {
    if (!positive(l2) || !positive(l3)) return [0, 0];
    return [Math.abs(l2 - l3), l2 + l3];
}

export function effectiveReach(robot) {
    const [tMin, tMax] = reachLimits(robot.l2, robot.l3);
    const lo = positive(robot.l_min) ? robot.l_min : tMin;
    const hi = positive(robot.l_max) ? robot.l_max : tMax;
    return [lo, hi];
}

/** Step-climbing start leg length: max reach minus one step height. */
export function stepStartLength(robot) {
    const [lo, hi] = effectiveReach(robot);
    return Math.max(lo, hi - (robot.step_h || 0));
}

export function sceneMissing(robot, terrain = 'flat') {
    const missing = SCENE_REQUIRED.filter(name => !positive(robot[name])).map(labelOf);
    if (terrain === 'step' && !positive(robot.step_h)) missing.push(labelOf('step_h'));
    if (terrain === 'slope' && !positive(robot.slope_deg)) missing.push(labelOf('slope_deg'));
    return missing;
}
