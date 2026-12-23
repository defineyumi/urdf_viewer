/**
 * Kinematics for URDF models: forward kinematics, foot contact points,
 * body height and a sagittal-plane 2R leg inverse solver with numeric fallback.
 *
 * Coordinate conventions match URDF: +x forward, +y left, +z up.
 * A body standing height H means "HipY axis / root origin is H metres above the
 * ground plane"; foot contact is the lowest point of the foot collision shape
 * (for a sphere with radius r, it is the sphere centre minus r vertically).
 */
import {
    add, sub, scale, dot, norm, identity3, mulMat, mulVec, rpyToMat,
    rotAxisAngle, transformPoint
} from './math3.js';
import { findFootLinks, contactRadius, footRadius, legGroups } from './urdfModel.js';
import { groupOf, GROUP_HIP_PITCH, GROUP_KNEE } from './inertia.js';

const REVOLUTE = new Set(['revolute', 'continuous']);

/** Forward kinematics for all links. Angles are rad (prismatic in m). */
export function forwardKinematics(model, angles = {}) {
    const world = new Map();
    if (!model.rootLink) return world;
    world.set(model.rootLink, { pos: [0, 0, 0], rot: identity3() });
    const queue = [model.rootLink];
    const visited = new Set(queue);
    while (queue.length) {
        const parentName = queue.shift();
        const ppose = world.get(parentName);
        const childJoints = model.childrenByLink.get(parentName) || [];
        for (const j of childJoints) {
            if (!j.child) continue;
            const originRot = rpyToMat(j.origin.rpy);
            let childRot = mulMat(ppose.rot, originRot);
            let childPos = add(ppose.pos, mulVec(ppose.rot, j.origin.xyz));
            const q = Number.isFinite(angles[j.name]) ? angles[j.name] : 0;
            if (REVOLUTE.has(j.type)) {
                childRot = mulMat(childRot, rotAxisAngle(j.axis, q));
            } else if (j.type === 'prismatic') {
                childPos = add(childPos, mulVec(childRot, scale(j.axis, q)));
            }
            world.set(j.child, { pos: childPos, rot: childRot });
            if (!visited.has(j.child)) {
                visited.add(j.child);
                queue.push(j.child);
            }
        }
    }
    return world;
}

/** Lowest world-z point of each collision geometry of a link (pose from FK). */
function lowestPointOfLink(model, linkName, world) {
    const link = model.links.get(linkName);
    const pose = world.get(linkName);
    if (!link || !pose) return null;
    let best = null;
    for (const c of link.collisions || []) {
        const g = c.geometry;
        const center = transformPoint(pose, c.origin.xyz);
        const rot = mulMat(pose.rot, rpyToMat(c.origin.rpy));
        let lowestZ = null;
        if (g.type === 'sphere') {
            lowestZ = center[2] - g.radius;
        } else if (g.type === 'box') {
            const hx = g.size[0] / 2, hy = g.size[1] / 2, hz = g.size[2] / 2;
            let mz = Infinity;
            for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) {
                const p = add(center, mulVec(rot, [sx * hx, sy * hy, sz * hz]));
                if (p[2] < mz) mz = p[2];
            }
            lowestZ = mz;
        } else if (g.type === 'cylinder' || g.type === 'capsule') {
            const axisWorld = mulVec(rot, [0, 0, 1]);
            const az = Math.max(-1, Math.min(1, axisWorld[2]));
            const halfLen = (g.length || 0) / 2;
            const zExt = Math.abs(az) * halfLen + g.radius * Math.sqrt(Math.max(0, 1 - az * az));
            lowestZ = center[2] - zExt;
        } else {
            continue;
        }
        if (!best || lowestZ < best.z) {
            best = {
                z: lowestZ,
                center: [center[0], center[1], center[2]],
                point: [center[0], center[1], lowestZ],
                geometry: g.type
            };
        }
    }
    if (!best) {
        best = {
            z: pose.pos[2],
            center: pose.pos.slice(),
            point: pose.pos.slice(),
            geometry: 'link-origin'
        };
    }
    return best;
}

/**
 * Foot contacts in base frame (root at origin, identity orientation).
 * @returns {Array<{name, linkPoint:[x,y,z], rel:[x,y,z], clearance:number}>}
 */
export function computeFootContacts(model, angles = {}, footLinks = null) {
    const world = forwardKinematics(model, angles);
    const links = footLinks || findFootLinks(model);
    const out = [];
    for (const name of links) {
        const lp = lowestPointOfLink(model, name, world);
        if (!lp) continue;
        out.push({
            name,
            linkPoint: lp.point,
            center: lp.center,
            rel: lp.point.slice(),
            clearance: -lp.point[2],
            geometry: lp.geometry
        });
    }
    return out;
}

/** Standing height: lowest foot contact distance below the base origin. */
export function computeStandHeight(model, angles = {}, footLinks = null) {
    const contacts = computeFootContacts(model, angles, footLinks);
    if (!contacts.length) return 0;
    return Math.min(...contacts.map(c => -c.rel[2]));
}

function collectChainActiveJoints(leg) {
    return (leg.joints || []).filter(j => REVOLUTE.has(j.type) || j.type === 'prismatic');
}

function zeroOtherJoints(model, leg) {
    const angles = {};
    for (const j of model.joints) {
        if (j.type === 'revolute' || j.type === 'continuous' || j.type === 'prismatic') {
            angles[j.name] = 0;
        }
    }
    for (const j of leg.joints || []) angles[j.name] = 0;
    return angles;
}

/**
 * Identify the sagittal-plane joints of a leg: last two revolute joints in the
 * chain are treated as hip-pitch (q1) and knee (q2); earlier revolute joints
 * (e.g. HipX roll) stay at 0 during IK.
 */
function planarJoints(leg) {
    const rev = collectChainActiveJoints(leg).filter(j => REVOLUTE.has(j.type));
    if (rev.length < 2) return null;
    const pitch = rev.find(j => groupOf(j.name) === GROUP_HIP_PITCH);
    const knee = rev.find(j => groupOf(j.name) === GROUP_KNEE);
    if (pitch && knee && rev.indexOf(pitch) < rev.indexOf(knee)) {
        return {
            lateral: rev.filter(j => j !== pitch && j !== knee),
            q1Joint: pitch,
            q2Joint: knee
        };
    }
    return {
        lateral: rev.slice(0, rev.length - 2),
        q1Joint: rev[rev.length - 2],
        q2Joint: rev[rev.length - 1]
    };
}

/**
 * Measure planar link lengths + foot radius for a leg at zero pose.
 */
export function measureLegGeometry(model, leg) {
    const planar = planarJoints(leg);
    if (!planar) return null;
    const zero = zeroOtherJoints(model, leg);
    const world = forwardKinematics(model, zero);
    const hipPose = world.get(planar.q1Joint.child);
    const kneePose = world.get(planar.q2Joint.child);
    const footPose = world.get(leg.foot);
    if (!hipPose || !kneePose || !footPose) return null;
    const hipPos = hipPose.pos;
    const kneePos = kneePose.pos;
    const anklePos = footPose.pos;
    const L1 = norm(sub(kneePos, hipPos));
    const L2 = norm(sub(anklePos, kneePos));
    const rf = contactRadius(model.links.get(leg.foot));
    const straightDown = Math.abs(kneePos[0] - hipPos[0]) < 1e-3 &&
        Math.abs(anklePos[0] - hipPos[0]) < 1e-3 &&
        kneePos[2] < hipPos[2] && anklePos[2] < kneePos[2];
    let lateralOffset = 0;
    for (const lat of planar.lateral) {
        const latChild = world.get(lat.child);
        if (latChild) lateralOffset = Math.max(lateralOffset, norm(sub(hipPos, latChild.pos)));
    }
    return {
        foot: leg.foot,
        lateralJoints: planar.lateral.map(j => j.name),
        q1Joint: planar.q1Joint,
        q2Joint: planar.q2Joint,
        hipPos,
        lateralOffset,
        L1,
        L2,
        footRadius: rf,
        straightDown,
        idealReach: L1 + L2 + rf
    };
}

export function allLegGeometries(model) {
    const legs = legGroups(model);
    return legs.map(leg => ({ leg, geom: measureLegGeometry(model, leg) }));
}

function clampToLimits(joint, value, allowOverLimit) {
    if (allowOverLimit || !joint.limits) return value;
    const lo = Number.isFinite(joint.limits.lower) ? joint.limits.lower : -Infinity;
    const hi = Number.isFinite(joint.limits.upper) ? joint.limits.upper : Infinity;
    return Math.max(lo, Math.min(hi, value));
}

/**
 * Solve one leg so its foot contact point reaches targetRelBase = {x, z}
 * (base frame, root at origin). Returns joint values for q1/q2 plus diagnostics.
 */
export function solveLegIK(model, leg, targetRelBase, options = {}) {
    const geom = options.geometry || measureLegGeometry(model, leg);
    if (!geom) throw new Error(`Leg ${leg.foot} has no planar 2R joints`);
    const { q1Joint, q2Joint, L1, L2, footRadius: rf, hipPos, straightDown } = geom;
    const baseAngles = zeroOtherJoints(model, leg);
    const targetX = targetRelBase.x - hipPos[0];
    const targetZ = targetRelBase.z - hipPos[2];

    const evalContact = (q1, q2) => {
        const angles = { ...baseAngles, [q1Joint.name]: q1, [q2Joint.name]: q2 };
        const world = forwardKinematics(model, angles);
        const lp = lowestPointOfLink(model, leg.foot, world);
        return { x: lp.point[0] - hipPos[0], z: lp.point[2] - hipPos[2] };
    };

    let method = 'analytic';
    let q1 = 0;
    let q2 = 1.5;

    if (straightDown && Math.abs(footRadius(model, [leg.foot]) - rf) < 1e-9) {
        // Analytic sagittal 2R (Lite3 / Go1 style: straight down at q=0)
        const zAnkle = targetZ + rf;
        const d2 = targetX * targetX + zAnkle * zAnkle;
        const d = Math.sqrt(d2);
        const cosQ2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2);
        if (Math.abs(cosQ2) <= 1 + 1e-9) {
            const c2 = Math.max(-1, Math.min(1, cosQ2));
            q2 = Math.acos(c2);
            const theta = Math.atan2(targetX, -zAnkle);
            const alpha = Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
            q1 = theta - alpha;
        } else {
            method = 'numeric';
        }
    } else {
        method = 'numeric';
    }

    const residualOf = (a, b) => {
        const c = evalContact(a, b);
        return Math.hypot(c.x - targetX, c.z - targetZ);
    };

    if (method === 'analytic' && residualOf(q1, q2) > 1e-4) {
        method = 'numeric';
    }

    if (method === 'numeric') {
        // Damped least squares on (q1, q2) from a neutral seed
        q1 = 0;
        q2 = Math.max(0.5, Math.min(2.5, (q2Joint.limits?.lower ?? 0) + 0.5));
        const eps = 1e-5;
        for (let it = 0; it < 80; it++) {
            const c = evalContact(q1, q2);
            const ex = c.x - targetX;
            const ez = c.z - targetZ;
            if (Math.hypot(ex, ez) < 1e-7) break;
            const c1 = evalContact(q1 + eps, q2);
            const c2 = evalContact(q1, q2 + eps);
            const j11 = (c1.x - c.x) / eps, j21 = (c1.z - c.z) / eps;
            const j12 = (c2.x - c.x) / eps, j22 = (c2.z - c.z) / eps;
            const H11 = j11 * j11 + j21 * j21 + 1e-4;
            const H12 = j11 * j12 + j21 * j22;
            const H22 = j12 * j12 + j22 * j22 + 1e-4;
            const g1 = j11 * ex + j21 * ez;
            const g2 = j12 * ex + j22 * ez;
            const det = H11 * H22 - H12 * H12;
            if (Math.abs(det) < 1e-18) break;
            const dq1 = -(H22 * g1 - H12 * g2) / det;
            const dq2 = -(-H12 * g1 + H11 * g2) / det;
            q1 = clampToLimits(q1Joint, q1 + dq1, true);
            q2 = clampToLimits(q2Joint, q2 + dq2, true);
        }
    }

    const residual = residualOf(q1, q2);
    const c = evalContact(q1, q2);
    const within = (joint, v) => {
        if (!joint.limits) return true;
        const lo = Number.isFinite(joint.limits.lower) ? joint.limits.lower : -Infinity;
        const hi = Number.isFinite(joint.limits.upper) ? joint.limits.upper : Infinity;
        const margin = 1e-6;
        return v >= lo - margin && v <= hi + margin;
    };
    return {
        foot: leg.foot,
        values: { [q1Joint.name]: q1, [q2Joint.name]: q2 },
        jointNames: [q1Joint.name, q2Joint.name],
        q1,
        q2,
        residual,
        method,
        contactX: c.x + hipPos[0],
        contactZ: c.z + hipPos[2],
        withinLimits: within(q1Joint, q1) && within(q2Joint, q2),
        limits: {
            q1: q1Joint.limits,
            q2: q2Joint.limits
        },
        geometry: geom
    };
}

/**
 * Solve all legs for a target body height.
 *
 * @param {object} model parsed URDF model
 * @param {object} params
 *   - height: body height above ground plane (root / HipY height) [m]
 *   - xf: foot horizontal offset relative to hip joint origin [m] (default 0)
 *   - legGroundHeights: {footLinkName: height} (e.g. front legs on a step) [m]
 *   - perLegX: {footLinkName: xf} optional per-leg horizontal offset
 *   - pose: base pose to keep non-leg joints (lateral joints forced to 0)
 */
export function solveStandPose(model, params = {}) {
    const { height, xf = 0, legGroundHeights = {}, perLegX = {}, pose = {} } = params;
    if (!Number.isFinite(height) || height <= 0) {
        throw new Error('目标机身高度必须是正数');
    }
    const groups = legGroups(model);
    const resultPose = { ...pose };
    const legs = [];
    for (const leg of groups) {
        const geom = measureLegGeometry(model, leg);
        if (!geom) continue;
        for (const name of geom.lateralJoints) resultPose[name] = 0;
        const ground = legGroundHeights[leg.foot] ?? 0;
        const targetX = geom.hipPos[0] + (perLegX[leg.foot] ?? xf);
        const targetZ = -(height - ground);
        const sol = solveLegIK(model, leg, { x: targetX, z: targetZ }, { geometry: geom });
        Object.assign(resultPose, sol.values);
        legs.push({
            foot: leg.foot,
            jointNames: sol.jointNames,
            q1: sol.q1,
            q2: sol.q2,
            residual: sol.residual,
            method: sol.method,
            withinLimits: sol.withinLimits,
            limits: sol.limits,
            contactX: sol.contactX,
            contactZ: sol.contactZ,
            ground,
            L1: geom.L1,
            L2: geom.L2,
            footRadius: geom.footRadius
        });
    }
    return {
        pose: resultPose,
        legs,
        height,
        allWithinLimits: legs.every(l => l.withinLimits),
        maxResidual: legs.reduce((m, l) => Math.max(m, l.residual), 0)
    };
}

/** Achievable standing-height range at xf=0 using URDF joint limits. */
export function reachableHeightRange(model, xf = 0) {
    const groups = legGroups(model);
    let minH = Infinity;
    let maxH = -Infinity;
    let ideal = 0;
    for (const leg of groups) {
        const geom = measureLegGeometry(model, leg);
        if (!geom) continue;
        ideal = geom.idealReach;
        const { q1Joint, q2Joint } = geom;
        const q1Lo = q1Joint.limits?.lower ?? -Math.PI;
        const q1Hi = q1Joint.limits?.upper ?? Math.PI;
        const q2Lo = q2Joint.limits?.lower ?? 0;
        const q2Hi = q2Joint.limits?.upper ?? Math.PI;
        // Sweep joint space; compute contact height relative to hip
        const baseAngles = zeroOtherJoints(model, leg);
        let legMin = Infinity, legMax = -Infinity;
        const N = 60;
        for (let i = 0; i <= N; i++) {
            const q1 = q1Lo + (q1Hi - q1Lo) * i / N;
            for (let j = 0; j <= N; j++) {
                const q2 = q2Lo + (q2Hi - q2Lo) * j / N;
                const angles = { ...baseAngles, [q1Joint.name]: q1, [q2Joint.name]: q2 };
                const world = forwardKinematics(model, angles);
                const lp = lowestPointOfLink(model, leg.foot, world);
                const xRel = lp.point[0] - geom.hipPos[0];
                if (Math.abs(xRel) > 0.05) continue; // standing requires foot roughly under the hip
                const h = -lp.point[2];
                if (h < legMin) legMin = h;
                if (h > legMax) legMax = h;
            }
        }
        if (legMin < minH) minH = legMin;
        if (legMax > maxH) maxH = legMax;
    }
    return { min: minH, max: maxH, idealReach: ideal, xf };
}

/** Soft joint limits as computed by lite3_robot.py (m ± 0.5*r*soft_dof_pos_limit). */
export function softJointLimits(model, softFactor = 0.9) {
    const out = {};
    for (const j of model.joints) {
        if (!REVOLUTE.has(j.type)) continue;
        if (!j.limits || !Number.isFinite(j.limits.lower) || !Number.isFinite(j.limits.upper)) continue;
        const m = (j.limits.lower + j.limits.upper) / 2;
        const half = (j.limits.upper - j.limits.lower) / 2 * softFactor;
        out[j.name] = { lower: m - half, upper: m + half, hardLower: j.limits.lower, hardUpper: j.limits.upper };
    }
    return out;
}

/**
 * Joint-side limits declared in the URDF (<limit effort=.. velocity=..>),
 * grouped the same way as inertia.js (髋滚转 / 髋俯仰 / 膝 / 轮).
 * effort  -> peak torque available at that joint group [N·m]
 * velocity -> max joint angular/linear velocity [rad/s or m/s]
 * Within a group the most conservative value is kept (min).
 */
export function urdfGroupLimits(model) {
    const out = {};
    if (!model) return out;
    for (const j of model.joints) {
        if (!j.limits) continue;
        if (!['revolute', 'continuous', 'prismatic'].includes(j.type)) continue;
        const g = groupOf(j.name);
        if (!g) continue;
        const effort = Number.isFinite(j.limits.effort) && j.limits.effort > 0 ? j.limits.effort : null;
        const velocity = Number.isFinite(j.limits.velocity) && j.limits.velocity > 0 ? j.limits.velocity : null;
        if (!out[g]) out[g] = { effort: null, velocity: null, joints: 0 };
        if (effort !== null) out[g].effort = out[g].effort === null ? effort : Math.min(out[g].effort, effort);
        if (velocity !== null) out[g].velocity = out[g].velocity === null ? velocity : Math.min(out[g].velocity, velocity);
        out[g].joints++;
    }
    return out;
}
