/**
 * Load inertia J_load of each driven joint, ported from src/urdf_inertia.py.
 *
 * J_load = Σ_i [ m_i · d⊥_i² + uᵀ (R_i I_i R_iᵀ) u ]
 * where the sum runs over all links distal to the joint (child + descendants),
 * projected onto the joint axis at the given standing pose.
 */
import {
    add, sub, dot, norm, normalize, identity3, mulMat, mulVec, rpyToMat,
    rotAxisAngle, transpose
} from './math3.js';

export const GROUP_HIP_ROLL = '髋滚转';
export const GROUP_HIP_PITCH = '髋俯仰';
export const GROUP_KNEE = '膝';
export const GROUP_WHEEL = '轮';

const GROUP_KEYWORDS = [
    [['wheel', 'foot', 'tire', 'tyre'], GROUP_WHEEL],
    [['knee', 'calf', 'shank', 'lower_leg', 'lowerleg'], GROUP_KNEE],
    [['thigh', 'hip_pitch', 'hippitch', 'hip_y', 'hipy', 'hfe', 'pitch'], GROUP_HIP_PITCH],
    [['hip_roll', 'hiproll', 'hip_x', 'hipx', 'haa', 'roll', 'abduction', 'abduct'], GROUP_HIP_ROLL]
];

export function groupOf(jointName) {
    const n = String(jointName).toLowerCase();
    for (const [keys, group] of GROUP_KEYWORDS) {
        for (const k of keys) {
            if (n.includes(k)) return group;
        }
    }
    return null;
}

/** Map joint names to the four tuning groups; falls back to per-leg order. */
export function classifyJoints(jointNames, nLegs = 4) {
    const names = Array.from(jointNames);
    const out = {};
    let recognized = 0;
    for (const n of names) {
        const g = groupOf(n);
        if (g) {
            out[n] = g;
            recognized++;
        }
    }
    if (names.length && recognized === names.length) return out;
    if (names.length && names.length % nLegs === 0) {
        const perLeg = names.length / nLegs;
        const order = [GROUP_HIP_ROLL, GROUP_HIP_PITCH, GROUP_KNEE, GROUP_WHEEL];
        if (perLeg <= order.length) {
            const fallback = {};
            names.forEach((n, i) => { fallback[n] = order[i % perLeg]; });
            return fallback;
        }
    }
    return out;
}

function distalLinks(model, joint) {
    const out = [];
    const stack = [joint.child];
    const seen = new Set();
    let guard = 0;
    while (stack.length && guard++ < 10000) {
        const cur = stack.pop();
        if (!cur || seen.has(cur)) continue;
        seen.add(cur);
        out.push(cur);
        for (const j of model.childrenByLink.get(cur) || []) stack.push(j.child);
    }
    return out;
}

/**
 * World forward kinematics for inertia computation (matches urdf_inertia.py).
 * Returns Map<linkName, {pos, rot}>; angles in rad.
 */
export function fkWorld(model, angles = {}) {
    const world = new Map();
    if (!model.rootLink) return world;
    world.set(model.rootLink, { pos: [0, 0, 0], rot: identity3() });
    const stack = [model.rootLink];
    while (stack.length) {
        const cur = stack.pop();
        const ppose = world.get(cur);
        for (const j of model.childrenByLink.get(cur) || []) {
            const pR = ppose.rot;
            const cR0 = mulMat(pR, rpyToMat(j.origin.rpy));
            const cpos = add(ppose.pos, mulVec(pR, j.origin.xyz));
            let cR = cR0;
            if (j.type === 'revolute' || j.type === 'continuous') {
                const q = Number.isFinite(angles[j.name]) ? angles[j.name] : 0;
                cR = mulMat(cR0, rotAxisAngle(j.axis, q));
            }
            if (j.child) {
                world.set(j.child, { pos: cpos, rot: cR });
                stack.push(j.child);
            }
        }
    }
    return world;
}

export function jointLoadInertia(model, joint, world, standAngles = null) {
    const w = world || fkWorld(model, standAngles || {});
    const parentPose = w.get(joint.parent);
    if (!parentPose) return 0;
    const jorg = add(parentPose.pos, mulVec(parentPose.rot, joint.origin.xyz));
    const axisW = mulVec(mulMat(parentPose.rot, rpyToMat(joint.origin.rpy)), joint.axis);
    if (norm(axisW) < 1e-12) return 0;
    const u = normalize(axisW);
    let total = 0;
    for (const name of distalLinks(model, joint)) {
        const link = model.links.get(name);
        if (!link || !link.inertial || !(link.inertial.mass > 0)) continue;
        const lpose = w.get(name);
        if (!lpose) continue;
        const comW = add(lpose.pos, mulVec(lpose.rot, link.inertial.com));
        const r = sub(comW, jorg);
        const dPerp2 = dot(r, r) - dot(r, u) ** 2;
        const Rw = mulMat(mulMat(lpose.rot, link.inertial.inertia), transpose(lpose.rot));
        const uIu = dot(u, mulVec(Rw, u));
        total += link.inertial.mass * dPerp2 + uIu;
    }
    return total;
}

/**
 * @returns {Object<string, {group:string, J_load:number}>}
 */
export function jointLoadInertias(model, jointGroups = null, standAngles = null, nLegs = 4) {
    const driven = model.joints.filter(j => j.type === 'revolute' || j.type === 'continuous');
    const groups = jointGroups || classifyJoints(driven.map(j => j.name), nLegs);
    const world = fkWorld(model, standAngles || {});
    const out = {};
    for (const j of driven) {
        out[j.name] = {
            group: groups[j.name] || '',
            J_load: jointLoadInertia(model, j, world)
        };
    }
    return out;
}

export function meanByGroup(perJoint) {
    const acc = {};
    for (const v of Object.values(perJoint)) {
        const g = v.group || '';
        if (!g) continue;
        if (!acc[g]) acc[g] = [];
        acc[g].push(v.J_load);
    }
    const out = {};
    for (const [g, vals] of Object.entries(acc)) {
        if (vals.length) out[g] = vals.reduce((a, b) => a + b, 0) / vals.length;
    }
    return out;
}

/**
 * Guess a cruise/standing pose for J_load (same heuristic as urdf_inertia.py).
 * @param {Object<string,string>} groups jointName -> group
 * @param {object} robot RobotSpec-like {l2, l3, cruise_h, r_wheel}
 */
export function guessStandAngles(groups, robot = {}) {
    const l2 = robot.l2 || 0;
    const l3 = robot.l3 || 0;
    const cruiseH = robot.cruise_h || robot.cruiseH || 0;
    const rWheel = robot.r_wheel || robot.rWheel || 0;
    let hipPitch = 30 * Math.PI / 180;
    let knee = -60 * Math.PI / 180;
    if (l2 > 0 && l3 > 0 && cruiseH > 0) {
        const L = Math.max(1e-3, cruiseH - rWheel);
        if (l2 + l3 > L) {
            const a = Math.sqrt(Math.max(0, l2 * l2 - (L / 2) ** 2));
            hipPitch = Math.atan2(a, L / 2);
            knee = -2 * hipPitch;
        }
    }
    const out = {};
    for (const [jname, g] of Object.entries(groups)) {
        if (g === GROUP_HIP_PITCH) out[jname] = hipPitch;
        else if (g === GROUP_KNEE) out[jname] = knee;
        else out[jname] = 0;
    }
    return out;
}

/**
 * Convenience: compute per-group J_load from a parsed URDF model.
 * @param {object} model parseUrdf() result
 * @param {object} options { standAngles, robot, jointGroups, nLegs }
 */
export function perGroupLoadInertia(model, options = {}) {
    const driven = model.joints.filter(j => j.type === 'revolute' || j.type === 'continuous');
    const groups = options.jointGroups || classifyJoints(driven.map(j => j.name), options.nLegs ?? 4);
    const stand = options.standAngles || guessStandAngles(groups, options.robot || {});
    const perJoint = jointLoadInertias(model, groups, stand, options.nLegs ?? 4);
    return {
        groups,
        standAngles: stand,
        perJoint,
        perGroup: meanByGroup(perJoint)
    };
}
