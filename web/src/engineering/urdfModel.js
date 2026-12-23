/**
 * URDF model extraction for engineering calculations.
 *
 * Produces plain JS objects (no Three.js dependency) so the same code can be
 * used from the browser panel and from Node unit tests.
 */

function num(value, fallback = 0) {
    if (value === null || value === undefined || value === '') return fallback;
    const v = parseFloat(value);
    return Number.isFinite(v) ? v : fallback;
}

function parseVec3(text, fallback = [0, 0, 0]) {
    if (!text) return fallback.slice();
    const parts = String(text).trim().split(/\s+/).map(Number);
    if (parts.length !== 3 || parts.some(v => !Number.isFinite(v))) return fallback.slice();
    return parts;
}

function parseOrigin(el) {
    const originEl = el?.querySelector ? el.querySelector('origin') : null;
    const xyzAttr = originEl?.getAttribute('xyz');
    const hasOrigin = originEl !== null && originEl !== undefined;
    return {
        xyz: parseVec3(xyzAttr, [0, 0, 0]),
        rpy: parseVec3(originEl?.getAttribute('rpy'), [0, 0, 0]),
        hasOrigin,
        hasXYZ: Boolean(xyzAttr)
    };
}

function parseGeometry(geomEl) {
    if (!geomEl) return null;
    const box = geomEl.querySelector('box');
    if (box) return { type: 'box', size: parseVec3(box.getAttribute('size'), [1, 1, 1]) };
    const sphere = geomEl.querySelector('sphere');
    if (sphere) return { type: 'sphere', radius: num(sphere.getAttribute('radius')) };
    const cylinder = geomEl.querySelector('cylinder');
    if (cylinder) {
        return {
            type: 'cylinder',
            radius: num(cylinder.getAttribute('radius')),
            length: num(cylinder.getAttribute('length'))
        };
    }
    const capsule = geomEl.querySelector('capsule');
    if (capsule) {
        return {
            type: 'capsule',
            radius: num(capsule.getAttribute('radius')),
            length: num(capsule.getAttribute('length'))
        };
    }
    const mesh = geomEl.querySelector('mesh');
    if (mesh) return { type: 'mesh', filename: mesh.getAttribute('filename') || '' };
    return null;
}

function parseInertial(linkEl) {
    let ine = null;
    for (const child of Array.from(linkEl.children || [])) {
        if (child.tagName === 'inertial') { ine = child; break; }
    }
    if (!ine) return { mass: 0, com: [0, 0, 0], inertia: [0, 0, 0, 0, 0, 0, 0, 0, 0] };
    const origin = parseOrigin(ine);
    const massEl = ine.querySelector('mass');
    const mass = massEl ? num(massEl.getAttribute('value')) : 0;
    const it = ine.querySelector('inertia');
    const g = (k) => (it ? num(it.getAttribute(k)) : 0);
    return {
        mass,
        com: origin.xyz.slice(),
        comRpy: origin.rpy.slice(),
        inertia: [
            g('ixx'), g('ixy'), g('ixz'),
            g('ixy'), g('iyy'), g('iyz'),
            g('ixz'), g('iyz'), g('izz')
        ]
    };
}

function parseLink(linkEl) {
    const name = linkEl.getAttribute('name');
    const inertial = parseInertial(linkEl);
    const collisions = [];
    const visuals = [];
    for (const child of Array.from(linkEl.children || [])) {
        if (child.tagName === 'collision') {
            const origin = parseOrigin(child);
            const geometry = parseGeometry(child.querySelector('geometry') || child);
            if (geometry) collisions.push({ origin: { xyz: origin.xyz, rpy: origin.rpy }, geometry });
        } else if (child.tagName === 'visual') {
            const origin = parseOrigin(child);
            const geometry = parseGeometry(child.querySelector('geometry') || child);
            if (geometry) visuals.push({ origin: { xyz: origin.xyz, rpy: origin.rpy }, geometry });
        }
    }
    return { name, inertial, collisions, visuals };
}

function parseJoint(jointEl) {
    const name = jointEl.getAttribute('name');
    const type = jointEl.getAttribute('type');
    const parentEl = jointEl.querySelector('parent');
    const childEl = jointEl.querySelector('child');
    const origin = parseOrigin(jointEl);
    const axisEl = jointEl.querySelector('axis');
    const axis = axisEl ? parseVec3(axisEl.getAttribute('xyz'), [1, 0, 0]) : [1, 0, 0];
    const limitEl = jointEl.querySelector('limit');
    const limits = limitEl ? {
        lower: limitEl.hasAttribute('lower') ? num(limitEl.getAttribute('lower')) : null,
        upper: limitEl.hasAttribute('upper') ? num(limitEl.getAttribute('upper')) : null,
        effort: limitEl.hasAttribute('effort') ? num(limitEl.getAttribute('effort')) : null,
        velocity: limitEl.hasAttribute('velocity') ? num(limitEl.getAttribute('velocity')) : null
    } : null;
    return {
        name,
        type,
        parent: parentEl ? parentEl.getAttribute('link') : null,
        child: childEl ? childEl.getAttribute('link') : null,
        origin: { xyz: origin.xyz, rpy: origin.rpy },
        axis,
        limits
    };
}

/**
 * Parse URDF XML text into a plain model.
 * @param {string} xmlText
 */
export function parseUrdf(xmlText) {
    const parser = new DOMParser();
    const doc = parser.parseFromString(xmlText, 'text/xml');
    const robotEl = doc.querySelector('robot') || doc.documentElement;
    if (!robotEl) throw new Error('URDF 解析失败：找不到 <robot> 根节点');

    const model = {
        name: robotEl.getAttribute('name') || 'robot',
        links: new Map(),
        joints: [],
        jointsByName: new Map(),
        childrenByLink: new Map(),
        rootLink: null,
        xmlText
    };

    for (const linkEl of Array.from(robotEl.children || [])) {
        if (linkEl.tagName !== 'link') continue;
        const link = parseLink(linkEl);
        if (link.name) model.links.set(link.name, link);
    }
    for (const jointEl of Array.from(robotEl.children || [])) {
        if (jointEl.tagName !== 'joint') continue;
        const joint = parseJoint(jointEl);
        if (!joint.name) continue;
        model.joints.push(joint);
        model.jointsByName.set(joint.name, joint);
        if (joint.parent) {
            if (!model.childrenByLink.has(joint.parent)) model.childrenByLink.set(joint.parent, []);
            model.childrenByLink.get(joint.parent).push(joint);
        }
    }
    const childLinks = new Set(model.joints.map(j => j.child));
    model.rootLink = Array.from(model.links.keys()).find(name => !childLinks.has(name)) || null;
    return model;
}

export function drivenJoints(model) {
    return model.joints.filter(j => j.type === 'revolute' || j.type === 'continuous');
}

export function scalarJoints(model) {
    return model.joints.filter(j => ['revolute', 'continuous', 'prismatic'].includes(j.type));
}

/** Joint names in URDF order. */
export function jointNames(model) {
    return model.joints.map(j => j.name);
}

/** Find the chain of joints from root to a given link (inclusive, ordered). */
export function chainToLink(model, linkName) {
    const chain = [];
    const byChild = new Map();
    for (const j of model.joints) {
        if (j.child) byChild.set(j.child, j);
    }
    let cur = linkName;
    let guard = 0;
    while (byChild.has(cur) && guard++ < 1000) {
        const j = byChild.get(cur);
        chain.unshift(j);
        cur = j.parent;
    }
    return { rootLink: cur, joints: chain };
}

/**
 * Foot / contact links following the same priority as the old PyQt height
 * calculator: foot > toe > wheel > calf/shank.
 */
export function findFootLinks(model) {
    const names = Array.from(model.links.keys());
    const priorities = [
        n => n.toLowerCase().includes('foot'),
        n => n.toLowerCase().includes('toe'),
        n => n.toLowerCase().includes('wheel'),
        n => ['calf', 'shank'].some(k => n.toLowerCase().includes(k))
    ];
    for (const pred of priorities) {
        const hits = names.filter(pred);
        if (hits.length) return hits;
    }
    return [];
}

/** Contact radius of a link (sphere radius / largest primitive radius). */
export function contactRadius(link) {
    if (!link || !link.collisions?.length) return 0;
    let best = 0;
    for (const c of link.collisions) {
        const g = c.geometry;
        if (g.type === 'sphere') best = Math.max(best, g.radius || 0);
        else if (g.type === 'cylinder' || g.type === 'capsule') best = Math.max(best, g.radius || 0);
    }
    return best;
}

/** Foot radius across all foot links (max), matching old get_foot_radius(). */
export function footRadius(model, footLinks = null) {
    const links = footLinks || findFootLinks(model);
    let best = 0;
    for (const name of links) best = Math.max(best, contactRadius(model.links.get(name)));
    return best;
}

/** Count non-fixed joints. */
export function dofCount(model) {
    return model.joints.filter(j => ['revolute', 'continuous', 'prismatic'].includes(j.type)).length;
}

/** All-links total mass (from URDF inertials). */
export function totalMass(model) {
    let m = 0;
    for (const link of model.links.values()) m += link.inertial?.mass || 0;
    return m;
}

/**
 * Parse a feet-foot/leg grouping: group driven joints by leg based on
 * shared parent chain. Returns legs with ordered joint names.
 */
export function legGroups(model) {
    const footLinks = findFootLinks(model);
    const legs = [];
    for (const foot of footLinks) {
        const { joints } = chainToLink(model, foot);
        const active = joints.filter(j => ['revolute', 'continuous', 'prismatic'].includes(j.type));
        legs.push({ foot, joints: active, allJoints: joints });
    }
    return legs;
}

/** True if the URDF contains wheel joints or wheel links (wheeled robots). */
export function hasWheel(model) {
    if (!model) return false;
    const wheelRe = /wheel|tire|tyre/i;
    for (const j of model.joints) {
        if (wheelRe.test(j.name || '')) return true;
    }
    for (const name of model.links.keys()) {
        if (wheelRe.test(name)) return true;
    }
    return false;
}
