/**
 * Minimal 3D math helpers (row-major 3x3 matrices + vec3 arrays).
 * No dependencies so the engineering core can be unit-tested in Node.
 */

export const DEG2RAD = Math.PI / 180;

export function add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
export function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
export function scale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
export function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
export function cross(a, b) {
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0]
    ];
}
export function norm(a) { return Math.sqrt(dot(a, a)); }
export function normalize(a) {
    const n = norm(a);
    return n > 1e-12 ? scale(a, 1 / n) : [0, 0, 0];
}

export function identity3() {
    return [1, 0, 0, 0, 1, 0, 0, 0, 1];
}

/** Matrix-vector product (row-major 3x3). */
export function mulVec(m, v) {
    return [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2]
    ];
}

/** Matrix-matrix product (row-major 3x3). */
export function mulMat(a, b) {
    const out = new Array(9);
    for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
            out[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
        }
    }
    return out;
}

export function transpose(m) {
    return [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];
}

/** Rotation matrix about a (not necessarily unit) axis by angle. */
export function rotAxisAngle(axis, angle) {
    const [ax, ay, az] = normalize(axis);
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    const t = 1 - c;
    return [
        t * ax * ax + c, t * ax * ay - s * az, t * ax * az + s * ay,
        t * ax * ay + s * az, t * ay * ay + c, t * ay * az - s * ax,
        t * ax * az - s * ay, t * ay * az + s * ax, t * az * az + c
    ];
}

/** URDF rpy (roll about x, pitch about y, yaw about z; R = Rz*Ry*Rx). */
export function rpyToMat(rpy) {
    const [r, p, y] = rpy || [0, 0, 0];
    const cr = Math.cos(r), sr = Math.sin(r);
    const cp = Math.cos(p), sp = Math.sin(p);
    const cy = Math.cos(y), sy = Math.sin(y);
    const Rz = [cy, -sy, 0, sy, cy, 0, 0, 0, 1];
    const Ry = [cp, 0, sp, 0, 1, 0, -sp, 0, cp];
    const Rx = [1, 0, 0, 0, cr, -sr, 0, sr, cr];
    return mulMat(mulMat(Rz, Ry), Rx);
}

/** Transform a point by a pose {pos, rot}. */
export function transformPoint(pose, p) {
    return add(pose.pos, mulVec(pose.rot, p));
}

export function matVec3(m) {
    // Convert flat 3x3 to nested array (useful for tests / debugging)
    return [
        [m[0], m[1], m[2]],
        [m[3], m[4], m[5]],
        [m[6], m[7], m[8]]
    ];
}
