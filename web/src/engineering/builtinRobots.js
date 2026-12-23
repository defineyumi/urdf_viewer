/**
 * Built-in robot loading through the Vite dev/preview middleware that serves
 * ../robots (see vite.config.js). Files are fetched and registered as File
 * objects in FileHandler.fileMap so the existing URDF pipeline works unchanged.
 */
import manifest from '../../builtin-robots.json';

export const BUILTIN_ROBOTS = manifest;

export function cleanPath(p) {
    return String(p || '').replace(/\\/g, '/').split('/').reduce((acc, el) => {
        if (!el || el === '.') return acc;
        if (el === '..') { acc.pop(); return acc; }
        acc.push(el);
        return acc;
    }, []).join('/');
}

function dirOf(p) {
    const i = p.lastIndexOf('/');
    return i >= 0 ? p.slice(0, i + 1) : '';
}

function baseName(p) {
    return p.slice(p.lastIndexOf('/') + 1);
}

export function collectMeshPaths(urdfText, urdfPath) {
    const urdfDir = dirOf(urdfPath);
    const out = new Set();
    const re = /<mesh\b[^>]*\bfilename\s*=\s*"([^"]+)"/g;
    let m;
    while ((m = re.exec(urdfText))) {
        let fname = m[1].trim();
        if (!fname) continue;
        if (/^[a-zA-Z]+:\/\//.test(fname) && !fname.startsWith('package://')) continue;
        if (fname.startsWith('package://')) {
            const rest = fname.slice('package://'.length);
            const slash = rest.indexOf('/');
            if (slash >= 0) {
                out.add(cleanPath(urdfDir + rest.slice(slash + 1)));
                out.add(cleanPath(rest));
            }
            continue;
        }
        out.add(cleanPath(urdfDir + fname));
    }
    return Array.from(out);
}

/**
 * Fetch a built-in robot (URDF + referenced meshes) into FileHandler and load it.
 * @param {FileHandler} fileHandler
 * @param {{id,label,urdf}} robotInfo
 */
export async function loadBuiltinRobot(fileHandler, robotInfo, { onProgress } = {}) {
    if (!fileHandler) throw new Error('FileHandler 不可用');
    if (!robotInfo?.urdf) throw new Error('未选择内置机器人');
    const urdfPath = cleanPath(robotInfo.urdf);
    const base = `${import.meta.env.BASE_URL || './'}robots/`;
    const meshPaths = new Set();
    onProgress?.(`读取 ${urdfPath}`);
    const urdfRes = await fetch(`${base}${urdfPath}`);
    if (!urdfRes.ok) throw new Error(`无法获取 ${urdfPath}（${urdfRes.status}）。请确认 ../robots 存在且通过 Vite 启动`);
    const urdfText = await urdfRes.text();
    for (const p of collectMeshPaths(urdfText, urdfPath)) meshPaths.add(p);

    fileHandler.fileMap.clear();
    const urdfFile = new File([urdfText], baseName(urdfPath), { type: 'application/xml' });
    fileHandler.fileMap.set(urdfPath, urdfFile);

    let loaded = 0;
    for (const rel of meshPaths) {
        try {
            onProgress?.(`读取网格 ${baseName(rel)} (${++loaded}/${meshPaths.size})`);
            const res = await fetch(`${base}${rel}`);
            if (!res.ok) {
                console.warn(`[builtin] mesh not found: ${rel}`);
                continue;
            }
            const blob = await res.blob();
            const file = new File([blob], baseName(rel));
            fileHandler.fileMap.set(rel, file);
        } catch (err) {
            console.warn(`[builtin] failed to fetch mesh ${rel}`, err);
        }
    }

    const loadable = [{
        file: urdfFile,
        name: urdfFile.name,
        type: 'urdf',
        path: urdfPath,
        category: 'model',
        ext: 'urdf'
    }];
    fileHandler.availableModels = loadable;
    fileHandler.onFilesLoaded?.(loadable);
    await fileHandler.loadFile(urdfFile);
    return { urdfText, urdfPath };
}
