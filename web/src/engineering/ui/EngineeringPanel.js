/**
 * Engineering panel UI (pose/height, PD + RL config, motor sizing, report).
 * Pure DOM + engineering core; integrates with Robot Viewer through
 * PoseController (pose application) and ModelLoader (URDF dragged in by user).
 */
import '../ui/engineering.css';
import {
    defaultPackage, packageFromDict, packageToDict, labelOf, opt, optInt, FIELD_DEFS
} from '../motorSpec.js';
import { parseUrdf, totalMass, findFootLinks, footRadius } from '../urdfModel.js';
import {
    computeFootContacts, computeStandHeight, solveStandPose, allLegGeometries,
    softJointLimits, reachableHeightRange
} from '../kinematics.js';
import { perGroupLoadInertia } from '../inertia.js';
import { runChecks, formatReportMarkdown } from '../checker.js';
import { tune, tuningChecks, trainingSnippet } from '../tuner.js';
import { buildRlConfig, rlSummaryRows } from '../rlConfig.js';
import { sizeMotors, formatSizingMarkdown } from '../sizing.js';
import { getStandingPose } from '../standingPoses.js';

const STORAGE_KEY = 'urdf_viewer_engineering_v1';
const GROUPS = ['髋滚转', '髋俯仰', '膝', '轮'];

const EXTRA_LABELS = {
    f_n_min: '扫参下限 f_n (Hz)',
    f_n_max: '扫参上限 f_n (Hz)',
    f_n_step: '扫参步长 (Hz)',
    zeta: '阻尼比 ζ',
    f_n_hip_roll: '实测 f_n 髋滚转 (Hz)',
    f_n_hip_pitch: '实测 f_n 髋俯仰 (Hz)',
    f_n_knee: '实测 f_n 膝 (Hz)',
    f_n_wheel: '实测 f_n 轮 (Hz)',
    kp_bits: 'kp 位宽',
    kp_range: 'kp 量程',
    kd_bits: 'kd 位宽',
    kd_range: 'kd 量程',
    pos_bits: '位置位宽',
    pos_range: '位置量程',
    vel_bits: '速度位宽',
    vel_range: '速度量程',
    tau_bits: '力矩位宽',
    tau_range: '力矩量程'
};

function labelFor(name) {
    return EXTRA_LABELS[name] || labelOf(name);
}

function esc(v) {
    return String(v ?? '').replace(/[&<>"']/g, ch => ({
        '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
    }[ch]));
}

function fmt(v, digits = 4) {
    if (v === null || v === undefined || !Number.isFinite(Number(v))) return '—';
    const n = Number(v);
    if (n !== 0 && Math.abs(n) < 1e-4) return n.toExponential(2);
    return Number(n.toFixed(digits)).toString();
}

function numOrNull(value) {
    if (value === null || value === undefined || value === '') return null;
    const n = Number(value);
    return Number.isFinite(n) ? n : null;
}

function getPath(obj, path) {
    return path.split('.').reduce((acc, k) => (acc === null || acc === undefined ? acc : acc[k]), obj);
}

function setPath(obj, path, value) {
    const parts = path.split('.');
    let cur = obj;
    for (let i = 0; i < parts.length - 1; i++) {
        if (cur[parts[i]] === null || cur[parts[i]] === undefined) cur[parts[i]] = {};
        cur = cur[parts[i]];
    }
    cur[parts[parts.length - 1]] = value;
}

function downloadText(filename, text, mime = 'text/plain;charset=utf-8') {
    const blob = new Blob([text], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 2000);
}

async function copyText(text) {
    try {
        if (navigator.clipboard?.writeText) {
            await navigator.clipboard.writeText(text);
            return true;
        }
    } catch { /* fall through */ }
    try {
        const ta = document.createElement('textarea');
        ta.value = text;
        ta.style.position = 'fixed';
        ta.style.left = '-9999px';
        document.body.appendChild(ta);
        ta.focus();
        ta.select();
        ta.setSelectionRange(0, text.length);
        const ok = document.execCommand('copy');
        ta.remove();
        if (ok) return true;
    } catch { /* fall through */ }
    // Last resort: let the user copy manually (clipboard API can be blocked when
    // the document is not focused or the browser denies the permission).
    try {
        window.prompt('浏览器不允许自动写入剪贴板，请手动复制：', text);
    } catch { /* ignore */ }
    return false;
}

const VERDICT_MARK = { pass: '通过', warn: '警告', fail: '不通过', info: '信息', skip: '跳过' };

function verdictClass(v) {
    return `eng-verdict-${v in VERDICT_MARK ? v : 'info'}`;
}

function simpleTable(headers, rows) {
    if (!rows.length) return '<div class="eng-subtle">（无数据）</div>';
    const head = headers.map(h => `<th>${esc(h)}</th>`).join('');
    const body = rows.map(row => '<tr>' + row.map(cell => {
        if (cell && typeof cell === 'object' && 'html' in cell) return `<td>${cell.html}</td>`;
        if (cell && typeof cell === 'object' && 'verdict' in cell) {
            return `<td class="${verdictClass(cell.verdict)}" title="${esc(cell.title || '')}">${VERDICT_MARK[cell.verdict] || cell.verdict}</td>`;
        }
        return `<td>${esc(cell)}</td>`;
    }).join('') + '</tr>').join('');
    return `<div class="eng-table-wrap"><table class="eng-table"><thead><tr>${head}</tr></thead><tbody>${body}</tbody></table></div>`;
}

export class EngineeringPanel {
    constructor(deps = {}) {
        this.poseController = deps.poseController || null;
        this.sceneManager = deps.sceneManager || null;
        this.fileHandler = deps.fileHandler || null;
        this.i18n = deps.i18n || null;

        this.root = null;
        this.model = null;         // UnifiedRobotModel from Robot Viewer
        this.urdfModel = null;     // parseUrdf result
        this.urdfXml = '';
        this.fileName = '';
        this.status = '';

        this.pkg = defaultPackage();
        this.opts = this.defaultOpts();
        this.tab = 'pose';
        this.lastPoseSolution = null;
        this.lastRlConfig = null;
        this.lastSizing = null;
        this.lastReport = null;
        this.lastTuned = null;
        this._readoutTimer = null;
        this._autoSolveTimer = null;

        this.restoreState();
        this._unsubPose = this.poseController?.subscribe?.((event) => this._onPoseChanged(event));
    }

    defaultOpts() {
        return {
            targetHeight: 0.308,
            xf: 0,
            stepHeight: 0.2,
            clearanceMargin: 0.03,
            legGroundHeights: {},
            fNByGroup: { '髋滚转': null, '髋俯仰': null, '膝': null, '轮': null },
            actionMode: 'manual',
            actionRange: 1.0,
            manualDefault: 0.25,
            hipRollManual: 0.125,
            hipReduction: 1.0,
            actionClip: 100,
            kpTolerance: 0.10,
            motorStrengthLow: 0.9,
            motorStrengthHigh: 1.1,
            softDofPosLimit: 0.9,
            softDofVelLimit: 1.0,
            softTorqueLimit: 1.0,
            decimation: 4,
            safetyFactor: 1.2,
            reflectedRatio: 0.5,
            jointSpeedReq: 12,
            sizingFN: 12,
            sizingZeta: 0.7
        };
    }

    restoreState() {
        try {
            const raw = localStorage.getItem(STORAGE_KEY);
            if (!raw) return;
            const data = JSON.parse(raw);
            if (data.package) this.pkg = packageFromDict(data.package);
            if (data.opts) this.opts = { ...this.defaultOpts(), ...data.opts, fNByGroup: { ...this.defaultOpts().fNByGroup, ...(data.opts.fNByGroup || {}) }, legGroundHeights: { ...(data.opts.legGroundHeights || {}) } };
            if (data.tab) this.tab = data.tab;
        } catch (err) {
            console.warn('[engineering] restore state failed', err);
        }
    }

    saveState() {
        try {
            localStorage.setItem(STORAGE_KEY, JSON.stringify({
                package: packageToDict(this.pkg),
                opts: this.opts,
                tab: this.tab
            }));
        } catch (err) {
            console.warn('[engineering] save state failed', err);
        }
    }

    mount() {
        this.root = document.getElementById('engineering-panel-content');
        if (!this.root) return;
        this.root.innerHTML = this.buildShell();
        this.bindEvents();
        this.bindCopySnippetButton();
        this.renderParamsEditor();
        this.renderModelInfo();
        this.renderActiveTab();
    }

    bindCopySnippetButton() {
        const btn = document.getElementById('copy-pose-snippet-btn');
        if (!btn || btn._engBound) return;
        btn._engBound = true;
        btn.addEventListener('click', () => this.copyPoseSnippetToButton(btn));
    }

    async copyPoseSnippetToButton(btn) {
        const label = btn.querySelector('span') || btn;
        if (!btn.dataset.origLabel) btn.dataset.origLabel = label.textContent;
        const restore = () => { label.textContent = btn.dataset.origLabel; };
        if (!this.urdfModel) {
            label.textContent = '先载入 URDF';
        } else {
            const ok = await copyText(this.buildPoseSnippet());
            label.textContent = ok ? '已复制' : '请手动复制';
        }
        clearTimeout(btn._feedbackTimer);
        btn._feedbackTimer = setTimeout(restore, 1500);
    }

    // ------------------------------------------------------------------ shell
    buildShell() {
        return `
        <div class="eng-root">
            <div class="eng-toolbar">
                <button type="button" data-action="autofill" class="primary">从 URDF 自动填充</button>
            </div>
            <div class="eng-model-info" id="eng-model-info"></div>
            <div class="eng-model-info" id="eng-status"></div>
            <details class="eng-params" id="eng-params-details">
                <summary>电机 / 整机 / 整定 / 协议参数（未知留空）</summary>
                <div id="eng-params"></div>
            </details>
            <div class="eng-tabs" id="eng-tabs">
                <button type="button" class="eng-tab" data-tab="pose">姿态与高度</button>
                <button type="button" class="eng-tab" data-tab="rl">PD 与训练配置</button>
                <button type="button" class="eng-tab" data-tab="sizing">电机反推</button>
                <button type="button" class="eng-tab" data-tab="report">校核报告</button>
            </div>
            <div class="eng-tab-body" id="eng-tab-body"></div>
        </div>`;
    }

    setStatus(text, isError = false) {
        this.status = text;
        const el = document.getElementById('eng-status');
        if (el) {
            el.textContent = text;
            el.style.color = isError ? '#ff453a' : '';
        }
    }

    bindEvents() {
        const root = this.root;
        root.addEventListener('click', (e) => {
            const btn = e.target.closest('button[data-action]');
            if (btn) {
                e.preventDefault();
                this.handleAction(btn.dataset.action, btn).catch(err => {
                    console.error('[engineering]', err);
                    this.setStatus(`操作失败：${err.message}`, true);
                });
                return;
            }
            const tabBtn = e.target.closest('button[data-tab]');
            if (tabBtn) {
                this.tab = tabBtn.dataset.tab;
                this.saveState();
                this.renderActiveTab();
            }
        });
        root.addEventListener('change', (e) => {
            const target = e.target;
            if (target.dataset.pkg) { this.onParamChanged(target); return; }
            if (target.dataset.opt) { this.onOptChanged(target); return; }
            if (target.dataset.selectOpt) { this.onSelectOptChanged(target); return; }
            if (target.dataset.legGround) { this.onLegGroundChanged(target); return; }
        });
        // 姿态与高度页：输入即改参数，无需点按钮；输入过程中不重建 DOM，只刷新派生值并延时求解
        root.addEventListener('input', (e) => {
            const t = e.target;
            if (!t || !t.dataset) return;
            if (this.tab !== 'pose') return;
            if (t.dataset.opt) {
                this.applyOptInput(t);
                this.refreshPoseDerived();
                this.scheduleAutoSolve();
            } else if (t.dataset.legGround) {
                this.applyLegGroundInput(t);
                this.scheduleAutoSolve();
            }
        });
    }

    onParamChanged(input) {
        const path = input.dataset.pkg;
        const [group, field] = path.split('.');
        if (!(group in this.pkg)) return;
        let value;
        if (field === 'reducer_type') value = input.value;
        else if (field === 'name' || field === 'urdf_path') value = input.value.trim() || null;
        else if (group === 'protocol') value = optInt(input.value);
        else value = opt(input.value);
        this.pkg[group][field] = value;
        this.saveState();
        this.invalidateResults();
        this.renderActiveTab();
    }

    applyOptInput(input) {
        const path = input.dataset.opt;
        const value = opt(input.value);
        if (path.startsWith('fNByGroup.')) {
            const group = path.slice('fNByGroup.'.length);
            this.opts.fNByGroup[group] = value;
        } else {
            this.opts[path] = value;
        }
        this.saveState();
        this.invalidateResults();
    }

    onOptChanged(input) {
        this.applyOptInput(input);
        if (this.tab === 'pose') {
            this.refreshPoseDerived();
            this.scheduleAutoSolve();
        } else {
            this.renderActiveTab();
        }
    }

    onSelectOptChanged(input) {
        this.opts[input.dataset.selectOpt] = input.value;
        this.saveState();
        this.invalidateResults();
        this.renderActiveTab();
    }

    applyLegGroundInput(input) {
        const foot = input.dataset.legGround;
        const value = opt(input.value);
        if (value === null || Math.abs(value) < 1e-9) delete this.opts.legGroundHeights[foot];
        else this.opts.legGroundHeights[foot] = value;
        this.saveState();
        this.invalidateResults();
    }

    onLegGroundChanged(input) {
        this.applyLegGroundInput(input);
        if (this.tab === 'pose') this.scheduleAutoSolve();
        else this.renderActiveTab();
    }

    invalidateResults() {
        this.lastPoseSolution = null;
        this.lastRlConfig = null;
        this.lastSizing = null;
        this.lastReport = null;
        this.lastTuned = null;
    }

    // ------------------------------------------------------------------ model
    async setModel(model, urdfXml, fileName) {
        this.model = model;
        this.fileName = fileName || '';
        this.urdfXml = urdfXml || '';
        this.urdfModel = null;
        if (this.urdfXml) {
            try {
                this.urdfModel = parseUrdf(this.urdfXml);
            } catch (err) {
                console.warn('[engineering] URDF parse failed', err);
                this.setStatus('URDF 解析失败：' + err.message, true);
            }
        }
        this.invalidateResults();
        if (this.urdfModel) {
            // Like the old PyQt tool: apply the robot's standing preset when the
            // model was just loaded at its zero pose.
            let pose = this.getCurrentPose();
            const allZero = Object.values(pose).every(v => Math.abs(Number(v)) < 1e-9);
            if (allZero) {
                const preset = getStandingPose(this.urdfModel.name, this.fileName);
                const applied = {};
                for (const [k, v] of Object.entries(preset)) {
                    if (this.urdfModel.jointsByName.has(k)) applied[k] = v;
                }
                if (Object.keys(applied).length) {
                    this.poseController?.applyPose?.(applied, { source: 'engineering', ignoreLimits: true });
                    pose = { ...pose, ...applied };
                }
            }
            this.autoFillFromUrdf({ silent: true });
            const h = computeStandHeight(this.urdfModel, pose);
            if (h > 0.01 && Number.isFinite(h)) {
                this.opts.targetHeight = Number(h.toFixed(4));
            }
            this.saveState();
            this.setStatus(`已加载 URDF：${this.urdfModel.name}（${this.urdfModel.links.size} links / ${this.urdfModel.joints.length} joints）`);
        } else if (urdfXml) {
            this.setStatus('当前文件不是可解析的 URDF，工程计算仅支持 URDF', true);
        } else {
            this.setStatus('');
        }
        this.renderParamsEditor();
        this.renderModelInfo();
        this.renderActiveTab();
    }

    renderModelInfo() {
        const el = document.getElementById('eng-model-info');
        if (!el) return;
        if (!this.urdfModel) {
            el.textContent = '尚未解析 URDF。请把含 .urdf 与网格文件的文件夹（或 URDF 文件）拖入窗口。';
            return;
        }
        const m = this.urdfModel;
        const feet = findFootLinks(m);
        const rf = footRadius(m, feet);
        const mass = totalMass(m);
        el.innerHTML = `模型：<b>${esc(m.name)}</b> · ${m.links.size} links / ${m.joints.length} joints · ` +
            `足端 ${esc(feet.join(', ') || '未识别')} · 足半径 ${fmt(rf, 4)} m · 总质量 ${fmt(mass, 3)} kg` +
            (this.fileName ? ` · ${esc(this.fileName)}` : '');
    }

    autoFillFromUrdf({ silent = false } = {}) {
        if (!this.urdfModel) {
            if (!silent) this.setStatus('没有可用的 URDF 模型', true);
            return;
        }
        const geoms = allLegGeometries(this.urdfModel).map(x => x.geom).filter(Boolean);
        const robot = this.pkg.robot;
        const mass = totalMass(this.urdfModel);
        if (mass > 0) robot.m_body = Number(mass.toFixed(4));
        if (geoms.length) {
            robot.l2 = Number(geoms[0].L1.toFixed(5));
            robot.l3 = Number(geoms[0].L2.toFixed(5));
            robot.r_wheel = Number(geoms[0].footRadius.toFixed(5));
            robot.l1 = Number(geoms[0].lateralOffset.toFixed(5));
        }
        const pose = this.getCurrentPose();
        const h = computeStandHeight(this.urdfModel, pose);
        if (h > 0.01) robot.cruise_h = Number(h.toFixed(4));
        if (!robot.name || robot.name.startsWith('四轮足')) robot.name = this.urdfModel.name;
        if (this.fileName) robot.urdf_path = this.fileName;
        this.saveState();
        this.renderParamsEditor();
        if (!silent) this.setStatus('已从 URDF 自动填充整机质量与几何参数');
    }

    getCurrentPose() {
        const pose = {};
        const fromController = this.poseController?.getPose?.() || {};
        Object.assign(pose, fromController);
        if (!Object.keys(pose).length && this.model?.joints) {
            this.model.joints.forEach((j, name) => {
                if (['revolute', 'continuous', 'prismatic'].includes(j.type)) pose[name] = j.currentValue ?? 0;
            });
        }
        return pose;
    }

    computeInertia(poseOverride = null) {
        if (!this.urdfModel) return { perGroup: null, message: '未加载 URDF，无法计算 J_load' };
        const pose = poseOverride || this.getCurrentPose();
        try {
            const res = perGroupLoadInertia(this.urdfModel, { standAngles: pose });
            return {
                perGroup: res.perGroup,
                standAngles: res.standAngles,
                jointGroups: res.groups,
                message: `J_load 按当前 3D 姿态计算（${Object.keys(pose).length} 个关节角）`
            };
        } catch (err) {
            return { perGroup: null, message: `计算 J_load 失败：${err.message}` };
        }
    }

    _onPoseChanged(event) {
        if (!this.urdfModel) return;
        if (event?.source === 'engineering') return;
        if (this._readoutTimer) return;
        this._readoutTimer = setTimeout(() => {
            this._readoutTimer = null;
        this._autoSolveTimer = null;
            this.invalidateResults();
            if (this.tab === 'pose') this.renderActiveTab();
        }, 80);
    }

    // ------------------------------------------------------------------ params editor
    renderParamsEditor() {
        const el = document.getElementById('eng-params');
        if (!el) return;
        const sections = [
            ['joint', '关节模组'],
            ['wheel', '轮模组'],
            ['robot', '整机与性能'],
            ['tuning', '整定目标'],
            ['protocol', '协议量程']
        ];
        const html = sections.map(([group, title]) => {
            const fields = (FIELD_DEFS[group] || []).filter(([name]) => name in this.pkg[group]);
            const inputs = fields.map(([name, type]) => {
                const value = this.pkg[group][name];
                const path = `${group}.${name}`;
                if (name === 'reducer_type') {
                    const opts = ['行星', '谐波', '摆线针轮', '未指定'];
                    const cur = value || '未指定';
                    return `<label class="eng-field"><span>${esc(labelFor(name))}</span>` +
                        `<select data-pkg="${path}">${opts.map(o => `<option value="${o}" ${o === cur ? 'selected' : ''}>${o}</option>`).join('')}</select></label>`;
                }
                const valStr = value === null || value === undefined ? '' : String(value);
                return `<label class="eng-field"><span>${esc(labelFor(name))}</span>` +
                    `<input type="text" inputmode="decimal" data-pkg="${path}" value="${esc(valStr)}" placeholder="未知"></label>`;
            }).join('');
            return `<div class="eng-form-section">${title}</div><div class="eng-form-grid">${inputs}</div>`;
        }).join('');
        el.innerHTML = html;
    }

    // ------------------------------------------------------------------ tabs
    renderActiveTab() {
        const tabsEl = document.getElementById('eng-tabs');
        if (tabsEl) {
            tabsEl.querySelectorAll('button[data-tab]').forEach(btn => {
                btn.classList.toggle('active', btn.dataset.tab === this.tab);
            });
        }
        const body = document.getElementById('eng-tab-body');
        if (!body) return;
        try {
            if (this.tab === 'pose') body.innerHTML = this.renderPoseTab();
            else if (this.tab === 'rl') body.innerHTML = this.renderRlTab();
            else if (this.tab === 'sizing') body.innerHTML = this.renderSizingTab();
            else if (this.tab === 'report') body.innerHTML = this.renderReportTab();
        } catch (err) {
            console.error('[engineering] render failed', err);
            body.innerHTML = `<div class="eng-sec eng-bad">渲染失败：${esc(err.message)}</div>`;
        }
    }

    // ---- pose tab ----
    renderPoseTab() {
        const model = this.urdfModel;
        if (!model) {
            return `<div class="eng-sec">未加载 URDF 模型。请把含 .urdf 与网格文件的文件夹（或 URDF 文件）拖入窗口。</div>`;
        }
        const pose = this.getCurrentPose();
        const contacts = computeFootContacts(model, pose);
        const height = contacts.length ? Math.min(...contacts.map(c => c.clearance)) : 0;
        const footLinks = contacts.map(c => c.name);
        const H = numOrNull(this.opts.targetHeight);
        const stepH = numOrNull(this.opts.stepHeight) ?? 0;
        const margin = numOrNull(this.opts.clearanceMargin) ?? 0.03;
        const clearanceTarget = H !== null ? -(H - stepH - margin) : null;
        const range = reachableHeightRange(model, numOrNull(this.opts.xf) ?? 0);

        const groundInputs = footLinks.map(foot => {
            const val = this.opts.legGroundHeights?.[foot];
            return `<label>${esc(foot)} 地面高度 <input type="number" step="0.01" data-leg-ground="${esc(foot)}" value="${val !== undefined ? val : ''}" placeholder="0"></label>`;
        }).join('');

        return `
        <div class="eng-sec">
            <h4>实时读数（当前 3D 姿态）</h4>
            <div class="eng-kv">
                <span>机身高度（root 离地）</span><b id="eng-live-height">${fmt(height, 4)} m</b>
                <span>可达站立高度（xf≈0，URDF 限位内）</span><b id="eng-live-range">${fmt(range.min, 3)} ~ ${fmt(range.max, 3)} m</b>
            </div>
        </div>
        <div class="eng-sec">
            <div class="eng-sec-head">
                <h4>反算姿态（机身高度 → 关节角）</h4>
                <button type="button" data-action="preset-pose">套用预设站姿</button>
            </div>
            <div class="eng-row">
                <label>目标机身高度 H (m) <input type="number" step="0.005" data-opt="targetHeight" value="${this.opts.targetHeight ?? ''}"></label>
                <label>足端水平偏移 xf (m) <input type="number" step="0.005" data-opt="xf" value="${this.opts.xf ?? ''}"></label>
                <label>台阶高度 h_step (m) <input type="number" step="0.01" data-opt="stepHeight" value="${this.opts.stepHeight ?? ''}"></label>
                <label>越台余量 c (m) <input type="number" step="0.005" data-opt="clearanceMargin" value="${this.opts.clearanceMargin ?? ''}"></label>
            </div>
            <div class="eng-row">${groundInputs}</div>
            <div class="eng-kv">
                <span>base_height_target_normal</span><b id="eng-base-target">${fmt(H, 4)}</b>
                <span>clearance_height_target = -(H - h_step - c)</span><b id="eng-clearance-target">${fmt(clearanceTarget, 4)}</b>
            </div>
        </div>
        `;
    }

    refreshPoseDerived() {
        if (!this.urdfModel) return;
        const H = numOrNull(this.opts.targetHeight);
        const stepH = numOrNull(this.opts.stepHeight) ?? 0;
        const margin = numOrNull(this.opts.clearanceMargin) ?? 0.03;
        const clearanceTarget = H !== null ? -(H - stepH - margin) : null;
        const baseEl = document.getElementById('eng-base-target');
        if (baseEl) baseEl.textContent = fmt(H, 4);
        const clrEl = document.getElementById('eng-clearance-target');
        if (clrEl) clrEl.textContent = fmt(clearanceTarget, 4);
        const heightEl = document.getElementById('eng-live-height');
        const rangeEl = document.getElementById('eng-live-range');
        if (heightEl && rangeEl) {
            const pose = this.getCurrentPose();
            const contacts = computeFootContacts(this.urdfModel, pose);
            const height = contacts.length ? Math.min(...contacts.map(c => c.clearance)) : 0;
            const range = reachableHeightRange(this.urdfModel, numOrNull(this.opts.xf) ?? 0);
            heightEl.textContent = `${fmt(height, 4)} m`;
            rangeEl.textContent = `${fmt(range.min, 3)} ~ ${fmt(range.max, 3)} m`;
        }
    }

    scheduleAutoSolve() {
        if (!this.urdfModel) return;
        clearTimeout(this._autoSolveTimer);
        this._autoSolveTimer = setTimeout(() => {
            this._autoSolveTimer = null;
            this.applyPoseFromInputs();
        }, 200);
    }

    applyPoseFromInputs() {
        if (!this.urdfModel) return null;
        const H = numOrNull(this.opts.targetHeight);
        if (H === null || H <= 0) {
            this.setStatus('目标机身高度必须为正数', true);
            return null;
        }
        let sol;
        try {
            sol = solveStandPose(this.urdfModel, {
                height: H,
                xf: numOrNull(this.opts.xf) ?? 0,
                legGroundHeights: this.cleanLegGround()
            });
        } catch (err) {
            this.setStatus(`姿态求解失败：${err.message}`, true);
            return null;
        }
        this.invalidateResults();
        this.lastPoseSolution = sol;
        this.poseController?.applyPose?.(sol.pose, { source: 'engineering', ignoreLimits: true });
        this.refreshPoseDerived();
        const warnings = [];
        if (sol.legs.some(l => !l.withinLimits)) warnings.push('部分关节角超出 URDF 限位');
        if (sol.maxResidual > 1e-3) warnings.push(`逆解残差 ${sol.maxResidual.toExponential(2)} m（姿态不可达）`);
        if (warnings.length) this.setStatus(`已应用姿态（注意：${warnings.join('；')}）`, true);
        else this.setStatus(`已应用姿态：H = ${fmt(H, 4)} m`);
        return sol;
    }

    buildPoseSnippet() {
        if (!this.urdfModel) return '';
        const pose = this.getCurrentPose();
        const H = numOrNull(this.opts.targetHeight);
        const stepH = numOrNull(this.opts.stepHeight) ?? 0;
        const margin = numOrNull(this.opts.clearanceMargin) ?? 0.03;
        const clearance = H !== null ? -(H - stepH - margin) : null;
        const scalar = this.urdfModel.joints.filter(j => ['revolute', 'continuous', 'prismatic'].includes(j.type));
        const lines = ['default_joint_angles = {'];
        for (const j of scalar) {
            lines.push(`    '${j.name}': ${Number((pose[j.name] ?? 0).toFixed(6))},`);
        }
        lines.push('}');
        if (H !== null) {
            lines.push(`init_state.pos[2] = ${fmt(H, 4)}`);
            lines.push(`base_height_target_normal = ${fmt(H, 4)}`);
            lines.push(`clearance_height_target = ${fmt(clearance, 4)}`);
        }
        return lines.join('\n');
    }

    // ---- RL tab ----
    renderRlTab() {
        const f = this.opts.fNByGroup || {};
        const placeholderFor = (group) => {
            const measured = this.pkg.tuning?.[{ '髋滚转': 'f_n_hip_roll', '髋俯仰': 'f_n_hip_pitch', '膝': 'f_n_knee', '轮': 'f_n_wheel' }[group]];
            return measured !== null && measured !== undefined ? String(measured) : '未指定';
        };
        const fNInputs = GROUPS.map(g => `<label>${g} f_n (Hz) <input type="number" step="0.5" data-opt="fNByGroup.${g}" value="${f[g] ?? ''}" placeholder="${esc(placeholderFor(g))}"></label>`).join('');
        const mode = this.opts.actionMode || 'manual';
        const cfg = this.computeRl();
        const rows = cfg ? rlSummaryRows(cfg).map(r => [r['关节组'], r['kp'], r['kd'], r['kd/kp'], r['f_n (Hz)'], r['J_total (kg·m²)'], r['action_scale'], r['饱和误差 (rad)'], r['每 action 力矩'], r['部署 kp/kd 整型']]) : [];
        const warnHtml = cfg && cfg.warnings.length
            ? `<div class="eng-warn">${cfg.warnings.map(w => esc(w)).join('<br>')}</div>` : '';
        const poseErr = cfg?.pose?.poseErrors?.length
            ? `<div class="eng-warn">${cfg.pose.poseErrors.map(e => esc(e)).join('<br>')}</div>` : '';
        const headers = ['关节组', 'kp', 'kd', 'kd/kp', 'f_n (Hz)', 'J_total (kg·m²)', 'action_scale', '饱和误差 (rad)', '每 action 力矩', '部署 kp/kd 整型'];
        return `
        <div class="eng-sec">
            <h4>计算输入（目标带宽与缩放参数）</h4>
            <div class="eng-row">${fNInputs}</div>
            <div class="eng-row">
                <label>action_scale 模式
                    <select data-select-opt="actionMode">
                        <option value="manual" ${mode === 'manual' ? 'selected' : ''}>手动（沿用经验值）</option>
                        <option value="travel" ${mode === 'travel' ? 'selected' : ''}>按关节行程推导</option>
                        <option value="torque" ${mode === 'torque' ? 'selected' : ''}>按力矩饱和推导</option>
                    </select>
                </label>
                <label>动作范围 <input type="number" step="0.1" data-opt="actionRange" value="${this.opts.actionRange ?? ''}"></label>
                <label>手动值（髋俯仰/膝/轮） <input type="number" step="0.01" data-opt="manualDefault" value="${this.opts.manualDefault ?? ''}"></label>
                <label>手动值（髋滚转） <input type="number" step="0.01" data-opt="hipRollManual" value="${this.opts.hipRollManual ?? ''}"></label>
                <label>hip_reduction <input type="number" step="0.05" data-opt="hipReduction" value="${this.opts.hipReduction ?? ''}"></label>
                <label>clip_actions <input type="number" step="1" data-opt="actionClip" value="${this.opts.actionClip ?? ''}"></label>
            </div>
            <div class="eng-row">
                <label>kp/kd 随机化容差 ± <input type="number" step="0.01" data-opt="kpTolerance" value="${this.opts.kpTolerance ?? ''}"></label>
                <label>motor_strength 下限 <input type="number" step="0.01" data-opt="motorStrengthLow" value="${this.opts.motorStrengthLow ?? ''}"></label>
                <label>上限 <input type="number" step="0.01" data-opt="motorStrengthHigh" value="${this.opts.motorStrengthHigh ?? ''}"></label>
                <label>soft_dof_pos_limit <input type="number" step="0.01" data-opt="softDofPosLimit" value="${this.opts.softDofPosLimit ?? ''}"></label>
                <label>soft_torque_limit <input type="number" step="0.05" data-opt="softTorqueLimit" value="${this.opts.softTorqueLimit ?? ''}"></label>
                <label>decimation <input type="number" step="1" data-opt="decimation" value="${this.opts.decimation ?? ''}"></label>
            </div>
            <div class="eng-subtle">f_n 留空则使用「整定目标」里的实测带宽；J_load 按当前 3D 姿态从 URDF 计算；站高/台阶/余量/足端地面高度共用「姿态与高度」页的输入。</div>
        </div>
        <div class="eng-sec">
            <h4>整定与缩放结果</h4>
            ${simpleTable(headers, rows)}
            ${warnHtml}${poseErr}
            <div class="eng-subtle">每单位 action 力矩 = kp × action_scale；饱和误差 = 力矩上限 / kp；kd/kp ≈ 0.025–0.035 时可覆盖关节级临界阻尼。</div>
        </div>
        <div class="eng-sec">
            <h4>训练配置片段</h4>
            <textarea class="eng-snippet" id="eng-rl-snippet" readonly rows="14">${esc(cfg?.snippet || '')}</textarea>
            <div class="eng-row">
                <button type="button" class="primary" data-action="copy-rl-snippet">复制训练片段</button>
                <button type="button" data-action="download-rl-snippet">下载 .py 片段</button>
            </div>
        </div>
        <div class="eng-sec">
            <h4>部署侧参考（CANMIT 量化与 neutral 同步）</h4>
            <textarea class="eng-snippet" id="eng-deploy-snippet" readonly rows="10">${esc(cfg?.deploySnippet || '')}</textarea>
            <div class="eng-row">
                <button type="button" data-action="copy-deploy-snippet">复制部署参考</button>
            </div>
        </div>`;
    }

    computeRl() {
        const pose = this.getCurrentPose();
        const inertia = this.computeInertia(pose);
        const selectBandwidth = {};
        for (const g of GROUPS) {
            const v = this.opts.fNByGroup?.[g];
            if (v !== null && v !== undefined && Number.isFinite(v) && v > 0) selectBandwidth[g] = v;
        }
        try {
            const cfg = buildRlConfig({
                package: this.pkg,
                model: this.urdfModel,
                perGroup: inertia.perGroup || {},
                targetHeight: numOrNull(this.opts.targetHeight),
                xf: numOrNull(this.opts.xf) ?? 0,
                stepHeight: numOrNull(this.opts.stepHeight) ?? 0,
                clearanceMargin: numOrNull(this.opts.clearanceMargin) ?? 0.03,
                legGroundHeights: this.cleanLegGround(),
                selectBandwidth,
                actionScale: {
                    mode: this.opts.actionMode || 'manual',
                    manualDefault: numOrNull(this.opts.manualDefault) ?? 0.25,
                    hipRollManual: numOrNull(this.opts.hipRollManual) ?? 0.125,
                    actionRange: numOrNull(this.opts.actionRange) ?? 1.0,
                    hipReduction: numOrNull(this.opts.hipReduction) ?? 1.0
                },
                actionClip: numOrNull(this.opts.actionClip) ?? 100,
                domainRand: {
                    kp_tolerance: numOrNull(this.opts.kpTolerance) ?? 0.10,
                    motor_strength_range: [numOrNull(this.opts.motorStrengthLow) ?? 0.9, numOrNull(this.opts.motorStrengthHigh) ?? 1.1]
                },
                softDofPosLimit: numOrNull(this.opts.softDofPosLimit) ?? 0.9,
                softDofVelLimit: numOrNull(this.opts.softDofVelLimit) ?? 1.0,
                softTorqueLimit: numOrNull(this.opts.softTorqueLimit) ?? 1.0,
                decimation: Math.round(numOrNull(this.opts.decimation) ?? 4)
            });
            this.lastRlConfig = cfg;
            return cfg;
        } catch (err) {
            console.warn('[engineering] rl config failed', err);
            return null;
        }
    }

    cleanLegGround() {
        const out = {};
        for (const [foot, h] of Object.entries(this.opts.legGroundHeights || {})) {
            if (Number.isFinite(h) && Math.abs(h) > 1e-9) out[foot] = h;
        }
        return out;
    }

    // ---- sizing tab ----
    renderSizingTab() {
        const result = this.lastSizing || this.computeSizing();
        const tableHtml = result ? this.sizingTable(result) : '<div class="eng-subtle">无法计算</div>';
        const pdHtml = result?.pdRows?.length ? simpleTable(
            ['关节组', 'J_load', 'J_arm', 'J_total', 'f_n (Hz)', 'kp', 'kd', 'kd/kp', 'kp 整型', 'kd 整型', '超量程', '实际 f_n'],
            result.pdRows.map(r => [r['关节组'], r['J_load'], r['J_arm'], r['J_total'], r['f_n (Hz)'], r['kp'], r['kd'], r['kd/kp'], r['kp 整型'], r['kd 整型'], r['超量程'], r['实际 f_n']])
        ) : '';
        const warnHtml = result?.warnings?.length
            ? `<div class="eng-warn">${result.warnings.map(w => esc(w)).join('<br>')}</div>` : '';
        return `
        <div class="eng-sec">
            <h4>性能要求 → 电机需求规格</h4>
            <div class="eng-row">
                <label>安全系数 <input type="number" step="0.05" data-opt="safetyFactor" value="${this.opts.safetyFactor ?? ''}"></label>
                <label>反射惯量比上限 α <input type="number" step="0.1" data-opt="reflectedRatio" value="${this.opts.reflectedRatio ?? ''}"></label>
                <label>关节峰值角速度需求 (rad/s) <input type="number" step="1" data-opt="jointSpeedReq" value="${this.opts.jointSpeedReq ?? ''}"></label>
                <label>推荐 PD 带宽 f_n (Hz) <input type="number" step="0.5" data-opt="sizingFN" value="${this.opts.sizingFN ?? ''}"></label>
                <label>阻尼比 ζ <input type="number" step="0.05" data-opt="sizingZeta" value="${this.opts.sizingZeta ?? ''}"></label>
            </div>
            <div class="eng-row">
                <button type="button" class="primary" data-action="run-sizing">重新反推核算</button>
            </div>
            <div class="eng-subtle">输入来自「参数」里的整机质量/几何/性能与候选模组规格；几何可在「姿态与高度」或顶部「从 URDF 自动填充」得到（L1→robot.l1、L2→robot.l2、L3→robot.l3、足半径→robot.r_wheel）。</div>
        </div>
        <div class="eng-sec">
            <h4>反推结果</h4>
            ${tableHtml}
            ${warnHtml}
        </div>
        ${pdHtml ? `<div class="eng-sec"><h4>候选电机下的推荐 PD（J_load 按当前姿态）</h4>${pdHtml}</div>` : ''}
        `;
    }

    sizingTable(result) {
        if (!result?.rows?.length) return '<div class="eng-subtle">（无数据）</div>';
        const headers = ['关节组', '项目', '需求', '单位', '候选可提供', '占比', '余量', '结论', '说明'];
        const rows = result.rows.map(r => [
            r['关节组'], r['项目'], r['需求'], r['单位'], r['候选可提供'], r['占比'], r['余量'],
            { verdict: r['结论'] === '通过' ? 'pass' : r['结论'] === '警告' ? 'warn' : r['结论'] === '不通过' ? 'fail' : 'info', title: r['说明'] },
            r['说明']
        ]);
        return simpleTable(headers, rows);
    }

    computeSizing() {
        const inertia = this.computeInertia();
        try {
            const result = sizeMotors({
                package: this.pkg,
                perGroup: inertia.perGroup || {},
                fN: numOrNull(this.opts.sizingFN),
                zeta: numOrNull(this.opts.sizingZeta) ?? 0.7,
                safetyFactor: numOrNull(this.opts.safetyFactor) ?? 1.2,
                reflectedRatio: numOrNull(this.opts.reflectedRatio) ?? 0.5,
                jointSpeedReq: numOrNull(this.opts.jointSpeedReq) ?? 12
            });
            this.lastSizing = result;
            return result;
        } catch (err) {
            console.warn('[engineering] sizing failed', err);
            return null;
        }
    }

    // ---- report tab ----
    renderReportTab() {
        const report = this.lastReport || runChecks(this.pkg);
        if (!this.lastReport) this.lastReport = report;
        const inertia = this.computeInertia();
        let tuned = this.lastTuned;
        if (!tuned) {
            tuned = tune(this.pkg, {
                perGroup: inertia.perGroup || null,
                inertiaOk: Boolean(inertia.perGroup),
                message: inertia.message,
                urdfPath: this.fileName || null
            });
            this.lastTuned = tuned;
        }
        const counts = report.counts;
        const sections = report.sections().map(sec => {
            const rows = report.results.filter(r => r.section === sec).map(r => [
                r.name, r.verdict === 'skip' ? '—' : fmt(r.value, 4), r.unit,
                { verdict: r.verdict, title: r.note }, r.note
            ]);
            return `<div class="eng-sec"><h4>${esc(sec)}</h4>${simpleTable(['项目', '数值', '单位', '结论', '说明'], rows)}</div>`;
        }).join('');
        const tuningRows = tuningChecks(this.pkg, tuned).map(r => [
            r['关节组'], r['检查'], r['结果'], r['说明']
        ]);
        const unknown = Object.entries(
            // reuse checker's unknownFields indirectly via report section? compute directly
            this._unknownFields()
        );
        const unknownHtml = unknown.length
            ? `<div class="eng-sec"><h4>待补参数（相关核验已跳过）</h4>${unknown.map(([g, names]) =>
                `<div>${esc(g)}：${esc(names.map(labelFor).join('、'))}</div>`).join('')}</div>` : '';
        const tuneSnippet = tuned ? trainingSnippet(tuned) : '';
        return `
        <div class="eng-sec">
            <h4>校核结论</h4>
            <div class="eng-kv">
                <span>结论</span><b>${esc(report.headline)}</b>
                <span>通过 / 警告 / 不通过 / 跳过</span><b>${counts.pass || 0} / ${counts.warn || 0} / ${counts.fail || 0} / ${counts.skip || 0}</b>
                <span>核验覆盖率</span><b>${(report.coverage * 100).toFixed(0)}%</b>
            </div>
            <div class="eng-row">
                <button type="button" class="primary" data-action="run-report">重新核验</button>
                <button type="button" data-action="copy-report">复制 Markdown</button>
                <button type="button" data-action="export-md">导出 Markdown 报告</button>
            </div>
        </div>
        ${unknownHtml}
        ${sections}
        <div class="eng-sec">
            <h4>参数整定（J_rotor·N² + J_load）</h4>
            ${simpleTable(['关节组', '检查', '结果', '说明'], tuningRows)}
            <textarea class="eng-snippet" id="eng-tune-snippet" readonly rows="10">${esc(tuneSnippet)}</textarea>
        </div>`;
    }

    _unknownFields() {
        const out = {};
        const groups = [['关节模组', this.pkg.joint, FIELD_DEFS.joint], ['轮模组', this.pkg.wheel, FIELD_DEFS.wheel], ['整机与性能', this.pkg.robot, FIELD_DEFS.robot]];
        for (const [name, obj, fields] of groups) {
            const missing = fields.map(f => f[0]).filter(k => k !== 'name' && (obj[k] === null || obj[k] === undefined));
            if (missing.length) out[name] = missing;
        }
        return out;
    }

    // ------------------------------------------------------------------ actions
    async handleAction(action, btn) {
        switch (action) {
            case 'autofill':
                this.autoFillFromUrdf();
                return;
            case 'preset-pose': {
                if (!this.urdfModel) throw new Error('请先加载 URDF 模型');
                const preset = getStandingPose(this.urdfModel.name, this.fileName);
                if (!Object.keys(preset).length) throw new Error('该机型没有内置预设站姿');
                const pose = {};
                for (const [k, v] of Object.entries(preset)) {
                    if (this.urdfModel.jointsByName.has(k)) pose[k] = v;
                }
                if (!Object.keys(pose).length) throw new Error('预设关节名与当前 URDF 不匹配');
                this.poseController?.applyPose?.(pose, { source: 'engineering', ignoreLimits: true });
                const currentPose = { ...this.getCurrentPose(), ...pose };
                const h = computeStandHeight(this.urdfModel, currentPose);
                if (h > 0.01 && Number.isFinite(h)) {
                    this.opts.targetHeight = Number(h.toFixed(4));
                    const input = document.querySelector('input[data-opt="targetHeight"]');
                    if (input) input.value = String(this.opts.targetHeight);
                }
                this.saveState();
                this.invalidateResults();
                this.renderActiveTab();
                this.setStatus('已套用预设站姿');
                return;
            }
            case 'copy-pose-snippet': {
                const text = this.buildPoseSnippet();
                if (text && await copyText(text)) this.setStatus('已复制姿态片段');
                return;
            }
            case 'copy-rl-snippet': {
                const text = document.getElementById('eng-rl-snippet')?.value || '';
                if (text && await copyText(text)) this.setStatus('已复制训练配置片段');
                return;
            }
            case 'download-rl-snippet': {
                const text = document.getElementById('eng-rl-snippet')?.value || '';
                downloadText('rl_config_snippet.py', text, 'text/x-python;charset=utf-8');
                return;
            }
            case 'copy-deploy-snippet': {
                const text = document.getElementById('eng-deploy-snippet')?.value || '';
                if (text && await copyText(text)) this.setStatus('已复制部署参考');
                return;
            }
            case 'run-sizing':
                this.lastSizing = null;
                this.computeSizing();
                this.renderActiveTab();
                this.setStatus('已重新反推核算');
                return;
            case 'run-report':
                this.lastReport = null;
                this.lastTuned = null;
                this.renderActiveTab();
                this.setStatus('已重新核验');
                return;
            case 'copy-report': {
                const md = this.buildReportMarkdown();
                if (await copyText(md)) this.setStatus('已复制完整 Markdown 报告');
                return;
            }
            case 'export-md':
                downloadText('engineering_report.md', this.buildReportMarkdown(), 'text/markdown;charset=utf-8');
                this.setStatus('已导出 engineering_report.md');
                return;
            default:
                console.warn('[engineering] unknown action', action);
        }
    }

    buildReportMarkdown() {
        const report = this.lastReport || runChecks(this.pkg);
        const parts = [];
        parts.push('# Lite3 / 机器人工程计算报告\n');
        if (this.urdfModel) {
            parts.push(`- URDF 模型：${this.urdfModel.name}（${this.fileName || '未命名'}）`);
            parts.push(`- 总质量：${fmt(totalMass(this.urdfModel), 3)} kg`);
        }
        parts.push(formatReportMarkdown(this.pkg, report));
        const inertia = this.computeInertia();
        const tuned = this.lastTuned || tune(this.pkg, {
            perGroup: inertia.perGroup || null,
            inertiaOk: Boolean(inertia.perGroup),
            message: inertia.message,
            urdfPath: this.fileName || null
        });
        parts.push('\n## 参数整定\n');
        parts.push('```\n' + trainingSnippet(tuned) + '\n```\n');
        const tc = tuningChecks(this.pkg, tuned);
        if (tc.length) {
            parts.push('| 关节组 | 检查 | 结果 | 说明 |');
            parts.push('| --- | --- | --- | --- |');
            for (const r of tc) parts.push(`| ${r['关节组']} | ${r['检查']} | ${r['结果']} | ${r['说明']} |`);
            parts.push('');
        }
        const sizing = this.lastSizing || this.computeSizing();
        if (sizing) parts.push(formatSizingMarkdown(sizing));
        const cfg = this.lastRlConfig || this.computeRl();
        if (cfg) {
            parts.push('\n## RL 训练 / 部署配置片段\n');
            parts.push('```\n' + cfg.snippet + '\n```\n');
            parts.push('```\n' + cfg.deploySnippet + '\n```\n');
            if (cfg.warnings.length) {
                parts.push('### 提示\n');
                for (const w of cfg.warnings) parts.push(`- ${w}`);
            }
        }
        return parts.join('\n');
    }
}
