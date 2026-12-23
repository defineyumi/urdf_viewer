/**
 * Mutual exclusion between the right-hand panels:
 *   - engineering panel (floating-engineering-panel)
 *   - model structure panel (floating-model-tree)
 *   - code editor panel (code-editor-panel)
 *
 * Rules:
 *   - Opening the engineering panel closes structure + editor.
 *   - Opening structure or editor closes the engineering panel.
 *
 * Implemented with a MutationObserver so it works regardless of which code path
 * shows a panel (toolbar buttons, close buttons, model load, graph link jump).
 */
export class ExclusivePanels {
    constructor() {
        this.engPanel = document.getElementById('floating-engineering-panel');
        this.treePanel = document.getElementById('floating-model-tree');
        this.editorPanel = document.getElementById('code-editor-panel');
        this.engButton = document.getElementById('toggle-engineering-panel');
        this.treeButton = document.getElementById('toggle-model-tree');
        this.editorButton = document.getElementById('open-editor-btn');
        this._scheduled = false;
        this._prev = null;
        if (!this.engPanel) return;
        this._prev = this._state();
        this.observer = new MutationObserver(() => this.scheduleSync());
        [this.engPanel, this.treePanel, this.editorPanel].forEach((panel) => {
            if (panel) this.observer.observe(panel, { attributes: true, attributeFilter: ['style', 'class', 'hidden'] });
        });
    }

    isEngVisible() {
        const el = this.engPanel;
        if (!el) return false;
        return el.style.display !== 'none' &&
            getComputedStyle(el).display !== 'none' &&
            el.style.opacity !== '0';
    }

    isTreeVisible() {
        const el = this.treePanel;
        if (!el) return false;
        return el.style.display !== 'none' &&
            getComputedStyle(el).display !== 'none' &&
            el.style.opacity !== '0';
    }

    isEditorVisible() {
        return !!this.editorPanel?.classList.contains('visible');
    }

    _state() {
        return {
            eng: this.isEngVisible(),
            tree: this.isTreeVisible(),
            editor: this.isEditorVisible()
        };
    }

    scheduleSync() {
        if (this._scheduled) return;
        this._scheduled = true;
        requestAnimationFrame(() => {
            this._scheduled = false;
            this.sync();
        });
    }

    sync() {
        if (!this.engPanel) return;
        const cur = this._state();
        const prev = this._prev || { eng: false, tree: false, editor: false };
        const engOpened = cur.eng && !prev.eng;
        const treeOpened = cur.tree && !prev.tree;
        const editorOpened = cur.editor && !prev.editor;

        if (treeOpened || editorOpened) {
            if (cur.eng) this.hideEngineering();
        } else if (engOpened) {
            if (cur.tree) this.hideTree();
            if (cur.editor) this.hideEditor();
        }
        this._prev = this._state();
    }

    hideEngineering() {
        this._hideFloating(this.engPanel, this.engButton);
    }

    hideTree() {
        this._hideFloating(this.treePanel, this.treeButton);
    }

    _hideFloating(panel, toggleBtn) {
        if (!panel) return;
        clearTimeout(panel._visibilityTimer);
        panel.style.transition = 'opacity 0.2s ease, transform 0.2s ease';
        panel.style.opacity = '0';
        panel.style.transform = 'scale(0.95)';
        panel._visibilityTimer = setTimeout(() => {
            panel.style.display = 'none';
            panel.style.opacity = '';
            panel.style.transform = '';
            panel.style.transition = '';
        }, 200);
        toggleBtn?.classList.remove('active');
    }

    hideEditor() {
        this.editorPanel?.classList.remove('visible');
        this.editorButton?.classList.remove('active');
    }
}
