/**
 * Small auto-dismissing toast notifications (fade in, stay ~1.5s, fade out).
 */

let toastRoot = null;

function ensureRoot() {
    if (toastRoot && document.body.contains(toastRoot)) return toastRoot;
    toastRoot = document.createElement('div');
    toastRoot.id = 'eng-toast-root';
    document.body.appendChild(toastRoot);
    return toastRoot;
}

/**
 * @param {string} message
 * @param {{duration?: number, type?: 'info'|'success'|'error'}} options
 */
export function showToast(message, options = {}) {
    const { duration = 1600, type = 'info' } = options;
    const root = ensureRoot();
    const toast = document.createElement('div');
    toast.className = `eng-toast eng-toast--${type}`;
    toast.textContent = message;
    root.appendChild(toast);
    // Trigger enter transition on next frame
    requestAnimationFrame(() => toast.classList.add('show'));
    const remove = () => {
        toast.classList.remove('show');
        toast.classList.add('hide');
        setTimeout(() => toast.remove(), 320);
    };
    const timer = setTimeout(remove, duration);
    toast.addEventListener('click', () => {
        clearTimeout(timer);
        remove();
    });
    return toast;
}
