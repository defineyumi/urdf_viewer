# Upstream attribution

`web/` is forked from the open-source **Robot Viewer** project:

- Source: https://github.com/fan-ziqi/robot_viewer
- Live demo: https://viewer.robotsfan.com/
- License: Apache License 2.0 (see `LICENSE` in this directory)
- Upstream version at fork time: v1.5.0
- Upstream `main` commit: `80047f4d0ff07bba4ebd23fd6b27d55a0864e61c` (2026-10-21T04:11:55Z)

Local changes live under `src/engineering/` (pure-JS engineering calculation core +
panel UI), `builtin-robots.json`, `UPSTREAM.md` and small hooks in `src/main.js`,
`index.html`, `src/ui/PanelManager.js`, `src/ui/UIController.js` and `vite.config.js`.

The original Robot Viewer functionality (URDF/Xacro/MJCF/USD viewing, joint controls,
measurement, animation editor, MuJoCo simulation, code editor) is unchanged.
