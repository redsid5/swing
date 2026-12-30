# The website

Plain HTML, CSS and JavaScript, served from `docs/` by GitHub Pages. There is no build step.

To see changes: `python -m http.server -d docs` and open http://localhost:8000.

- `page.js`: the break-a-part demo, the replayed run, the pause button
- `motion.js`: the pause button's switch, shared by everything that moves
- `robots.js`: the moving robots. They are drawings, not Swing running in the browser
- `*.glb`: the robot models
- `three.js`: the parts of [three.js](https://threejs.org) the page uses, bundled (MIT, see `three-LICENSE.txt`)
- `archivo.woff2`: the Archivo typeface (SIL Open Font License, see `archivo-LICENSE.txt`)

Phones keep files for a while. After changing one, raise its `?v=` number where it is loaded.
