# Stock bucket explorer (FDM topology mutation, scenario B)

Interactive explorer for a topology search on a force-density (FDM) gridshell:
members are cut from stock lengths ("buckets"), and the search mutates the 2D
net topology to reduce offcut waste. Set the parameters in the left panel and
press **Run search**; step through every attempt with the slider.

- `index.html`: the page (3D view uses Three.js from a CDN, so it needs internet)
- `engine.js`: FDM solver, stock cost, mutation operators and search

Open it live via GitHub Pages, or locally by opening `index.html` with
`engine.js` in the same folder.
