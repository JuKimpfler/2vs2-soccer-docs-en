# 2vs2 Soccer Docs

Documentation of the **2vs2 LWL soccer robot** of RoboterAG Markdorf (Bodensee Koalas).

The docs cover the complete code in the GitLab group [koalas/2vs2_soccer](https://git.markdorf-robotics.de/koalas/2vs2_soccer): Teensy code, ESP32 code, sensor fusion and pathfinding.

The German version lives in the sibling repository `2vs2-soccer-docs`.

## Build

```bash
pip install -r requirements.txt
mkdocs serve    # local preview at http://127.0.0.1:8000
mkdocs build    # static site into site/
```

The website is built and published to GitHub Pages automatically (workflow `.github/workflows/deploy-pages.yml`).
