# 2vs2 Soccer Docs

Documentation of the **2vs2 LWL soccer robot** of RoboterAG Markdorf (Bodensee Koalas).

These docs describe only the two code repositories from the GitLab group [koalas/2vs2_soccer](https://git.markdorf-robotics.de/koalas/2vs2_soccer):

- [teensy_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/teensy_code) — Teensy 4.0: tactics, sensing, drives
- [esp32_code](https://git.markdorf-robotics.de/koalas/2vs2_soccer/esp32_code) — ESP32-S3: position from radar/BNO055, ESP-NOW to the partner robot

The German version lives in the sibling repository `2vs2-soccer-docs-de`.

## Build

```bash
pip install -r requirements.txt
mkdocs serve    # local preview at http://127.0.0.1:8000
mkdocs build    # static site into site/
```

The website is built and published to GitHub Pages automatically (workflow `.github/workflows/deploy-pages.yml`).
