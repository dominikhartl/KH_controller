# UI regression checks

`test_ui.cjs` runs the actual HTML, JavaScript and bundled Chart.js in Chromium. It replaces only the device WebSocket and diagnostic-report boundary. All requests are served from local fixtures; it does not contact hardware.

Requires Node 20+ and Playwright available to Node. Run:

```sh
node Firmware/test/ui/test_ui.cjs
```

Set `NODE_PATH` if Playwright is supplied by a separate runtime. Set `CHROMIUM_PATH` for an existing Chromium executable; otherwise Playwright uses its installed browser. Optional `SCREENSHOT_DIR` saves the populated System screen. These tests require permission to launch the isolated browser process on macOS.

Host tests:

```sh
python3 Firmware/test/ui/test_freshness.py
c++ -std=c++11 -I Firmware/src Firmware/test/ui/test_validation.cpp -o /tmp/kh-ui-validation
/tmp/kh-ui-validation
c++ -std=c++11 -I Firmware/src Firmware/test/ui/test_operation.cpp -o /tmp/kh-ui-operation
/tmp/kh-ui-operation
```

Also run existing Activity tests, Python regressions, `pio test -d Firmware -e native`, and `pio run -d Firmware -e serial`. Build does not upload. Device acceptance and history-preserving deployment are documented in the UI implementation plan.
