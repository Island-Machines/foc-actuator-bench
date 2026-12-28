"""Shared event handling for the offscreen simulator tests."""

import time


def pump(app, seconds, until=None):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        if until and until():
            return True
        time.sleep(0.005)
    return bool(until and until())


def connect(win, app, scenario):
    setup = win.setup_page
    setup.kv.setValue(100)
    setup.gear.setValue(9)
    setup.max_current.setValue(10)
    setup.next_button.click()
    page = win.connect_page
    page.mode.setCurrentIndex(page.mode.findData("simulator"))
    page.scenario.setCurrentIndex(page.scenario.findData(scenario))
    page.connect_button.click()
    assert pump(app, 10, lambda: win.connected), page.status_text.text()
    page.proceed_button.click()
    assert pump(app, 5, lambda: len(win.measure_page.buffer) > 20)
