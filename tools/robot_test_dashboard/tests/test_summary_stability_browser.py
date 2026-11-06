"""Optional browser regression: values update without removing summary nodes.

Run with Playwright installed and Chromium available (or system Google Chrome).
The server and database are isolated from the user's running dashboard.
"""
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import time
from urllib.request import urlopen

import pytest

from domain import new_record
from storage import Store


APP = Path(__file__).resolve().parents[1] / 'app.py'


def test_score_updates_keep_summary_nodes_mounted(tmp_path, scenario):
    playwright = pytest.importorskip('playwright.sync_api')
    store = Store(tmp_path / 'browser.sqlite3')
    record = new_record(scenario, '8')
    store.save(record)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    app_path = Path(os.environ.get('CBR_BROWSER_TEST_APP', APP))
    with (tmp_path / 'server.log').open('w') as log:
        server = subprocess.Popen(
            [sys.executable, '-m', 'streamlit', 'run', str(app_path),
             '--server.address', '127.0.0.1', '--server.port', str(port),
             '--server.headless', 'true', '--browser.gatherUsageStats', 'false'],
            cwd=APP.parent, stdout=log, stderr=subprocess.STDOUT,
            env={**os.environ, 'ROBOT_TEST_DB': str(store.path)})
    try:
        base = f'http://127.0.0.1:{port}'
        deadline = time.monotonic() + 20
        while True:
            try:
                with urlopen(base + '/_stcore/health', timeout=.5) as response:
                    if response.status == 200:
                        break
            except OSError:
                if time.monotonic() > deadline or server.poll() is not None:
                    pytest.fail((tmp_path / 'server.log').read_text())
                time.sleep(.1)
        with playwright.sync_playwright() as p:
            executable = os.environ.get('PLAYWRIGHT_CHROMIUM_EXECUTABLE') or shutil.which('google-chrome')
            browser = p.chromium.launch(executable_path=executable, args=['--no-sandbox'])
            page = browser.new_page(viewport={'width': 1440, 'height': 1000})
            page.goto(base + '/?tela=resultado&teste=' + record['id'])
            summary = page.locator('.st-key-result_summary')
            metrics = summary.locator('[data-testid="stMetricValue"]')
            playwright.expect(metrics).to_have_count(3)
            task = page.locator('.st-key-task_grid').get_by_role('checkbox').nth(20)
            task.focus()
            page.wait_for_timeout(300)
            name = task.get_attribute('aria-label')
            page.evaluate('''name => {
                const summary = document.querySelector('.st-key-result_summary');
                const saved = document.querySelector('.st-key-save_status');
                const nodes = [summary, ...summary.querySelectorAll('[data-testid="stMetric"]'),
                               saved, saved.querySelector('[data-testid="stCaptionContainer"]')];
                window.benchMounts = {disconnects:0, emptySummary:0, positions:[]};
                window.benchObserver = new MutationObserver(() => {
                    if (nodes.some(node => !node || !node.isConnected)) window.benchMounts.disconnects++;
                    if (summary.querySelectorAll('[data-testid="stMetric"]').length !== 3)
                        window.benchMounts.emptySummary++;
                });
                window.benchObserver.observe(document.body, {subtree:true, childList:true});
                window.benchSampler = setInterval(() => {
                    const input = [...document.querySelectorAll('input')].find(e => e.getAttribute('aria-label') === name);
                    const main = document.querySelector('[data-testid="stMain"]');
                    if (input) window.benchMounts.positions.push({y:input.getBoundingClientRect().y, scroll:main.scrollTop});
                },16);
            }''', name)
            initial = metrics.first.inner_text()
            task.press('Space')
            playwright.expect(metrics.first).not_to_have_text(initial)
            page.wait_for_timeout(800)
            evidence = page.evaluate('''() => {
                clearInterval(window.benchSampler);
                window.benchObserver.disconnect();
                return window.benchMounts;
            }''')
            assert evidence['disconnects'] == 0, evidence
            assert evidence['emptySummary'] == 0, evidence
            positions = evidence['positions']
            assert max(p['scroll'] for p in positions) - min(p['scroll'] for p in positions) <= 2
            assert max(p['y'] for p in positions) - min(p['y'] for p in positions) <= 2
            saved = store.latest(record['id'])
            assert metrics.first.inner_text() == f"{saved['score']['total']:g}"
            assert f"revisão {saved['revision']}" in page.locator('.st-key-save_status').inner_text()
            elapsed = page.get_by_role('spinbutton', name='Tempo consumido (segundos)', exact=True)
            elapsed.fill('125')
            elapsed.press('Tab')
            playwright.expect(metrics.nth(2)).to_have_text('2.08 min')
            assert store.latest(record['id'])['score']['elapsed_s'] == 125
            browser.close()
    finally:
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()
            server.wait(timeout=5)
