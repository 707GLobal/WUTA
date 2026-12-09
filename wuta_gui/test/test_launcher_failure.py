"""Startup failures before WUTA_RUN_DIR must remain visible and recoverable."""
import json
import sys

import pytest

from wuta_gui.core.launcher import Launcher


@pytest.mark.parametrize('exit_code', [0, 1])
def test_early_exit_keeps_log_and_updates_state(tmp_path, monkeypatch, exit_code):
    launcher = Launcher(str(tmp_path))
    error = 'CAN interface vcan0 is missing. Create it with:'
    monkeypatch.setattr(launcher, '_build_command', lambda _: [
        sys.executable, '-u', '-c', f'print({error!r}); raise SystemExit({exit_code})'])
    assert launcher.launch({})
    launcher.log_thread.join(timeout=5)
    assert not launcher.log_thread.is_alive()
    state = json.loads((tmp_path / '.wuta_gui_state.json').read_text())
    assert state['status'] == 'stopped'
    assert state['exit_code'] == exit_code
    assert error in __import__('pathlib').Path(state['log_file']).read_text()
    assert launcher.last_error == (error if exit_code else '')


def test_runtime_log_keeps_bootstrap_diagnostics(tmp_path, monkeypatch):
    launcher = Launcher(str(tmp_path))
    run_dir = tmp_path / 'run'
    script = f'print("early diagnostic"); print("WUTA_RUN_DIR={run_dir}"); print("node output")'
    monkeypatch.setattr(launcher, '_build_command', lambda _: [sys.executable, '-u', '-c', script])
    assert launcher.launch({})
    launcher.log_thread.join(timeout=5)
    assert not launcher.log_thread.is_alive()
    assert 'early diagnostic' in __import__('pathlib').Path(launcher.bootstrap_log_file).read_text()
    assert 'node output' in (run_dir / 'sim_modules/gui.log').read_text()
    assert launcher.log_file == str(run_dir / 'sim_modules/gui.log')
