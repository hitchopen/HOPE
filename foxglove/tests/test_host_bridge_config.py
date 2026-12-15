from pathlib import Path
import importlib.util
import os
import subprocess
import pytest
import yaml
import re

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('host_bridge_config', ROOT/'foxglove/laptop/host_bridge_config.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_host_endpoint_preserves_exact_control_boundary():
    source = (ROOT/'foxglove/a3/bridge_params_control.yaml').read_text()
    original = yaml.safe_load(source)['/**']['ros__parameters']
    params = module.host_config(source)['/**']['ros__parameters']
    assert params['address'] == '127.0.0.1' and params['port'] == 8767
    for key in ['service_whitelist', 'param_whitelist', 'capabilities']:
        assert params[key] == original[key]
    assert params['client_topic_whitelist'] == original['client_topic_whitelist'] + ['^/hope/operator/keyboard_walk$']
    assert '^/hope/live/.*' in params['topic_whitelist']
    assert 'display_subscription_nice' not in params
    assert 'display_ball_marker_hz' not in params
    assert module.host_config(yaml.safe_dump(module.host_config(source))) == module.host_config(source)


def test_live_scene_has_no_hdu_bridge_route():
    for name in ['bridge_params.yaml', 'bridge_params_control.yaml']:
        p = yaml.safe_load((ROOT/'foxglove/a3'/name).read_text())['/**']['ros__parameters']
        rules = p['topic_whitelist']
        assert not any(re.fullmatch(rule, '/hope/live/scene') for rule in rules)
        assert any(re.fullmatch(rule, '/hope/runner/mode') for rule in rules)


@pytest.mark.parametrize('first,later,field,restarts', [
    # Boot race: the robot NIC comes up after the bridge chose the Wi-Fi source.
    ('10.44.165.132', '192.168.0.233', '', 1),
    # A bridge already on the configured address is never restarted, whatever the route does later.
    ('192.168.0.233', '10.44.165.132', '', 0),
    # The field VM watcher owns its children.
    ('10.44.165.132', '192.168.0.233', '192.168.0.126', 0)])
def test_actual_launcher_restarts_only_when_the_robot_route_reaches_the_configured_address(
        tmp_path, first, later, field, restarts):
    home, root, bin_dir = tmp_path / 'home', tmp_path / 'root', tmp_path / 'bin'
    receipt = home / '.config/hope-foxglove/laptop-runtime.env'
    receipt.parent.mkdir(parents=True)
    receipt.write_text('HOPE_LIFECYCLE_HDU_IP=192.168.0.126\nHOPE_LIFECYCLE_LAPTOP_IP=192.168.0.233\n'
                       f'HOPE_LIFECYCLE_ROOT={root}\n')
    wrapper = root / 'hope_ws/install/hope_bringup/lib/hope_bringup/with_fastdds_unicast.sh'
    wrapper.parent.mkdir(parents=True)
    (root / 'hope_ws/install/local_setup.bash').write_text('')
    (root / 'foxglove/laptop').mkdir(parents=True)
    (root / 'foxglove/laptop/host_bridge_config.py').write_text('')
    # Stands in for the running bridge: record the chosen peers, then move the robot route.
    wrapper.write_text('#!/bin/bash\nprintf "%s\\n" "$*" > "$TEST_DIR/args"\n'
                       'printf "%s" "$TEST_LATER" > "$TEST_DIR/src"\nsleep 5\n')
    bin_dir.mkdir()
    (bin_dir / 'ip').write_text('#!/bin/bash\nprintf "192.168.0.126 dev eth0 src %s uid 1000\\n" "$(cat "$TEST_DIR/src")"\n')
    (bin_dir / 'systemctl').write_text('#!/bin/bash\nprintf "%s\\n" "$*" >> "$TEST_DIR/systemctl"\n')
    for stub in [wrapper, bin_dir / 'ip', bin_dir / 'systemctl']:
        stub.chmod(0o755)
    (tmp_path / 'src').write_text(first)
    source = (ROOT / 'foxglove/helpers/hope-host-bridge').read_text()
    assert 'source /opt/ros/jazzy/setup.bash\n' in source
    launcher = tmp_path / 'hope-host-bridge'
    launcher.write_text(source.replace('source /opt/ros/jazzy/setup.bash\n', ''))
    env = {'HOME': str(home), 'PATH': f'{bin_dir}:{os.environ["PATH"]}', 'TEST_DIR': str(tmp_path),
           'TEST_LATER': later, 'XDG_RUNTIME_DIR': str(tmp_path / 'run')}
    if field:
        env.update(HOPE_FIELD_HDU_IP=field, HOPE_FIELD_LAPTOP_IP='192.168.0.233')
    result = subprocess.run(['bash', str(launcher)], capture_output=True, text=True, timeout=15, env=env)
    assert result.returncode == 0, result.stderr
    assert f'--peer 192.168.0.126 --peer {first} --' in (tmp_path / 'args').read_text()
    calls = (tmp_path / 'systemctl').read_text().splitlines() if (tmp_path / 'systemctl').exists() else []
    assert calls == ['--user try-restart --no-block hope-host-bridge.service'] * restarts
