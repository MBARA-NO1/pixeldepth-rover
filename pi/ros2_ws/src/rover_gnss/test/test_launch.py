"""gnss.launch.py が組み立てるノードの確認（受信機なしで動く）。"""
import importlib.util
import os

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction

HERE = os.path.dirname(__file__)
PKG = os.path.dirname(HERE)


def _load():
    spec = importlib.util.spec_from_file_location(
        'gnss_launch', os.path.join(PKG, 'launch', 'gnss.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _nodes(mod, **args):
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            ctx.launch_configurations[entity.name] = args.get(
                entity.name, ''.join(s.perform(ctx) for s in entity.default_value))
    opaque = [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]
    container = opaque.execute(ctx)[0]
    return container._ComposableNodeContainer__composable_node_descriptions


def _names(nodes):
    return [''.join(s.perform(LaunchContext()) for s in n.node_name) for n in nodes]


def test_gnss_only(monkeypatch, tmp_path):
    mod = _load()
    monkeypatch.setattr(mod, 'get_package_share_directory', lambda _: PKG)
    nodes = _nodes(mod)
    assert _names(nodes) == ['ublox_dgnss', 'ublox_nav_sat_fix_hp']


def test_ntrip_needs_params_file(monkeypatch, tmp_path):
    mod = _load()
    monkeypatch.setattr(mod, 'get_package_share_directory', lambda _: PKG)
    with pytest.raises(RuntimeError, match='ntrip.yaml'):
        _nodes(mod, ntrip='true', ntrip_params=str(tmp_path / 'ntrip.yaml'))
    f = tmp_path / 'ntrip.yaml'
    f.write_text(open(os.path.join(PKG, 'config', 'ntrip.example.yaml')).read())
    nodes = _nodes(mod, ntrip='true', ntrip_params=str(f))
    assert _names(nodes) == ['ublox_dgnss', 'ublox_nav_sat_fix_hp', 'ntrip_client']


@pytest.mark.parametrize('name', ['ublox_f9p.yaml', 'ntrip.example.yaml'])
def test_config_yaml(name):
    data = yaml.safe_load(open(os.path.join(PKG, 'config', name)))
    params = data['/**']['ros__parameters']
    assert params
    if name == 'ublox_f9p.yaml':
        assert params['DEVICE_FAMILY'] == 'F9P'
        assert params['CFG_RATE_MEAS'] * params['CFG_RATE_NAV'] == 200
