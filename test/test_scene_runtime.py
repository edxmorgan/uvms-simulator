from pathlib import Path
from types import SimpleNamespace as NS
import xml.etree.ElementTree as ET

from bringup.scene_runtime import SceneParticipant, replace_environment, is_environment

ROOT = Path(__file__).resolve().parents[1]

class Node:
    def create_service(self, *args):
        return None


def send(p, command, revision=1, description='new'):
    return p.handle(NS(command=command, revision=revision, robot_description=description),
                    NS(success=False, message='', revision=0))


def test_scene_handoff_requires_matching_hold_and_prepare():
    commits = []
    p = SceneParticipant(Node(), lambda d:d, commits.append)
    assert not send(p, 'commit').success
    assert send(p, 'hold').success
    assert not send(p, 'release').success
    assert send(p, 'prepare').success
    assert send(p, 'commit').success
    assert send(p, 'commit').success
    assert commits == ['new']
    assert send(p, 'verify').success
    assert send(p, 'release').success
    assert not p.held
    assert not send(p, 'commit').success
    assert send(p, 'hold', 2).success
    assert not send(p, 'prepare', 1).success
    assert not send(p, 'hold', 1).success
    assert commits == ['new']


def test_failed_prepare_or_commit_never_releases():
    def fail(_):
        raise ValueError('geometry unavailable')
    for prepare, commit in [(fail, lambda _:None), (lambda d:d, fail)]:
        p = SceneParticipant(Node(), prepare, commit)
        send(p, 'hold'); send(p, 'prepare'); send(p, 'commit')
        assert p.held
        assert not send(p, 'release').success
        assert p.committed == 0


def test_scene_replacement_preserves_robot_and_uses_stable_geometry_frames():
    original = '<robot name="robot"><link name="world"/><link name="robot_1_base_link"/><link name="bathymetry_old"/><joint name="old" type="fixed"><parent link="world"/><child link="bathymetry_old"/></joint></robot>'
    world = ROOT/'description/xacro/world.xacro'
    a = replace_environment(original, ROOT/'description/scenes/pipeline/world.xacro', 'world', 1, world)
    b = replace_environment(a, ROOT/'description/scenes/modern_ship/world.xacro', 'world', 2, world)
    c = replace_environment(b, ROOT/'description/scenes/pipeline/world.xacro', 'world', 3, world)
    def links(text):
        return {l.get('name') for l in ET.fromstring(text).findall('link')}
    assert links(a) == links(c)
    assert links(a) & links(b) == {'world', 'robot_1_base_link'}
    assert 'bathymetry_old' not in links(a)
    assert len([n for n in links(a) if is_environment(n)]) == 4
