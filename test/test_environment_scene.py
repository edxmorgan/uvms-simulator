"""Static scene integration: shared URDF, frames, geometry and provenance."""
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import trimesh
import xacro


ROOT = Path(__file__).resolve().parents[1]
BUNDLE = ROOT / 'description/scenes/pipeline'
BUNDLES = [ROOT / 'description/scenes' / name for name in ('modern_ship', 'pipeline', 'pipe_tank')]
spec = importlib.util.spec_from_file_location('scene_import', ROOT / 'tools/import_stonefish_scene.py')
IMPORTER = importlib.util.module_from_spec(spec)
spec.loader.exec_module(IMPORTER)


def expand(scene=''):
    doc = xacro.parse(f'''<robot name="scene" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="{ROOT / 'description/xacro/world.xacro'}"/>
      <xacro:sim_world world_frame="world" scene_file="{scene}"/>
    </robot>''')
    xacro.process_doc(doc)
    return ET.fromstring(doc.toxml())



def test_default_environment_is_preserved():
    root = expand()
    assert {l.get('name') for l in root.findall('link')} == {
        'world', 'world_bottom', 'bathymetry_shipwreck', 'bathymetry_seafloor', 'base_link'}
    assert float(root.find("joint[@name='world_bottom_joint']/origin").get('xyz').split()[2]) == -8


def transform(xyz, rpy):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    m[:3, 3] = xyz
    return m


@pytest.mark.parametrize('bundle', BUNDLES, ids=lambda p:p.name)
def test_imported_geometry_alignment_and_frame_conversion(bundle):
    root = expand(bundle / 'world.xacro')
    text, _ = IMPORTER.expand_object_includes((bundle/'source.scn.template').read_text(),
        lambda p:(bundle/'source_includes'/p).read_text())
    source = ET.fromstring(text)
    meta = json.loads((bundle / 'manifest.json').read_text())
    flip = np.diag([1., -1., -1., 1.])
    included = [obj for i, obj in enumerate(source.findall('static'))
                if i not in meta.get('excluded_static_indices', [])]
    for record, upstream in zip(meta['objects'], included, strict=True):
        link = root.find(f"link[@name='{record['name']}']")
        joint = next(j for j in root.findall('joint') if j.find('child').get('link') == record['name'])
        origin = joint.find('origin')
        world = transform(np.fromstring(origin.get('xyz'), sep=' '), np.fromstring(origin.get('rpy'), sep=' '))
        original = upstream.find('world_transform')
        expected = flip @ transform(np.fromstring(original.get('xyz'), sep=' '), np.fromstring(original.get('rpy'), sep=' '))
        expected[2, 3] += meta.get('vertical_offset_m', 0.) + record.get('placement_offset_z_m', 0.)
        expected[:3, 3] += record.get('placement_offset_xyz_m', [0., 0., 0.])
        np.testing.assert_allclose(world, expected, atol=1e-12)
        meshes = []
        for kind in ('visual', 'collision'):
            node = link.find(kind)
            path = Path(node.find('geometry/mesh').get('filename').removeprefix('file://'))
            assert path.is_file()
            mesh = trimesh.load(path, force='mesh', process=False)
            assert len(mesh.faces) and np.isfinite(mesh.vertices).all()
            o = node.find('origin')
            mesh.apply_transform(world @ transform(np.fromstring(o.get('xyz'), sep=' '), np.fromstring(o.get('rpy'), sep=' ')))
            meshes.append(mesh)
        # Material/UV conversion must not change even one collision triangle.
        np.testing.assert_allclose(meshes[0].triangles, meshes[1].triangles, atol=1e-12)
    assert not root.findall("link[@name='bathymetry_shipwreck']")
