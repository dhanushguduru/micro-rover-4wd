"""Build a self-contained static MuJoCo WASM web bundle for browser / GitHub Pages."""

import argparse
import os
import shutil
import xml.etree.ElementTree as ET

from arena_builder import MESHES_DIR
from arena_builder import build_arena_spec
import mujoco

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(SIM_DIR, 'web')


def normalize_xml_for_wasm(xml_text: str) -> str:
  """Strip MuJoCo 4.x-only attributes so mujoco-js (3.x WASM) parses cleanly."""
  root = ET.fromstring(xml_text)

  for tex in root.findall('./asset/texture'):
    tex.attrib.pop('colorspace', None)

  for mesh in root.findall('./asset/mesh'):
    mesh.attrib.pop('content_type', None)

  for gen in root.findall('./actuator/general'):
    if gen.attrib.get('input') == 'vel':
      gen.tag = 'velocity'
      for k in ('input', 'biastype', 'biasprm', 'gainprm'):
        gen.attrib.pop(k, None)
      gen.attrib['kv'] = '0.05'

  ET.indent(root, space='  ')
  return ET.tostring(root, encoding='unicode') + '\n'


def export_site(out_dir: str) -> None:
  out_dir = os.path.abspath(out_dir)
  meshes_out = os.path.join(out_dir, 'meshes')
  os.makedirs(meshes_out, exist_ok=True)

  shutil.copy2(os.path.join(WEB_DIR, 'index.html'), os.path.join(out_dir, 'index.html'))

  stl_files = sorted(f for f in os.listdir(MESHES_DIR) if f.lower().endswith('.stl'))
  for fname in stl_files:
    shutil.copy2(os.path.join(MESHES_DIR, fname), os.path.join(meshes_out, fname))

  spec = build_arena_spec(include_course=True, meshdir='meshes')
  xml_text = normalize_xml_for_wasm(spec.to_xml())
  scene_path = os.path.join(out_dir, 'scene.xml')
  with open(scene_path, 'w', encoding='utf-8') as f:
    f.write(xml_text)

  model = mujoco.MjModel.from_xml_path(scene_path)
  print(
      f'Exported browser bundle to {out_dir}: '
      f'{model.nbody} bodies, {model.ngeom} geoms, {model.nu} actuators, {len(stl_files)} meshes'
  )


def main() -> None:
  parser = argparse.ArgumentParser(description='Export static MuJoCo browser site.')
  parser.add_argument(
      '--out',
      default=os.path.join(SIM_DIR, '_site'),
      help='Output directory for static site artifact.',
  )
  args = parser.parse_args()
  export_site(args.out)


if __name__ == '__main__':
  main()
