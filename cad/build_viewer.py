"""Assemble a self-contained viewer HTML from a template, three.js r128 and the part JSON.

usage: python build_viewer.py <node_modules/three> [parts.json] [template.html] [out.html]
  (npm install three@0.128.0)
  v6: python make_viewer_v6.py <three>   (fills the template, then calls this)
  old versions (paths relative to cad/):
  v1: python build_viewer.py <three> old/v1/micro_ptz_parts.json old/v1/viewer_template.html old/v1/viewer.html
  v2: python build_viewer.py <three> old/v2/micro_ptz_v2_parts.json old/v2/viewer_v2_template.html old/v2/viewer_v2.html
"""
import os
import sys

here = os.path.dirname(os.path.abspath(__file__))
three_dir = sys.argv[1]
data_json = sys.argv[2] if len(sys.argv) > 2 else "micro_ptz_v6_parts.json"
template = sys.argv[3] if len(sys.argv) > 3 else "viewer_v6_template.html"
out = sys.argv[4] if len(sys.argv) > 4 else "viewer_v6.html"


def read(p):
    with open(p if os.path.isabs(p) else os.path.join(here, p), encoding="utf-8") as f:
        return f.read()


html = read(template)
html = html.replace("/*THREE*/", read(os.path.join(three_dir, "build", "three.min.js")), 1)
html = html.replace("/*ORBIT*/", read(os.path.join(three_dir, "examples", "js", "controls", "OrbitControls.js")), 1)
html = html.replace("/*DATA*/", read(data_json), 1)
out_path = os.path.join(here, out)
with open(out_path, "w", encoding="utf-8") as f:
    f.write(html)
print(out, os.path.getsize(out_path), "bytes")
