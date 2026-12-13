"""Assemble a self-contained viewer HTML from a template, three.js r128 and the part JSON.

usage: python build_viewer.py <node_modules/three> [parts.json] [template.html] [out.html]
  (npm install three@0.128.0)
  v1: python build_viewer.py <three>   (defaults)
  v2: python build_viewer.py <three> micro_ptz_v2_parts.json viewer_v2_template.html viewer_v2.html
"""
import os
import sys

here = os.path.dirname(os.path.abspath(__file__))
three_dir = sys.argv[1]
data_json = sys.argv[2] if len(sys.argv) > 2 else "micro_ptz_parts.json"
template = sys.argv[3] if len(sys.argv) > 3 else "viewer_template.html"
out = sys.argv[4] if len(sys.argv) > 4 else "viewer.html"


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
