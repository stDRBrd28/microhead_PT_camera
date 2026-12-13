# 旧版（v1–v5）

| フォルダ | 版 |
|---|---|
| `v1/` | `micro_ptz.py` |
| `v2/` … `v5/` | `micro_ptz_vN.py` |

各フォルダにあるのは CAD スクリプト、ビューアのテンプレート、干渉チェックの記録（`interference*.txt`）です。STEP・STL・パーツ JSON・ビューア HTML は git に入れていません。必要なら各スクリプトで作り直せます（出力先はそれぞれのフォルダ。`MICROPTZ_OUT` で変更可）。

```powershell
& "C:/Program Files/FreeCAD 0.18/bin/FreeCADCmd.exe" old/v5/micro_ptz_v5.py
python build_viewer.py <node_modules/three> old/v5/micro_ptz_v5_parts.json old/v5/viewer_v5_template.html old/v5/viewer_v5.html
```

（コマンドは `cad/` で実行）
