"""
Generate firmware config.h, simulation/sim_params.py, and simulation/sim_params.js
from the single source of truth: params.json.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
PARAMS_PATH = os.path.join(ROOT, "params.json")


def flatten_macros(obj, prefix="SC"):
    lines = []
    for k, v in obj.items():
        name = f"{prefix}_{k.upper()}"
        if isinstance(v, dict):
            lines.extend(flatten_macros(v, name))
        elif isinstance(v, bool):
            lines.append((name, "1" if v else "0"))
        elif isinstance(v, int):
            lines.append((name, str(v)))
        elif isinstance(v, float):
            lines.append((name, f"{v:.6f}f"))
        elif isinstance(v, str):
            lines.append((name, f'"{v}"'))
    return lines


def generate():
    with open(PARAMS_PATH, "r", encoding="utf-8") as f:
        params = json.load(f)

    # 1. Generate config.h
    macros = flatten_macros(params)
    h_lines = [
        "#pragma once",
        "// AUTO-GENERATED FROM params.json BY gen_config.py — DO NOT EDIT DIRECTLY",
        "",
    ]
    for name, val in macros:
        h_lines.append(f"#define {name} ({val})")
    h_lines.append("")
    config_h_path = os.path.join(ROOT, "config.h")
    with open(config_h_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(h_lines))

    # 2. Generate simulation/sim_params.py
    sim_dir = os.path.join(ROOT, "simulation")
    os.makedirs(sim_dir, exist_ok=True)
    py_path = os.path.join(sim_dir, "sim_params.py")
    with open(py_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("# AUTO-GENERATED FROM params.json BY gen_config.py — DO NOT EDIT DIRECTLY\n")
        f.write("import json\n\n")
        f.write("PARAMS = json.loads(r'''" + json.dumps(params, indent=2) + "''')\n")

    # 3. Generate simulation/sim_params.js
    js_path = os.path.join(sim_dir, "sim_params.js")
    with open(js_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("// AUTO-GENERATED FROM params.json BY gen_config.py — DO NOT EDIT DIRECTLY\n")
        f.write("window.SC_PARAMS = " + json.dumps(params, indent=2) + ";\n")

    print(f"Generated {config_h_path} ({len(macros)} macros), {py_path}, {js_path}")


if __name__ == "__main__":
    generate()
