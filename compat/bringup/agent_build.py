"""Retain only reviewed r16 agent functions. Drop all raw serial and motion code."""

from pathlib import Path
import sys

p = Path(sys.argv[1])
s = p.read_text()


def part(a, b):
    return s[s.index(a) : s.index(b, s.index(a))]


body = (
    '"""r16 只读装机代理。通过 robotd IPC 读取启动寄存器与最近反馈。"""\n'
    + part("import argparse", "class Bus:")
    + part("class Ctx:", "def open_bus(")
    + part("def op_hello", "def robotd_params_path")
    + part("def read_all", "def write_reg")
    + part("def joint_list", "OPS =")
)
body += Path(__file__).with_name("agent_ops.py.in").read_text()
body += """

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--replay",action="store_true")
    Ctx.replay=ap.parse_args().replay
    Ctx.config,Ctx.cfg_path=load_config("~/r16-ro/current/robotd.toml")
""" + s[s.index("    out = sys.stdout", s.index("def main():")) :]
body = (
    body.replace("保护电流（9 位，单位同电流）", "保护电流（比例待核实）")
    .replace("目标电流（=0 无力）", "目标电流（原始计数）")
    .replace("（=0 停）", "（原始计数）")
)
p.write_text(body)
