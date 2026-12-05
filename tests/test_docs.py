"""The guide has to match the program: every command in it must parse, every link must resolve."""

import json
import re
import shlex
from dataclasses import fields
from pathlib import Path

import pytest

from microbot.cli import build_parser
from microbot.sim import Sim, SimConfig

ROOT = Path(__file__).resolve().parent.parent
PAGES = [ROOT / "README.md"] + sorted((ROOT / "docs").glob("*.md")) + [ROOT / "examples" / "README.md"]


def commands():
    out = []
    for page in PAGES:
        for line in page.read_text().splitlines():
            for m in re.finditer(r"python -m microbot ([^`|]*)", line):
                text = m.group(1).strip().rstrip(".,:;)")
                if text and "<command>" not in text:
                    out.append((page.name, text))
    return out


@pytest.mark.parametrize("page,text", commands(), ids=lambda v: v if len(v) < 60 else v[:60])
def test_every_command_in_the_guide_parses(page, text):
    parser = build_parser()
    parser.add_argument("--debug", action="store_true")
    args = shlex.split(text)
    if args[-1] == "-h":
        args = args[:-1]
        if not args:
            return
        assert args[0] in parser._subparsers._group_actions[0].choices
        return
    try:
        parser.parse_args(args)
    except SystemExit:
        pytest.fail(f"{page}: `python -m microbot {text}` is not a valid command")


def test_links_between_pages_resolve():
    for page in PAGES:
        for target in re.findall(r"\]\(([^)#]+)(?:#[^)]*)?\)", page.read_text()):
            if target.startswith("http"):
                continue
            assert (page.parent / target).exists(), f"{page.name} links to missing {target}"


def test_example_settings_load_and_run():
    names = {f.name for f in fields(SimConfig)}
    files = sorted((ROOT / "examples").glob("*.json"))
    assert len(files) >= 4
    for f in files:
        over = json.loads(f.read_text())
        assert set(over) <= names, f"{f.name} has unknown settings"
        sim = Sim(SimConfig(**over), "follow")
        sim.reset(1)
        sim.step([0.5, 0.5])


def test_settings_named_in_the_guide_exist():
    names = {f.name for f in fields(SimConfig)}
    text = (ROOT / "docs" / "2-laptop.md").read_text()
    table = text[text.index("| Setting | Meaning | Default |"):]
    table = table[:table.index("\n\n")]
    for cell in re.findall(r"^\| ([^|]+) \|", table, flags=re.M)[2:]:
        for name in re.findall(r"`(\w+)`", cell):
            assert name in names, f"2-laptop.md lists a sim setting that does not exist: {name}"


def test_config_values_named_in_the_guide_exist():
    nano = (ROOT / "firmware" / "nano" / "config.h").read_text()
    cam = (ROOT / "firmware" / "esp32cam" / "config.h").read_text()
    guide = "".join(p.read_text() for p in PAGES)
    for name in set(re.findall(r"`((?:MOTOR|DRIVER|BOARD|CAM|WIFI|LOCK|AUTORUN|MIN|LINK|N)_[A-Z0-9_]+)", guide)):
        assert name in nano or name in cam, f"the guide mentions {name}, which is in neither config.h"
