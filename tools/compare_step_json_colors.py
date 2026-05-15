#!/usr/bin/env python3
import argparse
import json
import re
import sys
from collections import defaultdict


FLOAT_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[Ee][-+]?\d+)?")
REF_RE = re.compile(r"#(\d+)")


def extract_refs(record):
    return [int(value) for value in REF_RE.findall(record)]


def read_step_string(record):
    start = record.find("'")
    if start < 0:
        return ""

    pos = start + 1
    raw = []
    while pos < len(record):
        ch = record[pos]
        if ch == "'":
            if pos + 1 < len(record) and record[pos + 1] == "'":
                raw.append("'")
                pos += 2
                continue
            return decode_step_string("".join(raw))
        raw.append(ch)
        pos += 1
    return ""


def decode_step_string(text):
    result = []
    pos = 0
    while pos < len(text):
        marker = text[pos:pos + 4]
        if marker in ("\\X2\\", "\\X4\\"):
            width = 8 if marker == "\\X4\\" else 4
            pos += 4
            while pos + width <= len(text) and text[pos:pos + 4] != "\\X0\\":
                try:
                    result.append(chr(int(text[pos:pos + width], 16)))
                except ValueError:
                    break
                pos += width
            if text[pos:pos + 4] == "\\X0\\":
                pos += 4
            continue

        result.append(text[pos])
        pos += 1
    return "".join(result)


def is_auto_or_generic_name(name):
    if not name:
        return True
    if name.startswith("=>[") or name.startswith("["):
        return True
    if all(ch.isdigit() or ch in "._-:" for ch in name):
        return True
    return name in {
        "Shape", "Compound", "CSolid", "Solid", "Shell",
        "Face", "Wire", "Edge", "Vertex",
    }


def rgb_to_hex(values):
    channels = []
    for value in values:
        value = max(0.0, min(1.0, value))
        channels.append(int(value * 255.0 + 0.5))
    return "#{:02X}{:02X}{:02X}".format(*channels)


def read_colour_rgb(record):
    if not record.startswith("COLOUR_RGB"):
        return None

    pos = record.find("'")
    if pos < 0:
        return None
    pos = record.find("'", pos + 1)
    if pos < 0:
        return None

    values = [float(match.group(0)) for match in FLOAT_RE.finditer(record[pos + 1:])]
    if len(values) < 3:
        return None
    return rgb_to_hex(values[:3])


def iter_step_records(step_text):
    pos = 0
    while True:
        hash_pos = step_text.find("#", pos)
        if hash_pos < 0:
            return

        id_pos = hash_pos + 1
        if id_pos >= len(step_text) or not step_text[id_pos].isdigit():
            pos = id_pos
            continue

        entity_id = 0
        while id_pos < len(step_text) and step_text[id_pos].isdigit():
            entity_id = entity_id * 10 + ord(step_text[id_pos]) - ord("0")
            id_pos += 1

        while id_pos < len(step_text) and step_text[id_pos].isspace():
            id_pos += 1
        if id_pos >= len(step_text) or step_text[id_pos] != "=":
            pos = id_pos
            continue

        record_start = id_pos + 1
        record_end = step_text.find(";", record_start)
        if record_end < 0:
            return

        yield entity_id, step_text[record_start:record_end].strip()
        pos = record_end + 1


def resolve_color(entity_id, refs_by_entity, colors_by_entity):
    stack = [entity_id]
    visited = set()
    while stack:
        current = stack.pop()
        if current in visited:
            continue
        visited.add(current)

        color = colors_by_entity.get(current)
        if color:
            return color

        for ref in refs_by_entity.get(current, ()):
            if ref not in visited:
                stack.append(ref)
    return None


def parse_step_solid_colors(step_path):
    text = open(step_path, "r", encoding="utf-8", errors="ignore").read()

    refs_by_entity = {}
    colors_by_entity = {}
    solid_names = {}
    solid_order = []
    styled_links = []

    for entity_id, record in iter_step_records(text):
        refs = extract_refs(record)
        if refs:
            refs_by_entity[entity_id] = refs

        color = read_colour_rgb(record)
        if color:
            colors_by_entity[entity_id] = color

        if record.startswith("MANIFOLD_SOLID_BREP"):
            name = read_step_string(record)
            if not is_auto_or_generic_name(name):
                solid_names[entity_id] = name
                solid_order.append(entity_id)
        elif record.startswith("STYLED_ITEM") and len(refs) >= 2:
            target = refs[-1]
            for style_ref in refs[:-1]:
                styled_links.append((style_ref, target))

    solid_colors = {}
    for style_ref, target in styled_links:
        if target not in solid_names:
            continue
        color = resolve_color(style_ref, refs_by_entity, colors_by_entity)
        if color:
            solid_colors[target] = color

    expected = []
    for solid_id in solid_order:
        color = solid_colors.get(solid_id)
        if color:
            expected.append({
                "solid_id": solid_id,
                "name": solid_names[solid_id],
                "color": color,
            })
    return expected


def collect_json_face_groups(node, groups):
    children = node.get("children") or []
    face_children = [
        child for child in children
        if isinstance(child, dict) and child.get("type") == "Face"
    ]
    if face_children:
        colors = {
            str(child.get("color", "")).upper()
            for child in face_children
            if child.get("color")
        }
        groups.append({
            "name": str(node.get("name", "")),
            "colors": colors,
            "face_count": len(face_children),
        })

    for child in children:
        if isinstance(child, dict):
            collect_json_face_groups(child, groups)


def parse_json_face_groups(json_path):
    with open(json_path, "r", encoding="utf-8") as stream:
        model_json = json.load(stream)
    groups = []
    collect_json_face_groups(model_json, groups)
    return groups


def compare(step_path, json_path, max_report):
    expected = parse_step_solid_colors(step_path)
    groups = parse_json_face_groups(json_path)

    expected_by_name = defaultdict(list)
    for item in expected:
        expected_by_name[item["name"]].append(item["color"])

    checked = 0
    mismatches = []
    multi_color_groups = []
    unmatched_json_groups = 0

    for group in groups:
        expected_colors = expected_by_name.get(group["name"])
        if not expected_colors:
            unmatched_json_groups += 1
            continue

        checked += 1
        if len(group["colors"]) != 1:
            multi_color_groups.append(group)
            continue

        actual_color = next(iter(group["colors"]))
        if actual_color in expected_colors:
            expected_colors.remove(actual_color)
            continue

        mismatches.append({
            "name": group["name"],
            "actual": actual_color,
            "expected_remaining": list(expected_colors),
        })

    missing_expected = []
    for name, colors in expected_by_name.items():
        for color in colors:
            missing_expected.append({"name": name, "expected": color})

    print(f"STEP colored solids: {len(expected)}")
    print(f"JSON direct-face groups: {len(groups)}")
    print(f"Matched JSON groups by solid name: {checked}")
    print(f"Unmatched JSON groups: {unmatched_json_groups}")
    print(f"Mismatches: {len(mismatches)}")
    print(f"Multi-color JSON groups: {len(multi_color_groups)}")
    print(f"Missing expected solid colors: {len(missing_expected)}")

    for title, rows in (
        ("mismatch", mismatches),
        ("multi-color", multi_color_groups),
        ("missing", missing_expected),
    ):
        for row in rows[:max_report]:
            print(f"{title}: {row}")

    if checked == 0 or mismatches or multi_color_groups or missing_expected:
        return 1
    return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("step")
    parser.add_argument("json")
    parser.add_argument("--max-report", type=int, default=20)
    args = parser.parse_args()
    return compare(args.step, args.json, args.max_report)


if __name__ == "__main__":
    sys.exit(main())
