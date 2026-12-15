"""Generate the frontend's protocol types from the Python protocol models.

    python -m openteleop.api.codegen           # write apps/web/src/networking/protocol.gen.ts
    python -m openteleop.api.codegen --check   # exit 1 if that file is out of date (CI)

Client -> server: `protocol.py` (validation schema: fields with defaults are optional).
Server -> client: `messages.py` (serialization schema: what the server always sends).
Translates exactly the JSON Schema subset these models use and raises on anything else,
so a new construct can't be translated wrong without anyone noticing.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from openteleop.api.messages import server_message
from openteleop.api.protocol import PROTOCOL_VERSION, client_message

OUT = Path(__file__).resolve().parents[3] / "apps" / "web" / "src" / "networking" / "protocol.gen.ts"
MAX_TUPLE = 8  # fixed-length arrays up to this size become TS tuples
_IGNORED = {"title", "default"}
_CONSTRAINTS = ("minimum", "maximum", "exclusiveMinimum", "exclusiveMaximum", "minLength", "maxLength", "pattern")


class UnsupportedSchema(ValueError):
    pass


def _ref_name(ref: str) -> str:
    prefix = "#/$defs/"
    if not ref.startswith(prefix):
        raise UnsupportedSchema(f"unsupported $ref {ref}")
    return ref[len(prefix) :]


def _ts(s: dict[str, Any]) -> str:
    """TS type expression for a (non-object-definition) schema."""
    if "$ref" in s:
        return _ref_name(s["$ref"])
    if "anyOf" in s:
        return " | ".join(_ts(x) for x in s["anyOf"])
    if "const" in s:
        return json.dumps(s["const"]).replace('"', "'")
    if "enum" in s:
        return " | ".join(json.dumps(v).replace('"', "'") for v in s["enum"])
    t = s.get("type")
    if t in ("number", "integer"):
        return "number"
    if t == "string":
        return "string"
    if t == "boolean":
        return "boolean"
    if t == "null":
        return "null"
    if t == "array":
        if "prefixItems" in s:
            raise UnsupportedSchema("prefixItems")
        item = _ts(s["items"])
        n, m = s.get("minItems"), s.get("maxItems")
        if n is not None and n == m and n <= MAX_TUPLE:
            return "[" + ", ".join([item] * n) + "]"
        return f"({item})[]" if "|" in item else f"{item}[]"
    if t == "object" and "properties" not in s:
        ap = s.get("additionalProperties")
        if not isinstance(ap, dict):
            raise UnsupportedSchema(f"object without properties: {s}")
        return f"Record<string, {_ts(ap)}>"
    raise UnsupportedSchema(f"unsupported schema: {s}")


def _constraints(s: dict[str, Any]) -> list[str]:
    out: list[str] = []
    for part in s.get("anyOf", [s]):
        out += [f"{k} {part[k]}" for k in _CONSTRAINTS if k in part]
        if part.get("type") == "array" and "items" in part:
            out += [f"items: {c}" for c in _constraints(part["items"])]
    return out


def _doc(lines: list[str], indent: str) -> list[str]:
    if not lines:
        return []
    if len(lines) == 1:
        return [f"{indent}/** {lines[0]} */"]
    return [f"{indent}/**", *(f"{indent} * {x}" for x in lines), f"{indent} */"]


def _interface(name: str, s: dict[str, Any]) -> list[str]:
    if s.get("type") != "object" or "properties" not in s:
        raise UnsupportedSchema(f"$defs/{name} is not an object model")
    if s.get("additionalProperties") is not False:  # absent = extra keys silently ignored
        raise UnsupportedSchema(f"{name} must forbid extra fields")
    unknown = set(s) - {"type", "properties", "required", "additionalProperties", "description"} - _IGNORED
    if unknown:
        raise UnsupportedSchema(f"{name}: unsupported keys {sorted(unknown)}")
    required = set(s.get("required", []))
    lines = _doc([s["description"]] if "description" in s else [], "")
    lines.append(f"export interface {name} {{")
    for prop, ps in s["properties"].items():
        doc = ([ps["description"]] if "description" in ps else []) + _constraints(ps)
        lines += _doc(doc, "  ")
        lines.append(f"  {prop}{'' if prop in required else '?'}: {_ts(ps)}")
    lines.append("}")
    return lines


def generate() -> str:
    schemas = {
        "ClientMessage": client_message.json_schema(mode="validation"),
        "ServerMessage": server_message.json_schema(mode="serialization"),
    }
    defs: dict[str, dict[str, Any]] = {}
    unions: dict[str, list[str]] = {}
    for union, sch in schemas.items():
        for name, d in sch.get("$defs", {}).items():
            if name in defs and defs[name] != d:
                raise UnsupportedSchema(f"two different models are both called {name}")
            defs[name] = d
        if "oneOf" not in sch or "discriminator" not in sch:
            raise UnsupportedSchema(f"{union} must be a discriminated union")
        unions[union] = [_ref_name(x["$ref"]) for x in sch["oneOf"]]
    out = [
        "// GENERATED by backend/openteleop/api/codegen.py from backend/openteleop/api/protocol.py",
        "// (client -> server) and backend/openteleop/api/messages.py (server -> client). Do not edit;",
        "// run `backend/.venv/bin/python -m openteleop.api.codegen` after changing those models.",
        "",
        f"export const PROTOCOL_VERSION = '{PROTOCOL_VERSION}'",
        "",
    ]
    for name in sorted(defs):
        out += _interface(name, defs[name])
        out.append("")
    for union, members in unions.items():
        out.append(f"export type {union} =")
        out += [f"  | {m}" for m in members]
        out.append("")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="fail if the generated file is out of date")
    args = ap.parse_args(argv)
    text = generate()
    if args.check:
        if not OUT.exists() or OUT.read_text() != text:
            print(f"{OUT} is out of date: run `python -m openteleop.api.codegen`", file=sys.stderr)
            return 1
        return 0
    OUT.write_text(text)
    print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
