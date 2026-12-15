from typing import Annotated, Literal

import pytest
from pydantic import BaseModel, ConfigDict, Field, TypeAdapter

from openteleop.api import codegen
from openteleop.api.codegen import UnsupportedSchema, _interface, _ts


def test_generated_typescript_is_up_to_date() -> None:
    """apps/web/src/networking/protocol.gen.ts must be regenerated whenever a model changes."""
    assert codegen.OUT.read_text() == codegen.generate(), "run: python -m openteleop.api.codegen"


class _M(BaseModel):
    model_config = ConfigDict(extra="forbid")
    v3: Annotated[list[float], Field(min_length=3, max_length=3)]
    big: Annotated[list[int], Field(min_length=9, max_length=9)]
    maybe: Annotated[list[float], Field(min_length=4, max_length=4)] | None = None
    kind: Literal["a", "b"]
    table: dict[str, bool]
    ratio: float = Field(gt=0, le=1, description="fraction")


def test_type_mapping() -> None:
    s = TypeAdapter(_M).json_schema(mode="validation")
    lines = "\n".join(_interface("M", s))
    assert "  v3: [number, number, number]" in lines
    assert "  big: number[]" in lines  # long fixed arrays stay arrays
    assert "  maybe?: [number, number, number, number] | null" in lines  # default -> optional
    assert "  kind: 'a' | 'b'" in lines
    assert "  table: Record<string, boolean>" in lines
    assert "fraction" in lines and "exclusiveMinimum 0" in lines and "maximum 1" in lines
    assert "  ratio: number" in lines  # no default: required


def test_unsupported_constructs_raise() -> None:
    with pytest.raises(UnsupportedSchema):
        _ts({"type": "array", "prefixItems": [{"type": "number"}]})
    with pytest.raises(UnsupportedSchema):
        _ts({"type": "object"})  # free-form object: no silent `any`

    class Open(BaseModel):  # extra fields allowed: not a closed protocol message
        x: int

    with pytest.raises(UnsupportedSchema):
        _interface("Open", TypeAdapter(Open).json_schema())


def test_check_mode_detects_a_stale_file(tmp_path, monkeypatch) -> None:  # type: ignore[no-untyped-def]
    out = tmp_path / "protocol.gen.ts"
    monkeypatch.setattr(codegen, "OUT", out)
    assert codegen.main(["--check"]) == 1  # missing
    assert codegen.main([]) == 0 and codegen.main(["--check"]) == 0
    out.write_text(out.read_text().replace("seq: number", "seq: string", 1))
    assert codegen.main(["--check"]) == 1
