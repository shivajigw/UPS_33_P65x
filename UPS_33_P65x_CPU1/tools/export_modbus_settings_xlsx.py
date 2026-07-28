from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

from openpyxl import Workbook
from openpyxl.styles import Font
from openpyxl.utils import get_column_letter


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "include" / "modbus_regs.h"
OUTPUT = ROOT.parent / "doc" / "UPS_33_P65x_Modbus_Setting_Registers.xlsx"


GROUPS = [
    (0, "Identity", 0, "MbIdentity_t"),
    (1, "Version", 100, "MbVersion_t"),
    (2, "Inv Nominal", 200, "MbInvNominal_t"),
    (3, "Inv User", 300, "MbInvUser_t"),
    (4, "Inv Cal", 400, "MbInvCal_t"),
    (5, "Inv Off Cal", 500, "MbInvOffCal_t"),
    (6, "Inv Alarm", 600, "MbInvAlarm_t"),
    (7, "Inv Harm", 700, "MbInvHarm_t"),
    (8, "Inv PID", 800, "MbInvPid_t"),
    (9, "Op Mode", 900, "MbOpMode_t"),
    (10, "Inv Expert", 1000, "MbInvExpert_t"),
    (11, "Rect Nominal", 1100, "MbRectNominal_t"),
    (12, "Rect User", 1200, "MbRectUser_t"),
    (13, "Rect Cal", 1300, "MbRectCal_t"),
    (14, "Rect ADC Cal", 1400, "MbRectAdcCal_t"),
    (15, "Rect Alarm", 1500, "MbRectAlarm_t"),
    (16, "Rect Harm", 1600, "MbRectHarm_t"),
    (17, "Rect PID", 1700, "MbRectPid_t"),
    (18, "Rect Op Mode", 1800, "MbRectOpMode_t"),
    (19, "Rect Expert", 1900, "MbRectExpert_t"),
]


SKIP_FIELD_RE = re.compile(r"^(?:r\d+|res\d*|_pad.*)$")
FIELD_RE = re.compile(
    r"^\s*(?P<type>[A-Za-z_][A-Za-z0-9_]*)\s+"
    r"(?P<name>[A-Za-z_][A-Za-z0-9_]*)"
    r"(?:\[(?P<array>\d+)\])?\s*;\s*"
    r"(?:/\*\s*(?P<comment>.*?)\s*\*/)?\s*$"
)
STRUCT_RE = re.compile(
    r"typedef struct\s*\{(?P<body>.*?)\}\s*(?P<name>Mb[A-Za-z0-9_]+_t)\s*;",
    re.S,
)
INDEX_RE = re.compile(r"\[(\d+)(?:[^\d]+(\d+))?\]")


@dataclass
class FieldDef:
    ctype: str
    name: str
    array_len: int
    comment: str


def parse_structs(header_text: str) -> dict[str, list[FieldDef]]:
    structs: dict[str, list[FieldDef]] = {}
    for match in STRUCT_RE.finditer(header_text):
        name = match.group("name")
        body = match.group("body")
        fields: list[FieldDef] = []
        for raw_line in body.splitlines():
            line = raw_line.strip()
            if not line or line.startswith("/*") or line.startswith("*"):
                continue
            m = FIELD_RE.match(raw_line)
            if not m:
                continue
            fields.append(
                FieldDef(
                    ctype=m.group("type"),
                    name=m.group("name"),
                    array_len=int(m.group("array") or "1"),
                    comment=(m.group("comment") or "").strip(),
                )
            )
        structs[name] = fields
    return structs


def type_register_width(ctype: str, structs: dict[str, list[FieldDef]]) -> int:
    if ctype in {"uint16_t", "int16_t"}:
        return 1
    if ctype in structs:
        return sum(type_register_width(f.ctype, structs) * f.array_len for f in structs[ctype])
    raise ValueError(f"Unsupported type: {ctype}")


def expand_fields(
    structs: dict[str, list[FieldDef]],
    struct_name: str,
    base_addr: int,
    group_name: str,
    block: int,
    prefix: str = "",
):
    rows = []
    current = base_addr
    for field in structs[struct_name]:
        width = type_register_width(field.ctype, structs) * field.array_len
        if SKIP_FIELD_RE.match(field.name):
            current += width
            continue

        field_path = f"{prefix}.{field.name}" if prefix else field.name
        if field.ctype in structs:
            for idx in range(field.array_len):
                nested_prefix = field_path if field.array_len == 1 else f"{field_path}[{idx}]"
                rows.extend(
                    expand_fields(
                        structs,
                        field.ctype,
                        current,
                        group_name,
                        block,
                        nested_prefix,
                    )
                )
                current += type_register_width(field.ctype, structs)
            continue

        for idx in range(field.array_len):
            reg = current + idx
            rows.append(
                {
                    "Block": block,
                    "Group": group_name,
                    "Base Register": base_addr,
                    "Register": reg,
                    "Hex": f"0x{reg:04X}",
                    "Offset": reg - base_addr,
                    "Field": field_path if field.array_len == 1 else f"{field_path}[{idx}]",
                    "C Type": field.ctype,
                    "Registers": 1,
                    "Comment": field.comment,
                }
            )
        current += field.array_len
    return rows


def autosize(ws) -> None:
    for col_idx, column_cells in enumerate(ws.columns, start=1):
        max_len = 0
        for cell in column_cells:
            value = "" if cell.value is None else str(cell.value)
            if len(value) > max_len:
                max_len = len(value)
        ws.column_dimensions[get_column_letter(col_idx)].width = min(max_len + 2, 60)


def build_workbook(rows: list[dict]) -> Workbook:
    wb = Workbook()
    ws = wb.active
    ws.title = "Holding Registers"

    headers = [
        "Block",
        "Group",
        "Base Register",
        "Register",
        "Hex",
        "Offset",
        "Field",
        "C Type",
        "Registers",
        "Comment",
    ]
    ws.append(headers)
    for cell in ws[1]:
        cell.font = Font(bold=True)

    for row in rows:
        ws.append([row[h] for h in headers])

    ws.freeze_panes = "A2"
    ws.auto_filter.ref = ws.dimensions
    autosize(ws)

    summary = wb.create_sheet("Summary")
    summary_headers = ["Block", "Group", "Base Register", "Active Registers", "Reserved Registers"]
    summary.append(summary_headers)
    for cell in summary[1]:
        cell.font = Font(bold=True)

    for block, group, base, _struct_name in GROUPS:
        active = sum(1 for row in rows if row["Block"] == block)
        summary.append([block, group, base, active, 100 - active])

    summary.freeze_panes = "A2"
    summary.auto_filter.ref = summary.dimensions
    autosize(summary)
    return wb


def parse_meter_rows(header_text: str, structs: dict[str, list[FieldDef]]) -> list[dict]:
    meter_fields = structs["MbMeterRegs_t"]
    rows: list[dict] = []
    current = 0
    for field in meter_fields:
        start = current
        end = current + field.array_len - 1
        comment = field.comment
        m = INDEX_RE.search(comment)
        if m:
            start = int(m.group(1))
            end = int(m.group(2) or m.group(1))
            current = end + 1
        else:
            current += field.array_len

        for idx in range(field.array_len):
            reg = start + idx
            rows.append(
                {
                    "Register": reg,
                    "Hex": f"0x{reg:04X}",
                    "Field": field.name if field.array_len == 1 else f"{field.name}[{idx}]",
                    "C Type": field.ctype,
                    "Registers": 1,
                    "Comment": comment,
                    "Signed Hint": "yes" if "signed" in comment.lower() else "",
                }
            )
    return rows


def add_meter_sheet(wb: Workbook, meter_rows: list[dict]) -> None:
    ws = wb.create_sheet("Metering Registers")
    headers = ["Register", "Hex", "Field", "C Type", "Registers", "Signed Hint", "Comment"]
    ws.append(headers)
    for cell in ws[1]:
        cell.font = Font(bold=True)

    for row in meter_rows:
        ws.append([row[h] for h in headers])

    ws.freeze_panes = "A2"
    ws.auto_filter.ref = ws.dimensions
    autosize(ws)

    summary = wb["Summary"]
    summary.append([])
    summary.append(["Metering", "MbMeterRegs_t", 0, len(meter_rows), 65 - len(meter_rows)])


def main() -> None:
    header_text = HEADER.read_text(encoding="utf-8", errors="replace")
    structs = parse_structs(header_text)

    rows = []
    for block, group, base, struct_name in GROUPS:
        rows.extend(expand_fields(structs, struct_name, base, group, block))
    meter_rows = parse_meter_rows(header_text, structs)

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    wb = build_workbook(rows)
    add_meter_sheet(wb, meter_rows)
    wb.save(OUTPUT)
    print(f"Wrote {OUTPUT}")
    print(f"Rows: {len(rows)}")
    print(f"Meter rows: {len(meter_rows)}")


if __name__ == "__main__":
    main()
