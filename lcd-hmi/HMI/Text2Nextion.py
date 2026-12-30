"""Apply Nextion2Text event-script edits to a separate Nextion HMI project.

The page and directory checksums follow the format notes at
https://github.com/eseverson/nextion-hmi/tree/main/findings
"""

import argparse
import codecs
from pathlib import Path
import struct
import sys

from Nextion2Text import Component, HMI, Page


DIRECTORY_ENTRY = struct.Struct("<16sIIB3x")
COMPONENT_ENTRY = struct.Struct("<III")
DIRECTORY_BACKUP = 0x80000
DATA_START = 0x700000
PAGE_HEADER_SIZE = 56
EVENT_KEYS = {label: key for key, label in Component.codeEvents.items()}


def checksum(data, words=False):
    value = 0xFFFFFFFF
    inputs = (word for (word,) in struct.iter_unpack("<I", data)) if words else data
    for item in inputs:
        value ^= item
        for _ in range(32):
            high_bit = value & 0x80000000
            value = (value << 1) & 0xFFFFFFFF
            if high_bit:
                value ^= 0x04C11DB7
    return value


def page_checksum(page):
    return checksum(page[4:] + page[4:8] + page[12:16] + page[20:22])


def uint32(data, offset):
    return struct.unpack_from("<I", data, offset)[0]


def directory_end(data):
    end = 4 + uint32(data, 0) * DIRECTORY_ENTRY.size
    if data[DATA_START - 8:DATA_START] != b"ver21234" or end + 4 > DIRECTORY_BACKUP:
        raise ValueError("unsupported HMI container layout")
    if data[:end + 4] != data[DIRECTORY_BACKUP:DIRECTORY_BACKUP + end + 4]:
        raise ValueError("HMI directory copies differ")
    if checksum(data[:end] + b"ADEC", words=True) != uint32(data, end):
        raise ValueError("HMI directory checksum mismatch")
    previous_end = DATA_START
    for row in range(4, end, DIRECTORY_ENTRY.size):
        _, start, size, _ = DIRECTORY_ENTRY.unpack_from(data, row)
        if start < previous_end or start + size > len(data):
            raise ValueError("HMI directory entries are out of order or overlap")
        previous_end = start + size
    if previous_end != len(data):
        raise ValueError("HMI directory does not end at the end of the file")
    return end


def export(page):
    return page.getText(includeUnknown=0, includeVisual=False, emptyEvents=False,
                        keepNames=False, keepValues=False)


def event_sections(text):
    """Split an export into structural lines and existing event bodies."""
    structure = []
    events = {}
    component = None
    event = None
    for line in text.splitlines():
        if not line.strip():
            continue
        if not line.startswith(" "):
            component = line
        if line.startswith(" " * 12) and event is not None:
            events[event].append(line[12:])
            continue
        event = None
        if line[8:] in EVENT_KEYS and line[:8] == " " * 8:
            event = (component, EVENT_KEYS[line[8:]])
            if event in events:
                raise ValueError(f"duplicate event {event}")
            events[event] = []
        structure.append(line)
    return structure, events


def replace_events(raw, edits, encoding):
    cursor = 0
    records = []
    while cursor < len(raw):
        length = uint32(raw, cursor)
        cursor += 4
        record = raw[cursor:cursor + length]
        if len(record) != length:
            raise ValueError("truncated component record")
        records.append(record)
        cursor += length

    updated = []
    remaining = dict(edits)
    cursor = 0
    while cursor < len(records):
        header = records[cursor]
        if not header and cursor == len(records) - 1:
            updated.append(header)
            break
        name, count = header.rsplit(b"-", 1)
        count = int(count)
        group = records[cursor + 1:cursor + 1 + count]
        if count < 0 or len(group) != count:
            raise ValueError("invalid component group length")
        key = name.decode("ascii")
        if key in remaining:
            group = []
            for line in remaining.pop(key):
                margin = len(line) - len(line.lstrip(" "))
                if margin % 4:
                    raise ValueError("event script indentation must use four-space steps")
                group.append((" " * (margin // 2) + line[margin:]).encode(encoding))
            header = name + b"-" + str(len(group)).encode("ascii")
        updated.extend([header, *group])
        cursor += 1 + count
    if remaining:
        raise ValueError(f"event group missing from component: {', '.join(remaining)}")
    return b"".join(struct.pack("<I", len(record)) + record for record in updated)


def patch_page(data, page, edited_text, model_series, encoding):
    original_structure, original_events = event_sections(export(page))
    structure, events = event_sections(edited_text)
    if structure != original_structure or events.keys() != original_events.keys():
        raise ValueError("edit existing event bodies only; component definitions and event headings must match")

    edits = {}
    for (component, event), lines in events.items():
        if lines != original_events[component, event]:
            if not lines:
                raise ValueError("keep the event heading and use a comment to clear its body")
            edits.setdefault(component, {})[event] = lines
    if not edits:
        return None, []

    old = data[page.start:page.start + page.size]
    if (uint32(old, 4) != len(old) or uint32(old, 8) != PAGE_HEADER_SIZE
            or page_checksum(old) != uint32(old, 0) or old[20]):
        raise ValueError("unsupported page header, checksum mismatch or locked page")
    table_end = PAGE_HEADER_SIZE + uint32(old, 12) * COMPONENT_ENTRY.size
    output = bytearray(old[:table_end])
    next_offset = table_end
    for row in range(PAGE_HEADER_SIZE, table_end, COMPONENT_ENTRY.size):
        offset, size, metadata = COMPONENT_ENTRY.unpack_from(old, row)
        start = PAGE_HEADER_SIZE + offset
        component_data = old[start:start + size]
        if start != next_offset or len(component_data) != size:
            raise ValueError("unsupported component layout")
        next_offset += size
        component = repr(Component(component_data, model_series))
        if component in edits:
            component_data = replace_events(component_data, edits[component], encoding)
        COMPONENT_ENTRY.pack_into(output, row, len(output) - PAGE_HEADER_SIZE,
                                  len(component_data), metadata)
        output.extend(component_data)
    if next_offset != len(old):
        raise ValueError("unexpected data at end of page")
    struct.pack_into("<I", output, 4, len(output))
    struct.pack_into("<I", output, 0, page_checksum(output))
    decoded = Page(output, 0, len(output), model_series)
    if event_sections(export(decoded)) != (structure, events):
        raise ValueError("generated page did not round-trip to the requested export")
    labels = [f"{component} / {event}" for component, changes in edits.items() for event in changes]
    return output, labels


def apply_edits(source, exports, encoding):
    data = source.read_bytes()
    end = directory_end(data)
    project = HMI(source)
    pages = {page.components[0].rawData["att"]["objname"]: page for page in project.pages}
    output = bytearray(data)
    labels = []
    seen = set()
    for path in exports:
        name = path.stem
        if path.suffix.lower() != ".txt" or name not in pages or name in seen:
            raise ValueError(f"expected a distinct page export from this HMI: {path}")
        seen.add(name)
        page = pages[name]
        try:
            blob, changes = patch_page(data, page, path.read_bytes().decode(encoding),
                                       project.modelSeries, encoding)
        except ValueError as exc:
            raise ValueError(f"{path}: {exc}") from exc
        if blob is None:
            continue
        rows = [row for row in range(4, end, DIRECTORY_ENTRY.size)
                if DIRECTORY_ENTRY.unpack_from(data, row)[1:] == (page.start, page.size, 0)]
        if len(rows) != 1:
            raise ValueError(f"ambiguous directory entry for {name}")
        if end + DIRECTORY_ENTRY.size + 4 > DIRECTORY_BACKUP:
            raise ValueError("HMI directory is full")
        old_row = rows[0]
        # The editor uses directory order when updating the project. Retire
        # the original row and append both the new row and its page data.
        new_row = bytearray(output[old_row:old_row + DIRECTORY_ENTRY.size])
        struct.pack_into("<II", new_row, 16, len(output), len(blob))
        output[old_row + 24] = 1
        output[end:end + DIRECTORY_ENTRY.size] = new_row
        end += DIRECTORY_ENTRY.size
        output.extend(blob)
        labels.extend(changes)
    if labels:
        struct.pack_into("<I", output, 0, (end - 4) // DIRECTORY_ENTRY.size)
        struct.pack_into("<I", output, end, checksum(output[:end] + b"ADEC", words=True))
        output[DIRECTORY_BACKUP:DIRECTORY_BACKUP + end + 4] = output[:end + 4]
        directory_end(output)
    return output, labels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="original .HMI project")
    parser.add_argument("exports", type=Path, nargs="+", help="edited per-page .txt exports")
    parser.add_argument("-o", "--output", type=Path, help="new .HMI path; omit for a dry run")
    args = parser.parse_args()
    try:
        try:
            codecs.lookup("ansi")
        except LookupError:
            codecs.register(lambda name: codecs.lookup("cp1252") if name == "ansi" else None)
        output, labels = apply_edits(args.source, args.exports, "ansi")
        if not labels:
            print("No event changes found.")
            return
        for label in labels:
            print(label)
        if args.output is None:
            print("Dry run passed. Supply --output to write a new HMI.")
        else:
            if args.output.suffix.lower() != ".hmi":
                raise ValueError("output must use the .HMI extension")
            with args.output.open("xb") as stream:
                stream.write(output)
            print(f"Wrote {args.output}")
    except (OSError, ValueError, struct.error) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
