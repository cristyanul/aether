#!/usr/bin/env python3
"""Compares the maker ids in the firmware with the official registries.

  python3 tools/check_ids.py           downloads the registries first (about 4 MB)
  python3 tools/check_ids.py DIR       uses manuf, company.yaml and member.yaml from DIR

Address blocks come from Wireshark's copy of the IEEE list, Bluetooth ids from the Bluetooth SIG. Ends with 1
when an id belongs to somebody else, or to nobody. Run it after changing a table, and once in a while: makers
get new blocks, and the script lists those that are missing.
"""
import pathlib
import re
import sys
import urllib.request

SOURCES = {
    "manuf": "https://www.wireshark.org/download/automated/data/manuf",
    "company.yaml": "https://bitbucket.org/bluetooth-SIG/public/raw/main/assigned_numbers/company_identifiers/company_identifiers.yaml",
    "member.yaml": "https://bitbucket.org/bluetooth-SIG/public/raw/main/assigned_numbers/uuids/member_uuids.yaml",
}

# The owner's name in the registries, as a pattern, for each maker of recorder_id.c.
OWNERS = {
    "META": "^Meta Platforms", "LUXOTTICA": "^Luxottica", "SNAP": "^Snapchat", "VUZIX": "^Vuzix",
    "AXON": "^Axon Enterprise|^TASER International", "DIGITAL_ALLY": "^Digital Ally", "WATCHGUARD": "^WatchGuard Video",
    "UTILITY": "^Utility, Inc", "MOTOROLA": "^Motorola Solutions", "FLOCK": "^Flock Safety", "REDFLEX": "^Redflex",
    "ADAPTIVE": "^Adaptive Recognition", "SHOTSPOTTER": "^ShotSpotter", "AXIS": "^Axis Communications",
    "VERKADA": "^Verkada", "HIKVISION": "Hikvision", "DAHUA": "Dahua Tech", "REOLINK": "^Reolink", "ARLO": "^Arlo Tech",
    "WYZE": "^Wyze", "BLINK": "^Blink by Amazon", "RING": "^Ring LLC", "GOPRO": "^GoPro", "INSTA360": "^Arashi Vision",
}
DRONES = {"DJI": "DJI", "Parrot": "^Parrot", "Skydio": "^Skydio", "Yuneec": "Yuneec", "Autel": "Autel"}
# What tracker_id.c and tech_sensor.c look for.
SERVICES = {
    0xFD5A: "^Samsung", 0xFEED: "^Tile", 0xFEEC: "^Tile", 0xFEAA: "^Google", 0xFE33: "^CHIPOLO",
}


def load(where):
    if where:
        return {n: (pathlib.Path(where) / n).read_text("utf-8", "replace") for n in SOURCES}
    text = {}
    for name, url in SOURCES.items():
        req = urllib.request.Request(url, headers={"User-Agent": "client"})
        with urllib.request.urlopen(req, timeout=60) as r:
            text[name] = r.read().decode("utf-8", "replace")
    return text


def sig(text, key):
    """The SIG files are lists of `value` or `uuid` and `name`, in either order."""
    out = {}
    for item in re.split(r"^\s*- ", text, flags=re.M)[1:]:
        num = re.search(rf"\b{key}: *(0x[0-9A-Fa-f]+)", item)
        name = re.search(r"\bname: *(.+)", item)
        if num and name:
            out[int(num[1], 16)] = name[1].strip().strip("'\"")
    return out


def main():
    main_dir = pathlib.Path(__file__).resolve().parent.parent / "main"
    text = load(sys.argv[1] if len(sys.argv) > 1 else None)
    ouis, small = {}, {}
    for line in text["manuf"].splitlines():
        part = [p.strip() for p in line.split("\t")]
        if line.startswith("#") or len(part) < 3:
            continue
        block, _, bits = part[0].partition("/")
        digits = block.replace(":", "")
        if bits:
            small[digits[: int(bits) // 4].upper()] = part[-1]
        elif len(digits) == 6:
            ouis[int(digits, 16)] = part[-1]
    companies = sig(text["company.yaml"], "value")
    members = sig(text["member.yaml"], "uuid")
    if min(len(ouis), len(companies), len(members)) < 100:
        sys.exit("a registry could not be read")

    bad = checked = 0

    def check(kind, number, digits, owner, want):
        nonlocal bad, checked
        checked += 1
        if not owner or not re.search(want, owner, re.I):
            bad += 1
            print(f"WRONG: {kind} {number:0{digits}X} is {owner or 'not registered'}, not {want}")

    src = (main_dir / "recorder_id.c").read_text()
    have = {m: set() for m in OWNERS}
    for table, kind, digits, registry in (("OUIS", "address", 6, ouis), ("COMPANIES", "company", 4, companies),
                                          ("SERVICES", "service", 4, members)):
        body = re.search(rf"static const id_t {table}\[\] = \{{(.*?)\n\}};", src, re.S)[1]
        rows = re.findall(r"\{ 0x([0-9A-F]+), REC_M_(\w+), REC_\w+ \}", body)
        assert rows and len(rows) == body.count("REC_M_"), table
        for hexa, maker in rows:
            number = int(hexa, 16)
            check(kind, number, digits, registry.get(number), OWNERS[maker])
            if table == "OUIS":
                have[maker].add(number)

    src = (main_dir / "drone_detect.c").read_text()
    rows = re.findall(r"\{ 0x(..), 0x(..), 0x(..) \}, // (\w+)", src)
    assert rows
    for a, b, c, maker in rows:
        number = int(a + b + c, 16)
        check("address", number, 6, ouis.get(number), DRONES[maker])
    for block, maker in (("E0B6F58", "Yuneec"), ("18D7936", "Autel")):
        check("address", int(block, 16), 7, small.get(block), DRONES[maker])
    for number, want in SERVICES.items():
        check("service", number, 4, members.get(number), want)

    for maker, known in have.items():
        new = [n for n, owner in ouis.items() if known and re.search(OWNERS[maker], owner, re.I) and n not in known]
        if new:
            print(f"new blocks of {maker}:", " ".join(f"{n:06X}" for n in sorted(new)))
    print(f"{checked} ids checked, {bad} wrong")
    return bad != 0


if __name__ == "__main__":
    sys.exit(main())
