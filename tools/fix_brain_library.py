#!/usr/bin/env python3
"""Fixes the "Prefetch error ! XXXXXXXX" that shows up about a second after a program starts on the V5 brain.

  python3 tools/fix_brain_library.py            check the brain; repair the PROS library if it is damaged
  python3 tools/fix_brain_library.py --check    only check, never write anything
  python3 tools/fix_brain_library.py --force    rewrite the library even if the brain says it is fine

What it is about: every PROS program on the brain shares one big file, the PROS kernel library
(bin/cold.package.bin, about 1.1 MB compressed).  On this brain that stored file keeps getting damaged, and
then every program crashes at start with a different random prefetch address.  `pros upload` does not notice:
it only compares the file's recorded size and checksum, prints "Library is already onboard V5" and never
sends the library again, so rebuilding and re-uploading the code does not help.

What it does: asks the brain to verify each stored file.  If the library fails that check it sends the same
library again over the old one.  Nothing is erased and no program slot is written - the only file this script
can write is the library itself, and only when the copy in bin/ is the exact build the brain's programs were
linked against.

Plug the USB cable into the brain (about 10 seconds).  Through the controller it works too, but the library
goes over the radio and takes about 5 minutes.  Needs the Python that has the PROS CLI installed.
"""

import argparse
import gzip
import io
import sys
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

ROOT = Path(__file__).resolve().parent.parent
COLD = ROOT / "bin" / "cold.package.bin"
LIBRARY_VID = 24  # the brain's 'pros' file group, where linked libraries live
USER_VID = 1      # slot_N.bin / slot_N.ini


class Blocked(RuntimeError):
    """Raised instead of doing anything this script must never do (erase a file, write a program slot)."""


def find_port():
    from serial.tools import list_ports

    devices = [p for p in list_ports.comports() if "VEX" in (p.description or "") or p.vid == 0x2888]
    if not devices:
        return None, None
    from pros.cli.common import resolve_v5_port

    port = resolve_v5_port(None, "system", quiet=True)[0]
    return port, devices[0].description


def stored_files(device):
    files = []
    for vid in (USER_VID, LIBRARY_VID):
        for i in range(device.get_dir_count(vid=vid)):
            m = device.get_file_metadata_by_idx(i)
            files.append({"vid": vid, "name": m["filename"], "size": m["size"], "crc": m["crc"],
                          "addr": m["addr"], "time": m["timestamp"]})
    return files


def brain_verifies(device, f):
    """Opens the file for download and closes it again.  The brain checks the stored bytes against the
    recorded checksum at that point, so this takes about a second and transfers nothing.
    Returns 'ok', 'corrupt', or 'unknown: <reason>'."""
    try:
        device.ft_initialize(f["name"], function="download", vid=f["vid"], target="flash", addr=f["addr"])
        device.ft_complete()
        return "ok"
    except Exception as e:  # noqa: BLE001
        reason = str(e).splitlines()[0].split("reason:")[-1].strip()
        time.sleep(0.3)
        try:
            device.port.read_all()
        except Exception:  # noqa: BLE001
            pass
        return "corrupt" if "CRC" in reason else f"unknown: {reason[:60]}"


def check_all(device, files):
    for f in files:
        f["state"] = brain_verifies(device, f)
        label = "PROS library" if f["vid"] == LIBRARY_VID else "program file"
        print(f"  {label}  {f['name']:<24} {f['size']:>8} bytes  written {f['time']:%b %d %H:%M:%S}  ->  "
              f"{f['state'].upper() if f['state'] != 'ok' else 'ok'}")
    return files


def local_library():
    if not COLD.exists():
        return None
    packed = io.BytesIO()
    with gzip.GzipFile(fileobj=packed, mode="wb", mtime=0) as z:  # same compression the PROS CLI uses
        z.write(COLD.read_bytes())
    return packed.getvalue()


def rewrite_library(device, lib, wireless):
    import pros.serial.devices.vex.v5_device as v5mod
    from pros.serial.devices.vex.v5_device import V5Device

    original_write_file = V5Device.write_file
    original_ft_write = V5Device.ft_write
    sent = {"bytes": 0, "shown": -1}

    def no_erase(self, *args, **kwargs):
        raise Blocked(f"erase_file blocked: {args} {kwargs}")

    def only_the_library(self, file, remote_file, *args, **kwargs):
        if remote_file != lib["name"] or kwargs.get("vid") not in ("pros", LIBRARY_VID):
            raise Blocked(f"write to '{remote_file}' blocked - only the library may be written")
        return original_write_file(self, file, remote_file, *args, **kwargs)

    def counting_ft_write(self, addr, payload):
        result = original_ft_write(self, addr, payload)
        sent["bytes"] += len(payload)
        tenth = min(10, 10 * sent["bytes"] // lib["size"])
        if tenth != sent["shown"] and (wireless or tenth == 10):
            sent["shown"] = tenth
            print(f"  sent {10 * tenth}%", flush=True)
        return result

    V5Device.erase_file = no_erase
    # The stock CLI deletes every program linked to a library before replacing it.  Not here.
    V5Device.ensure_library_space = lambda self, *args, **kwargs: None
    V5Device.write_file = only_the_library
    V5Device.ft_write = counting_ft_write
    v5mod.confirm = lambda *args, **kwargs: True  # the CLI's "big wireless transfer, continue?" question

    device.execute_program_file("", run=False)  # no program may be running during the transfer
    try:
        with V5Device.DownloadChannel(device):  # switches the radio to its fast channel; no effect on a direct cable
            with open(COLD, "rb") as cold:
                device.upload_library(cold, remote_name=lib["name"], addr=lib["addr"], compress=True,
                                      force_upload=True)
    except Blocked:
        raise
    except Exception as e:  # noqa: BLE001
        # Over the radio the brain's "done" reply usually arrives too late and the CLI reports an error even
        # though the file was stored.  The check that follows is what decides.
        print(f"  the transfer ended without a clean reply ({str(e).splitlines()[0][:70]}) - checking the result")
        time.sleep(1.0)
        try:
            device.port.read_all()
        except Exception:  # noqa: BLE001
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true", help="only check, never write anything")
    parser.add_argument("--force", action="store_true", help="rewrite the library even if the brain says it is fine")
    args = parser.parse_args()

    try:
        from pros.serial.devices.vex import V5Device
        from pros.serial.ports import DirectPort
    except ImportError:
        print("This needs the Python that has the PROS CLI installed (the one `pros` itself runs on:\n"
              "  head -1 \"$(which pros)\"   shows it).")
        return 1

    port, description = find_port()
    if not port:
        print("No V5 brain or controller found on USB.  Plug the cable into the brain and turn it on.")
        return 1
    device = V5Device(DirectPort(port))
    wireless = device.is_wireless
    device.default_timeout = 2.0 if wireless else 1.0
    print(f"Found: {description} on {port}" + ("  (through the controller - slow)" if wireless else ""))

    print("Asking the brain to verify its stored files:")
    files = check_all(device, stored_files(device))
    libraries = [f for f in files if f["vid"] == LIBRARY_VID]
    programs = [f for f in files if f["vid"] == USER_VID]
    for f in programs:
        if f["state"] == "corrupt":
            print(f"NOTE: {f['name']} is damaged - upload that program again the normal way.")
    if not libraries:
        print("There is no PROS library on the brain.  Upload the project normally; that sends it.")
        return 1
    unknown = [f for f in files if f["state"].startswith("unknown")]
    if unknown:
        print("Could not get a clear answer from the brain for the files marked UNKNOWN.  Nothing was written.\n"
              "Check the cable / radio link and run this again.")
        return 1

    packed = local_library()
    if packed is None:
        print(f"{COLD.relative_to(ROOT)} does not exist - build the project first.")
        return 1
    local_crc = V5Device.VEX_CRC32.compute(packed)
    mine = [f for f in libraries if f["size"] == len(packed) and f["crc"] == local_crc]
    for f in libraries:
        if f["state"] == "corrupt" and f not in mine:
            print(f"The library {f['name']} is damaged, but it is not the build in bin/ (the brain's copy was\n"
                  f"{f['size']} bytes, checksum {f['crc']:08x}; bin/ has {len(packed)} bytes, {local_crc:08x}), so this\n"
                  "script will not touch it.  Build the code that matches the brain, or ask before doing more.")
    targets = [f for f in mine if f["state"] == "corrupt" or args.force]
    if not targets:
        if any(f["state"] == "corrupt" for f in libraries):
            return 1
        print("The PROS library is fine.  If a program still crashes, this is not the cause.")
        return 0
    if args.check:
        print("The PROS library is DAMAGED.  Run this again without --check to repair it.")
        return 1

    lib = targets[0]
    print(f"Rewriting the PROS library {lib['name']} in place (nothing is erased)"
          + (" - about 5 minutes over the radio, leave everything plugged in:" if wireless else ":"))
    rewrite_library(device, lib, wireless)

    print("Asking the brain to verify its stored files again:")
    after = check_all(device, stored_files(device))
    fixed = [f for f in after if f["vid"] == LIBRARY_VID and f["name"] == lib["name"]]
    if fixed and fixed[0]["state"] == "ok":
        print("FIXED.  Start your program.")
        return 0
    print("NOT FIXED - the library still fails the brain's check.  Plug the cable straight into the brain and "
          "run this again.")
    return 1


if __name__ == "__main__":
    sys.exit(main())
