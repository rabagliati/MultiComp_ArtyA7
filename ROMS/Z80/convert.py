#!/usr/bin/env python3
"""Convert an Intel HEX file into a $readmemh-compatible .mem file with @<hex_addr> markers."""

import argparse
from pathlib import Path
import sys


def parse_ihex(hex_path: Path) -> list[tuple[int, int]]:
    """Parse Intel HEX type-00 data records and return (address, byte) pairs."""
    entries: list[tuple[int, int]] = []
    ext_linear_base = 0   # Type 04: upper 16 bits of 32-bit address
    ext_segment_base = 0  # Type 02: segment << 4

    with hex_path.open("r", encoding="ascii", errors="strict") as f:
        for lineno, raw_line in enumerate(f, start=1):
            line = raw_line.strip()
            if not line:
                continue
            if not line.startswith(":"):
                raise ValueError(f"Line {lineno}: expected ':' prefix")

            hex_body = line[1:]
            if len(hex_body) < 10 or len(hex_body) % 2 != 0:
                raise ValueError(f"Line {lineno}: malformed Intel HEX record length")

            rec_bytes = [int(hex_body[i:i + 2], 16) for i in range(0, len(hex_body), 2)]
            byte_count = rec_bytes[0]
            addr_16 = (rec_bytes[1] << 8) | rec_bytes[2]
            rec_type = rec_bytes[3]
            data = rec_bytes[4:4 + byte_count]
            checksum = rec_bytes[4 + byte_count]

            if len(data) != byte_count or len(rec_bytes) != 5 + byte_count:
                raise ValueError(f"Line {lineno}: byte count mismatch")

            calc_sum = ((sum(rec_bytes[:-1]) + checksum) & 0xFF)
            if calc_sum != 0:
                raise ValueError(f"Line {lineno}: checksum failure")

            if rec_type == 0x00:  # Data record
                full_addr = ext_linear_base + ext_segment_base + addr_16
                for offset, val in enumerate(data):
                    entries.append((full_addr + offset, val))
            elif rec_type == 0x01:  # End of file
                break
            elif rec_type == 0x02:  # Extended segment address
                if byte_count != 2:
                    raise ValueError(f"Line {lineno}: invalid extended segment record length")
                ext_segment_base = ((data[0] << 8) | data[1]) << 4
            elif rec_type == 0x04:  # Extended linear address
                if byte_count != 2:
                    raise ValueError(f"Line {lineno}: invalid extended linear address length")
                ext_linear_base = ((data[0] << 8) | data[1]) << 16
            elif rec_type in (0x03, 0x05):  # Start segment/linear address (entry point metadata)
                continue
            else:
                raise ValueError(f"Line {lineno}: unsupported record type 0x{rec_type:02X}")

    return entries


def write_mem(entries: list[tuple[int, int]], mem_path: Path, width_hex: int = 2) -> None:
    """Write byte entries as @<hex_addr> markers and hex values for $readmemh."""
    lines: list[str] = []
    expected_addr: int | None = None
    fmt = f"0{width_hex}X"

    for addr, val in entries:
        if expected_addr is None or addr != expected_addr:
            lines.append(f"@{addr:X}")
        lines.append(format(val, fmt))
        expected_addr = addr + 1

    mem_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="ascii")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Convert an Intel HEX file to a Verilog $readmemh .mem file with @<hex_addr> markers."
    )
    parser.add_argument("input_hex", type=Path, help="Input Intel HEX (.hex) file")
    parser.add_argument("output_mem", type=Path, help="Output Verilog memory (.mem) file")
    args = parser.parse_args()

    try:
        entries = parse_ihex(args.input_hex)
        write_mem(entries, args.output_mem)
    except (OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())