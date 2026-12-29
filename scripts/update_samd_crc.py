#!/usr/bin/env python3
# Add the image size and CRC required by some SAMD bootloaders
#
# Copyright (C) 2026  Timofey Titovets <nefelim4ag@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import optparse, struct, zlib

# Unused entry in the interrupt vector table
END_ADDRESS_POS = 0x1c

def main():
    usage = "%prog -s <start address> <input.bin> <output.bin>"
    opts = optparse.OptionParser(usage)
    opts.add_option("-s", "--start", type="int", dest="start",
                    help="start address in flash")
    options, args = opts.parse_args()
    if len(args) != 2 or options.start is None:
        opts.error("Incorrect arguments")
    with open(args[0], 'rb') as f:
        data = bytearray(f.read())
    data.extend(b'\x00' * (-len(data) % 4))
    # Store the address of the CRC and then append the CRC
    struct.pack_into('<I', data, END_ADDRESS_POS, options.start + len(data))
    data.extend(struct.pack('<I', zlib.crc32(data) & 0xffffffff))
    with open(args[1], 'wb') as f:
        f.write(data)

if __name__ == '__main__':
    main()
