#!/usr/bin/env python3
import argparse
import os
import sys

import pyrealsense2 as rs


def find_serials():
    ctx = rs.context()
    return [d.get_info(rs.camera_info.serial_number) for d in ctx.query_devices()]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--write-env', action='store_true')
    args = parser.parse_args()

    serials = find_serials()
    if not serials:
        sys.exit('no RealSense device found')
    if len(serials) > 1:
        print(f'multiple RealSense devices found: {serials}, using the first')
    serial = serials[0]
    print(serial)

    if args.write_env:
        env_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '.env')
        with open(env_path, 'w') as f:
            f.write(f'REALSENSE_SERIAL={serial}\n')
        print(f'wrote {env_path}')


if __name__ == '__main__':
    main()
