"""Select a tested turn profile from an independently read-back Intel HEX image.

This tool does not connect to hardware, launch ROS, or modify a controller.
The input must come from a fresh, complete device Flash readback, not a build file.
"""

import argparse
import hashlib
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parent.parent
FLASH_START = 0x08000000
FLASH_END = 0x08040000
PROFILES = (
    ('zero_target_pwm', ROOT/'firmware_work/stage4_zero_target_pwm/Output/MiniBalance.hex',
     '11c2b3bf55cbb84e65788137f5d937177ca17df490a87f6e1fa0398413d6d714', .14),
    ('pwm_capture', ROOT/'firmware_work/stage4_pwm_capture/Output/MiniBalance.hex',
     'e22b20da0f6ba5dc0ee787d4dc44a13d637990abf35d9b1960c56cc18b1a9172', .30),
    ('duplex_watchdog', ROOT/'firmware_work/stage0_duplex_watchdog/Output/MiniBalance.hex',
     'a94028a3a52b8efdb83adc26fd9840acda7006cdfdf2e20531b0336ab6ae16ca', .30),
)


def read_hex(path):
    image = {}
    base = 0
    ended = False
    for line in path.read_text(encoding='ascii').splitlines():
        if not line.startswith(':') or ended:
            raise ValueError('Invalid record or data after EOF')
        record = bytes.fromhex(line[1:])
        if len(record) < 5 or len(record) != record[0] + 5 or sum(record) & 0xff:
            raise ValueError('Invalid record length or checksum')
        count, address, kind = record[0], int.from_bytes(record[1:3], 'big'), record[3]
        payload = record[4:-1]
        if kind == 0:
            for i, value in enumerate(payload):
                absolute = base + address + i
                if not FLASH_START <= absolute < FLASH_END or absolute in image:
                    raise ValueError('Out-of-range or duplicate Flash address')
                image[absolute] = value
        elif kind == 1:
            if count or address:
                raise ValueError('Invalid EOF')
            ended = True
        elif kind in (2, 4):
            if count != 2 or address:
                raise ValueError('Invalid extended address')
            base = int.from_bytes(payload, 'big') << (4 if kind == 2 else 16)
        elif kind in (3, 5):
            if count != 4 or address:
                raise ValueError('Invalid start address')
        else:
            raise ValueError('Unsupported record type')
    if not ended:
        raise ValueError('Missing EOF')
    return image


def select_profile(readback, profiles=PROFILES):
    if len(readback) != FLASH_END-FLASH_START:
        raise ValueError('Readback must cover every byte of the 256 KiB Flash range')
    matches = []
    for name, path, expected_hash, horizon in profiles:
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected_hash:
            raise ValueError(f'Local reference hash mismatch: {name}')
        expected = read_hex(path)
        if all(readback.get(a) == expected.get(a, 0xff) for a in range(FLASH_START, FLASH_END)):
            matches.append((name, expected_hash, horizon))
    if len(matches) != 1:
        raise ValueError('Device Flash does not match exactly one known image')
    name, digest, horizon = matches[0]
    image = bytes(readback[a] for a in range(FLASH_START, FLASH_END))
    return {'firmware_profile': name, 'reference_hex_sha256': digest,
            'readback_flash_sha256': hashlib.sha256(image).hexdigest(),
            'flash_start': hex(FLASH_START), 'flash_size_bytes': len(image),
            'predictive_stop_horizon_s': horizon,
            'scope': 'Offline image comparison only; bind the readback to the intended MCU and current session separately.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('readback', type=Path, help='Complete device Flash readback as Intel HEX')
    args = parser.parse_args()
    try:
        print(json.dumps(select_profile(read_hex(args.readback)), indent=2))
    except (OSError, ValueError) as exc:
        parser.exit(2, f'No profile selected: {exc}\n')


if __name__ == '__main__':
    main()
