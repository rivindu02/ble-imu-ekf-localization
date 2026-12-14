"""Map real BLE advertisements to configured beacon IDs."""
import json
from pathlib import Path


def load_beacons(path):
    """Read {"B01": {"address": "AA:..."} or {"name": "..."}}; return {ADDRESS or NAME: beacon ID}."""
    lookup = {}
    for identity, b in json.loads(Path(path).read_text()).items():
        for key in ['address', 'name']:
            if b.get(key):
                lookup[b[key].upper()] = identity
    if not lookup:
        raise ValueError('no beacon address or name in '+str(path))
    return lookup


def identify(lookup, address, name):
    return lookup.get(address.upper()) or lookup.get((name or '').upper())
