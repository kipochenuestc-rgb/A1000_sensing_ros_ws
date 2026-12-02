"""Shared topic remapping; frame IDs and standard ROS topics stay unchanged."""
import json
from pathlib import Path

SENSING_NAMESPACE = '/sensing'
ROOT = Path(__file__).resolve().parents[2]
REMAPS = json.loads((ROOT / 'capture/config/topic_remappings.json').read_text())
PROTECTED = {'/tf', '/tf_static', '/clock', '/rosout', '/parameter_events'}
if PROTECTED.intersection(REMAPS) or len(set(REMAPS.values())) != len(REMAPS):
    raise ValueError('Invalid sensor remappings: protected topic or duplicate destination')
if any(not old.startswith('/') or not new.startswith('/sensing/') for old, new in REMAPS.items()):
    raise ValueError('Sensor mappings must be absolute and use /sensing/')

def topic(name):
    return REMAPS.get(name, name)
