"""Exact legacy JSON and Python Random codecs, without protocol policy.

Canonical here means the existing Python JSON representation, not RFC 8785.
Python version acceptance remains the checkpoint owner's responsibility.
"""
import json
import random

def canonical_json_bytes(value):
    return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode('utf-8')


def encode_rng(rng):
    version, internal, gaussian = rng.getstate()
    return {"version": version, "internal": list(internal), "gaussian": gaussian}


def restore_rng(state):
    rng = random.Random()
    rng.setstate((state["version"], tuple(state["internal"]), state["gaussian"]))
    return rng
