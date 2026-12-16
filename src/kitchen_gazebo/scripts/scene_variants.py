#!/usr/bin/env python3
"""The scene variants of config/scene.yaml (V0..V9): which objects are missing, which facts differ
and which situations the skills server brings about during the run. kitchen_skills.py applies the
variant it was launched with; kitchen_sim.launch.py reads the `absent` list itself when spawning.

    python3 scene_variants.py V4      # prints what the variant changes
"""
import copy
import json
import os
import sys

import yaml


def apply_variant(scene, variant):
    """A copy of `scene` with `variant` applied: the absent objects are removed from `objects`,
    `facts` are overwritten by the variant's, `flags` holds the variant's flags (empty if none) and
    `variant` says which one is in force."""
    variants = scene.get('variants', {})
    if variant not in variants:
        raise ValueError(f'unknown variant "{variant}" (known: {", ".join(variants)})')
    spec = variants[variant] or {}
    out = copy.deepcopy(scene)
    for name in spec.get('absent', []):
        out['objects'].pop(name, None)
    facts = out.setdefault('facts', {})
    for key, value in spec.get('facts', {}).items():
        if isinstance(value, dict):
            facts.setdefault(key, {}).update(value)
        else:
            facts[key] = value
    out['flags'] = dict(spec.get('flags', {}))
    out['variant'] = {'name': variant, 'description': spec.get('description', '')}
    return out


def main():
    scene_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'scene.yaml')
    with open(scene_file) as f:
        scene = yaml.safe_load(f)
    applied = apply_variant(scene, sys.argv[1] if len(sys.argv) > 1 else 'V0')
    print(json.dumps({'variant': applied['variant'], 'objects': sorted(applied['objects']),
                      'facts': applied['facts'], 'flags': applied['flags']}, indent=1))


if __name__ == '__main__':
    main()
