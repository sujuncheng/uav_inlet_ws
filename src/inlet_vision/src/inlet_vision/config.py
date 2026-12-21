"""Shared strict YAML parsing for site-specific settings, without the ROS parameter cache."""
import math
import re

import yaml


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        self.flatten_mapping(node)
        keys = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node)
            if not isinstance(key, str) or key in keys:
                raise ValueError("Invalid or duplicate key %r" % key)
            keys.add(key)
        return super().construct_mapping(node, deep)


def read_yaml(path):
    with open(path, encoding="utf-8") as f:
        values = yaml.load(f, Loader=UniqueLoader)
    if not isinstance(values, dict):
        raise ValueError("Expected a YAML mapping: %s" % path)
    return values


def number(value, name, lower=0.0, upper=math.inf, *, inclusive=False):
    if (type(value) not in (int, float) or not math.isfinite(value)
            or (value < lower if inclusive else value <= lower) or value > upper):
        raise ValueError("Invalid %s: %r" % (name, value))
    return value


def station_id(name):
    # Version 1-H has room for at most 10 alphanumeric characters including "-U".
    if not isinstance(name, str) or not re.fullmatch("[A-Z0-9]{1,8}", name):
        raise ValueError("station must have 1-8 uppercase ASCII letters/digits")
    return name


def code_count(value):
    if type(value) is not int or value not in (3, 4):
        raise ValueError("min_codes must be 3 or 4")
    return value
