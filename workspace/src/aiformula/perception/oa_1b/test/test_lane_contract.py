import unittest
from types import SimpleNamespace

from oa_1b.contract import LANE_PREFIXES, POSE_TYPE, lane_point_prefix


def lane_endpoints(prefix):
    source = SimpleNamespace(node_namespace="/", node_name="lane_line_subscriber", topic_type=POSE_TYPE)
    return {prefix + label: [source] for label in "abc"}


class LaneContractTests(unittest.TestCase):
    def test_each_supported_prefix(self):
        for prefix in LANE_PREFIXES:
            with self.subTest(prefix=prefix):
                endpoints = lane_endpoints(prefix)
                self.assertEqual(lane_point_prefix(lambda name: endpoints.get(name, [])), prefix)

    def test_incomplete_or_mixed_group(self):
        prefix = LANE_PREFIXES[0]
        endpoints = lane_endpoints(prefix)
        source = endpoints.pop(prefix + "b")[0]
        self.assertIsNone(lane_point_prefix(lambda name: endpoints.get(name, [])))
        endpoints[prefix + "b"] = [SimpleNamespace(**dict(vars(source), node_name="different_source"))]
        self.assertIsNone(lane_point_prefix(lambda name: endpoints.get(name, [])))

    def test_duplicate_or_ambiguous_publishers(self):
        prefix = LANE_PREFIXES[0]
        endpoints = lane_endpoints(prefix)
        endpoints[prefix + "a"] *= 2
        self.assertIsNone(lane_point_prefix(lambda name: endpoints.get(name, [])))
        endpoints = {**lane_endpoints(prefix), **lane_endpoints(LANE_PREFIXES[1])}
        self.assertIsNone(lane_point_prefix(lambda name: endpoints.get(name, [])))
