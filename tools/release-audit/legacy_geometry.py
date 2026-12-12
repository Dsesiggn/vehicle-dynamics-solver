"""Check original CR26 script geometry and its Plotly payload in original axes."""
from pathlib import Path
import runpy
import sys
from types import ModuleType
import unittest
from unittest.mock import Mock, patch

import numpy as np


class LegacyGeometry(unittest.TestCase):
    def test_front_markers_paths_and_display_data(self):
        # Capture the real script's Figure/Scatter3d calls. Plotly display and
        # GUI dependencies belong to the original standalone visualization.
        plots = ModuleType("plotly.graph_objects")
        figure = Mock()
        plots.Figure = Mock(return_value=figure)
        plots.Scatter3d = dict
        package = ModuleType("plotly")
        package.graph_objects = plots
        with patch.dict(sys.modules, {"plotly": package, "plotly.graph_objects": plots}):
            model = runpy.run_path(str(Path("FS-CR26.py").resolve()), run_name="__main__")
        plots.Figure.assert_called_once_with()
        figure.show.assert_called_once_with()
        trace_data = [call.args[0] for call in figure.add_trace.call_args_list]
        self.assertEqual(len(trace_data), 15)

        left = model["cr26_front_left"]
        right = model["cr26_front_right"]
        self.assertEqual(left.keys(), right.keys())
        for name, point in left.items():
            # The original source uses X lateral, Y longitudinal, Z vertical.
            self.assertEqual(np.shape(point), (3,))
            self.assertTrue(np.isfinite(point).all())
            np.testing.assert_array_equal(right[name], point * [-1, 1, 1])

        paths = {
            "UCA": ("uca_front", "uca_outer", "uca_rear"),
            "LCA": ("lca_front", "lca_outer", "lca_rear"),
            "Tie Rod": ("tie_rod_inner", "tie_rod_outer"),
            "Upright": ("uca_outer", "wheel_center", "lca_outer", "tie_rod_outer", "wheel_center"),
            "Kingpin": ("uca_outer", "lca_outer"),
        }
        named = {trace["name"]: trace for trace in trace_data if "name" in trace}
        self.assertEqual(len(named), 10)
        for side, points in (("Left", left), ("Right", right)):
            for part, keys in paths.items():
                trace = named[f"{part} {side}"]
                xyz = np.column_stack([trace[axis] for axis in "xyz"])
                np.testing.assert_array_equal(xyz, [points[key] for key in keys])
        bulkhead_keys = ("uca_front", "uca_rear", "lca_front", "lca_rear", "tie_rod_inner")
        bulkheads = [trace for trace in trace_data if "name" not in trace]
        for key, trace in zip(bulkhead_keys, bulkheads, strict=True):
            np.testing.assert_array_equal(np.column_stack([trace[axis] for axis in "xyz"]),
                                          [left[key], right[key]])


if __name__ == "__main__":
    unittest.main()
