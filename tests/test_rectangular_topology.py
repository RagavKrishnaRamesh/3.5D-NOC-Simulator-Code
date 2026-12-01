"""Geometry and routing regressions for rectangular interposers and 2D pins."""

import copy
import importlib.util
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from collections import deque

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import ga_3pt5d as ga
import generate_yaml
import pso_3p5d as pso
import pso_dp_ql_3p5d as combined
import pso_with_only_dp as dp
import pso_with_only_ql as ql
import q_learning_35d as standalone_ql
import sa_3p5d as sa
from interposer_layout import compute_interposer_plan
from native_3d_mesh.generate_yaml_mesh import _build_mesh_graph_native_3d
from topology_attachments import move_chiplet_attachments


def load_final_module(name):
    sys.path.insert(0, str(ROOT / "Final"))
    try:
        spec = importlib.util.spec_from_file_location("final_" + name, ROOT / "Final" / (name + ".py"))
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path.pop(0)


MODELS = (pso, dp, combined, ga, sa,
          load_final_module("pso_3p5d"), load_final_module("pso_with_only_dp"))


class RectangularTopologyTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.previous_cwd = Path.cwd()
        os.chdir(self.temporary.name)
        Path("Graphs").mkdir()
        shutil.copyfile(ROOT / "tests/fixtures/Graph3.txt", "Graphs/Graph3.txt")
        Path("edges.txt").write_text("3 4 1\n", encoding="utf-8")

    def tearDown(self):
        os.chdir(self.previous_cwd)
        self.temporary.cleanup()

    def test_nearest_rectangle_and_single_footprint_need_no_square_padding(self):
        self.assertEqual(compute_interposer_plan([], 1), (0, 0, {}))
        rows, cols, placements = compute_interposer_plan([{"key": 0, "w": 3, "h": 2}], 1)
        self.assertEqual((rows, cols, placements[0]), (2, 3, (0, 0, 3, 2)))
        rows, cols, placements = compute_interposer_plan(
            [{"key": index, "w": 2, "h": 2} for index in range(2)], 1)
        self.assertEqual((rows, cols), (2, 5))
        self.assertEqual(placements, {0: (0, 0, 2, 2), 1: (3, 0, 2, 2)})
        with self.assertRaises(ValueError):
            compute_interposer_plan([{"key": 0, "w": 0, "h": 2}], 1)

    def test_all_optimizer_geometries_keep_footprints_in_bounds_and_separated(self):
        for model in MODELS:
            for rows, cols, width in ((2, 3, 3), (4, 2, 4), (2, 2, 1)):
                with self.subTest(model=model.__name__, shape=(rows, cols, width)):
                    layout, _ = model.build_topology(rows, cols, width, 2, 1, 1)
                    interposer = layout[-1]["interposer"]
                    self.assertNotEqual(model.BASE_ROWS, model.BASE_COLS)
                    rectangles = []
                    for spec in interposer["chiplets"].values():
                        x, y = spec["attach_coord"]
                        left, top = x - cols + 1, y - rows + 1
                        self.assertGreaterEqual(min(left, top), 0)
                        self.assertLess(x, interposer["cols"])
                        self.assertLess(y, interposer["rows"])
                        for a, b, c, d in rectangles:
                            self.assertTrue(left >= c + 2 or a >= x + 2 or top >= d + 2 or b >= y + 2)
                        rectangles.append((left, top, x, y))
                    self.assertTrue(all(0 <= x < model.BASE_COLS and 0 <= y < model.BASE_ROWS
                                        for x, y in model.base_icrt))

    def test_hand_calculated_cost_uses_each_chiplet_router_and_projection(self):
        for model in MODELS:
            with self.subTest(model=model.__name__):
                layout, _ = model.build_topology(2, 2, 2, 2, 1, 0)
                legacy = [[list(range(8)), 0]]
                # Bottom-right pins: 0 + 3 + 2 planar hops, plus two VLs.
                self.assertEqual(model.cost_function_3p5d(legacy, layout, "edges.txt"), 7)
                selected = [[list(range(8)), 0, [1, 0]]]
                # Router 3 -> pin 1: one hop; interposer (1,0)->(3,0):
                # two hops; destination router 4 is its own pin. Two VLs.
                self.assertEqual(model.cost_function_3p5d(selected, layout, "edges.txt"), 5)
                Path("intra.txt").write_text("0 3 1\n", encoding="utf-8")
                self.assertEqual(model.cost_function_3p5d(selected, layout, "intra.txt"), 2)
                coords = model.assign_router_coordinates(8)
                repaired = model.fix_core_to_router_mapping_3p5d(copy.deepcopy(legacy), layout)
                self.assertEqual(repaired[0][2], [3, 3])
                generate = getattr(model, "generate_particle_state_3p5d", None) or model.generate_chromosome_3p5d
                generated = generate(layout, list(coords))
                self.assertEqual(len(generated[0][2]), 2)
                self.assertTrue(all(0 <= router < 4 for router in generated[0][2]))

    def particle_data(self, model=pso):
        layout, _ = model.build_topology(2, 2, 2, 2, 1, 0)
        state = [[list(range(8)), 0, [1, 0]]]
        model.VAR_COMM_SQ = 1.0
        model.write_particle_file("particle.json", "Graph3", 2, 2, 2, 2, 1, 0,
                                  state, layout, 5, 0, 0, 0, 0)
        return json.loads(Path("particle.json").read_text(encoding="utf-8"))

    def test_all_writers_round_trip_selected_pins_to_both_yaml_topologies(self):
        for model in MODELS:
            with self.subTest(model=model.__name__):
                data = self.particle_data(model)
                self.assertFalse(data["topology_hints"]["base_interposer_enabled"])
                chip = data["chiplets"][0]
                self.assertEqual(chip["chiplet_base_attach_routers"], [1, 0])
                specs = list(chip["interposer"]["chiplets"].values())
                self.assertEqual([spec["base_attach_router"] for spec in specs], [1, 0])
                self.assertEqual([spec["attach_coord"] for spec in specs], [[1, 0], [3, 0]])
                for simplified in (False, True):
                    payload = copy.deepcopy(data)
                    if simplified:
                        payload.pop("chromosome")
                    for build in (generate_yaml._build_mesh_graph, _build_mesh_graph_native_3d):
                        _, _, _, _, meshes, links = build(payload)
                        self.assertEqual([link["child_router"] for link in links], [1, 0])
                        self.assertEqual([link["parent_router"] for link in links], [1, 3])
                        self.assertEqual((meshes["C1"]["dim_y"], meshes["C1"]["dim_x"]), (2, 5))

    def test_legacy_square_particle_keeps_its_existing_bottom_right_pins(self):
        data = self.particle_data()
        data["chromosome"][0] = data["chromosome"][0][:2]
        chip = data["chiplets"][0]
        chip.pop("chiplet_base_attach_routers")
        chip["interposer"] = {"rows": 5, "cols": 5, "chiplets": {
            "C0_0": {"range": [0, 3], "attach_coord": [1, 1]},
            "C0_1": {"range": [4, 7], "attach_coord": [4, 1]},
        }}
        for build in (generate_yaml._build_mesh_graph, _build_mesh_graph_native_3d):
            _, _, _, _, meshes, links = build(data)
            self.assertEqual([link["child_router"] for link in links], [3, 3])
            self.assertEqual([link["parent_router"] for link in links], [6, 9])
            self.assertEqual((meshes["C1"]["dim_y"], meshes["C1"]["dim_x"]), (5, 5))

    def test_invalid_saved_chiplet_router_is_rejected(self):
        data = self.particle_data()
        data["chromosome"][0][2][0] = 4
        with self.assertRaisesRegex(ValueError, "outside"):
            generate_yaml._build_mesh_graph(data)

    def test_cross_unit_costs_match_the_exported_physical_links(self):
        # Two 2.5D complexes and one single-layer 3D unit exercise every
        # direction through the global base without involving TSV policy.
        for model in MODELS:
            with self.subTest(model=model.__name__):
                layout, _ = model.build_topology(2, 2, 2, 1, 2, 1)
                state = [[list(range(4)), [0] * 4, [0] * 4, 0],
                         [list(range(4, 12)), 4, [1, 0]],
                         [list(range(12, 20)), 0, [2, 3]]]
                model.VAR_COMM_SQ = 1.0
                model.write_particle_file("mixed.json", "Graph3", 2, 2, 2, 1, 2, 1,
                                          state, layout, 0, 0, 0, 0, 0)
                data = json.loads(Path("mixed.json").read_text())
                _, _, _, _, meshes, links = generate_yaml._build_mesh_graph(data)
                neighbors = {}
                for name, mesh in meshes.items():
                    cols, rows = mesh["dim_x"], mesh["dim_y"]
                    for y in range(rows):
                        for x in range(cols):
                            node = (name, y * cols + x)
                            neighbors[node] = [(name, yy * cols + xx) for xx, yy in
                                               ((x-1, y), (x+1, y), (x, y-1), (x, y+1))
                                               if 0 <= xx < cols and 0 <= yy < rows]
                for link in links:
                    parent = (link["parent"], link["parent_router"])
                    child = (link["child"], link["child_router"])
                    neighbors[parent].append(child)
                    neighbors[child].append(parent)
                # C1 is the planar 3D unit; C2/C5 are local interposers.
                nodes = [("C1", index) for index in range(4)]
                for name in ("C3", "C4", "C6", "C7"):
                    nodes.extend((name, index) for index in range(4))
                edges = []
                expected = 0
                for src in range(20):
                    distances = {nodes[src]: 0}
                    queue = deque([nodes[src]])
                    while queue:
                        node = queue.popleft()
                        for neighbor in neighbors[node]:
                            if neighbor not in distances:
                                distances[neighbor] = distances[node] + 1
                                queue.append(neighbor)
                    for dst in range(20):
                        edges.append(f"{src} {dst} 1\n")
                        expected += distances[nodes[dst]]
                Path("mixed_edges.txt").write_text("".join(edges))
                self.assertEqual(model.cost_function_3p5d(state, layout, "mixed_edges.txt"), expected)

    def test_params_only_yaml_uses_the_same_rectangular_plan(self):
        layout, _ = pso.build_topology(2, 3, 3, 2, 1, 1)
        params = dict(chip_rows=2, chip_cols=3, two5d_width=3, threeD_height=2,
                      num_2p5d_units=1, num_3d_units=1)
        self.assertEqual(generate_yaml._base_dims_from_params(params, 1), (pso.BASE_ROWS, pso.BASE_COLS))
        inferred = generate_yaml._infer_layout_from_params(params, pso.BASE_COLS, 1)
        self.assertEqual([chip["vl_coord"] for chip in inferred], [list(chip["vl_coord"]) for chip in layout])
        _, _, _, _, meshes, _ = generate_yaml._build_mesh_graph({"params": params})
        self.assertEqual((meshes["I"]["dim_y"], meshes["I"]["dim_x"]), (2, 15))

    def test_pso_movement_and_ga_crossover_retain_attachment_genes(self):
        layout, _ = pso.build_topology(2, 2, 2, 2, 1, 0)
        gene = [list(range(8)), 0, [0, 0]]
        guide = [list(range(8)), 0, [2, 3]]
        move_chiplet_attachments(gene, layout[0], 4, random.Random(1), guide,
                                cognitive=1, mutation=0)
        self.assertEqual(gene[2], [2, 3])
        move_chiplet_attachments(gene, layout[0], 4, random.Random(7), mutation=1)
        self.assertNotEqual(gene[2], [2, 3])
        ga_layout, _ = ga.build_topology(2, 2, 2, 2, 1, 0)
        parents = ([[list(range(8)), 0, [0, 1]]], [[list(range(8)), 0, [2, 3]]])
        children = ga.crossover_3p5d(parents, ga_layout)
        for child in children:
            self.assertIn(child[0][2][0], (0, 2))
            self.assertIn(child[0][2][1], (1, 3))
        sa_layout, _ = sa.build_topology(2, 2, 2, 2, 1, 0)
        changed = copy.deepcopy(parents[0])
        with patch.object(standalone_ql.random, "randrange", side_effect=[0, 0, 3]):
            standalone_ql._mutate_move_attach(changed, sa_layout)
        self.assertEqual(changed[0][2], [3, 1])

    def test_dp_and_ql_state_keys_include_each_new_attachment(self):
        state = [[list(range(8)), 0, [0, 1]]]
        changed = copy.deepcopy(state)
        changed[0][2][0] = 2
        self.assertNotEqual(dp.particle_state_cache_key(state), dp.particle_state_cache_key(changed))
        self.assertNotEqual(ql.q_state_key(state), ql.q_state_key(changed))

    def test_final_serial_and_threaded_optimizers_export_rectangular_topologies(self):
        script = '''
import json
from pathlib import Path
import pso_3p5d as pso
import pso_with_only_dp as dp
import pso_dp_multithreaded as threaded
import pipeline_paths
import generate_yaml
from native_3d_mesh import generate_yaml_mesh
pipeline_paths.GRAPHS_DIR = Path.cwd() / "Graphs"
for model in (pso, dp, threaded):
    model.run_pso_3p5d("Graph3", 2, 2, 2, 2, 1, 1, 2, 4, 0, seed=10)
    data = json.loads(Path(model.particle_output_path("Graph3")).read_text())
    assert data["base"] == {"rows": 2, "cols": 8}, data["base"]
    assert len(data["chromosome"][1][2]) == 2
    assert "chiplet_base_attach_routers" in data["chiplets"][1]
    for build in (generate_yaml._build_mesh_graph, generate_yaml_mesh._build_mesh_graph_native_3d):
        _, _, base, _, meshes, links = build(data)
        assert len(links) >= 4 if build == generate_yaml._build_mesh_graph else len(links) >= 3
        for link in links:
            for key in ("parent", "child"):
                mesh = meshes[link[key]]
                assert 0 <= link[key + "_router"] < mesh["dim_x"] * mesh["dim_y"] * mesh["dim_z"]
'''
        env = dict(os.environ, PYTHONPATH=str(ROOT / "Final"))
        result = subprocess.run([sys.executable, "-c", script], env=env, text=True,
                                capture_output=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
