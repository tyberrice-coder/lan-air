"""OctoMap wire codes, signed key offsets, pruning and floor registration."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from tabv_rviz.saved_octomap import BinaryOctomap


def example_tree():
    # Traverse the negative octant and its upper corner to [-4, 0)^3 in voxel
    # keys. Emit a pruned floor, free cells above it, unknowns and two fine leaves.
    words = [0x0003] + [0xc000] * 13 + [0xc106, 0x1008]
    return b''.join(word.to_bytes(2, 'little') for word in words)


class SavedOctomapTests(unittest.TestCase):
    def load(self, payload, size=21, **options):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'sample.bt'
            header = f'# Octomap OcTree binary file\n#\nid OcTree\nsize {size}\nres 0.1\ndata\n'
            path.write_bytes(header.encode() + payload)
            return BinaryOctomap.load(path, **options)

    def test_pruned_and_unknown_cells_signed_coordinates_and_child_order(self):
        tree = self.load(example_tree())
        np.testing.assert_allclose(tree.origin, [-.4] * 3)
        expected = np.full((4, 4, 4), -1, np.int8)
        expected[:2, :2, :2] = 1
        expected[2:, :2, :2] = 0
        expected[:2, :2, 2:] = 0
        expected[3, 2, 2] = 1
        expected[2, 3, 3] = 0
        np.testing.assert_array_equal(tree.grid, expected)

    def test_support_and_global_to_floor_offset(self):
        tree = self.load(example_tree())
        self.assertAlmostEqual(tree.floor_surface(-.35, -.35, -.17), -.2)
        with self.assertRaises(ValueError):
            tree.floor_surface(-.15, -.35, -.2)
        local = tree.planning_map(-.19)
        self.assertAlmostEqual(local.floor_z, -.2)
        self.assertTrue(local.ground_supported(-.38, -.28, -.38, -.28))
        self.assertFalse(local.ground_supported(-.38, -.18, -.38, -.28))
        self.assertFalse(local.box_occupied(-.38, -.28, -.38, -.28, 0, .03))
        self.assertTrue(local.box_occupied(-.18, -.08, -.38, -.28, 0, .03))

    def test_invalid_payloads_fail_before_use(self):
        for payload, size in [(example_tree()[:-1], 21), (example_tree(), 20),
                              (example_tree() + b'!', 21), (b'\x00\x00', 2),
                              (b'\x03\x00' * 17, 18)]:
            with self.subTest(payload=payload, size=size), self.assertRaises(ValueError):
                self.load(payload, size)

    def test_coarse_leaf_rejected_before_dense_allocation(self):
        with self.assertRaisesRegex(ValueError, 'voxels'):
            self.load(b'\x02\x00', 2)

    def test_custom_dense_limit(self):
        for invalid in (None, -1, True, 1.1):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, 'positive integer'):
                self.load(example_tree(), max_cells=invalid)
        with self.assertRaisesRegex(ValueError, 'require 64 voxels'):
            self.load(example_tree(), max_cells=63)
        self.assertEqual(self.load(example_tree(), max_cells=64).grid.size, 64)
