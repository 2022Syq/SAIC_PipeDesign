"""CATIA boundary tests with a deterministic Automation object graph."""
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace as NS
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from pipe_ui import catia_references as refs


class Collection:
    def __init__(self, items=()):
        self.items = list(items)

    @property
    def Count(self):
        return len(self.items)

    def Item(self, index):
        return self.items[index - 1]


class NoEnumeration(Collection):
    def Item(self, index):
        raise AssertionError("hardware modelling features must not be enumerated")


class Shape:
    def __init__(self, name, kind=refs.POINT, point=(1, 2, 3), direction=(1, 0, 0), ref=None):
        self.Name = name
        self.geometry_name = kind
        self.point = point
        self.direction = direction
        self.reference = ref or f"Reference:{name}"

    def get_point(self):
        return self.point

    def get_direction(self):
        return self.direction

    def get_points_on_curve(self):
        middle = np.array(self.point)
        offset = np.array(self.direction)
        return tuple(np.concatenate([middle - offset, middle, middle + offset]))


def container(name, shapes=(), sets=()):
    return NS(Name=name, HybridShapes=Collection(shapes), HybridBodies=Collection(sets),
              OrderedGeometricalSets=Collection())


def part_document(name, sets=(), bodies=(), full_name=""):
    return NS(Name=name, FullName=full_name, Saved=True,
              Part=NS(Name=name, HybridBodies=Collection(sets), Bodies=Collection(bodies),
                      OrderedGeometricalSets=Collection()))


def product(name, document=None, children=(), components=None):
    return NS(Name=name, Products=Collection(children),
              ReferenceProduct=NS(Parent=document),
              components=components or (1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0))


class ReferenceTests(unittest.TestCase):
    def bind(self, document):
        stack = ExitStack()
        stack.enter_context(patch.object(refs, "_catia_application",
                                        return_value=NS(ActiveDocument=document)))
        stack.enter_context(patch.object(refs, "_measurement",
            side_effect=lambda context, shape: (NS(DisplayName=shape.reference), shape)))
        stack.enter_context(patch.object(refs, "_position_components",
                                        side_effect=lambda node: node.components))
        self.addCleanup(stack.close)

    def test_arbitrary_names_and_duplicate_coordinates_remain_distinct(self):
        a = Shape("随手点", point=(2, 3, 4), ref="persistent A")
        b = Shape("随手点", point=(2, 3, 4), ref="persistent B")
        document = part_document("参考.CATPart", [container("随便集合", [a, b])])
        self.bind(document)
        preview = refs.inspect_references()
        self.assertEqual(sum(s["recommended"] for s in preview["scopes"]), 1)
        candidates = refs.read_references(None, [preview["scopes"][0]["id"]])["candidates"]
        self.assertEqual([c["name"] for c in candidates], ["随手点", "随手点"])
        self.assertEqual(candidates[0]["point"], candidates[1]["point"])
        self.assertNotEqual(candidates[0]["id"], candidates[1]["id"])
        # An unsaved source has no reliable revision. Explicit reread requires
        # reassignment, even if names and positions appear unchanged.
        again = refs.read_references(None, [preview["scopes"][0]["id"]])["candidates"]
        self.assertTrue(all(a["id"] != b["id"] for a, b in zip(candidates, again)))

    def test_hardware_modelling_features_not_enumerated_and_explicit_set_works(self):
        hardware = part_document("12116865.CATPart", [container("用户参考", [Shape("point")])],
            bodies=[NS(Name="PartBody", Shapes=NoEnumeration([object()]))])
        self.bind(hardware)
        with patch.object(refs, "_measurement", side_effect=AssertionError("no auto measurement")):
            preview = refs.inspect_references()
        self.assertFalse(any(s["recommended"] for s in preview["scopes"]))
        chosen = next(s for s in preview["scopes"] if "用户参考" in s["label"])
        points = refs.read_references(None, [chosen["id"]])["candidates"]
        self.assertEqual(len(points), 1)
        self.assertEqual(points[0]["name"], "point")

    def test_surface_part_not_automatically_recommended_and_curve_not_line(self):
        document = part_document("混合.CATPart", [container("geometry", [
            Shape("看起来像点但实际是面", kind=3), Shape("curve", kind=8),
            Shape("任意点"), Shape("任意线", kind=refs.LINE)])])
        self.bind(document)
        preview = refs.inspect_references()
        self.assertFalse(any(s["recommended"] for s in preview["scopes"]))
        points = refs.read_references(None, [preview["scopes"][0]["id"]])["candidates"]
        self.assertEqual([c["kind"] for c in points], ["point", "line"])
        self.assertEqual(len(points), 2)  # Line endpoints do not become candidates.

    def test_nested_occurrence_rotation_translation_and_repeated_part(self):
        part = part_document("参考.CATPart", [container("geometry", [
            Shape("点", point=(1, 0, 0)), Shape("线", kind=refs.LINE, point=(1, 0, 0))])])
        # Subassembly Rz(90deg), translation (10,20,30); child translation (2,0,0).
        first = product("参考.1", part, components=(1,0,0,0,1,0,0,0,1,2,0,0))
        second = product("参考.2", part, components=(1,0,0,0,1,0,0,0,1,4,0,0))
        sub = product("sub", children=[first, second],
                      components=(0,1,0,-1,0,0,0,0,1,10,20,30))
        document = NS(Name="root.CATProduct", FullName="", Product=product("root", children=[sub]))
        self.bind(document)
        preview = refs.inspect_references()
        scopes = [s["id"] for s in preview["scopes"] if s["recommended"]]
        self.assertEqual(len(scopes), 2)
        candidates = refs.read_references(None, scopes)["candidates"]
        self.assertEqual([c["point"] for c in candidates if c["kind"] == "point"],
                         [[10,23,30], [10,25,30]])
        lines = [c for c in candidates if c["kind"] == "line"]
        self.assertEqual(lines[0]["direction"], [0,1,0])
        self.assertEqual(lines[0]["endpoints"], [[10,22,30], [10,24,30]])
        self.assertEqual(len({c["id"] for c in candidates}), 4)

    def test_source_scope_reorder_rejected_and_geometry_change_invalidates_id(self):
        shape = Shape("point")
        first = container("first", [shape])
        second = container("second", [Shape("other")])
        document = part_document("references.CATPart", [first, second])
        self.bind(document)
        preview = refs.inspect_references()
        scope = next(s for s in preview["scopes"] if s["tree_path"].endswith("1:first"))
        before = refs.read_references(None, [scope["id"]])["candidates"][0]
        shape.point = (20, 30, 40)
        after = refs.read_references(None, [scope["id"]])["candidates"][0]
        self.assertNotEqual(before["id"], after["id"])
        document.Part.HybridBodies.items.reverse()
        with self.assertRaisesRegex(ValueError, "来源已变化"):
            refs.read_references(None, [scope["id"]])

    def test_parent_and_child_selection_do_not_duplicate_points(self):
        document = part_document("references.CATPart", [container("set", [Shape("point")])])
        self.bind(document)
        preview = refs.inspect_references()
        result = refs.read_references(None, [s["id"] for s in preview["scopes"]])
        self.assertEqual(len(result["candidates"]), 1)

    def test_source_file_revision_prevents_silent_same_name_replacement(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "references.CATPart"
            path.write_bytes(b"first revision")
            document = part_document(path.name, [container("set", [Shape("point")])],
                                     full_name=str(path))
            self.bind(document)
            scope = refs.inspect_references()["scopes"][0]["id"]
            old = refs.read_references(None, [scope])["candidates"][0]["id"]
            self.assertEqual(old, refs.read_references(None, [scope])["candidates"][0]["id"])
            document.Saved = False
            changed_scope = refs.inspect_references()["scopes"][0]["id"]
            first_scan = refs.read_references(None, [changed_scope])["candidates"][0]["id"]
            second_scan = refs.read_references(None, [changed_scope])["candidates"][0]["id"]
            self.assertNotEqual(first_scan, second_scan)
            document.Saved = True
            path.write_bytes(b"replaced feature in new revision")
            new = refs.read_references(None, [scope])["candidates"][0]["id"]
            self.assertNotEqual(old, new)

    def test_file_source_closes_only_document_opened_by_reader(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "references.CATPart"
            path.touch()
            document = part_document(path.name, [container("set", [Shape("point")])],
                                     full_name=str(path))
            self.bind(document)
            with patch.object(refs, "_source_document", return_value=(document, True)), \
                 patch.object(refs, "_close_if_owned") as closed:
                self.assertEqual(refs.inspect_references(str(path))["source"]["path"], str(path.resolve()))
                closed.assert_called_once_with(document, True)

    def test_invalid_transform_is_error_not_silent_local_coordinate(self):
        part = part_document("references.CATPart", [container("set", [Shape("point")])])
        leaf = product("reference.1", part)
        leaf.components = (1, 2, 3)
        document = NS(Name="root.CATProduct", FullName="", Product=product("root", children=[leaf]))
        self.bind(document)
        preview = refs.inspect_references()
        with self.assertRaisesRegex(ValueError, "装配位置"):
            refs.read_references(None, [preview["scopes"][0]["id"]])

    def test_unselected_hardware_occurrences_never_read_position(self):
        hardware = part_document("hardware.CATPart", bodies=[
            NS(Name="PartBody", Shapes=NoEnumeration([object()]))])
        reference = part_document("reference.CATPart", [container("set", [Shape("point")])])
        excluded = product("hardware.1", hardware)
        selected = product("reference.1", reference)
        document = NS(Name="root.CATProduct", FullName="",
                      Product=product("root", children=[excluded, selected]))
        self.bind(document)
        def position(node):
            if node is excluded:
                raise AssertionError("unselected hardware position was queried")
            return node.components
        with patch.object(refs, "_position_components", side_effect=position) as spy:
            preview = refs.inspect_references()
            spy.assert_not_called()
            candidates = refs.read_references(None, [s["id"] for s in preview["scopes"]
                                                      if s["recommended"]])["candidates"]
            self.assertEqual(len(candidates), 1)
            spy.assert_called_once_with(selected)


if __name__ == "__main__":
    unittest.main()
