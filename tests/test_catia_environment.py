import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


from pipe_ui.catia_environment import (
    _iges_has_non_null_directory_entity,
    _is_visible,
    _paste_product_export,
    _product_tree,
    _resolve_product_ref,
    _validate_product_refs,
    export_flat_catpart,
    export_product_parts,
)


class Collection:
    def __init__(self, items):
        self._items = list(items)

    @property
    def Count(self):
        return len(self._items)

    def Item(self, index):
        return self._items[index - 1]


class Product:
    def __init__(self, name, part_number=None, children=()):
        self.Name = name
        self.PartNumber = part_number or name
        self.Products = Collection(children)


class ProductTreeTests(unittest.TestCase):
    def test_tree_keeps_occurrence_paths_and_counts_leaf_parts(self):
        repeated_a = Product("PartA.1", "PART_A")
        repeated_b = Product("PartA.2", "PART_A")
        assembly = Product("FrontCover.1", "FRONT_COVER", [repeated_a, repeated_b])
        root = Product("Vehicle", "VEHICLE", [assembly, Product("PartB.1", "PART_B")])

        tree = _product_tree(root)[0]

        self.assertEqual(tree["ref"], "Product")
        self.assertEqual(tree["kind"], "Product")
        self.assertTrue(tree["selectable"])
        self.assertEqual(tree["part_count"], 3)
        self.assertEqual(tree["children"][0]["label"], "FRONT_COVER / FrontCover.1")
        self.assertEqual(tree["children"][0]["part_count"], 2)
        self.assertEqual(len(tree["children"]), 2)
        self.assertEqual(tree["children"][1]["ref"], "Product/Products/2")
        self.assertEqual(tree["children"][1]["kind"], "Part")
        self.assertTrue(tree["children"][1]["selectable"])
        nested = tree["children"][0]["children"]
        self.assertEqual([node["ref"] for node in nested], [
            "Product/Products/1/Products/1", "Product/Products/1/Products/2"])
        self.assertTrue(all(node["kind"] == "Part" and node["selectable"] for node in nested))

    def test_root_direct_leaf_parts_are_individually_selectable(self):
        leaves = [Product(f"Sphere_{index:02d}.1") for index in range(1, 10)]
        leaves.append(Product("Reference_Points.1"))
        root = Product("Nine_Spheres", children=leaves)
        # Native modeling containers cannot become environment selection rows.
        leaves[0].Bodies = Collection([SimpleNamespace(Name="Body.1")])
        leaves[0].HybridBodies = Collection([SimpleNamespace(Name="Points")])
        leaves[0].Shapes = Collection([SimpleNamespace(Name="Sphere.1")])

        tree = _product_tree(root)[0]

        self.assertEqual(tree["part_count"], 10)
        self.assertEqual(len(tree["children"]), 10)
        self.assertEqual([node["ref"] for node in tree["children"]],
                         [f"Product/Products/{index}" for index in range(1, 11)])
        self.assertTrue(all(node["selectable"] and node["kind"] == "Part"
                            and node["children"] == [] for node in tree["children"]))

    def test_resolve_product_ref_uses_occurrence_indices(self):
        first = Product("A")
        second = Product("B")
        root = Product("Root", children=[first, second])

        self.assertIs(_resolve_product_ref(root, "Product/Products/2"), second)
        with self.assertRaisesRegex(ValueError, "引用无效"):
            _resolve_product_ref(root, "Product/Children/2")

    def test_product_selection_rejects_parent_and_child_duplicates(self):
        with self.assertRaisesRegex(ValueError, "不能同时选择"):
            _validate_product_refs(["Product", "Product/Products/1"])
        with self.assertRaisesRegex(ValueError, "不能同时选择"):
            _validate_product_refs(["Product/Products/1/Products/2", "Product/Products/1"])
        with self.assertRaisesRegex(ValueError, "选择重复"):
            _validate_product_refs(["Product/Products/1", "Product/Products/1"])
        self.assertEqual(
            _validate_product_refs(["Product/Products/2", "Product/Products/1"]),
            ["Product/Products/1", "Product/Products/2"],
        )

    def test_leaf_part_export_resolves_occurrence_without_inspecting_bodies(self):
        leaf = Product("Sphere.1", "Sphere")
        assembly = Product("Nested.1", children=[Product("Nested_Part.1")])
        document = SimpleNamespace(Product=Product("Root", children=[leaf, assembly]), Close=Mock())
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "root.CATProduct"
            source.write_bytes(b"original source")
            with patch("pipe_ui.catia_environment._catia_application", return_value=object()), \
                    patch("pipe_ui.catia_environment._source_document", return_value=(document, False)), \
                    patch("pipe_ui.catia_environment._paste_product_export") as export:
                result = export_product_parts(source, Path(directory) / "out", [
                    "Product/Products/1", "Product/Products/2"])
            self.assertEqual([part["container_type"] for part in result["parts"]], ["Part", "Product"])
            self.assertIs(export.call_args_list[0].args[2], leaf)
            self.assertIs(export.call_args_list[1].args[2], assembly)
            self.assertEqual(source.read_bytes(), b"original source")
            document.Close.assert_not_called()


class FlatCatPartTests(unittest.TestCase):
    def test_whole_catpart_exports_one_object_without_discovering_containers(self):
        document = SimpleNamespace(Part=object(), Close=Mock())
        document.ExportData = Mock(side_effect=lambda name, _kind: Path(name).write_bytes(b"whole part iges"))
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "扁平环境.CATPart"
            source.write_bytes(b"original source")
            output = Path(directory) / "out"
            with patch("pipe_ui.catia_environment._catia_application", return_value=object()), \
                    patch("pipe_ui.catia_environment._source_document", return_value=(document, False)), \
                    patch("pipe_ui.catia_environment._discover", side_effect=AssertionError("no Body discovery")):
                result = export_flat_catpart(source, output)
            self.assertEqual(len(result["parts"]), 1)
            part = result["parts"][0]
            self.assertEqual(part["container_type"], "Part")
            self.assertEqual(part["container_path"], "Part")
            self.assertEqual(part["source_ref"], f"{source.resolve()}::Part")
            self.assertEqual(Path(part["path"]).read_bytes(), b"whole part iges")
            self.assertEqual(json.loads((output / "environment_manifest.json").read_text(encoding="utf-8"))["parts"], result["parts"])
            self.assertEqual(source.read_bytes(), b"original source")
            self.assertEqual(document.ExportData.call_count, 1)
            self.assertTrue(document.ExportData.call_args.args[0].isascii())
            document.Close.assert_not_called()

    def test_failed_whole_export_closes_only_owned_document(self):
        document = SimpleNamespace(Part=object(), Close=Mock(), ExportData=Mock())
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "flat.CATPart"
            source.touch()
            with patch("pipe_ui.catia_environment._catia_application", return_value=object()), \
                    patch("pipe_ui.catia_environment._source_document", return_value=(document, True)), \
                    self.assertRaisesRegex(RuntimeError, "没有生成有效文件"):
                export_flat_catpart(source, Path(directory) / "out")
        document.Close.assert_called_once_with()


class _SelectionProperties:
    def __init__(self, show):
        self.show = show

    def GetShow(self):
        return self.show


class _Selection:
    def __init__(self, show):
        self.VisProperties = _SelectionProperties(show)
        self.cleared = 0

    def Clear(self):
        self.cleared += 1

    def Add(self, _obj):
        pass


class _Document:
    def __init__(self, show):
        self.Selection = _Selection(show)


class CatPartVisibilityTests(unittest.TestCase):
    def test_catvisproperty_show_attr_zero_is_visible(self):
        # CATIA's CatVisPropertyShow enum uses 0 for Show and 1 for NoShow.
        self.assertTrue(_is_visible(_Document(0), object()))

    def test_catvisproperty_no_show_attr_one_is_hidden(self):
        self.assertFalse(_is_visible(_Document(1), object()))

    def test_pycatia_get_show_tuple_uses_show_value(self):
        self.assertTrue(_is_visible(_Document((0, 0)), object()))
        self.assertFalse(_is_visible(_Document((0, 1)), object()))

    def test_numeric_direct_visibility_uses_catia_enum(self):
        class VisibleObject:
            Visible = 0

        class HiddenObject:
            Visible = 1

        self.assertTrue(_is_visible(_Document(1), VisibleObject()))
        self.assertFalse(_is_visible(_Document(0), HiddenObject()))

    def test_direct_boolean_visibility_takes_precedence(self):
        class VisibleObject:
            Visible = False

        self.assertFalse(_is_visible(_Document(0), VisibleObject()))


def _iges_fixture(entity_type):
    # A minimal fixed-width Directory pair, sufficient for the boundary check.
    return (f"{entity_type:8d}{'':64}D{1:7d}\n"
            f"{entity_type:8d}{'':64}D{2:7d}\n").encode("ascii")


class _ExportSelection:
    def __init__(self, application, document, items=()):
        self.application, self.document = application, document
        self.items = list(items)

    @property
    def Count2(self):
        return len(self.items)

    def Item2(self, index):
        return SimpleNamespace(Value=self.items[index - 1])

    def Clear(self):
        self.items.clear()

    def Add(self, obj):
        self.items.append(obj)

    def Copy(self):
        assert self.application.ActiveDocument is self.document
        self.application.copied = list(self.items)

    def PasteSpecial(self, mode):
        assert self.application.ActiveDocument is self.document
        assert mode == "CATProdCont"
        assert self.application.copied
        self.document.pasted = list(self.application.copied)


class _ExportDocument:
    def __init__(self, application, *, data=None, selected=(), update_error=None):
        self.application, self.data = application, data
        self.Selection = _ExportSelection(application, self, selected)
        self.Product = SimpleNamespace(Update=Mock(side_effect=update_error))
        self.Save, self.SaveAs, self.Close = Mock(), Mock(), Mock()
        self.ExportData = Mock(side_effect=self._export)

    def Activate(self):
        self.application.ActiveDocument = self

    def _export(self, path, kind):
        assert self.application.ActiveDocument is self
        assert kind == "igs" and str(path).isascii()
        Path(path).write_bytes(self.data)


class ProductExportBoundaryTests(unittest.TestCase):
    def fixture(self, payloads, *, update_error=None):
        application = SimpleNamespace()
        original_selection = [object(), object()]
        source = _ExportDocument(application, selected=original_selection)
        prior_active = _ExportDocument(application, selected=[object()])
        application.ActiveDocument = prior_active
        created = []

        def add(kind):
            self.assertEqual(kind, "Product")
            document = _ExportDocument(application, data=payloads[len(created)], update_error=update_error)
            created.append(document)
            document.Activate()
            return document

        application.Documents = SimpleNamespace(Add=Mock(side_effect=add))
        return application, source, prior_active, original_selection, created

    def assert_preserved(self, application, source, active, selected, created):
        self.assertIs(application.ActiveDocument, active)
        self.assertEqual(source.Selection.items, selected)
        self.assertEqual(len(active.Selection.items), 1)
        source.Save.assert_not_called()
        source.SaveAs.assert_not_called()
        source.Close.assert_not_called()
        active.Close.assert_not_called()
        for temporary in created:
            temporary.Close.assert_called_once_with()

    def test_type_zero_file_retries_once_in_fresh_product_and_keeps_evidence(self):
        empty, good = _iges_fixture(0), _iges_fixture(144)
        app, source, active, selected, created = self.fixture([empty, good])
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "Sphere_02.igs"
            _paste_product_export(app, source, object(), target)
            self.assertEqual(target.read_bytes(), good)
            diagnostics = list((target.parent / "_diagnostics").glob("*.empty.igs"))
            self.assertEqual(len(diagnostics), 1)
            self.assertEqual(diagnostics[0].read_bytes(), empty)
            self.assertEqual(list(target.parent.glob("*.igs")), [target])
        self.assertEqual(len(created), 2)
        self.assertIsNot(created[0], created[1])
        self.assert_preserved(app, source, active, selected, created)

    def test_repeated_null_export_rejects_before_replacing_target(self):
        empty = _iges_fixture(0)
        app, source, active, selected, created = self.fixture([empty, empty])
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "Sphere_02.igs"
            target.write_bytes(b"previous accepted input")
            with self.assertRaisesRegex(RuntimeError, "空几何：Sphere_02.igs.*重新复制后"):
                _paste_product_export(app, source, object(), target)
            self.assertEqual(target.read_bytes(), b"previous accepted input")
            diagnostics = list((target.parent / "_diagnostics").glob("*.empty.igs"))
            self.assertEqual(len(diagnostics), 2)
            self.assertTrue(all(path.read_bytes() == empty for path in diagnostics))
        self.assertEqual(len(created), 2)
        self.assert_preserved(app, source, active, selected, created)

    def test_product_update_failure_is_not_swallowed_or_retried(self):
        app, source, active, selected, created = self.fixture(
            [_iges_fixture(144)], update_error=RuntimeError("Update failed"))
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "Sphere_02.igs"
            with self.assertRaisesRegex(RuntimeError, "临时 Product 更新失败：Sphere_02.igs.*Update failed"):
                _paste_product_export(app, source, object(), target)
            self.assertFalse(target.exists())
        self.assertEqual(len(created), 1)
        created[0].ExportData.assert_not_called()
        self.assert_preserved(app, source, active, selected, created)

    def test_malformed_export_is_not_retried(self):
        app, source, active, selected, created = self.fixture([b"not IGES"])
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "Sphere_02.igs"
            with self.assertRaisesRegex(RuntimeError, "缺少 Directory"):
                _paste_product_export(app, source, object(), target)
            self.assertFalse(target.exists())
        self.assertEqual(len(created), 1)
        self.assert_preserved(app, source, active, selected, created)

    def test_directory_gate_does_not_claim_full_geometry_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "placeholder.igs"
            path.write_bytes(_iges_fixture(0))
            self.assertFalse(_iges_has_non_null_directory_entity(path))
            path.write_bytes(_iges_fixture(406))
            self.assertTrue(_iges_has_non_null_directory_entity(path))

    def test_null_product_is_not_adopted_in_an_environment_manifest(self):
        empty = _iges_fixture(0)
        app, source, active, selected, created = self.fixture([empty, empty])
        source.Product = Product("Root", children=[Product("Sphere_02")])
        with tempfile.TemporaryDirectory() as directory:
            original = Path(directory) / "case.CATProduct"
            original.write_bytes(b"unchanged source")
            output = Path(directory) / "out"
            with patch("pipe_ui.catia_environment._catia_application", return_value=app), \
                    patch("pipe_ui.catia_environment._source_document", return_value=(source, False)), \
                    self.assertRaisesRegex(RuntimeError, "空几何：Sphere_02.igs"):
                export_product_parts(original, output, ["Product/Products/1"])
            self.assertFalse((output / "environment_manifest.json").exists())
            self.assertFalse((output / "Sphere_02.igs").exists())
            self.assertEqual(original.read_bytes(), b"unchanged source")
        self.assert_preserved(app, source, active, selected, created)


if __name__ == "__main__":
    unittest.main()
