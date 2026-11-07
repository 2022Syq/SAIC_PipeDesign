import unittest


from pipe_ui.catia_environment import (
    _is_visible,
    _product_tree,
    _resolve_product_ref,
    _validate_product_refs,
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
        self.assertEqual(tree["part_count"], 3)
        self.assertEqual(tree["children"][0]["label"], "FRONT_COVER / FrontCover.1")
        self.assertEqual(tree["children"][0]["part_count"], 2)
        self.assertEqual(tree["children"][0]["children"], [])
        self.assertEqual(len(tree["children"]), 1)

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
        self.assertEqual(
            _validate_product_refs(["Product/Products/2", "Product/Products/1"]),
            ["Product/Products/1", "Product/Products/2"],
        )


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


if __name__ == "__main__":
    unittest.main()
