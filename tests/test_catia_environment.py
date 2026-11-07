import unittest


from pipe_ui.catia_environment import (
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


if __name__ == "__main__":
    unittest.main()
