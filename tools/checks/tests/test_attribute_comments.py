# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test the check for Sphinx ``#:`` attribute comments and its lint-runner integration."""

import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import attribute_comments
import run_python_linting as lint


def _misplaced(source: str) -> list[int]:
    return attribute_comments.find_misplaced(textwrap.dedent(source))


class FindMisplacedTests(unittest.TestCase):
    def test_comments_above_attributes_pass(self) -> None:
        source = """
            from dataclasses import dataclass

            #: Module constant.
            LIMIT = 3


            @dataclass
            class Config:
                #: First field,
                #: over two lines.
                first: int
                undocumented: int = 0
                #: Third field.
                third: str = ""
                inline: int = 1  #: Inline comments document their own line.

                def __init__(self) -> None:
                    #: Instance attribute.
                    self.value = 1
            """
        self.assertEqual(_misplaced(source), [])

    def test_comments_below_attributes_report_the_trailing_block(self) -> None:
        source = """
            class Camera:
                target: tuple
                #: World point the camera looks at.
                distance: float
                #: Eye-to-target distance.

                LIMIT = 1
            """
        self.assertEqual(_misplaced(source), [6])

    def test_comment_before_a_method_or_end_of_class_is_reported(self) -> None:
        source = """
            class A:
                value: int
                #: Documents nothing.
                def method(self) -> None:
                    pass


            class B:
                value: int
                #: Last line of the class.
            """
        self.assertEqual(_misplaced(source), [4, 11])

    def test_comment_separated_by_a_blank_line_is_reported(self) -> None:
        source = """
            #: Separated from its constant.

            LIMIT = 3
            """
        self.assertEqual(_misplaced(source), [2])

    def test_comments_above_assignments_that_sphinx_ignores_are_reported(self) -> None:
        source = """
            counter = 0
            #: Augmented assignments define nothing.
            counter += 1
            table = {}
            #: Subscript targets define nothing.
            table["key"] = 1
            #: Type aliases are not variables.
            type Alias = int


            class A:
                def __init__(self) -> None:
                    #: Attributes of other objects are not documented.
                    self.config.value = 1

                    def nested() -> None:
                        #: Nested functions are not visited.
                        self.inner = 1

                    try:
                        pass
                    except ValueError:
                        #: Except clauses are not visited.
                        self.failed = True

                def reset(self) -> None:
                    #: Only ``__init__`` documents instance attributes.
                    self.value = 0


            def build() -> None:
                class Local:
                    #: Classes inside functions are not documented.
                    value = 1
            """
        self.assertEqual(_misplaced(source), [3, 6, 8, 14, 18, 24, 28, 34])

    def test_documented_targets_in_tuples_and_try_bodies_pass(self) -> None:
        source = """
            #: Both names share the comment.
            first, second = 1, 2
            try:
                #: Try bodies are visited.
                optional = 1
            except ImportError:
                pass


            class A:
                def __init__(self, value: int) -> None:
                    try:
                        #: Try bodies are visited.
                        self.value = value
                    finally:
                        pass
            """
        self.assertEqual(_misplaced(source), [])

    def test_chained_and_starred_targets_follow_sphinx(self) -> None:
        source = """
            #: One target defines nothing, so Sphinx skips the whole assignment.
            first = table[0] = 1
            #: Starred names are documented.
            *rest, = [1]


            class A:
                def __init__(self, other: object) -> None:
                    #: Attributes of other objects make the assignment undocumented.
                    self.a = other.b = 1
                    #: Starred instance attributes are documented.
                    *self.items, = [1]
            """
        self.assertEqual(_misplaced(source), [2, 10])

    def test_tuple_targets_document_their_valid_names(self) -> None:
        source = """
            #: A tuple with one valid name is documented.
            first, table[0] = 1, 2
            #: A tuple with no valid name is not.
            table[0], table[1] = 1, 2


            class A:
                def __init__(self, other: object) -> None:
                    #: The ``self`` attribute in the tuple is documented.
                    self.a, other.b = 1, 2
            """
        self.assertEqual(_misplaced(source), [4])

    def test_inline_comment_replaces_the_block_above(self) -> None:
        source = """
            #: Sphinx ignores this block because the line has an inline comment.
            value = 1  #: Inline comments win.
            """
        self.assertEqual(_misplaced(source), [2])

    def test_form_feeds_do_not_shift_lines(self) -> None:
        source = "\x0c\n\x0c\nclass A:\n    #: Documented.\n    value = 1\n"
        self.assertEqual(attribute_comments.find_misplaced(source), [])

    def test_except_star_and_one_line_statements_follow_sphinx(self) -> None:
        source = """
            try:
                pass
            except* ValueError:
                #: Sphinx visits except* handlers.
                handled = 1
            finally:
                #: And the finally clause of try/except*.
                done = 1
            #: Assignments that do not start their line are not documented.
            if True: flag = 1
            """
        self.assertEqual(_misplaced(source), [10])

    def test_self_name_follows_sphinx_argument_order(self) -> None:
        source = """
            class A:
                def __init__(self, /, other: object) -> None:
                    #: Sphinx treats the first regular argument as ``self``.
                    other.value = 1
                    #: So ``self`` attributes are not documented here.
                    self.value = 1


            class B:
                def __init__() -> None:
                    #: Without arguments, plain names are documented.
                    value = 1
            """
        self.assertEqual(_misplaced(source), [6])

    def test_hash_colon_inside_strings_and_plain_comments_is_ignored(self) -> None:
        source = '''
            TEXT = "#: not a comment"
            # Plain comment.
            DOC = """
            #: inside a string
            """
            '''
        self.assertEqual(_misplaced(source), [])


class CheckFileTests(unittest.TestCase):
    def setUp(self) -> None:
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def test_messages_name_the_file_line_and_code(self) -> None:
        path = self.root / "module.py"
        path.write_text("class A:\n    value: int\n    #: Below.\n")
        [message] = attribute_comments.check_file(path)
        self.assertTrue(message.startswith(f"{path}:3: {attribute_comments.CODE}: "))

    def test_files_with_a_byte_order_mark_are_checked(self) -> None:
        path = self.root / "bom.py"
        path.write_bytes(b"\xef\xbb\xbfclass A:\n    value: int\n    #: Below.\n")
        self.assertEqual(len(attribute_comments.check_file(path)), 1)

    def test_unparsable_files_produce_no_messages(self) -> None:
        path = self.root / "broken.py"
        path.write_text("class A(:\n    #: Below.\n")
        self.assertEqual(attribute_comments.check_file(path), [])

    def test_runner_counts_errors_and_skips_excluded_directories(self) -> None:
        bad = "class A:\n    value: int\n    #: Below.\n"
        (self.root / "pkg").mkdir()
        (self.root / "pkg" / "module.py").write_text(bad)
        for excluded in sorted(lint.EXCLUDED_PARTS):
            for directory in (self.root / excluded, self.root / "pkg" / excluded / "nested"):
                directory.mkdir(parents=True, exist_ok=True)
                (directory / "module.py").write_text(bad)

        result = lint.run_attribute_comments(self.root, None)

        self.assertEqual(result.errors, 1)
        self.assertIn(str(self.root / "pkg" / "module.py"), result.messages[0])

    def test_runner_checks_only_the_given_files(self) -> None:
        bad = "class A:\n    value: int\n    #: Below.\n"
        for name in ("checked.py", "other.py"):
            (self.root / name).write_text(bad)

        result = lint.run_attribute_comments(self.root, [self.root / "checked.py"])

        self.assertEqual(result.errors, 1)
        self.assertIn("checked.py", result.messages[0])

    def test_tool_is_always_available(self) -> None:
        self.assertTrue(lint.discover_tools()["attribute-comments"].available)


if __name__ == "__main__":
    unittest.main()
