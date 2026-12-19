"""Check generated topic names and ROS2 node symbol hygiene without requiring host ROS2."""

import ast
import builtins
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "swarmnet_ros2" / "swarmnet_follower"))

from swarmnet_follower.topics import state_topic


def _collect_undefined_globals(source_path: Path) -> list[str]:
    """Return any runtime Name(Load) references not bound in module, local, or builtin scopes."""
    tree = ast.parse(source_path.read_text(encoding="utf-8"), filename=str(source_path))
    has_future_annotations = any(
        isinstance(n, ast.ImportFrom)
        and n.module == "__future__"
        and any(a.name == "annotations" for a in n.names)
        for n in tree.body
    )

    def _target_names(node: ast.AST) -> set[str]:
        out: set[str] = set()
        if isinstance(node, ast.Name):
            out.add(node.id)
        elif isinstance(node, (ast.Tuple, ast.List)):
            for elt in node.elts:
                out.update(_target_names(elt))
        elif isinstance(node, ast.Starred):
            out.update(_target_names(node.value))
        return out

    def _module_bindings(body: list[ast.stmt]) -> set[str]:
        bound = set(dir(builtins)) | {"__file__", "__name__"}
        for stmt in body:
            for node in ast.walk(stmt):
                if isinstance(node, ast.Import):
                    bound.update((a.asname or a.name.split(".")[0]) for a in node.names)
                elif isinstance(node, ast.ImportFrom):
                    bound.update((a.asname or a.name) for a in node.names)
                elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                    bound.add(node.name)
                elif isinstance(node, ast.Assign):
                    for t in node.targets:
                        bound.update(_target_names(t))
                elif isinstance(node, ast.AnnAssign):
                    bound.update(_target_names(node.target))
                elif isinstance(node, ast.AugAssign):
                    bound.update(_target_names(node.target))
        return bound

    module_env = _module_bindings(tree.body)
    errors: list[str] = []

    class _Visitor(ast.NodeVisitor):
        def __init__(self) -> None:
            self.scopes: list[set[str]] = [module_env]

        def _is_bound(self, ident: str) -> bool:
            return any(ident in s for s in self.scopes)

        def visit_Name(self, node: ast.Name) -> None:
            if isinstance(node.ctx, ast.Load) and not self._is_bound(node.id):
                errors.append(f"{source_path.name}:{node.lineno}: undefined name '{node.id}'")

        def _local_bindings(self, stmts: list[ast.stmt]) -> set[str]:
            locs: set[str] = set()
            for node in stmts:
                for sub in ast.walk(node):
                    if isinstance(sub, (ast.FunctionDef, ast.AsyncFunctionDef)) and sub not in stmts:
                        continue
                    if isinstance(sub, ast.Import):
                        locs.update((a.asname or a.name.split(".")[0]) for a in sub.names)
                    elif isinstance(sub, ast.ImportFrom):
                        locs.update((a.asname or a.name) for a in sub.names)
                    elif isinstance(sub, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                        locs.add(sub.name)
                    elif isinstance(sub, ast.Assign):
                        for t in sub.targets:
                            locs.update(_target_names(t))
                    elif isinstance(sub, (ast.AugAssign, ast.AnnAssign)):
                        locs.update(_target_names(sub.target))
                    elif isinstance(sub, (ast.For, ast.AsyncFor)):
                        locs.update(_target_names(sub.target))
                    elif isinstance(sub, (ast.With, ast.AsyncWith)):
                        for item in sub.items:
                            if item.optional_vars:
                                locs.update(_target_names(item.optional_vars))
                    elif isinstance(sub, ast.ExceptHandler) and sub.name:
                        locs.add(sub.name)
                    elif isinstance(sub, ast.NamedExpr):
                        locs.update(_target_names(sub.target))
            return locs

        def _visit_fn(self, node: ast.FunctionDef | ast.AsyncFunctionDef) -> None:
            for d in node.decorator_list:
                self.visit(d)
            for d in node.args.defaults:
                self.visit(d)
            for d in node.args.kw_defaults:
                if d is not None:
                    self.visit(d)
            if not has_future_annotations:
                for a in (*node.args.posonlyargs, *node.args.args, *node.args.kwonlyargs):
                    if a.annotation:
                        self.visit(a.annotation)
                if node.returns:
                    self.visit(node.returns)
            params = {
                a.arg
                for a in (
                    *node.args.posonlyargs,
                    *node.args.args,
                    *node.args.kwonlyargs,
                    *([node.args.vararg] if node.args.vararg else []),
                    *([node.args.kwarg] if node.args.kwarg else []),
                )
            }
            locs = params | self._local_bindings(node.body)
            self.scopes.append(locs)
            for s in node.body:
                self.visit(s)
            self.scopes.pop()

        def visit_FunctionDef(self, node: ast.FunctionDef) -> None:
            self._visit_fn(node)

        def visit_AsyncFunctionDef(self, node: ast.AsyncFunctionDef) -> None:
            self._visit_fn(node)

        def visit_ClassDef(self, node: ast.ClassDef) -> None:
            for b in node.bases:
                self.visit(b)
            for kw in node.keywords:
                self.visit(kw.value)
            for d in node.decorator_list:
                self.visit(d)
            locs = {s.name for s in node.body if isinstance(s, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef))}
            self.scopes.append(locs)
            for s in node.body:
                self.visit(s)
            self.scopes.pop()

        def visit_AnnAssign(self, node: ast.AnnAssign) -> None:
            if not has_future_annotations:
                self.visit(node.annotation)
            if node.value is not None:
                self.visit(node.value)

        def visit_Lambda(self, node: ast.Lambda) -> None:
            for d in node.args.defaults:
                self.visit(d)
            params = {a.arg for a in (*node.args.posonlyargs, *node.args.args, *node.args.kwonlyargs)}
            self.scopes.append(params)
            self.visit(node.body)
            self.scopes.pop()

        def _visit_comp(self, generators: list[ast.comprehension], elts: list[ast.AST]) -> None:
            comp_vars: set[str] = set()
            for g in generators:
                self.scopes.append(comp_vars)
                self.visit(g.iter)
                self.scopes.pop()
                comp_vars.update(_target_names(g.target))
                self.scopes.append(comp_vars)
                for cond in g.ifs:
                    self.visit(cond)
                self.scopes.pop()
            self.scopes.append(comp_vars)
            for e in elts:
                self.visit(e)
            self.scopes.pop()

        def visit_ListComp(self, node: ast.ListComp) -> None:
            self._visit_comp(node.generators, [node.elt])

        def visit_SetComp(self, node: ast.SetComp) -> None:
            self._visit_comp(node.generators, [node.elt])

        def visit_GeneratorExp(self, node: ast.GeneratorExp) -> None:
            self._visit_comp(node.generators, [node.elt])

        def visit_DictComp(self, node: ast.DictComp) -> None:
            self._visit_comp(node.generators, [node.key, node.value])

    _Visitor().visit(tree)
    return errors


def test_ros2_node_modules_have_no_undefined_globals():
    v2_root = Path(__file__).parents[1]
    targets = [
        v2_root / "swarmnet_ros2" / "swarmnet_master" / "swarmnet_master" / "master_node.py",
        v2_root / "swarmnet_ros2" / "swarmnet_master" / "swarmnet_master" / "map_ui_node.py",
        v2_root / "swarmnet_ros2" / "swarmnet_follower" / "swarmnet_follower" / "follower_node.py",
    ]
    for path in targets:
        assert _collect_undefined_globals(path) == []


def test_all_fleet_state_topics_are_distinct_valid_ros_names():
    names = [state_topic(drone_id) for drone_id in range(1, 51)]
    assert len(set(names)) == 50
    for name in names:
        assert all(re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", token) for token in name.split("/")[1:])
    assert names[0] == "/swarm/drone_1/state"


@pytest.mark.parametrize("drone_id", [0, -1, True, "1"])
def test_invalid_drone_ids_are_rejected(drone_id):
    with pytest.raises(ValueError):
        state_topic(drone_id)
