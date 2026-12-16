"""Instrument installed 1.9.0 Python source without changing CARLA operations."""
import ast
from pathlib import Path
import shutil
import sys

BASE = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(
    "/opt/autoware/autoware_carla_interface/lib/python3.12/site-packages/autoware_carla_interface")
TARGETS = {
    "carla_autoware.py": {"load_world", "run_bridge", "_tick_sensor"},
    "modules/carla_data_provider.py": {"request_new_actor"},
    "modules/carla_wrapper.py": {"setup_sensors", "_setup_single_sensor", "_configure_sensor_blueprint"},
}
CALLS = {"request_new_actor", "get_physics_control", "SensorWrapper", "setup_sensors",
         "get_blueprint_library", "find", "_configure_sensor_blueprint", "_create_sensor_transform",
         "spawn_actor", "try_spawn_actor", "listen", "tick", "wait_for_tick", "register_actor",
         "apply_settings", "set_world", "set_client", "load_world_if_different"}


class Instrument(ast.NodeTransformer):
    def __init__(self, filename, targets):
        self.filename, self.targets = filename, targets
        self.active = None
        self.count = 0

    def visit_FunctionDef(self, node):
        if node.name not in self.targets:
            return node
        self.active = node.name
        node = self.generic_visit(node)
        self.active = None
        start = 1 if node.body and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant) else 0
        stage = f"{self.filename}:{node.lineno}:{node.name}"
        if node.name in {"run_bridge", "_tick_sensor"}:
            node.body.insert(start, ast.parse(f"_trace_first({stage!r}, locals())").body[0])
        else:
            node.body[start:] = [self.wrap(stage + ".function", node.body[start:])]
        return node

    def wrap(self, label, body):
        self.count += 1
        wrapper = ast.parse(f"with _trace_span({label!r}, locals()):\n    pass").body[0]
        wrapper.body = body
        return wrapper

    def generic_visit(self, node):
        node = super().generic_visit(node)
        if self.active and isinstance(node, (ast.Assign, ast.Expr, ast.If, ast.Return)):
            # If conditions containing blueprint configuration need boundaries too.
            expressions = [node.test] if isinstance(node, ast.If) else [node]
            names = set()
            for expression in expressions:
                for call in ast.walk(expression):
                    if isinstance(call, ast.Call):
                        names.add(call.func.attr if isinstance(call.func, ast.Attribute) else getattr(call.func, "id", ""))
            selected = names & CALLS
            assignment = isinstance(node, ast.Assign) and any(
                ast.unparse(t) == "self.interface.ego_actor" for t in node.targets)
            if selected or assignment or isinstance(node, ast.Return):
                # Repeated runtime ticks are left alone; the first loop entry is traced.
                if self.active in {"run_bridge", "_tick_sensor"}:
                    return node
                label = f"{self.filename}:{node.lineno}:{self.active}:" + ",".join(sorted(selected or {"ego_assignment" if assignment else "return"}))
                wrapped = self.wrap(label, [node])
                after = ast.parse(f"_trace_emit({label!r}, 'AFTER', locals())").body[0]
                return [wrapped, after]
        return node


for filename, targets in TARGETS.items():
    path = BASE / filename
    source = path.read_text()
    if "_trace_span" in source:
        raise RuntimeError(f"Already instrumented: {path}")
    tree = ast.parse(source)
    found = {n.name for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    if not targets <= found:
        raise RuntimeError(f"Missing functions: {targets - found}")
    transformer = Instrument(filename, targets)
    tree = transformer.visit(tree)
    imports = ast.parse("from autoware_carla_interface.trace_runtime import span as _trace_span, emit as _trace_emit, first as _trace_first").body
    idx = 0
    if isinstance(tree.body[0], ast.Expr) and isinstance(tree.body[0].value, ast.Constant):
        idx = 1
    while idx < len(tree.body) and isinstance(tree.body[idx], ast.ImportFrom) and tree.body[idx].module == "__future__":
        idx += 1
    tree.body[idx:idx] = imports
    ast.fix_missing_locations(tree)
    header = "\n".join(source.splitlines()[:ast.parse(source).body[0].lineno - 1])
    output = header + "\n" + ast.unparse(tree) + "\n"
    compile(output, str(path), "exec")
    path.write_text(output)
    print(f"TRACE instrumented {filename}: {transformer.count} boundaries", flush=True)
shutil.copyfile(Path(__file__).with_name("trace_runtime.py"), BASE / "trace_runtime.py")
