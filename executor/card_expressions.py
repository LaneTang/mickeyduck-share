"""Small expression language for task-card data. No arbitrary Python execution."""
import ast
import math
import operator

MATH = {name: getattr(math, name) for name in
        ("radians", "degrees", "atan2", "hypot", "sin", "cos", "sqrt")}
FUNCTIONS = {"abs": abs, "min": min, "max": max,
             "clamp": lambda x, low, high: max(low, min(high, x))}
BINARY = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul,
          ast.Div: operator.truediv, ast.Mod: operator.mod}
COMPARE = {ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt,
           ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge,
           ast.Is: operator.is_, ast.IsNot: operator.is_not,
           ast.In: lambda x, y: x in y, ast.NotIn: lambda x, y: x not in y}


def evaluate(expression, context):
    if not isinstance(expression, str):
        return expression
    if len(expression) > 2048:
        raise ValueError("expression too long")
    tree = ast.parse("(" + expression + "\n)", mode="eval")
    if sum(1 for _ in ast.walk(tree)) > 150:
        raise ValueError("expression too complex")

    def run(node):
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Name):
            return context[node.id]
        if isinstance(node, ast.Attribute):
            if node.attr.startswith("_"):
                raise ValueError("private attributes forbidden")
            value = run(node.value)
            if not isinstance(value, dict):
                raise ValueError("attributes require a mapping")
            return value[node.attr]
        if isinstance(node, (ast.List, ast.Tuple)):
            return [run(x) for x in node.elts]
        if isinstance(node, ast.BinOp) and type(node.op) in BINARY:
            left, right = run(node.left), run(node.right)
            if type(left) not in (int, float) or type(right) not in (int, float):
                raise ValueError("arithmetic requires numbers")
            return BINARY[type(node.op)](left, right)
        if isinstance(node, ast.UnaryOp):
            value = run(node.operand)
            if isinstance(node.op, ast.Not):
                return not value
            if isinstance(node.op, ast.USub):
                return -value
            if isinstance(node.op, ast.UAdd):
                return +value
        if isinstance(node, ast.BoolOp):
            value = None
            for item in node.values:
                value = run(item)
                if isinstance(node.op, ast.And) and not value:
                    return value
                if isinstance(node.op, ast.Or) and value:
                    return value
            return value
        if isinstance(node, ast.Compare):
            left = run(node.left)
            for op, comparator in zip(node.ops, node.comparators):
                right = run(comparator)
                if type(op) not in COMPARE or not COMPARE[type(op)](left, right):
                    return False
                left = right
            return True
        if isinstance(node, ast.IfExp):
            return run(node.body if run(node.test) else node.orelse)
        if isinstance(node, ast.Call) and not node.keywords and len(node.args) <= 8:
            function = None
            if isinstance(node.func, ast.Name):
                function = FUNCTIONS.get(node.func.id)
            elif isinstance(node.func, ast.Attribute) and isinstance(node.func.value, ast.Name):
                if node.func.value.id == "math":
                    function = MATH.get(node.func.attr)
            if function:
                return function(*(run(arg) for arg in node.args))
        raise ValueError(f"unsupported card expression: {type(node).__name__}")

    return run(tree.body)
