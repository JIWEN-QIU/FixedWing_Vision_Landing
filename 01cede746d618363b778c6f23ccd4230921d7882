import ast
import unittest
from pathlib import Path


class RosRecorderBoundaryTest(unittest.TestCase):
    def test_recorder_is_subscribe_only_and_has_no_control_imports(self):
        source = Path(__file__).resolve().parents[1] / "native_sdf_recovery_ros_recorder.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        attributes = {
            node.func.attr for node in ast.walk(tree)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
        }
        self.assertIn("Subscriber", attributes)
        self.assertFalse({"Publisher", "ServiceProxy", "set_param", "publish", "send", "kill", "Popen"} & attributes)
        imports = {
            alias.name.split(".")[0]
            for node in ast.walk(tree)
            if isinstance(node, (ast.Import, ast.ImportFrom))
            for alias in node.names
        }
        self.assertFalse({"pymavlink", "mavutil", "subprocess", "socket"} & imports)


if __name__ == "__main__":
    unittest.main()
