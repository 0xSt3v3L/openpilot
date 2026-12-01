import ast
import os

from openpilot.common.basedir import BASEDIR
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

SELFDRIVED = os.path.join(BASEDIR, "openpilot/selfdrive/selfdrived/selfdrived.py")


class FakeParams:
  def __init__(self, values):
    self.values, self.reads = values, []

  def get_bool(self, key):
    self.reads.append(key)
    return bool(self.values[key])

  def get(self, key):
    self.reads.append(key)
    return self.values[key]


class FakeSelfdriveD:
  def __init__(self, values):
    self.params = FakeParams(values)


class TestChestnutParams(OpenpilotTestCase):
  """modeld sets ChestnutActive before it clears ChestnutLoading. Reading ChestnutLoading first means a cleared flag
  comes with the final ChestnutActive, so the falling edge of loading can raise bigModelReady."""

  def test_loading_is_read_before_active(self):
    fake = FakeSelfdriveD({"ChestnutLoading": False, "ChestnutActive": True})
    self.assertEqual(SelfdriveD._read_chestnut_params(fake), (False, True))
    self.assertEqual(fake.params.reads, ["ChestnutLoading", "ChestnutActive"])

  def test_the_pair_is_one_attribute(self):
    # the params thread swaps the pair in one assignment, so the 100 Hz loop never sees a new loading with an old active
    tree = ast.parse(open(SELFDRIVED).read())
    assigned = {t.attr for node in ast.walk(tree) if isinstance(node, ast.Assign)
                for t in node.targets if isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name) and t.value.id == "self"}
    self.assertIn("chestnut_params", assigned)
    self.assertFalse({"chestnut_loading", "chestnut_active"} & assigned)

    thread = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "params_thread")
    calls = [n for n in ast.walk(thread) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)]
    self.assertIn("_read_chestnut_params", {c.func.attr for c in calls})
    self.assertFalse(any(isinstance(a, ast.Constant) and str(a.value).startswith("Chestnut") for c in calls for a in c.args),
                     "params_thread reads a Chestnut param outside _read_chestnut_params")
