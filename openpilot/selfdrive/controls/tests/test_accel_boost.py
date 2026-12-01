import os
import unittest
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR

# op-chestnut-mads takes upstream's AccelBoost (#39248) since the 4772a40c90 merge; the fork's gas override boost is gone
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost, get_accel_boost
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW

AGGRESSIVE = log.LongitudinalPersonality.aggressive
STANDARD = log.LongitudinalPersonality.standard
RELAXED = log.LongitudinalPersonality.relaxed
PLANNER = os.path.join(BASEDIR, "openpilot/selfdrive/controls/lib/longitudinal_planner.py")


def make_sm(personality=STANDARD, v_ego=0.5, plan_speed=10.0):
  # plan_speed: the plan's average speed over the next 10 s
  return {
    'selfdriveState': SimpleNamespace(personality=personality),
    'carState': SimpleNamespace(vEgo=v_ego),
    'modelV2': SimpleNamespace(position=SimpleNamespace(x=[0.0, 10.0 * plan_speed], t=[0.0, 10.0])),
  }


def run(boost, sm, accel, curve_offset=0.0, frames=600):
  for _ in range(frames):
    out = boost.update(sm, accel, curve_offset)
  return out


class TestAccelBoost(unittest.TestCase):
  def test_personality_table(self):
    self.assertEqual(get_accel_boost(RELAXED), (0.0, 0.0))
    self.assertEqual(get_accel_boost(STANDARD), (0.15, 0.1))
    self.assertEqual(get_accel_boost(AGGRESSIVE), (0.3, 0.2))

  def test_clear_road_boosts_launches(self):
    # unlike the fork's old boost (none below 10 mph), a launch with the plan running ahead is boosted
    for personality in (STANDARD, AGGRESSIVE):
      bias, gain = get_accel_boost(personality)
      out = run(AccelBoost(), make_sm(personality, v_ego=0.5), 1.0)
      self.assertAlmostEqual(out, 1.0 + gain * 1.0 + bias, places=3)

  def test_relaxed_adds_nothing(self):
    self.assertAlmostEqual(run(AccelBoost(), make_sm(RELAXED), 1.0), 1.0)

  def test_no_boost_when_the_plan_slows(self):
    self.assertAlmostEqual(run(AccelBoost(), make_sm(v_ego=15.0, plan_speed=14.0), 0.3), 0.3)

  def test_no_boost_while_slowing_for_a_curve(self):
    self.assertAlmostEqual(run(AccelBoost(), make_sm(), 0.3, curve_offset=-0.2), 0.3)

  def test_bias_drops_within_a_second_when_a_slowdown_shows_up(self):
    boost = AccelBoost()
    run(boost, make_sm(v_ego=15.0, plan_speed=20.0), 0.5)
    out = run(boost, make_sm(v_ego=15.0, plan_speed=14.0), -0.8, frames=20)
    self.assertAlmostEqual(out, -0.8, places=2)

  def test_reset_clears_the_bias(self):
    boost = AccelBoost()
    run(boost, make_sm(), 0.0)
    boost.reset()
    self.assertEqual(boost.bias_filter.x, 0.0)


class TestPlannerUsesAccelBoost(unittest.TestCase):
  # the planner needs a full SubMaster to run, so check its source
  def setUp(self):
    with open(PLANNER) as f:
      self.src = f.read()

  def test_planner_applies_upstream_boost(self):
    self.assertIn("self.accel_boost = AccelBoost()", self.src)
    self.assertIn("self.accel_boost.reset()", self.src)
    self.assertIn("output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)", self.src)

  def test_planner_publishes_the_applied_boost(self):
    # upstream stopped filling accelBoost; the fork logs what the boost added to the model's accel for drive reports
    self.assertIn("self.accel_boost_applied = output_a_target_e2e - output_a_target_e2e_model", self.src)
    self.assertIn("longitudinalPlan.accelBoost = float(self.accel_boost_applied)", self.src)

  def test_no_second_personality_boost(self):
    self.assertNotIn("AGGRESSIVE_ACCEL_BOOST", self.src)
    self.assertNotIn("ACCEL_BOOST[", self.src)

  def test_accel_boost_is_a_live_field(self):
    self.assertIn("accelBoost", log.LongitudinalPlan.schema.fields)


class TestFollowTime(unittest.TestCase):
  def test_relaxed_follows_like_standard(self):
    # upstream #39440
    self.assertEqual(get_T_FOLLOW(RELAXED), 1.45)
    self.assertEqual(get_T_FOLLOW(STANDARD), 1.45)
    self.assertEqual(get_T_FOLLOW(AGGRESSIVE), 1.25)


if __name__ == "__main__":
  unittest.main()
