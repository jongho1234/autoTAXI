"""Static regression checks for the persistent Town03 setup; not a CARLA test."""
from pathlib import Path
import unittest


SCRIPT = Path(__file__).resolve().parents[2] / "scripts/run/interactive_persistent_demo.sh"


class Town03GoalPlannerStartupTests(unittest.TestCase):
    def test_global_goal_connector_setting_loaded_at_bpp_construction(self):
        import yaml
        root = SCRIPT.parents[2]
        params = yaml.safe_load((root/'config/maps/town03_behavior_path_planner.param.yaml').read_text())['/**']['ros__parameters']
        self.assertEqual(params['refine_goal_search_radius_range'], 0.0)
        goal = yaml.safe_load((root/'config/maps/town03_goal_planner.param.yaml').read_text())['/**']['ros__parameters']
        self.assertNotIn('refine_goal_search_radius_range', goal)
        text = SCRIPT.read_text()
        self.assertIn('town03_behavior_path_planner.param.yaml:/opt/autoware/autoware_launch/share/autoware_launch/config/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/behavior_path_planner.param.yaml:ro', text)
        self.assertIn('"$confirmed_goal_connector_radius" == \'0.0\'', text)
        self.assertIn('"$loaded_goal_connector_radius" == \'0.0\'', text)

    def test_startup_sets_and_readbacks_60_m(self):
        text = SCRIPT.read_text()
        block = text.split('CURRENT_ACTION="configuring right-side Ego pull-over parking"', 1)[1]
        block = block.split('# Autoware\'s modes 1 and 2 only expand', 1)[0]
        self.assertIn('goal_planner.pull_over.minimum_request_length 60.0', block)
        self.assertIn('ros2 param get /planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner goal_planner.pull_over.minimum_request_length', block)
        self.assertIn('Goal Planner activation change requires STOP and stationary Ego', block)
        self.assertIn('"$confirmed_pull_over_request_length" == \'60.0\'', block)

    def test_recovery_restores_60_m_after_stop_check(self):
        text = SCRIPT.read_text()
        block = text.split('recover_start_ready() {', 1)[1].split('reuse_current_session() {', 1)[0]
        self.assertIn('Startup recovery requires STOP and a stationary Ego', block)
        self.assertIn('$planner|goal_planner.pull_over.minimum_request_length|60.0', block)

    def test_native_drivable_area_check_retained(self):
        text = SCRIPT.read_text()
        self.assertIn('side_shift.drivable_area_check_mode', text)
        self.assertIn('corrected_v2 requires an enabled Side Shift drivable-area check', text)


if __name__ == '__main__':
    unittest.main()
