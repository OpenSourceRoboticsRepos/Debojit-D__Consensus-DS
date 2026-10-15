"""Import checks; ROS stand-ins do not simulate or validate hardware behavior."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
HARDWARE = ROOT / "scripts" / "hardware_combined"


class Compatibility(unittest.TestCase):
    def run_python(self, source):
        env = dict(os.environ)
        # Check source-checkout compatibility without PYTHONPATH or installation.
        env.pop("PYTHONPATH", None)
        # Outside the checkout; the 10CA demos create ./logs when imported.
        with tempfile.TemporaryDirectory() as cwd:
            result = subprocess.run([sys.executable, "-c", source], cwd=cwd, env=env,
                                    text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_legacy_core_module_import_order(self):
        self.run_python(f'''
import sys
sys.path.insert(0, {str(HARDWARE)!r})
import coordinated_sync_dsv2
assert "consensus_ds.synchronization" in sys.modules
assert "consensus_ds.obstacle_modulation" not in sys.modules
import collision_avoidance_ds
assert "consensus_ds.obstacle_modulation" in sys.modules
''')

    def test_original_imports_and_package_exports(self):
        self.run_python(f'''
import sys
sys.path.insert(0, {str(HARDWARE)!r})
import coordinated_sync_dsv2 as legacy
import collision_avoidance_ds as obstacle_legacy
import consensus_ds
from consensus_ds import synchronization, obstacle_modulation
assert legacy is synchronization
assert obstacle_legacy is obstacle_modulation
assert legacy.CoupledDSSynchronizer is consensus_ds.CoupledDSSynchronizer
assert legacy.CoupledDSOrientationSynchronizer is consensus_ds.CoupledDSOrientationSynchronizer
assert legacy.build_consensus_clock is consensus_ds.build_consensus_clock
assert obstacle_legacy.DSModulatorSphereBased is consensus_ds.DSModulatorSphereBased
assert obstacle_legacy.DSModulatorEllipsoidBased is consensus_ds.DSModulatorEllipsoidBased
assert legacy.np is synchronization.np
assert legacy.List is synchronization.List
assert "rospy" not in sys.modules
assert "PyKDL" not in sys.modules
''')

    def test_package_first_and_qualified_legacy_paths(self):
        self.run_python(f'''
import sys
sys.path.insert(0, {str(ROOT / "src")!r})
sys.path.insert(0, {str(ROOT)!r})
from consensus_ds import synchronization, obstacle_modulation
from scripts.hardware_combined import coordinated_sync_dsv2, collision_avoidance_ds
assert coordinated_sync_dsv2 is synchronization
assert collision_avoidance_ds is obstacle_modulation
''')

    def test_hardware_and_experiment_imports_with_dependency_standins(self):
        self.run_python(f'''
import importlib.util
from pathlib import Path
import sys
import types
sys.path.insert(0, {str(HARDWARE)!r})
def standin(name, names):
    obj = types.ModuleType(name)
    for symbol in names.split():
        setattr(obj, symbol, type(symbol, (), {{}}))
    sys.modules[name] = obj
standin("rospy", "")
standin("actionlib", "")
standin("serial", "")
standin("geometry_msgs", "")
standin("geometry_msgs.msg", "Pose PoseStamped")
standin("sensor_msgs", "")
standin("sensor_msgs.msg", "JointState")
standin("std_msgs", "")
standin("std_msgs.msg", "Float64MultiArray")
standin("PyKDL", "Rotation")
standin("urdf_parser_py", "")
standin("urdf_parser_py.urdf", "URDF")
standin("kdl_parser_py", "")
standin("kdl_parser_py.urdf", "treeFromParam")
standin("addverb_cobot_msgs", "")
standin("addverb_cobot_msgs.msg", "GraspAction GraspGoal ReleaseAction ReleaseGoal")
standin("trajectory_planners", "TrajectoryPlanner")
# Avoid requiring plotting and SciPy for this import resolution check.
for name in ("matplotlib", "matplotlib.pyplot", "mpl_toolkits", "mpl_toolkits.mplot3d",
             "scipy", "scipy.spatial", "scipy.spatial.transform"):
    standin(name, "Axes3D" if name.endswith("mplot3d") else "Rotation")
import ACSF_humanoidv2
import combined_dls_ik
import bi_manual_gripper_actions
import inspire_hand_gripper
import dual_home
assert ACSF_humanoidv2.DualDSSyncController
assert combined_dls_ik.DLSVelocityCommander
scripts = ["7CA-ACSFv2_box.py", "7CA-ACSFv2.py",
           "10CA-ACSFHF_BottleDemo.py", "10CA-ACSFHF_IntelDemo.py"]
for i, filename in enumerate(scripts):
    spec = importlib.util.spec_from_file_location("experiment_"+str(i), Path({str(HARDWARE)!r}) / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.DualDSSyncController is ACSF_humanoidv2.DualDSSyncController
# Main guards are deliberately not executed: no ROS node or actuator call is tested.
''')


if __name__ == "__main__":
    unittest.main()
