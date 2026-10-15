"""Compare refactored code with outputs recorded before moving any core file."""
import ast
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import types
import unittest
import warnings

from core_sequences import executable_digest, replay

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from consensus_ds import obstacle_modulation, synchronization

FIXTURES = ROOT / "tests" / "fixtures"
MANIFEST = json.loads((FIXTURES / "original_manifest.json").read_text())
GOLDEN = json.loads((FIXTURES / "original_core_outputs.json").read_text())

# Production files retained in the release that must still match the original
# baseline byte for byte. Other original files were deliberately removed.
HARDWARE = "scripts/hardware_combined/"
RETAINED_UNCHANGED = [HARDWARE + name for name in (
    "combined_dls_ik.py",
    "bi_manual_gripper_actions.py",
    "inspire_hand_gripper.py",
    "dual_home.py",
    "7CA-ACSFv2.py",
    "7CA-ACSFv2_box.py",
    "10CA-ACSFHF_IntelDemo.py",
    "10CA-ACSFHF_BottleDemo.py",
)]
# Refactor-created import shims; their behavior is checked in test_compatibility.
SHIMS = [HARDWARE + "coordinated_sync_dsv2.py", HARDWARE + "collision_avoidance_ds.py"]

# Executable AST snapshot of the release controller, excluding docstrings.
CONTROLLER = HARDWARE + "ACSF_humanoidv2.py"
CONTROLLER_AST_SHA256 = "f47256f69bc86ffb579e1047bef3b53fbb62818e47df825c91e4b782357e65d1"


class CoreRegression(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with warnings.catch_warnings():
            # Existing NumPy scalar conversion warning; no behavior is altered.
            warnings.simplefilter("ignore", DeprecationWarning)
            cls.actual = replay(synchronization, obstacle_modulation)

    def test_asynchronous(self):
        self.assertEqual(self.actual["gate_0.0"], GOLDEN["traces"]["gate_0.0"])

    def test_coupled_synchronous(self):
        self.assertEqual(self.actual["gate_1.0"], GOLDEN["traces"]["gate_1.0"])

    def test_fractional_coupling_and_explicit_steps(self):
        self.assertEqual(self.actual["gate_0.35"], GOLDEN["traces"]["gate_0.35"])

    def test_progress_quaternions_and_consensus(self):
        self.assertEqual(self.actual["edge_cases"], GOLDEN["traces"]["edge_cases"])

    def test_spherical_matrices_and_velocities(self):
        self.assertEqual(self.actual["sphere"], GOLDEN["traces"]["sphere"])

    def test_alternative_ellipsoid_and_preserved_exception(self):
        self.assertEqual(self.actual["ellipsoid"], GOLDEN["traces"]["ellipsoid"])

    def test_executable_ast_matches_reference(self):
        """Check core baseline hashes and the release controller snapshot."""
        mapping = {
            "scripts/hardware_combined/coordinated_sync_dsv2.py": "src/consensus_ds/synchronization.py",
            "scripts/hardware_combined/collision_avoidance_ds.py": "src/consensus_ds/obstacle_modulation.py",
        }
        for original, current in mapping.items():
            with self.subTest(path=current):
                source = (ROOT / current).read_text()
                self.assertEqual(executable_digest(source),
                                 MANIFEST["executable_ast_sha256"][original])
        with self.subTest(path=CONTROLLER):
            self.assertEqual(executable_digest((ROOT / CONTROLLER).read_text()),
                             CONTROLLER_AST_SHA256)

    def test_both_callbacks_use_eq18_consensus_clock(self):
        """Robot B and Robot A compute z_c with the Eq. (18) denominator 2*(N+1)."""
        clocks = {}
        for node in ast.walk(ast.parse((ROOT / CONTROLLER).read_text())):
            if isinstance(node, ast.FunctionDef) and node.name in ("ds_callback_B", "ds_callback_A"):
                assigns = [n.value for n in ast.walk(node) if isinstance(n, ast.Assign)
                           and any(isinstance(t, ast.Name) and t.id == "z_c" for t in n.targets)]
                self.assertEqual(len(assigns), 1, node.name)
                clocks[node.name] = assigns[0]
        self.assertEqual(set(clocks), {"ds_callback_B", "ds_callback_A"})
        eq18 = ast.dump(ast.parse("2 * (N + 1)", mode="eval").body)
        alpha_p, alpha_q = [0.9, 0.35], [0.6, 0.15]
        for name, expr in clocks.items():
            with self.subTest(callback=name):
                self.assertIsInstance(expr, ast.BinOp)
                self.assertIsInstance(expr.op, ast.Div)
                self.assertEqual(ast.dump(expr.right), eq18)
                # Two arms: denominator 6, identical to the package helper (z_d = 0).
                value = eval(compile(ast.Expression(expr), name, "eval"),
                             {"sum": sum, "alpha_p": alpha_p, "alpha_q": alpha_q, "N": 2, "z_d": 0.0})
                self.assertEqual(value, (sum(alpha_p) + sum(alpha_q)) / 6)
                self.assertEqual(value, synchronization.build_consensus_clock(alpha_p, alpha_q))

    def test_retained_original_files_byte_identical(self):
        for path in RETAINED_UNCHANGED:
            with self.subTest(path=path):
                self.assertEqual(hashlib.sha256((ROOT / path).read_bytes()).hexdigest(),
                                 MANIFEST["file_sha256"][path])

    def test_every_retained_production_file_is_checked(self):
        """Each hardware Python file is byte-, AST- or shim-checked; none is unaccounted for."""
        covered = set(RETAINED_UNCHANGED) | set(SHIMS) | {
            path for path in MANIFEST["executable_ast_sha256"] if path.startswith(HARDWARE)}
        present = {str(p.relative_to(ROOT)) for p in (ROOT / "scripts").rglob("*.py")}
        self.assertEqual(present, covered)

    def test_live_original_versus_refactored(self):
        """Also replay directly against the Git baseline when history is present."""
        modules = []
        for name, path in (("baseline_sync", "scripts/hardware_combined/coordinated_sync_dsv2.py"),
                           ("baseline_obstacles", "scripts/hardware_combined/collision_avoidance_ds.py")):
            result = subprocess.run(["git", "show", f'{MANIFEST["base_commit"]}:{path}'],
                                    cwd=ROOT, text=True, capture_output=True)
            if result.returncode:
                self.skipTest("Original Git history unavailable; recorded fixture still checked")
            module = types.ModuleType(name)
            exec(compile(result.stdout, path, "exec"), module.__dict__)
            modules.append(module)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", DeprecationWarning)
            self.assertEqual(replay(*modules), self.actual)

    def test_compile_retained_python_files(self):
        paths = {str(p.relative_to(ROOT)) for directory in ("scripts", "src", "tests")
                 for p in (ROOT / directory).rglob("*.py")}
        for path in sorted(paths):
            with self.subTest(path=path):
                compile((ROOT / path).read_bytes(), path, "exec")


if __name__ == "__main__":
    unittest.main()
