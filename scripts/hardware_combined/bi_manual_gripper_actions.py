#!/usr/bin/env python3
import sys
import os
import rospy
import actionlib
import subprocess

# Manually add both PYTHONPATHs
sys.path.insert(0, os.path.expanduser('~/Debojit_WS/Addverb_Heal_and_Syncro_Hardware/devel_robotH/lib/python3/dist-packages'))
#sys.path.insert(0, os.path.expanduser('~/Debojit_WS/Addverb_Heal_and_Syncro_Hardware/devel_robotW/lib/python3/dist-packages'))
#sys.path.insert(0, os.path.expanduser('~/Debojit_WS/franka_ws/devel/lib/python3/dist-packages'))

# Franka Gripper Messages
# from franka_gripper.msg import (
#     GraspAction as FrankaGraspAction,
#     GraspGoal as FrankaGraspGoal,
#     GraspEpsilon as FrankaGraspEpsilon,
#     MoveAction as FrankaMoveAction,
#     MoveGoal as FrankaMoveGoal,
#     HomingAction as FrankaHomingAction,
#     HomingGoal as FrankaHomingGoal,
# )

# Heal Gripper Messages
from addverb_cobot_msgs.msg import (
    GraspAction as HealGraspAction,
    GraspGoal as HealGraspGoal,
    ReleaseAction as HealReleaseAction,
    ReleaseGoal as HealReleaseGoal,
)


# -----------------------------------------------------------
# ENVIRONMENT SETUP HELPERS
# -----------------------------------------------------------

def source_heal_workspace():
    heal_setup = "source ~/Debojit_WS/WD/Addverb_Heal_and_Syncro_Hardware/devel/setup.bash"
    rospy.loginfo("🔧 Sourcing Heal workspace...")
    subprocess.call(heal_setup, shell=True)
    rospy.loginfo("✅ Heal workspace sourced.")

def source_franka_workspace():
    franka_setup = "source ~/Debojit_WS/franka_ws/devel/setup.bash"
    rospy.loginfo("🔧 Sourcing Franka workspace...")
    subprocess.call(franka_setup, shell=True)
    rospy.loginfo("✅ Franka workspace sourced.")


# -----------------------------------------------------------
# GRIPPER CLASSES
# -----------------------------------------------------------

class HealWGripperSimpleController:
    def __init__(self):
        self.grasp_client = actionlib.SimpleActionClient("/robotA/grasp_action", HealGraspAction)
        self.release_client = actionlib.SimpleActionClient("/robotA/release_action", HealReleaseAction)

        rospy.loginfo("⏳ Waiting for Heal gripper action servers...")
        self.grasp_client.wait_for_server()
        self.release_client.wait_for_server()
        rospy.loginfo("✅ Connected to Heal gripper action servers.")

    def close_gripper(self, grasp_force=10):
        goal = HealGraspGoal()
        goal.grasp_force = grasp_force
        rospy.loginfo(f"📤 Heal: Closing gripper with force {grasp_force} N")
        self.grasp_client.send_goal(goal)
        self.grasp_client.wait_for_result()
        rospy.loginfo("✅ Heal gripper closed.")

    def open_gripper(self):
        goal = HealReleaseGoal()
        rospy.loginfo("📤 Heal: Opening gripper.")
        self.release_client.send_goal(goal)
        self.release_client.wait_for_result()
        rospy.loginfo("✅ Heal gripper opened.")

class HealBGripperSimpleController:
    def __init__(self):
        self.grasp_client = actionlib.SimpleActionClient("/robotB/grasp_action", HealGraspAction)
        self.release_client = actionlib.SimpleActionClient("/robotB/release_action", HealReleaseAction)

        rospy.loginfo("⏳ Waiting for Heal gripper action servers...")
        self.grasp_client.wait_for_server()
        self.release_client.wait_for_server()
        rospy.loginfo("✅ Connected to Heal gripper action servers.")

    def close_gripper(self, grasp_force=10):
        goal = HealGraspGoal()
        goal.grasp_force = grasp_force
        rospy.loginfo(f"📤 Heal: Closing gripper with force {grasp_force} N")
        self.grasp_client.send_goal(goal)
        self.grasp_client.wait_for_result()
        rospy.loginfo("✅ Heal gripper closed.")

    def open_gripper(self):
        goal = HealReleaseGoal()
        rospy.loginfo("📤 Heal: Opening gripper.")
        self.release_client.send_goal(goal)
        self.release_client.wait_for_result()
        rospy.loginfo("✅ Heal gripper opened.")


class FrankaGripperSimpleController:
    def __init__(self):
        self.move_client = actionlib.SimpleActionClient("/franka_gripper/move", FrankaMoveAction)
        self.grasp_client = actionlib.SimpleActionClient("/franka_gripper/grasp", FrankaGraspAction)
        self.homing_client = actionlib.SimpleActionClient("/franka_gripper/homing", FrankaHomingAction)

        rospy.loginfo("⏳ Waiting for Franka gripper action servers...")
        self.move_client.wait_for_server()
        self.grasp_client.wait_for_server()
        self.homing_client.wait_for_server()
        rospy.loginfo("✅ Connected to Franka gripper action servers.")

    def open_gripper(self, width=0.08, speed=0.1):
        goal = FrankaMoveGoal(width=width, speed=speed)
        rospy.loginfo(f"📤 Franka: Opening gripper to width={width}, speed={speed}")
        self.move_client.send_goal(goal)
        self.move_client.wait_for_result()
        rospy.loginfo("✅ Franka gripper opened.")

    def close_gripper(self, width=0.04, speed=0.1, force=10.0, eps_inner=0.03, eps_outer=0.03):
        goal = FrankaGraspGoal()
        goal.width = width
        goal.speed = speed
        goal.force = force
        goal.epsilon = FrankaGraspEpsilon(inner=eps_inner, outer=eps_outer)

        rospy.loginfo(f"📤 Franka: Closing gripper with width={width}, speed={speed}, force={force}")
        self.grasp_client.send_goal(goal)
        self.grasp_client.wait_for_result()
        result = self.grasp_client.get_result()
        rospy.loginfo(f"✅ Franka grasp result: success = {result.success}")
        return result.success

    def homing_gripper(self):
        goal = FrankaHomingGoal()
        rospy.loginfo("📤 Franka: Sending homing command.")
        self.homing_client.send_goal(goal)
        self.homing_client.wait_for_result()
        rospy.loginfo("✅ Franka homing complete.")


# -----------------------------------------------------------
# MAIN EXECUTION
# -----------------------------------------------------------

if __name__ == "__main__":
    try:
        rospy.init_node("bi_manual_gripper_controller", anonymous=True)
        
        # # 2. Franka gripper actions
        # source_franka_workspace()
        # franka_gripper = FrankaGripperSimpleController()
        # #franka_gripper.open_gripper()
        # franka_gripper.close_gripper()
        # # #franka_gripper.homing_gripper()

        # # # 1. Heal gripper actions
        source_heal_workspace()
        #heal_gripperB = HealBGripperSimpleController()
        heal_gripperW = HealWGripperSimpleController()
        heal_gripperW.open_gripper()
        #heal_gripperW.close_gripper()
        #heal_gripperB.open_gripper()
        #heal_gripperB.close_gripper()
        

    except rospy.ROSInterruptException:
        pass
