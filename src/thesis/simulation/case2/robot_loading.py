"""Case2 binding of the unchanged shared UR5e loader to a verified model path."""
from types import FunctionType
from thesis.benchmarks import industrial_kitting_pybullet as shared
from thesis.configs.robot_config import UR5E_HANDE_KITTING_CONFIG
from thesis.portable import robot_config
from thesis.proposers.rcp_resources import selected_contract, PORTABLE


def load_robot(robot):
    if selected_contract() != PORTABLE:
        return shared.load_robot(robot)
    config, receipts = robot_config(UR5E_HANDE_KITTING_CONFIG)
    scope = dict(shared.load_robot.__globals__, UR5E_HANDE_KITTING_CONFIG=config)
    function = FunctionType(shared.load_robot.__code__, scope, shared.load_robot.__name__,
                            shared.load_robot.__defaults__, shared.load_robot.__closure__)
    return function(robot)
