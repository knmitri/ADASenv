from copy import deepcopy

from simulator.adas_stack_catalog import DEFAULT_ADAS_STACK_CATALOG, load_adas_stack_catalog, resolve_adas_executable
from simulator.config_loader import get_config
from simulator.experiment_runner import configured_vehicle, reset_payload_for_simulation, scene_event_payload, to_jsonable
from simulator.simulation.challenge import default_goal_slots, scenario_artifacts_for_suite, scenario_for_slot
from simulator.simulation.environment import ParkingSimulationEnvironment
from simulator.simulation.scenarios import load_parking_scenario


def simulation_config():
    config = deepcopy(get_config())
    config['simulation'].update(random_spawn=False, render=False)
    return config


class Catalog:
    def __init__(self, stack_catalog=DEFAULT_ADAS_STACK_CATALOG):
        self.stack_catalog = stack_catalog
        self.stacks = load_adas_stack_catalog(stack_catalog)
        self.scenarios = {}
        for suite in ('smoke', 'benchmark', 'lattice'):
            for path in scenario_artifacts_for_suite(suite):
                scenario = load_parking_scenario(path)
                if scenario.scenario_id in self.scenarios:
                    raise ValueError(f'Duplicate scenario ID: {scenario.scenario_id}')
                self.scenarios[scenario.scenario_id] = (path, scenario, suite)

    def list_scenarios(self):
        return [{'id': key, 'suite': suite, 'default_slot': scene.goal_slot_index,
                 'slots': default_goal_slots(scene), 'obstacle_count': len(scene.parked_cars)}
                for key, (_, scene, suite) in self.scenarios.items()]

    def list_stacks(self):
        return [{'id': key, 'name': stack.name, 'available': resolve_adas_executable(stack.executable).is_file()}
                for key, stack in self.stacks.items()]

    def target(self, scenario_id, slot):
        path, scene, _ = self.scenarios[scenario_id]
        slot = scene.goal_slot_index if slot is None else slot
        if slot not in default_goal_slots(scene):
            raise ValueError('Select an existing, unoccupied parking slot')
        return path, scene, slot

    def preview(self, scenario_id, slot):
        _, base, slot = self.target(scenario_id, slot)
        scene = scenario_for_slot(base, slot)
        config, vehicle = simulation_config(), configured_vehicle()
        sim = ParkingSimulationEnvironment(vehicle=vehicle, config=config, scenario=scene)
        try:
            request = reset_payload_for_simulation(config, scene, vehicle, sim, sim.reset())
            return to_jsonable(scene_event_payload(request, scene))
        finally:
            sim.close()