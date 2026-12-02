"""Read and validate planner YAML without requiring ROS to be running."""
import math
import yaml


MANDATORY_STATES = ("uninitialized", "initializing", "done", "aborted")


def validate_config(document):
    if not isinstance(document, dict) or len(document) != 1:
        raise ValueError("Expected one machine name at the top level.")
    machine, body = next(iter(document.items()))
    if not isinstance(machine, str) or not machine.strip() or not isinstance(body, dict):
        raise ValueError("A machine needs a name and a mapping of states and transitions.")
    states, edges = body.get("states", []), body.get("transitions", [])
    if not isinstance(states, list) or not isinstance(edges, list):
        raise ValueError("States and transitions must be lists.")
    names = set()
    for state in states:
        if not isinstance(state, dict) or set(state) - {"name", "config_path", "timeout"}:
            raise ValueError(f"Invalid state fields: {state}")
        name = state.get("name")
        if not isinstance(name, str) or not name.strip() or name in names or name == "*":
            raise ValueError(f"Invalid or duplicate state name: {name}")
        names.add(name)
        if "timeout" in state:
            timeout = state["timeout"]
            if type(timeout) not in (int, float) or not math.isfinite(timeout):
                raise ValueError(f"Invalid timeout for {name}.")
        if "config_path" in state and not isinstance(state["config_path"], str):
            raise ValueError(f"Invalid child config path for {name}.")
    names.update(MANDATORY_STATES)
    for edge in edges:
        if not isinstance(edge, dict) or set(edge) != {"source", "trigger", "dest"}:
            raise ValueError(f"Expected source, trigger and dest: {edge}")
        if not all(isinstance(v, str) and v.strip() for v in edge.values()):
            raise ValueError(f"Transition fields need nonempty names: {edge}")
        if edge["source"] != "*" and edge["source"] not in names:
            raise ValueError(f"Unknown source: {edge['source']}")
        if edge["dest"] not in names:
            raise ValueError(f"Unknown destination: {edge['dest']}")
    return machine


class MachineConfigFileParser:
    def __init__(self, yaml_path):
        self.yaml_path = yaml_path
        with open(yaml_path, encoding="utf-8") as stream:
            document = yaml.safe_load(stream)
        self.name = validate_config(document)
        self._states = document[self.name].get("states", [])
        self._transitions = document[self.name].get("transitions", [])

    def get_states(self):
        return self._states

    def get_transitions(self):
        return self._transitions
