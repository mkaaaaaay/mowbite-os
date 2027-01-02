"""The parameter files of a platform in their order: stack.yaml for every mower, then the file of the platform; in
data_dir what the setup program found for this mower (setup_file), then the file kept by hand (device_file). A value
of stack.yaml that every platform has to set stands there as PLACEHOLDER; no node starts while one is left (stack.py).
A platform is a package that enters its name in the ament index under RESOURCE and has platform.yaml, geometry.yaml
and platform.py in its share folder, and setup/setup.yaml with the steps of the setup program if it has one.
"""
import json
import os
import re

import yaml

PLACEHOLDER = "<platform>"
CONFIG = os.path.normpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "config"))
STACK = os.path.join(CONFIG, "stack.yaml")
# The type of the index entry of a platform: the entry has its name, its content the package.
RESOURCE = "mowbite_platform"


def platforms():
    """The names of the platforms installed."""
    from ament_index_python import get_resources
    return sorted(get_resources(RESOURCE))


def folder(platform):
    """The share folder of the package of this platform; LookupError or ValueError when no package entered the name."""
    # Imported here, so that the files of a source tree can be read without ROS.
    from ament_index_python import get_resource
    if not platform:
        raise LookupError("no name given")
    package, prefix = get_resource(RESOURCE, platform)
    return os.path.join(prefix, "share", package.strip())


def platform_file(platform):
    """The values of this platform."""
    return os.path.join(folder(platform), "platform.yaml")


def files(platform):
    """stack.yaml and the file of this platform."""
    return [STACK, platform_file(platform)]


def geometry(platform):
    """The dimensions of this platform."""
    return os.path.join(folder(platform), "geometry.yaml")


def images(home):
    """The folder of the images of the setup program in the share folder home of a platform."""
    return os.path.join(home, "setup", "images")


def by_number(name):
    """The sort key that puts nx80i ahead of nx100i."""
    return [int(part) if part.isdecimal() else part for part in re.split("([0-9]+)", name)]


def profiles(home):
    """[(value, texts, parameters, required)] of the files profiles/<name>.yaml in the share folder home of a
    platform: a mower of the board of the platform with values of its own. A file has texts (de, en: name, help),
    parameters (a parameter file: the values of this mower, the setup program writes them when it is chosen),
    measured (<node>.<key> of those measured on such a mower, every other one an assumption) and optionally
    required (ids of steps of the setup program this mower may not skip). ValueError for a file that is not one."""
    folder = os.path.join(home, "profiles")
    names = [name for name in os.listdir(folder) if name.endswith(".yaml")] if os.path.isdir(folder) else []
    choices = []
    for name in sorted(names, key=by_number):
        path = os.path.join(folder, name)
        try:
            with open(path) as f:
                content = yaml.safe_load(f)
        except yaml.YAMLError as error:
            raise ValueError(f"{path}: {error}")
        needed = {"texts", "measured", "parameters"}
        if not isinstance(content, dict) or not needed <= set(content) <= needed | {"required"}:
            raise ValueError(f"{path}: texts, measured and parameters are needed, nothing else but required")
        try:
            parameters = {node: flat((section or {})["ros__parameters"] or {})
                          for node, section in (content["parameters"] or {}).items()}
        except (AttributeError, KeyError, TypeError):
            raise ValueError(f"{path}: parameters is no parameter file")
        given = {f"{node}.{key}" for node, values in parameters.items() for key in values}
        measured = content["measured"] or []
        if not isinstance(measured, list) or not set(measured) <= given:
            raise ValueError(f"{path}: measured names a value that parameters does not have")
        required = content.get("required") or []
        if not isinstance(required, list) or not all(isinstance(step, str) for step in required):
            raise ValueError(f"{path}: required is no list of steps")
        choices.append((name[:-len(".yaml")], content["texts"], {node: v for node, v in parameters.items() if v},
                        required))
    return choices


def expanded(steps, home):
    """The step list with the profiles (profiles()) in front of the values of a step with from: profiles, with their
    texts in value_texts, their parameters in value_params next to those of the list, empty ones as well (a step with
    value_params is the choice of the mower), and their required steps in value_required."""
    for step in steps.get("steps") or []:
        source = step.pop("from", None) if isinstance(step, dict) else None
        if source is None:
            continue
        if source != "profiles":
            raise ValueError(f"{step.get('id')}: from {source!r} is not profiles")
        choices = profiles(home)
        params = step.get("params") or {}
        step["params"] = {**params, "values": [value for value, *_ in choices] + (params.get("values") or [])}
        step["value_texts"] = {**{value: texts for value, texts, *_ in choices}, **(step.get("value_texts") or {})}
        step["value_params"] = {**{value: parameters for value, _, parameters, _ in choices},
                                **(step.get("value_params") or {})}
        step["value_required"] = {value: required for value, *_, required in choices if required}
    return steps


def setup(platform, folder_of=None):
    """The parameters of mowbite_setup for this platform: the name its driver reports (geometry.platform of its
    geometry.yaml), the step list of setup/setup.yaml as JSON with the values of its steps from (expanded()) and the
    folder of its images; an empty list for a platform without one. OSError or ValueError when it cannot be read."""
    home = folder_of or folder(platform)
    root = os.path.join(home, "setup")
    if not os.path.isfile(os.path.join(root, "setup.yaml")):
        return {"platform": platform, "steps": "", "image_dir": ""}
    path = os.path.join(root, "setup.yaml")
    try:
        with open(path) as f:
            steps = yaml.safe_load(f)
    except yaml.YAMLError as error:
        raise ValueError(f"{path}: {error}")
    dimensions = os.path.join(home, "geometry.yaml")
    name = parameters([dimensions], "mowbite_logic").get("geometry.platform")
    if not name:
        raise ValueError(f"{dimensions}: geometry.platform is missing")
    return {"platform": name, "steps": json.dumps(expanded(steps, home)), "image_dir": images(home)}


def driver_ports(paths):
    """{port: node} of the nodes the files give a parameter port with a device under /dev, a later file winning: the
    ports setup.ports names as used and setup.ports.listen leaves alone."""
    by_node = {}
    for path in paths:
        for section, values in sections(path):
            port = values.get("port")
            if "*" not in section and isinstance(port, str) and port.startswith("/dev/"):
                by_node[section.strip("/")] = port
    return {port: node for node, port in by_node.items()}


def setup_file(data_dir, platform):
    """What the setup program found for one mower of this platform, in data_dir: read after the files above and before
    device_file. mowbite_setup alone writes it."""
    return os.path.join(data_dir, f"{platform}.setup.yaml")


def device_file(data_dir, platform):
    """The measured values of one mower of this platform in data_dir, kept by hand and like the data; read last."""
    return os.path.join(data_dir, f"{platform}.yaml")


def shadowed(setup_path, device_path):
    """<node>.<parameter> of every value of the file of the setup program that the file kept by hand sets as well,
    for the node of that section; ValueError when one of them is no parameter file."""
    device = [sections(device_path)]
    return sorted({f"{node}.{key}" for node, values in sections(setup_path) for key in values
                   if key in merged(device, node)})


def driving_values():
    """x-setup.driving_values of the interface schema of the image: the values a step driving_values takes."""
    from ament_index_python.packages import get_package_share_directory
    with open(os.path.join(get_package_share_directory("mowbite_api"), "api.schema.json")) as f:
        return json.load(f)["x-setup"]["driving_values"]


def loosened(record, name):
    """The ids of driving_values the owner set looser than the platform, with STOP pressed on the mower: loosened of
    the steps that are ok in record, the setup.json of the setup program. None for a record that cannot be read or is
    of another platform; name: the one its driver reports (platform of setup())."""
    try:
        with open(record) as f:
            state = json.load(f)
        if state["platform"] != name:
            return set()
        return {value for step in state["steps"].values() if step.get("state") == "ok"
                for value in step.get("loosened", []) if isinstance(value, str)}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return set()


def driving(catalog, files, found, device, loose=()):
    """How the mower drives, for each value of catalog (driving_values()): ({id: {platform, now, by_hand}} for the
    setup program, {node: {key: value}} to hand the nodes on top of all files). files are those of the platform, found
    the file of the setup program and device the one kept by hand, empty for none. From the file of the setup program
    holds only a stricter value than the one of the platform, for the ids of loose (loosened()) one up to max of the
    catalog, and none beside one kept by hand: any other key it has of the value goes on top with the value of the
    platform. A key that goes along follows a stricter one kept by hand that comes without it. ValueError for a file
    that is no parameter file."""
    base = [sections(path) for path in files]
    setup = [sections(found)] if found else []
    hand = [sections(device)] if device else []
    about, corrected = {}, {}
    for name, value in catalog.items():
        node, along = value["node"], value.get("along")
        keys = [value["key"]] + ([along["key"]] if along else [])
        platform, wrote, kept = merged(base, node), merged(setup, node), merged(hand, node)
        if not all(kind(platform.get(key)) in (int, float) for key in keys):
            continue
        by_hand = any(key in kept for key in keys)
        given = [wrote[key] for key in keys if key in wrote]
        most = max(value["max"], platform[keys[0]]) if name in loose else platform[keys[0]]
        holds = (len(given) == len(keys) and all(kind(entry) in (int, float) for entry in given)
                 and value["min"] <= given[0] <= most
                 and (not along or abs(given[0] - along["below"] - given[1]) < 1e-6))
        back = {}
        if given and (by_hand or not holds):
            back = {key: float(platform[key]) for key in keys if key in wrote and key not in kept}
        if along and keys[1] not in kept and kind(kept.get(keys[0])) in (int, float):
            follows = float(min(platform[keys[1]], kept[keys[0]] - along["below"]))
            if keys[1] in back or follows != platform[keys[1]]:
                back[keys[1]] = follows
        if back:
            corrected.setdefault(node, {}).update(back)
        now = merged(base + (setup if holds and not by_hand else []) + hand, node)[keys[0]]
        about[name] = {"platform": platform[keys[0]], "now": now, "by_hand": by_hand}
    return about, corrected


def matches(section, node):
    """Whether a section of a parameter file holds for the node of this full name (no leading slash): its name, or
    with * for one part and ** for any number of parts of the name."""
    pattern = re.escape("/" + section.lstrip("/")).replace(r"/\*\*", r"(/\w+)*").replace(r"/\*", r"/\w+")
    return re.fullmatch(pattern, "/" + node) is not None


def flat(values, prefix=""):
    """Nested parameters under their dotted names."""
    result = {}
    for key, value in values.items():
        if isinstance(value, dict):
            result.update(flat(value, f"{prefix}{key}."))
        else:
            result[f"{prefix}{key}"] = value
    return result


def kind(value):
    """The type a ROS parameter takes this value as; None for one it cannot hold."""
    if isinstance(value, bool):
        return bool
    if isinstance(value, (int, float, str)):
        return type(value)
    if isinstance(value, list):
        # rcl of Jazzy refuses a list of mixed types or with an item without value (measured 14.12.2026).
        kinds = {kind(item) for item in value}
        return list if None not in kinds and len(kinds - {list}) <= 1 else None
    return None


def sections(path):
    """[(section, parameters)] of a parameter file in its order; ValueError when it is no parameter file or a value is
    none a ROS parameter can hold (no value, a list of mixed types): rcl would refuse the whole file at the start."""
    with open(path) as f:
        try:
            content = yaml.safe_load(f) or {}
            result = [(name, flat((section or {}).get("ros__parameters") or {})) for name, section in content.items()]
        except (yaml.YAMLError, AttributeError, TypeError) as error:
            raise ValueError(f"{path}: {error}")
    for name, values in result:
        for key, value in values.items():
            if kind(value) is None:
                raise ValueError(f"{path}: {name}.{key} has no value a parameter can hold: {value!r}")
    return result


def merged(loaded, node):
    """What the sections of files give this node, a later file and a later section winning."""
    result = {}
    for file_sections in loaded:
        for section, values in file_sections:
            if matches(section, node):
                result.update(values)
    return result


def parameters(paths, node):
    """What the files give this node."""
    return merged([sections(path) for path in paths], node)


def process_values(paths, node):
    """What to hand the node of a process of its own on top of these files, so that the later file wins there as well
    (the components get it that way). rcl puts the files together section by section in the order the sections first
    come: what a later file says under /** would lose to the section of the node in an earlier one."""
    loaded = [sections(path) for path in paths]
    by_section = {}
    for file_sections in loaded:
        for section, values in file_sections:
            by_section.setdefault(section, {}).update(values)
    by_rcl = merged([list(by_section.items())], node)
    return {key: value for key, value in merged(loaded, node).items()
            if kind(by_rcl[key]) != kind(value) or by_rcl[key] != value}


def placeholder(value):
    """The value is the placeholder, alone or as the one item of a list."""
    return value == PLACEHOLDER or value == [PLACEHOLDER]


def unset(paths, nodes):
    """<node>.<parameter> of every value these nodes would get as the placeholder."""
    loaded = [sections(path) for path in paths]
    return sorted(f"{node}.{key}" for node in nodes for key, value in merged(loaded, node).items()
                  if placeholder(value))
