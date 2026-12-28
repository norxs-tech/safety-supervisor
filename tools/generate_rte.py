#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# generate_rte.py: runtime environment (RTE) of the components on the Cortex-M7
#
# Usage:  python3 tools/generate_rte.py            writes src/m7_rtos/rte
#         python3 tools/generate_rte.py --check    compares, used by ctest
#         Options: --input FILE (ARXML), --output FOLDER
#
# Reads autosar/SafetySupervisor.arxml: data types, interfaces, components with their ports and
# runnables, the connections, and the mapping of the runnables to the tasks. Writes the data
# types, one header for each component, the buffers with their access functions, and the tasks.
#
# Supported are the parts of the AUTOSAR schema that this file uses: explicit sender-receiver
# communication (last is best) with update flag, mode switches, and runnables with a timing or
# an init event. Everything else in a component is an error and not left out without a word.
#
# Every buffer is stored twice (SafeData.h) and is copied with interrupts disabled. A receiver
# gets RTE_E_INVALID for a buffer with a flipped bit.
#
# Exit code 0: written, or no difference. 1: difference. 2: error in the ARXML file.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
from __future__ import annotations

import argparse
import pathlib
import sys
import xml.etree.ElementTree as ET
from collections.abc import Iterator
from dataclasses import dataclass, field

ROOT = pathlib.Path(__file__).resolve().parent.parent
MODEL = ROOT / "autosar" / "SafetySupervisor.arxml"
FOLDER = ROOT / "src" / "m7_rtos" / "rte"
SCHEMA = "{http://autosar.org/schema/r4.0}"
DEFINITIONS = "/AUTOSAR/EcucDefs/"
SIZES = {"boolean": 1, "uint8": 1, "uint16": 2, "uint32": 4, "float32": 4}
LARGEST = {"boolean": 1, "uint8": 0xFF, "uint16": 0xFFFF, "uint32": 0xFFFFFFFF}
COMPONENT_KINDS = ("APPLICATION-SW-COMPONENT-TYPE", "COMPLEX-DEVICE-DRIVER-SW-COMPONENT-TYPE")
# Elements that references call by the name of their class
CLASSES = {"MODE-GROUP": "MODE-DECLARATION-GROUP-PROTOTYPE"}
# Supported parts of an element. The generator refuses every other one. The first line has the
# parts that every element can have
PARTS = {
    "": {"SHORT-NAME", "DESC"},
    "component": {"PORTS", "INTERNAL-BEHAVIORS"},
    "port": {"PROVIDED-COM-SPECS", "PROVIDED-INTERFACE-TREF", "REQUIRED-COM-SPECS", "REQUIRED-INTERFACE-TREF"},
    "data": {"DATA-ELEMENT-REF", "ENABLE-UPDATE", "HANDLE-NEVER-RECEIVED", "INIT-VALUE"},
    "mode": {"ENHANCED-MODE-API", "MODE-GROUP-REF", "QUEUE-LENGTH", "SUPPORTS-ASYNCHRONOUS-MODE-SWITCH"},
    "interface": {"IS-SERVICE", "DATA-ELEMENTS", "MODE-GROUP"},
    "behavior": {"EVENTS", "HANDLE-TERMINATION-AND-RESTART", "RUNNABLES", "SUPPORTS-MULTIPLE-INSTANTIATION"},
    "event": {"START-ON-EVENT-REF", "PERIOD"},
    "runnable": {
        "MINIMUM-START-INTERVAL", "CAN-BE-INVOKED-CONCURRENTLY", "SYMBOL", "DATA-RECEIVE-POINT-BY-ARGUMENTS", "DATA-SEND-POINTS",
        "MODE-ACCESS-POINTS", "MODE-SWITCH-POINTS",
    },
    "composition": {"COMPONENTS", "CONNECTORS"},
    "connector": {"PROVIDER-IREF", "REQUESTER-IREF"},
}  # fmt: skip
# Parts with one supported value
SETTINGS = {
    "CAN-BE-INVOKED-CONCURRENTLY": "false",
    "ENHANCED-MODE-API": "false",
    "HANDLE-NEVER-RECEIVED": "false",
    "HANDLE-TERMINATION-AND-RESTART": "NO-SUPPORT",
    "IS-SERVICE": "false",
    "MINIMUM-START-INTERVAL": "0",
    "QUEUE-LENGTH": "1",
    "SUPPORTS-ASYNCHRONOUS-MODE-SWITCH": "true",
    "SUPPORTS-MULTIPLE-INSTANTIATION": "false",
}


class ModelError(Exception):
    """The ARXML file has an error, or uses something that this program does not support."""


def children(element: ET.Element, path: str) -> list[ET.Element]:
    """Elements below a path such as PORTS/P-PORT-PROTOTYPE. A star stands for every name."""
    return element.findall("/".join(part if part == "*" else SCHEMA + part for part in path.split("/")))


def child(element: ET.Element, path: str) -> ET.Element:
    """The only element below a path."""
    found = children(element, path)
    if len(found) != 1:
        raise ModelError(f"{name_of(element)}: {len(found)} elements {path}, expected 1")
    return found[0]


def text(element: ET.Element, path: str) -> str:
    """Text of the only element below a path."""
    return (child(element, path).text or "").strip()


def tag(element: ET.Element) -> str:
    """Name of an element without the schema."""
    return element.tag.removeprefix(SCHEMA)


def name_of(element: ET.Element) -> str:
    """Short name of an element, or its tag if it has none."""
    return element.findtext(SCHEMA + "SHORT-NAME") or tag(element)


def description(element: ET.Element) -> str:
    """Description of an element, empty if it has none."""
    return element.findtext(f"{SCHEMA}DESC/{SCHEMA}L-2") or ""


def supported(element: ET.Element, kind: str) -> None:
    """Refuses parts and settings of an element that this program does not support."""
    for part in element:
        name, value = tag(part), (part.text or "").strip()
        if name not in PARTS[""] | PARTS[kind] or SETTINGS.get(name, value) != value:
            raise ModelError(f"{name_of(element)}: {name} {value}".rstrip() + " is not supported")


@dataclass
class Member:
    """Member of a structure."""

    name: str
    base: str
    count: int
    low: float
    high: float
    comment: str


@dataclass
class DataType:
    """Type of a data element: a platform type or a structure of them."""

    name: str
    comment: str
    members: list[Member] = field(default_factory=list)


@dataclass
class Port:
    """Port of a component."""

    name: str
    component: str
    provided: bool
    interface: str
    update: bool = False
    initial: str = ""
    sender: Port | None = None
    receivers: list[Port] = field(default_factory=list)


@dataclass
class Runnable:
    """Runnable of a component with its accesses: receive, send, mode, switch."""

    symbol: str
    component: str
    comment: str
    period: float | None
    accesses: list[tuple[str, str]]


@dataclass
class Component:
    """Component with its ports and runnables."""

    name: str
    comment: str
    ports: dict[str, Port] = field(default_factory=dict)
    runnables: list[Runnable] = field(default_factory=list)


@dataclass
class Mode:
    """Mode group with its modes."""

    name: str
    comment: str
    initial: str
    transition: int
    modes: list[tuple[str, int, str]]


class Model:
    """Content of the ARXML file. Reading it checks every reference and every connection."""

    def __init__(self, path: pathlib.Path) -> None:
        self.paths: dict[str, ET.Element] = {}
        self.references: list[tuple[str, ET.Element]] = []
        root = ET.parse(path).getroot()
        if root.tag != SCHEMA + "AUTOSAR":
            raise ModelError("no AUTOSAR file of schema 4")
        self.index(root, "")
        for owner, reference in self.references:
            self.target(owner, reference)

        self.types = {name_of(entry): self.read_type(entry) for entry in self.all("IMPLEMENTATION-DATA-TYPE")}
        self.data = {name_of(entry): self.element_type(entry) for entry in self.all("SENDER-RECEIVER-INTERFACE")}
        self.modes = {name_of(entry): self.read_mode(entry) for entry in self.all("MODE-SWITCH-INTERFACE")}
        self.components: dict[str, Component] = {}
        self.events: dict[str, Runnable] = {}
        for entry in self.all(*COMPONENT_KINDS):
            self.read_component(entry)
        for entry in self.all("COMPOSITION-SW-COMPONENT-TYPE"):
            supported(entry, "composition")
            self.connect(children(entry, "CONNECTORS/*"))
        self.tasks: dict[str, list[Runnable]] = {}
        self.batches: dict[str, list[Runnable]] = {}
        self.map_runnables()

    def index(self, element: ET.Element, path: str) -> None:
        """Collects all elements with a short name under their paths, and all references inside the file."""
        for part in element:
            if part.get("DEST") and not (part.text or "").startswith("/AUTOSAR/"):
                self.references.append((path, part))
            name = part.findtext(SCHEMA + "SHORT-NAME")
            below = f"{path}/{name}" if name else path
            if name:
                if below in self.paths:
                    raise ModelError(f"{below}: name used twice")
                self.paths[below] = part
            self.index(part, below)

    def all(self, *kinds: str) -> list[ET.Element]:
        """All elements of these kinds in the order of the file."""
        return [entry for entry in self.paths.values() if tag(entry) in kinds]

    def target(self, owner: str, reference: ET.Element) -> ET.Element:
        """Element to which a reference leads."""
        found = self.paths.get((reference.text or "").strip())
        if found is None or CLASSES.get(tag(found), tag(found)) != reference.get("DEST"):
            raise ModelError(f"{owner}: {tag(reference)} leads to no {reference.get('DEST')}: {reference.text}")
        return found

    def follow(self, element: ET.Element, path: str) -> ET.Element:
        """Element to which the reference below a path leads."""
        return self.target(name_of(element), child(element, path))

    # ---------------------------------------------------------------------------- data types
    def read_type(self, entry: ET.Element) -> DataType:
        """Platform type or structure. A structure must have no gaps between its members."""
        result = DataType(name_of(entry), description(entry))
        category = text(entry, "CATEGORY")
        if category == "VALUE":
            if result.name not in SIZES:
                raise ModelError(f"{result.name}: no type of Platform_Types.h")
            return result
        if category != "STRUCTURE":
            raise ModelError(f"{result.name}: category {category} is not supported")
        size = 0
        for part in children(entry, "SUB-ELEMENTS/IMPLEMENTATION-DATA-TYPE-ELEMENT"):
            member = self.read_member(part)
            result.members.append(member)
            if size % SIZES[member.base]:
                raise ModelError(f"{result.name}: gap in front of {member.name}")
            size += SIZES[member.base] * member.count
        if not result.members or size % max(SIZES[member.base] for member in result.members):
            raise ModelError(f"{result.name}: empty, or a gap at the end")
        return result

    def read_member(self, part: ET.Element) -> Member:
        """Member of a structure: a value or an array of values, with its range."""
        name, count, item = name_of(part), 1, part
        if text(part, "CATEGORY") == "ARRAY":
            item = child(part, "SUB-ELEMENTS/IMPLEMENTATION-DATA-TYPE-ELEMENT")
            count = int(text(item, "ARRAY-SIZE"))
        properties = child(item, "SW-DATA-DEF-PROPS/SW-DATA-DEF-PROPS-VARIANTS/SW-DATA-DEF-PROPS-CONDITIONAL")
        base = name_of(self.follow(properties, "IMPLEMENTATION-DATA-TYPE-REF"))
        limits = child(self.follow(properties, "DATA-CONSTR-REF"), "DATA-CONSTR-RULES/DATA-CONSTR-RULE/PHYS-CONSTRS")
        low, high = float(text(limits, "LOWER-LIMIT")), float(text(limits, "UPPER-LIMIT"))
        if base not in SIZES or low > high or (base in LARGEST and not 0 <= low <= high <= LARGEST[base]):
            raise ModelError(f"{name}: type {base}, range {low} to {high}")
        comment = description(part)
        if children(properties, "UNIT-REF"):
            unit = self.follow(properties, "UNIT-REF")
            if self.follow(limits, "UNIT-REF") is not unit:
                raise ModelError(f"{name}: value and range have different units")
            comment += f" [{low:g} to {high:g} {text(unit, 'DISPLAY-NAME')}]"
        elif base != "boolean" and high > low:
            comment += f" [{low:g} to {high:g}]"
        return Member(name, base, count, low, high, comment)

    def element_type(self, interface: ET.Element) -> str:
        """Type of the data element of an interface. The name of the element is Data."""
        supported(interface, "interface")
        element = child(interface, "DATA-ELEMENTS/VARIABLE-DATA-PROTOTYPE")
        if name_of(element) != "Data":
            raise ModelError(f"{name_of(interface)}: the data element is not called Data")
        return name_of(self.follow(element, "TYPE-TREF"))

    def read_mode(self, interface: ET.Element) -> Mode:
        """Mode group of an interface."""
        supported(interface, "interface")
        prototype = child(interface, "MODE-GROUP")
        group = self.follow(prototype, "TYPE-TREF")
        modes = [(name_of(mode), int(text(mode, "VALUE")), description(mode)) for mode in children(group, "MODE-DECLARATIONS/*")]
        transition = int(text(group, "ON-TRANSITION-VALUE"))
        values = [value for _, value, _ in modes] + [transition]
        if name_of(prototype) != "Mode" or len(set(values)) != len(values) or not all(0 <= value <= 0xFF for value in values):
            raise ModelError(f"{name_of(group)}: the mode group is not called Mode, or its values are not different bytes")
        return Mode(name_of(group), description(group), name_of(self.follow(group, "INITIAL-MODE-REF")), transition, modes)

    # ---------------------------------------------------------------------------- components
    def read_component(self, entry: ET.Element) -> None:
        """Component with ports, runnables and events."""
        supported(entry, "component")
        component = Component(name_of(entry), description(entry))
        self.components[component.name] = component
        for part in children(entry, "PORTS/*"):
            port = self.read_port(component.name, part)
            component.ports[port.name] = port

        behavior = child(entry, "INTERNAL-BEHAVIORS/SWC-INTERNAL-BEHAVIOR")
        supported(behavior, "behavior")
        started: dict[str, tuple[str, float | None]] = {}
        for event in children(behavior, "EVENTS/*"):
            symbol = name_of(self.follow(event, "START-ON-EVENT-REF"))
            if tag(event) not in ("INIT-EVENT", "TIMING-EVENT") or symbol in started:
                raise ModelError(f"{name_of(event)}: {tag(event)} is not supported, or {symbol} has a second event")
            supported(event, "event")
            period = float(text(event, "PERIOD")) if tag(event) == "TIMING-EVENT" else None
            started[symbol] = (name_of(event), period)
        for part in children(behavior, "RUNNABLES/RUNNABLE-ENTITY"):
            supported(part, "runnable")
            symbol = text(part, "SYMBOL")
            if name_of(part) not in started or symbol != name_of(part):
                raise ModelError(f"{name_of(part)}: no event starts it, or its symbol has another name")
            event_name, period = started[symbol]
            runnable = Runnable(symbol, component.name, description(part), period, self.read_accesses(component, part))
            component.runnables.append(runnable)
            self.events[f"{self.path_of(behavior)}/{event_name}"] = runnable
        used = {port for runnable in component.runnables for _, port in runnable.accesses}
        if used != set(component.ports):
            raise ModelError(f"{component.name}: no runnable uses {', '.join(sorted(set(component.ports) - used))}")

    def path_of(self, element: ET.Element) -> str:
        """Path of an element."""
        return next(path for path, entry in self.paths.items() if entry is element)

    def read_port(self, component: str, part: ET.Element) -> Port:
        """Port with its interface, its update flag and its initial value."""
        supported(part, "port")
        provided = tag(part) == "P-PORT-PROTOTYPE"
        interface = self.follow(part, "PROVIDED-INTERFACE-TREF" if provided else "REQUIRED-INTERFACE-TREF")
        port = Port(name_of(part), component, provided, name_of(interface))
        specification = child(part, "PROVIDED-COM-SPECS/*" if provided else "REQUIRED-COM-SPECS/*")
        kinds = (
            ("MODE-SWITCH-SENDER-COM-SPEC", "MODE-SWITCH-RECEIVER-COM-SPEC")
            if port.interface in self.modes
            else ("NONQUEUED-SENDER-COM-SPEC", "NONQUEUED-RECEIVER-COM-SPEC")
        )
        if tag(part) not in ("P-PORT-PROTOTYPE", "R-PORT-PROTOTYPE") or tag(specification) != kinds[0 if provided else 1]:
            raise ModelError(f"{component}, port {port.name}: {tag(part)} with {tag(specification)} is not supported")
        supported(specification, "data" if port.interface in self.data else "mode")
        if port.interface in self.data:
            if self.follow(specification, "DATA-ELEMENT-REF") is not child(interface, "DATA-ELEMENTS/VARIABLE-DATA-PROTOTYPE"):
                raise ModelError(f"{component}, port {port.name}: initial value for another interface")
            port.update = not provided and text(specification, "ENABLE-UPDATE") == "true"
            constant = self.follow(specification, "INIT-VALUE/CONSTANT-REFERENCE/CONSTANT-REF")
            port.initial = self.constant(constant, self.types[self.data[port.interface]])
        return port

    def read_accesses(self, component: Component, runnable: ET.Element) -> list[tuple[str, str]]:
        """Accesses of a runnable to the ports of its component."""
        result = []
        variable = "ACCESSED-VARIABLE/AUTOSAR-VARIABLE-IREF"
        user = "MODE-GROUP-IREF/R-MODE-GROUP-IN-ATOMIC-SWC-INSTANCE-REF"
        for kind, path, instance, port_tag, target_tag in (
            ("receive", "DATA-RECEIVE-POINT-BY-ARGUMENTS/*", variable, "PORT-PROTOTYPE-REF", "TARGET-DATA-PROTOTYPE-REF"),
            ("send", "DATA-SEND-POINTS/*", variable, "PORT-PROTOTYPE-REF", "TARGET-DATA-PROTOTYPE-REF"),
            ("mode", "MODE-ACCESS-POINTS/*", user, "CONTEXT-R-PORT-REF", "TARGET-MODE-GROUP-REF"),
            ("switch", "MODE-SWITCH-POINTS/*", "MODE-GROUP-IREF", "CONTEXT-P-PORT-REF", "TARGET-MODE-GROUP-REF"),
        ):
            for part in children(runnable, path):
                name = name_of(self.follow(part, f"{instance}/{port_tag}"))
                port = component.ports.get(name)
                expected = self.data if kind in ("receive", "send") else self.modes
                if port is None or port.provided != (kind in ("send", "switch")) or port.interface not in expected:
                    raise ModelError(f"{name_of(runnable)}: {kind} does not fit to the port {name}")
                target = self.path_of(self.follow(part, f"{instance}/{target_tag}"))
                if target.rsplit("/", 2)[1] != port.interface:
                    raise ModelError(f"{name_of(runnable)}: {kind} at the port {name} names {target}")
                result.append((kind, name))
        return result

    def constant(self, constant: ET.Element, kind: DataType) -> str:
        """Initial value as a C expression. Number and range of the values have to fit."""
        value = child(constant, "VALUE-SPEC/*")
        if not kind.members:
            return number(float(text(value, "VALUE")), kind.name)
        fields = children(value, "FIELDS/*")
        if len(fields) != len(kind.members):
            raise ModelError(f"{name_of(constant)}: {len(fields)} values for {len(kind.members)} members of {kind.name}")
        parts = []
        for entry, member in zip(fields, kind.members, strict=True):
            values = [float(text(item, "VALUE")) for item in (children(entry, "ELEMENTS/*") if member.count > 1 else [entry])]
            if len(values) != member.count or any(not member.low <= item <= member.high for item in values):
                raise ModelError(f"{name_of(constant)}: value of {member.name} is out of range, or their number is wrong")
            items = ", ".join(number(item, member.base) for item in values)
            parts.append(f"{{ {items} }}" if member.count > 1 else items)
        return f"{{ {', '.join(parts)} }}"

    # --------------------------------------------------------------- connections and mapping
    def connect(self, connectors: list[ET.Element]) -> None:
        """Every receiver has exactly one sender with the same interface and initial value."""
        for connector in connectors:
            if tag(connector) != "ASSEMBLY-SW-CONNECTOR":
                raise ModelError(f"{name_of(connector)}: {tag(connector)} is not supported")
            supported(connector, "connector")
            ends = []
            for side, direction in (("PROVIDER-IREF", "P"), ("REQUESTER-IREF", "R")):
                prototype = self.follow(connector, f"{side}/CONTEXT-COMPONENT-REF")
                component = self.components[name_of(self.follow(prototype, "TYPE-TREF"))]
                target = self.follow(connector, f"{side}/TARGET-{direction}-PORT-REF")
                port = component.ports.get(name_of(target))
                if port is None or self.paths[f"{self.path_of(self.follow(prototype, 'TYPE-TREF'))}/{port.name}"] is not target:
                    raise ModelError(f"{name_of(connector)}: the port does not belong to {component.name}")
                ends.append(port)
            sender, receiver = ends
            if receiver.sender is not None or sender.interface != receiver.interface or sender.initial != receiver.initial:
                raise ModelError(f"{name_of(connector)}: second sender, or interface or initial value differ")
            receiver.sender = sender
            sender.receivers.append(receiver)
        for component in self.components.values():
            for port in component.ports.values():
                if not port.provided and port.sender is None:
                    raise ModelError(f"{component.name}: port {port.name} is not connected")

    def map_runnables(self) -> None:
        """Order of the runnables in the tasks and in the initialization."""
        mapped: dict[str, dict[int, Runnable]] = {}
        done = []
        for container in self.all("ECUC-CONTAINER-VALUE"):
            definition = text(container, "DEFINITION-REF").removeprefix(DEFINITIONS)
            if definition in ("Os/OsTask", "Rte/RteInitializationRunnableBatch"):
                mapped.setdefault(self.path_of(container), {})
            if not definition.endswith(("/RteEventToTaskMapping", "/RteInitializationRunnableBatchMapping")):
                continue
            targets = {}
            for reference in children(container, "REFERENCE-VALUES/ECUC-REFERENCE-VALUE"):
                self.follow(reference, "VALUE-REF")
                targets[text(reference, "DEFINITION-REF").rsplit("/", 1)[1]] = text(reference, "VALUE-REF")
            instance = self.paths[self.path_of(container).rsplit("/", 1)[0]]
            prototype = self.follow(instance, "REFERENCE-VALUES/ECUC-REFERENCE-VALUE/VALUE-REF")
            runnable = self.events[targets["RteEventRef"]]
            if runnable.component != name_of(self.follow(prototype, "TYPE-TREF")):
                raise ModelError(f"{name_of(container)}: {runnable.symbol} does not belong to {name_of(prototype)}")
            owner = targets["RteUsedInitFnc" if runnable.period is None else "RteMappedToTaskRef"]
            position = int(text(container, "PARAMETER-VALUES/ECUC-NUMERICAL-PARAM-VALUE/VALUE"))
            order = mapped.setdefault(owner, {})
            if position in order or runnable in done:
                raise ModelError(f"{name_of(container)}: position used twice, or {runnable.symbol} has a second mapping")
            order[position] = runnable
            done.append(runnable)
        missing = [runnable.symbol for runnable in self.events.values() if runnable not in done]
        if missing:
            raise ModelError(f"no mapping for {', '.join(missing)}")
        for path, order in mapped.items():
            runnables = [order[position] for position in sorted(order)]
            if len({runnable.period for runnable in runnables}) != 1:
                raise ModelError(f"{path}: empty, or runnables with different periods")
            (self.batches if runnables[0].period is None else self.tasks)[path.rsplit("/", 1)[1]] = runnables


def number(value: float, base: str) -> str:
    """A value as a C constant of a platform type."""
    if base == "float32":
        return f"{value:.9g}f" if "." in f"{value:.9g}" else f"{value:.1f}f"
    if value != int(value) or not 0 <= value <= LARGEST[base]:
        raise ModelError(f"{value:g} is no value of {base}")
    if base == "boolean":
        return "TRUE" if value else "FALSE"
    return f"{int(value)}U"


# ------------------------------------------------------------------------------ generated text
RULE = "=" * 85


def heading(title: str) -> str:
    """Comment above a part of a file."""
    return f"/*{RULE}\n * {title}\n *{RULE[1:]}*/\n"


def head(name: str, brief: str) -> str:
    """Header comment of a file."""
    lines = wrap(brief, 72)
    return "\n".join(
        [
            "/**",
            f" * {RULE}",
            f" * @file        {name}",
            f" * @brief       {lines[0]}",
            *[f" *              {line}" for line in lines[1:]],
            " *",
            " *              Generated by tools/generate_rte.py from autosar/SafetySupervisor.arxml.",
            " *              Do not edit: change the ARXML file and generate again.",
            " * @project     Autonomous Safety-Supervisor Gateway (SEooC)",
            " * @standards   ISO 26262-6 ASIL D, AUTOSAR R25-11 SWS_RTE",
            " * @author      norxs-lab",
            " * @copyright   (c) 2026 norxs Technology LLC. All rights reserved.",
            " *              Contact: contact@norxs.com | https://www.norxs.com/",
            " * @license     SPDX-License-Identifier: LicenseRef-norxs-RI-1.0",
            f" * {RULE}",
            " */",
            "",
            "",
        ]
    )


def wrap(content: str, width: int) -> list[str]:
    """Lines of a text."""
    lines = [""]
    for word in content.split():
        if lines[-1] and len(lines[-1]) + 1 + len(word) > width:
            lines.append("")
        lines[-1] += f" {word}" if lines[-1] else word
    return lines


def guard(name: str, content: str) -> str:
    """Include guard."""
    macro = name.upper().replace(".", "_")
    return f"#ifndef {macro}\n#define {macro}\n\n{content}\n#endif /* {macro} */\n"


@dataclass
class Function:
    """Access function of the RTE."""

    prefix: str
    port: Port
    element: str
    result: str
    argument: str
    brief: str
    body: list[str]

    @property
    def name(self) -> str:
        """Name with the component, for the linker."""
        return f"{self.prefix}_{self.port.component}_{self.port.name}_{self.element}"

    @property
    def short(self) -> str:
        """Name that the component uses."""
        return f"{self.prefix}_{self.port.name}_{self.element}"

    @property
    def signature(self) -> str:
        """Declaration without the semicolon."""
        return f"{self.result} {self.name}({self.argument})"


def copies(variable: str, indent: int) -> str:
    """Both copies of a variable as arguments of SafeData_Store() and SafeData_Load(), on two lines."""
    return f"(volatile uint8 *)&{variable},\n{' ' * indent}(volatile uint8 *)&{variable}_Inverse"


def buffer(port: Port) -> str:
    """Variable with the data of a sender."""
    return f"Rte_{port.component}_{port.name}"


def flag(port: Port) -> str:
    """Variable with the update flag of a receiver."""
    return f"Rte_{port.component}_{port.name}_Updated"


def store(variable: str, source: str, size: str) -> list[str]:
    """Statement that stores a variable."""
    return [f"    SafeData_Store({copies(variable, 19)},", f"                   (const uint8 *){source}, {size});"]


def write_function(port: Port, kind: DataType) -> Function:
    """Function that stores the data of a sender and sets the update flags of its receivers."""
    by_value = not kind.members
    body = ["    SuspendAllInterrupts();", *store(buffer(port), "&Data" if by_value else "Data", f"(uint32)sizeof({kind.name})")]
    for receiver in port.receivers:
        if receiver.update:
            body += store(flag(receiver), "&Rte_FlagSet", "(uint32)sizeof(boolean)")
    body += ["    ResumeAllInterrupts();", "", "    return RTE_E_OK;"]
    argument = f"{kind.name} Data" if by_value else f"const {kind.name} * const Data"
    return Function("Rte_Write", port, "Data", "Std_ReturnType", argument, f"Write the port {port.name}.", body)


def read_function(port: Port, kind: DataType) -> Function:
    """Function that loads the data of a receiver and clears its update flag."""
    assert port.sender is not None
    body = [
        "    boolean intact;",
        "",
        "    SuspendAllInterrupts();",
        "    intact = SafeData_Load((uint8 *)Data,",
        f"                           {copies(buffer(port.sender), 27)},",
        f"                           (uint32)sizeof({kind.name}));",
    ]
    if port.update:
        body += store(flag(port), "&Rte_FlagClear", "(uint32)sizeof(boolean)")
    body += ["    ResumeAllInterrupts();", "", "    return (intact == TRUE) ? RTE_E_OK : RTE_E_INVALID;"]
    brief = f"Read the port {port.name}. RTE_E_INVALID: a bit has changed, Data is zero."
    return Function("Rte_Read", port, "Data", "Std_ReturnType", f"{kind.name} * const Data", brief, body)


def updated_function(port: Port) -> Function:
    """Function that tells whether new data has come since the last read."""
    body = [
        "    boolean updated;",
        "",
        "    SuspendAllInterrupts();",
        f"    (void)SafeData_Load(&updated,\n                        {copies(flag(port), 24)},",
        "                        (uint32)sizeof(boolean));",
        "    ResumeAllInterrupts();",
        "",
        "    return updated;",
    ]
    brief = f"TRUE if the port {port.name} has been written since the last read. FALSE after a flipped bit."
    return Function("Rte_IsUpdated", port, "Data", "boolean", "void", brief, body)


def switch_function(port: Port, mode: Mode) -> Function:
    """Function of the mode manager."""
    kind = f"Rte_ModeType_{mode.name}"
    body = ["    SuspendAllInterrupts();", *store(buffer(port), "&Mode", f"(uint32)sizeof({kind})")]
    body += ["    ResumeAllInterrupts();", "", "    return RTE_E_OK;"]
    return Function("Rte_Switch", port, "Mode", "Std_ReturnType", f"{kind} Mode", f"Switch the mode {mode.name}.", body)


def mode_function(port: Port, mode: Mode) -> Function:
    """Function of a mode user."""
    assert port.sender is not None
    kind = f"Rte_ModeType_{mode.name}"
    body = [
        f"    {kind} mode;",
        "    boolean intact;",
        "",
        "    SuspendAllInterrupts();",
        f"    intact = SafeData_Load(&mode,\n                           {copies(buffer(port.sender), 27)},",
        f"                           (uint32)sizeof({kind}));",
        "    ResumeAllInterrupts();",
        "",
        f"    return (intact == TRUE) ? mode : RTE_TRANSITION_{mode.name};",
    ]
    brief = f"Present mode. RTE_TRANSITION_{mode.name}: a bit has changed, the mode is not known."
    return Function("Rte_Mode", port, "Mode", kind, "void", brief, body)


class Generator:
    """Texts of the generated files."""

    def __init__(self, model: Model) -> None:
        self.model = model
        self.ports = [port for component in model.components.values() for port in component.ports.values()]
        self.functions = {name: list(self.functions_of(component)) for name, component in model.components.items()}

    def kind(self, port: Port) -> DataType:
        """Data type of a port."""
        return self.model.types[self.model.data[port.interface]]

    def functions_of(self, component: Component) -> Iterator[Function]:
        """Access functions of a component in the order of its ports."""
        for port in component.ports.values():
            if port.interface in self.model.modes:
                mode = self.model.modes[port.interface]
                yield switch_function(port, mode) if port.provided else mode_function(port, mode)
            elif port.provided:
                yield write_function(port, self.kind(port))
            else:
                yield read_function(port, self.kind(port))
                if port.update:
                    yield updated_function(port)

    def files(self) -> dict[str, str]:
        """All generated files."""
        result = {"Rte_Type.h": self.type_header(), "Rte_Main.h": self.main_header(), "Rte.c": self.source()}
        for name in self.model.components:
            result[f"Rte_{name}.h"] = self.component_header(name)
        return result

    def type_header(self) -> str:
        """Data types and modes."""
        lines = ['#include "Platform_Types.h"', ""]
        for kind in self.model.types.values():
            if kind.members:
                width = max(len(member.base) for member in kind.members)
                lines += [f"/** @brief {kind.comment} */", "typedef struct", "{"]
                for member in kind.members:
                    size = f"[{member.count}U]" if member.count > 1 else ""
                    lines.append(f"    {member.base:<{width}} {member.name + size + ';':<32}/**< {member.comment} */")
                lines += [f"}} {kind.name};", ""]
        for mode in self.model.modes.values():
            kind_name = f"Rte_ModeType_{mode.name}"
            lines += ["/** @brief " + "\n *         ".join(wrap(mode.comment, 78)) + " */", f"typedef uint8 {kind_name};"]
            for name, value, comment in mode.modes:
                lines.append(f"#define RTE_MODE_{mode.name}_{name:<12} (({kind_name}){value}U)  /**< {comment} */")
            lines += [f"#define RTE_TRANSITION_{mode.name}      (({kind_name}){mode.transition}U) /**< Not known */", ""]
        brief = "Data types and modes of the interfaces between the components."
        return head("Rte_Type.h", brief) + guard("Rte_Type.h", "\n".join(lines))

    def main_header(self) -> str:
        """Functions for the start of the RTE."""
        lines = [
            '#include "Rte.h"',
            "",
            "/** @brief Give every port its initial value and clear all update flags. */",
            "extern Std_ReturnType Rte_Start(void);",
            "",
        ]
        for name, runnables in self.model.batches.items():
            lines += [f"/** @brief Run {', '.join(runnable.symbol for runnable in runnables)}. After Rte_Start(). */"]
            lines += [f"extern void Rte_Init_{name}(void);", ""]
        return head("Rte_Main.h", "Start of the runtime environment.") + guard("Rte_Main.h", "\n".join(lines))

    def component_header(self, name: str) -> str:
        """Header for the source files of one component."""
        component = self.model.components[name]
        functions = self.functions[name]
        lines = ['#include "Rte.h"', '#include "Rte_Type.h"', "", heading("Ports")]
        for function in functions:
            lines += [f"/** @brief {function.brief} */", f"extern {function.signature};", ""]
        lines.append(heading("Runnables of the component"))
        for runnable in component.runnables:
            when = "At the start" if runnable.period is None else f"Every {runnable.period * 1000:g} ms"
            lines += [f"/** @brief {runnable.comment}. {when}. */", f"extern void {runnable.symbol}(void);", ""]
        lines += ["/* Names inside the component */", "#ifndef RTE_CORE"]
        width = max(len(function.short) for function in functions)
        lines += [f"#define {function.short:<{width}}  {function.name}" for function in functions]
        lines += ["#endif /* RTE_CORE */", ""]
        brief = f"Interface of the component {name}. {component.comment}."
        return head(f"Rte_{name}.h", brief) + guard(f"Rte_{name}.h", "\n".join(lines))

    def source(self) -> str:
        """Buffers, access functions, start and tasks."""
        lines = ["#define RTE_CORE", '#include "Os.h"', '#include "SafeData.h"', '#include "Rte_Main.h"']
        lines += [f'#include "Rte_{name}.h"' for name in self.model.components]
        lines += ["", heading("Buffers of the ports and update flags of the receivers. Each has an inverse copy")]
        variables = []
        for port in self.ports:
            if port.provided:
                mode = self.model.modes.get(port.interface)
                variables.append((f"Rte_ModeType_{mode.name}" if mode else self.kind(port).name, buffer(port)))
            elif port.update:
                variables.append(("boolean", flag(port)))
        width = max(len(kind) for kind, _ in variables)
        for kind, variable in variables:
            lines += [f"STATIC_TESTABLE volatile {kind:<{width}} {copy};" for copy in (variable, f"{variable}_Inverse")]
        lines += ["", "static const boolean Rte_FlagSet   = TRUE;", "static const boolean Rte_FlagClear = FALSE;", ""]
        for name, functions in self.functions.items():
            lines.append(heading(f"Ports of {name}"))
            for function in functions:
                lines += [function.signature, "{", *function.body, "}", ""]
        lines += self.start()
        lines.append(heading("Tasks"))
        for task, runnables in self.model.tasks.items():
            calls = [f"    {runnable.symbol}();" for runnable in runnables]
            lines += [f"DeclareTask({task});", f"TASK({task})", "{", *calls, "    (void)TerminateTask();", "}", ""]
        brief = (
            "Runtime environment: buffers of the ports, access functions, start and tasks. "
            "Every buffer is stored twice and is copied with interrupts disabled."
        )
        return head("Rte.c", brief) + "\n".join(lines).rstrip("\n") + "\n"

    def start(self) -> list[str]:
        """Rte_Start() and the initialization of the components."""
        lines = [heading("Start"), "Std_ReturnType Rte_Start(void)", "{"]
        stores = []
        for port in self.ports:
            if port.provided and port.interface in self.model.modes:
                mode = self.model.modes[port.interface]
                kind, initial = f"Rte_ModeType_{mode.name}", f"RTE_MODE_{mode.name}_{mode.initial}"
            elif port.provided:
                kind, initial = self.kind(port).name, port.initial
            else:
                if port.update:
                    stores += store(flag(port), "&Rte_FlagClear", "(uint32)sizeof(boolean)")
                continue
            constant = f"initial{port.name}"
            lines.append(f"    static const {kind} {constant} = {initial};")
            stores += store(buffer(port), f"&{constant}", f"(uint32)sizeof({kind})")
        lines += ["", "    SuspendAllInterrupts();", *stores, "    ResumeAllInterrupts();", "", "    return RTE_E_OK;", "}", ""]
        for name, runnables in self.model.batches.items():
            lines += [f"void Rte_Init_{name}(void)", "{", *[f"    {runnable.symbol}();" for runnable in runnables], "}", ""]
        return lines


def main() -> int:
    parser = argparse.ArgumentParser(description="Generates the runtime environment from the ARXML file.")
    parser.add_argument("--input", type=pathlib.Path, default=MODEL, help="ARXML file")
    parser.add_argument("--output", type=pathlib.Path, default=FOLDER, help="folder of the generated files")
    parser.add_argument("--check", action="store_true", help="compare with the files in the folder, write nothing")
    arguments = parser.parse_args()
    try:
        files = Generator(Model(arguments.input)).files()
    except (ModelError, ET.ParseError, KeyError, ValueError) as error:
        print(f"{arguments.input.name}: {error if isinstance(error, ModelError) else repr(error)}")
        return 2

    different = 0
    for name, content in sorted(files.items()):
        path = arguments.output / name
        if not arguments.check:
            path.write_text(content, encoding="utf-8")
        elif not path.is_file() or path.read_text(encoding="utf-8") != content:
            different += 1
            print(f"{name} differs from the ARXML file")
    print(f"{len(files)} files {'compared' if arguments.check else 'written'}, {different} different")
    return 1 if different else 0


if __name__ == "__main__":
    sys.exit(main())
