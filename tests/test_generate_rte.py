#!/usr/bin/env python3
# SPDX-License-Identifier: LicenseRef-norxs-RI-1.0
# =====================================================================================
# test_generate_rte.py: unit tests of tools/generate_rte.py
#
# Usage:  python3 tests/test_generate_rte.py
#
# The generated files are compared with the ones of the repository. Then each test puts one
# error into a copy of the ARXML file. The generator has to refuse the copy, name the error and
# write nothing.
#
# (c) 2026 norxs Technology LLC. All rights reserved.
# =====================================================================================
from __future__ import annotations

import copy
import pathlib
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent.parent
TOOL = ROOT / "tools" / "generate_rte.py"
MODEL = ROOT / "autosar" / "SafetySupervisor.arxml"
FOLDER = ROOT / "src" / "m7_rtos" / "rte"
GENERATED = [
    "Rte.c", "Rte_IpcHandler.h", "Rte_Main.h", "Rte_SafeStateMgr.h", "Rte_SafetyArbitrator.h", "Rte_Type.h",
    "Rte_VehicleDynamics.h", "Rte_VehicleIo.h",
]  # fmt: skip
SCHEMA = "http://autosar.org/schema/r4.0"

# Packages of the ARXML file
TYPES = "ImplementationDataTypes"
INTERFACES = "PortInterfaces"
COMPONENTS = "SwComponentTypes"
COMPOSITION = "Composition/SafetySupervisor"
MAPPING = "EcuConfiguration/Rte"
RUNNABLE = f"{COMPONENTS}/VehicleDynamics/VehicleDynamics_Behavior/VD_Run10ms"
# Tags below an element
RECEIVER = "REQUIRED-COM-SPECS/NONQUEUED-RECEIVER-COM-SPEC"
RANGE = "DATA-CONSTR-RULES/DATA-CONSTR-RULE/PHYS-CONSTRS"
VALUE = "VALUE-SPEC/NUMERICAL-VALUE-SPECIFICATION/VALUE"
FIELDS = "VALUE-SPEC/RECORD-VALUE-SPECIFICATION/FIELDS"
POSITION = "PARAMETER-VALUES/ECUC-NUMERICAL-PARAM-VALUE/VALUE"


def with_schema(path: str) -> str:
    """Path of tags as ElementTree expects it."""
    return "/".join(f"{{{SCHEMA}}}{part}" for part in path.split("/"))


def path_text(path: str) -> str:
    """Path of an element as a reference in the ARXML file has it."""
    return f"/norxs/SafetySupervisor/{path}"


class GeneratorTest(unittest.TestCase):
    """A copy of the ARXML file and an empty folder for the output."""

    def setUp(self) -> None:
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.input = pathlib.Path(temporary.name) / "changed.arxml"
        self.output = pathlib.Path(temporary.name) / "rte"
        self.output.mkdir()
        self.root = ET.parse(MODEL).getroot()

    def named(self, path: str) -> ET.Element:
        """Element with this path of short names."""
        element = self.root
        for name in ["norxs", "SafetySupervisor", *path.split("/")]:
            element = self.nearest(element, name)
        return element

    def nearest(self, element: ET.Element, name: str) -> ET.Element:
        """Element with this short name below another one, without a named element in between."""
        level = list(element)
        while level:
            for part in level:
                if part.findtext(with_schema("SHORT-NAME")) == name:
                    return part
            level = [below for part in level if part.find(with_schema("SHORT-NAME")) is None for below in part]
        raise AssertionError(f"{name} is not in the ARXML file")

    def part(self, path: str, tags: str) -> ET.Element:
        """First element with these tags below a named one."""
        found = self.named(path).find(with_schema(tags))
        assert found is not None, f"{path}: {tags}"
        return found

    def remove(self, path: str) -> None:
        """Removes a named element."""
        element = self.named(path)
        parent = next(entry for entry in self.root.iter() if element in list(entry))
        parent.remove(element)

    def run_tool(self, *options: str) -> subprocess.CompletedProcess[str]:
        """Runs the generator."""
        return subprocess.run([sys.executable, str(TOOL), *options], capture_output=True, text=True, check=False)

    def run_changed(self) -> subprocess.CompletedProcess[str]:
        """Runs the generator with the copy."""
        ET.register_namespace("", SCHEMA)
        ET.ElementTree(self.root).write(self.input, encoding="utf-8", xml_declaration=True)
        return self.run_tool("--input", str(self.input), "--output", str(self.output))

    def refused(self, message: str) -> None:
        """The generator has to refuse the copy with this message."""
        result = self.run_changed()
        self.assertEqual(result.stdout.strip(), f"changed.arxml: {message}")
        self.assertEqual((result.returncode, result.stderr), (2, ""))
        self.assertEqual(list(self.output.iterdir()), [])


class Output(GeneratorTest):
    """Generated files."""

    def test_repository(self) -> None:
        result = self.run_tool("--check")
        self.assertEqual((result.returncode, result.stdout), (0, "8 files compared, 0 different\n"))

    def test_same_output(self) -> None:
        """Without a change the copy gives the files of the repository, byte by byte."""
        self.assertEqual(self.run_changed().returncode, 0)
        self.assertEqual(sorted(entry.name for entry in self.output.iterdir()), GENERATED)
        for name in GENERATED:
            self.assertEqual((self.output / name).read_bytes(), (FOLDER / name).read_bytes(), name)

    def test_check(self) -> None:
        """An edited file and a missing one are differences."""
        for name in GENERATED:
            shutil.copy(FOLDER / name, self.output)
        with (self.output / "Rte.c").open("a", encoding="utf-8") as file:
            file.write("\n")
        (self.output / "Rte_Type.h").unlink()
        result = self.run_tool("--check", "--output", str(self.output))
        self.assertEqual(result.returncode, 1)
        self.assertEqual(
            result.stdout,
            "Rte.c differs from the ARXML file\nRte_Type.h differs from the ARXML file\n8 files compared, 2 different\n",
        )

    def test_initial_value(self) -> None:
        self.part("Constants/RoadFriction_Init", VALUE).text = "0.25"
        self.assertEqual(self.run_changed().returncode, 0)
        source = (self.output / "Rte.c").read_text(encoding="utf-8")
        self.assertIn("    static const float32 initialRoadFriction = 0.25f;\n", source)

    def test_order(self) -> None:
        """The position decides on the order in the task, and not the order of the file."""
        self.part(f"{MAPPING}/VehicleIo/VehicleIo_Read10ms_Mapping", POSITION).text = "7"
        self.assertEqual(self.run_changed().returncode, 0)
        source = (self.output / "Rte.c").read_text(encoding="utf-8")
        calls = ["IpcHandler_Run10ms", "VD_Run10ms", "SA_Run10ms", "SSM_Run10ms", "VehicleIo_Write10ms", "VehicleIo_Read10ms"]
        self.assertIn("TASK(Task10ms)\n{\n" + "".join(f"    {call}();\n" for call in calls), source)

    def test_update_flag(self) -> None:
        """Without an update flag there is no function for it."""
        self.part(f"{COMPONENTS}/VehicleDynamics/RoadFriction", f"{RECEIVER}/ENABLE-UPDATE").text = "false"
        self.assertEqual(self.run_changed().returncode, 0)
        for name in GENERATED:
            self.assertNotIn("VehicleDynamics_RoadFriction_Updated", (self.output / name).read_text(encoding="utf-8"))
            self.assertNotIn("Rte_IsUpdated_RoadFriction", (self.output / name).read_text(encoding="utf-8"))


class File(GeneratorTest):
    """Errors of the file and of its references."""

    def test_no_xml(self) -> None:
        self.input.write_text("<AUTOSAR", encoding="utf-8")
        result = self.run_tool("--input", str(self.input), "--output", str(self.output))
        self.assertEqual(result.returncode, 2)
        self.assertIn("ParseError", result.stdout)

    def test_other_schema(self) -> None:
        self.input.write_text(MODEL.read_text(encoding="utf-8").replace("schema/r4.0", "schema/r3.1"), encoding="utf-8")
        result = self.run_tool("--input", str(self.input), "--output", str(self.output))
        self.assertEqual((result.returncode, result.stdout), (2, "changed.arxml: no AUTOSAR file of schema 4\n"))

    def test_name_twice(self) -> None:
        self.part(f"{TYPES}/RawSensorsType", "SHORT-NAME").text = "AiCommandType"
        self.refused(f"{path_text(TYPES)}/AiCommandType: name used twice")

    def test_reference_without_target(self) -> None:
        self.part(f"{COMPONENTS}/IpcHandler/AiCommand", "PROVIDED-INTERFACE-TREF").text = path_text("PortInterfaces/Command")
        self.refused(
            f"{path_text(COMPONENTS)}/IpcHandler/AiCommand: PROVIDED-INTERFACE-TREF leads to no "
            f"SENDER-RECEIVER-INTERFACE: {path_text('PortInterfaces/Command')}"
        )

    def test_reference_to_another_kind(self) -> None:
        target = path_text("BaseTypes/uint8")
        self.part(f"{INTERFACES}/AiCommand/Data", "TYPE-TREF").text = target
        self.refused(f"{path_text(INTERFACES)}/AiCommand/Data: TYPE-TREF leads to no IMPLEMENTATION-DATA-TYPE: {target}")


class Types(GeneratorTest):
    """Data types, ranges, initial values and modes."""

    def test_unknown_type(self) -> None:
        self.part(f"{TYPES}/uint8", "SHORT-NAME").text = "uint64"
        for reference in self.root.iter(with_schema("IMPLEMENTATION-DATA-TYPE-REF")):
            reference.text = (reference.text or "").replace("/uint8", "/uint64")
        self.refused("uint64: no type of Platform_Types.h")

    def test_union(self) -> None:
        self.part(f"{TYPES}/AiCommandType", "CATEGORY").text = "UNION"
        self.refused("AiCommandType: category UNION is not supported")

    def test_gap_in_a_structure(self) -> None:
        """A value of four bytes behind one of one byte. The copies of a gap would not have a defined value."""
        members = self.part(f"{TYPES}/AiCommandType", "SUB-ELEMENTS")
        members.insert(0, members[3])
        del members[4]
        self.refused("AiCommandType: gap in front of RequestedSteerAngle_deg")

    def test_gap_at_the_end(self) -> None:
        self.remove(f"{TYPES}/AiCommandType/Reserved")
        self.refused("AiCommandType: empty, or a gap at the end")

    def test_range(self) -> None:
        self.part("DataConstrs/AiCommandType_RequestedSteerAngle_deg", f"{RANGE}/LOWER-LIMIT").text = "37"
        self.refused("RequestedSteerAngle_deg: type float32, range 37.0 to 36.0")

    def test_range_of_an_integer(self) -> None:
        self.part("DataConstrs/AiCommandType_AutonomyLevel", f"{RANGE}/UPPER-LIMIT").text = "256"
        self.refused("AutonomyLevel: type uint8, range 0.0 to 256.0")

    def test_unit(self) -> None:
        self.part("DataConstrs/AiCommandType_RequestedSteerAngle_deg", f"{RANGE}/UNIT-REF").text = (
            path_text("Units/radps")
        )
        self.refused("RequestedSteerAngle_deg: value and range have different units")

    def test_initial_value_out_of_range(self) -> None:
        self.part("Constants/AiCommand_Init", f"{FIELDS}/NUMERICAL-VALUE-SPECIFICATION/VALUE").text = "36.5"
        self.refused("AiCommand_Init: value of RequestedSteerAngle_deg is out of range, or their number is wrong")

    def test_number_of_initial_values(self) -> None:
        fields = self.part("Constants/AiCommand_Init", FIELDS)
        del fields[0]
        self.refused("AiCommand_Init: 4 values for 5 members of AiCommandType")

    def test_initial_value_of_a_boolean(self) -> None:
        for value in ("2", "-1", "0.5"):
            with self.subTest(value):
                self.part("Constants/ReleaseRequest_Init", VALUE).text = value
                self.refused(f"{value} is no value of boolean")

    def test_value_of_a_mode(self) -> None:
        self.part("ModeDeclarationGroups/SafetyMode/EMERGENCY", "VALUE").text = "2"
        self.refused("SafetyMode: the mode group is not called Mode, or its values are not different bytes")


class Components(GeneratorTest):
    """Components, ports, events and runnables."""

    def add(self, path: str, tags: str, name: str, value: str) -> None:
        """Adds an element with a text."""
        ET.SubElement(self.part(path, tags) if tags else self.named(path), with_schema(name)).text = value

    def test_parts_that_are_not_supported(self) -> None:
        """Nothing of the file may be left out without a word."""
        sensors = f"{COMPONENTS}/VehicleDynamics/RawSensors"
        behavior = f"{COMPONENTS}/VehicleDynamics/VehicleDynamics_Behavior"
        for path, tags, name, value, message in (
            (f"{COMPONENTS}/VehicleDynamics", "", "PORT-GROUPS", "", "VehicleDynamics: PORT-GROUPS"),
            (sensors, "", "CATEGORY", "A", "RawSensors: CATEGORY A"),
            (sensors, RECEIVER, "ALIVE-TIMEOUT", "0.1", "NONQUEUED-RECEIVER-COM-SPEC: ALIVE-TIMEOUT 0.1"),
            (f"{INTERFACES}/RawSensors", "", "INVALIDATION-POLICYS", "", "RawSensors: INVALIDATION-POLICYS"),
            (behavior, "", "EXCLUSIVE-AREAS", "", "VehicleDynamics_Behavior: EXCLUSIVE-AREAS"),
            (f"{behavior}/VD_Run10ms_Event", "", "OFFSET", "0.005", "VD_Run10ms_Event: OFFSET 0.005"),
            (f"{behavior}/VD_Run10ms", "", "DATA-READ-ACCESSS", "", "VD_Run10ms: DATA-READ-ACCESSS"),
            (COMPOSITION, "", "PORTS", "", "SafetySupervisor: PORTS"),
        ):
            with self.subTest(name):
                self.root = ET.parse(MODEL).getroot()
                self.add(path, tags, name, value)
                self.refused(f"{message} is not supported")

    def test_settings_that_are_not_supported(self) -> None:
        sensors = f"{COMPONENTS}/VehicleDynamics/RawSensors"
        for path, tags, value, message in (
            (sensors, f"{RECEIVER}/HANDLE-NEVER-RECEIVED", "true", "NONQUEUED-RECEIVER-COM-SPEC"),
            (RUNNABLE, "CAN-BE-INVOKED-CONCURRENTLY", "true", "VD_Run10ms"),
            (RUNNABLE, "MINIMUM-START-INTERVAL", "0.02", "VD_Run10ms"),
            (f"{COMPONENTS}/SafetyArbitrator/SafetyMode", "PROVIDED-COM-SPECS/MODE-SWITCH-SENDER-COM-SPEC/QUEUE-LENGTH", "2",
             "MODE-SWITCH-SENDER-COM-SPEC"),
        ):  # fmt: skip
            with self.subTest(tags):
                self.root = ET.parse(MODEL).getroot()
                self.part(path, tags).text = value
                self.refused(f"{message}: {tags.rsplit('/', 1)[-1]} {value} is not supported")

    def test_port_that_is_not_used(self) -> None:
        self.remove(f"{RUNNABLE}/Receive_RoadFriction")
        self.refused("VehicleDynamics: no runnable uses RoadFriction")

    def test_initial_value_of_another_interface(self) -> None:
        self.part(f"{COMPONENTS}/IpcHandler/AiCommand", "PROVIDED-COM-SPECS/NONQUEUED-SENDER-COM-SPEC/DATA-ELEMENT-REF").text = (
            path_text("PortInterfaces/RawSensors/Data")
        )
        self.refused("IpcHandler, port AiCommand: initial value for another interface")

    def test_access_in_the_wrong_direction(self) -> None:
        access = self.named(f"{RUNNABLE}/Send_VehicleState")
        self.part(RUNNABLE, "DATA-SEND-POINTS").remove(access)
        self.part(RUNNABLE, "DATA-RECEIVE-POINT-BY-ARGUMENTS").append(access)
        self.refused("VD_Run10ms: receive does not fit to the port VehicleState")

    def test_access_to_another_interface(self) -> None:
        target = "ACCESSED-VARIABLE/AUTOSAR-VARIABLE-IREF/TARGET-DATA-PROTOTYPE-REF"
        self.part(f"{RUNNABLE}/Receive_RawSensors", target).text = path_text("PortInterfaces/AiCommand/Data")
        self.refused(f"VD_Run10ms: receive at the port RawSensors names {path_text('PortInterfaces/AiCommand/Data')}")

    def test_runnable_without_an_event(self) -> None:
        self.remove(f"{COMPONENTS}/VehicleDynamics/VehicleDynamics_Behavior/VD_Init_Event")
        self.remove(f"{MAPPING}/VehicleDynamics/VD_Init_Mapping")
        self.refused("VD_Init: no event starts it, or its symbol has another name")

    def test_second_event(self) -> None:
        events = self.part(f"{COMPONENTS}/VehicleDynamics/VehicleDynamics_Behavior", "EVENTS")
        second = copy.deepcopy(events[1])
        name = second.find(with_schema("SHORT-NAME"))
        assert name is not None
        name.text = "Second_Event"
        events.append(second)
        self.refused("Second_Event: TIMING-EVENT is not supported, or VD_Run10ms has a second event")

    def test_kind_of_event(self) -> None:
        event = self.named(f"{COMPONENTS}/VehicleDynamics/VehicleDynamics_Behavior/VD_Init_Event")
        event.tag = with_schema("BACKGROUND-EVENT")
        reference = self.part(f"{MAPPING}/VehicleDynamics/VD_Init_Mapping", "REFERENCE-VALUES/ECUC-REFERENCE-VALUE/VALUE-REF")
        reference.set("DEST", "BACKGROUND-EVENT")
        self.refused("VD_Init_Event: BACKGROUND-EVENT is not supported, or VD_Init has a second event")


class Connections(GeneratorTest):
    """Connections of the ports and mapping of the runnables."""

    def test_port_without_a_connection(self) -> None:
        self.remove(f"{COMPOSITION}/AiCommand_IpcHandler_SafetyArbitrator")
        self.refused("SafetyArbitrator: port AiCommand is not connected")

    def test_second_sender(self) -> None:
        connectors = self.part(COMPOSITION, "CONNECTORS")
        second = copy.deepcopy(self.named(f"{COMPOSITION}/AiCommand_IpcHandler_SafetyArbitrator"))
        name = second.find(with_schema("SHORT-NAME"))
        assert name is not None
        name.text = "Second"
        connectors.append(second)
        self.refused("Second: second sender, or interface or initial value differ")

    def test_connection_of_different_interfaces(self) -> None:
        port = path_text(f"{COMPONENTS}/VehicleIo/RoadFriction")
        self.part(f"{COMPOSITION}/RawSensors_VehicleIo_VehicleDynamics", "PROVIDER-IREF/TARGET-P-PORT-REF").text = port
        self.refused("RawSensors_VehicleIo_VehicleDynamics: second sender, or interface or initial value differ")

    def test_connection_to_another_component(self) -> None:
        prototype = path_text(f"{COMPOSITION}/VehicleDynamics")
        self.part(f"{COMPOSITION}/AiCommand_IpcHandler_SafetyArbitrator", "PROVIDER-IREF/CONTEXT-COMPONENT-REF").text = prototype
        self.refused("AiCommand_IpcHandler_SafetyArbitrator: the port does not belong to VehicleDynamics")

    def test_other_kind_of_connection(self) -> None:
        self.named(f"{COMPOSITION}/AiCommand_IpcHandler_SafetyArbitrator").tag = with_schema("DELEGATION-SW-CONNECTOR")
        self.refused("AiCommand_IpcHandler_SafetyArbitrator: DELEGATION-SW-CONNECTOR is not supported")

    def test_runnable_without_a_mapping(self) -> None:
        self.remove(f"{MAPPING}/SafeStateMgr/SSM_Run10ms_Mapping")
        self.refused("no mapping for SSM_Run10ms")

    def test_second_mapping(self) -> None:
        containers = self.part(f"{MAPPING}/SafeStateMgr", "SUB-CONTAINERS")
        second = copy.deepcopy(containers[1])
        name, position = second.find(with_schema("SHORT-NAME")), second.find(with_schema(POSITION))
        assert name is not None and position is not None
        name.text, position.text = "Second_Mapping", "9"
        containers.append(second)
        self.refused("Second_Mapping: position used twice, or SSM_Run10ms has a second mapping")

    def test_position_twice(self) -> None:
        self.part(f"{MAPPING}/SafeStateMgr/SSM_Run10ms_Mapping", POSITION).text = "4"
        self.refused("SSM_Run10ms_Mapping: position used twice, or SSM_Run10ms has a second mapping")

    def test_mapping_in_another_component(self) -> None:
        mapping = self.named(f"{MAPPING}/SafeStateMgr/SSM_Run10ms_Mapping")
        self.part(f"{MAPPING}/SafeStateMgr", "SUB-CONTAINERS").remove(mapping)
        self.part(f"{MAPPING}/IpcHandler", "SUB-CONTAINERS").append(mapping)
        self.refused("SSM_Run10ms_Mapping: SSM_Run10ms does not belong to IpcHandler")

    def test_different_periods_in_a_task(self) -> None:
        self.part(f"{COMPONENTS}/SafeStateMgr/SafeStateMgr_Behavior/SSM_Run10ms_Event", "PERIOD").text = "0.02"
        self.refused(f"{path_text('EcuConfiguration/Os/Task10ms')}: empty, or runnables with different periods")

    def test_period(self) -> None:
        self.part(f"{COMPONENTS}/SafeStateMgr/SafeStateMgr_Behavior/SSM_Run10ms_Event", "PERIOD").text = "ten"
        self.refused("""ValueError("could not convert string to float: 'ten'")""")


if __name__ == "__main__":
    unittest.main()
