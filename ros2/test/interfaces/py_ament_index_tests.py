"""Checks that the ament index set up by ros2_ament_setup follows the spec.

See https://github.com/ament/ament_cmake/blob/rolling/ament_cmake_core/doc/resource_index.md
and https://github.com/mvukov/rules_ros2/issues/622.
"""
import os

import ament_index_python

_PACKAGE_NAME = 'test_messages'


def test_interface_package_is_registered_as_resource():
    assert _PACKAGE_NAME in ament_index_python.get_resources(
        'rosidl_interfaces')


def test_all_interface_packages_are_registered_packages():
    interface_packages = set(
        ament_index_python.get_resources('rosidl_interfaces'))
    packages = set(ament_index_python.get_packages_with_prefixes())
    assert interface_packages
    assert interface_packages <= packages, (
        f'Missing from packages index: {interface_packages - packages}')


def test_get_package_prefix():
    prefix = ament_index_python.get_package_prefix(_PACKAGE_NAME)
    assert os.path.isdir(prefix)


def test_package_xml_is_in_share_directory():
    share = ament_index_python.get_package_share_directory(_PACKAGE_NAME)
    assert os.path.isfile(os.path.join(share, 'package.xml'))
