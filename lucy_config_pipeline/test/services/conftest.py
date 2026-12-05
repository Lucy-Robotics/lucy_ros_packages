"""Fixtures shared by the client registry and control lock test suites."""

from __future__ import annotations

from lucy_config_pipeline.ros.client_registry_node import ClientRegistryNode
import pytest
import rclpy


@pytest.fixture
def rclpy_init_shutdown():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(rclpy_init_shutdown):
    n = ClientRegistryNode()
    yield n
    n.destroy_node()
