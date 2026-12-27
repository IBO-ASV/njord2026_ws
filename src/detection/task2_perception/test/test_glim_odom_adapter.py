import math
import numpy as np
from task2_perception.glim_odom_adapter import convert_state
from task2_perception.cloud_ops import rpy_to_rotation_matrix


def test_sensor_offset_is_removed():
    position,yaw,velocity=convert_state([.5,0,.8],[1,0,0,0],[1,0,0],0)
    np.testing.assert_allclose(position,[0,0,0],atol=1e-12)
    np.testing.assert_allclose(velocity,[1,0,0],atol=1e-12)
    assert abs(yaw)<1e-12


def test_world_velocity_rotates_into_base_axes():
    c=math.sqrt(.5)
    position,yaw,velocity=convert_state([0,.5,.8],[c,c,0,0],[0,1,0],0)
    np.testing.assert_allclose(position,[0,0,0],atol=1e-12)
    np.testing.assert_allclose(velocity,[1,0,0],atol=1e-12)
    assert abs(yaw-math.pi/2)<1e-12


def test_rotating_sensor_lever_arm_does_not_move_base_center():
    _,_,velocity=convert_state([.5,0,.8],[1,0,0,0],[0,.5,0],1)
    np.testing.assert_allclose(velocity,[0,0,0],atol=1e-12)


def test_pitched_livox_mount_preserves_map_positive_y_heading():
    mount_pitch = math.radians(7.0)
    mount_translation = np.array([0.520, -0.300, 1.004])
    mount_rotation = rpy_to_rotation_matrix(0.0, mount_pitch, 0.0)
    base_position = np.array([2.0, 3.0, 0.0])
    base_yaw = math.pi / 2
    world_from_base = rpy_to_rotation_matrix(0.0, 0.0, base_yaw)
    livox_position = base_position + world_from_base @ mount_translation
    pitch_sin, pitch_cos = math.sin(mount_pitch / 2), math.cos(mount_pitch / 2)
    c = math.sqrt(0.5)
    livox_orientation = [-c * pitch_sin, c * pitch_sin, c * pitch_cos, c * pitch_cos]
    position, yaw, velocity = convert_state(
        livox_position, livox_orientation, [0.0, 1.0, 0.0], 0.0,
        (mount_translation, mount_rotation))
    np.testing.assert_allclose(position, base_position, atol=1e-12)
    np.testing.assert_allclose(velocity, [1.0, 0.0, 0.0], atol=1e-12)
    assert math.isclose(yaw, base_yaw)
