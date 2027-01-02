import ctypes
import os

RIME_DYNAMIC = 0
RIME_STATIC = 1
RIME_KINEMATIC = 2

RIME_MATERIAL_CUSTOM = 0
RIME_MATERIAL_STEEL = 1
RIME_MATERIAL_ALUMINUM = 2
RIME_MATERIAL_RUBBER = 3
RIME_MATERIAL_WOOD = 4
RIME_MATERIAL_GLASS = 5
RIME_MATERIAL_ICE = 6
RIME_MATERIAL_CONCRETE = 7
RIME_MATERIAL_PLASTIC = 8
RIME_MATERIAL_LEATHER = 9
RIME_MATERIAL_TENNIS_BALL = 10
RIME_MATERIAL_BOWLING_BALL = 11
RIME_MATERIAL_CORK = 12

RIME_EVENT_BEGIN = 0
RIME_EVENT_END = 1
RIME_ABI_VERSION = 9


class RimeContact(ctypes.Structure):
    _fields_ = [
        ("body_a", ctypes.c_uint32),
        ("body_b", ctypes.c_uint32),
        ("nx", ctypes.c_float),
        ("ny", ctypes.c_float),
        ("nz", ctypes.c_float),
        ("px", ctypes.c_float),
        ("py", ctypes.c_float),
        ("pz", ctypes.c_float),
        ("penetration", ctypes.c_float),
        ("normal_impulse", ctypes.c_float),
        ("tangent_impulse", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "body_a": self.body_a,
            "body_b": self.body_b,
            "normal": (self.nx, self.ny, self.nz),
            "point": (self.px, self.py, self.pz),
            "penetration": self.penetration,
            "normal_impulse": self.normal_impulse,
            "tangent_impulse": self.tangent_impulse,
        }

    def __repr__(self):
        return "RimeContact(%r)" % self.to_dict()


class RimeJointInfo(ctypes.Structure):
    _fields_ = [
        ("body_a", ctypes.c_uint32),
        ("body_b", ctypes.c_uint32),
        ("length", ctypes.c_float),
        ("distance", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "body_a": self.body_a,
            "body_b": self.body_b,
            "length": self.length,
            "distance": self.distance,
        }




class RimeRigidJointInfo(ctypes.Structure):
    _fields_ = [
        ("body_a", ctypes.c_uint32),
        ("body_b", ctypes.c_uint32),
        ("kind", ctypes.c_uint32),
        ("position_error", ctypes.c_float),
        ("rotation_error", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "body_a": self.body_a,
            "body_b": self.body_b,
            "kind": self.kind,
            "position_error": self.position_error,
            "rotation_error": self.rotation_error,
        }


class RimeEventInfo(ctypes.Structure):
    _fields_ = [
        ("kind", ctypes.c_uint32),
        ("body_a", ctypes.c_uint32),
        ("body_b", ctypes.c_uint32),
        ("nx", ctypes.c_float),
        ("ny", ctypes.c_float),
        ("nz", ctypes.c_float),
        ("px", ctypes.c_float),
        ("py", ctypes.c_float),
        ("pz", ctypes.c_float),
        ("normal_impulse", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "kind": self.kind,
            "body_a": self.body_a,
            "body_b": self.body_b,
            "normal": (self.nx, self.ny, self.nz),
            "point": (self.px, self.py, self.pz),
            "normal_impulse": self.normal_impulse,
        }


    def to_dict(self):
        return {
            "body_a": self.body_a,
            "body_b": self.body_b,
            "length": self.length,
            "distance": self.distance,
        }

    def __repr__(self):
        return "RimeJointInfo(%r)" % self.to_dict()


class RimeRayHit(ctypes.Structure):
    _fields_ = [
        ("handle", ctypes.c_uint32),
        ("t", ctypes.c_float),
        ("px", ctypes.c_float),
        ("py", ctypes.c_float),
        ("pz", ctypes.c_float),
        ("nx", ctypes.c_float),
        ("ny", ctypes.c_float),
        ("nz", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "handle": self.handle,
            "t": self.t,
            "point": (self.px, self.py, self.pz),
            "normal": (self.nx, self.ny, self.nz),
        }

    def __repr__(self):
        return "RimeRayHit(%r)" % self.to_dict()


class RimePointHit(ctypes.Structure):
    _fields_ = [
        ("handle", ctypes.c_uint32),
        ("distance", ctypes.c_float),
        ("px", ctypes.c_float),
        ("py", ctypes.c_float),
        ("pz", ctypes.c_float),
        ("nx", ctypes.c_float),
        ("ny", ctypes.c_float),
        ("nz", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "handle": self.handle,
            "distance": self.distance,
            "point": (self.px, self.py, self.pz),
            "normal": (self.nx, self.ny, self.nz),
        }

    def __repr__(self):
        return "RimePointHit(%r)" % self.to_dict()


class RimeSpringInfo(ctypes.Structure):
    _fields_ = [
        ("body_a", ctypes.c_uint32),
        ("body_b", ctypes.c_uint32),
        ("length", ctypes.c_float),
        ("distance", ctypes.c_float),
        ("force", ctypes.c_float),
    ]

    def to_dict(self):
        return {
            "body_a": self.body_a,
            "body_b": self.body_b,
            "length": self.length,
            "distance": self.distance,
            "force": self.force,
        }

    def __repr__(self):
        return "RimeSpringInfo(%r)" % self.to_dict()


def _find_library():
    env = os.environ.get("RIME_LIB")
    here = os.path.dirname(os.path.abspath(__file__))
    names = ["librime.so", "librime.dylib", "rime.dll"]
    candidates = []
    if env:
        candidates.append(env)
    for n in names:
        candidates.append(os.path.join(here, n))
        candidates.append(os.path.join(here, "..", "..", "target", "release", n))
        candidates.append(os.path.join(here, "..", "..", "build", "lib", n))
        candidates.append(n)
    for c in candidates:
        if os.path.isfile(c):
            return c
    raise OSError("librime shared library not found, set RIME_LIB to its path")


_lib = None




def _configure_v9(lib):
    c_void_p = ctypes.c_void_p
    c_float = ctypes.c_float
    c_uint32 = ctypes.c_uint32
    c_uint8 = ctypes.c_uint8
    pf = ctypes.POINTER(c_float)
    lib.rime_abi_version.restype = c_uint32
    lib.rime_abi_version.argtypes = []
    lib.rime_world_add_capsule.argtypes = [c_void_p, c_float, c_float, c_float,
                                           c_float, c_float, c_float,
                                           c_float, c_float, c_float, c_float, c_uint32]
    lib.rime_world_add_capsule.restype = c_uint32
    for fn_name in ("rime_world_add_fixed_joint", "rime_world_add_ball_socket_joint"):
        fn = getattr(lib, fn_name)
        fn.argtypes = [c_void_p, c_uint32, c_uint32] + [c_float] * 6
        fn.restype = c_uint32
    lib.rime_world_remove_rigid_joint.argtypes = [c_void_p, c_uint32]
    lib.rime_world_remove_rigid_joint.restype = c_uint32
    lib.rime_world_rigid_joint_count.argtypes = [c_void_p]
    lib.rime_world_rigid_joint_count.restype = c_uint32
    lib.rime_world_rigid_joint_info.argtypes = [c_void_p, c_uint32, ctypes.POINTER(RimeRigidJointInfo)]
    lib.rime_world_rigid_joint_info.restype = c_uint32
    lib.rime_world_raycast_all.argtypes = [c_void_p] + [c_float] * 7 + [ctypes.POINTER(RimeRayHit), c_uint32]
    lib.rime_world_raycast_all.restype = c_uint32
    lib.rime_world_overlap_sphere.argtypes = [c_void_p, c_float, c_float, c_float, c_float, ctypes.POINTER(c_uint32), c_uint32]
    lib.rime_world_overlap_sphere.restype = c_uint32
    lib.rime_world_overlap_aabb.argtypes = [c_void_p] + [c_float] * 6 + [ctypes.POINTER(c_uint32), c_uint32]
    lib.rime_world_overlap_aabb.restype = c_uint32
    lib.rime_world_event_info_count.argtypes = [c_void_p]
    lib.rime_world_event_info_count.restype = c_uint32
    lib.rime_world_event_info.argtypes = [c_void_p, c_uint32, ctypes.POINTER(RimeEventInfo)]
    lib.rime_world_event_info.restype = c_uint32
    lib.rime_world_snapshot_size.argtypes = [c_void_p]
    lib.rime_world_snapshot_size.restype = c_uint32
    lib.rime_world_snapshot.argtypes = [c_void_p, ctypes.POINTER(c_uint8), c_uint32]
    lib.rime_world_snapshot.restype = c_uint32
    lib.rime_world_restore.argtypes = [c_void_p, ctypes.POINTER(c_uint8), c_uint32]
    lib.rime_world_restore.restype = c_uint32
    lib.rime_world_set_field_cutoff.argtypes = [c_void_p, c_float]
    lib.rime_world_get_field_cutoff.argtypes = [c_void_p]
    lib.rime_world_get_field_cutoff.restype = c_float
    lib.rime_world_last_step_dt_clamped.argtypes = [c_void_p]
    lib.rime_world_last_step_dt_clamped.restype = c_uint32
    lib.rime_world_last_step_dt.argtypes = [c_void_p, pf]



def _configure_v10(lib):
    c_void_p = ctypes.c_void_p
    c_float = ctypes.c_float
    c_uint32 = ctypes.c_uint32
    pf = ctypes.POINTER(c_float)
    lib.rime_world_add_cylinder.argtypes = [c_void_p, c_float, c_float, c_float, c_float, c_float, c_float,
                                            c_float, c_float, c_float, c_float, c_uint32]
    lib.rime_world_add_cylinder.restype = c_uint32
    lib.rime_world_add_hull_asset.argtypes = [c_void_p, pf, c_uint32]
    lib.rime_world_add_hull_asset.restype = c_uint32
    lib.rime_world_add_hull.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float, c_float,
                                        c_float, c_float, c_float, c_float, c_uint32]
    lib.rime_world_add_hull.restype = c_uint32
    lib.rime_world_add_mesh_asset.argtypes = [c_void_p, pf, c_uint32, ctypes.POINTER(c_uint32), c_uint32]
    lib.rime_world_add_mesh_asset.restype = c_uint32
    lib.rime_world_add_mesh.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float,
                                        c_float, c_float, c_float, c_float, c_uint32]
    lib.rime_world_add_mesh.restype = c_uint32
    lib.rime_world_add_compound_asset.argtypes = [c_void_p, pf, c_uint32]
    lib.rime_world_add_compound_asset.restype = c_uint32
    lib.rime_world_add_compound.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float, c_float,
                                            c_float, c_float, c_float, c_float, c_float, c_float, c_float, c_uint32]
    lib.rime_world_add_compound.restype = c_uint32
    for name in ("rime_world_add_hinge_joint", "rime_world_add_slider_joint"):
        fn = getattr(lib, name)
        fn.argtypes = [c_void_p, c_uint32, c_uint32] + [c_float] * 9
        fn.restype = c_uint32
    lib.rime_world_configure_hinge.argtypes = [c_void_p, c_uint32, c_uint32, c_float, c_float,
                                               c_uint32, c_float, c_float]
    lib.rime_world_configure_hinge.restype = c_uint32
    lib.rime_world_configure_slider.argtypes = [c_void_p, c_uint32, c_uint32, c_float, c_float,
                                                c_uint32, c_float, c_float]
    lib.rime_world_configure_slider.restype = c_uint32
    lib.rime_world_set_parallel.argtypes = [c_void_p, c_uint32, c_uint32]
    lib.rime_world_rebase.argtypes = [c_void_p, c_float, c_float, c_float]
    lib.rime_world_debug_lines.argtypes = [c_void_p, pf, c_uint32]
    lib.rime_world_debug_lines.restype = c_uint32

def _configure(lib):
    c_void_p = ctypes.c_void_p
    c_float = ctypes.c_float
    c_uint32 = ctypes.c_uint32
    c_uint64 = ctypes.c_uint64
    c_size_t = ctypes.c_size_t
    pf = ctypes.POINTER(c_float)
    lib.rime_version.restype = ctypes.c_char_p
    lib.rime_version.argtypes = []
    lib.rime_world_create.restype = c_void_p
    lib.rime_world_create.argtypes = []
    lib.rime_world_destroy.argtypes = [c_void_p]
    lib.rime_world_set_gravity.argtypes = [c_void_p, c_float, c_float, c_float]
    lib.rime_world_get_gravity.argtypes = [c_void_p, pf]
    lib.rime_world_set_solver.argtypes = [c_void_p, c_uint32, c_uint32]
    lib.rime_world_set_sleep_enabled.argtypes = [c_void_p, c_uint32]
    lib.rime_world_get_sleep_enabled.argtypes = [c_void_p]
    lib.rime_world_get_sleep_enabled.restype = c_uint32
    lib.rime_world_set_warm_start_enabled.argtypes = [c_void_p, c_uint32]
    lib.rime_world_get_warm_start_enabled.argtypes = [c_void_p]
    lib.rime_world_get_warm_start_enabled.restype = c_uint32
    lib.rime_world_set_newtonian_gravity_enabled.argtypes = [c_void_p, c_uint32]
    lib.rime_world_get_newtonian_gravity_enabled.argtypes = [c_void_p]
    lib.rime_world_get_newtonian_gravity_enabled.restype = c_uint32
    lib.rime_world_set_electromagnetic_enabled.argtypes = [c_void_p, c_uint32]
    lib.rime_world_get_electromagnetic_enabled.argtypes = [c_void_p]
    lib.rime_world_get_electromagnetic_enabled.restype = c_uint32
    lib.rime_world_set_magnetic_field.argtypes = [c_void_p, c_float, c_float, c_float]
    lib.rime_world_get_magnetic_field.argtypes = [c_void_p, pf]
    lib.rime_world_set_fluid.argtypes = [c_void_p, c_float, c_float]
    lib.rime_world_get_fluid_density.argtypes = [c_void_p]
    lib.rime_world_get_fluid_density.restype = c_float
    lib.rime_world_get_fluid_level.argtypes = [c_void_p]
    lib.rime_world_get_fluid_level.restype = c_float
    lib.rime_world_set_air_density.argtypes = [c_void_p, c_float]
    lib.rime_world_get_air_density.argtypes = [c_void_p]
    lib.rime_world_get_air_density.restype = c_float
    lib.rime_body_set_charge.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_get_charge.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_charge.restype = c_float
    lib.rime_body_set_drag.argtypes = [c_void_p, c_uint32, c_float, c_float]
    lib.rime_body_get_drag_coefficient.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_drag_coefficient.restype = c_float
    lib.rime_body_get_drag_area.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_drag_area.restype = c_float
    lib.rime_world_step.argtypes = [c_void_p, c_float]
    lib.rime_world_add_sphere.argtypes = [c_void_p, c_float, c_float, c_float, c_float, c_float, c_uint32]
    lib.rime_world_add_sphere.restype = c_uint32
    lib.rime_world_add_box.argtypes = [c_void_p] + [c_float] * 11 + [c_uint32]
    lib.rime_world_add_box.restype = c_uint32
    lib.rime_world_remove_body.argtypes = [c_void_p, c_uint32]
    lib.rime_world_remove_body.restype = c_uint32
    lib.rime_body_exists.argtypes = [c_void_p, c_uint32]
    lib.rime_body_exists.restype = c_uint32
    lib.rime_world_body_count.argtypes = [c_void_p]
    lib.rime_world_body_count.restype = c_uint32
    lib.rime_world_memory_usage.argtypes = [c_void_p]
    lib.rime_world_memory_usage.restype = c_size_t
    lib.rime_world_event_count.argtypes = [c_void_p]
    lib.rime_world_event_count.restype = c_uint32
    lib.rime_world_get_event.argtypes = [c_void_p, c_uint32, ctypes.POINTER(RimeContact)]
    lib.rime_world_get_event.restype = c_uint32
    lib.rime_world_contact_count.argtypes = [c_void_p]
    lib.rime_world_contact_count.restype = c_uint32
    lib.rime_world_get_contact.argtypes = [c_void_p, c_uint32, ctypes.POINTER(RimeContact)]
    lib.rime_world_get_contact.restype = c_uint32
    lib.rime_body_set_position.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float]
    lib.rime_body_get_position.argtypes = [c_void_p, c_uint32, pf]
    lib.rime_body_set_rotation.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float, c_float]
    lib.rime_body_get_rotation.argtypes = [c_void_p, c_uint32, pf]
    lib.rime_body_set_velocity.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float]
    lib.rime_body_get_velocity.argtypes = [c_void_p, c_uint32, pf]
    lib.rime_body_set_angular_velocity.argtypes = [c_void_p, c_uint32, c_float, c_float, c_float]
    lib.rime_body_get_angular_velocity.argtypes = [c_void_p, c_uint32, pf]
    lib.rime_body_set_friction.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_get_friction.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_friction.restype = c_float
    lib.rime_body_set_restitution.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_get_restitution.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_restitution.restype = c_float
    lib.rime_body_set_linear_damping.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_set_angular_damping.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_set_gravity_scale.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_apply_impulse.argtypes = [c_void_p, c_uint32] + [c_float] * 6
    lib.rime_body_apply_force.argtypes = [c_void_p, c_uint32] + [c_float] * 6
    lib.rime_body_set_user_data.argtypes = [c_void_p, c_uint32, c_uint64]
    lib.rime_body_get_user_data.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_user_data.restype = c_uint64
    lib.rime_body_get_mass.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_mass.restype = c_float
    lib.rime_body_is_sleeping.argtypes = [c_void_p, c_uint32]
    lib.rime_body_is_sleeping.restype = c_uint32
    lib.rime_body_wake.argtypes = [c_void_p, c_uint32]
    lib.rime_body_set_static_friction.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_get_static_friction.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_static_friction.restype = c_float
    lib.rime_body_set_rolling_friction.argtypes = [c_void_p, c_uint32, c_float]
    lib.rime_body_get_rolling_friction.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_rolling_friction.restype = c_float
    lib.rime_body_set_ccd_enabled.argtypes = [c_void_p, c_uint32, c_uint32]
    lib.rime_body_get_ccd_enabled.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_ccd_enabled.restype = c_uint32
    lib.rime_world_add_distance_joint.argtypes = [c_void_p, c_uint32, c_uint32] + [c_float] * 9
    lib.rime_world_add_distance_joint.restype = c_uint32
    lib.rime_world_remove_distance_joint.argtypes = [c_void_p, c_uint32]
    lib.rime_world_remove_distance_joint.restype = c_uint32
    lib.rime_world_joint_count.argtypes = [c_void_p]
    lib.rime_world_joint_count.restype = c_uint32
    lib.rime_world_get_joint_info.argtypes = [c_void_p, c_uint32, ctypes.POINTER(RimeJointInfo)]
    lib.rime_world_get_joint_info.restype = c_uint32
    lib.rime_body_set_sensor.argtypes = [c_void_p, c_uint32, c_uint32]
    lib.rime_body_is_sensor.argtypes = [c_void_p, c_uint32]
    lib.rime_body_is_sensor.restype = c_uint32
    lib.rime_body_set_filter.argtypes = [c_void_p, c_uint32, c_uint32, c_uint32]
    lib.rime_body_get_filter_group.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_filter_group.restype = c_uint32
    lib.rime_body_get_filter_mask.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_filter_mask.restype = c_uint32
    lib.rime_body_get_aabb.argtypes = [c_void_p, c_uint32, ctypes.POINTER(ctypes.c_float)]
    lib.rime_world_raycast.argtypes = [c_void_p] + [c_float] * 7 + [ctypes.POINTER(RimeRayHit)]
    lib.rime_world_raycast.restype = c_uint32
    lib.rime_world_point_query.argtypes = [c_void_p, c_float, c_float, c_float, ctypes.POINTER(RimePointHit)]
    lib.rime_world_point_query.restype = c_uint32
    # 0.7.0
    for name in ("rime_world_set_wind", "rime_world_set_fluid_flow",
                 "rime_world_set_frame_omega", "rime_world_set_frame_origin"):
        getattr(lib, name).argtypes = [c_void_p, c_float, c_float, c_float]
    for name in ("rime_world_get_wind", "rime_world_get_fluid_flow",
                 "rime_world_get_frame_omega", "rime_world_get_frame_origin"):
        getattr(lib, name).argtypes = [c_void_p, pf]
    for name in ("rime_world_set_air_viscosity", "rime_world_set_magnus_coefficient",
                 "rime_world_set_fluid_viscosity"):
        getattr(lib, name).argtypes = [c_void_p, c_float]
    for name in ("rime_world_get_air_viscosity", "rime_world_get_magnus_coefficient",
                 "rime_world_get_fluid_viscosity"):
        getattr(lib, name).argtypes = [c_void_p]
        getattr(lib, name).restype = c_float
    for name in ("rime_world_set_magnus_enabled", "rime_world_set_atmosphere_enabled",
                 "rime_world_set_added_mass_enabled"):
        getattr(lib, name).argtypes = [c_void_p, c_uint32]
    for name in ("rime_world_get_magnus_enabled", "rime_world_get_atmosphere_enabled",
                 "rime_world_get_added_mass_enabled"):
        getattr(lib, name).argtypes = [c_void_p]
        getattr(lib, name).restype = c_uint32
    lib.rime_world_set_fixed_substeps.argtypes = [c_void_p, c_uint32]
    lib.rime_world_get_fixed_substeps.argtypes = [c_void_p]
    lib.rime_world_get_fixed_substeps.restype = c_uint32
    lib.rime_body_set_material.argtypes = [c_void_p, c_uint32, c_uint32]
    lib.rime_body_set_material.restype = c_uint32
    lib.rime_body_get_material.argtypes = [c_void_p, c_uint32]
    lib.rime_body_get_material.restype = c_uint32
    for name in ("rime_body_set_restitution_threshold", "rime_body_set_restitution_decay",
                 "rime_body_set_stribeck_velocity", "rime_body_set_magnus_factor"):
        getattr(lib, name).argtypes = [c_void_p, c_uint32, c_float]
    for name in ("rime_body_get_restitution_threshold", "rime_body_get_restitution_decay",
                 "rime_body_get_stribeck_velocity", "rime_body_get_magnus_factor"):
        getattr(lib, name).argtypes = [c_void_p, c_uint32]
        getattr(lib, name).restype = c_float
    lib.rime_world_add_spring_joint.argtypes = [c_void_p, c_uint32, c_uint32] + [c_float] * 11
    lib.rime_world_add_spring_joint.restype = c_uint32
    lib.rime_world_remove_spring_joint.argtypes = [c_void_p, c_uint32]
    lib.rime_world_remove_spring_joint.restype = c_uint32
    lib.rime_world_spring_count.argtypes = [c_void_p]
    lib.rime_world_spring_count.restype = c_uint32
    lib.rime_world_get_spring_info.argtypes = [c_void_p, c_uint32, ctypes.POINTER(RimeSpringInfo)]
    lib.rime_world_get_spring_info.restype = c_uint32
    # 0.8.0: motion optimization and 5 additional physical laws
    for name in ("rime_world_set_motion_optimization_enabled", "rime_world_set_gyroscopic_enabled",
                 "rime_world_set_bernoulli_enabled", "rime_world_set_thermal_enabled",
                 "rime_world_set_radiation_enabled"):
        getattr(lib, name).argtypes = [c_void_p, c_uint32]
    for name in ("rime_world_get_motion_optimization_enabled", "rime_world_get_gyroscopic_enabled",
                 "rime_world_get_bernoulli_enabled", "rime_world_get_thermal_enabled",
                 "rime_world_get_radiation_enabled"):
        getattr(lib, name).argtypes = [c_void_p]
        getattr(lib, name).restype = c_uint32
    for name in ("rime_world_set_max_speed", "rime_world_set_gas_temperature",
                 "rime_world_set_ambient_temperature"):
        getattr(lib, name).argtypes = [c_void_p, c_float]
    for name in ("rime_world_get_max_speed", "rime_world_get_gas_temperature",
                 "rime_world_get_ambient_temperature"):
        getattr(lib, name).argtypes = [c_void_p]
        getattr(lib, name).restype = c_float
    lib.rime_world_set_flow_gradient.argtypes = [c_void_p, c_float, c_float, c_float]
    lib.rime_world_get_flow_gradient.argtypes = [c_void_p, pf]
    for name in ("rime_body_set_temperature", "rime_body_set_heat_capacity",
                 "rime_body_set_heat_transfer", "rime_body_set_emissivity"):
        getattr(lib, name).argtypes = [c_void_p, c_uint32, c_float]
    for name in ("rime_body_get_temperature", "rime_body_get_heat_capacity",
                 "rime_body_get_heat_transfer", "rime_body_get_emissivity",
                 "rime_body_kinetic_energy"):
        getattr(lib, name).argtypes = [c_void_p, c_uint32]
        getattr(lib, name).restype = c_float
    return lib


def load_library(path=None):
    global _lib
    if path is None and _lib is not None:
        return _lib
    lib = ctypes.CDLL(path or _find_library())
    _configure(lib)
    _configure_v9(lib)
    _configure_v10(lib)
    if path is None:
        _lib = lib
    return lib


def version():
    return load_library().rime_version().decode()


class World:
    def __init__(self, gravity=(0.0, -9.81, 0.0), library=None):
        self._lib = load_library(library)
        self._ptr = self._lib.rime_world_create()
        if not self._ptr:
            raise MemoryError("rime_world_create failed")
        self.set_gravity(*gravity)

    def close(self):
        if self._ptr:
            self._lib.rime_world_destroy(self._ptr)
            self._ptr = None

    def __del__(self):
        self.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def _p(self):
        if not self._ptr:
            raise RuntimeError("world is closed")
        return self._ptr

    def set_gravity(self, x, y, z):
        self._lib.rime_world_set_gravity(self._p(), x, y, z)

    def gravity(self):
        out = (ctypes.c_float * 3)()
        self._lib.rime_world_get_gravity(self._p(), out)
        return out[0], out[1], out[2]

    def set_solver(self, velocity_iterations, position_iterations):
        self._lib.rime_world_set_solver(self._p(), velocity_iterations, position_iterations)

    def set_sleep_enabled(self, enabled):
        self._lib.rime_world_set_sleep_enabled(self._p(), 1 if enabled else 0)

    def sleep_enabled(self):
        return bool(self._lib.rime_world_get_sleep_enabled(self._p()))

    def set_warm_start_enabled(self, enabled):
        self._lib.rime_world_set_warm_start_enabled(self._p(), 1 if enabled else 0)

    def warm_start_enabled(self):
        return bool(self._lib.rime_world_get_warm_start_enabled(self._p()))

    def set_newtonian_gravity_enabled(self, enabled):
        self._lib.rime_world_set_newtonian_gravity_enabled(self._p(), 1 if enabled else 0)

    def newtonian_gravity_enabled(self):
        return bool(self._lib.rime_world_get_newtonian_gravity_enabled(self._p()))

    def set_electromagnetic_enabled(self, enabled):
        self._lib.rime_world_set_electromagnetic_enabled(self._p(), 1 if enabled else 0)

    def electromagnetic_enabled(self):
        return bool(self._lib.rime_world_get_electromagnetic_enabled(self._p()))

    def set_magnetic_field(self, x, y, z):
        self._lib.rime_world_set_magnetic_field(self._p(), x, y, z)

    def magnetic_field(self):
        out = (ctypes.c_float * 3)()
        self._lib.rime_world_get_magnetic_field(self._p(), out)
        return out[0], out[1], out[2]

    def set_fluid(self, density, level):
        self._lib.rime_world_set_fluid(self._p(), density, level)

    def fluid_density(self):
        return self._lib.rime_world_get_fluid_density(self._p())

    def fluid_level(self):
        return self._lib.rime_world_get_fluid_level(self._p())

    def set_air_density(self, density):
        self._lib.rime_world_set_air_density(self._p(), density)

    def air_density(self):
        return self._lib.rime_world_get_air_density(self._p())

    def step(self, dt):
        self._lib.rime_world_step(self._p(), dt)

    def add_sphere(self, radius, density, x, y, z, kind=RIME_DYNAMIC):
        return self._lib.rime_world_add_sphere(self._p(), radius, density, x, y, z, kind)

    def add_box(self, hx, hy, hz, density, x, y, z, quaternion=(1.0, 0.0, 0.0, 0.0), kind=RIME_DYNAMIC):
        qw, qx, qy, qz = quaternion
        return self._lib.rime_world_add_box(self._p(), hx, hy, hz, density, x, y, z, qw, qx, qy, qz, kind)

    def remove_body(self, body):
        return bool(self._lib.rime_world_remove_body(self._p(), body))

    def exists(self, body):
        return bool(self._lib.rime_body_exists(self._p(), body))

    def body_count(self):
        return self._lib.rime_world_body_count(self._p())

    def memory_usage(self):
        return self._lib.rime_world_memory_usage(self._p())

    def event_count(self):
        return self._lib.rime_world_event_count(self._p())

    def get_event(self, index):
        c = RimeContact()
        return c.to_dict() if self._lib.rime_world_get_event(self._p(), index, ctypes.byref(c)) else None

    def events(self):
        return [self.get_event(i) for i in range(self.event_count())]

    def contact_count(self):
        return self._lib.rime_world_contact_count(self._p())

    def get_contact(self, index):
        c = RimeContact()
        return c.to_dict() if self._lib.rime_world_get_contact(self._p(), index, ctypes.byref(c)) else None

    def contacts(self):
        return [self.get_contact(i) for i in range(self.contact_count())]

    def _get(self, fn, body, n):
        out = (ctypes.c_float * n)()
        fn(self._p(), body, out)
        return tuple(out[i] for i in range(n))

    def position(self, body):
        return self._get(self._lib.rime_body_get_position, body, 3)

    def rotation(self, body):
        return self._get(self._lib.rime_body_get_rotation, body, 4)

    def velocity(self, body):
        return self._get(self._lib.rime_body_get_velocity, body, 3)

    def angular_velocity(self, body):
        return self._get(self._lib.rime_body_get_angular_velocity, body, 3)

    def set_position(self, body, x, y, z):
        self._lib.rime_body_set_position(self._p(), body, x, y, z)

    def set_rotation(self, body, qw, qx, qy, qz):
        self._lib.rime_body_set_rotation(self._p(), body, qw, qx, qy, qz)

    def set_velocity(self, body, vx, vy, vz):
        self._lib.rime_body_set_velocity(self._p(), body, vx, vy, vz)

    def set_angular_velocity(self, body, wx, wy, wz):
        self._lib.rime_body_set_angular_velocity(self._p(), body, wx, wy, wz)

    def set_friction(self, body, value):
        self._lib.rime_body_set_friction(self._p(), body, value)

    def friction(self, body):
        return self._lib.rime_body_get_friction(self._p(), body)

    def set_restitution(self, body, value):
        self._lib.rime_body_set_restitution(self._p(), body, value)

    def restitution(self, body):
        return self._lib.rime_body_get_restitution(self._p(), body)

    def set_linear_damping(self, body, value):
        self._lib.rime_body_set_linear_damping(self._p(), body, value)

    def set_angular_damping(self, body, value):
        self._lib.rime_body_set_angular_damping(self._p(), body, value)

    def set_gravity_scale(self, body, value):
        self._lib.rime_body_set_gravity_scale(self._p(), body, value)

    def set_charge(self, body, charge):
        self._lib.rime_body_set_charge(self._p(), body, charge)

    def charge(self, body):
        return self._lib.rime_body_get_charge(self._p(), body)

    def set_drag(self, body, coefficient, area):
        self._lib.rime_body_set_drag(self._p(), body, coefficient, area)

    def drag_coefficient(self, body):
        return self._lib.rime_body_get_drag_coefficient(self._p(), body)

    def drag_area(self, body):
        return self._lib.rime_body_get_drag_area(self._p(), body)

    def apply_impulse(self, body, ix, iy, iz, px, py, pz):
        self._lib.rime_body_apply_impulse(self._p(), body, ix, iy, iz, px, py, pz)

    def apply_force(self, body, fx, fy, fz, px, py, pz):
        self._lib.rime_body_apply_force(self._p(), body, fx, fy, fz, px, py, pz)

    def set_user_data(self, body, value):
        self._lib.rime_body_set_user_data(self._p(), body, value & 0xFFFFFFFFFFFFFFFF)

    def user_data(self, body):
        return self._lib.rime_body_get_user_data(self._p(), body)

    def mass(self, body):
        return self._lib.rime_body_get_mass(self._p(), body)

    def is_sleeping(self, body):
        return bool(self._lib.rime_body_is_sleeping(self._p(), body))

    def wake(self, body):
        self._lib.rime_body_wake(self._p(), body)

    def set_static_friction(self, body, value):
        self._lib.rime_body_set_static_friction(self._p(), body, value)

    def static_friction(self, body):
        return self._lib.rime_body_get_static_friction(self._p(), body)

    def set_rolling_friction(self, body, value):
        self._lib.rime_body_set_rolling_friction(self._p(), body, value)

    def rolling_friction(self, body):
        return self._lib.rime_body_get_rolling_friction(self._p(), body)

    def set_ccd_enabled(self, body, enabled):
        self._lib.rime_body_set_ccd_enabled(self._p(), body, 1 if enabled else 0)

    def ccd_enabled(self, body):
        return bool(self._lib.rime_body_get_ccd_enabled(self._p(), body))

    def set_sensor(self, body, sensor):
        self._lib.rime_body_set_sensor(self._p(), body, 1 if sensor else 0)

    def is_sensor(self, body):
        return bool(self._lib.rime_body_is_sensor(self._p(), body))

    def set_filter(self, body, group, mask=0xFFFF):
        self._lib.rime_body_set_filter(self._p(), body, group & 0xFFFF, mask & 0xFFFF)

    def filter_group(self, body):
        return self._lib.rime_body_get_filter_group(self._p(), body)

    def filter_mask(self, body):
        return self._lib.rime_body_get_filter_mask(self._p(), body)

    def aabb(self, body):
        out = (ctypes.c_float * 6)()
        self._lib.rime_body_get_aabb(self._p(), body, out)
        return tuple(out)

    def raycast(self, origin, direction, max_t):
        hit = RimeRayHit()
        ok = self._lib.rime_world_raycast(self._p(), origin[0], origin[1], origin[2],
                                          direction[0], direction[1], direction[2], max_t, ctypes.byref(hit))
        return hit.to_dict() if ok else None

    def point_query(self, point):
        hit = RimePointHit()
        ok = self._lib.rime_world_point_query(self._p(), point[0], point[1], point[2], ctypes.byref(hit))
        return hit.to_dict() if ok else None

    def add_distance_joint(self, a, b, length, local_a=(0.0, 0.0, 0.0),
                           local_b=(0.0, 0.0, 0.0), compliance=0.0, damping=0.0):
        return self._lib.rime_world_add_distance_joint(
            self._p(), a, b, local_a[0], local_a[1], local_a[2],
            local_b[0], local_b[1], local_b[2], length, compliance, damping)

    def remove_distance_joint(self, handle):
        return bool(self._lib.rime_world_remove_distance_joint(self._p(), handle))

    def joint_count(self):
        return self._lib.rime_world_joint_count(self._p())

    def get_joint_info(self, index):
        info = RimeJointInfo()
        return info.to_dict() if self._lib.rime_world_get_joint_info(self._p(), index, ctypes.byref(info)) else None

    def joints(self):
        return [self.get_joint_info(i) for i in range(self.joint_count())]

    # 0.9.0: 胶囊体、刚性关节、扩展查询、事件流与快照
    def add_capsule(self, radius, half_height, density, x, y, z,
                    quaternion=(1.0, 0.0, 0.0, 0.0), kind=RIME_DYNAMIC):
        qw, qx, qy, qz = quaternion
        return self._lib.rime_world_add_capsule(self._p(), radius, half_height, density,
                                                x, y, z, qw, qx, qy, qz, kind)

    def add_fixed_joint(self, a, b, local_a=(0.0, 0.0, 0.0), local_b=(0.0, 0.0, 0.0)):
        return self._lib.rime_world_add_fixed_joint(
            self._p(), a, b, local_a[0], local_a[1], local_a[2],
            local_b[0], local_b[1], local_b[2])

    def add_ball_socket_joint(self, a, b, local_a=(0.0, 0.0, 0.0), local_b=(0.0, 0.0, 0.0)):
        return self._lib.rime_world_add_ball_socket_joint(
            self._p(), a, b, local_a[0], local_a[1], local_a[2],
            local_b[0], local_b[1], local_b[2])

    def remove_rigid_joint(self, handle):
        return bool(self._lib.rime_world_remove_rigid_joint(self._p(), handle))

    def rigid_joint_count(self):
        return self._lib.rime_world_rigid_joint_count(self._p())

    def get_rigid_joint_info(self, index):
        info = RimeRigidJointInfo()
        ok = self._lib.rime_world_rigid_joint_info(self._p(), index, ctypes.byref(info))
        return info.to_dict() if ok else None

    def rigid_joints(self):
        return [self.get_rigid_joint_info(i) for i in range(self.rigid_joint_count())]

    def raycast_all(self, origin, direction, max_t, cap=32):
        hits = (RimeRayHit * cap)()
        n = self._lib.rime_world_raycast_all(self._p(), origin[0], origin[1], origin[2],
                                             direction[0], direction[1], direction[2],
                                             max_t, hits, cap)
        return [hits[k].to_dict() for k in range(n)]

    def overlap_sphere(self, x, y, z, radius, cap=64):
        out = (ctypes.c_uint32 * cap)()
        n = self._lib.rime_world_overlap_sphere(self._p(), x, y, z, radius, out, cap)
        return [out[k] for k in range(n)]

    def overlap_aabb(self, lo, hi, cap=64):
        out = (ctypes.c_uint32 * cap)()
        n = self._lib.rime_world_overlap_aabb(self._p(), lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], out, cap)
        return [out[k] for k in range(n)]

    def event_info_count(self):
        return self._lib.rime_world_event_info_count(self._p())

    def get_event_info(self, index):
        e = RimeEventInfo()
        ok = self._lib.rime_world_event_info(self._p(), index, ctypes.byref(e))
        return e.to_dict() if ok else None

    def event_infos(self):
        return [self.get_event_info(i) for i in range(self.event_info_count())]

    def snapshot(self):
        size = self._lib.rime_world_snapshot_size(self._p())
        buf = (ctypes.c_uint8 * size)()
        written = self._lib.rime_world_snapshot(self._p(), buf, size)
        if written != size:
            raise RuntimeError("snapshot size mismatch")
        return bytes(buf)

    def restore(self, data):
        buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
        return bool(self._lib.rime_world_restore(self._p(), buf, len(data)))

    def set_field_cutoff(self, cutoff):
        self._lib.rime_world_set_field_cutoff(self._p(), cutoff)

    def field_cutoff(self):
        return self._lib.rime_world_get_field_cutoff(self._p())

    def last_step_dt_clamped(self):
        return bool(self._lib.rime_world_last_step_dt_clamped(self._p()))


    # ============ 1.0.0：完整形状族 / 铰链滑动关节 / 并行 / 调试 ============
    def add_cylinder(self, radius, half_height, density, x, y, z,
                     quaternion=(1.0, 0.0, 0.0, 0.0), kind=RIME_DYNAMIC):
        qw, qx, qy, qz = quaternion
        return self._lib.rime_world_add_cylinder(self._p(), radius, half_height, density,
                                                 x, y, z, qw, qx, qy, qz, kind)

    def add_hull_asset(self, points):
        arr = (ctypes.c_float * (len(points) * 3))()
        for i, p in enumerate(points):
            arr[i * 3], arr[i * 3 + 1], arr[i * 3 + 2] = p[0], p[1], p[2]
        return self._lib.rime_world_add_hull_asset(self._p(), arr, len(points))

    def add_hull(self, hull_id, density, x, y, z, quaternion=(1.0, 0.0, 0.0, 0.0), kind=RIME_DYNAMIC):
        qw, qx, qy, qz = quaternion
        return self._lib.rime_world_add_hull(self._p(), hull_id, density, x, y, z, qw, qx, qy, qz, kind)

    def add_mesh_asset(self, vertices, indices):
        varr = (ctypes.c_float * len(vertices))(*vertices)
        iarr = (ctypes.c_uint32 * len(indices))(*indices)
        return self._lib.rime_world_add_mesh_asset(self._p(), varr, len(vertices) // 3, iarr, len(indices))

    def add_mesh(self, mesh_id, x=0.0, y=0.0, z=0.0, quaternion=(1.0, 0.0, 0.0, 0.0), kind=RIME_STATIC):
        qw, qx, qy, qz = quaternion
        return self._lib.rime_world_add_mesh(self._p(), mesh_id, x, y, z, qw, qx, qy, qz, kind)

    def add_compound_asset(self, parts):
        flat = []
        for typ, a, b, c, px, py, pz, qw, qx, qy, qz in parts:
            flat.extend([typ, a, b, c, px, py, pz, qw, qx, qy, qz])
        arr = (ctypes.c_float * len(flat))(*flat)
        return self._lib.rime_world_add_compound_asset(self._p(), arr, len(parts))

    def add_compound(self, comp_id, half, density, x, y, z,
                     quaternion=(1.0, 0.0, 0.0, 0.0), kind=RIME_DYNAMIC):
        qw, qx, qy, qz = quaternion
        return self._lib.rime_world_add_compound(self._p(), comp_id, half[0], half[1], half[2],
                                                 density, x, y, z, qw, qx, qy, qz, kind)

    def add_hinge_joint(self, a, b, local_a, local_b, axis):
        return self._lib.rime_world_add_hinge_joint(
            self._p(), a, b, local_a[0], local_a[1], local_a[2],
            local_b[0], local_b[1], local_b[2], axis[0], axis[1], axis[2])

    def configure_hinge(self, handle, limit_enabled=False, min_angle=0.0, max_angle=0.0,
                        motor_enabled=False, motor_speed=0.0, motor_max_torque=0.0):
        return bool(self._lib.rime_world_configure_hinge(
            self._p(), handle, 1 if limit_enabled else 0, min_angle, max_angle,
            1 if motor_enabled else 0, motor_speed, motor_max_torque))

    def add_slider_joint(self, a, b, local_a, local_b, axis):
        return self._lib.rime_world_add_slider_joint(
            self._p(), a, b, local_a[0], local_a[1], local_a[2],
            local_b[0], local_b[1], local_b[2], axis[0], axis[1], axis[2])

    def configure_slider(self, handle, limit_enabled=False, min_pos=0.0, max_pos=0.0,
                         motor_enabled=False, motor_speed=0.0, motor_max_force=0.0):
        return bool(self._lib.rime_world_configure_slider(
            self._p(), handle, 1 if limit_enabled else 0, min_pos, max_pos,
            1 if motor_enabled else 0, motor_speed, motor_max_force))

    def set_parallel(self, enabled, threads=0):
        self._lib.rime_world_set_parallel(self._p(), 1 if enabled else 0, threads)

    def rebase(self, origin):
        self._lib.rime_world_rebase(self._p(), origin[0], origin[1], origin[2])

    def debug_lines(self, cap=4096):
        arr = (ctypes.c_float * cap)()
        n = self._lib.rime_world_debug_lines(self._p(), arr, cap)
        return [tuple(arr[i:i + 6]) for i in range(0, n - 5, 6)]

    # 0.7.0: 真实物理场、材料库与弹簧关节
    def _world_vec(self, fn):
        out = (ctypes.c_float * 3)()
        fn(self._p(), out)
        return tuple(out[i] for i in range(3))

    def set_wind(self, x, y, z):
        self._lib.rime_world_set_wind(self._p(), x, y, z)

    def wind(self):
        return self._world_vec(self._lib.rime_world_get_wind)

    def set_air_viscosity(self, value):
        self._lib.rime_world_set_air_viscosity(self._p(), value)

    def air_viscosity(self):
        return self._lib.rime_world_get_air_viscosity(self._p())

    def set_magnus_enabled(self, enabled):
        self._lib.rime_world_set_magnus_enabled(self._p(), 1 if enabled else 0)

    def magnus_enabled(self):
        return bool(self._lib.rime_world_get_magnus_enabled(self._p()))

    def set_magnus_coefficient(self, value):
        self._lib.rime_world_set_magnus_coefficient(self._p(), value)

    def magnus_coefficient(self):
        return self._lib.rime_world_get_magnus_coefficient(self._p())

    def set_atmosphere_enabled(self, enabled):
        self._lib.rime_world_set_atmosphere_enabled(self._p(), 1 if enabled else 0)

    def atmosphere_enabled(self):
        return bool(self._lib.rime_world_get_atmosphere_enabled(self._p()))

    def set_fluid_viscosity(self, value):
        self._lib.rime_world_set_fluid_viscosity(self._p(), value)

    def fluid_viscosity(self):
        return self._lib.rime_world_get_fluid_viscosity(self._p())

    def set_fluid_flow(self, x, y, z):
        self._lib.rime_world_set_fluid_flow(self._p(), x, y, z)

    def fluid_flow(self):
        return self._world_vec(self._lib.rime_world_get_fluid_flow)

    def set_added_mass_enabled(self, enabled):
        self._lib.rime_world_set_added_mass_enabled(self._p(), 1 if enabled else 0)

    def added_mass_enabled(self):
        return bool(self._lib.rime_world_get_added_mass_enabled(self._p()))

    def set_frame_omega(self, x, y, z):
        self._lib.rime_world_set_frame_omega(self._p(), x, y, z)

    def frame_omega(self):
        return self._world_vec(self._lib.rime_world_get_frame_omega)

    def set_frame_origin(self, x, y, z):
        self._lib.rime_world_set_frame_origin(self._p(), x, y, z)

    def frame_origin(self):
        return self._world_vec(self._lib.rime_world_get_frame_origin)

    def set_fixed_substeps(self, n):
        self._lib.rime_world_set_fixed_substeps(self._p(), n)

    def fixed_substeps(self):
        return self._lib.rime_world_get_fixed_substeps(self._p())

    def set_material(self, body, preset):
        return bool(self._lib.rime_body_set_material(self._p(), body, preset))

    def material(self, body):
        return self._lib.rime_body_get_material(self._p(), body)

    def set_restitution_threshold(self, body, value):
        self._lib.rime_body_set_restitution_threshold(self._p(), body, value)

    def restitution_threshold(self, body):
        return self._lib.rime_body_get_restitution_threshold(self._p(), body)

    def set_restitution_decay(self, body, value):
        self._lib.rime_body_set_restitution_decay(self._p(), body, value)

    def restitution_decay(self, body):
        return self._lib.rime_body_get_restitution_decay(self._p(), body)

    def set_stribeck_velocity(self, body, value):
        self._lib.rime_body_set_stribeck_velocity(self._p(), body, value)

    def stribeck_velocity(self, body):
        return self._lib.rime_body_get_stribeck_velocity(self._p(), body)

    def set_magnus_factor(self, body, value):
        self._lib.rime_body_set_magnus_factor(self._p(), body, value)

    def magnus_factor(self, body):
        return self._lib.rime_body_get_magnus_factor(self._p(), body)

    def add_spring_joint(self, a, b, length, stiffness, damping,
                         local_a=(0.0, 0.0, 0.0), local_b=(0.0, 0.0, 0.0),
                         hardening=0.0, break_distance=0.0):
        return self._lib.rime_world_add_spring_joint(
            self._p(), a, b, local_a[0], local_a[1], local_a[2],
            local_b[0], local_b[1], local_b[2],
            length, stiffness, damping, hardening, break_distance)

    def remove_spring_joint(self, handle):
        return bool(self._lib.rime_world_remove_spring_joint(self._p(), handle))

    def spring_count(self):
        return self._lib.rime_world_spring_count(self._p())

    def get_spring_info(self, index):
        info = RimeSpringInfo()
        return info.to_dict() if self._lib.rime_world_get_spring_info(self._p(), index, ctypes.byref(info)) else None

    def springs(self):
        return [self.get_spring_info(i) for i in range(self.spring_count())]

    # 0.8.0: motion optimization and 5 additional physical laws
    def set_motion_optimization_enabled(self, enabled):
        self._lib.rime_world_set_motion_optimization_enabled(self._p(), 1 if enabled else 0)

    def motion_optimization_enabled(self):
        return bool(self._lib.rime_world_get_motion_optimization_enabled(self._p()))

    def set_max_speed(self, speed):
        self._lib.rime_world_set_max_speed(self._p(), speed)

    def max_speed(self):
        return self._lib.rime_world_get_max_speed(self._p())

    def set_gyroscopic_enabled(self, enabled):
        self._lib.rime_world_set_gyroscopic_enabled(self._p(), 1 if enabled else 0)

    def gyroscopic_enabled(self):
        return bool(self._lib.rime_world_get_gyroscopic_enabled(self._p()))

    def set_bernoulli_enabled(self, enabled):
        self._lib.rime_world_set_bernoulli_enabled(self._p(), 1 if enabled else 0)

    def bernoulli_enabled(self):
        return bool(self._lib.rime_world_get_bernoulli_enabled(self._p()))

    def set_flow_gradient(self, x, y, z):
        self._lib.rime_world_set_flow_gradient(self._p(), x, y, z)

    def flow_gradient(self):
        return self._world_vec(self._lib.rime_world_get_flow_gradient)

    def set_gas_temperature(self, kelvin):
        self._lib.rime_world_set_gas_temperature(self._p(), kelvin)

    def gas_temperature(self):
        return self._lib.rime_world_get_gas_temperature(self._p())

    def set_thermal_enabled(self, enabled):
        self._lib.rime_world_set_thermal_enabled(self._p(), 1 if enabled else 0)

    def thermal_enabled(self):
        return bool(self._lib.rime_world_get_thermal_enabled(self._p()))

    def set_ambient_temperature(self, kelvin):
        self._lib.rime_world_set_ambient_temperature(self._p(), kelvin)

    def ambient_temperature(self):
        return self._lib.rime_world_get_ambient_temperature(self._p())

    def set_radiation_enabled(self, enabled):
        self._lib.rime_world_set_radiation_enabled(self._p(), 1 if enabled else 0)

    def radiation_enabled(self):
        return bool(self._lib.rime_world_get_radiation_enabled(self._p()))

    def set_temperature(self, body, kelvin):
        self._lib.rime_body_set_temperature(self._p(), body, kelvin)

    def temperature(self, body):
        return self._lib.rime_body_get_temperature(self._p(), body)

    def set_heat_capacity(self, body, value):
        self._lib.rime_body_set_heat_capacity(self._p(), body, value)

    def heat_capacity(self, body):
        return self._lib.rime_body_get_heat_capacity(self._p(), body)

    def set_heat_transfer(self, body, value):
        self._lib.rime_body_set_heat_transfer(self._p(), body, value)

    def heat_transfer(self, body):
        return self._lib.rime_body_get_heat_transfer(self._p(), body)

    def set_emissivity(self, body, value):
        self._lib.rime_body_set_emissivity(self._p(), body, value)

    def emissivity(self, body):
        return self._lib.rime_body_get_emissivity(self._p(), body)

    def kinetic_energy(self, body):
        return self._lib.rime_body_kinetic_energy(self._p(), body)
