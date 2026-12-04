import trimesh

mesh = trimesh.load_mesh("/home/val/BIH_ws/hex_complex/src/map_robot_voxles/resources/maps/ship_hull_block.STL")
print((mesh.bounds[1] - mesh.bounds[0]))  # Convert to millimeters